/*
 * =====================================================================
 *  NodeMCU_ESP8266.ino  —  Main controller
 *  Wi-Fi access point + web dashboard + I2C master for both Unos
 *  Project : ROBOTIC MANIPULATOR  (2WD car + 5-servo arm)
 *  Board   : "NodeMCU 1.0 (ESP-12E Module)", ESP8266 Arduino core 3.x
 *  Libraries: ESP8266WiFi, ESP8266WebServer, Wire (all part of the core)
 *  Files   : NodeMCU_ESP8266.ino + dashboard.h (same sketch folder)
 * =====================================================================
 *
 *  WIRING (through a bidirectional 3.3V <-> 5V I2C level shifter)
 *    NodeMCU D2 / GPIO4 -> shifter LV1  (SDA)
 *    NodeMCU D1 / GPIO5 -> shifter LV2  (SCL)
 *    NodeMCU 3V3 -> shifter LV,  NodeMCU GND -> shifter GND
 *    shifter HV1 -> Uno1 A4 and Uno2 A4 (SDA)
 *    shifter HV2 -> Uno1 A5 and Uno2 A5 (SCL)
 *    shifter HV  -> Uno1 5V pin (reference only)
 *  I2C slaves: 0x08 Car_Controller_Uno, 0x09 Arm_Controller_Uno
 *
 *  Wi-Fi: SSID "Robot_Control", password "CHANGE_ME_BEFORE_USE"
 *         dashboard at http://192.168.4.1/
 *
 *  HTTP API (all replies are JSON {"ok":true|false, ...})
 *    GET  /                       dashboard (from dashboard.h)
 *    GET  /api/status             full system status
 *    POST /api/drive?d=F|B|L|R|S&q=<seq>
 *                                 hold-to-move: the browser repeats the
 *                                 command every 150 ms; if it stops for
 *                                 DRIVE_KEEPALIVE_MS the car is stopped
 *    POST /api/stop               stop the car
 *    POST /api/servo?j=0..4&a=deg set one joint (validated against limits)
 *    POST /api/home[?j=0..4]      home one joint or all joints
 *    POST /api/estop              latch emergency stop
 *    POST /api/reset              release emergency stop (deliberate). Only
 *                                 succeeds if car + arm are online, arm limits
 *                                 are loaded and BOTH Unos read back "e-stop
 *                                 released"; otherwise the system re-locks.
 *  HTTP error codes: 400 bad request, 409 conflict (another device is
 *  driving / stale command), 423 locked by e-stop, 502 I2C write failed,
 *  503 controller offline.
 *
 *  I2C FRAME (NodeMCU -> Uno): [0xA5][CMD][ARG1][ARG2][CRC8]
 *  See Car_Controller_Uno.ino / Arm_Controller_Uno.ino for replies.
 *
 *  SAFETY LAYERS
 *    1. Browser: hold-to-move, stop on release / blur / tab hidden.
 *    2. NodeMCU: stops the car if drive refreshes stop (450 ms).
 *    3. Car Uno: stops if no I2C frame for 500 ms (NodeMCU heartbeat 100 ms),
 *       so a crashed/rebooted NodeMCU or a broken I2C wire stops the car.
 *    4. E-stop latch, enforced here AND inside both Unos.
 *    5. START_LOCKED: after every NodeMCU reset the system boots locked.
 *    A software e-stop is NOT a substitute for a physical power switch.
 * =====================================================================
 */

#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <Wire.h>
#include "dashboard.h"

// ------------------------- Configuration -----------------------------
static const char    AP_SSID[]      = "Robot_Control";
static const char    AP_PASS[]      = "CHANGE_ME_BEFORE_USE";
static const uint8_t AP_CHANNEL     = 6;
static const uint8_t AP_MAX_CLIENTS = 4;

static const uint8_t  PIN_SDA        = 4;       // D2
static const uint8_t  PIN_SCL        = 5;       // D1
static const uint32_t I2C_CLOCK_HZ   = 100000;  // 100 kHz: robust through a level shifter
static const uint32_t I2C_STRETCH_US = 2000;    // Uno slaves stretch the clock

static const uint8_t CAR_ADDR = 0x08;
static const uint8_t ARM_ADDR = 0x09;
static const uint8_t NUM_JOINTS = 5;

static const bool     START_LOCKED          = true;  // boot with e-stop latched
static const uint32_t DRIVE_KEEPALIVE_MS    = 450;   // browser must refresh drive
static const uint32_t CAR_HEARTBEAT_MS      = 100;   // < car timeout (500 ms)
static const uint32_t STATUS_POLL_MS        = 150;   // alternates car / arm
static const uint8_t  LINK_FAIL_LIMIT       = 3;     // failures before "offline"
static const uint32_t STALE_DRIVE_WINDOW_MS = 2000;
static const uint32_t BUS_RECOVER_MS        = 3000;

static const uint8_t LED_PIN = 2;  // on-board LED (GPIO2, active LOW)

// ---------------------------- Protocol -------------------------------
static const uint8_t FRAME_START  = 0xA5;
static const uint8_t FRAME_LEN    = 5;
static const uint8_t STATUS_MAGIC = 0x5A;
static const uint8_t CAR_STATUS_LEN = 4;
static const uint8_t ARM_STATUS_LEN = 14;
static const uint8_t ARM_LIMITS_LEN = 6;

// car flags
static const uint8_t CF_ESTOP = 0x01, CF_TIMEOUT = 0x02, CF_BAD = 0x04,
                     CF_REJECTED = 0x08, CF_DEADTIME = 0x10, CF_FRESH = 0x20;
// arm flags
static const uint8_t AF_ESTOP = 0x01, AF_COMM_LOST = 0x02, AF_BAD = 0x04,
                     AF_REJECTED = 0x08, AF_MOVING = 0x10, AF_ATTACHED = 0x20,
                     AF_RESTORED = 0x40, AF_FRESH = 0x80;

// ------------------------------ Types --------------------------------
struct Link {
  bool     online = false;
  uint8_t  fails  = 0;
};

struct CarState {
  Link    link;
  uint8_t motion = 'S';
  uint8_t flags  = 0;
  bool    valid  = false;
};

struct ArmState {
  Link    link;
  bool    valid        = false;   // at least one good status read
  bool    limitsLoaded = false;
  bool    resync       = false;   // just came online: reload limits etc.
  uint8_t flags = 0, err = 0;
  uint8_t cur[NUM_JOINTS]  = {90, 90, 90, 90, 90};
  uint8_t tgt[NUM_JOINTS]  = {90, 90, 90, 90, 90};
  uint8_t minD[NUM_JOINTS] = {0, 0, 0, 0, 0};
  uint8_t maxD[NUM_JOINTS] = {180, 180, 180, 180, 180};
  uint8_t home[NUM_JOINTS] = {90, 90, 90, 90, 90};
};

struct Event {
  uint32_t    seq;
  const char *text;
};

// ------------------------------ Globals ------------------------------
ESP8266WebServer server(80);
CarState car;
ArmState arm;

bool        estopLatched = START_LOCKED;
const char *estopReason  = START_LOCKED ? "boot" : "";

char     driveCmd       = 'S';
uint32_t driveRefreshMs = 0;
uint32_t driveOwnerIp   = 0;
uint32_t lastStopIp     = 0;
uint32_t lastStopSeq    = 0;
uint32_t lastStopMs     = 0;

uint32_t i2cErrors   = 0;
uint32_t lastCarHbMs = 0;
uint32_t lastPollMs  = 0;
uint32_t lastLimitTryMs = 0;
uint32_t lastRecoverMs  = 0;
bool     pollArmNext = false;

static const uint8_t EVENT_RING = 6;
Event    events[EVENT_RING];
uint32_t eventSeq = 0;

// ----------------------------- Utilities -----------------------------
uint8_t crc8(const uint8_t *data, uint8_t len) {
  uint8_t crc = 0x00;
  for (uint8_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (uint8_t b = 0; b < 8; b++) {
      crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
    }
  }
  return crc;
}

void logEvent(const char *text) {
  eventSeq++;
  events[eventSeq % EVENT_RING].seq = eventSeq;
  events[eventSeq % EVENT_RING].text = text;   // always a string literal
  Serial.printf("[%lu ms] %s\n", (unsigned long)millis(), text);
}

// Strict unsigned integer parser: digits only, bounded.
bool parseUInt(const String &s, uint32_t lo, uint32_t hi, uint32_t &out) {
  if (s.length() == 0 || s.length() > 10) return false;
  for (unsigned int i = 0; i < s.length(); i++) {
    if (s[i] < '0' || s[i] > '9') return false;
  }
  unsigned long long v = strtoull(s.c_str(), nullptr, 10);
  if (v < lo || v > hi) return false;
  out = (uint32_t)v;
  return true;
}

// ------------------------------- I2C ---------------------------------
void i2cInit() {
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(I2C_CLOCK_HZ);
  Wire.setClockStretchLimit(I2C_STRETCH_US);
}

// Frees a bus where a slave is holding SDA low (e.g. after a reset mid-transfer)
void i2cBusRecover() {
  pinMode(PIN_SDA, INPUT_PULLUP);
  pinMode(PIN_SCL, INPUT_PULLUP);
  delayMicroseconds(10);
  if (digitalRead(PIN_SDA) == LOW) {
    digitalWrite(PIN_SCL, HIGH);
    pinMode(PIN_SCL, OUTPUT_OPEN_DRAIN);
    for (uint8_t i = 0; i < 9 && digitalRead(PIN_SDA) == LOW; i++) {
      digitalWrite(PIN_SCL, LOW);  delayMicroseconds(6);
      digitalWrite(PIN_SCL, HIGH); delayMicroseconds(6);
    }
    // generate a STOP condition
    digitalWrite(PIN_SDA, LOW);
    pinMode(PIN_SDA, OUTPUT_OPEN_DRAIN);
    delayMicroseconds(6);
    digitalWrite(PIN_SCL, HIGH); delayMicroseconds(6);
    digitalWrite(PIN_SDA, HIGH); delayMicroseconds(6);
    logEvent("I2C bus recovery performed");
  }
  i2cInit();
}

bool i2cWriteFrame(uint8_t addr, uint8_t cmd, uint8_t a, uint8_t b) {
  uint8_t f[FRAME_LEN] = { FRAME_START, cmd, a, b, 0 };
  f[FRAME_LEN - 1] = crc8(f, FRAME_LEN - 1);
  for (uint8_t attempt = 0; attempt < 2; attempt++) {
    Wire.beginTransmission(addr);
    Wire.write(f, FRAME_LEN);
    if (Wire.endTransmission() == 0) return true;
    i2cErrors++;
  }
  return false;
}

bool i2cReadReply(uint8_t addr, uint8_t *buf, uint8_t len) {
  uint8_t n = Wire.requestFrom(addr, len);
  if (n != len) {
    while (Wire.available()) Wire.read();
    i2cErrors++;
    return false;
  }
  for (uint8_t i = 0; i < len; i++) buf[i] = (uint8_t)Wire.read();
  if (buf[0] != STATUS_MAGIC || crc8(buf, len - 1) != buf[len - 1]) {
    i2cErrors++;
    return false;
  }
  return true;
}

// Returns true when the link has just come (back) online.
bool noteLink(Link &L, bool ok, const char *upMsg, const char *downMsg) {
  if (ok) {
    L.fails = 0;
    if (!L.online) { L.online = true; logEvent(upMsg); return true; }
  } else if (L.fails < 255) {
    L.fails++;
    if (L.online && L.fails >= LINK_FAIL_LIMIT) { L.online = false; logEvent(downMsg); }
  }
  return false;
}

bool carSend(uint8_t cmd) {
  bool ok = i2cWriteFrame(CAR_ADDR, cmd, 0, 0);
  if (noteLink(car.link, ok, "Car controller online", "Car controller LOST")) {
    driveCmd = 'S';                 // never resume motion after a reconnect
    driveOwnerIp = 0;
  }
  return ok;
}

bool armSend(uint8_t cmd, uint8_t a, uint8_t b) {
  bool ok = i2cWriteFrame(ARM_ADDR, cmd, a, b);
  if (noteLink(arm.link, ok, "Arm controller online", "Arm controller LOST")) {
    arm.resync = true;
  }
  return ok;
}

// Read the car status into 'car' (no side effects on the e-stop latch).
bool readCar() {
  uint8_t b[CAR_STATUS_LEN];
  bool ok = i2cReadReply(CAR_ADDR, b, CAR_STATUS_LEN);
  if (noteLink(car.link, ok, "Car controller online", "Car controller LOST")) {
    driveCmd = 'S';
    driveOwnerIp = 0;
  }
  if (!ok) return false;
  uint8_t prev = car.flags;
  car.motion = b[1];
  car.flags  = b[2];
  car.valid  = true;
  if ((b[2] & CF_FRESH) && !(prev & CF_FRESH)) logEvent("Car controller started / rebooted");
  if (b[2] & CF_BAD)      logEvent("Car controller rejected a corrupted frame");
  if ((b[2] & CF_TIMEOUT) && !(prev & CF_TIMEOUT)) logEvent("Car stopped by its comm timeout");
  return true;
}

void pollCar() {
  if (!readCar()) return;
  // Keep the car's e-stop latch identical to ours (NodeMCU is the authority)
  bool carLatched = car.flags & CF_ESTOP;
  if (estopLatched && !carLatched) carSend('E');
  if (!estopLatched && carLatched) carSend('U');
}

// Read the arm status into 'arm' (no side effects on the e-stop latch).
bool readArm() {
  uint8_t b[ARM_STATUS_LEN];
  bool ok = i2cReadReply(ARM_ADDR, b, ARM_STATUS_LEN);
  if (noteLink(arm.link, ok, "Arm controller online", "Arm controller LOST")) {
    arm.resync = true;
  }
  if (!ok) return false;
  uint8_t prev = arm.flags;
  bool wasValid = arm.valid;
  arm.flags = b[1];
  arm.err   = b[2];
  for (uint8_t j = 0; j < NUM_JOINTS; j++) {
    arm.cur[j] = b[3 + j];
    arm.tgt[j] = b[8 + j];
  }
  arm.valid = true;
  if ((b[1] & AF_FRESH) && (!wasValid || !(prev & AF_FRESH))) {
    logEvent("Arm controller started / rebooted");
    arm.limitsLoaded = false;
  }
  if (b[1] & AF_BAD)      logEvent("Arm controller rejected a corrupted frame");
  if (b[1] & AF_REJECTED) logEvent("Arm controller rejected a command");
  if ((b[1] & AF_COMM_LOST) && !(prev & AF_COMM_LOST)) logEvent("Arm reports comm loss: holding pose");
  return true;
}

void pollArm() {
  if (!readArm()) return;
  bool armLatched = arm.flags & AF_ESTOP;
  if (estopLatched && !armLatched) armSend('E', 0, 0);
  if (!estopLatched && armLatched) armSend('U', 0, 0);
}

bool loadArmLimits() {
  uint8_t mn[NUM_JOINTS], mx[NUM_JOINTS], hm[NUM_JOINTS];
  for (uint8_t j = 0; j < NUM_JOINTS; j++) {
    if (!armSend('Q', j, 0)) return false;
    delayMicroseconds(200);
    uint8_t b[ARM_LIMITS_LEN];
    if (!i2cReadReply(ARM_ADDR, b, ARM_LIMITS_LEN) || b[1] != j) return false;
    if (b[3] > 180 || b[2] > b[3] || b[4] < b[2] || b[4] > b[3]) return false;
    mn[j] = b[2]; mx[j] = b[3]; hm[j] = b[4];
  }
  memcpy(arm.minD, mn, NUM_JOINTS);
  memcpy(arm.maxD, mx, NUM_JOINTS);
  memcpy(arm.home, hm, NUM_JOINTS);
  arm.limitsLoaded = true;
  logEvent("Arm calibration limits loaded");
  return true;
}

void stopCar() {
  driveCmd = 'S';
  driveOwnerIp = 0;
  carSend(estopLatched ? 'E' : 'S');
  lastCarHbMs = millis();
}

void latchEstop(const char *reason) {
  estopLatched = true;
  estopReason = reason;
  driveCmd = 'S';
  driveOwnerIp = 0;
  carSend('E');
  carSend('E');                    // second copy in case the first was corrupted
  armSend('E', 0, 0);
  lastCarHbMs = millis();
}

// ------------------------------ HTTP ---------------------------------
void sendJson(int code, const String &body) {
  server.sendHeader("Cache-Control", "no-store");
  server.send(code, "application/json", body);
}

void sendError(int code, const char *msg) {
  String b = F("{\"ok\":false,\"err\":\"");
  b += msg;
  b += F("\"}");
  sendJson(code, b);
}

void sendOk(const String &extra) {
  String b = F("{\"ok\":true");
  b += extra;
  b += '}';
  sendJson(200, b);
}

void appendBool(String &s, const char *key, bool v) {
  s += ",\""; s += key; s += "\":"; s += v ? "true" : "false";
}

void appendArr(String &s, const char *key, const uint8_t *v) {
  s += ",\""; s += key; s += "\":[";
  for (uint8_t i = 0; i < NUM_JOINTS; i++) { if (i) s += ','; s += v[i]; }
  s += ']';
}

void handleRoot() {
  server.sendHeader("Cache-Control", "no-store");
  server.send_P(200, "text/html", DASHBOARD_HTML);
}

void handleStatus() {
  String s;
  s.reserve(900);
  s += F("{\"ok\":true");
  appendBool(s, "estop", estopLatched);
  s += F(",\"reason\":\""); s += estopReason; s += '"';
  s += F(",\"drive\":\"");  s += driveCmd;    s += '"';
  s += F(",\"uptime\":");   s += (unsigned long)(millis() / 1000);
  s += F(",\"clients\":");  s += WiFi.softAPgetStationNum();
  s += F(",\"i2cErr\":");   s += (unsigned long)i2cErrors;

  s += F(",\"car\":{\"addr\":8");
  appendBool(s, "online", car.link.online);
  appendBool(s, "valid", car.valid);
  s += F(",\"motion\":\""); s += (char)car.motion; s += '"';
  s += F(",\"flags\":");    s += car.flags;
  s += '}';

  s += F(",\"arm\":{\"addr\":9");
  appendBool(s, "online", arm.link.online);
  appendBool(s, "valid", arm.valid);
  appendBool(s, "limits", arm.limitsLoaded);
  s += F(",\"flags\":"); s += arm.flags;
  s += F(",\"err\":");   s += arm.err;
  appendArr(s, "cur",  arm.cur);
  appendArr(s, "tgt",  arm.tgt);
  appendArr(s, "min",  arm.minD);
  appendArr(s, "max",  arm.maxD);
  appendArr(s, "home", arm.home);
  s += '}';

  s += F(",\"ev\":[");
  uint32_t first = eventSeq >= EVENT_RING ? eventSeq - EVENT_RING + 1 : 1;
  bool comma = false;
  for (uint32_t q = first; q <= eventSeq; q++) {
    const Event &e = events[q % EVENT_RING];
    if (e.seq != q || !e.text) continue;
    if (comma) s += ',';
    s += '['; s += (unsigned long)e.seq; s += F(",\""); s += e.text; s += F("\"]");
    comma = true;
  }
  s += F("]}");
  sendJson(200, s);
}

void handleDrive() {
  String d = server.arg("d");
  if (d.length() != 1) { sendError(400, "Invalid direction"); return; }
  char c = d[0];
  if (c != 'F' && c != 'B' && c != 'L' && c != 'R' && c != 'S') {
    sendError(400, "Invalid direction");
    return;
  }
  uint32_t seq = 0;
  bool hasSeq = parseUInt(server.arg("q"), 0, 4000000000UL, seq);
  uint32_t ip = (uint32_t)server.client().remoteIP();
  uint32_t now = millis();

  if (c == 'S') {                 // anyone may always stop the car
    stopCar();
    lastStopIp = ip;
    lastStopSeq = hasSeq ? seq : 0;
    lastStopMs = now;
    sendOk(F(",\"drive\":\"S\""));
    return;
  }
  if (estopLatched)       { sendError(423, "Emergency stop active"); return; }
  if (!car.link.online)   { sendError(503, "Car controller offline"); return; }
  if (driveCmd != 'S' && driveOwnerIp != 0 && driveOwnerIp != ip) {
    sendError(409, "Another device is driving");
    return;
  }
  // A move that was sent before this client's last STOP but arrived after it
  if (hasSeq && ip == lastStopIp && seq < lastStopSeq &&
      now - lastStopMs < STALE_DRIVE_WINDOW_MS) {
    sendError(409, "Stale command ignored");
    return;
  }
  driveOwnerIp = ip;
  driveRefreshMs = now;
  if (c != driveCmd) {
    driveCmd = c;
    if (!carSend(c)) { stopCar(); sendError(502, "I2C write to car failed"); return; }
    lastCarHbMs = now;
  }
  String extra = F(",\"drive\":\"");
  extra += c;
  extra += '"';
  sendOk(extra);
}

void handleStop() {
  stopCar();
  logEvent("Stop all motors");
  sendOk(F(",\"drive\":\"S\""));
}

void handleServo() {
  uint32_t j, a;
  if (!parseUInt(server.arg("j"), 0, NUM_JOINTS - 1, j)) { sendError(400, "Invalid joint"); return; }
  if (!parseUInt(server.arg("a"), 0, 180, a))            { sendError(400, "Invalid angle"); return; }
  if (estopLatched)       { sendError(423, "Emergency stop active"); return; }
  if (!arm.link.online)   { sendError(503, "Arm controller offline"); return; }
  if (!arm.limitsLoaded)  { sendError(503, "Arm limits not loaded yet"); return; }
  if (a < arm.minD[j] || a > arm.maxD[j]) { sendError(400, "Angle outside joint limits"); return; }
  if (!armSend('A', (uint8_t)j, (uint8_t)a)) { sendError(502, "I2C write to arm failed"); return; }
  arm.tgt[j] = (uint8_t)a;
  String extra = F(",\"j\":");
  extra += j;
  extra += F(",\"a\":");
  extra += a;
  sendOk(extra);
}

void handleHome() {
  uint32_t j = 0xFF;
  if (server.hasArg("j") && !parseUInt(server.arg("j"), 0, NUM_JOINTS - 1, j)) {
    sendError(400, "Invalid joint");
    return;
  }
  if (estopLatched)       { sendError(423, "Emergency stop active"); return; }
  if (!arm.link.online)   { sendError(503, "Arm controller offline"); return; }
  if (!armSend('H', (uint8_t)j, 0)) { sendError(502, "I2C write to arm failed"); return; }
  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
    if (j == 0xFF || j == i) arm.tgt[i] = arm.home[i];
  }
  logEvent(j == 0xFF ? "Home all joints" : "Home single joint");
  sendOk("");
}

void handleEstop() {
  latchEstop("user");
  logEvent("EMERGENCY STOP activated");
  sendOk(F(",\"estop\":true"));
}

// Release the e-stop ONLY if both controllers confirm it.
// Preconditions: car online, arm online, arm limits loaded.
// Then 'U' is sent to both and their status is READ BACK; the NodeMCU latch
// is released only when both report the e-stop bit cleared. On any failure
// the system is re-latched (E sent to both again) and an error is returned,
// so the dashboard never enables motion on a partial unlock.
void handleReset() {
  if (!estopLatched) { sendOk(F(",\"estop\":false")); return; }
  if (!car.link.online)  { sendError(503, "Reset refused: car controller offline"); return; }
  if (!arm.link.online)  { sendError(503, "Reset refused: arm controller offline"); return; }
  if (!arm.limitsLoaded) { sendError(503, "Reset refused: arm limits not loaded yet"); return; }

  driveCmd = 'S';
  driveOwnerIp = 0;
  bool carSent = carSend('U');
  bool armSent = armSend('U', 0, 0);

  // Read back. The Unos apply 'U' in their main loop (microseconds), so a
  // few short retries are enough; worst case this handler blocks ~10 ms.
  bool carClear = false, armClear = false;
  for (uint8_t attempt = 0; attempt < 5 && !(carClear && armClear); attempt++) {
    delay(2);
    if (!carClear && readCar()) carClear = !(car.flags & CF_ESTOP);
    if (!armClear && readArm()) armClear = !(arm.flags & AF_ESTOP);
  }

  if (carSent && armSent && carClear && armClear) {
    estopLatched = false;
    estopReason = "";
    lastCarHbMs = millis();
    logEvent("E-stop released: both controllers confirmed");
    sendOk(F(",\"estop\":false,\"carAck\":true,\"armAck\":true"));
    return;
  }

  // Not confirmed: stay locked and make sure both controllers are latched.
  latchEstop("reset_failed");
  logEvent("Reset FAILED: unlock not confirmed, system re-locked");
  const char *why = !carSent  ? "Reset failed: unlock could not be sent to car" :
                    !armSent  ? "Reset failed: unlock could not be sent to arm" :
                    !carClear ? "Reset failed: car did not confirm unlock" :
                                "Reset failed: arm did not confirm unlock";
  sendError(502, why);
}

void handleNotFound() {
  sendError(404, "Not found");
}

// ------------------------------- Setup -------------------------------
void setup() {
  Serial.begin(115200);
  Serial.println();
  Serial.println(F("NodeMCU_ESP8266 robot controller starting"));

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);      // LED on during boot

  // I2C first, so the car is told to stop as early as possible
  i2cBusRecover();                 // also calls i2cInit()
  carSend(START_LOCKED ? 'E' : 'S');
  if (START_LOCKED) armSend('E', 0, 0);   // arm holds its pose until unlocked

  WiFi.persistent(false);          // do not write Wi-Fi config to flash every boot
  WiFi.mode(WIFI_AP);
  IPAddress apIp(192, 168, 4, 1), mask(255, 255, 255, 0);
  WiFi.softAPConfig(apIp, apIp, mask);
  bool apOk = WiFi.softAP(AP_SSID, AP_PASS, AP_CHANNEL, false, AP_MAX_CLIENTS);
  Serial.printf("Access point %s: %s  IP %s\n", AP_SSID, apOk ? "started" : "FAILED",
                WiFi.softAPIP().toString().c_str());

  server.on("/",           HTTP_GET,  handleRoot);
  server.on("/api/status", HTTP_GET,  handleStatus);
  server.on("/api/drive",  HTTP_POST, handleDrive);
  server.on("/api/stop",   HTTP_POST, handleStop);
  server.on("/api/servo",  HTTP_POST, handleServo);
  server.on("/api/home",   HTTP_POST, handleHome);
  server.on("/api/estop",  HTTP_POST, handleEstop);
  server.on("/api/reset",  HTTP_POST, handleReset);
  server.onNotFound(handleNotFound);
  server.begin();

  logEvent(START_LOCKED ? "Boot complete: system LOCKED, hold RESET to arm"
                        : "Boot complete");
}

// -------------------------------- Loop -------------------------------
void loop() {
  server.handleClient();
  uint32_t now = millis();

  // Layer 2 safety: browser stopped refreshing the held direction
  if (driveCmd != 'S' && now - driveRefreshMs > DRIVE_KEEPALIVE_MS) {
    stopCar();
    logEvent("Drive stopped: browser keep-alive lost");
  }

  // Heartbeat to the car (its own 500 ms watchdog relies on this)
  if (now - lastCarHbMs >= CAR_HEARTBEAT_MS) {
    lastCarHbMs = now;
    carSend(estopLatched ? 'E' : (uint8_t)driveCmd);
  }

  // Status polling, alternating between the two controllers
  if (now - lastPollMs >= STATUS_POLL_MS) {
    lastPollMs = now;
    if (pollArmNext) pollArm(); else pollCar();
    pollArmNext = !pollArmNext;
  }

  // Arm (re)connected: reload calibration, re-apply e-stop
  if (arm.link.online && (arm.resync || !arm.limitsLoaded) &&
      now - lastLimitTryMs >= 1000) {
    lastLimitTryMs = now;
    if (arm.resync) {
      arm.resync = false;
      arm.limitsLoaded = false;
      if (estopLatched) armSend('E', 0, 0);
    }
    loadArmLimits();
  }

  // Both controllers silent: try to un-stick the bus
  if (!car.link.online && !arm.link.online && now - lastRecoverMs >= BUS_RECOVER_MS) {
    lastRecoverMs = now;
    i2cBusRecover();
  }

  // LED: fast blink = e-stop/locked, slow blink = running, solid = no controllers
  bool ledOn;
  if (!car.link.online && !arm.link.online) ledOn = true;
  else if (estopLatched) ledOn = (now / 125) % 2;
  else ledOn = (now % 1000) < 80;
  digitalWrite(LED_PIN, ledOn ? LOW : HIGH);
}
