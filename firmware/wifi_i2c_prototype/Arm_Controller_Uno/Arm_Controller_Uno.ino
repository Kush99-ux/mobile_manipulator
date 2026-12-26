/*
 * =====================================================================
 *  Arm_Controller_Uno.ino  —  Arduino Uno #2  (I2C slave address 0x09)
 *  Project : ROBOTIC MANIPULATOR  (2WD car + 5-servo arm)
 *  Board   : Arduino Uno (ATmega328P), Arduino AVR core 1.8.x
 *  Library : Servo (bundled with Arduino IDE), Wire, EEPROM (built in)
 * =====================================================================
 *
 *  WIRING (matches the original working arm sketch)
 *    Base -> D3   Shoulder -> D11   Elbow -> D6   Wrist -> D9   Gripper -> D10
 *    Startup / home pose: Base 45°, Shoulder 90°, Elbow 90°, Wrist 0°, Gripper 0°
 *    Servo red  wires -> external regulated 5V (arm buck converter) — NOT Uno 5V
 *    Servo brown/black -> external supply GND ; supply GND -> Uno GND
 *    I2C: A4 = SDA, A5 = SCL  -> 5V (HV) side of the I2C level shifter
 *
 *  NOTE: the Servo library uses Timer1, which disables analogWrite() on
 *  D9 and D10. That is fine here because D9/D10 are servo pins.
 *  D11 is also the ICSP MOSI line: the shoulder may twitch only if this
 *  Uno is ever programmed through the ICSP header (not via USB).
 *
 *  >>> CALIBRATION: edit the JOINTS[] table below. <<<
 *  Pins and home angles are taken from the original sketch. The 0..180
 *  min/max values are provisional (the original accepted 0..180) and
 *  must be narrowed per joint after physical calibration.
 *
 *  I2C PROTOCOL (master = NodeMCU)
 *    Write frame, 5 bytes: [0xA5][CMD][ARG1][ARG2][CRC8 of bytes 0..3]
 *      'A' j  deg   set target angle of joint j (0..4) — validated
 *      'H' j  0     home joint j, or all joints when j = 0xFF
 *      'E' 0  0     emergency stop: freeze every joint where it is (latched)
 *      'U' 0  0     unlock emergency stop (no motion by itself)
 *      'Q' j  0     select joint j for the next read (limits reply)
 *      'P' 0  0     ping / keep-alive
 *    Read reply (default) — STATUS, 14 bytes:
 *      [0x5A][FLAGS][ERR][cur0..cur4][tgt0..tgt4][CRC8 of bytes 0..12]
 *    Read reply after 'Q' — LIMITS, 6 bytes (one read only):
 *      [0x5A][j][min][max][home][CRC8 of bytes 0..4]
 *    FLAGS bit0 e-stop latched     bit1 communication lost (holding)
 *          bit2 bad frame since last read
 *          bit3 command rejected since last read (see ERR)
 *          bit4 a joint is moving  bit5 all servos attached
 *          bit6 start pose restored from EEPROM
 *          bit7 fresh boot (no valid command received yet)
 *    ERR   last error code: 0 none, 1 bad frame, 2 bad joint,
 *          3 angle outside limits, 4 locked by e-stop, 5 unknown command,
 *          6 command queue overflow
 *
 *  SAFETY / BEHAVIOUR
 *    - Every target is checked against the joint's calibrated min/max;
 *      out-of-range commands are REJECTED (not clamped) and reported.
 *    - Joints move toward their targets at a limited speed (non-blocking),
 *      so a large slider jump never slams a servo.
 *    - Boot: starts at the home (startup) pose. Optionally (RESTORE_FROM_EEPROM
 *      = true) the last saved pose is used instead, if it was saved with the
 *      same JOINTS[] configuration. Signal pins are held LOW (no pulses)
 *      until attach. Servos are attached one at a time, 400 ms apart; each
 *      servo's FIRST pulse is its start angle (attach + first write happen
 *      with interrupts disabled — see loop()). The speed ramp does NOT
 *      apply to that first pulse: hobby servos have no position feedback,
 *      so a servo resting away from its start angle moves there at its own
 *      full speed. Place the arm near the start pose before powering it.
 *    - Communication loss (> COMM_LOST_MS): the arm HOLDS its current pose.
 *      It does not go limp (it could drop a load) and does not go home.
 *    - E-stop: an I2C 'E' is applied inside the I2C interrupt (never queued):
 *      it latches immediately, freezes every target at its current commanded
 *      angle and discards older queued commands. Moves are refused until 'U'.
 *
 *  BENCH TEST (USB serial, 115200 baud, line ending "Newline"):
 *    BASE:90  SHOULDER:45  ELBOW:120  WRIST:90  GRIPPER:30
 *    HOME   ESTOP   UNLOCK   STATUS   LIMITS   CLEARPOSE (erase saved pose)
 *
 *  STATUS "cur" angles are the angles currently COMMANDED to each servo
 *  (after speed ramping). There are no joint encoders: they are not
 *  measurements of the real joint position.
 * =====================================================================
 */

#include <Arduino.h>
#include <Wire.h>
#include <Servo.h>
#include <EEPROM.h>

// ------------------------- Configuration -----------------------------
const uint8_t I2C_ADDRESS = 0x09;
const uint8_t NUM_JOINTS  = 5;

struct JointConfig {
  const char *name;     // serial command name
  uint8_t pin;          // signal pin
  uint8_t minDeg;       // lowest allowed command (software limit)
  uint8_t maxDeg;       // highest allowed command (software limit)
  uint8_t homeDeg;      // safe home pose (must be within min..max)
  bool    invert;       // true: 0° and 180° are swapped for this servo
  uint16_t minUs;       // pulse width at 0°   (Servo library default 544)
  uint16_t maxUs;       // pulse width at 180° (Servo library default 2400)
  uint8_t stepDeg;      // degrees moved per motion tick (speed)
};

// Pins and home (startup) angles come from the ORIGINAL working arm sketch:
//   Base D3 @45°, Shoulder D11 @90°, Elbow D6 @90°, Wrist D9 @0°, Gripper D10 @0°
// min/max = 0..180 are PROVISIONAL software limits (the original sketch
// accepted 0..180). They are NOT verified mechanical limits: every joint
// still needs physical calibration (see README, test stage E).
// Index order (0..4) is fixed: it is the joint number used by the I2C 'A'
// command and by the dashboard sliders. Do not reorder the rows.
//                 name        pin min max home invert minUs maxUs step
JointConfig JOINTS[NUM_JOINTS] = {
  { "BASE",      3,   0, 180,  45, false, 544, 2400, 1 },   // joint 0
  { "SHOULDER", 11,   0, 180,  90, false, 544, 2400, 1 },   // joint 1
  { "ELBOW",     6,   0, 180,  90, false, 544, 2400, 1 },   // joint 2
  { "WRIST",     9,   0, 180,   0, false, 544, 2400, 1 },   // joint 3
  { "GRIPPER",  10,   0, 180,   0, false, 544, 2400, 1 },   // joint 4
};

// 1 degree every 15 ms = the original sketch's "delay(15) per degree" speed,
// but done without blocking. Raise stepDeg in JOINTS[] to move faster.
const uint16_t MOTION_TICK_MS      = 15;
const uint16_t ATTACH_STAGGER_MS   = 400;   // delay between attaching servos

// ---- EEPROM pose memory -------------------------------------------------
// RESTORE_FROM_EEPROM = false (DEFAULT, use during testing/calibration):
//   Automatic pose restore at boot and automatic pose saving are both
//   DISABLED. Every boot starts at the home (startup) pose in JOINTS[] — an
//   old saved pose can never override it. EEPROM is still WRITTEN by the
//   explicit erase actions below (CLEARPOSE / CLEAR_EEPROM_POSE_ON_BOOT).
// RESTORE_FROM_EEPROM = true:
//   On boot the last saved pose is used IF the record is valid AND was saved
//   with exactly the same JOINTS[] pins/limits/home/pulse settings;
//   otherwise the home pose is used. The pose is saved only after the arm
//   has been still for EEPROM_SAVE_IDLE_MS, and only changed bytes are
//   written (EEPROM.update), so normal movement does not wear the EEPROM.
const bool     RESTORE_FROM_EEPROM = false;
// Explicit erase actions (work whatever RESTORE_FROM_EEPROM is set to; each
// invalidates the record by writing 0xFF to its first byte, using
// EEPROM.update so the cell is only written if it is not already 0xFF):
//   - serial command CLEARPOSE
//   - CLEAR_EEPROM_POSE_ON_BOOT = true  -> erase at every boot
const bool     CLEAR_EEPROM_POSE_ON_BOOT = false;
const uint16_t EEPROM_SAVE_IDLE_MS = 3000;  // save pose after 3 s without motion
const unsigned long COMM_LOST_MS   = 3000;  // master silent -> hold pose

// ---------------------------- Protocol -------------------------------
const uint8_t FRAME_START  = 0xA5;
const uint8_t FRAME_LEN    = 5;
const uint8_t STATUS_MAGIC = 0x5A;
const uint8_t STATUS_LEN   = 14;
const uint8_t LIMITS_LEN   = 6;

const uint8_t CMD_ANGLE  = 'A';
const uint8_t CMD_HOME   = 'H';
const uint8_t CMD_ESTOP  = 'E';
const uint8_t CMD_UNLOCK = 'U';
const uint8_t CMD_QUERY  = 'Q';
const uint8_t CMD_PING   = 'P';
const uint8_t ALL_JOINTS = 0xFF;

const uint8_t AF_ESTOP     = 0x01;
const uint8_t AF_COMM_LOST = 0x02;
const uint8_t AF_BAD_FRAME = 0x04;
const uint8_t AF_REJECTED  = 0x08;
const uint8_t AF_MOVING    = 0x10;
const uint8_t AF_ATTACHED  = 0x20;
const uint8_t AF_RESTORED  = 0x40;
const uint8_t AF_FRESH     = 0x80;

const uint8_t ERR_NONE = 0, ERR_BAD_FRAME = 1, ERR_BAD_JOINT = 2,
              ERR_RANGE = 3, ERR_LOCKED = 4, ERR_UNKNOWN = 5, ERR_OVERFLOW = 6;

// EEPROM layout (version 2):
//   [0]=magic [1]=version [2]=config fingerprint [3..7]=angles [8]=crc8 of [0..7]
// The fingerprint is a CRC of the JOINTS[] pins/limits/home/invert/pulses,
// so a pose saved by an older configuration (e.g. the first generated
// firmware with shoulder on D5 and home 90°) is automatically ignored.
const int     EE_BASE    = 0;
const uint8_t EE_MAGIC   = 0x4D;
const uint8_t EE_VERSION = 2;
const uint8_t EE_LEN     = 9;

// ------------------------------ State --------------------------------
struct Frame { uint8_t cmd, a, b; };
const uint8_t QUEUE_SIZE = 8;   // power of two

Servo servos[NUM_JOINTS];

volatile uint8_t curDeg[NUM_JOINTS];      // angle currently written to the servo
volatile uint8_t tgtDeg[NUM_JOINTS];      // commanded target
volatile Frame   queue[QUEUE_SIZE];
volatile uint8_t qHead = 0, qTail = 0;
volatile unsigned long lastRxMs = 0;      // last valid frame OR status read
volatile bool    badFrameFlag = false;
volatile bool    rejectedFlag = false;
volatile uint8_t lastError = ERR_NONE;
volatile uint8_t statusFlags = AF_FRESH;
volatile bool    limitsReplyPending = false;
volatile uint8_t queryJoint = 0;

volatile bool    estopLatched = false;   // written by the I2C ISR and the loop
bool commLost = false;
bool freshBoot = true;
bool restoredFromEeprom = false;
bool attached[NUM_JOINTS] = { false, false, false, false, false };
uint8_t attachCount = 0;
unsigned long nextAttachMs = 0;
unsigned long lastTickMs = 0;
bool poseDirty = false;
unsigned long lastMotionMs = 0;

char serialLine[24];
uint8_t serialLen = 0;

// ---------------------------- Utilities ------------------------------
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

// Logical angle -> pulse width, honouring inversion and per-joint calibration
uint16_t angleToUs(uint8_t j, uint8_t deg) {
  uint8_t phys = JOINTS[j].invert ? (uint8_t)(180 - deg) : deg;
  return (uint16_t)map(phys, 0, 180, JOINTS[j].minUs, JOINTS[j].maxUs);
}

void writeServo(uint8_t j, uint8_t deg) {
  servos[j].writeMicroseconds(angleToUs(j, deg));
}

void validateConfig() {
  for (uint8_t j = 0; j < NUM_JOINTS; j++) {
    JointConfig &c = JOINTS[j];
    bool bad = false;
    if (c.maxDeg > 180) { c.maxDeg = 180; bad = true; }
    if (c.minDeg > c.maxDeg) { c.minDeg = c.maxDeg; bad = true; }
    if (c.homeDeg < c.minDeg) { c.homeDeg = c.minDeg; bad = true; }
    if (c.homeDeg > c.maxDeg) { c.homeDeg = c.maxDeg; bad = true; }
    if (c.stepDeg == 0) { c.stepDeg = 1; bad = true; }
    if (c.minUs >= c.maxUs) { c.minUs = 544; c.maxUs = 2400; bad = true; }
    if (bad) {
      Serial.print(F("WARNING: JOINTS[] entry corrected for "));
      Serial.println(c.name);
    }
  }
}

// CRC of every JOINTS[] field that affects where a servo physically goes
uint8_t configFingerprint() {
  uint8_t crc = 0;
  for (uint8_t j = 0; j < NUM_JOINTS; j++) {
    const JointConfig &c = JOINTS[j];
    uint8_t f[9] = { c.pin, c.minDeg, c.maxDeg, c.homeDeg, (uint8_t)c.invert,
                     (uint8_t)(c.minUs & 0xFF), (uint8_t)(c.minUs >> 8),
                     (uint8_t)(c.maxUs & 0xFF), (uint8_t)(c.maxUs >> 8) };
    crc ^= crc8(f, sizeof(f));
    crc = (uint8_t)((crc << 1) | (crc >> 7));   // order-sensitive mix
  }
  return crc;
}

bool loadPose(uint8_t *out) {
  uint8_t buf[EE_LEN];
  for (uint8_t i = 0; i < EE_LEN; i++) buf[i] = EEPROM.read(EE_BASE + i);
  if (buf[0] != EE_MAGIC || buf[1] != EE_VERSION) return false;   // empty / old layout
  if (crc8(buf, EE_LEN - 1) != buf[EE_LEN - 1]) return false;     // corrupted
  if (buf[2] != configFingerprint()) return false;                // saved by other JOINTS[]
  for (uint8_t j = 0; j < NUM_JOINTS; j++) {
    uint8_t a = buf[3 + j];
    if (a < JOINTS[j].minDeg || a > JOINTS[j].maxDeg) return false;
    out[j] = a;
  }
  return true;
}

void savePose() {
  uint8_t buf[EE_LEN];
  buf[0] = EE_MAGIC;
  buf[1] = EE_VERSION;
  buf[2] = configFingerprint();
  for (uint8_t j = 0; j < NUM_JOINTS; j++) buf[3 + j] = curDeg[j];
  buf[EE_LEN - 1] = crc8(buf, EE_LEN - 1);
  for (uint8_t i = 0; i < EE_LEN; i++) EEPROM.update(EE_BASE + i, buf[i]); // writes only changed bytes
}

// Invalidate the saved pose: writes 0xFF to the magic byte (EEPROM.update:
// at most one cell written, and only if it is not already 0xFF). This IS an
// EEPROM write even when RESTORE_FROM_EEPROM = false. Next boot: home pose.
void clearSavedPose() {
  EEPROM.update(EE_BASE, 0xFF);
}

// Hold every joint at its current commanded angle. Caller must have
// interrupts disabled (it is called from the I2C ISR and from noInterrupts()
// sections in the loop). Only 5 byte copies: safe inside an ISR.
void freezeAllUnsafe() {
  for (uint8_t j = 0; j < NUM_JOINTS; j++) tgtDeg[j] = curDeg[j];
}

void freezeAll() {
  noInterrupts();
  freezeAllUnsafe();
  interrupts();
}

// Latch the e-stop and freeze targets. Caller must have interrupts disabled.
void latchEstopAndFreeze() {
  estopLatched = true;
  freezeAllUnsafe();
}

void reject(uint8_t err) {
  lastError = err;
  rejectedFlag = true;
}

// Execute one validated command. Returns true if accepted.
bool handleCommand(uint8_t cmd, uint8_t a, uint8_t b) {
  switch (cmd) {
    // For A and H the e-stop check and the target write happen with
    // interrupts disabled, so an e-stop arriving in the I2C interrupt can
    // never be followed by a stale target write from here.
    case CMD_ANGLE: {
      if (a >= NUM_JOINTS)                                   { reject(ERR_BAD_JOINT); return false; }
      if (b < JOINTS[a].minDeg || b > JOINTS[a].maxDeg)       { reject(ERR_RANGE);     return false; }
      noInterrupts();
      bool locked = estopLatched;
      if (!locked) tgtDeg[a] = b;
      interrupts();
      if (locked)                                            { reject(ERR_LOCKED);    return false; }
      poseDirty = true;
      return true;
    }

    case CMD_HOME: {
      if (a != ALL_JOINTS && a >= NUM_JOINTS)  { reject(ERR_BAD_JOINT); return false; }
      noInterrupts();
      bool locked = estopLatched;
      if (!locked) {
        for (uint8_t j = 0; j < NUM_JOINTS; j++) {
          if (a == ALL_JOINTS || a == j) tgtDeg[j] = JOINTS[j].homeDeg;
        }
      }
      interrupts();
      if (locked)                              { reject(ERR_LOCKED);    return false; }
      poseDirty = true;
      return true;
    }

    case CMD_ESTOP:               // serial console path (I2C e-stop is handled in the ISR)
      noInterrupts();
      latchEstopAndFreeze();
      interrupts();
      return true;

    case CMD_UNLOCK:
      // I2C unlocks are applied atomically in loop() at dequeue time; this
      // path is used by the serial console.
      noInterrupts();
      estopLatched = false;       // targets already equal current: no motion
      interrupts();
      return true;

    case CMD_PING:
      return true;

    default:
      reject(ERR_UNKNOWN);
      return false;
  }
}

// ---------------------- I2C interrupt handlers -----------------------
void onI2CReceive(int count) {
  uint8_t buf[FRAME_LEN];
  uint8_t n = 0;
  while (Wire.available()) {
    uint8_t c = Wire.read();
    if (n < FRAME_LEN) buf[n] = c;
    n++;
  }
  (void)count;
  if (n != FRAME_LEN || buf[0] != FRAME_START ||
      crc8(buf, FRAME_LEN - 1) != buf[FRAME_LEN - 1]) {
    badFrameFlag = true;
    lastError = ERR_BAD_FRAME;
    return;
  }
  lastRxMs = millis();

  // E-STOP has priority: applied right here, never queued, so a full queue
  // cannot reject it. All commands still waiting in the queue were sent
  // BEFORE this e-stop, so they are discarded — in particular an older
  // 'U' (unlock) must not release the e-stop after it has been latched.
  // (Interrupts are already disabled inside this callback; the loop only
  // touches qTail inside noInterrupts() blocks, so this is race-free.)
  if (buf[1] == CMD_ESTOP) {
    latchEstopAndFreeze();
    qTail = qHead;                  // flush pending commands
    return;
  }

  if (buf[1] == CMD_QUERY) {        // must be ready before the master's read
    if (buf[2] < NUM_JOINTS) {
      queryJoint = buf[2];
      limitsReplyPending = true;
    } else {
      reject(ERR_BAD_JOINT);
    }
    return;
  }

  uint8_t next = (qHead + 1) & (QUEUE_SIZE - 1);
  if (next == qTail) {              // full: drop and report
    reject(ERR_OVERFLOW);
    return;
  }
  queue[qHead].cmd = buf[1];
  queue[qHead].a = buf[2];
  queue[qHead].b = buf[3];
  qHead = next;
}

void onI2CRequest() {
  lastRxMs = millis();              // a status poll also proves the master is alive
  if (limitsReplyPending) {
    limitsReplyPending = false;
    uint8_t j = queryJoint;
    uint8_t s[LIMITS_LEN];
    s[0] = STATUS_MAGIC;
    s[1] = j;
    s[2] = JOINTS[j].minDeg;
    s[3] = JOINTS[j].maxDeg;
    s[4] = JOINTS[j].homeDeg;
    s[5] = crc8(s, LIMITS_LEN - 1);
    Wire.write(s, LIMITS_LEN);
    return;
  }
  uint8_t s[STATUS_LEN];
  s[0] = STATUS_MAGIC;
  // The e-stop bit is taken live from estopLatched (not from the loop's
  // last snapshot) so the master sees a latch/unlock immediately.
  s[1] = (statusFlags & (uint8_t)~AF_ESTOP) | (estopLatched ? AF_ESTOP : 0) |
         (badFrameFlag ? AF_BAD_FRAME : 0) | (rejectedFlag ? AF_REJECTED : 0);
  s[2] = lastError;
  for (uint8_t j = 0; j < NUM_JOINTS; j++) {
    s[3 + j] = curDeg[j];
    s[8 + j] = tgtDeg[j];
  }
  s[STATUS_LEN - 1] = crc8(s, STATUS_LEN - 1);
  Wire.write(s, STATUS_LEN);
  badFrameFlag = false;
  rejectedFlag = false;
}

// --------------------------- Serial console --------------------------
void printStatus() {
  Serial.print(F("estop=")); Serial.print(estopLatched);
  Serial.print(F(" commLost=")); Serial.print(commLost);
  Serial.print(F(" attached=")); Serial.print(attachCount);
  Serial.print(F(" err=")); Serial.println(lastError);
  for (uint8_t j = 0; j < NUM_JOINTS; j++) {
    Serial.print(F("  ")); Serial.print(JOINTS[j].name);
    Serial.print(F(" cur=")); Serial.print(curDeg[j]);
    Serial.print(F(" tgt=")); Serial.println(tgtDeg[j]);
  }
}

void printLimits() {
  for (uint8_t j = 0; j < NUM_JOINTS; j++) {
    Serial.print(F("  ")); Serial.print(JOINTS[j].name);
    Serial.print(F(" pin=D")); Serial.print(JOINTS[j].pin);
    Serial.print(F(" min=")); Serial.print(JOINTS[j].minDeg);
    Serial.print(F(" max=")); Serial.print(JOINTS[j].maxDeg);
    Serial.print(F(" home=")); Serial.println(JOINTS[j].homeDeg);
  }
}

void runSerialLine(char *line) {
  for (char *p = line; *p; p++) *p = (char)toupper(*p);

  if (!strcmp(line, "HOME"))   { if (handleCommand(CMD_HOME, ALL_JOINTS, 0)) Serial.println(F("OK home")); else Serial.println(F("ERR locked")); return; }
  if (!strcmp(line, "ESTOP"))  { handleCommand(CMD_ESTOP, 0, 0);  Serial.println(F("OK estop (frozen)")); return; }
  if (!strcmp(line, "UNLOCK")) { handleCommand(CMD_UNLOCK, 0, 0); Serial.println(F("OK unlocked")); return; }
  if (!strcmp(line, "STATUS")) { printStatus(); return; }
  if (!strcmp(line, "LIMITS")) { printLimits(); return; }
  if (!strcmp(line, "CLEARPOSE")) {
    clearSavedPose();
    poseDirty = false;
    Serial.println(F("OK saved pose erased; next boot starts at the home pose"));
    if (RESTORE_FROM_EEPROM) Serial.println(F("   (it will be saved again after the arm next moves and rests)"));
    return;
  }

  char *colon = strchr(line, ':');
  if (colon) {
    *colon = '\0';
    const char *num = colon + 1;
    bool digits = (*num != '\0') && strlen(num) <= 3;
    for (const char *p = num; *p && digits; p++) if (!isdigit(*p)) digits = false;
    for (uint8_t j = 0; j < NUM_JOINTS; j++) {
      if (!strcmp(line, JOINTS[j].name)) {
        if (!digits) { Serial.println(F("ERR angle must be 0..180")); return; }
        int deg = atoi(num);
        if (deg > 255 || !handleCommand(CMD_ANGLE, j, (uint8_t)deg)) {
          Serial.print(F("ERR rejected, code ")); Serial.println(lastError);
        } else {
          Serial.print(F("OK ")); Serial.print(JOINTS[j].name);
          Serial.print(F(" -> ")); Serial.println(deg);
        }
        return;
      }
    }
  }
  Serial.println(F("ERR unknown. Use BASE:90, SHOULDER:90, ELBOW:90, WRIST:90, GRIPPER:90, HOME, ESTOP, UNLOCK, STATUS, LIMITS, CLEARPOSE"));
}

void pollSerial() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (serialLen > 0) {
        serialLine[serialLen] = '\0';
        noInterrupts(); lastRxMs = millis(); interrupts();
        commLost = false;
        freshBoot = false;
        runSerialLine(serialLine);
      }
      serialLen = 0;
    } else if (serialLen < sizeof(serialLine) - 1) {
      serialLine[serialLen++] = c;
    }
  }
}

// ------------------------------- Setup -------------------------------
void setup() {
  Serial.begin(115200);
  validateConfig();

  // Drive every servo signal pin LOW until its servo is attached: no pulses
  // means the servo is not commanded (instead of a floating input that can
  // pick up noise). Before setup() runs — during reset and the ~1 s USB
  // bootloader wait — the pins are floating inputs; that cannot be changed
  // in software (an optional 10 kΩ pull-down per signal wire would).
  for (uint8_t j = 0; j < NUM_JOINTS; j++) {
    digitalWrite(JOINTS[j].pin, LOW);
    pinMode(JOINTS[j].pin, OUTPUT);
  }

  // Choose the start pose: last saved pose (only if enabled and valid) or home.
  if (CLEAR_EEPROM_POSE_ON_BOOT) clearSavedPose();
  uint8_t start[NUM_JOINTS];
  restoredFromEeprom = RESTORE_FROM_EEPROM && loadPose(start);
  for (uint8_t j = 0; j < NUM_JOINTS; j++) {
    if (!restoredFromEeprom) start[j] = JOINTS[j].homeDeg;
    curDeg[j] = start[j];
    tgtDeg[j] = start[j];
    // No servo.write*() here: the servo's first pulse is set atomically
    // together with attach() in loop() (see "Attach servos" there).
  }

  Wire.begin(I2C_ADDRESS);
  Wire.onReceive(onI2CReceive);
  Wire.onRequest(onI2CRequest);

  nextAttachMs = millis() + 200;    // let the servo rail settle first
  Serial.print(F("Arm_Controller_Uno ready, I2C 0x09. EEPROM pose memory "));
  Serial.print(RESTORE_FROM_EEPROM ? F("ENABLED") : F("DISABLED"));
  Serial.print(F(". Start pose from "));
  Serial.println(restoredFromEeprom ? F("EEPROM") : F("HOME (startup pose)"));
  printLimits();
}

// ------------------------------- Loop --------------------------------
void loop() {
  unsigned long now = millis();

  // 1) Attach servos one at a time (limits inrush current on the 5V rail)
  //
  // FIRST-PULSE GUARANTEE: attach() and the first writeMicroseconds() run
  // with interrupts disabled. The Servo library only generates pulses from
  // its Timer1 interrupt, so it cannot emit a pulse for this channel until
  // interrupts are re-enabled — by which time the channel already holds
  // this joint's start angle, computed with the joint's own minUs/maxUs
  // (attach() sets the clamping range first). This does not rely on the
  // undocumented behaviour of writing before attach(), and it never emits
  // the library's 1500 us default. The critical section is a few tens of
  // microseconds; I2C is safe because the TWI hardware stretches the clock.
  if (attachCount < NUM_JOINTS && (long)(now - nextAttachMs) >= 0) {
    uint8_t j = attachCount;
    uint8_t startDeg = curDeg[j];
    noInterrupts();
    servos[j].attach(JOINTS[j].pin, JOINTS[j].minUs, JOINTS[j].maxUs);
    writeServo(j, startDeg);
    interrupts();
    attached[j] = true;
    attachCount++;
    nextAttachMs = now + ATTACH_STAGGER_MS;
    Serial.print(F("attached ")); Serial.println(JOINTS[j].name);
  }

  // 2) Execute queued I2C commands
  while (true) {
    Frame f;
    bool have = false;
    bool unlockApplied = false;
    noInterrupts();
    if (qTail != qHead) {
      f.cmd = queue[qTail].cmd;
      f.a = queue[qTail].a;
      f.b = queue[qTail].b;
      qTail = (qTail + 1) & (QUEUE_SIZE - 1);
      have = true;
      // An unlock is applied inside the same critical section as the
      // dequeue, so an e-stop arriving afterwards always wins.
      if (f.cmd == CMD_UNLOCK) { estopLatched = false; unlockApplied = true; }
    }
    interrupts();
    if (!have) break;
    freshBoot = false;
    commLost = false;
    if (!unlockApplied) handleCommand(f.cmd, f.a, f.b);
  }

  pollSerial();

  // 3) Communication watchdog: hold the current pose if the master is silent
  noInterrupts();
  unsigned long lastRx = lastRxMs;
  interrupts();
  now = millis();
  if (!commLost && !freshBoot && (now - lastRx > COMM_LOST_MS)) {
    commLost = true;
    freezeAll();
    Serial.println(F("COMM LOST: holding current pose"));
  } else if (commLost && (now - lastRx <= COMM_LOST_MS)) {
    commLost = false;               // master is polling again
  }

  // 4) Rate-limited motion toward the targets (non-blocking)
  bool moving = false;
  if (now - lastTickMs >= MOTION_TICK_MS) {
    lastTickMs = now;
    for (uint8_t j = 0; j < NUM_JOINTS; j++) {
      if (!attached[j]) continue;
      // Read target, step and store as one atomic unit so an e-stop freeze
      // (tgt = cur) in the ISR cannot be undone by a step computed from an
      // older target.
      uint8_t s = JOINTS[j].stepDeg;
      noInterrupts();
      uint8_t c = curDeg[j], t = tgtDeg[j];
      bool step = (c != t);
      if (step) {
        if (c < t) c = (t - c > s) ? (uint8_t)(c + s) : t;
        else       c = (c - t > s) ? (uint8_t)(c - s) : t;
        curDeg[j] = c;
      }
      interrupts();
      if (!step) continue;
      writeServo(j, c);
      moving = true;
    }
    if (moving) lastMotionMs = now;
  } else {
    for (uint8_t j = 0; j < NUM_JOINTS; j++) if (curDeg[j] != tgtDeg[j]) moving = true;
  }

  // 5) Persist the pose after the arm has been still for a while
  if (RESTORE_FROM_EEPROM && poseDirty && !moving &&
      attachCount == NUM_JOINTS && now - lastMotionMs >= EEPROM_SAVE_IDLE_MS) {
    savePose();
    poseDirty = false;
  }

  // 6) Publish status flags for the next I2C read
  uint8_t fl = 0;
  if (estopLatched)               fl |= AF_ESTOP;
  if (commLost)                   fl |= AF_COMM_LOST;
  if (moving)                     fl |= AF_MOVING;
  if (attachCount == NUM_JOINTS)  fl |= AF_ATTACHED;
  if (restoredFromEeprom)         fl |= AF_RESTORED;
  if (freshBoot)                  fl |= AF_FRESH;
  statusFlags = fl;
}
