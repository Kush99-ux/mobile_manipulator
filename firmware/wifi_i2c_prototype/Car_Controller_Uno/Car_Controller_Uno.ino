/*
 * =====================================================================
 *  Car_Controller_Uno.ino  —  Arduino Uno #1  (I2C slave address 0x08)
 *  Project : ROBOTIC MANIPULATOR  (2WD car + 5-servo arm)
 *  Board   : Arduino Uno (ATmega328P), Arduino AVR core 1.8.x
 * =====================================================================
 *
 *  WIRING (exactly as specified — do not change without updating below)
 *    L298N IN1 -> D7     L298N IN2 -> D8      (left motor,  OUT1/OUT2)
 *    L298N IN3 -> D12    L298N IN4 -> D11     (right motor, OUT3/OUT4)
 *    L298N ENA / ENB     -> jumpers INSTALLED (motors always fully enabled)
 *    L298N GND -> Uno GND (common ground)
 *    I2C: A4 = SDA, A5 = SCL  -> 5V (HV) side of the I2C level shifter
 *
 *  Because ENA/ENB are jumpered to +5V, there is NO speed control: each
 *  motor is either full forward, full reverse, or off (coast).  PWM speed
 *  control would require removing both jumpers and wiring ENA/ENB to two
 *  PWM-capable pins (e.g. D5 and D6, or D9 and D10) — that is NOT done here.
 *
 *  I2C PROTOCOL (master = NodeMCU)
 *    Write frame, 5 bytes:  [0xA5][CMD][ARG1][ARG2][CRC8 of bytes 0..3]
 *      CMD: 'F' forward  'B' backward  'L' left  'R' right  'S' stop
 *           'E' emergency stop (latched)   'U' unlock e-stop   'P' ping
 *      ARG1/ARG2 unused by the car (send 0).
 *    Read reply, 4 bytes:   [0x5A][MOTION][FLAGS][CRC8 of bytes 0..2]
 *      MOTION = 'F','B','L','R','S'  (what the motors are doing now)
 *      FLAGS  bit0 e-stop latched     bit1 stopped by comm timeout
 *             bit2 bad frame received since last read
 *             bit3 rejected motion cmd since last read (e-stop active)
 *             bit4 reversal dead-time in progress
 *             bit5 fresh boot (no valid command received yet)
 *
 *  SAFETY
 *    - Motors stop if no valid frame arrives for COMMAND_TIMEOUT_MS.
 *      (The NodeMCU sends a heartbeat every 100 ms.)
 *    - 'S' and 'E' switch the motor pins off directly inside the I2C
 *      interrupt for minimum latency.
 *    - While e-stop is latched, F/B/L/R are ignored until 'U' is received.
 *    - Direction reversals pass through a short coast period to limit
 *      current spikes in the L298N and battery.
 *    - The board starts with all motor pins LOW (stopped).
 *
 *  BENCH TEST (USB serial, 115200 baud, no NodeMCU needed):
 *    type F, B, L, R, S, E or U and press Enter. Each motion command runs
 *    for COMMAND_TIMEOUT_MS and then the safety timeout stops it.
 *    LIFT THE WHEELS OFF THE GROUND FIRST.
 * =====================================================================
 */

#include <Arduino.h>
#include <Wire.h>

// ------------------------- Configuration -----------------------------
const uint8_t I2C_ADDRESS = 0x08;

// L298N input pins (as wired)
const uint8_t PIN_IN1 = 7;    // left motor  input A
const uint8_t PIN_IN2 = 8;    // left motor  input B
const uint8_t PIN_IN3 = 12;   // right motor input A
const uint8_t PIN_IN4 = 11;   // right motor input B

// ---- Software direction correction (set these during the wheels-up test)
// If a wheel spins backwards when you press FORWARD, set its INVERT to true.
const bool INVERT_LEFT_MOTOR  = false;
const bool INVERT_RIGHT_MOTOR = false;
// If pressing LEFT turns the car right even after both wheels go forward
// correctly, the two motors are wired to the opposite L298N channels:
const bool SWAP_LEFT_RIGHT    = false;
// false = spin turn (wheels in opposite directions, turns in place)
// true  = pivot turn (inner wheel stopped, outer wheel forward)
const bool PIVOT_TURNS        = false;

// ---- Timing
const unsigned long COMMAND_TIMEOUT_MS  = 500;  // stop if master goes silent
const unsigned long REVERSE_DEADTIME_MS = 100;  // coast before reversing a motor

#define DEBUG_SERIAL 1     // 1 = print state changes on USB serial

// --------------------------- Protocol --------------------------------
const uint8_t FRAME_START  = 0xA5;
const uint8_t FRAME_LEN    = 5;
const uint8_t STATUS_MAGIC = 0x5A;
const uint8_t STATUS_LEN   = 4;

const uint8_t CMD_FORWARD  = 'F';
const uint8_t CMD_BACKWARD = 'B';
const uint8_t CMD_LEFT     = 'L';
const uint8_t CMD_RIGHT    = 'R';
const uint8_t CMD_STOP     = 'S';
const uint8_t CMD_ESTOP    = 'E';
const uint8_t CMD_UNLOCK   = 'U';
const uint8_t CMD_PING     = 'P';

const uint8_t FLAG_ESTOP      = 0x01;
const uint8_t FLAG_TIMEOUT    = 0x02;
const uint8_t FLAG_BAD_FRAME  = 0x04;
const uint8_t FLAG_REJECTED   = 0x08;
const uint8_t FLAG_DEADTIME   = 0x10;
const uint8_t FLAG_FRESH_BOOT = 0x20;

// ----------------------------- State ---------------------------------
// Shared with the I2C interrupt handlers
volatile uint8_t       rxCmd         = 0;
volatile bool          rxPending     = false;
volatile unsigned long lastValidRxMs = 0;
volatile bool          badFrameFlag  = false;
volatile bool          estopLatched  = false;
volatile uint8_t       motionNow     = CMD_STOP;  // reported to master
volatile uint8_t       statusFlags   = FLAG_FRESH_BOOT;
volatile bool          rejectedFlag  = false;   // sticky until read by master

// Main-loop only
int8_t        leftDir        = 0;      // -1 reverse, 0 off, +1 forward
int8_t        rightDir       = 0;
bool          deadtimeActive = false;
unsigned long deadtimeStart  = 0;
uint8_t       pendingCmd     = 0;      // motion to apply after dead-time
bool          timeoutStopped = false;
bool          freshBoot      = true;

char          serialLine[8];
uint8_t       serialLen = 0;

// --------------------------- Utilities -------------------------------
// CRC-8, polynomial 0x07, init 0x00 (identical on all three boards)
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

bool isKnownCommand(uint8_t c) {
  return c == CMD_FORWARD || c == CMD_BACKWARD || c == CMD_LEFT ||
         c == CMD_RIGHT || c == CMD_STOP || c == CMD_ESTOP ||
         c == CMD_UNLOCK || c == CMD_PING;
}

bool isMotionCommand(uint8_t c) {
  return c == CMD_FORWARD || c == CMD_BACKWARD || c == CMD_LEFT || c == CMD_RIGHT;
}

// All four L298N inputs LOW = both motors coast. Safe to call from an ISR.
void allMotorPinsLow() {
  digitalWrite(PIN_IN1, LOW);
  digitalWrite(PIN_IN2, LOW);
  digitalWrite(PIN_IN3, LOW);
  digitalWrite(PIN_IN4, LOW);
}

// Drive one *logical* side (left/right as seen from behind the car).
void driveSide(bool logicalLeft, int8_t dir) {
  bool physicalLeft = SWAP_LEFT_RIGHT ? !logicalLeft : logicalLeft;
  bool invert = logicalLeft ? INVERT_LEFT_MOTOR : INVERT_RIGHT_MOTOR;
  if (invert) dir = -dir;

  uint8_t pinA = physicalLeft ? PIN_IN1 : PIN_IN3;
  uint8_t pinB = physicalLeft ? PIN_IN2 : PIN_IN4;

  // Write the "off" pin first so the bridge never sees both inputs HIGH.
  if (dir > 0)      { digitalWrite(pinB, LOW);  digitalWrite(pinA, HIGH); }
  else if (dir < 0) { digitalWrite(pinA, LOW);  digitalWrite(pinB, HIGH); }
  else              { digitalWrite(pinA, LOW);  digitalWrite(pinB, LOW);  }
}

// Wheel directions for each command (differential steering)
void targetsFor(uint8_t cmd, int8_t &l, int8_t &r) {
  switch (cmd) {
    case CMD_FORWARD:  l = +1; r = +1; break;
    case CMD_BACKWARD: l = -1; r = -1; break;
    case CMD_LEFT:     l = PIVOT_TURNS ? 0 : -1; r = +1; break;
    case CMD_RIGHT:    l = +1; r = PIVOT_TURNS ? 0 : -1; break;
    default:           l = 0;  r = 0;  break;
  }
}

void stopMotors() {
  allMotorPinsLow();
  leftDir = 0;
  rightDir = 0;
  deadtimeActive = false;
  pendingCmd = 0;
  motionNow = CMD_STOP;
}

void applyMotionNow(uint8_t cmd) {
  int8_t l, r;
  targetsFor(cmd, l, r);
  driveSide(true, l);
  driveSide(false, r);
  leftDir = l;
  rightDir = r;
  motionNow = cmd;
}

// Start a motion, inserting a coast period if any wheel would reverse.
void requestMotion(uint8_t cmd, unsigned long now) {
  if (deadtimeActive) {           // already coasting: just change the goal
    pendingCmd = cmd;
    return;
  }
  if (cmd == motionNow) return;   // already doing it (heartbeat refresh)

  int8_t l, r;
  targetsFor(cmd, l, r);
  bool reversing = (leftDir * l < 0) || (rightDir * r < 0);
  if (reversing && REVERSE_DEADTIME_MS > 0) {
    allMotorPinsLow();
    leftDir = 0;
    rightDir = 0;
    motionNow = CMD_STOP;
    deadtimeActive = true;
    deadtimeStart = now;
    pendingCmd = cmd;
  } else {
    applyMotionNow(cmd);
  }
}

void handleCommand(uint8_t cmd, unsigned long now) {
  freshBoot = false;
  switch (cmd) {
    case CMD_ESTOP:
      estopLatched = true;
      stopMotors();
      break;
    case CMD_UNLOCK:
      estopLatched = false;
      stopMotors();               // unlocking never starts motion by itself
      break;
    case CMD_STOP:
      stopMotors();
      break;
    case CMD_PING:
      break;                      // keep-alive only
    default:
      if (isMotionCommand(cmd)) {
        if (estopLatched) {
          rejectedFlag = true;
          stopMotors();
        } else {
          timeoutStopped = false;
          requestMotion(cmd, now);
        }
      }
      break;
  }
}

// ----------------------- I2C interrupt handlers ----------------------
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
      crc8(buf, FRAME_LEN - 1) != buf[FRAME_LEN - 1] ||
      !isKnownCommand(buf[1])) {
    badFrameFlag = true;          // malformed: ignore, do not refresh timeout
    return;
  }
  uint8_t cmd = buf[1];
  lastValidRxMs = millis();
  if (cmd == CMD_STOP || cmd == CMD_ESTOP) {
    allMotorPinsLow();            // immediate, before the main loop runs
    motionNow = CMD_STOP;
  }
  if (cmd == CMD_ESTOP) estopLatched = true;
  // A STOP/ESTOP must never be overwritten by a later motion frame that
  // arrives before the main loop has run.
  if (!(rxPending && (rxCmd == CMD_ESTOP || rxCmd == CMD_STOP) && isMotionCommand(cmd))) {
    rxCmd = cmd;
  }
  rxPending = true;
}

void onI2CRequest() {
  uint8_t s[STATUS_LEN];
  s[0] = STATUS_MAGIC;
  s[1] = motionNow;
  s[2] = statusFlags | (badFrameFlag ? FLAG_BAD_FRAME : 0) |
         (rejectedFlag ? FLAG_REJECTED : 0);
  s[3] = crc8(s, STATUS_LEN - 1);
  Wire.write(s, STATUS_LEN);
  badFrameFlag = false;
  rejectedFlag = false;
}

// --------------------------- Serial test -----------------------------
void pollSerial(unsigned long now) {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (serialLen == 1) {
        uint8_t cmd = (uint8_t)toupper(serialLine[0]);
        if (isKnownCommand(cmd)) {
          noInterrupts();
          lastValidRxMs = now;
          interrupts();
          handleCommand(cmd, now);
          Serial.print(F("[serial] cmd ")); Serial.println((char)cmd);
        } else {
          Serial.println(F("[serial] use F B L R S E U"));
        }
      }
      serialLen = 0;
    } else if (serialLen < sizeof(serialLine) - 1) {
      serialLine[serialLen++] = c;
    }
  }
}

// ------------------------------ Setup --------------------------------
void setup() {
  // Motor pins LOW before anything else so the car cannot lurch at boot.
  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_IN3, OUTPUT);
  pinMode(PIN_IN4, OUTPUT);
  allMotorPinsLow();

  Serial.begin(115200);
  Wire.begin(I2C_ADDRESS);        // also enables weak internal pull-ups on A4/A5
  Wire.onReceive(onI2CReceive);
  Wire.onRequest(onI2CRequest);

  Serial.println(F("Car_Controller_Uno ready, I2C 0x08. Motors stopped."));
}

// ------------------------------- Loop --------------------------------
void loop() {
  // Take the newest command from the ISR atomically
  uint8_t cmd = 0;
  noInterrupts();
  if (rxPending) { cmd = rxCmd; rxPending = false; }
  interrupts();

  unsigned long now = millis();
  if (cmd) handleCommand(cmd, now);

  pollSerial(now);

  // Finish a reversal dead-time
  if (deadtimeActive && (now - deadtimeStart >= REVERSE_DEADTIME_MS)) {
    deadtimeActive = false;
    uint8_t next = pendingCmd;
    pendingCmd = 0;
    if (!estopLatched && isMotionCommand(next)) applyMotionNow(next);
  }

  // Communication watchdog
  noInterrupts();
  unsigned long lastRx = lastValidRxMs;
  interrupts();
  now = millis();                 // re-read: lastRx may be newer than old 'now'
  bool moving = (leftDir != 0 || rightDir != 0 || deadtimeActive);
  if (moving && (now - lastRx > COMMAND_TIMEOUT_MS)) {
    stopMotors();
    timeoutStopped = true;
  }

  // Publish status flags for the next I2C read
  uint8_t f = 0;
  if (estopLatched)   f |= FLAG_ESTOP;
  if (timeoutStopped) f |= FLAG_TIMEOUT;
  if (deadtimeActive) f |= FLAG_DEADTIME;
  if (freshBoot)      f |= FLAG_FRESH_BOOT;
  statusFlags = f;

#if DEBUG_SERIAL
  static uint8_t lastMotion = 0xFF, lastFlags = 0xFF;
  if (motionNow != lastMotion || f != lastFlags) {
    lastMotion = motionNow;
    lastFlags = f;
    Serial.print(F("motion=")); Serial.print((char)motionNow);
    Serial.print(F(" L=")); Serial.print(leftDir);
    Serial.print(F(" R=")); Serial.print(rightDir);
    Serial.print(F(" estop=")); Serial.print(estopLatched ? 1 : 0);
    Serial.print(F(" timeout=")); Serial.println(timeoutStopped ? 1 : 0);
  }
#endif
}
