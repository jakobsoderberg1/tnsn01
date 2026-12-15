/*
  SEARCH & RESCUE MAZE ROBOT

  The maze map is known, so the robot does not explore. It follows a
  pre-planned route (route.h, made by plan_route.py) that drives over every
  line in the maze, using only the line sensors:

    - side line under the sensors  -> we reached the next node (corner/junction)
    - line ends                    -> we reached a dead end
    - the map says what to do there: straight, left, right or turn around
    - corners: wheel encoders measure the drive onto the corner and the 90 degree spin
    - gaps in the line (from the map): drive straight on the encoders until the
      line comes back; at H, which has no line at all, drive to its centre, turn
      there and drive out

  Items: while following a straight line the front sonar watches for a piece;
  closer than pickupTriggerMm the robot stops, grabs it (4 gripper steps) and
  drives on. After ITEMS_TO_RESCUE items it takes the shortest way back to the start.
*/

#include "config.h"
#include "route.h"
#include <EEPROM.h>
#include <Servo.h>

// =====================================================================
// RUN STATE (controlled from the debug dashboard, see dashboard/)
// =====================================================================

#define MODE_MAZE        0
#define MODE_LINE_TEST   1
#define MODE_SENSORS     2
#define MODE_MANUAL      3
#define MODE_MOTOR_TEST  4

uint8_t mode = START_MODE;

bool paused = START_PAUSED;     // freeze the program (motors off) wherever it is
bool abortRequested = false;    // mode change / reset: leave any running turn
bool resetPending = false;
bool stepping = false;          // running one step, then pause again
unsigned long stepEnd = 0;      // in robot time
bool pauseAtNextNode = false;   // "run to next node"
bool breakAtNodes = false;      // pause at every node
int  speedScale = 100;          // slow motion, % of normal speed

bool telemetryOn = false;       // turned on when the dashboard says hello
int  manualLeft = 0, manualRight = 0;
int  testQuarters = 0;          // dashboard test moves (u / o commands)
int  testForwardMm = 0;
unsigned long manualUntil = 0;

// Modes where pause / step / slow motion apply
bool pausable() { return mode == MODE_MAZE || mode == MODE_LINE_TEST || mode == MODE_MOTOR_TEST; }

// "Robot time": stops while paused and runs slower in slow motion, so
// time-based moves (spin MIN_SPIN_MS, step...) still cover
// the same distance at lower speed.
unsigned long robotTimeX100 = 0;
unsigned long lastTimeUpdate = 0;
unsigned long runMillis() {
  unsigned long now = millis();
  unsigned long dt = now - lastTimeUpdate;
  lastTimeUpdate = now;
  if (!(paused && pausable())) robotTimeX100 += dt * (pausable() ? speedScale : 100);
  return robotTimeX100 / 100;
}

void debugService();   // defined in the DEBUG LINK section
void sendConfig();
void nodeEvent();

// delay() that keeps the dashboard alive and respects pause / slow motion
void waitMs(unsigned long ms) {
  unsigned long start = runMillis();
  while (runMillis() - start < ms && !abortRequested) debugService();
}


// =====================================================================
// MOTORS
// =====================================================================

// Status light on the RX LED (active low; RXLED1 = on)
void statusLed(bool on) { if (on) RXLED1; else RXLED0; }

Servo gripper1, gripper2;

// Angles may go below 0 / above 180 (down to the pulse limits in config.h).
// Same scale as Servo.write(): 0 deg = 544 us, 180 deg = 2400 us.
void gripperWrite(Servo& s, int deg) {
  long us = lround(544 + deg * (2400.0 - 544) / 180);
  s.writeMicroseconds(constrain(us, GRIPPER_PULSE_MIN, GRIPPER_PULSE_MAX));
}
int gripperAngle(Servo& s) {
  return lround((s.readMicroseconds() - 544) * 180.0 / (2400 - 544));
}

// Auto pick-up: when the sonar sees a piece within pickupTriggerMm the robot stops and runs
//   1 open, forward (lower arm)  2 close, forward  3 closed, lift to back
//   4 release at back            5 swing down to 50 deg  6 push back to push-back angle
//   7 return arm to driving angle (open)                 8 fast forward jolt
// On the last piece (itemsCarried >= ITEMS_TO_RESCUE), skips steps 3-8: lifts to GRIP_LIFT_HOLD
// with the claw closed and drives straight out of the maze.
// pickupState: 0 off, 1 armed (watching), 2..5 = step 1..4, 6 = swing down, 7 = push back, 8 = returning arm, 9 = jolt forward, 10 = lift & hold last item
uint8_t pickupState = 0;
int pickupTriggerMm = PICKUP_TRIGGER_MM;
int pickupStepMs = PICKUP_STEP_MS;
int gripOpen = GRIP_CLAW_OPEN, gripClosed = GRIP_CLAW_CLOSED;
int liftForward = GRIP_LIFT_FORWARD, liftPush = GRIP_LIFT_PUSH, liftDrive = GRIP_LIFT_DRIVE, liftHold = GRIP_LIFT_HOLD, liftBack = GRIP_LIFT_BACK, liftPushBack = GRIP_LIFT_PUSH_BACK;
unsigned long pickupStepAt = 0;       // robot time: pause / slow motion apply
bool gripperNeedsReady = true;        // maze: move to the ready position before driving
unsigned long runMillis();
void applyMotors();

// Smoothly ramp gripper servos toward targets (avoids sudden inrush spikes on the power bank)
int liftCur = GRIPPER_SERVO1_START, liftTarget = GRIPPER_SERVO1_START;
int clawCur = GRIPPER_SERVO2_START, clawTarget = GRIPPER_SERVO2_START;
unsigned long lastRampMs = 0;

void gripperSetImmediate(int lift, int claw) {
  liftCur = liftTarget = lift;
  clawCur = clawTarget = claw;
  gripperWrite(gripper1, lift);
  gripperWrite(gripper2, claw);
}

void gripperRampService() {
  unsigned long now = runMillis();
  if (now - lastRampMs < 20) return;    // 3 deg every 20 ms (~150 deg/s, smooth like dragging the slider)
  lastRampMs = now;
  const int stepDeg = 3;
  if (liftCur != liftTarget) {
    if (abs(liftTarget - liftCur) <= stepDeg) liftCur = liftTarget;
    else liftCur += (liftTarget > liftCur) ? stepDeg : -stepDeg;
    gripperWrite(gripper1, liftCur);
  }
  if (clawCur != clawTarget) {
    if (abs(clawTarget - clawCur) <= stepDeg) clawCur = clawTarget;
    else clawCur += (clawTarget > clawCur) ? stepDeg : -stepDeg;
    gripperWrite(gripper2, clawCur);
  }
}
bool gripperAtTarget() { return liftCur == liftTarget && clawCur == clawTarget; }

void gripperReady() { liftTarget = liftDrive; clawTarget = gripOpen; }   // arm up (90 deg) + claw open while driving
void pickupArm(bool on) {
  if (pickupState > 1) return;        // a pick-up is running: let it finish
  pickupState = on ? 1 : 0;
  if (on) gripperReady();
}
void pickupStep(uint8_t step) {   // 1..4
  pickupState = step + 1;
  pickupStepAt = runMillis();
  liftTarget = step <= 2 ? liftForward : liftBack;
  clawTarget = (step == 1 || step == 4) ? gripOpen : gripClosed;
  Serial.print("# pickup step "); Serial.print(step);
  Serial.print(" (lift "); Serial.print(liftTarget);
  Serial.print(", claw "); Serial.print(clawTarget); Serial.println(")");
  applyMotors();     // lock / unlock the wheels right away
}
bool pickupLocksWheels() { return pickupState >= 2; }
bool pickupJolting()     { return pickupState == 9; }

// speed > 0: pin1 LOW, PWM on pin2. speed < 0: the other way round.
// Which of these is "forward" is set by LEFT/RIGHT_MOTOR_REVERSED.
void setMotor(int pin1, int pin2, int speed) {
  speed = constrain(speed, -255, 255);
  if (speed > 0) {
    digitalWrite(pin1, LOW);
    analogWrite(pin2, speed);
  } else if (speed < 0) {
    analogWrite(pin1, -speed);
    digitalWrite(pin2, LOW);
  } else {
    digitalWrite(pin1, LOW);
    digitalWrite(pin2, LOW);
  }
}

// Wheel encoders: one interrupt per tick on channel A. The ISR only knows
// that the wheel moved, so it uses the direction of the last motor command.
volatile long leftTicks = 0, rightTicks = 0;
volatile int8_t leftDir = 1, rightDir = 1;
void leftTick()  { leftTicks  += leftDir; }
void rightTick() { rightTicks += rightDir; }
// Copy the counts with interrupts off, so an ISR can't change them halfway through
long leftCount()  { noInterrupts(); long v = leftTicks;  interrupts(); return v; }
long rightCount() { noInterrupts(); long v = rightTicks; interrupts(); return v; }

// Front distance sensor (HC-SR04). sonarService() sends a ping every
// SONAR_PERIOD_MS; frontDistanceMm is the last result, -1 = nothing in range.
// Sound: 0.343 mm/us, there and back -> mm = us / 5.83
int frontDistanceMm = -1;
const bool sonarUsesInterrupt = digitalPinToInterrupt(SONAR_ECHO_PIN) != NOT_AN_INTERRUPT;
const unsigned long SONAR_TIMEOUT_US = SONAR_MAX_MM * 583UL / 100;
volatile unsigned long echoStart = 0, echoUs = 0;
volatile bool echoDone = false;
volatile unsigned int echoPulses = 0;   // wiring check: counts every real echo pulse, even out of range
unsigned long lastEchoUs = 0;          // raw width of the last pulse
unsigned int sonarReadings = 0;        // +1 for every new distance result
void echoChange() {
  if (digitalRead(SONAR_ECHO_PIN)) echoStart = micros();
  else {
    unsigned long us = micros() - echoStart;
    if (us < 100) return;              // glitch (motor noise, loose wire): a real echo is >= ~120 us (2 cm)
    echoUs = us; echoDone = true; echoPulses++;
  }
}
int echoToMm(unsigned long us) {
  if (us == 0 || us > SONAR_TIMEOUT_US) return -1;
  return us * 100UL / 583;
}
void sonarService() {
  static unsigned long lastPing = 0;
  static bool waiting = false;
  if (sonarUsesInterrupt && waiting && echoDone) {
    noInterrupts(); unsigned long us = echoUs; interrupts();
    lastEchoUs = us;
    frontDistanceMm = echoToMm(us);
    waiting = false;
    sonarReadings++;
  }
  if (millis() - lastPing < SONAR_PERIOD_MS) return;
  if (waiting) { frontDistanceMm = -1; sonarReadings++; }   // no echo at all since the last ping
  lastPing = millis();
  digitalWrite(SONAR_TRIG_PIN, HIGH); delayMicroseconds(10); digitalWrite(SONAR_TRIG_PIN, LOW);
  if (sonarUsesInterrupt) { echoDone = false; waiting = true; }
  else { frontDistanceMm = echoToMm(pulseIn(SONAR_ECHO_PIN, HIGH, SONAR_TIMEOUT_US + 1000)); sonarReadings++; }  // +1 ms: echo starts ~0.5 ms after the ping
}

bool leftReversed  = LEFT_MOTOR_REVERSED;    // flip a wheel's direction (config.h / dashboard)
bool rightReversed = RIGHT_MOTOR_REVERSED;
int requestedLeft = 0, requestedRight = 0;   // what the program asks for
int outputLeft = 0, outputRight = 0;         // what the motors actually get

bool pickupLocksWheels();
bool pickupJolting();
void applyMotors() {
  bool pausedHold = paused && pausable();
  int scale = pausable() ? speedScale : 100;
  if (pausedHold) {
    outputLeft = outputRight = 0;
  } else if (pickupJolting()) {
    int jolt = (long)PICKUP_JOLT_SPEED * scale / 100;
    outputLeft = outputRight = jolt;
  } else if (pickupLocksWheels()) {
    outputLeft = outputRight = 0;
  } else {
    outputLeft  = (long)requestedLeft  * scale / 100;
    outputRight = (long)requestedRight * scale / 100;
  }
  if (outputLeft)  leftDir  = outputLeft  > 0 ? 1 : -1;
  if (outputRight) rightDir = outputRight > 0 ? 1 : -1;
  // outputLeft/Right stay "positive = forward"; only the pins get flipped
  setMotor(LEFT_MOTOR_PIN1, LEFT_MOTOR_PIN2, leftReversed ? -outputLeft : outputLeft);
  setMotor(RIGHT_MOTOR_PIN1, RIGHT_MOTOR_PIN2, rightReversed ? -outputRight : outputRight);
}

void drive(int leftSpeed, int rightSpeed) {
  requestedLeft  = constrain(leftSpeed, -255, 255);
  requestedRight = constrain(rightSpeed, -255, 255);
  applyMotors();
}

void stopMotors() {
  drive(0, 0);
}


// =====================================================================
// LINE SENSORS
// =====================================================================

bool black[8];          // does sensor i see the line?
int  strength[8];       // how strongly (0 = not at all)
int  raw[8];            // last analogRead values (for the dashboard)

// Thresholds can be changed from the dashboard and saved in EEPROM.
// Saved values are only used while THRESHOLD in config.h is unchanged,
// so editing config.h always wins over old saved values.
int threshold[8];
extern int lineLostMs;
extern int cornerForwardMm;
extern int turn90Ticks;
const uint16_t EEPROM_MAGIC = 0x7E54;   // change when SavedThresholds changes

// Pick-up settings, tuned on the dashboard ("Save on robot", W command).
// Saved values are only used while PICKUP_TRIGGER_MM in config.h is unchanged,
// so editing config.h always wins over old saved values.
const uint16_t PICKUP_MAGIC = 0x9C08;
const int PICKUP_EEPROM_ADDR = 128;    // after SavedThresholds
struct SavedPickup {
  uint16_t magic;
  int configTriggerMm;
  int open, closed, forward, back, triggerMm, stepMs;
};
bool loadPickup() {
  SavedPickup p;
  EEPROM.get(PICKUP_EEPROM_ADDR, p);
  if (p.magic != PICKUP_MAGIC || p.configTriggerMm != PICKUP_TRIGGER_MM) return false;
  gripOpen = p.open; gripClosed = p.closed; liftForward = p.forward; liftBack = p.back;
  pickupTriggerMm = constrain(p.triggerMm, 10, SONAR_MAX_MM);
  pickupStepMs = constrain(p.stepMs, 50, 5000);
  return true;
}
void savePickup() {
  SavedPickup p = { PICKUP_MAGIC, PICKUP_TRIGGER_MM, gripOpen, gripClosed, liftForward, liftBack, pickupTriggerMm, pickupStepMs };
  EEPROM.put(PICKUP_EEPROM_ADDR, p);
}

struct SavedThresholds {
  uint16_t magic;
  int      configDefaults[8];   // THRESHOLD at the time of saving
  int      values[8];
  int      lineLostMs;
  int      cornerForwardMm;
  int      turn90Ticks;
};

bool loadThresholds() {
  for (int i = 0; i < 8; i++) threshold[i] = THRESHOLD[i];
  SavedThresholds saved;
  EEPROM.get(0, saved);
  if (saved.magic != EEPROM_MAGIC) return false;
  for (int i = 0; i < 8; i++) if (saved.configDefaults[i] != THRESHOLD[i]) return false;
  for (int i = 0; i < 8; i++) threshold[i] = saved.values[i];
  if (saved.lineLostMs >= 0 && saved.lineLostMs <= 2000) lineLostMs = saved.lineLostMs;
  if (saved.cornerForwardMm >= 0 && saved.cornerForwardMm <= 300) cornerForwardMm = saved.cornerForwardMm;
  if (saved.turn90Ticks > 0 && saved.turn90Ticks <= 5000) turn90Ticks = saved.turn90Ticks;
  return true;
}

void saveThresholds() {
  SavedThresholds saved;
  saved.magic = EEPROM_MAGIC;
  for (int i = 0; i < 8; i++) { saved.configDefaults[i] = THRESHOLD[i]; saved.values[i] = threshold[i]; }
  saved.lineLostMs = lineLostMs;
  saved.cornerForwardMm = cornerForwardMm;
  saved.turn90Ticks = turn90Ticks;
  EEPROM.put(0, saved);   // only writes bytes that changed
}
// The QTR-8A outputs are too weak for the ADC to switch between them at full
// speed, so a reading partly copies the previous sensor. Reading twice and
// keeping the second gives the input time to settle.
bool doubleRead = SENSOR_DOUBLE_READ;

void readSensors() {
  for (int i = 0; i < 8; i++) {
    if (doubleRead) analogRead(SENSOR_PINS[i]);
    raw[i] = analogRead(SENSOR_PINS[i]);
    int signal = BLACK_DIRECTION[i] * (raw[i] - threshold[i]);
    black[i] = signal > 15;
    strength[i] = black[i] ? signal : 0;
  }
}

// Where is the line? -2500 = far left, 0 = centred, +2500 = far right.
// Uses the six inner sensors.
int lastLineError = 0;
int lineError() {
  long weightedSum = 0;
  long total = 0;
  for (int i = 1; i <= 6; i++) {
    weightedSum += (long)strength[i] * (i - 1) * 1000;
    total += strength[i];
  }
  if (total > 0) {
    lastLineError = weightedSum / total - 2500;
  }
  return lastLineError;    // keep the last known value if the line is gone
}

bool lineVisible() { for (int i = 1; i <= 6; i++) if (black[i]) return true; return false; }

// The line only counts as lost after it has been gone for LINE_LOST_MS.
// Shorter dropouts (glitches) are ignored but counted, so the dashboard
// can show how often they happen.
bool lineGone = false;
unsigned long lineGoneSince = 0;
long lineGoneTicks = 0;                 // encoder position when the line disappeared
unsigned int lineBlips = 0;
int lineLostMs = LINE_LOST_MS;          // adjustable from the dashboard
int cornerForwardMm = CORNER_FORWARD_MM; // adjustable from the dashboard
int turn90Ticks = TURN_90_TICKS;         // adjustable from the dashboard

bool lineLost() {
  if (lineVisible()) {
    if (lineGone && runMillis() - lineGoneSince < (unsigned long)lineLostMs) lineBlips++;
    lineGone = false;
    return false;
  }
  if (!lineGone) { lineGone = true; lineGoneSince = runMillis(); lineGoneTicks = (leftCount() + rightCount()) / 2; }
  return runMillis() - lineGoneSince >= (unsigned long)lineLostMs;
}
bool lineCentred() { return black[3] || black[4]; }

// A side line (corner, T, cross) = the 4 sensors on one side ALL see black.
// A straight line (about 3 sensors wide) can never do that.
bool sideLineLeft()   { return black[0] && black[1] && black[2] && black[3]; }
bool sideLineRight()  { return black[4] && black[5] && black[6] && black[7]; }
bool sideLineSeen()   { return sideLineLeft() || sideLineRight(); }


// =====================================================================
// LINE FOLLOWING & TURNING
// =====================================================================

int lastError = 0;
int lastCorrection = 0;

// Print the sensor pattern, e.g. "00011000"
void printPattern() {
  for (int i = 0; i < 8; i++) Serial.print(black[i] ? "1" : "0");
}

extern int itemsCarried;
int speedBoost()  { return itemsCarried >= ITEMS_TO_RESCUE ? FINAL_SPEED_BOOST : 0; }
int driveSpeed()  { return constrain(DRIVE_SPEED  + speedBoost(), 0, 255); }
int gapSpeed()    { return constrain(GAP_SPEED    + speedBoost(), 0, 255); }
int turnSpeed()   { return constrain(TURN_SPEED   + speedBoost(), 0, 255); }
int searchSpeed() { return constrain(SEARCH_SPEED + speedBoost(), 0, 255); }

// One step of PD line following at a chosen base speed
void followLineAt(int base) {
  int error = lineError();

  // The error jumps in steps when the line moves to the next sensor. Smooth
  // the change a little so KD damps the swinging instead of giving kicks.
  static float smoothChange = 0;
  smoothChange = 0.7 * smoothChange + 0.3 * (error - lastError);
  lastError = error;

  int correction = KP * error + KD * smoothChange;
  correction = constrain(correction, -MAX_STEER, MAX_STEER);   // never steer too hard
  lastCorrection = correction;
  int leftSpeed  = base + correction;
  int rightSpeed = base - correction;
  drive(leftSpeed, rightSpeed);
}
void followLine() { followLineAt(driveSpeed()); }

// Turn on the spot until the next line is under the middle sensors
void spinUntilLine(bool turnLeft) {
  int side = turnLeft ? 1 : -1;

  // Fast part: get off the line we are standing on. Spin at least
  // MIN_SPIN_MS, and keep going until the middle sensors are off the line.
  int tSpd = turnSpeed();
  drive(-side * tSpd, side * tSpd);
  waitMs(MIN_SPIN_MS);
  unsigned long leaveStart = runMillis();
  do { debugService(); readSensors(); }
  while (lineCentred() && runMillis() - leaveStart < 1000 && !abortRequested);

  // Slower part: look for the next line so we don't spin past it
  int sSpd = searchSpeed();
  drive(-side * sSpd, side * sSpd);
  unsigned long start = runMillis();
  bool found = false;
  while (runMillis() - start < 3000 && !abortRequested) {
    debugService();
    readSensors();
    // The new line sweeps in from the turn side. Stop when it reaches the
    // middle sensor on the far side, so it ends up centred, not just touched.
    if (turnLeft ? black[4] : black[3]) { found = true; break; }
  }
  stopMotors();
  if (!found) Serial.println("# turn FAILED, no line found in 3 s");
  lastError = 0;
  lastLineError = 0;
  lastCorrection = 0;
}

// Drive each wheel until it has turned 'ticks' encoder ticks, then stop it.
// The last 30 % runs at slowSpeed so the robot doesn't overshoot.
// Returns false if the encoders stop counting (not wired, wheel stuck).
bool moveTicks(int leftSpeed, int rightSpeed, long ticks, int slowSpeed) {
  long left0 = leftCount(), right0 = rightCount();
  long lastSum = -1;
  unsigned long lastProgress = runMillis();
  while (!abortRequested) {
    long dl = labs(leftCount() - left0);
    long dr = labs(rightCount() - right0);
    if (dl >= ticks && dr >= ticks) break;

    bool slow = (dl + dr) / 2 > ticks * 7 / 10;
    int l = slow ? (leftSpeed  > 0 ? slowSpeed : -slowSpeed) : leftSpeed;
    int r = slow ? (rightSpeed > 0 ? slowSpeed : -slowSpeed) : rightSpeed;
    drive(dl >= ticks ? 0 : l, dr >= ticks ? 0 : r);

    if (dl + dr != lastSum) { lastSum = dl + dr; lastProgress = runMillis(); }
    else if (runMillis() - lastProgress > 250) {
      stopMotors();
      Serial.println("# encoders not counting - check wiring");
      return false;
    }
    debugService();
  }
  stopMotors();
  return !abortRequested;
}

// Spin slowly up to maxTicks per wheel until the middle sensors see the line
bool spinSearch(bool turnLeft, long maxTicks) {
  int sSpd = searchSpeed();
  int speed = turnLeft ? sSpd : -sSpd;
  long left0 = leftCount();
  unsigned long start = runMillis();
  drive(-speed, speed);
  while (!abortRequested && runMillis() - start < 2000) {
    debugService();
    readSensors();
    if (lineCentred()) { stopMotors(); return true; }
    if (labs(leftCount() - left0) >= maxTicks) break;
  }
  stopMotors();
  return false;
}

// Spin a number of quarter turns, measured with the encoders. Then, if
// 'snap', nudge a little either way until the middle sensors are on the line
// (corrects wheel slip). If the encoders fail, fall back to turning by
// sensors: spin past 'fallbackLines' lines.
void turnQuarters(bool turnLeft, int quarters, bool snap, int fallbackLines, bool slowTurn) {
  int tSpd = slowTurn ? searchSpeed() : turnSpeed();
  int speed = turnLeft ? tSpd : -tSpd;   // left turn: left wheel back, right wheel forward
  bool ok = moveTicks(-speed, speed, (long)turn90Ticks * quarters, searchSpeed());
  if (!ok) {
    for (int i = 0; i < fallbackLines && !abortRequested; i++) spinUntilLine(turnLeft);
  } else if (snap) {
    readSensors();
    if (!lineCentred() && !spinSearch(turnLeft, turn90Ticks / 4))   // a bit further...
      spinSearch(!turnLeft, turn90Ticks / 2);                        // ...or back
  }
  lastError = lastLineError = lastCorrection = 0;
}

// Drive straight without a line, kept straight by the encoders (the wheel
// that gets ahead is slowed). Stops after 'mm', or as soon as the line is
// back if 'stopAtLine'. Returns true if it stopped because of the line.
bool driveStraight(long mm, bool stopAtLine) {
  long left0 = leftCount(), right0 = rightCount();
  long target = (long)(mm * TICKS_PER_MM);
  int seen = 0;
  long lastSum = -1;
  unsigned long lastProgress = runMillis();
  while (!abortRequested) {
    long dl = leftCount() - left0, dr = rightCount() - right0;
    if ((dl + dr) / 2 >= target) break;
    if (stopAtLine) {
      readSensors();
      seen = lineVisible() ? seen + 1 : 0;
      if (seen >= 2) { lastError = lastLineError = lastCorrection = 0; return true; }
    }
    int correction = constrain((dl - dr) * 3, -30, 30);
    int base = gapSpeed();
    drive(base - correction, base + correction);
    if (dl + dr != lastSum) { lastSum = dl + dr; lastProgress = runMillis(); }
    else if (runMillis() - lastProgress > 250) {
      Serial.println("# encoders not counting - check wiring");
      break;
    }
    debugService();
  }
  stopMotors();
  return false;
}


// =====================================================================
// MAP
// =====================================================================

const uint8_t NORTH = 0, EAST = 1, SOUTH = 2, WEST = 3;

Node getNode(uint8_t index) {
  Node node;
  memcpy_P(&node, &NODES[index], sizeof(Node));
  return node;
}

// Which direction (N/E/S/W) do we leave 'from' to reach 'to'?
uint8_t directionBetween(uint8_t from, uint8_t to) {
  Node node = getNode(from);
  for (uint8_t dir = 0; dir < 4; dir++) {
    if (node.nb[dir] == to) return dir;
  }
  return NO_NODE;
}

bool hasLine(uint8_t node, uint8_t dir) { return getNode(node).nb[dir] != NO_NODE; }
bool isDeadEnd(uint8_t node)            { return getNode(node).flags & NF_DEADEND; }

// Shortest way home from every node (Dijkstra, run once at startup).
// stepTowardBase[n] = the next node to drive to from n.
uint16_t distanceToBase[NUM_NODES];
uint8_t  stepTowardBase[NUM_NODES];

void computeWayHome() {
  bool finished[NUM_NODES];
  for (int i = 0; i < NUM_NODES; i++) {
    distanceToBase[i] = 0xFFFF;
    stepTowardBase[i] = NO_NODE;
    finished[i] = false;
  }
  distanceToBase[BASE_NODE] = 0;

  for (int step = 0; step < NUM_NODES; step++) {
    // pick the closest unfinished node
    int current = -1;
    for (int i = 0; i < NUM_NODES; i++) {
      if (!finished[i] && (current < 0 || distanceToBase[i] < distanceToBase[current])) current = i;
    }
    finished[current] = true;

    // update its neighbours
    Node node = getNode(current);
    for (int dir = 0; dir < 4; dir++) {
      uint8_t neighbour = node.nb[dir];
      if (neighbour == NO_NODE) continue;
      uint16_t viaCurrent = distanceToBase[current] + node.len[dir];
      if (viaCurrent < distanceToBase[neighbour]) {
        distanceToBase[neighbour] = viaCurrent;
        stepTowardBase[neighbour] = current;
      }
    }
  }
}




// =====================================================================
// MAZE RUN
// =====================================================================

// The path we follow: a list of nodes. Starts as the full route, gets
// replaced by the way home after the last item.
uint8_t path[ROUTE_LEN];
int pathLength = 0;
int pathIndex = 0;          // we are driving from path[pathIndex] to path[pathIndex + 1]
bool goingHome = false;
bool routeDone = false;

int itemsCarried = 0;
int sideLineCount = 0;                  // to ignore single noisy readings
unsigned long ignoreSideLinesUntil = 0; // right after a node, don't count it twice

// The sensors are in front of the wheels. Drive on so the wheels, which
// the robot spins around, stop on the node.
void driveOntoNode() {
  int spd = driveSpeed();
  moveTicks(spd, spd, (long)(cornerForwardMm * TICKS_PER_MM), spd);
}

bool gapCrossed = false;   // the gap on the current edge is already behind us

// Done with a node: forget old readings and don't detect it a second time
void leaveNode() {
  sideLineCount = 0;
  lineGone = false;
  gapCrossed = false;
  ignoreSideLinesUntil = runMillis() + IGNORE_AFTER_TURN_MS;
}

// Something went wrong in a gap: stop rather than drive off somewhere
void gapFailed() {
  stopMotors();
  Serial.println("# gap: line not found, stopped");
  routeDone = true;
}

void loadRoute() {
  for (int i = 0; i < ROUTE_LEN; i++) path[i] = pgm_read_byte(&ROUTE[i]);
  pathLength = ROUTE_LEN;
  pathIndex = 0;
}

// Replace the path with the shortest way from 'node' to the start
void headHome(uint8_t node) {
  pathLength = 0;
  for (uint8_t n = node; n != NO_NODE; n = stepTowardBase[n]) {
    path[pathLength++] = n;
  }
  pathIndex = 0;
  goingHome = true;
  Serial.print("  [all items found, going home]");
}

// We just reached the next node. 'deadEnd' = the line ended (no side line).
void nodeReached(bool deadEnd) {
  uint8_t node = path[pathIndex + 1];
  uint8_t arriving = directionBetween(path[pathIndex], node);
  Serial.print("At "); Serial.print(NODE_NAMES[node]);

  // Move one step along the path, or switch to the way home
  if (itemsCarried >= ITEMS_TO_RESCUE && !goingHome) headHome(node);
  else pathIndex++;

  // Now path[pathIndex] is this node
  if (pathIndex >= pathLength - 1) {
    Serial.println("  -> finished, back at the start!");
    stopMotors();
    routeDone = true;
    return;
  }

  uint8_t leaving = directionBetween(node, path[pathIndex + 1]);
  int turnType = (leaving - arriving + 4) % 4;   // 0 straight, 1 right, 2 back, 3 left
  const char* names[] = {"straight", "RIGHT", "turn around", "LEFT"};
  Serial.print("  -> "); Serial.println(names[turnType]);
  nodeEvent();                          // dashboard: maybe pause here, before the turn

  // A blind node (H) has no line under it: we already stand on its centre
  // (see crossGap), and there is no line to snap onto after turning.
  Node here = getNode(node);
  bool blind = here.flags & NF_BLIND;

  if (turnType != 0) {
    if (deadEnd || blind) stopMotors(); // already in place
    else                  driveOntoNode();

    if (turnType == 1) turnQuarters(false, 1, !blind, blind ? 0 : 1, blind);   // right
    if (turnType == 3) turnQuarters(true, 1, !blind, blind ? 0 : 1, blind);    // left
    if (turnType == 2) {                                  // turn around (left way round)
      // Only used if the encoders fail: spin past the left branch first
      uint8_t leftSide = (arriving + 3) % 4;
      turnQuarters(true, 2, !blind, hasLine(node, leftSide) ? 2 : 1, blind);
    }
  }
  leaveNode();

  // Leaving a blind node: no line until the gap ends, so drive straight
  // until the sensors find it (the sensors are ahead of the wheels, so this
  // happens before the wheels reach the end of the gap)
  if (blind && here.gapEnd[leaving] > 0) {
    Serial.println("  driving out of the gap");
    if (!driveStraight(here.gapEnd[leaving] + 100, true)) { gapFailed(); return; }
    gapCrossed = true;
  }
}

// The line disappeared on an edge that has a gap (from the map).
// - Gap in the middle of the edge: drive straight until the line is back.
// - Gap runs into a blind node (H): drive until the wheels are on its centre,
//   then handle it as a node.
void crossGap() {
  uint8_t from = path[pathIndex], to = path[pathIndex + 1];
  uint8_t dir = directionBetween(from, to);
  Node node = getNode(from);
  long gapLength = node.gapEnd[dir] - node.gapStart[dir];
  long drivenMm = (long)(((leftCount() + rightCount()) / 2 - lineGoneTicks) / TICKS_PER_MM);
  gapCrossed = true;

  if (node.gapEnd[dir] >= node.len[dir]) {
    // Wheels to the centre: the gap, plus sensors -> axle (cornerForwardMm
    // already has the coasting taken off), minus what we drove since the
    // line vanished.
    Serial.print("GAP to "); Serial.print(NODE_NAMES[to]); Serial.print("  -> ");
    driveStraight(gapLength + cornerForwardMm - drivenMm, false);
    if (!abortRequested) nodeReached(false);
  } else {
    Serial.println("GAP  -> driving straight to the line");
    if (!driveStraight(gapLength - drivenMm + 100, true)) gapFailed();
    lineGone = false;
  }
}

bool gapAhead() {
  uint8_t from = path[pathIndex];
  uint8_t dir = directionBetween(from, path[pathIndex + 1]);
  return !gapCrossed && getNode(from).gapEnd[dir] > 0;
}

void resetMaze() {
  loadRoute();
  goingHome = false;
  routeDone = false;
  itemsCarried = 0;
  pickupState = 0;
  gripperNeedsReady = true;
  sideLineCount = 0;
  lineGone = false;
  gapCrossed = false;
  ignoreSideLinesUntil = 0;
  lastError = lastLineError = lastCorrection = 0;
  statusLed(false);
  if (telemetryOn) sendConfig();
}

// Runs every LOOP_MS
void mazeRun() {
  if (routeDone) { stopMotors(); statusLed(true); return; }

  readSensors();

  if (gripperNeedsReady) {
    Serial.print("# maze started (pattern "); printPattern(); Serial.println(")");
    gripperReady();
    gripperNeedsReady = false;
  }   // arm up (90 deg) + claw open

  if (pickupLocksWheels()) { stopMotors(); return; }

  bool deadEndAhead = isDeadEnd(path[pathIndex + 1]);
  sideLineCount = sideLineSeen() ? sideLineCount + 1 : 0;
  bool lost = lineLost();

  // Side line in 3 readings in a row = corner or junction
  // (a dead end has no side lines, so ignore them there)
  if (sideLineCount >= SIDE_LINE_READINGS && runMillis() > ignoreSideLinesUntil && !deadEndAhead) {
    Serial.print("SIDE LINE ");  printPattern();  Serial.print("  -> ");
    nodeReached(false);
    return;
  }

  // Line ended where the map has a gap: cross it
  if (lost && gapAhead()) {
    crossGap();
    return;
  }

  // Line ended = dead end (or a corner whose side line we missed)
  if (lost) {
    Serial.print("LINE LOST ");  printPattern();  Serial.print("  -> ");
    nodeReached(deadEndAhead);
    return;
  }

  pickupCheck();     // piece ahead: stop, grab, drive on (wheels free again from step 3)
  if (lineGone && gapAhead()) {
    int spd = gapSpeed();
    drive(spd, spd);   // line just vanished into a gap: keep straight instead of steering on stale error
  } else {
    followLineAt(gapAhead() ? gapSpeed() : driveSpeed());
  }
}


// =====================================================================
// TEST MODES
// =====================================================================

// MODE_SENSORS: motors off, prints raw readings, black pattern and line error
void printSensors() {
  readSensors();
  stopMotors();
  lineError();
  static unsigned long lastPrint = 0;
  if (telemetryOn || millis() - lastPrint < 200) return;   // dashboard shows it instead
  lastPrint = millis();
  Serial.print("raw:");
  for (int i = 0; i < 8; i++) { Serial.print(" "); Serial.print(raw[i]); }
  Serial.print("   black: ");
  for (int i = 0; i < 8; i++) Serial.print(black[i] ? "1" : "0");
  Serial.print("   error: ");
  Serial.println(lastLineError);
}

// MODE_MOTOR_TEST: left wheel forward, then right wheel forward
void motorTest() {
  Serial.println("LEFT wheel should turn FORWARD");
  drive(150, 0);  waitMs(1500);  stopMotors();  waitMs(1000);
  if (abortRequested) return;
  Serial.println("RIGHT wheel should turn FORWARD");
  drive(0, 150);  waitMs(1500);  stopMotors();  waitMs(2000);
}

// MODE_LINE_TEST: follow the line, turn LEFT at every corner/junction
void testLineFollow() {
  readSensors();
  if (gripperNeedsReady) {
    gripperReady();
    gripperNeedsReady = false;
  }
  if (pickupLocksWheels()) { stopMotors(); return; }
  sideLineCount = sideLineSeen() ? sideLineCount + 1 : 0;

  if (sideLineCount >= SIDE_LINE_READINGS && runMillis() > ignoreSideLinesUntil) {
    bool left = sideLineLeft();      // left wins if both (T or cross)
    Serial.print(left ? "corner LEFT  " : "corner RIGHT ");  printPattern();  Serial.println();
    nodeEvent();
    driveOntoNode();
    turnQuarters(left, 1, true, 1, false);
    leaveNode();
    return;
  }

  if (lineLost()) {                           // overshot: turn back to the line
    Serial.print("line lost    ");  printPattern();  Serial.println();
    nodeEvent();
    spinUntilLine(lastLineError < 0);
    leaveNode();
    return;
  }

  pickupCheck();     // stops for a piece; following resumes by itself once it lifts (step 3)
  followLine();
}


// =====================================================================
// DEBUG LINK (USB serial <-> dashboard/index.html)
//
// Robot -> PC, one line each, space separated:
//   T ms mode flags raw0..raw7 blackbits error steer reqL reqR outL outR
//     scale fromNode toNode items pathIndex pathLength lineBlips leftTicks rightTicks
//     frontDistanceMm (-1 = nothing in range) echoPulses lastEchoUs
//     gripper1Angle gripper2Angle pickupState (0 off, 1 armed, 2-5 step 1-4)
//   C thr0..thr7 dir0..dir7 DRIVE_SPEED TURN_SPEED SEARCH_SPEED default0..default7 lineLostMs
//     cornerForwardMm turn90Ticks TICKS_PER_MM*1000
//   anything else = log text
//
// PC -> robot, one command per line:
//   ?        hello: start telemetry, send config      q  stop telemetry
//   p / r    pause / resume                           x  stop everything
//   s <ms>   run <ms> of robot time, then pause       n  run to next node
//   b <0|1>  pause at every node                      v <pct>  slow motion
//   m <0-4>  mode: maze, line test, sensors, manual, motor test
//   d <L> <R>       manual drive (stops after MANUAL_TIMEOUT_MS without a new one)
//   j <L> <R> <ms>  manual jog for <ms>
//   z        restart the route
//   g <n>    fast capture of n sensor scans (G lines)
//   l <ms>   line must be gone this long before it counts as lost
//   f <mm>   drive forward this far at a corner before turning
//   h <ticks> encoder ticks per wheel for a 90 degree turn
//   k        reset the encoder counts
//   u <q>    test: turn q quarter turns (+ left, - right)   o <mm>  test: drive forward
//   i <L> <R>  reverse left / right motor (0|1)
//   a <0|1>  read each sensor twice (less crosstalk)
//   c <1|2> <angle>  move gripper servo 1 or 2 (may be <0, see GRIPPER_PULSE_MIN)
//   y <0|1> <mm> <ms>  pick-up: arm (manual / line test; maze watches always), trigger distance, time per step
//   Y <open> <closed> <fwd> <back>  pick-up angles (claw open/closed, lift forward/back)
//   W        save pick-up angles, trigger distance and step time on the robot
//   t <i> <v>  threshold of sensor i (8 = all)        w  save thresholds   e  back to config.h
// =====================================================================

void sendConfig() {
  Serial.print("C");
  for (int i = 0; i < 8; i++) { Serial.print(' '); Serial.print(threshold[i]); }
  for (int i = 0; i < 8; i++) { Serial.print(' '); Serial.print(BLACK_DIRECTION[i]); }
  Serial.print(' '); Serial.print(driveSpeed());
  Serial.print(' '); Serial.print(turnSpeed());
  Serial.print(' '); Serial.print(searchSpeed());
  for (int i = 0; i < 8; i++) { Serial.print(' '); Serial.print(THRESHOLD[i]); }   // config.h defaults
  Serial.print(' '); Serial.print(lineLostMs);
  Serial.print(' '); Serial.print(cornerForwardMm);
  Serial.print(' '); Serial.print(turn90Ticks);
  Serial.print(' '); Serial.println((long)(TICKS_PER_MM * 1000));
}

void sendTelemetry() {
  static unsigned long lastSend = 0;
  if (!telemetryOn) return;
  if (!Serial) { telemetryOn = false; return; }      // dashboard closed the port
  if (millis() - lastSend < TELEMETRY_MS) return;
  lastSend = millis();

  uint16_t flags = (paused ? 1 : 0) | (breakAtNodes ? 2 : 0) | (stepping ? 4 : 0)
                | (pauseAtNextNode ? 8 : 0) | (routeDone ? 16 : 0) | (goingHome ? 32 : 0)
                | (doubleRead ? 64 : 0) | (leftReversed ? 128 : 0) | (rightReversed ? 256 : 0);
  Serial.print("T "); Serial.print(millis());
  Serial.print(' ');  Serial.print(mode);
  Serial.print(' ');  Serial.print(flags);
  for (int i = 0; i < 8; i++) { Serial.print(' '); Serial.print(raw[i]); }
  Serial.print(' ');  printPattern();
  Serial.print(' ');  Serial.print(lastLineError);
  Serial.print(' ');  Serial.print(lastCorrection);
  Serial.print(' ');  Serial.print(requestedLeft);
  Serial.print(' ');  Serial.print(requestedRight);
  Serial.print(' ');  Serial.print(outputLeft);
  Serial.print(' ');  Serial.print(outputRight);
  Serial.print(' ');  Serial.print(speedScale);
  bool onRoute = mode == MODE_MAZE && pathIndex < pathLength;
  Serial.print(' ');  Serial.print(onRoute ? NODE_NAMES[path[pathIndex]] : "-");
  Serial.print(' ');  Serial.print(onRoute && pathIndex + 1 < pathLength ? NODE_NAMES[path[pathIndex + 1]] : "-");
  Serial.print(' ');  Serial.print(itemsCarried);
  Serial.print(' ');  Serial.print(pathIndex);
  Serial.print(' ');  Serial.print(pathLength);
  Serial.print(' ');  Serial.print(lineBlips);
  Serial.print(' ');  Serial.print(leftCount());
  Serial.print(' ');  Serial.print(rightCount());
  Serial.print(' ');  Serial.print(frontDistanceMm);
  noInterrupts(); unsigned int pulses = echoPulses; interrupts();
  Serial.print(' ');  Serial.print(pulses);
  Serial.print(' ');  Serial.print(lastEchoUs);
  Serial.print(' ');  Serial.print(gripperAngle(gripper1));
  Serial.print(' ');  Serial.print(gripperAngle(gripper2));
  Serial.print(' ');  Serial.println(pickupState);
}

// Read all sensors <n> times as fast as possible and print every scan:
//   G <micros> raw0..raw7      then  G end
// Motors stop during the capture. Used to find flicker / supply noise.
void captureSensors(int n) {
  stopMotors();
  Serial.println("G start");
  for (int k = 0; k < n; k++) {
    unsigned long t = micros();
    readSensors();
    Serial.print("G "); Serial.print(t);
    for (int i = 0; i < 8; i++) { Serial.print(' '); Serial.print(raw[i]); }
    Serial.println();
  }
  Serial.println("G end");
  applyMotors();
}

void runCommand(char* cmd) {
  char op = cmd[0];
  char* p = cmd + 1;
  long a = strtol(p, &p, 10);
  long b = strtol(p, &p, 10);
  long c = strtol(p, &p, 10);
  long d = strtol(p, &p, 10);

  switch (op) {
    case '?': telemetryOn = true; sendConfig(); break;
    case 'q': telemetryOn = false; break;
    case 'p': paused = true; stepping = false; break;
    case 'r': paused = false; stepping = false; pauseAtNextNode = false; break;
    case 's': runMillis(); stepEnd = runMillis() + (a > 0 ? a : 150);
              stepping = true; paused = false; break;
    case 'n': pauseAtNextNode = true; stepping = false; paused = false; break;
    case 'b': breakAtNodes = a != 0; break;
    case 'v': speedScale = constrain(a, 5, 100); break;
    case 'm': if (a >= MODE_MAZE && a <= MODE_MOTOR_TEST && a != mode) {
                mode = a; abortRequested = true; resetPending = true;
                stepping = false; manualLeft = manualRight = 0;
                pickupState = 0;                             // never leave the wheels locked
                Serial.print("# mode "); Serial.println(mode);
              }
              break;
    case 'd': manualLeft = constrain(a, -255, 255); manualRight = constrain(b, -255, 255);
              manualUntil = millis() + MANUAL_TIMEOUT_MS; break;
    case 'j': manualLeft = constrain(a, -255, 255); manualRight = constrain(b, -255, 255);
              manualUntil = millis() + constrain(c, 0, 5000); break;
    case 'x': paused = true; stepping = false; pauseAtNextNode = false;
              manualLeft = manualRight = 0; manualUntil = millis(); pickupState = 0; break;
    case 'z': abortRequested = true; resetPending = true; Serial.println("# route reset"); break;
    case 't': if (a >= 0 && a <= 8) {                        // t <sensor 0-7, or 8 = all> <value>
                for (int i = 0; i < 8; i++) if (a == 8 || a == i) threshold[i] = constrain(b, 0, 1023);
                sendConfig();
              }
              break;
    case 'a': doubleRead = a != 0; break;
    case 'i': leftReversed = a != 0; rightReversed = b != 0;  // i <left 0|1> <right 0|1> reverse motors
              Serial.print("# reversed: left "); Serial.print(leftReversed);
              Serial.print(" right "); Serial.println(rightReversed); break;
    case 'g': captureSensors(constrain(a, 1, 2000)); break;    // g <n> fast sensor capture
    case 'l': lineLostMs = constrain(a, 0, 2000); sendConfig();             // l <ms> line-lost time
              Serial.print("# line lost after "); Serial.print(lineLostMs); Serial.println(" ms"); break;
    case 'f': cornerForwardMm = constrain(a, 0, 300); sendConfig();
              Serial.print("# corner forward "); Serial.print(cornerForwardMm); Serial.println(" mm"); break;
    case 'h': turn90Ticks = constrain(a, 1, 5000); sendConfig();
              Serial.print("# 90 degree turn = "); Serial.print(turn90Ticks); Serial.println(" ticks"); break;
    case 'c': if (a == 1 || a == 2) {                        // c <servo 1|2> <angle> gripper, may be <0 / >180
                int ang = constrain(b, -90, 270);
                if (a == 1) { liftCur = liftTarget = ang; gripperWrite(gripper1, ang); }
                else        { clawCur = clawTarget = ang; gripperWrite(gripper2, ang); }
              }
              break;
    case 'y': pickupTriggerMm = constrain(b, 10, SONAR_MAX_MM);          // y <0|1> <mm> <ms> auto pick-up
              pickupStepMs = constrain(c, 50, 5000);
              pickupArm(a != 0); break;
    case 'Y': gripOpen = a; gripClosed = b; liftForward = c; liftBack = d; break;   // Y <open> <closed> <fwd> <back>
    case 'W': savePickup(); Serial.println("# pick-up settings saved on the robot"); break;
    case 'k': noInterrupts(); leftTicks = rightTicks = 0; interrupts(); break;
    case 'u': testQuarters = constrain(a, -8, 8); break;
    case 'o': testForwardMm = constrain(a, 0, 2000); break;
    case 'w': saveThresholds(); Serial.println("# settings saved on the robot"); break;
    case 'e': for (int i = 0; i < 8; i++) threshold[i] = THRESHOLD[i];
              lineLostMs = LINE_LOST_MS;
              cornerForwardMm = CORNER_FORWARD_MM;
              turn90Ticks = TURN_90_TICKS;
              sendConfig(); Serial.println("# settings back to config.h (send w to save)"); break;
  }
  applyMotors();
}

void readCommands() {
  static char buf[32];
  static uint8_t len = 0;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (len) { buf[len] = 0; runCommand(buf); len = 0; }
    } else if (len < sizeof(buf) - 1) {
      buf[len++] = ch;
    }
  }
}

// Motors off until resumed; sensors and dashboard stay live
void holdWhilePaused() {
  applyMotors();
  while (paused && pausable() && !abortRequested) {
    runMillis();
    readCommands();
    readSensors();
    sonarService();
    sendTelemetry();
  }
  runMillis();
  applyMotors();
}

// Call often, also from inside long moves (turns, waits)
// Armed and a piece in front? Called only where a stop is fine: manual driving and
// straight line following (not in turns, where the sonar would see walls).
void pickupCheck() {
  static unsigned int seen = 0;
  static uint8_t hits = 0;
  bool mazeWatching = mode == MODE_MAZE && pickupState == 0 && !goingHome && itemsCarried < ITEMS_TO_RESCUE;
  if (!(pickupState == 1 || mazeWatching)) { hits = 0; return; }
  if (sonarReadings == seen) return;
  seen = sonarReadings;
  // two readings in a row, so one noisy echo doesn't trigger it
  hits = (frontDistanceMm >= 0 && frontDistanceMm <= pickupTriggerMm) ? hits + 1 : 0;
  if (hits >= 2) {
    hits = 0;
    manualLeft = manualRight = 0; stopMotors();
    Serial.print("# piece at "); Serial.print(frontDistanceMm); Serial.println(" mm");
    itemsCarried++;
    Serial.print("Item "); Serial.print(itemsCarried);
    Serial.print(" (speed "); Serial.print(driveSpeed()); Serial.println(")");
    if (telemetryOn) sendConfig();
    pickupStep(1);
  }
}

// Steps the running pick-up along (from debugService, so also inside long moves)
void pickupService() {
  gripperRampService();
  if (pickupState < 2) return;
  if (!gripperAtTarget()) { pickupStepAt = runMillis(); return; }   // wait until servo finishes ramping
  unsigned long holdMs = (pickupState == 2) ? 150
                       : (pickupState == 3) ? 300
                       : (pickupState == 6 || pickupState == 10) ? 150
                       : (pickupState == 7) ? 100
                       : (pickupState == 8) ? 50
                       : (pickupState == 9) ? (unsigned long)PICKUP_JOLT_MS
                       : (unsigned long)pickupStepMs;
  if (runMillis() - pickupStepAt >= holdMs) {
    if (pickupState == 3 && itemsCarried >= ITEMS_TO_RESCUE) {
      pickupState = 10;
      pickupStepAt = runMillis();
      liftTarget = liftHold;                            // lift off floor and keep holding the last piece
      clawTarget = gripClosed;
      Serial.println("# pickup hold last item, leaving maze");
    } else if (pickupState < 5) pickupStep(pickupState);       // state n = step n-1, so this is the next step
    else if (pickupState == 5) {
      pickupState = 6;
      pickupStepAt = runMillis();
      liftTarget = liftPush;                            // swing down to 50 deg, claw stays open
      clawTarget = gripOpen;
      Serial.println("# pickup swing down");
    } else if (pickupState == 6) {
      pickupState = 7;
      pickupStepAt = runMillis();
      liftTarget = liftPushBack;                        // swing back to push the piece down
      clawTarget = gripOpen;
      Serial.println("# pickup push down");
    } else if (pickupState == 7) {
      pickupState = 8;
      pickupStepAt = runMillis();
      gripperReady();                                   // smoothly return arm to driving angle, claw stays open
      Serial.println("# pickup return arm");
    } else if (pickupState == 8) {
      pickupState = 9;
      pickupStepAt = runMillis();
      Serial.println("# pickup jolt");
      applyMotors();                                    // quick fast forward burst to settle piece into bin
    } else {
      pickupState = 0;
      Serial.println("# pickup done");
      applyMotors();                                    // hand wheels back to normal driving
    }
  }
}

void debugService() {
  readCommands();
  sonarService();
  pickupService();
  if (stepping && (long)(runMillis() - stepEnd) >= 0) { stepping = false; paused = true; }
  sendTelemetry();
  if (paused && pausable()) holdWhilePaused();
}

// Called when the robot reaches a node, after deciding what to do there
void nodeEvent() {
  if (pauseAtNextNode || breakAtNodes) {
    pauseAtNextNode = false;
    stepping = false;
    paused = true;
    Serial.println("# paused at node");
  }
  debugService();
}

void manualRun() {
  if ((long)(millis() - manualUntil) >= 0) manualLeft = manualRight = 0;
  readSensors();
  lineError();
  pickupCheck();
  drive(manualLeft, manualRight);          // held at 0 by applyMotors() while grabbing
}


// =====================================================================
// SETUP & LOOP
// =====================================================================

void setup() {
  Serial.begin(115200);
  pinMode(LEFT_MOTOR_PIN1, OUTPUT);  pinMode(LEFT_MOTOR_PIN2, OUTPUT);
  pinMode(RIGHT_MOTOR_PIN1, OUTPUT); pinMode(RIGHT_MOTOR_PIN2, OUTPUT);
  pinMode(LED_BUILTIN_RX, OUTPUT);
  pinMode(LEFT_ENCODER_PIN, INPUT_PULLUP);
  pinMode(RIGHT_ENCODER_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(LEFT_ENCODER_PIN), leftTick, RISING);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENCODER_PIN), rightTick, RISING);
  pinMode(SONAR_TRIG_PIN, OUTPUT);
  pinMode(SONAR_ECHO_PIN, INPUT);
  if (sonarUsesInterrupt) attachInterrupt(digitalPinToInterrupt(SONAR_ECHO_PIN), echoChange, CHANGE);
  stopMotors();
  gripperSetImmediate(GRIPPER_SERVO1_START, GRIPPER_SERVO2_START);   // set the angle first, so attach() doesn't jump to 90
  gripper1.attach(GRIPPER_SERVO1_PIN, GRIPPER_PULSE_MIN, GRIPPER_PULSE_MAX);   // limits only; angles use gripperWrite()
  gripper2.attach(GRIPPER_SERVO2_PIN, GRIPPER_PULSE_MIN, GRIPPER_PULSE_MAX);

  // Blink 3 times on every start. If you see this in the middle of a run,
  // the Arduino reset itself (usually the battery voltage dropped).
  for (int i = 0; i < 3; i++) {
    statusLed(true);  delay(150);
    statusLed(false); delay(150);
  }
  Serial.println("Program started");

  computeWayHome();
  loadRoute();
  Serial.println(loadThresholds() ? "Settings: saved on robot" : "Settings: config.h");
  Serial.println(loadPickup() ? "Pick-up: saved on robot" : "Pick-up: config.h");

  // 3 s to put the robot down: at the start, on the line, facing WEST.
  // The dashboard already works during this time.
  unsigned long t0 = millis();
  while (millis() - t0 < 3000 && !abortRequested) {
    readCommands();
    readSensors();
    sonarService();
    sendTelemetry();
  }
}

void loop() {
  debugService();
  if (abortRequested) {            // mode change or route reset
    abortRequested = false;
    stopMotors();
    if (resetPending) { resetMaze(); resetPending = false; }
    return;
  }

  // Test moves from the dashboard (calibrating the encoders)
  if (testQuarters) {
    int q = testQuarters; testQuarters = 0;
    turnQuarters(q > 0, abs(q), false, 0, false);      // no snap: shows the raw encoder angle
    return;
  }
  if (testForwardMm) {
    int mm = testForwardMm; testForwardMm = 0;
    int spd = driveSpeed();
    moveTicks(spd, spd, (long)(mm * TICKS_PER_MM), spd);
    return;
  }

  static unsigned long lastRun = 0;
  if (millis() - lastRun < LOOP_MS) return;
  lastRun = millis();

  switch (mode) {
    case MODE_MOTOR_TEST: motorTest();      break;
    case MODE_SENSORS:    printSensors();   break;
    case MODE_LINE_TEST:  testLineFollow(); break;
    case MODE_MANUAL:     manualRun();      break;
    default:              mazeRun();        break;
  }
}
