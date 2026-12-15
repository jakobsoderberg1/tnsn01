#pragma once

// ======================= WHAT TO RUN =======================
// Mode at power-on. The dashboard can switch it at any time.
//   MODE_MAZE        drive the maze route (the real thing)
//   MODE_LINE_TEST   follow the line, turn at every corner
//   MODE_SENSORS     motors off, show sensor readings
//   MODE_MANUAL      drive from the dashboard
//   MODE_MOTOR_TEST  left wheel forward, then right wheel forward
#define START_MODE  MODE_MAZE


// ======================= PINS (Arduino Leonardo) =======================
#define LEFT_MOTOR_PIN1   11
#define LEFT_MOTOR_PIN2   13   // not 10: the Servo library takes Timer1 (PWM on 9/10). 13 is PWM on Timer4
#define RIGHT_MOTOR_PIN1   5
#define RIGHT_MOTOR_PIN2   6

// A wheel turns the wrong way? Set it to true (test first with the
// "reverse" checkboxes on the dashboard, then copy the result here).
#define LEFT_MOTOR_REVERSED   true
#define RIGHT_MOTOR_REVERSED  true

// Line sensors (QTR-8A), index 0 = leftmost seen from behind. A8 = D8, A9 = D9.
// (D3 cannot read analog on the Leonardo, D4/D6/D8/D9/D10/D12 can.)
const int SENSOR_PINS[8] = {A8, A9, A5, A4, A3, A2, A1, A0};

// Status light: the RX LED (pin 13's LED now drives the left motor).
// USB traffic from the dashboard can briefly override it.


// Gripper servos. Any digital pin works (the Servo library uses Timer1, not PWM pins).
// Power them from their own 5V supply with GND shared with the Arduino.
#define GRIPPER_SERVO1_PIN   10
#define GRIPPER_SERVO2_PIN    4
#define GRIPPER_SERVO1_START 90   // angle at power-on (arm up at 90 deg). Check the mechanism can reach it before attaching!
#define GRIPPER_SERVO2_START 50   // angle at power-on (claw open)
// Hard pulse limits in microseconds. Angles keep the standard scale (0 deg = 544 us,
// 180 deg = 2400 us, ~10.3 us per degree), so these allow about -14 to +212 deg.
// Widen carefully: past the servo's internal stop it stalls and gets hot.
#define GRIPPER_PULSE_MIN   400
#define GRIPPER_PULSE_MAX  2600

// Pick-up angles (the dashboard's "Copy for config.h" gives these) and the
// auto pick-up test in manual mode: stop when the sonar sees a piece this close,
// then run the pick-up steps with PICKUP_STEP_MS between them. The dashboard overrides these live.
#define GRIP_CLAW_OPEN      50
#define GRIP_CLAW_CLOSED    28
#define GRIP_LIFT_FORWARD    0
#define GRIP_LIFT_PUSH      50    // arm angle to swing down to after releasing, before pushing back
#define GRIP_LIFT_DRIVE     70    // arm angle while driving (raised to 90 deg)
#define GRIP_LIFT_HOLD      40    // arm angle while holding the last piece out of the maze (claw closed)
#define GRIP_LIFT_BACK     100
#define GRIP_LIFT_PUSH_BACK 110   // arm angle when pushing the released piece down
#define PICKUP_TRIGGER_MM   82
#define PICKUP_STEP_MS     600
#define PICKUP_JOLT_SPEED  255    // fast forward burst after pushing piece down (0..255)
#define PICKUP_JOLT_MS     180    // duration of the fast forward burst (ms)


// Wheel encoders (DFRobot FIT0458: 120:1 gearbox, 960 ticks per wheel turn on channel A).
// Only channel A is used; the direction comes from the motor command.
// Must be interrupt pins: on the Leonardo that is 0, 1, 2, 3 or 7.
#define LEFT_ENCODER_PIN   2
#define RIGHT_ENCODER_PIN  3


// Ultrasonic distance sensor at the front (HC-SR04: VCC 5V, GND, Trig, Echo).
// Echo is on an interrupt pin (7), so it is measured in the background, no waiting.
// (On a non-interrupt pin a short pulseIn is used instead: the loop stalls up
// to ~6 ms every SONAR_PERIOD_MS.)
#define SONAR_TRIG_PIN    12
#define SONAR_ECHO_PIN     7
#define SONAR_PERIOD_MS   60    // time between pings (HC-SR04 needs >= 60 ms)
#define SONAR_MAX_MM    1000    // farther than this counts as "nothing in front"


// ======================= LINE SENSORS =======================
// A sensor sees black when BLACK_DIRECTION * (reading - THRESHOLD) > 15
// Measured: wood ~120-390, line ~850. Can be tuned live on the dashboard and saved there.
const int THRESHOLD[8]       = {250, 250, 250, 250, 250, 250, 250, 350};
const int BLACK_DIRECTION[8] = {  1,   1,   1,   1,   1,   1,   1,   1};
#define SENSOR_DOUBLE_READ false  // read each sensor twice, keep the 2nd. Measured: no help here; toggle on the dashboard


// ======================= SPEED & STEERING =======================
#define DRIVE_SPEED      95    // line following (base speed)
#define GAP_SPEED        74    // slower speed when approaching/crossing a gap (no line)
#define TURN_SPEED      116    // first part of a turn (leaving the old line)
#define SEARCH_SPEED     88    // end of a turn, while looking for the next line
#define FINAL_SPEED_BOOST 10   // extra PWM added to drive/gap/turn/search after grabbing the final item

#define KP           0.015    // steering per unit of line error (error is -2500..+2500)
#define KD           0.18     // damping: steering per unit of error change

#define LOOP_MS              3     // control loop period
#define SIDE_LINE_READINGS   3     // side line must be seen this many readings in a row
#define LINE_LOST_MS       140   // line must be gone this long (ms) before the robot reacts; shorter = glitch. Adjustable on the dashboard

#define MAX_STEER  36   // largest speed difference added/removed per wheel


// ======================= NODES & TURNS =======================
#define TICKS_PER_MM        4.56  // encoder ticks per mm driven = 960 / (pi * 67 mm wheel); check with "forward 100 mm"
#define CORNER_FORWARD_MM    51   // after seeing a side line, drive this far so the wheels stop on the corner. Sensors -> axle = 60 mm, minus ~9 mm coasting. Dashboard
#define TURN_90_TICKS       480   // encoder ticks per wheel for a 90 degree spin. Calibrated with "360" on the dashboard
#define MIN_SPIN_MS          150  // line-lost search only: spin blind at least this long
#define IGNORE_AFTER_TURN_MS 250  // ignore side lines this long after a node, so it isn't counted twice


// ======================= TASK =======================
#define ITEMS_TO_RESCUE 3

// ======================= DEBUG DASHBOARD =======================
#define START_PAUSED       false  // true = wait for "Run" from the dashboard
#define TELEMETRY_MS       50     // dashboard update rate (20 per second)
#define MANUAL_TIMEOUT_MS  300    // manual drive stops if the dashboard goes quiet
