// Minimal gripper servo test, independent of maze_robot.
// Sweeps both servos slowly 0 -> 180 -> 0 and prints the angle (Serial Monitor, 115200).
// Nothing moves -> wiring / servo. Moves here but not in maze_robot -> tell Claude.
// Lift the robot while uploading: the bootloader blinks pin 13, which drives the left motor.
#include <Servo.h>

#define SERVO1_PIN 10
#define SERVO2_PIN  4

Servo s1, s2;

void setup() {
  Serial.begin(115200);
  const int motorPins[] = {11, 13, 5, 6};          // keep the wheels still (floating inputs can creep)
  for (int p : motorPins) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  s1.attach(SERVO1_PIN);
  s2.attach(SERVO2_PIN);
}

void loop() {
  for (int a = 0; a <= 180; a += 10) { s1.write(a); s2.write(a); Serial.println(a); delay(150); }
  for (int a = 180; a >= 0; a -= 10) { s1.write(a); s2.write(a); Serial.println(a); delay(150); }
}
