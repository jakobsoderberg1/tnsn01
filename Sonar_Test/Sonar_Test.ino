// Minimal HC-SR04 test, independent of maze_robot.
// Open the Serial Monitor at 115200. Hold a hand 10-50 cm in front.
//   "echo pin stuck HIGH/LOW, no pulse"  -> wiring / power / dead sensor
//   "no echo (timeout)" but pin toggles  -> nothing in range or bad angle
//   "xxx mm"                             -> sensor works
#define TRIG_PIN 12
#define ECHO_PIN  7

void setup() {
  Serial.begin(115200);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);
}

void loop() {
  int before = digitalRead(ECHO_PIN);           // should be LOW between pings
  digitalWrite(TRIG_PIN, HIGH); delayMicroseconds(10); digitalWrite(TRIG_PIN, LOW);
  unsigned long us = pulseIn(ECHO_PIN, HIGH, 40000UL);

  Serial.print("echo pin before ping: "); Serial.print(before ? "HIGH" : "LOW");
  Serial.print("   ");
  if (us == 0) Serial.println(before ? "-> stuck HIGH, no pulse" : "-> no pulse (stuck LOW or no echo)");
  else { Serial.print(us); Serial.print(" us = "); Serial.print(us * 100UL / 583); Serial.println(" mm"); }
  delay(200);
}
