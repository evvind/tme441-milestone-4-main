/* sensors.ino
*  Functions for the ultrasonic distance sensor
*
*  @author Team AA4
*/

/**
 * Measure range to target with ultrasonic sensor
 * @return Range to target in centimeters
 */
int rangeToTarget() {
  const int TRIG = 22;  // Pin connected to the ultrasonic sensor TRIG
  const int ECHO = 23;  // Pin connected to the ultrasonic sensor ECHO

  pinMode(TRIG, OUTPUT);
  pinMode(ECHO, INPUT);

  // Send trigger pulse
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(15);
  digitalWrite(TRIG, LOW);

  // Measure echo pulse
  long dt = pulseIn(ECHO, HIGH);

  return dt / 58;  // Estimate range to target
}

/**
 * Measure the distance to the block and print it (Milestone 3).
 * If the sensor never gets a good reading, use HANDOFF_RANGE, which is
 * about where the camera stopped the robot.
 * @return Distance to the block in centimeters
 */
int getBlockDistance() {
  int range = rangeToTarget();
  for (int i = 0; i < 10 && (range == 0 || range > 70); i++) {  // Retry bad readings
    delay(100);
    range = rangeToTarget();
  }
  if (range == 0 || range > 70) { range = HANDOFF_RANGE; }

  Serial.print("Range to target: ");
  Serial.print(range);
  Serial.println(" cm");
  return range;
}
