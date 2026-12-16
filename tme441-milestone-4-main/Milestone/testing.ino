void printPose(const char *label) {
  Serial.print(label);
  Serial.print(" x=");
  Serial.print(robot_pose.x);
  Serial.print(" y=");
  Serial.print(robot_pose.y);
  Serial.print(" heading=");
  Serial.println(getHeading());
}

// Drive to each corner of the playpen, pausing 3 seconds at each one
void testCorners() {
  float corners[4][2] = { { 150, 0 }, { 150, 150 }, { 0, 150 }, { 0, 0 } };
  for (int i = 0; i < 4; i++) {
    driveToPoint(corners[i][0], corners[i][1]);
    printPose("Corner");
    delay(3000);
  }
  turnTo(0);
  printPose("Home");
}

// Drive straight 100 cm. Measure how far it really went.
void testStraight() {
  driveDistance(100);
  printPose("Straight");
}

// Spin 4 full turns. It should end facing exactly the way it started.
void testTurns() {
  for (int i = 0; i < 4; i++) {
    rotateCCW(360);
  }
  printPose("Turns");
}