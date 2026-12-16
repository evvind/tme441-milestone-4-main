/* driving.ino
 *  This code allows the robot to drive in a straight line and then turn in place.
 *  Distances and angles are converted to encoder ticks, and the robot
 *  runs the PID controller until the average of both encoders reaches
 *  that many ticks.
 */

float ticks_per_cm = 62.5;        // encoder ticks per cm of travel (measured)
float track_width_cm = 17.4;  // distance between the two wheels (measured)

int drive_speed = 1000;  // straight driving speed [ticks/sec]
int turn_speed = 150;     // turning speed [ticks/sec]

/* Drive straight a set distance
 *  distance_cm: how far to drive in cm (negative = backwards)
 */
void driveDistance(float distance_cm) {
  long target = abs((long)(ticks_per_cm * distance_cm));  // ticks to travel (always positive)

  // Forward if distance is positive, backward if negative
  int speed = (distance_cm > 0) ? drive_speed : -drive_speed;

  long start_l = enc_l.read();  // encoder counts at the start
  long start_r = enc_r.read();
  long traveled = 0;  // average ticks traveled so far

  resetPID();

  while (traveled < target) {
    updatePID(speed, speed, false);

    long moved_l = enc_l.read() - start_l;
    long moved_r = enc_r.read() - start_r;
    traveled = (abs(moved_l) + abs(moved_r)) / 2;  // average of both wheels
  }

  motorHalt(LMOTOR);
  motorHalt(RMOTOR);
  delay(500);
  updateRobotPose(enc_l.read(), enc_r.read());
}

/* Spin in place
 *  angle_deg: degrees to turn (positive = counterclockwise, negative = clockwise)
 */
void rotateCCW(float angle_deg) {
  // Each wheel travels along a circle with diameter = track width
  
  long target = (PI * track_width_cm * ticks_per_cm * abs(angle_deg) / 360);

  // CCW if angle is positive, CW if negative
  int speed = (angle_deg > 0) ? turn_speed : -turn_speed;

  long start_l = enc_l.read();
  long start_r = enc_r.read();
  long traveled = 0;

  Serial.println(speed);

  resetPID();

  while (traveled < target) {
    updatePID(-speed, speed, false);  // wheels spin in opposite directions

    long moved_l = enc_l.read() - start_l;
    long moved_r = enc_r.read() - start_r;
    traveled = (abs(moved_l) + abs(moved_r)) / 2;
  }

  motorHalt(LMOTOR);
  motorHalt(RMOTOR);
  delay(500);
  updateRobotPose(enc_l.read(), enc_r.read());
}

/* Get the robot's heading from dead reckoning
 *  @return Heading [deg]. 0 = start heading, positive = counterclockwise
 */
float getHeading() {
  return robot_pose.theta * 180 / PI;
}

/* Turn to face a heading, taking the shortest way around
 *  heading_deg: heading to face [deg], measured the same way as getHeading()
 */
void turnTo(float heading_deg) {
  float error = heading_deg - getHeading();
  while (error > 180) { error -= 360; }
  while (error < -180) { error += 360; }
  if (abs(error) > 2) { rotateCCW(error); }
}

/* Reverse back to the starting corner and face the starting heading.
 *  Driving backwards keeps the claw away from blocks set down near the corner.
 */
void returnHome() {
  float heading = atan2(-robot_pose.y, -robot_pose.x) * 180 / PI;
  turnTo(heading + 180);
  driveDistance(-sqrt(sq(robot_pose.x) + sq(robot_pose.y)));
  turnTo(0);
}
/* Turn toward a point and drive straight to it
 *  x, y: point in the playpen [cm]
 */
void driveToPoint(float x, float y) {
  float dx = x - robot_pose.x;
  float dy = y - robot_pose.y;
  turnTo(atan2(dy, dx) * 180 / PI);
  driveDistance(sqrt(sq(dx) + sq(dy)));
}
