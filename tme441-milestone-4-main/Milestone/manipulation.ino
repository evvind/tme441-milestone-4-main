/* manipulation.ino
*  Functions for picking up, carrying, and flipping blocks.
*  The pickup and flip are the Milestone 3 sequence.
*
*  @author Team AA4
*/

/* Approach a block with the camera, then pick it up using the sensor
*
*  @param tag_id ID number of the block's tag
*  @return true if the robot picked up the block
*/
bool pickUpBlock(int tag_id) {
  if (approachWithCamera(tag_id) != 1) { return false; }

  // Milestone 3: measure with the sensor, drive into the claw, grab, and lift
  moveLift(LIFT_SENSE);
  int range = getBlockDistance();
  moveLift(LIFT_GRAB);
  openClaw();
  driveDistance(range - GRAB_DIST);
  delay(1000);
  closeClaw();
  moveLift(LIFT_CARRY);
  return true;
}

/* Carry the held block across the nearest playpen boundary and flip it
*  upside down.
*/


void removeBlock() {

  turnTo(getNearestEdge() * 90);
  int edge = getNearestEdge();  // Check again, since the block moved while turning
  driveDistance(getEdgeDistance(edge) + DROP_OUTSIDE);
  flipBlock();
}

/* Find the playpen boundary closest to the held block
*
*  @return 0 = right (X = 150), 1 = top (Y = 150), 2 = left (X = 0),
*          3 = bottom (Y = 0). The robot faces edge * 90 degrees to cross it.
*/
int getNearestEdge() {
  int nearest = 0;
  for (int edge = 1; edge < 4; edge++) {
    if (getEdgeDistance(edge) < getEdgeDistance(nearest)) { nearest = edge; }
  }
  return nearest;
}

/* Get the distance from the held block to a playpen boundary
*
*  @param edge Boundary number (see getNearestEdge)
*  @return Distance [cm]
*/
float getEdgeDistance(int edge) {
  float block_x = robot_pose.x + HOLD_DIST * cos(robot_pose.theta);
  float block_y = robot_pose.y + HOLD_DIST * sin(robot_pose.theta);
  if (edge == 0) { return PEN_SIZE - block_x; }
  if (edge == 1) { return PEN_SIZE - block_y; }
  if (edge == 2) { return block_x; }
  return block_y;
}

/* Flip the held block upside down, set it down, and back away (Milestone 3).
*  Ends with the wrist level, the claw open, and the lift in the search position.
*/
void flipBlock() {
  rotateDown();
  moveLift(LIFT_RELEASE);
  openClaw();
  driveDistance(-15);
  svm1.write(80);  // Wrist level again
  delay(1000);
  moveLift(LIFT_SEARCH);
}

/* Move the lift to a position
*
*  @param position Target position [steps from the position at power-on]
*/
void moveLift(int position) {
  stm.setSpeed(10);  // Set speed to 10 RPM
  stm.step(position - lift_position);
  lift_position = position;
  delay(1000);
}

// Close the claw on the block
void closeClaw() {
  svm2.write(90);
  delay(3000);  // Wait for servo to finish moving
}

// Open the claw
void openClaw() {
  svm2.write(180);
  delay(1000);
}

// Turn the wrist to flip the held block
void rotateDown() {
  svm1.write(0);
  delay(1000);
}
