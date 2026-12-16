/* TME 441
*  Milestone 4 - Cleaning up the playpen
*
*  The robot searches the playpen for blocks with the camera, drives toward
*  each one with the camera, then uses the ultrasonic sensor to pick it up
*  (the Milestone 3 sequence). It carries the block across the nearest
*  boundary, flips it upside down, and returns to the start when done.
*
*  @author Team AA4
*/
#include <Stepper.h>
#include <Encoder.h>
#include "motor_control.h"
#include "HUSKYLENS.h"
#include "Servo.h"

HUSKYLENS cam;
Stepper stm(2048, 30, 32, 31, 33);  // Lift
Servo svm1;  // Wrist (pin 3)
Servo svm2;  // Claw (pin 2)

// Block tags
const int FIRST_TAG = 4;
const int LAST_TAG = 12;
bool finished[LAST_TAG + 1];  // true once a block is removed (or skipped), by tag ID
int tries[LAST_TAG + 1];      // Failed pickups, by tag ID

// Lift positions [steps from the position at power-on], from Milestone 3
const int LIFT_START = 0;              // Position at power-on
const int LIFT_SENSE = 500;            // Sensor can see past the claw
const int LIFT_GRAB = 225;             // Claw at block height
const int LIFT_CARRY = 725;            // Block lifted
const int LIFT_RELEASE = 450;          // Set down a flipped block
const int LIFT_SEARCH = LIFT_START;    // Lift position while using the camera
int lift_position = LIFT_START;

// Camera
const float CAMERA_OFFSET = 12.0;  // [cm] Wheel axle to camera
const int CENTER_TOL = 15;         // [px] Close enough to centered
const float TURN_GAIN = 0.8;       // Turn this fraction of the angle to avoid overshooting
const float TOP_FACE_RATIO = 0.7;  // Tags shorter than this x width are the top face
const int HANDOFF_RANGE = 35;      // [cm] Switch from camera to sensor at this range
const int MAX_LEG = 40;            // [cm] Re-center on the tag at least this often

// Playpen and robot measurements [cm]
const float PEN_SIZE = 150;
const int GRAB_DIST = 5;         // Sensor to front of a held block (measure this)
const float HOLD_DIST = 20;      // Wheel axle to center of a held block (measure this)
const float DROP_OUTSIDE = 10;   // Boundary to center of a removed block

// 0 = full run, 1 = drive to each corner, 2 = drive straight 100 cm, 3 = spin 4 full turns
const int TEST_MODE = 0;

int main() {
  init();
  Serial.begin(115200);  // USB serial for debugging
  Serial3.begin(9600);   // HuskyLens
  initMotors();

  // Milestone 3 starting position: wrist level, claw open
  svm1.attach(3, 500, 2500);
  svm2.attach(2, 500, 2500);
  svm1.write(80);
  svm2.write(180);
  delay(1000);

  while (!cam.begin(Serial3)) {
    Serial.println(F("Begin failed!"));
    Serial.println(F("1.Please recheck the \"Protocol Type\" in HUSKYLENS (General Settings>>Protocol Type>>Serial 9600)"));
    Serial.println(F("2.Please recheck the connection."));
    delay(100);
  }
  Serial.println("HuskyLens Connected!");
  cam.writeAlgorithm(ALGORITHM_TAG_RECOGNITION);
  delay(1000);

  // Start dead reckoning at the corner (0, 0), facing along X
  enc_l.write(0);
  enc_r.write(0);
  robot_pose = {0, 0, 0, 0};
  resetPID();
  if (TEST_MODE == 1) { testCorners(); while (true) {} }
  if (TEST_MODE == 2) { testStraight(); while (true) {} }
  if (TEST_MODE == 3) { testTurns(); while (true) {} }

  moveLift(LIFT_SEARCH);

  int blocks_removed = 0;
  while (blocks_removed < 4) {
    int tag_id = searchForBlock();
    if (tag_id == -1) { break; }  // No blocks left

    Serial.print("Going to block: ");
    Serial.println(tag_id);

    if (pickUpBlock(tag_id)) {
      removeBlock();
      finished[tag_id] = true;
      blocks_removed++;
    } else {
      moveLift(LIFT_SEARCH);
      if (++tries[tag_id] >= 3) { finished[tag_id] = true; }  // Give up on it
    }
  }

  returnHome();

  Serial.print("Dead-reckoned location: x=");
  Serial.print(robot_pose.x, 2);
  Serial.print(" cm, y=");
  Serial.print(robot_pose.y, 2);
  Serial.print(" cm, theta=");
  Serial.print(getHeading(), 2);
  Serial.println(" deg");

  while (true) {}  // Done. Stay here so the servos hold their position.
}

/* Look for a block from where the robot is. If there is none, look from the
*  middle of the playpen.
*
*  @return Tag ID of a block, or -1 if no blocks are left
*/
/* Turn in a full circle, checking the camera every 30 degrees.
*  Each scan turns the opposite way from the last one, so turning errors
*  cancel out instead of adding up.
*
*  @return Tag ID of the first block seen, or -1 if none
*/
/* Look for a block from where the robot is. If there is none, look from the
*  middle of the playpen.
*
*  @return Tag ID of a block, or -1 if no blocks are left
*/
int searchForBlock() {
  int tag_id = scanForBlock();
  if (tag_id != -1) { return tag_id; }

  // Drive to the middle of the playpen and look again
  float dx = PEN_SIZE / 2 - robot_pose.x;
  float dy = PEN_SIZE / 2 - robot_pose.y;
  float distance = sqrt(sq(dx) + sq(dy));
  if (distance > 10) {
    turnTo(atan2(dy, dx) * 180 / PI);
    driveDistance(distance);
  }
  return scanForBlock();
}
int scanForBlock() {
  static bool clockwise = false;  // Keeps its value between calls
  float step = clockwise ? -30 : 30;
  clockwise = !clockwise;         // Go the other way next time

  for (int i = 0; i < 12; i++) {
    int tag_id = findBlock();
    if (tag_id != -1) { return tag_id; }
    rotateCCW(step);
  }
  return -1;
}

/* Turn in a full circle, checking the camera every 30 degrees
*
*  @return Tag ID of the first block seen, or -1 if none
*/

