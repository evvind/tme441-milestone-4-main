/* navigation.ino
*  Functions for pointing at and approaching blocks with the HuskyLens camera
*
*  @author Matthew Ford
*/

/* Rotate robot to point to the specified April tag.
*
*  The camera is in front of the wheel axle, so the robot only needs to turn
*  part of the angle the camera sees. It also turns a little less than that
*  (TURN_GAIN) so it doesn't overshoot and swing back and forth.
*
*  @param tag_id ID number of the desired tag
*  @return
*     1 = Success
*    -1 = Searched unsuccessfully for 30 sec
*    -2 = Other error, or lost connection with HuskyLens
*/
int pointToTag(int tag_id) {
  long start_time = millis();
  int last_x = 160;  // Where the tag was last seen

  while ((millis() - start_time) < 30000) {
    int x = getObjCenterX(tag_id);

    if (x == -2) {  // HuskyLens error
      return -2;
    } else if (x == -1) {  // Tag not found. Turn toward where it was last seen.
      rotateCCW((last_x > 160) ? -35 : 35);
      delay(300);
    } else if (abs(x - 160) < CENTER_TOL) {  // Tag is centered
      return 1;
    } else {  // Tag not centered. Turn toward it.
      last_x = x;
      float range = rangeToTag(tag_id);
      if (range <= 0) { range = 50; }  // Camera missed the range this frame

      float angle = ((160 - x) / 5.55) * (PI / 180);  // Angle seen by camera [rad]
      float theta = atan2(range * sin(angle), CAMERA_OFFSET + range * cos(angle));
      rotateCCW(TURN_GAIN * theta * 180 / PI);
      delay(300);  // Let the camera catch up after turning
    }
  }

  return -1;  // Timeout
}

/* Drive toward a block with the camera until it is about HANDOFF_RANGE cm
*  away, re-centering on the tag before each leg. The camera never drives the
*  robot closer than that, so it can't get confused by the top face.
*
*  @param tag_id ID number of the block's tag
*  @return
*     1 = Block is in sensor range
*    -1 = Lost the tag
*    -2 = Lost connection with HuskyLens
*/
int approachWithCamera(int tag_id) {
  for (int leg = 0; leg < 6; leg++) {
    int status = pointToTag(tag_id);
    if (status != 1) { return status; }

    int range = rangeToTag(tag_id);
    for (int i = 0; i < 3 && range < 0; i++) {  // Retry missed frames
      delay(100);
      range = rangeToTag(tag_id);
    }
    if (range < 0) { return 1; }  // Probably too close to read. Let the sensor check.

    Serial.print(F("Camera range: "));
    Serial.println(range);
    if (range <= HANDOFF_RANGE + 5) { return 1; }

    driveDistance(min(range - HANDOFF_RANGE, MAX_LEG));
  }
  return 1;
}
