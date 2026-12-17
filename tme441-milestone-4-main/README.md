# Milestone 4 - Cleaning up the Playpen
Team AA4
Evvin Deaderick, Tim Grant, Jack Gatpatan, Drake Cope

In this milestone, we were tasked with cleaning up a specified area of blocks that had tags on each side while starting from one cornor of the area set to positions (0,0). 
The blocks had to be rotovated to a different face then the one that they started with, alongside being brought to the nearest boundary edge from which the block had been
grabbed and lifted by the robot. After collecting between 2 to 4 blocks, the robot must be able to return to its starting position from the beginning of the task while at
no point leaving the bounderies of the designated task area.

## Files

- `tme441-milestone4.ino`: Main file in which the code is run, contains the constants and call functions for the operation of the task.
- `motor_control.h`: Updating motor control library with dead reckoning
- `sensors.ino`: Measures the distance to the target and converts it to centimeter using ultrasonic sensor. If the measurement is 0, the distance would be based of the camera's last reading.
- `camera.ino`: File that contains the driving functions of the robot to call when needed.
- `manipulation.ino`: File that contains the functions for grabbing, dropping, lifting, and turning the block. Also has code for getting distance from the block to the nearest boundary.
- `testing.ino`: File containing code for testing the robot's movement based on provided instructions, such as navigating to each of the boundary cornors.

## Dead reckoning
For the main navigation method used in this milestone, we made use of dead reckoning to set the boundaries that the robot
had to stay within and place the blocks beyond alongside being used to keep track of the robots current position to
return to the start.

$$ \Delta s  = (\Delta s_L + \Delta s_R) / 2 $$
$$\Delta \theta  = (\Delta s_R - \Delta s_L) / b $$
$$x'  = x + (\Delta s) \cos(\theta + \Delta \theta / 2) $$
$$y'  = y + (\Delta s) \sin(\theta + \Delta \theta / 2) $$
$$\theta'  = \theta + \Delta \theta $$

To keep track of the positioning that the robot was currently in, we compared the current encoder ticks to the previous
encoder tick count for both left and right encoders. We then converted the result of the comparison to centimeters, with
this update in position occurring every time the robot has finished driving forwards or backwards and turning in either
direction.

```c
float delta_s_l = (curr_enc_l - last_enc_l) / TICKS_PER_CM; 
float delta_s_r = (curr_enc_r - last_enc_r) / TICKS_PER_CM; 
float delta_s = (delta_s_l + delta_s_r) / 2.0; 
float half_delta_theta = (delta_s_r - delta_s_l) / TRACK_WIDTH / 2.0; 

robot_pose.x += delta_s * cos(robot_pose.theta + half_delta_theta); 
robot_pose.y += delta_s * sin(robot_pose.theta + half_delta_theta); 
robot_pose.theta += 2.0 * half_delta_theta; 
robot_pose.s += delta_s; 

last_enc_l = curr_enc_l; 
last_enc_r = curr_enc_r; 
```

If there are no blocks found within the range of the camera, the robot would use dead reckoning to move to the middle of the
work area and do a scan around it to see if there are any blocks left. Should there be a block the robot would continue on
sorting through the blocks until all of them have been sorted, but if there are none left and there are less then 4 blocks the 
robot would break its sequence and return to the starting position of (0,0) as if it had sorted the maximum of 4 blocks.

## Detection
Making use of the Huskylens's ability to visually determine tags, we had the robot start out with doing a rotation with its arm lowered
in search of a block from the beginning. Should no blocks be found, the robot is made to go to the center of the playpen and search
the area around it once more.

```c
float dx = PEN_SIZE / 2 - robot_pose.x; 
float dy = PEN_SIZE / 2 - robot_pose.y; 
float distance = sqrt(sq(dx) + sq(dy)); 
if (distance > 10) { 
  turnTo(atan2(dy, dx) * 180 / PI); 
  driveDistance(distance); 
} 
return scanForBlock(); 
```

Once a block is detected by the husky lens, the robot would first drive to a set distance away from the block after aligning itself
with it and then raise its arm to use the ultrasonic sensor below it to determine the distance from the block. If the ultrasonic sensor
is able to detect the black and give a range to it, the robot will use that range for the approach to grab the block. Should the sensor
not detect the block, the robot will instead use the hand over distance for its distance to move on approach.

```c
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
```

Once a block has been removed from the operating area, the robot mark that block off as being done and would begin searching once more for blocks;
going through the cycle of going to the middle once more if there are no blocks found. Should no blocks be present with the area of operation or the maximum
amount of blocks have been sorted, the robot would return to the starting location.

```c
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
```
## Diagram
```mermaid
flowchart TD
    A["Begin in corner (0,0)<br/>Facing the x+ direction"] --> B["rotate 360 degrees in 30 degree<br/>increments while scanning"]
    B --> C{"Block detected?"}
    C -->|yes| D["Align with block, then<br/>drive until hand over distance"]
    D --> E["Raise arm, detect distance<br/>with ultrasonic sensor."]
    E --> F["Approach block and put in claw"]
    F --> G["Close claw and lift box"]
    G --> H["Turn towards nearest<br/>boundary, drive towards"]
    H --> I["Rotate claw, Lower claw outside boundary,<br/> Open claw, back up"]
    I --> M{"Blocks moved less than 4?"}
    M -->|yes| B

    C -->|no| J{"At center of objective area?"}
    J -->|no| K["Go to Center of objective area"]
    K --> B

    J -->|yes| L["Return to (0,0) backwards"]
    M -->|no| L
```

