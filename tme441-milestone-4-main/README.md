# Milestone 4 - Cleaning up the Playpen

At Milestone 4, your robot is capable of completing a complex task including
autonomous navigation,decision-making, and object manipulation.

See Canvas for detailed specifications.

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

In this milestone, your robot will need to keep track of its position so it can
scan the map without relying on April tags.

Dead reckoning estimates a robot's pose from its previous pose and wheel encoder
measurements. For a two-wheel differential-drive robot, let $s_L$ and $s_R$ be
the distances traveled by the left and right wheels, $b$ the distance between
the wheels, and $(x, y, \theta)$ the robot pose. The difference equations are:

$$ \Delta s  = (\Delta s_L + \Delta s_R) / 2 $$
$$\Delta \theta  = (\Delta s_R - \Delta s_L) / b $$
$$x'  = x + (\Delta s) \cos(\theta + \Delta \theta / 2) $$
$$y'  = y + (\Delta s) \sin(\theta + \Delta \theta / 2) $$
$$\theta'  = \theta + \Delta \theta $$

Using the midpoint heading $\theta + \Delta \theta/2$ reduces error during
turns. Encoder-based dead reckoning accumulates error over time because of wheel
slip, uneven surfaces, and measurement errors.

The pose should be updated frequently to minimize errors, but not too frequently
that it uses unnecessary CPU time. In this implemention, the pose is updated at
the same frequency as the PID controller.

The pose is stored in a global variable `robot_pose`:

```cpp
struct RobotPose {
  float x;      // X position [cm]
  float y;      // Y position [cm]
  float theta;  // Heading [rad]
  float s;      // Total distance traveled [cm]
};
```

## Instructions

1. Create your own public GitHub repository called `tme441-milestone-4` and
   invite all of your teammates as collaborators.

2. Download the updated `motor_control.h` library and replace the following
   quantities with your own values from previous milestones:
    - Arduino pin numbers
    - `TICKS_PER_CM`
    - `TRACK_WIDTH`
    - PID controller gains

3. Create a main sketch file `tme441-milestone-4.ino` **or** copy and rename your
   main sketch file from Milestone 3.

4. Copy any other `*.ino` files from Milestone 3 including functions for driving,
   navigation, sensors and camera, and object manipulation.

## Configuration

Configure your Huskylens to track the April tags below. Make sure to start from the first April tag (`TAG36H11-1`) to calibrate each tag correctly in order. Use the following guide ([link](https://www.dfrobot.com/blog-13457.html?srsltid=AY6E960rshlT9S-poaJeSadM3SKI--pAFmT5GUpqoNRq6440knZfCMS2)) for a quick refresher on setting up your Huskylens.

| ![tag36h11_1](april-tags/tag36h11_1.png) | ![tag36h11_2](april-tags/tag36h11_2.png) | ![tag36h11_3](april-tags/tag36h11_3.png) |
|:---:|:---:|:---:|
| ![tag36h11_4](april-tags/tag36h11_4.png) | ![tag36h11_5](april-tags/tag36h11_5.png) | ![tag36h11_6](april-tags/tag36h11_6.png) |
| ![tag36h11_7](april-tags/tag36h11_7.png) | ![tag36h11_8](april-tags/tag36h11_8.png) | ![tag36h11_9](april-tags/tag36h11_9.png) |
| ![tag36h11_10](april-tags/tag36h11_10.png) | ![tag36h11_11](april-tags/tag36h11_11.png) | ![tag36h11_12](april-tags/tag36h11_12.png) |

