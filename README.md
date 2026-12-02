# Milestone 4 - Putting it all together

At Milestone 4, your robot is capable of completing a complex task including
autonomous navigation,decision-making, and object manipulation.

See Canvas for detailed specifications.

## Files

- `tme441-milestone4.ino`: Main sketch file template
- `motor_control.h`: Updating motor control library with dead reckoning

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

Configure your Huskylens to track the following April tags below:

<table>
  <tr>
    <td align="center"><img src="april-tags/tag36h11_1.png" alt="tag36h11_1" width="180"></td>
    <td align="center"><img src="april-tags/tag36h11_2.png" alt="tag36h11_2" width="180"></td>
    <td align="center"><img src="april-tags/tag36h11_3.png" alt="tag36h11_3" width="180"></td>
  </tr>
  <tr>
    <td align="center"><img src="april-tags/tag36h11_4.png" alt="tag36h11_4" width="180"></td>
    <td align="center"><img src="april-tags/tag36h11_5.png" alt="tag36h11_5" width="180"></td>
    <td align="center"><img src="april-tags/tag36h11_6.png" alt="tag36h11_6" width="180"></td>
  </tr>
  <tr>
    <td align="center"><img src="april-tags/tag36h11_7.png" alt="tag36h11_7" width="180"></td>
    <td align="center"><img src="april-tags/tag36h11_8.png" alt="tag36h11_8" width="180"></td>
    <td align="center"><img src="april-tags/tag36h11_9.png" alt="tag36h11_9" width="180"></td>
  </tr>
  <tr>
    <td align="center"><img src="april-tags/tag36h11_10.png" alt="tag36h11_10" width="180"></td>
    <td align="center"><img src="april-tags/tag36h11_11.png" alt="tag36h11_11" width="180"></td>
    <td align="center"><img src="april-tags/tag36h11_12.png" alt="tag36h11_12" width="180"></td>
  </tr>
</table>

