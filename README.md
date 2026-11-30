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
$$x'  = x + \Delta s \cos(\theta + \Delta \theta / 2) $$
$$y'  = y + \Delta s \sin(\theta + \Delta \theta / 2) $$
$$\theta'  = \theta + \Delta \theta $$


Using the midpoint heading $\theta + \Delta \theta/2$ reduces error during
turns. Encoder-based dead reckoning accumulates error over time because of wheel
slip, uneven surfaces, and measurement errors.

The pose should be updated frequently to minimize errors, but not too frequently
that it uses unnecessary CPU time. In this implemention, the pose is updated at
the same frequency as the PID controller.

```cpp

struct RobotPose {
  float x;      // X position [cm]
  float y;      // Y position [cm]
  float theta;  // Heading [rad]
  float s;      // Total distance traveled [cm]
};

void updatePID(long speed_l, long speed_r, bool report) {
    
    ...
    // Update robot pose
    float delta_s_l = (curr_enc_l - last_enc_l) / TICKS_PER_CM;  // Distance traveled by left wheel [cm]
    float delta_s_r = (curr_enc_r - last_enc_r) / TICKS_PER_CM;  // Distance traveled by right wheel [cm]
    float delta_s = (delta_s_l + delta_s_r) / 2.0;  // Average distance traveled [cm]
    float half_delta_theta = (delta_s_r - delta_s_l) / TRACK_WIDTH / 2.0;  // Change in heading [radians]

    // Update position using the midpoint method for better accuracy
    robot_pose.x += delta_s * cos(robot_pose.theta + half_delta_theta);
    robot_pose.y += delta_s * sin(robot_pose.theta + half_delta_theta);

    // Update heading based on total encoder difference to minimize drift
    robot_pose.theta = (enc_r.read() - enc_l.read()) / TICKS_PER_CM / TRACK_WIDTH;
    ...

}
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
