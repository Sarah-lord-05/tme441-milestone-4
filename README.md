# TME 441 Milestone 4

This Arduino sketch searches a 150 cm square play pen for HuskyLens AprilTags,
grips each detected block, rotates it 180 degrees in the air, releases it at
the nearest boundary, and returns to the starting position and heading.

## Files

- `tme441-milestone-4.ino` initializes the hardware and starts the mission.
- `motor_control.h` implements motor PID control and encoder dead reckoning.
- `driving.ino` provides heading, distance, and point-to-point motion.
- `navigation.ino` sweeps the play pen and routes each held block to its nearest
  boundary.
- `sensors.ino` and `sensors.h` configure the HuskyLens for AprilTag recognition
  and estimate tag range and bearing.
- `manipulation.ino` controls the gripper and 180-degree wrist rotation.
- `april-tags/` contains the configured TAG36H11 tag images.

## Hardware setup before running

The starter motor header's encoder geometry and PID gains are placeholders.
Set the pin assignments, `TICKS_PER_CM`, `TRACK_WIDTH`, and PID gains in
`motor_control.h` to the values calibrated for your robot. The sketch refuses
to start moving while the proportional gain is zero or the encoder geometry is
invalid; do not remove this check as a substitute for tuning.

Install the Arduino `Encoder`, `HuskyLens`, and `Servo` libraries. Connect the
HuskyLens over I2C and configure its AprilTag recognition mode with the tags
used in the play pen. The camera defaults assume 320-pixel image coordinates,
a 5 cm printed tag, and a 250-pixel focal length; calibrate these values in
`sensors.ino` against a measured tag before relying on range estimates.

The gripper and wrist are assumed to be servos on pins 11 and 12. Adjust those
pins and the servo angles in `manipulation.ino` to match the gripper's open,
closed, wrist-home, and 180-degree flip positions. Verify the mechanism on a
secured test block before running the full search.

## Search and removal behavior

The robot sweeps parallel lanes with an 18 cm edge margin and 25 cm spacing.
When a previously unseen tag is detected, its camera-relative range and
bearing estimate determine an approach point. After the flip-and-release
sequence, the robot drives in a straight line to the closest play-pen edge and
resumes the interrupted lane. Each tag ID is handled once, up to four blocks.
After the full sweep it returns to `(0, 0)` with heading zero.

Dead reckoning accumulates error from wheel slip and calibration inaccuracies.
Test the scan margins, camera calibration, gripper offsets, and boundary route
with the robot raised or at low speed before using the play pen.

## AprilTag setup

Configure the HuskyLens to recognize the tags below in order, starting with
`TAG36H11-1`, to calibrate each ID:
[HuskyLens setup guide](https://www.dfrobot.com/blog-13457.html).

| ![tag36h11_1](april-tags/tag36h11_1.png) | ![tag36h11_2](april-tags/tag36h11_2.png) | ![tag36h11_3](april-tags/tag36h11_3.png) |
|:---:|:---:|:---:|
| ![tag36h11_4](april-tags/tag36h11_4.png) | ![tag36h11_5](april-tags/tag36h11_5.png) | ![tag36h11_6](april-tags/tag36h11_6.png) |
| ![tag36h11_7](april-tags/tag36h11_7.png) | ![tag36h11_8](april-tags/tag36h11_8.png) | ![tag36h11_9](april-tags/tag36h11_9.png) |
| ![tag36h11_10](april-tags/tag36h11_10.png) | ![tag36h11_11](april-tags/tag36h11_11.png) | ![tag36h11_12](april-tags/tag36h11_12.png) |
