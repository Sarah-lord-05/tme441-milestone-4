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

$$ \Delta s  = (\Delta s_L + \Delta s_R) / 2 \\
\Delta \theta  = (\Delta s_R - \Delta s_L) / b \\
x'  = x + \Delta s \cos(\theta + \Delta \theta / 2) \\
y'  = y + \Delta s \sin(\theta + \Delta \theta / 2) \\
\theta'  = \theta + \Delta \theta \\
$$

Using the midpoint heading $\theta + \Delta \theta/2$ reduces error during
turns. Encoder-based dead reckoning accumulates error over time because of wheel
slip, uneven surfaces, and measurement errors.

Example C++ implementation:

```cpp

struct Pose {
    double x = 0.0;       // cm
    double y = 0.0;       // cm
    double heading = 0.0; // radians
};

void updatePose(Pose& pose, double leftDistance, double rightDistance,
								double wheelBase) {
	const double distance = (rightDistance + leftDistance) / 2.0;
	const double turn = (rightDistance - leftDistance) / wheelBase;
	const double midpointHeading = pose.heading + turn / 2.0;

	pose.x += distance * std::cos(midpointHeading);
	pose.y += distance * std::sin(midpointHeading);
	pose.heading += turn;
}
```
