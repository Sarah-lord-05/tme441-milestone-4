#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include <Arduino.h>
#include <Encoder.h>
#include <math.h>

// Define robot pose struct
struct RobotPose {
  float x;      // X position [cm]
  float y;      // Y position [cm]
  float theta;  // Heading [rad]
  float s;      // Total distance traveled [cm]
};

// Define robot pose variables
RobotPose robot_pose = {0, 0, 0, 0};  // Initialize to origin

// Define constants used for dead reckoning
const float TICKS_PER_CM = 65.0;  // Number of encoder ticks per centimeter of travel
const float TRACK_WIDTH = 15.0;    // Distance between wheels [cm]

// Define motor control pins
#define RMOTOR 0
#define RMOTOR_DIR_A 8
#define RMOTOR_DIR_B 9
#define RMOTOR_SPD 10

#define LMOTOR 1
#define LMOTOR_DIR_A 5
#define LMOTOR_DIR_B 6
#define LMOTOR_SPD 7

// Define PID options
#define PID_INT 20       // PID update interval [ms]
#define PID_REP_INT 250  // PID report interval [ms]

/* Global variables for PID motor control. You will need to tune these
*  parameters for your own robot. */
const float K_P = 0.00;    // Proportional gain
const float K_I = 0.000;  // Integral gain
const float K_D = 0.0;    // Derivative gain (damping)
const long max_err_i =
    K_I > 0.0 ? static_cast<long>(255.0 / (K_I > 0.0 ? K_I : 1.0)) : 0;

long last_enc_l = 0;  // Last encoder position [steps]
long last_enc_r = 0;
unsigned long last_pid_time = 0;  // Time of last control loop update [ms]
unsigned long last_pid_rep_time = 0;
long err_int_l = 0;  // Error integrals
long err_int_r = 0;
long last_speed_l = 0;  // Previous measured speed [steps/sec]
long last_speed_r = 0;

// Attach encoders
Encoder enc_l(19, 18);  // Change pin numbers to match your own circuit
Encoder enc_r(21, 20);

/* Configure motor direction and PWM pins as outputs. */
void initMotors() {
  pinMode(LMOTOR_DIR_A, OUTPUT);
  pinMode(LMOTOR_DIR_B, OUTPUT);
  pinMode(LMOTOR_SPD, OUTPUT);

  pinMode(RMOTOR_DIR_A, OUTPUT);
  pinMode(RMOTOR_DIR_B, OUTPUT);
  pinMode(RMOTOR_SPD, OUTPUT);
}

/* Turn motor on at desired speed
*
*  @param motor Which motor to turn on (LMOTOR or RMOTOR).
*  @param speed Desired speed, -255 to 255. Negative = backwards.
*/
void motorOn(int motor, int speed) {
  if (motor == LMOTOR) {
    digitalWrite(LMOTOR_DIR_A, (speed > 0));
    digitalWrite(LMOTOR_DIR_B, !(speed > 0));
    analogWrite(LMOTOR_SPD, abs(speed));
  } else if (motor == RMOTOR) {
    digitalWrite(RMOTOR_DIR_A, (speed > 0));
    digitalWrite(RMOTOR_DIR_B, !(speed > 0));
    analogWrite(RMOTOR_SPD, abs(speed));
  }
}

/* Stop one motor using electronic braking.
 * @param motor Motor identifier: LMOTOR or RMOTOR.
 */
void motorHalt(int motor) {
  if (motor == LMOTOR) {
    digitalWrite(LMOTOR_DIR_A, LOW);
    digitalWrite(LMOTOR_DIR_B, LOW);
    digitalWrite(LMOTOR_SPD, HIGH);
  } else if (motor == RMOTOR) {
    digitalWrite(RMOTOR_DIR_A, LOW);
    digitalWrite(RMOTOR_DIR_B, LOW);
    digitalWrite(RMOTOR_SPD, HIGH);
  }
}

/* Clear PID history and synchronize encoder/time samples. */
void resetPID() {
  last_speed_l = 0;
  last_speed_r = 0;
  err_int_l = 0;
  err_int_r = 0;
  last_enc_l = enc_l.read();
  last_enc_r = enc_r.read();
  last_pid_time = millis();
}

/* Update motor outputs and dead-reckoned pose at the PID interval.
 * @param speed_l Desired left wheel speed in encoder ticks per second.
 * @param speed_r Desired right wheel speed in encoder ticks per second.
 * @param report Whether periodic motor and pose telemetry is printed.
 */
void updatePID(long speed_l, long speed_r, bool report) {

  unsigned long curr_time = millis();  // Get current clock time
  unsigned long dt = curr_time - last_pid_time;

  if (dt >= PID_INT && dt > 0) {
    // Calculate motor speeds
    long curr_enc_l = enc_l.read();
    long curr_enc_r = enc_r.read();

    long speed_meas_l = (1000 * (curr_enc_l - last_enc_l)) / dt;
    long speed_meas_r = (1000 * (curr_enc_r - last_enc_r)) / dt;

    // Calculate error signals
    long err_l = speed_l - speed_meas_l;
    long err_r = speed_r - speed_meas_r;

    // Update error integrals, with anti-windup correction.
    if (K_I > 0.0) {
      err_int_l = constrain(err_int_l + err_l * static_cast<long>(dt),
                            -max_err_i, max_err_i);
      err_int_r = constrain(err_int_r + err_r * static_cast<long>(dt),
                            -max_err_i, max_err_i);
    }

    // Calculate control signals
    int u_P_l = K_P * err_l;
    int u_P_r = K_P * err_r;
    int u_I_l = K_I * err_int_l;
    int u_I_r = K_I * err_int_r;
    int u_D_l = static_cast<int>(
        K_D * (speed_meas_l - last_speed_l) * 1000.0 / dt);
    int u_D_r = static_cast<int>(
        K_D * (speed_meas_r - last_speed_r) * 1000.0 / dt);

    int u_l = constrain(int(u_P_l + u_I_l + u_D_l), -255, 255);
    int u_r = constrain(int(u_P_r + u_I_r + u_D_r), -255, 255);

    // Update robot pose using wheel increments and the midpoint heading.
    float delta_s_l = (curr_enc_l - last_enc_l) / TICKS_PER_CM;  // Distance traveled by left wheel [cm]
    float delta_s_r = (curr_enc_r - last_enc_r) / TICKS_PER_CM;  // Distance traveled by right wheel [cm]
    float delta_s = (delta_s_l + delta_s_r) / 2.0;  // Average distance traveled [cm]
    float half_delta_theta = (delta_s_r - delta_s_l) / TRACK_WIDTH / 2.0;  // Change in heading [radians]

    robot_pose.x += delta_s * cos(robot_pose.theta + half_delta_theta);
    robot_pose.y += delta_s * sin(robot_pose.theta + half_delta_theta);
    robot_pose.theta += 2.0 * half_delta_theta;
    while (robot_pose.theta > PI) {
      robot_pose.theta -= 2.0 * PI;
    }
    while (robot_pose.theta < -PI) {
      robot_pose.theta += 2.0 * PI;
    }

    robot_pose.s += fabs(delta_s);

    // Update "memory" variables
    last_enc_l = curr_enc_l;
    last_enc_r = curr_enc_r;
    last_pid_time = curr_time;
    last_speed_l = speed_meas_l;
    last_speed_r = speed_meas_r;

    // Set motor speeds
    motorOn(LMOTOR, u_l);
    motorOn(RMOTOR, u_r);

    // Report values to Serial Monitor
    if (report && (curr_time - last_pid_rep_time) > PID_REP_INT) {
      Serial.print("time:");
      Serial.print(curr_time);
      Serial.print(", v_meas_l:");
      Serial.print(speed_meas_l);
      Serial.print(", v_meas_r:");
      Serial.print(speed_meas_r);
      Serial.print(", pwm_l:");
      Serial.print(u_l);
      Serial.print(", pwm_r:");
      Serial.println(u_r);
      Serial.print(", position: x=");
      Serial.print(robot_pose.x);
      Serial.print(", y=");
      Serial.print(robot_pose.y);
      Serial.print(", theta=");
      Serial.println(robot_pose.theta);

      last_pid_rep_time = curr_time;
    }
  }

}

/* Verify the required calibrated values are present before enabling motion.
 * @return True when encoder geometry and proportional control are configured.
 */
bool isDriveConfigurationValid() {
  return TICKS_PER_CM > 0.0 && TRACK_WIDTH > 0.0 && K_P > 0.0;
}

#endif
