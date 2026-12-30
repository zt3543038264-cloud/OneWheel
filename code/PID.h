#ifndef MOTO_BALANCE_PID_H
#define MOTO_BALANCE_PID_H

/* Return the signed difference between two angles in [-180, 180]. */
static inline float moto_angle_delta_deg(float angle,float reference)
{
    const float delta=angle-reference;
    if (delta>180.0f) return delta-360.0f;
    if (delta< -180.0f) return delta+360.0f;
    return delta;
}

enum {
    MOTO_DRIVE_TILT = 0u, /* Direct slew-limited tilt offset (deg); yields velocity loop while held */
    MOTO_DRIVE_VEL  = 1u  /* Target wheel velocity (cnt/s) tracked by the 5 ms velocity outer loop */
};

void moto_pid_reset(void);
unsigned char moto_pid_ctrl_mode(void);
void moto_pid_set_drive(unsigned char mode, float roll_cmd, float pitch_cmd);
float moto_pid_roll_cmd_deg(void);
float moto_pid_pitch_cmd_deg(void);
/* Call every 5 ms with orthogonal encoder speeds (counts/s):
 * roll_vel_cps = 0.5*(speed_L - speed_R), pitch_vel_cps = 0.5*(speed_L + speed_R). */
void moto_pid_velocity_5ms(float roll_vel_cps, float pitch_vel_cps,
                           unsigned char roll_bal_active, unsigned char pitch_bal_active);
/* Independent 5 ms left/right motor velocity PI inner loop (used in Ctrl Mode 2 / VEL TEST). */
void moto_pid_motor_vel_targets(float left_tgt_cps, float right_tgt_cps);
void moto_pid_motor_vel_5ms(float left_meas_cps, float right_meas_cps, unsigned char active);
float moto_pid_motor_pwm_left(void);
float moto_pid_motor_pwm_right(void);
/* Call every 2 ms with a body angle in degrees, its rate in deg/s, and
 * optional yaw outer-loop error (deg) and rate (deg/s):
 * yaw_mode: 0 = disabled (default), 1 = yaw rate damping only, 2 = yaw rate + angle. */
float moto_pid_balance_2ms(float angle_deg, float rate_dps, float yaw_err_deg, float yaw_rate_dps, unsigned char yaw_mode);
float moto_pid_pitch_2ms(float pitch_deg, float pitch_rate_dps);

float moto_pid_rate_test_2ms(float rate_dps);
float moto_pid_pitch_rate_test_2ms(float pitch_rate_dps);
float moto_pid_target_rate(void);
float moto_pid_pitch_target_rate(void);

#endif
