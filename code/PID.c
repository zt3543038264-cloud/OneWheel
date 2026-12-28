/* Balance gains, cascade periods and incremental PID from carInHITSZ. */
#include "PID.h"
#include "moto_board.h"
#include "moto_params.h"
#include <math.h>
#include <stdint.h>

typedef struct {
    float angle_integral;
    float target_rate;
    float last_rate_error;
    float prev_rate_error;
    float rate_duty;
    uint8_t angle_divider;
} moto_axis_pid_t;

typedef struct {
    float clean;    /* Slew-limited velocity sample (cnt/s) */
    float filt;     /* Low-lag first-order LPF velocity for cascade PID (cnt/s) */
    float lqi_filt; /* Low-lag first-order LPF velocity for LQI (cnt/s) */
    float integral; /* Velocity outer-loop integral (PID) */
    float lqi_int;  /* Velocity error integral z (cnt = int e_v dt) */
} moto_vel_axis_t;

static moto_axis_pid_t roll_pid, pitch_pid;
static float yaw_rate_filt;
static moto_vel_axis_t roll_vel, pitch_vel;
static volatile float roll_vel_offset, pitch_vel_offset;
static volatile float roll_lqi_v, roll_lqi_z, pitch_lqi_v, pitch_lqi_z;
static volatile signed char roll_lqi_sat, pitch_lqi_sat;
static volatile unsigned char drive_mode;
static volatile float drive_roll_req, drive_pitch_req;
static float drive_roll_tilt_slew, drive_pitch_tilt_slew;
static float drive_roll_vel_slew, drive_pitch_vel_slew;

static float clamp_symmetric(float value, float limit)
{
    if (value > limit) return limit;
    if (value < -limit) return -limit;
    return value;
}

static float slew_toward(float current, float target, float max_step)
{
    const float diff = target - current;
    if (diff > max_step) return current + max_step;
    if (diff < -max_step) return current - max_step;
    return target;
}

static void reset_vel_axis(moto_vel_axis_t *v)
{
    v->clean = v->filt = v->lqi_filt = v->integral = v->lqi_int = 0.0f;
}

static float filter_vel_25ms(moto_vel_axis_t *v, float raw_cps)
{
    if (!isfinite(raw_cps)) raw_cps = v->clean;
    /* Slew-rate & sanity cap reject isolated EMI/chatter spikes without 3-point median dead-time. */
    const float step = clamp_symmetric(raw_cps - v->clean, MOTO_VEL_MAX_STEP_CPS);
    v->clean = clamp_symmetric(v->clean + step, MOTO_VEL_MAX_CPS);
    /* Low-lag LPF (~20 ms time constant at 25 ms period) to avoid cascade velocity-loop phase sway. */
    v->filt += 0.55f * (v->clean - v->filt);
    v->lqi_filt += 0.55f * (v->clean - v->lqi_filt);
    return v->filt;
}

static float apply_deadzone(float u, float dz, float limit)
{
    if (dz <= 0.0f || fabsf(u) < 1.0f) return clamp_symmetric(u, limit);
    /* Smooth ramp over [0, 80] PWM prevents hard chattering at zero crossing. */
    const float mag = fabsf(u);
    const float scale = (mag < 80.0f) ? (mag / 80.0f) : 1.0f;
    const float comp = (u > 0.0f) ? (dz * scale) : (-dz * scale);
    return clamp_symmetric(u + comp, limit);
}

static void update_lqi_velocity_state(moto_vel_axis_t *v, float v_err,
                                      unsigned char active, unsigned char freeze_int,
                                      signed char sat_dir, float k4,
                                      volatile float *out_v, volatile float *out_z)
{
    if (!active)
    {
        v->lqi_int = 0.0f;
        *out_v = 0.0f;
        *out_z = 0.0f;
        return;
    }
    *out_v = v_err;
    const float abs_k4 = fabsf(k4);
    if (abs_k4 <= 1e-6f)
    {
        v->lqi_int = 0.0f;
        *out_z = 0.0f;
        return;
    }
    if (!freeze_int)
    {
        /* Conditional anti-windup: freeze integration when k4*v_err pushes further into saturation. */
        const float delta_u = k4 * v_err;
        const unsigned char winding_up = (unsigned char)(
            (sat_dir > 0 && delta_u > 0.0f) || (sat_dir < 0 && delta_u < 0.0f));
        if (!winding_up)
        {
            const float z_limit = MOTO_LQI_I_PWM_LIMIT / abs_k4;
            v->lqi_int = clamp_symmetric(v->lqi_int + v_err * 0.025f, z_limit);
        }
    }
    *out_z = v->lqi_int;
}

static void reset_axis(moto_axis_pid_t *axis)
{
    axis->angle_integral = axis->target_rate = 0.0f;
    axis->last_rate_error = axis->prev_rate_error = axis->rate_duty = 0.0f;
    axis->angle_divider = 0u;
}

void moto_pid_reset(void)
{
    reset_axis(&roll_pid);
    reset_axis(&pitch_pid);
    yaw_rate_filt = 0.0f;
    reset_vel_axis(&roll_vel);
    reset_vel_axis(&pitch_vel);
    roll_vel_offset = pitch_vel_offset = 0.0f;
    roll_lqi_v = roll_lqi_z = pitch_lqi_v = pitch_lqi_z = 0.0f;
    roll_lqi_sat = pitch_lqi_sat = 0;
    drive_mode = MOTO_DRIVE_TILT;
    drive_roll_req = drive_pitch_req = 0.0f;
    drive_roll_tilt_slew = drive_pitch_tilt_slew = 0.0f;
    drive_roll_vel_slew = drive_pitch_vel_slew = 0.0f;
}

void moto_pid_set_drive(unsigned char mode, float roll_cmd, float pitch_cmd)
{
    if (!isfinite(roll_cmd)) roll_cmd = 0.0f;
    if (!isfinite(pitch_cmd)) pitch_cmd = 0.0f;
    if (mode == MOTO_DRIVE_VEL)
    {
        drive_mode = MOTO_DRIVE_VEL;
        drive_roll_req = clamp_symmetric(roll_cmd, MOTO_REMOTE_VEL_MAX_CPS);
        drive_pitch_req = clamp_symmetric(pitch_cmd, MOTO_REMOTE_VEL_MAX_CPS);
    }
    else
    {
        drive_mode = MOTO_DRIVE_TILT;
        drive_roll_req = clamp_symmetric(roll_cmd, MOTO_REMOTE_TILT_MAX_DEG);
        drive_pitch_req = clamp_symmetric(pitch_cmd, MOTO_REMOTE_TILT_MAX_DEG);
    }
}

float moto_pid_roll_cmd_deg(void)
{
    return drive_roll_tilt_slew;
}

float moto_pid_pitch_cmd_deg(void)
{
    return drive_pitch_tilt_slew;
}

void moto_pid_velocity_25ms(float roll_vel_cps, float pitch_vel_cps,
                            unsigned char roll_bal_active, unsigned char pitch_bal_active)
{
    const float r_filt = filter_vel_25ms(&roll_vel, roll_vel_cps);
    const float p_filt = filter_vel_25ms(&pitch_vel, pitch_vel_cps);
    const unsigned char mode = drive_mode;
    const float r_req = drive_roll_req;
    const float p_req = drive_pitch_req;
    const float vel_step = MOTO_REMOTE_VEL_SLEW_CPS2 * 0.025f;

    if (roll_bal_active)
    {
        const unsigned char roll_tilt_holding = (unsigned char)(
            mode == MOTO_DRIVE_TILT && (fabsf(r_req) > 0.01f || fabsf(drive_roll_tilt_slew) > 0.05f));
        if (roll_tilt_holding)
        {
            /* Yield velocity outer loop while direct Roll tilt is commanded so it does not fight the lean;
             * keep integral frozen so release immediately resumes smooth braking. */
            drive_roll_vel_slew = slew_toward(drive_roll_vel_slew, 0.0f, vel_step);
            roll_vel_offset = 0.0f;
        }
        else
        {
            const float target_vel = (mode == MOTO_DRIVE_VEL) ? r_req : 0.0f;
            drive_roll_vel_slew = slew_toward(drive_roll_vel_slew, target_vel, vel_step);
            const float r_err = r_filt - drive_roll_vel_slew;
            if (moto_parameter[MP_R_VEL_KI] != 0.0f)
                roll_vel.integral = clamp_symmetric(roll_vel.integral + r_err * 0.025f, MOTO_VEL_I_LIMIT);
            else
                roll_vel.integral = 0.0f;
            /* Positive v_roll (L>0, R<0) means drifting left; positive gain leans target Roll negative (right) to brake. */
            roll_vel_offset = clamp_symmetric(
                -(moto_parameter[MP_R_VEL_KP] * r_err +
                  moto_parameter[MP_R_VEL_KI] * roll_vel.integral),
                MOTO_VEL_LEAN_LIMIT);
        }
        const float r_lqi_err = roll_vel.lqi_filt - drive_roll_vel_slew;
        update_lqi_velocity_state(&roll_vel, r_lqi_err, 1u, roll_tilt_holding,
                                  roll_lqi_sat, moto_parameter[MP_R_LQI_K4],
                                  &roll_lqi_v, &roll_lqi_z);
    }
    else
    {
        drive_roll_vel_slew = 0.0f;
        roll_vel.integral = 0.0f;
        roll_vel_offset = 0.0f;
        update_lqi_velocity_state(&roll_vel, 0.0f, 0u, 1u, 0, 0.0f, &roll_lqi_v, &roll_lqi_z);
    }

    if (pitch_bal_active)
    {
        const unsigned char pitch_tilt_holding = (unsigned char)(
            mode == MOTO_DRIVE_TILT && (fabsf(p_req) > 0.01f || fabsf(drive_pitch_tilt_slew) > 0.05f));
        if (pitch_tilt_holding)
        {
            drive_pitch_vel_slew = slew_toward(drive_pitch_vel_slew, 0.0f, vel_step);
            pitch_vel_offset = 0.0f;
        }
        else
        {
            const float target_vel = (mode == MOTO_DRIVE_VEL) ? p_req : 0.0f;
            drive_pitch_vel_slew = slew_toward(drive_pitch_vel_slew, target_vel, vel_step);
            const float p_err = p_filt - drive_pitch_vel_slew;
            if (moto_parameter[MP_P_VEL_KI] != 0.0f)
                pitch_vel.integral = clamp_symmetric(pitch_vel.integral + p_err * 0.025f, MOTO_VEL_I_LIMIT);
            else
                pitch_vel.integral = 0.0f;
            /* Match MP_P_DIR polarity automatically so positive P Vel KP/KI always opposes drift. */
            const float pitch_dir_sign = (moto_parameter[MP_P_DIR] != 0.0f) ? -1.0f : 1.0f;
            pitch_vel_offset = clamp_symmetric(
                pitch_dir_sign * (moto_parameter[MP_P_VEL_KP] * p_err +
                                  moto_parameter[MP_P_VEL_KI] * pitch_vel.integral),
                MOTO_VEL_LEAN_LIMIT);
        }
        const float p_lqi_err = pitch_vel.lqi_filt - drive_pitch_vel_slew;
        update_lqi_velocity_state(&pitch_vel, p_lqi_err, 1u, pitch_tilt_holding,
                                  pitch_lqi_sat, moto_parameter[MP_P_LQI_K4],
                                  &pitch_lqi_v, &pitch_lqi_z);
    }
    else
    {
        drive_pitch_vel_slew = 0.0f;
        pitch_vel.integral = 0.0f;
        pitch_vel_offset = 0.0f;
        update_lqi_velocity_state(&pitch_vel, 0.0f, 0u, 1u, 0, 0.0f, &pitch_lqi_v, &pitch_lqi_z);
    }
}

static float rate_pid_step(moto_axis_pid_t *axis, float requested_rate, float rate_dps,
                           float kp, float ki, float kd, float pwm_limit)
{
    const float rate_error = requested_rate - rate_dps;
    const float delta = kp * (rate_error - axis->last_rate_error) +
                        ki * rate_error +
                        kd * (rate_error - 2.0f * axis->last_rate_error + axis->prev_rate_error);
    axis->prev_rate_error = axis->last_rate_error;
    axis->last_rate_error = rate_error;
    axis->rate_duty = clamp_symmetric(axis->rate_duty + delta, pwm_limit);
    return axis->rate_duty;
}

float moto_pid_balance_2ms(float angle_deg, float rate_dps, float yaw_err_deg, float yaw_rate_dps, unsigned char yaw_mode)
{
    if (moto_parameter[MP_CTRL_MODE] >= 0.5f)
    {
        float yaw_offset = 0.0f;
        if (yaw_mode != 0u)
        {
            if (roll_pid.angle_divider == 0u)
                yaw_rate_filt += 0.25f * (yaw_rate_dps - yaw_rate_filt);
            const float yaw_term = moto_parameter[MP_YAW_RATE_K] * yaw_rate_filt +
                                   (yaw_mode >= 2u ? moto_parameter[MP_YAW_ANG_K] * yaw_err_deg : 0.0f);
            yaw_offset = clamp_symmetric(-yaw_term, MOTO_YAW_LEAN_LIMIT);
        }
        if (roll_pid.angle_divider == 0u)
        {
            const float roll_tilt_target = (drive_mode == MOTO_DRIVE_TILT) ? drive_roll_req : 0.0f;
            drive_roll_tilt_slew = slew_toward(drive_roll_tilt_slew, roll_tilt_target,
                                               MOTO_REMOTE_TILT_SLEW_DPS * 0.004f);
        }
        roll_pid.angle_divider ^= 1u;

        /* LQI full-state feedback (Roll):
         * differential = -roll_duty = +(K1*e_theta + K2*rate + K3*e_v + K4*z). */
        const float target_angle = moto_angle_delta_deg(
            moto_parameter[MP_ROLL_ZERO] + drive_roll_tilt_slew + yaw_offset, 0.0f);
        const float e_theta = moto_angle_delta_deg(angle_deg, target_angle);
        const float k1 = moto_parameter[MP_R_LQI_K1];
        const float k2 = moto_parameter[MP_R_LQI_K2];
        const float k3 = moto_parameter[MP_R_LQI_K3];
        const float k4 = moto_parameter[MP_R_LQI_K4];
        const float limit = moto_parameter[MP_PWM_LIMIT];
        const float u_raw = -(k1 * e_theta + k2 * rate_dps + k3 * roll_lqi_v + k4 * roll_lqi_z);
        roll_lqi_sat = (u_raw <= -limit) ? 1 : ((u_raw >= limit) ? -1 : 0);
        roll_pid.target_rate = (fabsf(k2) > 1e-3f) ? (-(k1 * e_theta + k3 * roll_lqi_v + k4 * roll_lqi_z) / k2) : 0.0f;
        roll_pid.rate_duty = apply_deadzone(u_raw, moto_parameter[MP_LQI_DZ], limit);
        return roll_pid.rate_duty;
    }

    if (roll_pid.angle_divider == 0u)
    {
        /* Positive differential output (left > 0, right < 0) increases Yaw on
         * this vehicle, so positive Yaw gains lean target Roll negative when
         * yaw_rate / yaw_err > 0 to brake and return to yaw_zero.
         * Disabled by default (yaw_mode == 0). */
        float yaw_offset = 0.0f;
        if (yaw_mode != 0u)
        {
            yaw_rate_filt += 0.25f * (yaw_rate_dps - yaw_rate_filt);
            const float yaw_term = moto_parameter[MP_YAW_RATE_K] * yaw_rate_filt +
                                   (yaw_mode >= 2u ? moto_parameter[MP_YAW_ANG_K] * yaw_err_deg : 0.0f);
            yaw_offset = clamp_symmetric(-yaw_term, MOTO_YAW_LEAN_LIMIT);
        }
        const float roll_tilt_target = (drive_mode == MOTO_DRIVE_TILT) ? drive_roll_req : 0.0f;
        drive_roll_tilt_slew = slew_toward(drive_roll_tilt_slew, roll_tilt_target,
                                           MOTO_REMOTE_TILT_SLEW_DPS * 0.004f);
        const float target_angle = moto_angle_delta_deg(
            moto_parameter[MP_ROLL_ZERO] + roll_vel_offset + drive_roll_tilt_slew + yaw_offset, 0.0f);
        const float error = moto_angle_delta_deg(target_angle, angle_deg);
        const float inner = clamp_symmetric(error, moto_parameter[MP_ANGLE_BREAK]);
        roll_pid.angle_integral = clamp_symmetric(roll_pid.angle_integral + error, MOTO_ANGLE_I_LIMIT);
        roll_pid.target_rate = moto_parameter[MP_ANGLE_KP] * inner +
                               moto_parameter[MP_ANGLE_KP_OUTER] * (error - inner) +
                               moto_parameter[MP_ANGLE_KI] * roll_pid.angle_integral +
                               moto_parameter[MP_ANGLE_KD] * rate_dps / 100.0f;
    }
    roll_pid.angle_divider ^= 1u;

    return rate_pid_step(&roll_pid, roll_pid.target_rate, rate_dps,
                         moto_parameter[MP_RATE_KP], moto_parameter[MP_RATE_KI],
                         moto_parameter[MP_RATE_KD], moto_parameter[MP_PWM_LIMIT]);
}

float moto_pid_pitch_2ms(float pitch_deg, float pitch_rate_dps)
{
    if (moto_parameter[MP_CTRL_MODE] >= 0.5f)
    {
        if (pitch_pid.angle_divider == 0u)
        {
            const float pitch_tilt_target = (drive_mode == MOTO_DRIVE_TILT) ? drive_pitch_req : 0.0f;
            drive_pitch_tilt_slew = slew_toward(drive_pitch_tilt_slew, pitch_tilt_target,
                                                MOTO_REMOTE_TILT_SLEW_DPS * 0.004f);
        }
        pitch_pid.angle_divider ^= 1u;

        /* LQI full-state feedback (Pitch):
         * common = pitch_dir_sign * pitch_duty, so velocity term always opposes drift on common. */
        const float target_angle = moto_angle_delta_deg(
            moto_parameter[MP_PITCH_ZERO] + drive_pitch_tilt_slew, 0.0f);
        const float e_theta = moto_angle_delta_deg(pitch_deg, target_angle);
        const float k1 = moto_parameter[MP_P_LQI_K1];
        const float k2 = moto_parameter[MP_P_LQI_K2];
        const float k3 = moto_parameter[MP_P_LQI_K3];
        const float k4 = moto_parameter[MP_P_LQI_K4];
        const float limit = moto_parameter[MP_P_PWM_LIMIT];
        const float pitch_dir_sign = (moto_parameter[MP_P_DIR] != 0.0f) ? -1.0f : 1.0f;
        const float u_vel = k3 * pitch_lqi_v + k4 * pitch_lqi_z;
        const float u_raw = -(k1 * e_theta + k2 * pitch_rate_dps) + pitch_dir_sign * u_vel;
        const float common_raw = pitch_dir_sign * u_raw;
        pitch_lqi_sat = (common_raw >= limit) ? 1 : ((common_raw <= -limit) ? -1 : 0);
        pitch_pid.target_rate = (fabsf(k2) > 1e-3f) ? ((-k1 * e_theta + pitch_dir_sign * u_vel) / k2) : 0.0f;
        pitch_pid.rate_duty = apply_deadzone(u_raw, moto_parameter[MP_LQI_DZ], limit);
        return pitch_pid.rate_duty;
    }

    if (pitch_pid.angle_divider == 0u)
    {
        const float pitch_tilt_target = (drive_mode == MOTO_DRIVE_TILT) ? drive_pitch_req : 0.0f;
        drive_pitch_tilt_slew = slew_toward(drive_pitch_tilt_slew, pitch_tilt_target,
                                            MOTO_REMOTE_TILT_SLEW_DPS * 0.004f);
        const float target_angle = moto_angle_delta_deg(
            moto_parameter[MP_PITCH_ZERO] + pitch_vel_offset + drive_pitch_tilt_slew, 0.0f);
        const float error = moto_angle_delta_deg(target_angle, pitch_deg);
        pitch_pid.angle_integral = clamp_symmetric(pitch_pid.angle_integral + error, MOTO_ANGLE_I_LIMIT);
        pitch_pid.target_rate = moto_parameter[MP_P_ANGLE_KP] * error +
                                moto_parameter[MP_P_ANGLE_KI] * pitch_pid.angle_integral +
                                moto_parameter[MP_P_ANGLE_KD] * pitch_rate_dps / 100.0f;
    }
    pitch_pid.angle_divider ^= 1u;

    return rate_pid_step(&pitch_pid, pitch_pid.target_rate, pitch_rate_dps,
                         moto_parameter[MP_P_RATE_KP], moto_parameter[MP_P_RATE_KI],
                         moto_parameter[MP_P_RATE_KD], moto_parameter[MP_P_PWM_LIMIT]);
}

float moto_pid_rate_test_2ms(float rate_dps)
{
    return rate_pid_step(&roll_pid, 0.0f, rate_dps,
                         moto_parameter[MP_RATE_KP], moto_parameter[MP_RATE_KI],
                         moto_parameter[MP_RATE_KD], moto_parameter[MP_PWM_LIMIT]);
}

float moto_pid_pitch_rate_test_2ms(float pitch_rate_dps)
{
    return rate_pid_step(&pitch_pid, 0.0f, pitch_rate_dps,
                         moto_parameter[MP_P_RATE_KP], moto_parameter[MP_P_RATE_KI],
                         moto_parameter[MP_P_RATE_KD], moto_parameter[MP_P_PWM_LIMIT]);
}

float moto_pid_target_rate(void)
{
    return roll_pid.target_rate;
}

float moto_pid_pitch_target_rate(void)
{
    return pitch_pid.target_rate;
}
