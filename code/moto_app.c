#include "zf_common_headfile.h"
#include "Estimation/Gate/gate_navigation.h"
#include "Estimation/Attitude/attitude.h"
#include "HW_Drivers/IMU/imu.h"
#include "HW_Drivers/TOF/tof.h"
#include "moto_app.h"
#include "PID.h"
#include "moto_board.h"
#include "moto_params.h"
#include "Menu/moto_menu.h"
#include "Protocols/moto_wireless.h"
#include <math.h>
#include <stdio.h>

enum {
    MOTO_STOPPED,
    MOTO_ACTIVE,
    MOTO_ROLL_RATE_TEST,
    MOTO_ROLL_BAL_TEST,
    MOTO_PITCH_RATE_TEST,
    MOTO_PITCH_BAL_TEST,
    MOTO_YAW_RATE_TEST,
    MOTO_ROLL_YAW_TEST,
    MOTO_MOTOR_TEST,
    MOTO_VEL_TEST,
    MOTO_TILT,
    MOTO_IMU_WAIT,
    MOTO_GATE_NAV,
    MOTO_TOF_AVOID
};
static volatile uint8 state, start_requested, stop_requested, physical_stop;
static volatile float yaw_zero;
static volatile gate_command_t nav_command;
static gate_run_t nav_run;
static uint8 nav_settling;
static uint32 nav_unstable_ms;
static volatile int32_t nav_forward;
static float nav_forward_acc;
static tof_avoid_state_t tof_avoid_state;
static volatile tof_avoid_command_t tof_avoid_cmd;

static void refresh_tof_avoid(uint32 now)
{
    tof_snapshot_t t;
    tof_get(&t, now);
    const tof_avoid_command_t cmd =
        tof_avoid_step(&tof_avoid_state, &t, now, TOF_AVOID_BASE_PITCH_DEG, 0u);
    const uint32 irq = interrupt_global_disable();
    tof_avoid_cmd = cmd;
    interrupt_global_enable(irq);
}
static void refresh_navigation(void)
{
    gate_observation_t g = {0};
    gate_get(&g);
    /* A left yaw increases the measured right-positive bearing. Resolve
     * lateral error in the starting frame, independent of heading drift. */
    if (state == MOTO_GATE_NAV) g.bearing_deg -= g.yaw_deg - yaw_zero;
    const gate_command_t cmd = gate_command(&g);
    const uint32 irq = interrupt_global_disable();
    nav_command = cmd;
    interrupt_global_enable(irq);
}

static uint8 nav_ready(uint32 now)
{
    return nav_command.usable && !nav_command.saturated && now - nav_command.sample_ms <= GATE_NAV_MAX_AGE_MS;
}
static int motor_test_left, motor_test_right;
static int vel_test_left, vel_test_right;
static uint8 vel_test_triangle;
static float vel_test_phase, vel_test_cmd_now;
static volatile uint8 remote_mode, remote_seen, remote_has_cmd;
static volatile float remote_roll_cmd, remote_pitch_cmd;
static volatile uint32 remote_rx_ms;

static uint8 mode_allows_remote(uint8 mode)
{
    return (uint8)(mode == MOTO_ACTIVE || mode == MOTO_ROLL_BAL_TEST ||
                   mode == MOTO_PITCH_BAL_TEST || mode == MOTO_ROLL_YAW_TEST);
}

static void clear_remote_unlocked(void)
{
    remote_roll_cmd = 0.0f;
    remote_pitch_cmd = 0.0f;
    remote_has_cmd = 0u;
    moto_pid_set_drive(remote_mode, 0.0f, 0.0f);
}

static uint8 mode_uses_roll(uint8 mode)
{
    return (uint8)(mode == MOTO_GATE_NAV || mode == MOTO_TOF_AVOID || mode == MOTO_ACTIVE ||
                   mode == MOTO_ROLL_RATE_TEST || mode == MOTO_ROLL_BAL_TEST ||
                   mode == MOTO_YAW_RATE_TEST || mode == MOTO_ROLL_YAW_TEST);
}

static uint8 mode_uses_pitch(uint8 mode)
{
    return (uint8)(mode == MOTO_GATE_NAV || mode == MOTO_TOF_AVOID || mode == MOTO_ACTIVE ||
                   mode == MOTO_PITCH_RATE_TEST || mode == MOTO_PITCH_BAL_TEST);
}

static uint8 mode_is_rate_test(uint8 mode)
{
    return (uint8)(mode == MOTO_ROLL_RATE_TEST || mode == MOTO_PITCH_RATE_TEST);
}

static uint8 output_active(void)
{
    return (uint8)(state == MOTO_GATE_NAV || state == MOTO_TOF_AVOID || state == MOTO_ACTIVE ||
                   state == MOTO_ROLL_RATE_TEST || state == MOTO_ROLL_BAL_TEST ||
                   state == MOTO_PITCH_RATE_TEST || state == MOTO_PITCH_BAL_TEST ||
                   state == MOTO_YAW_RATE_TEST || state == MOTO_ROLL_YAW_TEST ||
                   state == MOTO_MOTOR_TEST || state == MOTO_VEL_TEST);
}
enum { IMU_START_FAILED, IMU_CALIBRATING, IMU_WARMING, IMU_READY, IMU_FAILED };
static volatile uint8 imu_phase;
static volatile int encoder_left, encoder_right;

typedef struct {
    uint8 dir;
    uint8 pwm_off;
    uint16 duty;
} motor_output_t;

static float apply_motor_deadzone(float cmd, float dz)
{
    if (dz <= 0.0f) return cmd;
    const float mag = fabsf(cmd);
    if (mag < 2.0f) return 0.0f;
    /* Smooth linear ramp over [0, 80] PWM prevents zero-crossing chatter while
     * jumping across asymmetric left/right motor breakaway deadzones. */
    const float scale = (mag < 80.0f) ? (mag / 80.0f) : 1.0f;
    const float out = mag + dz * scale;
    return (cmd > 0.0f) ? out : -out;
}

static motor_output_t left_output, right_output;
static void drive_channel(pwm_channel_enum pwm, gpio_pin_enum dir, motor_output_t *out, float value)
{
    if (value == 0.0f)
    {
        pwm_set_duty(pwm, 0);
        out->duty = 0;
        out->pwm_off = 1;
        return;
    }
    const uint8 next_dir = (uint8)(value < 0.0f);
    if (next_dir != out->dir)
    {
        /* DRV8701E provides hardware dead-time; switch direction immediately
         * to avoid 4 ms zero-crossing phase lag. */
        gpio_set_level(dir, next_dir);
        out->dir = next_dir;
    }
    const float duty = fabsf(value);
    out->pwm_off = 0;
    out->duty = (uint16)(duty > MOTO_PWM_MAX ? MOTO_PWM_MAX : duty);
    pwm_set_duty(pwm, out->duty);
}

static void stop_control(uint8 next)
{
    pwm_set_duty(MOTO_LEFT_PWM, 0);
    pwm_set_duty(MOTO_RIGHT_PWM, 0);
    left_output.pwm_off = right_output.pwm_off = 1;
    left_output.duty = right_output.duty = 0;
    remote_seen = 0u;
    clear_remote_unlocked();
    vel_test_phase = 0.0f;
    vel_test_cmd_now = 0.0f;
    moto_pid_reset();
    state = next;
}

static void update_pose_1ms(void)
{
    switch (imu_phase)
    {
    case IMU_CALIBRATING:
        imu_calibrate_tick();
        if (imu_calibrate_busy()) return;
        if (imu_calib_state() != IMU_CALIB_OK)
        {
            imu_phase = IMU_FAILED;
            return;
        }
        attitude_init();
        imu_phase = attitude_diverged() ? IMU_FAILED : IMU_WARMING;
        return;

    case IMU_WARMING:
    case IMU_READY:
        imu_update_gyro();
        if (!imu_link_lost())
        {
            attitude_update_rate();
            attitude_tick1ms();
            attitude_update();
        }
        if (imu_link_lost() || attitude_diverged()) imu_phase = IMU_FAILED;
        else if (attitude_converged()) imu_phase = IMU_READY;
        return;

    default:
        return;
    }
}

void moto_sample_tick_1ms(void)
{
    update_pose_1ms();
    /* Gate pitch is nose-up. Measured bearing - yaw is approximately constant. */
    gate_capture_1ms(moto_angle_delta_deg(moto_parameter[MP_PITCH_ZERO], att.pitch),
                     moto_angle_delta_deg(att.roll, moto_parameter[MP_ROLL_ZERO]),
                     att.yaw, imu_phase == IMU_READY);
}

void moto_keys_tick_5ms(void)
{
    key_scanner();
}

void moto_encoder_tick_5ms(void)
{
    static uint16 prev_enc_l, prev_enc_r;
    static uint8 enc_seeded;
    const uint16 cur_l = (uint16)encoder_get_count(MOTO_LEFT_ENC);
    const uint16 cur_r = (uint16)encoder_get_count(MOTO_RIGHT_ENC);
    int raw_l = 0, raw_r = 0;
    if (enc_seeded)
    {
        /* Free-running 16-bit wraparound delta avoids lost pulses if a higher-priority ISR
         * preempts between get and clear. */
        raw_l = (int)(int16)(uint16)(cur_l - prev_enc_l);
        raw_r = (int)(int16)(uint16)(cur_r - prev_enc_r);
    }
    prev_enc_l = cur_l;
    prev_enc_r = cur_r;
    enc_seeded = 1u;

    const int left_enc_sign = (moto_parameter[MP_LEFT_ENC_DIR] != 0.0f) ? -1 : 1;
    const int right_enc_sign = (moto_parameter[MP_RIGHT_ENC_DIR] != 0.0f) ? -1 : 1;
    encoder_left = left_enc_sign * raw_l;
    encoder_right = right_enc_sign * raw_r;

    const float left_norm = (float)encoder_left * MOTO_LEFT_ENC_SCALE;
    const float right_norm = (float)encoder_right * MOTO_RIGHT_ENC_SCALE;
    const float speed_l = left_norm * 200.0f;
    const float speed_r = right_norm * 200.0f;
    const uint8 cur = state;
    const uint8 pi_active = (uint8)(
        cur == MOTO_VEL_TEST ||
        (output_active() && cur != MOTO_MOTOR_TEST && !mode_is_rate_test(cur) &&
         moto_pid_ctrl_mode() == 2u));
    moto_pid_motor_vel_5ms(speed_l, speed_r, pi_active);

    if (cur == MOTO_GATE_NAV && nav_run.phase < NAV_HOLD)
    {
        /* Same polarity as the Pitch velocity feedback in PID.c (512-line equivalent). */
        const float sum = left_norm + right_norm;
        nav_forward_acc += moto_parameter[MP_P_DIR] != 0.0f ? sum : -sum;
        nav_forward = (int32_t)roundf(nav_forward_acc);
    }
    const uint8 roll_bal = (uint8)(mode_uses_roll(cur) && !mode_is_rate_test(cur));
    const uint8 pitch_bal = (uint8)(mode_uses_pitch(cur) && !mode_is_rate_test(cur));
    moto_pid_velocity_5ms(0.5f * (speed_l - speed_r), 0.5f * (speed_l + speed_r),
                          roll_bal, pitch_bal);
}

void moto_control_tick_2ms(void)
{
    const float roll_tilt = fabsf(moto_angle_delta_deg(att.roll, moto_parameter[MP_ROLL_ZERO]));
    const float pitch_tilt = fabsf(moto_angle_delta_deg(att.pitch, moto_parameter[MP_PITCH_ZERO]));
    const uint8 key_stop=(uint8)(output_active() && gpio_get_level(MOTO_KEY_STOP_PIN)==GPIO_LOW);
    if (key_stop) physical_stop=1;
    if (stop_requested || key_stop)
    {
        if (state != MOTO_STOPPED) stop_control(MOTO_STOPPED);
        stop_requested = start_requested = 0;
        return;
    }
    if (start_requested)
    {
        const uint8 requested=start_requested;
        start_requested=0;
        if (!output_active())
        {
            const uint8 req_roll = mode_uses_roll(requested);
            const uint8 req_pitch = mode_uses_pitch(requested);
            const uint8 roll_bad = (uint8)(req_roll && (!isfinite(roll_tilt) || !isfinite(att.roll_rate) || roll_tilt > MOTO_START_TILT_DEG));
            const uint8 pitch_bad = (uint8)(req_pitch && (!isfinite(pitch_tilt) || !isfinite(att.pitch_rate) || pitch_tilt > MOTO_START_TILT_DEG));
            if (requested==MOTO_MOTOR_TEST)
                state=MOTO_MOTOR_TEST;
            else if (requested==MOTO_VEL_TEST)
            {
                vel_test_phase = 0.0f;
                vel_test_cmd_now = 0.0f;
                moto_pid_reset();
                state=MOTO_VEL_TEST;
            }
            else if (imu_phase != IMU_READY) stop_control(MOTO_IMU_WAIT);
            else if (roll_bad || pitch_bad) stop_control(MOTO_TILT);
            else
            {
                moto_pid_reset();
                yaw_zero = att.yaw;
                if (requested == MOTO_GATE_NAV)
                {
                    nav_forward = 0;
                    nav_forward_acc = 0.0f;
                    nav_settling = 1;
                    nav_unstable_ms = gate_uptime_ms();
                    gate_start(&nav_run, nav_unstable_ms);
                }
                state=requested;
            }
        }
    }
    const float left_pwm_sign = (moto_parameter[MP_LEFT_DIR] != 0.0f) ? -1.0f : 1.0f;
    const float right_pwm_sign = (moto_parameter[MP_RIGHT_DIR] != 0.0f) ? -1.0f : 1.0f;
    if (state==MOTO_MOTOR_TEST)
    {
        drive_channel(MOTO_LEFT_PWM,MOTO_LEFT_DIR,&left_output,left_pwm_sign*(float)motor_test_left);
        drive_channel(MOTO_RIGHT_PWM,MOTO_RIGHT_DIR,&right_output,right_pwm_sign*(float)motor_test_right);
        return;
    }
    if (state==MOTO_VEL_TEST)
    {
        if (vel_test_triangle)
        {
            float amp = moto_parameter[MP_TRI_AMP];
            float period = moto_parameter[MP_TRI_PERIOD];
            if (!isfinite(amp) || amp < 0.0f) amp = 4000.0f;
            if (!isfinite(period) || period < 0.5f) period = 4.0f;
            const float p = vel_test_phase;
            float v;
            if (p < 0.25f) v = 4.0f * p * amp;
            else if (p < 0.75f) v = (2.0f - 4.0f * p) * amp;
            else v = (4.0f * p - 4.0f) * amp;
            vel_test_phase += 0.002f / period;
            if (vel_test_phase >= 1.0f) vel_test_phase -= 1.0f;
            vel_test_cmd_now = v;
            moto_pid_motor_vel_targets(v, v);
        }
        else
        {
            vel_test_cmd_now = 0.5f * (float)(vel_test_left + vel_test_right);
            moto_pid_motor_vel_targets((float)vel_test_left, (float)vel_test_right);
        }
        drive_channel(MOTO_LEFT_PWM,MOTO_LEFT_DIR,&left_output,left_pwm_sign*moto_pid_motor_pwm_left());
        drive_channel(MOTO_RIGHT_PWM,MOTO_RIGHT_DIR,&right_output,right_pwm_sign*moto_pid_motor_pwm_right());
        return;
    }
    if (!output_active()) return;
    if (imu_phase != IMU_READY)
    {
        stop_control(MOTO_IMU_WAIT);
        return;
    }
    const uint8 run_roll = mode_uses_roll(state);
    const uint8 run_pitch = mode_uses_pitch(state);
    const uint8 roll_run_bad = (uint8)(run_roll && (!isfinite(roll_tilt) || !isfinite(att.roll_rate) || roll_tilt > MOTO_STOP_TILT_DEG));
    const uint8 pitch_run_bad = (uint8)(run_pitch && (!isfinite(pitch_tilt) || !isfinite(att.pitch_rate) || pitch_tilt > MOTO_STOP_TILT_DEG));
    if (roll_run_bad || pitch_run_bad)
    {
        stop_control(MOTO_TILT);
        return;
    }
    if (remote_has_cmd && (uint32)(gate_uptime_ms() - remote_rx_ms) >= MOTO_REMOTE_TIMEOUT_MS)
        clear_remote_unlocked();
    if (state == MOTO_GATE_NAV)
    {
        gate_command_t cmd = nav_command;
        const uint32 now = gate_uptime_ms();
        const float drift = att.yaw - yaw_zero;
        if (nav_settling)
        {
            /* Let balance catch the vehicle before applying translation. */
            if (!nav_ready(now) || roll_tilt > 5.0f || pitch_tilt > 5.0f ||
                !(fabsf(att.yaw_rate) < 20.0f)) nav_unstable_ms = now;
            if (!(fabsf(drift) <= 15.0f) || now - nav_run.start_ms >= 2000u)
            {
                nav_run.phase = NAV_HOLD;
                nav_run.hold_reason = fabsf(drift) > 15.0f ? "HOLD YAW" : "HOLD START";
                nav_settling = 0;
            }
            else if (now - nav_unstable_ms >= 250u)
            {
                nav_run.last_good_ms = nav_run.last_off_center_ms = nav_run.last_clear_ms = now;
                nav_settling = 0;
            }
        }
        if (!nav_settling) gate_step(&nav_run, &cmd, now, drift, att.yaw_rate, nav_forward);
        const uint8 hold = nav_settling || nav_run.phase >= NAV_HOLD;
        moto_pid_set_drive(MOTO_DRIVE_TILT, hold ? 0.0f : cmd.roll, hold ? 0.0f : cmd.pitch);
    }
    else if (state == MOTO_TOF_AVOID)
    {
        const tof_avoid_command_t cmd = tof_avoid_cmd;
        const uint8 hold = (uint8)(!cmd.fresh || cmd.phase == TOF_AVOID_OFF);
        moto_pid_set_drive(MOTO_DRIVE_TILT, hold ? 0.0f : cmd.roll_deg, hold ? 0.0f : cmd.pitch_deg);
    }
    float common = 0.0f;
    float differential = 0.0f;
    if (run_roll)
    {
        const float yaw_err = att.yaw - yaw_zero;
        const uint8 yaw_mode = (uint8)(state == MOTO_ROLL_YAW_TEST ? 2u :
                                       state == MOTO_YAW_RATE_TEST ? 1u : 0u);
        const float roll_duty = state == MOTO_ROLL_RATE_TEST
            ? moto_pid_rate_test_2ms(att.roll_rate)
            : moto_pid_balance_2ms(att.roll, att.roll_rate, yaw_err, att.yaw_rate, yaw_mode);
        /* PID uses target minus measured. On Roll, left tilt increases Roll,
         * and positive left / negative right moves the vehicle left. */
        differential = -roll_duty;
    }
    if (run_pitch)
    {
        const float pitch_duty = state == MOTO_PITCH_RATE_TEST
            ? moto_pid_pitch_rate_test_2ms(att.pitch_rate)
            : moto_pid_pitch_2ms(att.pitch, att.pitch_rate);
        common = (moto_parameter[MP_P_DIR] != 0.0f) ? -pitch_duty : pitch_duty;
    }
    if (!isfinite(common) || !isfinite(differential))
    {
        stop_control(MOTO_IMU_WAIT);
        return;
    }
    if (moto_pid_ctrl_mode() == 2u && !mode_is_rate_test(state))
    {
        const float vlim = moto_parameter[MP_M_VEL_LIM];
        float v_left = common + differential;
        float v_right = common - differential;
        if (v_left > vlim) v_left = vlim;
        else if (v_left < -vlim) v_left = -vlim;
        if (v_right > vlim) v_right = vlim;
        else if (v_right < -vlim) v_right = -vlim;
        moto_pid_motor_vel_targets(v_left, v_right);
        drive_channel(MOTO_LEFT_PWM, MOTO_LEFT_DIR, &left_output, left_pwm_sign * moto_pid_motor_pwm_left());
        drive_channel(MOTO_RIGHT_PWM, MOTO_RIGHT_DIR, &right_output, right_pwm_sign * moto_pid_motor_pwm_right());
        return;
    }
    const float left_cmd = apply_motor_deadzone(common + differential, moto_parameter[MP_LEFT_DZ]);
    const float right_cmd = apply_motor_deadzone(common - differential, moto_parameter[MP_RIGHT_DZ]);
    drive_channel(MOTO_LEFT_PWM, MOTO_LEFT_DIR, &left_output, left_pwm_sign * left_cmd);
    drive_channel(MOTO_RIGHT_PWM, MOTO_RIGHT_DIR, &right_output, right_pwm_sign * right_cmd);
}

void moto_status_snapshot(moto_status_t *out)
{
    const uint32 irq=interrupt_global_disable();
    out->roll=att.roll; out->pitch=att.pitch; out->yaw=att.yaw;
    out->roll_rate=att.roll_rate; out->pitch_rate=att.pitch_rate; out->yaw_rate=att.yaw_rate;
    out->target_rate=(state==MOTO_VEL_TEST) ? vel_test_cmd_now : moto_pid_target_rate();
    out->pitch_target_rate=moto_pid_pitch_target_rate();
    out->nav_counts = nav_run.progress;
    out->nav_peak = nav_run.peak;
    out->nav_crossing = state == MOTO_GATE_NAV && nav_run.phase == NAV_CROSS;
    out->encoder_left=encoder_left; out->encoder_right=encoder_right;
    out->speed_left=(int)roundf((float)encoder_left * MOTO_LEFT_ENC_SCALE * 200.0f);
    out->speed_right=(int)roundf((float)encoder_right * MOTO_RIGHT_ENC_SCALE * 200.0f);
    out->pwm_left=left_output.duty; out->pwm_right=right_output.duty;
    out->dir_left=left_output.dir; out->dir_right=right_output.dir;
    out->active=output_active();
    out->motor_test=(uint8)(state==MOTO_MOTOR_TEST);
    out->vel_test=(uint8)(state==MOTO_VEL_TEST);
    out->rate_test=mode_is_rate_test(state);
    out->roll_on=mode_uses_roll(state);
    out->pitch_on=mode_uses_pitch(state);
    out->ready=(uint8)(imu_phase==IMU_READY);
    out->imu_bits=(uint8)((imu_phase!=IMU_START_FAILED ? 1u : 0u) |
        (imu_calib_state()==IMU_CALIB_OK ? 2u : 0u) | (!imu_link_lost() ? 4u : 0u));
    out->att_bits=(uint8)((attitude_converged() ? 1u : 0u) | (attitude_diverged() ? 2u : 0u));
    out->state=state==MOTO_VEL_TEST ? (vel_test_triangle ? "TRI TEST" : "VEL TEST") :
               state==MOTO_MOTOR_TEST ? "PWM TEST" :
               state==MOTO_ROLL_RATE_TEST ? "ROLL RATE" :
               state==MOTO_ROLL_BAL_TEST ? "ROLL BAL" :
               state==MOTO_PITCH_RATE_TEST ? "PITCH RATE" :
               state==MOTO_PITCH_BAL_TEST ? "PITCH BAL" :
               state==MOTO_YAW_RATE_TEST ? "YAW RATE" :
               state==MOTO_ROLL_YAW_TEST ? "ROLL+YAW" :
               state==MOTO_GATE_NAV && nav_settling ? "SETTLE" :
               state==MOTO_GATE_NAV && nav_run.phase==NAV_PASSED ? "PASSED" :
               state==MOTO_GATE_NAV && nav_run.phase==NAV_CROSS ? "CROSS" :
               state==MOTO_GATE_NAV ? (nav_run.phase==NAV_HOLD ? nav_run.hold_reason : "APPROACH") :
               state==MOTO_TOF_AVOID ? tof_avoid_phase_text(tof_avoid_cmd.phase) :
               state==MOTO_ACTIVE ? "DUAL R+P" :
               state==MOTO_TILT ? "TILT STOP" : "STOPPED";
    out->imu_state=imu_phase==IMU_READY ? "READY" : imu_phase==IMU_WARMING ? "WARMUP" :
                   imu_phase==IMU_CALIBRATING ? "CAL / KEEP STILL" :
                   imu_phase==IMU_START_FAILED ? "INIT FAIL" : "FAULT";
    out->imu_fault=imu_link_lost() ? imu_fault_text() : attitude_diverged() ?
                   attitude_fault_text() : imu_phase==IMU_FAILED ? "CAL MOVED" : "";
    interrupt_global_enable(irq);
}

void moto_tof_avoid_snapshot(tof_avoid_command_t *out)
{
    if (!out) return;
    const uint32 irq = interrupt_global_disable();
    *out = tof_avoid_cmd;
    interrupt_global_enable(irq);
}

void moto_remote_status_snapshot(uint32 now_ms, moto_remote_status_t *out)
{
    const uint32 irq = interrupt_global_disable();
    const uint8 allow = mode_allows_remote(state);
    if (!allow && remote_has_cmd) clear_remote_unlocked();
    out->active = allow;
    out->mode = remote_mode;
    out->seen = remote_seen;
    out->roll_cmd = remote_has_cmd ? remote_roll_cmd : 0.0f;
    out->pitch_cmd = remote_has_cmd ? remote_pitch_cmd : 0.0f;
    const uint32 age = remote_seen ? (uint32)(now_ms - remote_rx_ms) : 65535u;
    out->age_ms = age > 65535u ? 65535u : age;
    interrupt_global_enable(irq);
}

uint8 moto_remote_drive_set(uint8 mode, float roll_cmd, float pitch_cmd, uint32 now_ms)
{
    if ((mode != MOTO_DRIVE_TILT && mode != MOTO_DRIVE_VEL) ||
        !isfinite(roll_cmd) || !isfinite(pitch_cmd))
        return 0u;
    const float limit = (mode == MOTO_DRIVE_VEL) ? MOTO_REMOTE_VEL_MAX_CPS : MOTO_REMOTE_TILT_MAX_DEG;
    if (roll_cmd > limit) roll_cmd = limit;
    else if (roll_cmd < -limit) roll_cmd = -limit;
    if (pitch_cmd > limit) pitch_cmd = limit;
    else if (pitch_cmd < -limit) pitch_cmd = -limit;

    const uint32 irq = interrupt_global_disable();
    const uint8 allow = mode_allows_remote(state);
    if (allow)
    {
        remote_mode = mode;
        remote_roll_cmd = roll_cmd;
        remote_pitch_cmd = pitch_cmd;
        remote_rx_ms = now_ms;
        remote_seen = 1u;
        remote_has_cmd = (uint8)(fabsf(roll_cmd) > 1e-4f || fabsf(pitch_cmd) > 1e-4f);
        moto_pid_set_drive(mode, roll_cmd, pitch_cmd);
    }
    else if (state != MOTO_GATE_NAV && state != MOTO_TOF_AVOID)
    {
        clear_remote_unlocked();
    }
    interrupt_global_enable(irq);
    return allow;
}

void moto_remote_drive_clear(void)
{
    const uint32 irq = interrupt_global_disable();
    clear_remote_unlocked();
    interrupt_global_enable(irq);
}

uint8 moto_stopped(void)
{
    return (uint8)(!start_requested && !output_active());
}

static uint8 request_balance(uint8 mode)
{
    const uint32 irq=interrupt_global_disable();
    const uint8 allowed=moto_stopped() && !stop_requested && imu_phase==IMU_READY;
    if (allowed) start_requested=mode;
    interrupt_global_enable(irq);
    return allowed;
}

uint8 moto_gate_nav_request(void)
{
    refresh_navigation();
    return nav_ready(gate_uptime_ms()) && request_balance(MOTO_GATE_NAV);
}

uint8 moto_tof_avoid_request(void)
{
    const uint32 now = gate_uptime_ms();
    tof_avoid_reset(&tof_avoid_state, now);
    refresh_tof_avoid(now);
    return tof_avoid_cmd.fresh && request_balance(MOTO_TOF_AVOID);
}

uint8 moto_start_request(void)
{
    return request_balance(MOTO_ACTIVE);
}

uint8 moto_roll_rate_test_request(void)
{
    return request_balance(MOTO_ROLL_RATE_TEST);
}

uint8 moto_roll_balance_test_request(void)
{
    return request_balance(MOTO_ROLL_BAL_TEST);
}

uint8 moto_pitch_rate_test_request(void)
{
    return request_balance(MOTO_PITCH_RATE_TEST);
}

uint8 moto_pitch_balance_test_request(void)
{
    return request_balance(MOTO_PITCH_BAL_TEST);
}

uint8 moto_yaw_rate_test_request(void)
{
    return request_balance(MOTO_YAW_RATE_TEST);
}

uint8 moto_roll_yaw_test_request(void)
{
    return request_balance(MOTO_ROLL_YAW_TEST);
}

uint8 moto_motor_test_request(int left_pwm,int right_pwm)
{
    if ((!left_pwm && !right_pwm) || left_pwm < -MOTO_JOG_PWM_LIMIT ||
        left_pwm > MOTO_JOG_PWM_LIMIT || right_pwm < -MOTO_JOG_PWM_LIMIT ||
        right_pwm > MOTO_JOG_PWM_LIMIT) return 0;
    const uint32 irq=interrupt_global_disable();
    const uint8 allowed=moto_stopped() && !stop_requested;
    if (allowed)
    {
        motor_test_left=left_pwm;
        motor_test_right=right_pwm;
        start_requested=MOTO_MOTOR_TEST;
    }
    interrupt_global_enable(irq);
    return allowed;
}

uint8 moto_vel_test_request(int left_cps,int right_cps)
{
    if ((!left_cps && !right_cps) || left_cps < -12000 ||
        left_cps > 12000 || right_cps < -12000 ||
        right_cps > 12000) return 0;
    const uint32 irq=interrupt_global_disable();
    const uint8 allowed=moto_stopped() && !stop_requested;
    if (allowed)
    {
        vel_test_triangle=0u;
        vel_test_left=left_cps;
        vel_test_right=right_cps;
        start_requested=MOTO_VEL_TEST;
    }
    interrupt_global_enable(irq);
    return allowed;
}

uint8 moto_tri_test_request(void)
{
    const uint32 irq=interrupt_global_disable();
    const uint8 allowed=moto_stopped() && !stop_requested;
    if (allowed)
    {
        vel_test_triangle=1u;
        vel_test_left=0;
        vel_test_right=0;
        start_requested=MOTO_VEL_TEST;
    }
    interrupt_global_enable(irq);
    return allowed;
}

void moto_stop_request(void)
{
    stop_requested=1;
}

uint8 moto_take_stop_key(void)
{
    const uint32 irq=interrupt_global_disable();
    const uint8 result=physical_stop;
    physical_stop=0;
    interrupt_global_enable(irq);
    return result;
}

uint8 moto_recalibrate_imu(void)
{
    if (!moto_stopped()) return 0;
    imu_phase=IMU_START_FAILED; /* Park the 1 ms IMU user before touching SPI0. */
    if (imu_init()!=0u) return 0;
    imu_calibrate_begin();
    imu_phase=IMU_CALIBRATING;
    return 1;
}

uint8 moto_imu_initializing(void)
{
    return (uint8)(imu_phase==IMU_CALIBRATING || imu_phase==IMU_WARMING);
}

uint8 moto_ensure_imu_init(void)
{
    if (imu_phase==IMU_READY || imu_phase==IMU_CALIBRATING || imu_phase==IMU_WARMING)
        return 1u;
    return moto_recalibrate_imu() ? 2u : 0u;
}

uint8 moto_save_parameters(void)
{
    if (!moto_stopped()) return 0;
    const uint8 previous=imu_phase;
    imu_phase=IMU_START_FAILED;
    const uint8 ok=moto_params_save();
    if (previous==IMU_READY || previous==IMU_WARMING || previous==IMU_CALIBRATING)
        (void)moto_recalibrate_imu();
    else imu_phase=previous;
    return ok;
}

enum { BOOT_WAIT_IMU, BOOT_HOLD, BOOT_DONE };
#define BOOT_ROW_WIFI_Y   0u
#define BOOT_ROW_IMU_Y    20u
#define BOOT_HOLD_OK_MS   400u
#define BOOT_HOLD_FAIL_MS 800u
static uint8 boot_phase;
static uint32 boot_hold_ms, boot_hold_wait;

static void boot_show_line(uint16 y, const char *text, uint16 color)
{
    char line[31];
    (void)snprintf(line, sizeof(line), "%-30.30s", text);
    ips200_set_color(color, RGB565_BLACK);
    ips200_show_string(0, y, line);
}

static void boot_enter_menu(void)
{
    const uint32 irq = interrupt_global_disable();
    key_clear_all_state();
    interrupt_global_enable(irq);
    moto_menu_init();
    boot_phase = BOOT_DONE;
}

void moto_app_init(void)
{
    left_output.pwm_off = right_output.pwm_off = 1;
    gate_init();
    moto_params_init();
    ips200_full(RGB565_BLACK);
    boot_show_line(BOOT_ROW_WIFI_Y, "WiFi INIT...", RGB565_YELLOW);
    boot_show_line(BOOT_ROW_IMU_Y, "IMU INIT...", RGB565_YELLOW);

    const uint8 wifi_ok = moto_wifi_connect();
    boot_show_line(BOOT_ROW_WIFI_Y,
                   wifi_ok ? "WiFi INIT DONE" : "WiFi INIT FAIL",
                   wifi_ok ? RGB565_GREEN : RGB565_RED);

    (void)tof_init();
    tof_avoid_reset(&tof_avoid_state, 0u);

    if (moto_recalibrate_imu())
    {
        boot_show_line(BOOT_ROW_IMU_Y, "IMU INIT... (KEEP STILL)", RGB565_YELLOW);
        boot_phase = BOOT_WAIT_IMU;
    }
    else
    {
        boot_show_line(BOOT_ROW_IMU_Y, "IMU INIT FAIL", RGB565_RED);
        boot_hold_ms = gate_uptime_ms();
        boot_hold_wait = BOOT_HOLD_FAIL_MS;
        boot_phase = BOOT_HOLD;
    }
}

void moto_app_poll(void)
{
    const uint32 now = gate_uptime_ms();
    gate_poll();
    if (state == MOTO_GATE_NAV) refresh_navigation();
    tof_poll(now);
    refresh_tof_avoid(now);
    if (boot_phase == BOOT_WAIT_IMU)
    {
        const uint8 phase = imu_phase;
        if (phase == IMU_READY)
        {
            boot_show_line(BOOT_ROW_IMU_Y, "IMU INIT DONE", RGB565_GREEN);
            boot_hold_ms = now;
            boot_hold_wait = BOOT_HOLD_OK_MS;
            boot_phase = BOOT_HOLD;
        }
        else if (phase == IMU_START_FAILED || phase == IMU_FAILED)
        {
            boot_show_line(BOOT_ROW_IMU_Y, "IMU INIT FAIL", RGB565_RED);
            boot_hold_ms = now;
            boot_hold_wait = BOOT_HOLD_FAIL_MS;
            boot_phase = BOOT_HOLD;
        }
    }
    else if (boot_phase == BOOT_HOLD)
    {
        if (now - boot_hold_ms >= boot_hold_wait)
            boot_enter_menu();
    }
    else
    {
        moto_menu_poll(now);
    }
    moto_wifi_poll(now);
}
