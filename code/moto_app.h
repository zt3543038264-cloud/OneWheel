#ifndef MOTO_APP_H
#define MOTO_APP_H
#include "zf_common_typedef.h"
#include "Estimation/TOF/tof_avoid.h"

#define MOTO_JOG_PWM_LIMIT 3000

typedef struct {
    float roll, pitch, yaw, roll_rate, pitch_rate, yaw_rate, target_rate, pitch_target_rate;
    int nav_counts;
    float nav_peak;
    uint8 nav_crossing;
    int encoder_left, encoder_right;
    int speed_left, speed_right;
    uint16 pwm_left, pwm_right;
    uint8 dir_left, dir_right, active, ready, motor_test, vel_test, rate_test, roll_on, pitch_on, imu_bits, att_bits;
    const char *state, *imu_state, *imu_fault;
} moto_status_t;

void moto_app_init(void);
void moto_app_poll(void);
void moto_sample_tick_1ms(void);
void moto_control_tick_2ms(void);
void moto_keys_tick_5ms(void);
void moto_encoder_tick_5ms(void);

typedef struct {
    uint8 active, mode, seen;
    float roll_cmd, pitch_cmd;
    uint32 age_ms;
} moto_remote_status_t;

void moto_status_snapshot(moto_status_t *out);
void moto_tof_avoid_snapshot(tof_avoid_command_t *out);
void moto_remote_status_snapshot(uint32 now_ms, moto_remote_status_t *out);
uint8 moto_remote_drive_set(uint8 mode, float roll_cmd, float pitch_cmd, uint32 now_ms);
void moto_remote_drive_clear(void);
uint8 moto_stopped(void);
uint8 moto_start_request(void);
uint8 moto_gate_nav_request(void);
uint8 moto_tof_avoid_request(void);
uint8 moto_roll_rate_test_request(void);
uint8 moto_roll_balance_test_request(void);
uint8 moto_pitch_rate_test_request(void);
uint8 moto_pitch_balance_test_request(void);
uint8 moto_yaw_rate_test_request(void);
uint8 moto_roll_yaw_test_request(void);
uint8 moto_motor_test_request(int left_pwm,int right_pwm);
uint8 moto_vel_test_request(int left_cps,int right_cps);
uint8 moto_tri_test_request(void);
void moto_stop_request(void);
uint8 moto_take_stop_key(void);
uint8 moto_recalibrate_imu(void);
uint8 moto_imu_initializing(void);
uint8 moto_ensure_imu_init(void);
uint8 moto_save_parameters(void);
#endif
