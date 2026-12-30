#ifndef MOTO_BOARD_H
#define MOTO_BOARD_H

/* SeekFree universal motherboard V2.6.2.1, sheets 4-5. */
#define MOTO_LEFT_DIR        P21_2        /* P5.2 */
#define MOTO_LEFT_PWM        ATOM0_CH1_P21_3 /* P5.6; GND P5.4 */
#define MOTO_RIGHT_DIR       P21_4        /* P5.1 */
#define MOTO_RIGHT_PWM       ATOM0_CH3_P21_5 /* P5.5; GND P5.3 */
/* Logical +PWM spins both wheels in the same forward direction (left inverted). */
#define MOTO_LEFT_PWM_SIGN   (-1.0f)
#define MOTO_RIGHT_PWM_SIGN  (+1.0f)
/* Per-wheel static deadzone compensation defaults (~80% of measured breakaway PWM: L~800, R~1000). */
#define MOTO_LEFT_DZ_DEFAULT  (650.0f)
#define MOTO_RIGHT_DZ_DEFAULT (850.0f)
#define MOTO_PWM_HZ          500u
#define MOTO_PWM_MAX         9800u

#define MOTO_LEFT_ENC        TIM2_ENCODER /* P11 (GPT1, 4x quadrature) */
#define MOTO_LEFT_ENC_A      TIM2_ENCODER_CH1_P33_7 /* P11.4 */
#define MOTO_LEFT_ENC_B      TIM2_ENCODER_CH2_P33_6 /* P11.3 */
#define MOTO_RIGHT_ENC       TIM4_ENCODER /* P13 (GPT1, 4x quadrature) */
#define MOTO_RIGHT_ENC_A     TIM4_ENCODER_CH1_P02_8 /* P13.4 */
#define MOTO_RIGHT_ENC_B     TIM4_ENCODER_CH2_P00_9 /* P13.3 */
/* Each motor's positive logical PWM uses positive encoder feedback. */
#define MOTO_LEFT_ENC_SIGN   (+1)
#define MOTO_RIGHT_ENC_SIGN  (-1)
/* Normalize 4x quadrature PPR to 512-line 1x equivalent (left=1024x4 -> 0.125x, right=512x4 -> 0.25x). */
#define MOTO_LEFT_ENC_SCALE  (0.125f)
#define MOTO_RIGHT_ENC_SCALE (0.25f)

/* Reversed key mapping for 180-deg rotated display:
 * Up=K4(P11_3), Down=K3(P11_2), OK/Stop=K2(P20_7), Back=K1(P20_6). */
#define MOTO_KEY_PAGE_PIN    P11_3        /* S6/K4 */
#define MOTO_KEY_START_PIN   P11_2        /* S5/K3 */
#define MOTO_KEY_STOP_PIN    P20_7        /* S4/K2 */
#define MOTO_KEY_GATE_PIN    P20_6        /* S3/K1 */
#define MOTO_LCD_TYPE        IPS200_TYPE_SPI

#define MOTO_GATE_UP_ADC     ADC0_CH0_A0  /* P7.1 -> OPA_MOD1 IN1 */
#define MOTO_GATE_FRONT_ADC  ADC0_CH1_A1  /* P7.3 -> IN2 */
#define MOTO_GATE_MINUS_ADC  ADC0_CH2_A2  /* P7.4 -> IN3 */
#define MOTO_GATE_PLUS_ADC   ADC0_CH3_A3  /* P7.6 -> IN4 */

/* Rear-wheel upright IMU660RB (-Y up when dir=-1) mapping and balance seed. */
#define MOTO_IMU_FORWARD_DIR (-1)
#define MOTO_BALANCE_USE_PITCH 0
#define MOTO_BALANCE_ZERO_DEG 0.8f
#define MOTO_ANGLE_KP         4.0f
#define MOTO_ANGLE_KP_OUTER   6.5f
#define MOTO_ANGLE_BREAK_DEG  30.0f
#define MOTO_ANGLE_KI         0.0f
#define MOTO_ANGLE_I_LIMIT    500.0f
#define MOTO_ANGLE_KD         16.0f
#define MOTO_RATE_KP          46.5f
#define MOTO_RATE_KI          1.58f
#define MOTO_RATE_KD          0.0f
#define MOTO_RATE_PWM_LIMIT   6000.0f
#define MOTO_YAW_RATE_K       0.0f
#define MOTO_YAW_ANG_K        0.0f
#define MOTO_YAW_LEAN_LIMIT   8.0f

#define MOTO_P_RATE_KP        20.0f
#define MOTO_P_RATE_KI        0.5f
#define MOTO_P_RATE_KD        0.0f
#define MOTO_P_PWM_LIMIT      4000.0f
#define MOTO_P_ANGLE_KP       4.0f
#define MOTO_P_ANGLE_KD       0.0f
#define MOTO_P_ANGLE_KI       0.0f
#define MOTO_P_DIR_INVERT     0.0f

#define MOTO_R_VEL_KP         0.0f
#define MOTO_R_VEL_KI         0.0f
#define MOTO_P_VEL_KP         0.0f
#define MOTO_P_VEL_KI         0.0f
#define MOTO_VEL_LEAN_LIMIT   5.0f
#define MOTO_VEL_I_LIMIT      2000.0f
#define MOTO_VEL_MAX_STEP_CPS 12000.0f /* Max plausible velocity change per 5 ms (60 cnt/5ms) */
#define MOTO_VEL_MAX_CPS      60000.0f /* Absolute velocity sanity cap (~120 rev/s on 512-line equiv) */

/* Dual-axis LQI controller defaults (0=Cascade PID, 1=LQI full-state, 2=PI Mode 4-loop). */
#define MOTO_CTRL_MODE_DEFAULT 1.0f
#define MOTO_R_LQI_K1          300.0f  /* Roll angle gain (PWM / deg) */
#define MOTO_R_LQI_K2          35.0f   /* Roll angular-rate gain (PWM / (deg/s)) */
#define MOTO_R_LQI_K3          2.0f    /* Roll wheel-velocity gain (PWM / (cnt/s)) */
#define MOTO_R_LQI_K4          1.2f    /* Roll velocity-integral gain (PWM / cnt) */
#define MOTO_P_LQI_K1          250.0f  /* Pitch angle gain (PWM / deg) */
#define MOTO_P_LQI_K2          20.0f   /* Pitch angular-rate gain (PWM / (deg/s)) */
#define MOTO_P_LQI_K3          2.0f    /* Pitch wheel-velocity gain (PWM / (cnt/s)) */
#define MOTO_P_LQI_K4          1.2f    /* Pitch velocity-integral gain (PWM / cnt) */
#define MOTO_LQI_DEADZONE_PWM  0.0f    /* Optional brushed deadzone comp (PWM, smooth ramp) */
#define MOTO_LQI_I_PWM_LIMIT   1800.0f /* Max PWM contribution from LQI integral state */

/* Mode 2 (PI Mode): 4-loop cascade PID + independent 5 ms left/right motor velocity PI. */
#define MOTO_M_VEL_KP          4.0f    /* Motor inner-loop velocity P (PWM / (cnt/s)) */
#define MOTO_M_VEL_KI          25.0f   /* Motor inner-loop velocity I (PWM / cnt) */
#define MOTO_M_VEL_KFF         3.0f    /* Motor inner-loop velocity feedforward (PWM / (cnt/s)) */
#define MOTO_M_VEL_LIM         800.0f  /* Target wheel velocity limit (512-equiv cnt/s) */
#define MOTO_M_ACC_SCALE       1.0f    /* Outer accel-to-vel integration scale */
#define MOTO_PI_R_RATE_KP      25.0f
#define MOTO_PI_R_RATE_KI      0.8f
#define MOTO_PI_R_ANGLE_KP     4.0f
#define MOTO_PI_R_ANGLE_KD     0.0f
#define MOTO_PI_R_VEL_KP       0.0f
#define MOTO_PI_R_VEL_KI       0.0f
#define MOTO_PI_P_RATE_KP      15.0f
#define MOTO_PI_P_RATE_KI      0.4f
#define MOTO_PI_P_ANGLE_KP     4.0f
#define MOTO_PI_P_ANGLE_KD     0.0f
#define MOTO_PI_P_VEL_KP       0.0f
#define MOTO_PI_P_VEL_KI       0.0f

#define MOTO_REMOTE_TIMEOUT_MS    350u   /* Auto-zero remote command if WiFi heartbeat stops */
#define MOTO_REMOTE_TILT_MAX_DEG  5.0f   /* Max commanded tilt offset per axis (deg) */
#define MOTO_REMOTE_TILT_SLEW_DPS 20.0f  /* Tilt ramp rate limit (deg/s) */
#define MOTO_REMOTE_VEL_MAX_CPS   600.0f /* Max commanded target wheel velocity per axis (cnt/s) */
#define MOTO_REMOTE_VEL_SLEW_CPS2 800.0f /* Target velocity ramp rate limit (cnt/s^2) */

#define MOTO_START_TILT_DEG  12.0f
#define MOTO_STOP_TILT_DEG   35.0f
#endif
