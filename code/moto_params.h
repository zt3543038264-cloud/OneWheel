#ifndef MOTO_PARAMS_H
#define MOTO_PARAMS_H
#include "zf_common_typedef.h"

typedef enum {
    MP_ROLL_ZERO, MP_ANGLE_KP, MP_ANGLE_KD, MP_ANGLE_KI,
    MP_ANGLE_KP_OUTER, MP_ANGLE_BREAK, MP_RATE_KP, MP_RATE_KI,
    MP_RATE_KD, MP_PWM_LIMIT, MP_PITCH_ZERO,
    MP_YAW_RATE_K, MP_YAW_ANG_K,
    MP_P_RATE_KP, MP_P_RATE_KI, MP_P_RATE_KD, MP_P_PWM_LIMIT,
    MP_P_ANGLE_KP, MP_P_ANGLE_KD, MP_P_ANGLE_KI, MP_P_DIR,
    MP_R_VEL_KP, MP_R_VEL_KI, MP_P_VEL_KP, MP_P_VEL_KI,
    MP_CTRL_MODE,
    MP_R_LQI_K1, MP_R_LQI_K2, MP_R_LQI_K3, MP_R_LQI_K4,
    MP_P_LQI_K1, MP_P_LQI_K2, MP_P_LQI_K3, MP_P_LQI_K4,
    MP_LQI_DZ,
    MP_LEFT_DIR, MP_RIGHT_DIR, MP_LEFT_ENC_DIR, MP_RIGHT_ENC_DIR,
    MP_LEFT_DZ, MP_RIGHT_DZ,
    MP_M_VEL_KP, MP_M_VEL_KI, MP_M_VEL_KFF, MP_M_VEL_LIM, MP_M_ACC_SCALE,
    MP_PI_R_RATE_KP, MP_PI_R_RATE_KI, MP_PI_R_ANGLE_KP, MP_PI_R_ANGLE_KD,
    MP_PI_R_VEL_KP, MP_PI_R_VEL_KI,
    MP_PI_P_RATE_KP, MP_PI_P_RATE_KI, MP_PI_P_ANGLE_KP, MP_PI_P_ANGLE_KD,
    MP_PI_P_VEL_KP, MP_PI_P_VEL_KI,
    MP_TRI_AMP, MP_TRI_PERIOD,
    MP_COUNT
} moto_parameter_id;

typedef struct {
    const char *name, *label, *group;
    float initial, minimum, maximum, step;
    uint8 integer;
} moto_parameter_desc;

extern const moto_parameter_desc moto_parameter_table[MP_COUNT];
extern float moto_parameter[MP_COUNT];

void moto_params_init(void);
uint8 moto_params_set(unsigned id, float value);
uint8 moto_params_load(void);
uint8 moto_params_save(void);
void moto_params_defaults(void);
const char *moto_params_status(void);
uint32 moto_params_revision(void);
#endif
