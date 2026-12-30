#include "zf_common_headfile.h"
#include "moto_board.h"
#include "moto_params.h"
#include <math.h>
#include <string.h>

const moto_parameter_desc moto_parameter_table[MP_COUNT] = {
    {"bal_roll_zero",   "Roll Zero",      "Zero",  MOTO_BALANCE_ZERO_DEG, -180, 180, .1f, 0},
    {"r_angle_kp",      "Angle KP",       "Angle", MOTO_ANGLE_KP, 0, 150, .5f, 0},
    {"r_angle_kd",      "Angle KD",       "Angle", MOTO_ANGLE_KD, 0, 200, 1, 0},
    {"r_angle_ki",      "Angle KI",       "Angle", MOTO_ANGLE_KI, 0, 10, .01f, 0},
    {"r_angle_outer",   "Outer KP",       "Angle", MOTO_ANGLE_KP_OUTER, 0, 150, .5f, 0},
    {"r_angle_break",   "Break deg",      "Angle", MOTO_ANGLE_BREAK_DEG, 1, 35, 1, 0},
    {"r_rate_kp",       "Rate KP",        "Rate",  MOTO_RATE_KP, 0, 200, .5f, 0},
    {"r_rate_ki",       "Rate KI",        "Rate",  MOTO_RATE_KI, 0, 20, .01f, 0},
    {"r_rate_kd",       "Rate KD",        "Rate",  MOTO_RATE_KD, 0, 100, .1f, 0},
    {"r_pwm_limit",     "PWM limit",      "Rate",  MOTO_RATE_PWM_LIMIT, 0, MOTO_PWM_MAX, 100, 1},
    {"bal_pitch_zero",  "Pitch Zero",     "Zero",  0.0f, -180, 180, .1f, 0},
    {"y_rate_k",        "Yaw Rate K",     "Yaw",   MOTO_YAW_RATE_K, -0.5f, 0.5f, .01f, 0},
    {"y_ang_k",         "Yaw Ang K",      "Yaw",   MOTO_YAW_ANG_K, -0.5f, 0.5f, .01f, 0},
    {"p_rate_kp",       "P Rate KP",      "Pitch", MOTO_P_RATE_KP, 0, 200, .5f, 0},
    {"p_rate_ki",       "P Rate KI",      "Pitch", MOTO_P_RATE_KI, 0, 20, .01f, 0},
    {"p_rate_kd",       "P Rate KD",      "Pitch", MOTO_P_RATE_KD, 0, 100, .1f, 0},
    {"p_pwm_limit",     "P PWM limit",    "Pitch", MOTO_P_PWM_LIMIT, 0, MOTO_PWM_MAX, 100, 1},
    {"p_angle_kp",      "P Angle KP",     "Pitch", MOTO_P_ANGLE_KP, 0, 150, .5f, 0},
    {"p_angle_kd",      "P Angle KD",     "Pitch", MOTO_P_ANGLE_KD, 0, 200, 1, 0},
    {"p_angle_ki",      "P Angle KI",     "Pitch", MOTO_P_ANGLE_KI, 0, 10, .01f, 0},
    {"p_dir",           "Pitch Dir",      "Pitch", MOTO_P_DIR_INVERT, 0, 1, 1, 1},
    {"r_vel_kp",        "R Vel KP",       "Angle", MOTO_R_VEL_KP, -0.5f, 0.5f, .0001f, 0},
    {"r_vel_ki",        "R Vel KI",       "Angle", MOTO_R_VEL_KI, -0.5f, 0.5f, .0001f, 0},
    {"p_vel_kp",        "P Vel KP",       "Pitch", MOTO_P_VEL_KP, -0.5f, 0.5f, .0001f, 0},
    {"p_vel_ki",        "P Vel KI",       "Pitch", MOTO_P_VEL_KI, -0.5f, 0.5f, .0001f, 0},
    {"ctrl_mode",       "Ctrl Mode",      "LQI",   MOTO_CTRL_MODE_DEFAULT, 0, 2, 1, 1},
    {"r_lqi_k1",        "R K1 Ang",       "LQI",   MOTO_R_LQI_K1, -2000, 2000, 10, 0},
    {"r_lqi_k2",        "R K2 Rate",      "LQI",   MOTO_R_LQI_K2, -200, 200, 1, 0},
    {"r_lqi_k3",        "R K3 Vel",       "LQI",   MOTO_R_LQI_K3, -50, 50, .2f, 0},
    {"r_lqi_k4",        "R K4 Int",       "LQI",   MOTO_R_LQI_K4, -20, 20, .1f, 0},
    {"p_lqi_k1",        "P K1 Ang",       "LQI",   MOTO_P_LQI_K1, -2000, 2000, 10, 0},
    {"p_lqi_k2",        "P K2 Rate",      "LQI",   MOTO_P_LQI_K2, -200, 200, 1, 0},
    {"p_lqi_k3",        "P K3 Vel",       "LQI",   MOTO_P_LQI_K3, -50, 50, .2f, 0},
    {"p_lqi_k4",        "P K4 Int",       "LQI",   MOTO_P_LQI_K4, -20, 20, .1f, 0},
    {"lqi_dz",          "Deadzone",       "LQI",   MOTO_LQI_DEADZONE_PWM, 0, 2000, 50, 1},
    {"l_dir",           "Left Dir",       "Motor", (MOTO_LEFT_PWM_SIGN < 0.0f) ? 1.0f : 0.0f, 0, 1, 1, 1},
    {"r_dir",           "Right Dir",      "Motor", (MOTO_RIGHT_PWM_SIGN < 0.0f) ? 1.0f : 0.0f, 0, 1, 1, 1},
    {"l_enc_dir",       "L Enc Dir",      "Motor", (MOTO_LEFT_ENC_SIGN < 0) ? 1.0f : 0.0f, 0, 1, 1, 1},
    {"r_enc_dir",       "R Enc Dir",      "Motor", (MOTO_RIGHT_ENC_SIGN < 0) ? 1.0f : 0.0f, 0, 1, 1, 1},
    {"l_dz",            "L Deadzone",     "Motor", MOTO_LEFT_DZ_DEFAULT, 0, 2500, 50, 1},
    {"r_dz",            "R Deadzone",     "Motor", MOTO_RIGHT_DZ_DEFAULT, 0, 2500, 50, 1},
    {"m_vel_kp",        "M Vel KP",       "PIMode",  MOTO_M_VEL_KP, 0, 20, .05f, 0},
    {"m_vel_ki",        "M Vel KI",       "PIMode",  MOTO_M_VEL_KI, 0, 200, .5f, 0},
    {"m_vel_kff",       "M Vel Kff",      "PIMode",  MOTO_M_VEL_KFF, 0, 5, .02f, 0},
    {"m_vel_lim",       "M Vel Lim",      "PIMode",  MOTO_M_VEL_LIM, 200, 12000, 200, 1},
    {"m_acc_scale",     "Acc Scale",      "PIMode",  MOTO_M_ACC_SCALE, .05f, 20, .05f, 0},
    {"pi_r_rate_kp",    "Rate KP",        "PIRoll",  MOTO_PI_R_RATE_KP, 0, 200, .5f, 0},
    {"pi_r_rate_ki",    "Rate KI",        "PIRoll",  MOTO_PI_R_RATE_KI, 0, 20, .05f, 0},
    {"pi_r_ang_kp",     "Angle KP",       "PIRoll",  MOTO_PI_R_ANGLE_KP, 0, 150, .5f, 0},
    {"pi_r_ang_kd",     "Angle KD",       "PIRoll",  MOTO_PI_R_ANGLE_KD, 0, 200, 1, 0},
    {"pi_r_vel_kp",     "Vel KP",         "PIRoll",  MOTO_PI_R_VEL_KP, -0.5f, 0.5f, .001f, 0},
    {"pi_r_vel_ki",     "Vel KI",         "PIRoll",  MOTO_PI_R_VEL_KI, -0.5f, 0.5f, .001f, 0},
    {"pi_p_rate_kp",    "P Rate KP",      "PIPitch", MOTO_PI_P_RATE_KP, 0, 200, .5f, 0},
    {"pi_p_rate_ki",    "P Rate KI",      "PIPitch", MOTO_PI_P_RATE_KI, 0, 20, .05f, 0},
    {"pi_p_ang_kp",     "P Angle KP",     "PIPitch", MOTO_PI_P_ANGLE_KP, 0, 150, .5f, 0},
    {"pi_p_ang_kd",     "P Angle KD",     "PIPitch", MOTO_PI_P_ANGLE_KD, 0, 200, 1, 0},
    {"pi_p_vel_kp",     "P Vel KP",       "PIPitch", MOTO_PI_P_VEL_KP, -0.5f, 0.5f, .001f, 0},
    {"pi_p_vel_ki",     "P Vel KI",       "PIPitch", MOTO_PI_P_VEL_KI, -0.5f, 0.5f, .001f, 0},
    {"tri_amp",         "Tri Amp",        "PIMode",  4000.0f, 200.0f, 10000.0f, 200.0f, 1},
    {"tri_period",      "Tri Period",     "PIMode",  4.0f, 0.5f, 10.0f, 0.5f, 0},
};
float moto_parameter[MP_COUNT];
static float stored[MP_COUNT];
static uint8 has_saved;
static uint32 parameter_revision;

#define RECORD_MAGIC 0x4d323642u
#define RECORD_VERSION 12u
#define LEGACY_V11_VERSION 11u
#define LEGACY_V11_PARAM_COUNT 58u
#define LEGACY_V10_VERSION 10u
#define LEGACY_V10_PARAM_COUNT 41u
#define LEGACY_V9_VERSION 9u
#define LEGACY_V9_PARAM_COUNT 39u
#define LEGACY_V8_VERSION 8u
#define LEGACY_V8_PARAM_COUNT 35u
#define LEGACY_V7_VERSION 7u
#define LEGACY_V7_PARAM_COUNT 25u
#define LEGACY_V6_VERSION 6u
#define LEGACY_V6_PARAM_COUNT 21u
#define LEGACY_V5_VERSION 5u
#define LEGACY_V5_PARAM_COUNT 22u
#define LEGACY_V4_VERSION 4u
#define LEGACY_V4_PARAM_COUNT 14u
#define LEGACY_V3_VERSION 3u
#define LEGACY_V3_PARAM_COUNT 14u
#define LEGACY_V2_VERSION 2u
#define LEGACY_V2_PARAM_COUNT 12u
#define LEGACY_V1_VERSION 1u
#define LEGACY_V1_PARAM_COUNT 11u
#define PAGE_A 7u
#define PAGE_B 8u
#define RECORD_WORDS (MP_COUNT+4u)

static uint8 valid(unsigned id, float v)
{
    if (id>=MP_COUNT || !isfinite(v)) return 0;
    const moto_parameter_desc *d=&moto_parameter_table[id];
    return (uint8)(v>=d->minimum && v<=d->maximum && (!d->integer || v==floorf(v)));
}

static uint32 checksum(const uint32 *words,unsigned count)
{
    uint32 crc=0xffffffffu;
    for (unsigned k=0; k<count-1u; ++k)
    {
        crc ^= words[k];
        for (unsigned j=0; j<32u; ++j) crc=(crc>>1)^((crc&1u)?0xedb88320u:0u);
    }
    return ~crc;
}

static void read_words(unsigned page,uint32 *words)
{
    /* This driver reads each payload word at its DFlash programming stride. */
    flash_read_page_to_buffer(0,page);
    for (unsigned i=0;i<RECORD_WORDS;++i) words[i]=flash_union_buffer[i].uint32_type;
}

static uint8 read_record(unsigned page,uint32 *words)
{
    if (!flash_check(0,page)) return 0;
    read_words(page,words);
    if (words[0]!=RECORD_MAGIC) return 0;
    unsigned params;
    uint8 has_axis_slot=0;
    if (words[1]==RECORD_VERSION) params=MP_COUNT;
    else if (words[1]==LEGACY_V11_VERSION) params=LEGACY_V11_PARAM_COUNT;
    else if (words[1]==LEGACY_V10_VERSION) params=LEGACY_V10_PARAM_COUNT;
    else if (words[1]==LEGACY_V9_VERSION) params=LEGACY_V9_PARAM_COUNT;
    else if (words[1]==LEGACY_V8_VERSION) params=LEGACY_V8_PARAM_COUNT;
    else if (words[1]==LEGACY_V7_VERSION) params=LEGACY_V7_PARAM_COUNT;
    else if (words[1]==LEGACY_V6_VERSION) params=LEGACY_V6_PARAM_COUNT;
    else if (words[1]==LEGACY_V5_VERSION) { params=LEGACY_V5_PARAM_COUNT; has_axis_slot=1; }
    else if (words[1]==LEGACY_V4_VERSION) { params=LEGACY_V4_PARAM_COUNT; has_axis_slot=1; }
    else if (words[1]==LEGACY_V3_VERSION) { params=LEGACY_V3_PARAM_COUNT; has_axis_slot=1; }
    else if (words[1]==LEGACY_V2_VERSION) { params=LEGACY_V2_PARAM_COUNT; has_axis_slot=1; }
    else if (words[1]==LEGACY_V1_VERSION) { params=LEGACY_V1_PARAM_COUNT; has_axis_slot=1; }
    else return 0;
    if (words[params+3u]!=checksum(words,params+4u)) return 0;
    for (unsigned i=has_axis_slot ? 1u : 0u; i<params; ++i)
    {
        float value;
        memcpy(&value,&words[i+3u],sizeof(value));
        const unsigned id=has_axis_slot ? (i-1u) : i;
        if (!valid(id,value)) return 0;
    }
    return 1;
}

static unsigned latest(uint32 *record)
{
    uint32 b[RECORD_WORDS];
    uint8 have_a=read_record(PAGE_A,record);
    if (read_record(PAGE_B,b) && (!have_a || (int32)(b[2]-record[2])>0))
    {
        memcpy(record,b,sizeof(b));
        return PAGE_B;
    }
    return have_a ? PAGE_A : 0;
}

uint32 moto_params_revision(void) { return parameter_revision; }

void moto_params_defaults(void)
{
    ++parameter_revision;
    for (unsigned i=0;i<MP_COUNT;++i) moto_parameter[i]=moto_parameter_table[i].initial;
}

uint8 moto_params_set(unsigned id,float value)
{
    if (!valid(id,value)) return 0;
    if (moto_parameter[id]!=value)
    {
        moto_parameter[id]=value;
        ++parameter_revision;
    }
    return 1;
}

uint8 moto_params_load(void)
{
    uint32 words[RECORD_WORDS];
    if (!latest(words)) return 0;
    for (unsigned i=0;i<MP_COUNT;++i) stored[i]=moto_parameter_table[i].initial;
    if (words[1]==LEGACY_V1_VERSION)
    {
        float legacy_axis=0.0f;
        memcpy(&legacy_axis,words+3,sizeof(legacy_axis));
        memcpy(stored,words+4,(LEGACY_V1_PARAM_COUNT-1u)*sizeof(stored[0]));
        const float legacy_zero=stored[MP_ROLL_ZERO];
        stored[MP_PITCH_ZERO]=moto_parameter_table[MP_PITCH_ZERO].initial;
        if (legacy_axis!=0.0f)
        {
            stored[MP_PITCH_ZERO]=legacy_zero;
            stored[MP_ROLL_ZERO]=moto_parameter_table[MP_ROLL_ZERO].initial;
        }
    }
    else if (words[1]==LEGACY_V2_VERSION)
        memcpy(stored,words+4,(LEGACY_V2_PARAM_COUNT-1u)*sizeof(stored[0]));
    else if (words[1]==LEGACY_V3_VERSION)
    {
        /* V3 used negative stabilizing Yaw gains; negate on load for V4+ positive sign. */
        memcpy(stored,words+4,(LEGACY_V3_PARAM_COUNT-1u)*sizeof(stored[0]));
        if (stored[MP_YAW_RATE_K]!=0.0f) stored[MP_YAW_RATE_K]=-stored[MP_YAW_RATE_K];
        if (stored[MP_YAW_ANG_K]!=0.0f) stored[MP_YAW_ANG_K]=-stored[MP_YAW_ANG_K];
    }
    else if (words[1]==LEGACY_V4_VERSION)
        memcpy(stored,words+4,(LEGACY_V4_PARAM_COUNT-1u)*sizeof(stored[0]));
    else if (words[1]==LEGACY_V5_VERSION)
        memcpy(stored,words+4,(LEGACY_V5_PARAM_COUNT-1u)*sizeof(stored[0]));
    else if (words[1]==LEGACY_V6_VERSION)
        memcpy(stored,words+3,LEGACY_V6_PARAM_COUNT*sizeof(stored[0]));
    else if (words[1]==LEGACY_V7_VERSION)
        memcpy(stored,words+3,LEGACY_V7_PARAM_COUNT*sizeof(stored[0]));
    else if (words[1]==LEGACY_V8_VERSION)
        memcpy(stored,words+3,LEGACY_V8_PARAM_COUNT*sizeof(stored[0]));
    else if (words[1]==LEGACY_V9_VERSION)
        memcpy(stored,words+3,LEGACY_V9_PARAM_COUNT*sizeof(stored[0]));
    else if (words[1]==LEGACY_V10_VERSION)
        memcpy(stored,words+3,LEGACY_V10_PARAM_COUNT*sizeof(stored[0]));
    else memcpy(stored,words+3,sizeof(stored));
    memcpy(moto_parameter,stored,sizeof(stored));
    ++parameter_revision;
    has_saved=1;
    return 1;
}

uint8 moto_params_save(void)
{
    uint32 words[RECORD_WORDS]={0}, check[RECORD_WORDS];
    const unsigned current=latest(words);
    const unsigned target=current==PAGE_A ? PAGE_B : PAGE_A;
    words[0]=RECORD_MAGIC;
    words[1]=RECORD_VERSION;
    words[2]=current ? words[2]+1u : 1u;
    memcpy(words+3,moto_parameter,sizeof(moto_parameter));
    words[MP_COUNT+3u]=checksum(words,MP_COUNT+4u);
    flash_write_page(0,target,words,MP_COUNT+4u);
    if (!read_record(target,check) || memcmp(words,check,(MP_COUNT+4u)*sizeof(uint32))) return 0;
    memcpy(stored,moto_parameter,sizeof(stored));
    has_saved=1;
    return 1;
}

void moto_params_init(void)
{
    moto_params_defaults();
    (void)moto_params_load();
}

const char *moto_params_status(void)
{
    if (!has_saved) return "RAM / NO SAVED SET";
    return memcmp(moto_parameter,stored,sizeof(stored)) ? "RAM / UNSAVED" : "FLASH SET LOADED";
}
