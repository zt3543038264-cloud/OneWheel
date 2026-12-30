#include "zf_common_headfile.h"
#include "IfxGpt12_IncrEnc.h"
#include "moto_app.h"
#include "moto_board.h"

void initial_all(void)
{
    gpio_init(MOTO_LEFT_DIR, GPO, GPIO_LOW, GPO_PUSH_PULL);
    gpio_init(MOTO_RIGHT_DIR, GPO, GPIO_LOW, GPO_PUSH_PULL);
    pwm_init(MOTO_LEFT_PWM, MOTO_PWM_HZ, 0);
    pwm_init(MOTO_RIGHT_PWM, MOTO_PWM_HZ, 0);
    /* GPT2 T5/T6 only support counter mode on TC264 (hardware x4 quadrature is GPT1 T2-T4 only).
     * Slow GPT2 block sampling clock from fGPT/4 (25 MHz) to fGPT/16 (6.25 MHz) to filter sub-160 ns EMI glitches. */
    encoder_quad_init(MOTO_LEFT_ENC, MOTO_LEFT_ENC_A, MOTO_LEFT_ENC_B);
    encoder_quad_init(MOTO_RIGHT_ENC, MOTO_RIGHT_ENC_A, MOTO_RIGHT_ENC_B);
    IfxGpt12_setGpt2BlockPrescaler(&MODULE_GPT120, IfxGpt12_Gpt2BlockPrescaler_16);

    key_init(5);
    ips200_set_dir(IPS200_PORTAIT_180);
    ips200_init(MOTO_LCD_TYPE);
    ips200_set_font(IPS200_8X16_FONT);
    moto_app_init();

    pit_ms_init(CCU60_CH0, 5);
    pit_ms_init(CCU60_CH1, 5);
    pit_ms_init(CCU61_CH0, 2);
    pit_ms_init(CCU61_CH1, 1);
}
