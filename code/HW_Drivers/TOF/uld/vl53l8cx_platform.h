#ifndef _VL53L8CX_PLATFORM_H_
#define _VL53L8CX_PLATFORM_H_

#include <stdint.h>
#include <string.h>
#include "zf_driver_soft_iic.h"
#include "zf_driver_gpio.h"

/* Single target per zone & strip unused outputs to keep I2C fast and RAM small. */
#define VL53L8CX_NB_TARGET_PER_ZONE   1U
#define VL53L8CX_DISABLE_AMBIENT_PER_SPAD
#define VL53L8CX_DISABLE_NB_SPADS_ENABLED
#define VL53L8CX_DISABLE_SIGNAL_PER_SPAD
#define VL53L8CX_DISABLE_RANGE_SIGMA_MM
#define VL53L8CX_DISABLE_REFLECTANCE_PERCENT
#define VL53L8CX_DISABLE_MOTION_INDICATOR

typedef struct
{
    uint16_t             address;
    soft_iic_info_struct iic;
    gpio_pin_enum        lpn_pin;
    uint8_t              ready;
} VL53L8CX_Platform;

uint8_t VL53L8CX_RdByte(VL53L8CX_Platform *p_platform, uint16_t RegisterAddress, uint8_t *p_value);
uint8_t VL53L8CX_WrByte(VL53L8CX_Platform *p_platform, uint16_t RegisterAddress, uint8_t value);
uint8_t VL53L8CX_RdMulti(VL53L8CX_Platform *p_platform, uint16_t RegisterAddress, uint8_t *p_values, uint32_t size);
uint8_t VL53L8CX_WrMulti(VL53L8CX_Platform *p_platform, uint16_t RegisterAddress, uint8_t *p_values, uint32_t size);
uint8_t VL53L8CX_Reset_Sensor(VL53L8CX_Platform *p_platform);
void    VL53L8CX_SwapBuffer(uint8_t *buffer, uint16_t size);
uint8_t VL53L8CX_WaitMs(VL53L8CX_Platform *p_platform, uint32_t TimeMs);

#endif /* _VL53L8CX_PLATFORM_H_ */
