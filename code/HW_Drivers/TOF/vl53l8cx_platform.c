#include "zf_common_headfile.h"
#include "HW_Drivers/TOF/uld/vl53l8cx_platform.h"

#define VL53L8CX_I2C_CHUNK_SIZE  (256u)

static uint8 s_i2c_tx_buf[2u + VL53L8CX_I2C_CHUNK_SIZE];

uint8_t VL53L8CX_RdByte(VL53L8CX_Platform *p_platform, uint16_t RegisterAddress, uint8_t *p_value)
{
    return VL53L8CX_RdMulti(p_platform, RegisterAddress, p_value, 1u);
}

uint8_t VL53L8CX_WrByte(VL53L8CX_Platform *p_platform, uint16_t RegisterAddress, uint8_t value)
{
    return VL53L8CX_WrMulti(p_platform, RegisterAddress, &value, 1u);
}

uint8_t VL53L8CX_RdMulti(VL53L8CX_Platform *p_platform, uint16_t RegisterAddress, uint8_t *p_values, uint32_t size)
{
    if (!p_platform || !p_platform->ready || (!p_values && size > 0u))
        return 1u;
    uint8 reg[2];
    reg[0] = (uint8)(RegisterAddress >> 8);
    reg[1] = (uint8)(RegisterAddress & 0xFFu);
    soft_iic_transfer_8bit_array(&p_platform->iic, reg, 2u, p_values, size);
    return 0u;
}

uint8_t VL53L8CX_WrMulti(VL53L8CX_Platform *p_platform, uint16_t RegisterAddress, uint8_t *p_values, uint32_t size)
{
    if (!p_platform || !p_platform->ready || (!p_values && size > 0u))
        return 1u;
    uint32_t offset = 0u;
    while (offset < size)
    {
        uint32_t chunk = size - offset;
        if (chunk > VL53L8CX_I2C_CHUNK_SIZE)
            chunk = VL53L8CX_I2C_CHUNK_SIZE;
        const uint16_t addr = (uint16_t)(RegisterAddress + offset);
        s_i2c_tx_buf[0] = (uint8)(addr >> 8);
        s_i2c_tx_buf[1] = (uint8)(addr & 0xFFu);
        memcpy(&s_i2c_tx_buf[2], p_values + offset, chunk);
        soft_iic_write_8bit_array(&p_platform->iic, s_i2c_tx_buf, 2u + chunk);
        offset += chunk;
    }
    return 0u;
}

uint8_t VL53L8CX_Reset_Sensor(VL53L8CX_Platform *p_platform)
{
    if (!p_platform)
        return 1u;
    gpio_set_level(p_platform->lpn_pin, GPIO_LOW);
    system_delay_ms(50);
    gpio_set_level(p_platform->lpn_pin, GPIO_HIGH);
    system_delay_ms(50);
    return 0u;
}

void VL53L8CX_SwapBuffer(uint8_t *buffer, uint16_t size)
{
    for (uint32_t i = 0u; i + 3u < (uint32_t)size; i += 4u)
    {
        const uint8_t b0 = buffer[i];
        const uint8_t b1 = buffer[i + 1u];
        buffer[i]      = buffer[i + 3u];
        buffer[i + 1u] = buffer[i + 2u];
        buffer[i + 2u] = b1;
        buffer[i + 3u] = b0;
    }
}

uint8_t VL53L8CX_WaitMs(VL53L8CX_Platform *p_platform, uint32_t TimeMs)
{
    (void)p_platform;
    system_delay_ms(TimeMs);
    return 0u;
}
