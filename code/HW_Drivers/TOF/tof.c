#include "zf_common_headfile.h"
#include "HW_Drivers/TOF/tof.h"
#include "HW_Drivers/TOF/uld/vl53l8cx_api.h"
#include <string.h>

#define MOTO_TOF_I2C_DELAY    (2u)
#define MOTO_TOF_POLL_MS      (50u)   /* 20 Hz polling */
#define MOTO_TOF_STALE_MS     (300u)

/* Place large VL53L8CX ULD device/result structs in spare CPU1 DSPR. */
#if defined(__TASKING__)
#pragma section farbss "cpu1_dsram"
#endif
static VL53L8CX_Configuration s_l8cx_dev;
static VL53L8CX_ResultsData   s_l8cx_res;
#if defined(__TASKING__)
#pragma section farbss restore
#endif

static uint8  s_initialized;
static uint8  s_valid;
static uint8  s_min_zone = 255u;
static uint8  s_valid_count;
static uint8  s_device_id;
static uint8  s_revision_id;
static uint8  s_med_count;
static uint8  s_med_index;
static uint16 s_zone_mm[MOTO_TOF_ZONE_COUNT];
static uint8  s_zone_valid[MOTO_TOF_ZONE_COUNT];
static uint16 s_raw_mm = MOTO_TOF_INVALID_MM;
static uint16 s_filtered_mm = MOTO_TOF_INVALID_MM;
static uint16 s_med_buf[3];
static uint32 s_sample_seq;
static uint32 s_last_poll_ms;
static uint32 s_last_valid_ms;

static uint16 median3_u16(uint16 a, uint16 b, uint16 c)
{
    if (a > b) { uint16 t = a; a = b; b = t; }
    if (b > c) { uint16 t = b; b = c; c = t; }
    if (a > b) { uint16 t = a; a = b; b = t; }
    return b;
}

static void invalidate_grid(void)
{
    for (unsigned i = 0u; i < MOTO_TOF_ZONE_COUNT; ++i)
    {
        s_zone_mm[i] = MOTO_TOF_INVALID_MM;
        s_zone_valid[i] = 0u;
    }
    s_raw_mm = MOTO_TOF_INVALID_MM;
    s_filtered_mm = MOTO_TOF_INVALID_MM;
    s_min_zone = 255u;
    s_valid_count = 0u;
    s_valid = 0u;
}

uint8 tof_init(void)
{
    uint8 status = VL53L8CX_STATUS_OK;
    uint8 is_alive = 0u;

    s_initialized = 0u;
    s_device_id = 0u;
    s_revision_id = 0u;
    s_med_count = 0u;
    s_med_index = 0u;
    s_sample_seq = 0u;
    s_last_poll_ms = 0u;
    s_last_valid_ms = 0u;
    invalidate_grid();

    memset(&s_l8cx_dev, 0, sizeof(s_l8cx_dev));
    memset(&s_l8cx_res, 0, sizeof(s_l8cx_res));

    gpio_init(MOTO_TOF_LPN_PIN, GPO, GPIO_HIGH, GPO_PUSH_PULL);
    s_l8cx_dev.platform.address = VL53L8CX_DEFAULT_I2C_ADDRESS;
    s_l8cx_dev.platform.lpn_pin = MOTO_TOF_LPN_PIN;
    soft_iic_init(&s_l8cx_dev.platform.iic, (uint32)(VL53L8CX_DEFAULT_I2C_ADDRESS >> 1),
                  MOTO_TOF_I2C_DELAY, MOTO_TOF_SCL_PIN, MOTO_TOF_SDA_PIN);
    s_l8cx_dev.platform.ready = 1u;

    (void)VL53L8CX_Reset_Sensor(&s_l8cx_dev.platform);

    /* Probe device_id / revision_id before heavy 84 KB firmware download. */
    (void)VL53L8CX_WrByte(&s_l8cx_dev.platform, 0x7FFFU, 0x00U);
    (void)VL53L8CX_RdByte(&s_l8cx_dev.platform, 0x0000U, &s_device_id);
    (void)VL53L8CX_RdByte(&s_l8cx_dev.platform, 0x0001U, &s_revision_id);
    (void)VL53L8CX_WrByte(&s_l8cx_dev.platform, 0x7FFFU, 0x02U);

    status = vl53l8cx_is_alive(&s_l8cx_dev, &is_alive);
    if (status != VL53L8CX_STATUS_OK || !is_alive)
        return 0u;

    status = vl53l8cx_init(&s_l8cx_dev);
    if (status != VL53L8CX_STATUS_OK)
        return 0u;

    status |= vl53l8cx_set_resolution(&s_l8cx_dev, VL53L8CX_RESOLUTION_4X4);
    status |= vl53l8cx_set_ranging_frequency_hz(&s_l8cx_dev, 20u);
    status |= vl53l8cx_set_ranging_mode(&s_l8cx_dev, VL53L8CX_RANGING_MODE_CONTINUOUS);
    status |= vl53l8cx_start_ranging(&s_l8cx_dev);
    if (status != VL53L8CX_STATUS_OK)
        return 0u;

    s_initialized = 1u;
    return 1u;
}

void tof_poll(uint32 now_ms)
{
    uint8 ready = 0u;
    if (!s_initialized)
        return;
    if ((uint32)(now_ms - s_last_poll_ms) < MOTO_TOF_POLL_MS)
        return;
    s_last_poll_ms = now_ms;

    if (vl53l8cx_check_data_ready(&s_l8cx_dev, &ready) == VL53L8CX_STATUS_OK && ready)
    {
        if (vl53l8cx_get_ranging_data(&s_l8cx_dev, &s_l8cx_res) == VL53L8CX_STATUS_OK)
        {
            uint16 best_mm = MOTO_TOF_INVALID_MM;
            uint8 best_zone = 255u;
            uint8 count = 0u;
            for (unsigned i = 0u; i < MOTO_TOF_ZONE_COUNT; ++i)
            {
                const uint8 st = s_l8cx_res.target_status[i];
                const uint8 nb = s_l8cx_res.nb_target_detected[i];
                const int16 d  = s_l8cx_res.distance_mm[i];
                if (nb > 0u && (st == 5u || st == 9u) && d > 0 && d <= (int16)MOTO_TOF_MAX_MM)
                {
                    s_zone_mm[i] = (uint16)d;
                    s_zone_valid[i] = 1u;
                    count++;
                    if ((uint16)d < best_mm)
                    {
                        best_mm = (uint16)d;
                        best_zone = (uint8)i;
                    }
                }
                else
                {
                    s_zone_mm[i] = MOTO_TOF_INVALID_MM;
                    s_zone_valid[i] = 0u;
                }
            }
            s_valid_count = count;
            s_min_zone = best_zone;
            s_sample_seq++;
            if (count > 0u)
            {
                s_raw_mm = best_mm;
                s_med_buf[s_med_index] = best_mm;
                s_med_index = (uint8)((s_med_index + 1u) % 3u);
                if (s_med_count < 3u)
                {
                    s_med_count++;
                    s_filtered_mm = best_mm;
                }
                else
                {
                    s_filtered_mm = median3_u16(s_med_buf[0], s_med_buf[1], s_med_buf[2]);
                }
                s_last_valid_ms = now_ms;
                s_valid = 1u;
                return;
            }
        }
    }

    if (s_valid && (uint32)(now_ms - s_last_valid_ms) > MOTO_TOF_STALE_MS)
        invalidate_grid();
}

void tof_get(tof_snapshot_t *out, uint32 now_ms)
{
    if (!out)
        return;
    memcpy(out->zone_mm, s_zone_mm, sizeof(s_zone_mm));
    memcpy(out->zone_valid, s_zone_valid, sizeof(s_zone_valid));
    out->raw_mm = s_raw_mm;
    out->filtered_mm = s_filtered_mm;
    out->min_zone = s_min_zone;
    out->valid_count = s_valid_count;
    out->device_id = s_device_id;
    out->revision_id = s_revision_id;
    out->initialized = s_initialized;
    out->valid = s_valid;
    out->sample_seq = s_sample_seq;
    out->age_ms = s_sample_seq ? (uint32)(now_ms - s_last_valid_ms) : 0u;
}
