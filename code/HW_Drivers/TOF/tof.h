#ifndef MOTO_HW_TOF_H
#define MOTO_HW_TOF_H

#include "zf_common_typedef.h"

#define MOTO_TOF_GRID_SIZE    (4u)
#define MOTO_TOF_ZONE_COUNT   (16u)
#define MOTO_TOF_INVALID_MM   (8192u)
#define MOTO_TOF_MAX_MM       (4000u)

#define MOTO_TOF_SCL_PIN      (P33_4)
#define MOTO_TOF_SDA_PIN      (P33_5)
#define MOTO_TOF_LPN_PIN      (P20_10)

typedef struct {
    uint16 zone_mm[MOTO_TOF_ZONE_COUNT];
    uint8  zone_valid[MOTO_TOF_ZONE_COUNT];
    uint16 raw_mm;        /* Nearest valid zone raw distance (mm) */
    uint16 filtered_mm;   /* 3-point median of nearest valid zone (mm) */
    uint8  min_zone;      /* Index 0..15 of nearest valid zone (255 = none) */
    uint8  valid_count;   /* Number of valid zones in 4x4 grid */
    uint8  device_id;
    uint8  revision_id;
    uint32 sample_seq;
    uint32 age_ms;
    uint8  initialized;
    uint8  valid;
} tof_snapshot_t;

/* Initialize single-channel ST VL53L8CX (4x4, 20 Hz) over software I2C.
 * Default pins: SCL=P33_4, SDA=P33_5, LPn=P20_10.
 * Returns 1 on success, 0 on failure (non-fatal). */
uint8 tof_init(void);

/* Poll VL53L8CX from main loop (never inside 1ms/2ms balance ISRs). */
void tof_poll(uint32 now_ms);

/* Copy latest VL53L8CX snapshot. */
void tof_get(tof_snapshot_t *out, uint32 now_ms);

#endif
