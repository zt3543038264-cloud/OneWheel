#ifndef TOF_AVOID_H
#define TOF_AVOID_H

#include "HW_Drivers/TOF/tof.h"
#include <math.h>
#include <stdint.h>
#include <string.h>

/* Preset VL53L8CX 4x4 orientation mapping (calibrate after mounting):
 * Logical row 0 = TOP, row 3 = BOTTOM (closest to ground).
 * Logical col 0 = LEFT, col 3 = RIGHT (looking forward from unicycle).
 * Flip or swap below if the sensor is mounted upside-down, mirrored, or rotated 90 deg. */
#ifndef TOF_AVOID_SWAP_XY
#define TOF_AVOID_SWAP_XY   0u
#endif
#ifndef TOF_AVOID_FLIP_ROW
#define TOF_AVOID_FLIP_ROW  0u
#endif
#ifndef TOF_AVOID_FLIP_COL
#define TOF_AVOID_FLIP_COL  0u
#endif

/* Active logical rows for obstacle detection (default 0..2 masks bottom row 3 to reject ground). */
#ifndef TOF_AVOID_ROW_MIN
#define TOF_AVOID_ROW_MIN   0u
#endif
#ifndef TOF_AVOID_ROW_MAX
#define TOF_AVOID_ROW_MAX   2u
#endif

/* Avoidance tuning parameters (conservative defaults for unicycle stability). */
#ifndef TOF_AVOID_BASE_PITCH_DEG
#define TOF_AVOID_BASE_PITCH_DEG  0.6f
#endif
#ifndef TOF_AVOID_MAX_ROLL_DEG
#define TOF_AVOID_MAX_ROLL_DEG    1.2f
#endif
#ifndef TOF_AVOID_SLOW_MM
#define TOF_AVOID_SLOW_MM         1000u
#endif
#ifndef TOF_AVOID_STOP_MM
#define TOF_AVOID_STOP_MM         400u
#endif
#ifndef TOF_AVOID_CLEAR_MM
#define TOF_AVOID_CLEAR_MM        1100u
#endif
#ifndef TOF_AVOID_SIDE_MARGIN_MM
#define TOF_AVOID_SIDE_MARGIN_MM  150u
#endif
#ifndef TOF_AVOID_TIE_MM
#define TOF_AVOID_TIE_MM          80u
#endif
#ifndef TOF_AVOID_LOCK_MIN_MS
#define TOF_AVOID_LOCK_MIN_MS     600u
#endif
#ifndef TOF_AVOID_MAX_AGE_MS
#define TOF_AVOID_MAX_AGE_MS      300u
#endif
#ifndef TOF_AVOID_ROLL_SLEW_DPS
#define TOF_AVOID_ROLL_SLEW_DPS   4.0f
#endif
#ifndef TOF_AVOID_PITCH_SLEW_DPS
#define TOF_AVOID_PITCH_SLEW_DPS  3.0f
#endif

enum {
    TOF_AVOID_OFF = 0u,
    TOF_AVOID_CLEAR,
    TOF_AVOID_STEER,
    TOF_AVOID_BLOCKED,
    TOF_AVOID_SUPPRESSED
};

typedef struct {
    uint32_t sample_ms;
    uint16_t col_mm[MOTO_TOF_GRID_SIZE]; /* Logical cols: 0=L, 1=CL, 2=CR, 3=R */
    uint16_t front_mm;
    uint16_t left_mm;
    uint16_t right_mm;
    float    roll_deg;    /* Positive = slide right, negative = slide left */
    float    pitch_deg;   /* Positive = move forward */
    float    pitch_scale; /* 0.0 .. 1.0 */
    int8_t   steer_dir;   /* -1 = left, 0 = none, +1 = right */
    uint8_t  phase;
    uint8_t  fresh;
    uint8_t  usable;
    uint8_t  suppressed;
} tof_avoid_command_t;

typedef struct {
    uint16_t col_hist[MOTO_TOF_GRID_SIZE][3];
    uint8_t  col_hist_count[MOTO_TOF_GRID_SIZE];
    uint8_t  col_hist_idx[MOTO_TOF_GRID_SIZE];
    uint32_t last_seq;
    uint32_t last_seq_ms;
    uint32_t last_step_ms;
    uint32_t lock_until_ms;
    int8_t   locked_dir;
    uint8_t  started;
    float    out_roll;
    float    out_pitch;
    tof_avoid_command_t last_cmd;
} tof_avoid_state_t;

static inline uint8_t tof_avoid_zone_index(uint8_t row, uint8_t col)
{
    const uint8_t r = TOF_AVOID_FLIP_ROW ? (uint8_t)(3u - row) : row;
    const uint8_t c = TOF_AVOID_FLIP_COL ? (uint8_t)(3u - col) : col;
    return TOF_AVOID_SWAP_XY ? (uint8_t)(c * 4u + r) : (uint8_t)(r * 4u + c);
}

static inline uint16_t tof_avoid_median3(uint16_t a, uint16_t b, uint16_t c)
{
    if (a > b) { uint16_t t = a; a = b; b = t; }
    if (b > c) { uint16_t t = b; b = c; c = t; }
    if (a > b) { uint16_t t = a; a = b; b = t; }
    return b;
}

static inline uint16_t tof_avoid_min_u16(uint16_t a, uint16_t b)
{
    return a < b ? a : b;
}

static inline float tof_avoid_clampf(float x, float lo, float hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static inline float tof_avoid_slew(float current, float target, float max_step)
{
    const float delta = target - current;
    if (delta > max_step) return current + max_step;
    if (delta < -max_step) return current - max_step;
    return target;
}

static inline const char *tof_avoid_phase_text(uint8_t phase)
{
    switch (phase)
    {
    case TOF_AVOID_CLEAR:      return "CLEAR";
    case TOF_AVOID_STEER:      return "STEER";
    case TOF_AVOID_BLOCKED:    return "BLOCKED";
    case TOF_AVOID_SUPPRESSED: return "SUPPRESS";
    default:                   return "TOF WAIT";
    }
}

static inline void tof_avoid_reset(tof_avoid_state_t *st, uint32_t now_ms)
{
    if (!st) return;
    memset(st, 0, sizeof(*st));
    st->last_step_ms = now_ms;
    st->started = 1u;
    for (unsigned c = 0u; c < MOTO_TOF_GRID_SIZE; ++c)
    {
        st->last_cmd.col_mm[c] = MOTO_TOF_INVALID_MM;
        for (unsigned k = 0u; k < 3u; ++k)
            st->col_hist[c][k] = MOTO_TOF_INVALID_MM;
    }
    st->last_cmd.front_mm = MOTO_TOF_INVALID_MM;
    st->last_cmd.left_mm = MOTO_TOF_INVALID_MM;
    st->last_cmd.right_mm = MOTO_TOF_INVALID_MM;
    st->last_cmd.phase = TOF_AVOID_OFF;
}

static inline tof_avoid_command_t tof_avoid_step(tof_avoid_state_t *st,
                                                 const tof_snapshot_t *snap,
                                                 uint32_t now_ms,
                                                 float base_pitch_deg,
                                                 uint8_t suppress)
{
    tof_avoid_command_t cmd;
    memset(&cmd, 0, sizeof(cmd));
    for (unsigned c = 0u; c < MOTO_TOF_GRID_SIZE; ++c)
        cmd.col_mm[c] = MOTO_TOF_INVALID_MM;
    cmd.front_mm = MOTO_TOF_INVALID_MM;
    cmd.left_mm = MOTO_TOF_INVALID_MM;
    cmd.right_mm = MOTO_TOF_INVALID_MM;
    cmd.sample_ms = now_ms;
    cmd.suppressed = (uint8_t)(suppress != 0u);

    if (!st || !snap)
        return cmd;

    if (!st->started)
        tof_avoid_reset(st, now_ms);

    const uint32_t dt_ms = (uint32_t)(now_ms - st->last_step_ms);
    st->last_step_ms = now_ms;
    const float dt_s = tof_avoid_clampf((float)dt_ms * 0.001f, 0.0f, 0.1f);

    const uint8_t new_frame = (uint8_t)(snap->initialized && snap->sample_seq != 0u &&
                                        snap->sample_seq != st->last_seq);
    if (new_frame)
    {
        st->last_seq = snap->sample_seq;
        st->last_seq_ms = now_ms;
    }

    const uint8_t seq_alive = (uint8_t)(snap->initialized && st->last_seq != 0u &&
                                        (uint32_t)(now_ms - st->last_seq_ms) <= TOF_AVOID_MAX_AGE_MS);
    const uint8_t fresh = (uint8_t)(snap->initialized &&
                                    ((snap->valid && snap->age_ms <= TOF_AVOID_MAX_AGE_MS) || seq_alive));
    cmd.fresh = fresh;

    /* Extract 4 logical columns from non-ground rows; median-3 updates on new sensor frames only. */
    if (fresh)
    {
        for (unsigned c = 0u; c < MOTO_TOF_GRID_SIZE; ++c)
        {
            if (new_frame)
            {
                uint16_t raw_col = MOTO_TOF_INVALID_MM;
                for (unsigned r = TOF_AVOID_ROW_MIN; r <= TOF_AVOID_ROW_MAX && r < MOTO_TOF_GRID_SIZE; ++r)
                {
                    const uint8_t idx = tof_avoid_zone_index((uint8_t)r, (uint8_t)c);
                    if (snap->zone_valid[idx] && snap->zone_mm[idx] > 0u &&
                        snap->zone_mm[idx] <= MOTO_TOF_MAX_MM && snap->zone_mm[idx] < raw_col)
                    {
                        raw_col = snap->zone_mm[idx];
                    }
                }
                const uint8_t hidx = st->col_hist_idx[c];
                st->col_hist[c][hidx] = raw_col;
                st->col_hist_idx[c] = (uint8_t)((hidx + 1u) % 3u);
                if (st->col_hist_count[c] < 3u)
                    st->col_hist_count[c]++;
            }

            if (st->col_hist_count[c] >= 3u)
                cmd.col_mm[c] = tof_avoid_median3(st->col_hist[c][0], st->col_hist[c][1], st->col_hist[c][2]);
            else if (st->col_hist_count[c] > 0u)
                cmd.col_mm[c] = st->col_hist[c][(st->col_hist_idx[c] + 2u) % 3u];
        }
    }
    else
    {
        for (unsigned c = 0u; c < MOTO_TOF_GRID_SIZE; ++c)
        {
            st->col_hist_count[c] = 0u;
            st->col_hist_idx[c] = 0u;
        }
    }

    cmd.front_mm = tof_avoid_min_u16(cmd.col_mm[1], cmd.col_mm[2]);
    cmd.left_mm  = tof_avoid_min_u16(cmd.col_mm[0], cmd.col_mm[1]);
    cmd.right_mm = tof_avoid_min_u16(cmd.col_mm[2], cmd.col_mm[3]);

    float target_roll = 0.0f;
    float target_pitch = 0.0f;
    cmd.pitch_scale = 0.0f;

    if (suppress)
    {
        st->locked_dir = 0;
        cmd.phase = TOF_AVOID_SUPPRESSED;
        cmd.pitch_scale = 1.0f;
        target_roll = 0.0f;
        target_pitch = base_pitch_deg;
        cmd.usable = fresh;
    }
    else if (!fresh)
    {
        st->locked_dir = 0;
        cmd.phase = TOF_AVOID_OFF;
        cmd.pitch_scale = 0.0f;
        target_roll = 0.0f;
        target_pitch = 0.0f;
        cmd.usable = 0u;
    }
    else
    {
        cmd.usable = 1u;
        const uint8_t side_close = (uint8_t)(cmd.left_mm < TOF_AVOID_STOP_MM ||
                                             cmd.right_mm < TOF_AVOID_STOP_MM);
        const uint8_t front_close = (uint8_t)(cmd.front_mm < TOF_AVOID_SLOW_MM);
        const uint8_t clear_to_unlock = (uint8_t)(
            cmd.front_mm >= TOF_AVOID_CLEAR_MM &&
            cmd.left_mm >= (uint16_t)(TOF_AVOID_STOP_MM + 100u) &&
            cmd.right_mm >= (uint16_t)(TOF_AVOID_STOP_MM + 100u));

        if (front_close || side_close)
        {
            if (st->locked_dir == 0)
            {
                int8_t dir = 1; /* Default right if completely symmetric */
                if (cmd.left_mm + TOF_AVOID_TIE_MM < cmd.right_mm)
                    dir = 1;  /* Obstacle closer on left -> slide right (+roll) */
                else if (cmd.right_mm + TOF_AVOID_TIE_MM < cmd.left_mm)
                    dir = -1; /* Obstacle closer on right -> slide left (-roll) */
                else if (cmd.col_mm[0] < cmd.col_mm[3])
                    dir = 1;
                else if (cmd.col_mm[3] < cmd.col_mm[0])
                    dir = -1;
                st->locked_dir = dir;
                st->lock_until_ms = now_ms + TOF_AVOID_LOCK_MIN_MS;
            }

            const uint16_t side_min = tof_avoid_min_u16(cmd.left_mm, cmd.right_mm);
            const uint16_t side_eff = (side_min <= (uint16_t)(MOTO_TOF_INVALID_MM - TOF_AVOID_SIDE_MARGIN_MM))
                                      ? (uint16_t)(side_min + TOF_AVOID_SIDE_MARGIN_MM)
                                      : MOTO_TOF_INVALID_MM;
            const uint16_t d_eff = tof_avoid_min_u16(cmd.front_mm, side_eff);
            const float span = (float)(TOF_AVOID_SLOW_MM - TOF_AVOID_STOP_MM);
            float alpha = (span > 1.0f) ? ((float)TOF_AVOID_SLOW_MM - (float)d_eff) / span : 1.0f;
            alpha = tof_avoid_clampf(alpha, 0.25f, 1.0f);

            target_roll = (float)st->locked_dir * TOF_AVOID_MAX_ROLL_DEG * alpha;

            if (cmd.front_mm <= TOF_AVOID_STOP_MM)
            {
                cmd.pitch_scale = 0.0f;
                cmd.phase = TOF_AVOID_BLOCKED;
            }
            else if (front_close)
            {
                const float frac = tof_avoid_clampf(((float)cmd.front_mm - (float)TOF_AVOID_STOP_MM) / span, 0.0f, 1.0f);
                cmd.pitch_scale = 0.25f + 0.75f * frac;
                cmd.phase = TOF_AVOID_STEER;
            }
            else
            {
                cmd.pitch_scale = 0.7f;
                cmd.phase = TOF_AVOID_STEER;
            }
            target_pitch = base_pitch_deg * cmd.pitch_scale;
        }
        else
        {
            if (st->locked_dir != 0 && (int32_t)(now_ms - st->lock_until_ms) >= 0 && clear_to_unlock)
                st->locked_dir = 0;

            if (st->locked_dir != 0)
            {
                /* Maintain gentle clearance steer while direction lock holds. */
                target_roll = (float)st->locked_dir * (TOF_AVOID_MAX_ROLL_DEG * 0.25f);
                cmd.pitch_scale = 0.75f;
                cmd.phase = TOF_AVOID_STEER;
            }
            else
            {
                target_roll = 0.0f;
                cmd.pitch_scale = 1.0f;
                cmd.phase = TOF_AVOID_CLEAR;
            }
            target_pitch = base_pitch_deg * cmd.pitch_scale;
        }
    }

    if (dt_s > 0.0f)
    {
        st->out_roll  = tof_avoid_slew(st->out_roll,  target_roll,  TOF_AVOID_ROLL_SLEW_DPS * dt_s);
        st->out_pitch = tof_avoid_slew(st->out_pitch, target_pitch, TOF_AVOID_PITCH_SLEW_DPS * dt_s);
    }

    cmd.roll_deg = tof_avoid_clampf(st->out_roll, -TOF_AVOID_MAX_ROLL_DEG, TOF_AVOID_MAX_ROLL_DEG);
    cmd.pitch_deg = st->out_pitch;
    cmd.steer_dir = st->locked_dir;
    st->last_cmd = cmd;
    return cmd;
}

#endif
