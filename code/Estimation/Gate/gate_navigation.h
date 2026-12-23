#ifndef GATE_NAVIGATION_H
#define GATE_NAVIGATION_H

#include "gate.h"
#include "bearing_candidate.h"
#include <math.h>

#define GATE_NAV_DURATION_MS 12000u
#define GATE_NAV_MAX_AGE_MS 80u

typedef struct {
    uint32_t sample_ms;
    float roll, pitch;
    float field;
    uint8_t usable, aligned, fresh, saturated, at_edge, recovered;
} gate_command_t;

/* The envelope is ambiguous by 180 degrees. Start with the gate in front.
 * Once centered near the gate, the ADC envelope remains useful even
 * when clipping makes the bearing unreliable. */
static inline gate_command_t gate_command(const gate_observation_t *g)
{
    gate_command_t cmd = {0};
    cmd.sample_ms = g->sample_ms;
    cmd.field = g->field_norm;
    cmd.saturated = (g->flags & BC_SATURATED) != 0;
    cmd.at_edge = cmd.saturated || cmd.field >= 10.0f;
    cmd.recovered = !cmd.saturated;
    for (unsigned i = 0; i < 4u; ++i)
    {
        if (g->filtered[i] >= 3300.0f) cmd.at_edge = 1;
        if (g->filtered[i] >= 3350.0f) cmd.recovered = 0;
    }
    cmd.fresh = g->age_ms <= GATE_NAV_MAX_AGE_MS && isfinite(g->yaw_deg) &&
                fabsf(g->pitch_deg) <= 12.0f && fabsf(g->roll_deg) <= 10.0f &&
                isfinite(cmd.field) &&
                !(g->flags & (BC_STALE | BC_INPUT_BAD));
    const float offset = fabsf(g->bearing_deg);
    if (!cmd.fresh || !g->available || (g->flags & ~(uint32_t)(BC_EXTRAPOLATED | BC_SATURATED)) ||
        !(offset <= 55.0f) || cmd.field < 2.0f)
        return cmd;

    /* Lateral stays gentle: wider deadband and lower gain/cap so centering
     * does not excite roll/yaw. Match remote A/D: left is positive roll,
     * right is negative. */
    const float lateral = fminf(0.6f, 0.03f * fmaxf(0.0f, offset - 10.0f));
    cmd.roll = g->bearing_deg > 0 ? -lateral : lateral;
    /* Longitudinal is more open: start driving forward from farther off-axis
     * and allow larger tilt authority. */
    cmd.pitch = fminf(1.5f, fmaxf(0.0f, (45.0f - offset) / 25.0f));
    if (cmd.saturated)
    {
        cmd.roll *= 0.5f;
        cmd.pitch *= 0.5f;
    }
    cmd.aligned = offset <= 8.0f;
    cmd.usable = 1;
    return cmd;
}

enum { NAV_APPROACH, NAV_CROSS, NAV_HOLD, NAV_PASSED };
/* Encoder units are the sum of signed left/right counts (twice the mean).
 * A minimum net displacement rejects rocking while the RF envelope clips. */
#define GATE_NEAR_FIELD 12.5f
#define GATE_MIN_PROGRESS 8
#define GATE_CROSS_MS 6000u
#define GATE_BAD_MS 200u

typedef struct {
    uint32_t start_ms, last_good_ms, last_off_center_ms, cross_ms;
    uint32_t last_high_ms, last_below_peak_ms, last_signal_ms, last_clear_ms;
    float peak, previous_roll, previous_pitch;
    int32_t near_origin, progress, speed_origin;
    uint32_t speed_ms;
    float forward_cps;
    uint8_t phase, centered, near_seen;
    const char *hold_reason;
} gate_run_t;

static inline void gate_start(gate_run_t *run, uint32_t now)
{
    const gate_run_t initial = {0};
    *run = initial;
    run->start_ms = run->last_good_ms = run->last_off_center_ms = run->last_clear_ms = now;
}

static inline void gate_cross_step(gate_run_t *run, gate_command_t *cmd,
                                   uint32_t now, int32_t forward)
{
    cmd->roll = 0;
    /* More open longitudinal authority while crossing: regulate against
     * 200 counts/s and allow backward tilt to brake when overspeeding. */
    const uint32_t elapsed = now - run->speed_ms;
    if (elapsed >= 100u)
    {
        run->forward_cps = 500.0f * (forward - run->speed_origin) / elapsed;
        run->speed_origin = forward;
        run->speed_ms = now;
    }
    cmd->pitch = fminf(1.5f, fmaxf(-0.6f, (200.0f - run->forward_cps) * 0.01f));
    if (cmd->field >= 1.0f) run->last_signal_ms = now;
    if (now - run->last_signal_ms >= GATE_BAD_MS || now - run->cross_ms >= GATE_CROSS_MS)
    {
        run->phase = NAV_HOLD;
        run->hold_reason = now - run->last_signal_ms >= GATE_BAD_MS ? "HOLD SIGNAL" : "HOLD CROSS";
        return;
    }

    /* F ~13.3 already occurs 30 cm BEFORE the gate. A plateau alone
     * cannot distinguish arrival from passage. Require motion and a fall. */
    if (!run->near_seen)
    {
        if (cmd->field < GATE_NEAR_FIELD) run->last_below_peak_ms = now;
        if (now - run->last_below_peak_ms < 80u) return;
        run->near_seen = 1;
        run->near_origin = forward;
        run->last_high_ms = now;
    }
    run->progress = forward - run->near_origin;
    run->peak = fmaxf(run->peak, cmd->field);
    if (!cmd->recovered || cmd->field > 0.75f * run->peak || cmd->field < 1.0f ||
        run->progress < GATE_MIN_PROGRESS)
        run->last_high_ms = now;
    if (now - run->last_high_ms >= 250u) run->phase = NAV_PASSED;
}

static inline void gate_step(gate_run_t *run, gate_command_t *cmd, uint32_t now,
                             float drift, float yaw_rate, int32_t forward)
{
    if (run->phase >= NAV_HOLD) return;
    if (!cmd->fresh || now - cmd->sample_ms > GATE_NAV_MAX_AGE_MS ||
        now - run->start_ms >= GATE_NAV_DURATION_MS ||
        !(fabsf(drift) <= 15.0f) || !isfinite(yaw_rate))
    {
        run->phase = NAV_HOLD;
        if (now - cmd->sample_ms > GATE_NAV_MAX_AGE_MS) run->hold_reason = "HOLD STALE";
        else if (!cmd->fresh) run->hold_reason = "HOLD POSE";
        else if (now - run->start_ms >= GATE_NAV_DURATION_MS) run->hold_reason = "HOLD TIME";
        else run->hold_reason = "HOLD YAW";
        return;
    }
    if (run->phase == NAV_APPROACH)
    {
        /* Keep correcting up to clipping. The last centered direction is
         * more reliable than a distorted bearing at the edge of the ADC. */
        if (!cmd->at_edge) run->last_clear_ms = now;
        if (cmd->usable && !(run->centered && cmd->at_edge))
        {
            run->last_good_ms = now;
            run->previous_roll = cmd->roll;
            run->previous_pitch = cmd->pitch;
            if (!cmd->aligned || fabsf(drift) > 5.0f)
            {
                run->last_off_center_ms = now;
                run->centered = 0;
            }
            else if (now - run->last_off_center_ms >= 150u) run->centered = 1;
        }
        else
        {
            const uint32_t gap = now - run->last_good_ms;
            if (gap >= GATE_BAD_MS)
            {
                run->phase = NAV_HOLD;
                run->hold_reason = cmd->saturated ? "HOLD CLIP" : "HOLD ANGLE";
                return;
            }
            /* Coast through a brief fit failure. Never steer from clipped ADC. */
            const float decay = 1.0f - (float)gap / GATE_BAD_MS;
            cmd->roll = cmd->saturated ? 0.0f : run->previous_roll * decay;
            cmd->pitch = run->previous_pitch * decay;
            if (!run->centered) run->last_off_center_ms = now;
        }
        if (run->centered && fabsf(drift) <= 5.0f && cmd->at_edge &&
            now - run->last_clear_ms >= 50u && (cmd->usable || cmd->saturated))
        {
            run->phase = NAV_CROSS;
            run->speed_origin = forward;
            run->speed_ms = now;
            run->cross_ms = run->last_below_peak_ms = run->last_signal_ms = now;
        }
    }
    if (run->phase == NAV_CROSS) gate_cross_step(run, cmd, now, forward);
}
#endif
