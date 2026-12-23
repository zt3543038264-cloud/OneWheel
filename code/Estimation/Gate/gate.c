#include "zf_common_headfile.h"
#include "moto_board.h"
#include "gate.h"
#include "bearing_candidate.h"
#include "syh_filter.h"
#include "Vadc/Std/IfxVadc.h"
#include <math.h>

#define GATE_ADC_ALL_CHANNELS 0x0fu
#define GATE_ADC_JOIN_MS 2u
#define GATE_FILTER_GAP_MS 4u
#define GATE_SOLVE_INTERVAL_MS 10u
#define GATE_MAX_AGE_MS 80u

/* P7 has one conditioned channel per coil in physical ADC order. */
static const adc_channel_enum channels[4] = {
    MOTO_GATE_UP_ADC, MOTO_GATE_FRONT_ADC, MOTO_GATE_MINUS_ADC, MOTO_GATE_PLUS_ADC
};

static volatile uint32_t uptime_ms;
static uint32_t adc_ms[4];
static uint16_t adc_raw[4];
static uint8_t adc_seen, adc_pending;
static SyhFilter filter;

typedef struct {
    uint32_t seq, ms;
    uint16_t raw[4];
    float filtered[4];
    float pitch, roll, yaw;
    uint8_t ready, pose_valid;
} gate_sample_t;

static gate_sample_t latest;
static uint8_t tracking;
static gate_observation_t frame;
static uint8_t have_frame;

void gate_init(void)
{
    for (unsigned i = 0; i < 4u; ++i) adc_init(channels[i], ADC_12BIT);
    SyhFilter_Reset(&filter);
}

uint32_t gate_uptime_ms(void)
{
    return uptime_ms;
}

void gate_capture_1ms(float pitch, float roll, float yaw, uint8_t valid)
{
    const uint32_t now = ++uptime_ms;
    for (unsigned i = 0; i < 4u; ++i)
    {
        const uint8_t bit = (uint8_t)(1u << i);
        const Ifx_VADC_RES result = IfxVadc_getResult(&MODULE_VADC.G[0], channels[i]);
        if (now - adc_ms[i] > GATE_ADC_JOIN_MS) adc_pending &= (uint8_t)~bit;
        if (result.B.VF)
        {
            adc_raw[i] = (uint16_t)(result.U & 0xfffu);
            adc_ms[i] = now;
            adc_seen |= bit;
            adc_pending |= bit;
        }
    }
    if (adc_pending == GATE_ADC_ALL_CHANNELS)
    {
        float input[4];
        adc_pending = 0;
        if (now - latest.ms > GATE_FILTER_GAP_MS) SyhFilter_Reset(&filter);
        for (unsigned i = 0; i < 4u; ++i)
        {
            latest.raw[i] = adc_raw[i];
            input[i] = (float)adc_raw[i];
        }
        SyhFilter_Push(&filter, input, latest.filtered);
        latest.pitch = pitch;
        latest.roll = roll;
        latest.yaw = yaw;
        latest.pose_valid = valid;
        latest.ms = now;
        ++latest.seq;
        latest.ready = 1;
    }
}

/* 2026-12-17 upright turn, physical A0..A3 order. The envelope loses
 * polarity, so regress cos(2*bearing), sin(2*bearing) on normalized levels.
 * The resulting angle is a horizontal projection, modulo 180 degrees. */
static void gate_solve(const gate_sample_t *sample)
{
    static const float floor_adc[4] = {100, 105, 105, 105};
    static const float cosine[4] = {-2.126445f, 6.021804f, -1.292437f, -0.514322f};
    static const float sine[4] = {-0.088041f, -1.936829f, 1.447070f, -1.026016f};
    const float rad = 0.01745329252f;
    const uint32_t dt = sample->ms - frame.sample_ms;
    const float previous = frame.bearing_deg;
    const float dy = sample->yaw - frame.yaw_deg;
    const int resume = tracking && dt > 0u && dt <= 50u && fabsf(dy) <= 0.72f * dt + 1.0f;
    /* Leave-one-coil-out fits on the same upright sweep. Row index is the
     * clipped physical ADC. A clipped channel contributes zero weight. */
    static const float partial_c[4][4] = {
        {0, 6.61327f, -1.49014f, -0.72755f},
        {-10.08144f, 0, 0.44528f, 0.82082f},
        {-5.40870f, 0.84244f, 0, 0.40210f},
        {-1.25f, 1.44022f, -0.22427f, 0}
    };
    static const float partial_s[4][4] = {
        {0, -1.87863f, 1.37019f, -0.93874f},
        {2.26963f, 0, 0.73304f, -1.33913f},
        {2.90288f, 0.82403f, 0, -1.26857f},
        {-0.96359f, -1.49554f, 0.88417f, 0}
    };
    unsigned clipped = 0, missing = 0;
    float weights[4];
    float c = 0, s = 0, total = 0, signal = 0;
    tracking = 0;
    frame.available = 0;
    frame.bearing_deg = NAN;
    frame.flags = 0;
    for (unsigned i = 0; i < 4u; ++i)
    {
        const float v = fmaxf(0, sample->filtered[i] - floor_adc[i]);
        signal += v;
        weights[i] = v * sqrtf(v);
        if (sample->filtered[i] >= 3500.0f)
        {
            missing = i;
            ++clipped;
            weights[i] = 0;
        }
    }
    if (clipped) frame.flags |= BC_SATURATED;
    frame.field_norm = signal / 1000.0f;
    if (signal < 100.0f) frame.flags |= BC_NO_SIGNAL;
    if (!isfinite(frame.pitch_deg) || !isfinite(frame.roll_deg) || !isfinite(frame.yaw_deg))
        frame.flags |= BC_INPUT_BAD;
    if ((frame.flags & (BC_NO_SIGNAL | BC_INPUT_BAD)) || clipped > 1) return;
    if (clipped && !resume) return;
    for (unsigned i = 0; i < 4u; ++i)
    {
        total += weights[i];
        c += weights[i] * (clipped ? partial_c[missing][i] : cosine[i]);
        s += weights[i] * (clipped ? partial_s[missing][i] : sine[i]);
    }
    if (total < 1000.0f) return;

    if (signal < 2000 || signal > 5400 || fabsf(frame.pitch_deg) > 12 || fabsf(frame.roll_deg) > 10)
        frame.flags |= BC_EXTRAPOLATED;
    const float coherence = sqrtf(c*c + s*s) / total;
    if (coherence < 0.3f || coherence > 1.6f)
    {
        frame.flags |= BC_FIELD_INCOHERENT;
        return;
    }

    /* Recover level azimuth assuming locally horizontal field. */
    const float beta = 0.5f * atan2f(s, c);
    const float pitch = frame.pitch_deg * rad;
    const float roll = frame.roll_deg * rad;
    const float right = sinf(beta) * cosf(pitch) - cosf(beta) * sinf(pitch) * sinf(roll);
    const float forward = cosf(beta) * cosf(roll);
    float angle = atan2f(right, forward) / rad;
    if (resume)
    {
        /* A counterclockwise turn increases both IMU yaw and right-positive bearing. */
        const float predicted = previous + dy;
        const float error = remainderf(angle - predicted, 180.0f);
        if (clipped && fabsf(error) > 25.0f) return;
        const float time_constant = clipped ? 160.0f : 40.0f;
        angle = predicted + error * dt / (time_constant + dt);
    }
    frame.bearing_deg = remainderf(angle, 180.0f);
    frame.available = 1;
    tracking = 1;
}

void gate_poll(void)
{
    if (have_frame && gate_uptime_ms() - frame.sample_ms < GATE_SOLVE_INTERVAL_MS) return;

    const uint32 irq = interrupt_global_disable();
    const gate_sample_t sample = latest;
    interrupt_global_enable(irq);
    if (!sample.ready || (have_frame && sample.seq == frame.sample_seq) ||
        gate_uptime_ms() - sample.ms > GATE_MAX_AGE_MS) return;

    for (unsigned i = 0; i < 4u; ++i)
    {
        frame.raw[i] = sample.raw[i];
        frame.filtered[i] = sample.filtered[i];
    }
    const int valid = sample.pose_valid && isfinite(sample.pitch) &&
                      isfinite(sample.roll) && isfinite(sample.yaw);
    frame.pitch_deg = valid ? sample.pitch : NAN;
    frame.roll_deg = valid ? sample.roll : NAN;
    frame.yaw_deg = valid ? sample.yaw : NAN;
    gate_solve(&sample);
    frame.sample_seq = sample.seq;
    frame.sample_ms = sample.ms;
    have_frame = 1;
}

gate_adc_snapshot_t gate_get_adc(void)
{
    gate_adc_snapshot_t snapshot = {{0}, 0};
    const uint32 irq = interrupt_global_disable();
    const uint32_t now = uptime_ms;
    for (unsigned i = 0; i < 4u; ++i)
    {
        const uint8_t bit = (uint8_t)(1u << i);
        if ((adc_seen & bit) && now - adc_ms[i] <= GATE_MAX_AGE_MS)
        {
            snapshot.raw[i] = adc_raw[i];
            snapshot.fresh_mask |= bit;
        }
    }
    interrupt_global_enable(irq);
    return snapshot;
}

int gate_get(gate_observation_t *out)
{
    if (!have_frame || !out) return 0;
    *out = frame;
    out->age_ms = gate_uptime_ms() - frame.sample_ms;
    if (out->age_ms > GATE_MAX_AGE_MS)
    {
        out->flags |= BC_STALE;
        out->available = 0;
        out->bearing_deg = NAN;
    }
    return 1;
}
