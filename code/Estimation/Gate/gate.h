#ifndef QCAR_GATE_H
#define QCAR_GATE_H

#include <stdint.h>

/* Frozen observation in physical order (up, front, rear left, rear right).
 * available describes a fresh mathematical estimate, not a motion command. */
typedef struct {
    uint32_t sample_seq, sample_ms, age_ms, flags;
    uint16_t raw[4];
    float filtered[4];
    float pitch_deg, roll_deg, yaw_deg; /* converted to the solver convention */
    float bearing_deg, field_norm;
    uint8_t available;
} gate_observation_t;

typedef struct {
    uint16_t raw[4];
    uint8_t fresh_mask; /* bit i: ANi returned a valid result within 80 ms */
} gate_adc_snapshot_t;

/* Sampling and filtering run in the PIT ISR. The solver and readout run in foreground. */
void gate_init(void);
void gate_capture_1ms(float pitch, float roll, float yaw, uint8_t valid);
uint32_t gate_uptime_ms(void);
void gate_poll(void);
gate_adc_snapshot_t gate_get_adc(void);
int gate_get(gate_observation_t *out);

#endif
