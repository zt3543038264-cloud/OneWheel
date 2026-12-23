static void draw_gate(void)
{
    static const char *const input[] = {"UP    A0", "FWD   A1", "-120  A2", "+120  A3"};
    const gate_adc_snapshot_t adc = gate_get_adc();
    gate_observation_t obs = {0};
    char line[35], raw[6], filt[10];
    const int saw_frame = gate_get(&obs);
    const int fresh = saw_frame && !(obs.flags & BC_STALE) && adc.fresh_mask == 15u;

    for (unsigned i = 0; i < 4; ++i)
    {
        if (adc.fresh_mask & (1u << i))
            (void)snprintf(raw, sizeof(raw), "%4u", (unsigned)adc.raw[i]);
        else
            (void)snprintf(raw, sizeof(raw), "  --");
        if (fresh)
            (void)snprintf(filt, sizeof(filt), "%6.1f", (double)obs.filtered[i]);
        else
            (void)snprintf(filt, sizeof(filt), "    --");
        (void)snprintf(line, sizeof(line), "%s   %s   %s", input[i], raw, filt);
        show_line((uint16)(40u + i * 19u), line, RGB565_WHITE);
    }

    const char *status = "WAIT";
    if (adc.fresh_mask != 15u) status = "ADC WAIT";
    else if (obs.flags & BC_STALE) status = "STALE";
    else if (fresh && !isfinite(obs.yaw_deg)) status = "IMU WAIT";
    else if (obs.flags & BC_NO_SIGNAL) status = "NO SIGNAL";
    else if (fresh && (obs.flags & BC_SATURATED)) status = obs.available ? "3 COILS" : "SATURATED";
    else if (fresh && (obs.flags & BC_FIELD_INCOHERENT)) status = "POOR FIT";
    else if (fresh && !obs.available) status = "INVALID";
    else if (fresh && (obs.flags & BC_EXTRAPOLATED)) status = "OUT RANGE";
    else if (fresh && (obs.flags & BC_SIGN_UNCERTAIN)) status = "SIGN ?";
    else if (fresh && (obs.flags & BC_WEAK)) status = "WEAK";
    else if (fresh && obs.available) status = "VALID";
    (void)snprintf(line, sizeof(line), "ADC %u%u%u%u  %s", (unsigned)(adc.fresh_mask & 1u),
        (unsigned)(adc.fresh_mask >> 1) & 1u, (unsigned)(adc.fresh_mask >> 2) & 1u,
        (unsigned)(adc.fresh_mask >> 3) & 1u, status);
    show_line(124, line, fresh && obs.available ? RGB565_GREEN : RGB565_YELLOW);

    if (fresh && obs.available)
        (void)snprintf(line, sizeof(line), "B %+6.1f deg  F %.3g",
                       (double)obs.bearing_deg, (double)obs.field_norm);
    else
        (void)snprintf(line, sizeof(line), "B --   F --");
    show_line(148, line, RGB565_WHITE);
}

static void draw_tof(uint32 now)
{
    tof_snapshot_t t;
    char line[35], cell[8];
    tof_get(&t, now);

    show_columns(172, "VL53L8CX 4x4", RGB565_CYAN,
                 !t.initialized ? "INIT FAIL" : t.valid ? "OK" : "WAIT",
                 !t.initialized ? RGB565_RED : t.valid ? RGB565_GREEN : RGB565_YELLOW);
    if (!t.initialized)
    {
        (void)snprintf(line, sizeof(line), "ID 0x%02X REV 0x%02X",
                       (unsigned)t.device_id, (unsigned)t.revision_id);
        show_line(192, line, RGB565_GRAY);
        show_line(210, "Check I2C & LPn wiring", RGB565_YELLOW);
        show_line(228, "", RGB565_WHITE);
        show_line(244, "", RGB565_WHITE);
    }
    else
    {
        for (unsigned r = 0u; r < 4u; ++r)
        {
            unsigned pos = 0u;
            for (unsigned c = 0u; c < 4u; ++c)
            {
                const unsigned idx = r * 4u + c;
                if (t.zone_valid[idx])
                    (void)snprintf(cell, sizeof(cell), "%4u ", (unsigned)t.zone_mm[idx]);
                else
                    (void)snprintf(cell, sizeof(cell), "  -- ");
                for (unsigned k = 0u; cell[k] && pos < 29u; ++k)
                    line[pos++] = cell[k];
            }
            line[pos] = 0;
            show_line((uint16)(190u + r * 16u), line, RGB565_WHITE);
        }
    }
    if (t.valid)
        (void)snprintf(line, sizeof(line), "Min %umm Z%u  P33.4/5 L20.10",
                       (unsigned)t.filtered_mm, (unsigned)t.min_zone);
    else
        (void)snprintf(line, sizeof(line), "SCL P33.4 SDA P33.5 LPn 20.10");
    show_line(256, line, RGB565_GRAY);
}

