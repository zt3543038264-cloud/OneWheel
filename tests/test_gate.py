"""Exercise the V2.6 gate capture, solver and diagnostic display."""
from pathlib import Path
import shutil
import subprocess


ROOT = Path(__file__).resolve().parents[1]
GATE = ROOT / "code/Estimation/Gate"


def host_cc():
    for name in ("gcc", "clang", "zig"):
        compiler = shutil.which(name)
        if compiler:
            return [compiler, "cc"] if name == "zig" else [compiler]
    raise RuntimeError("Gate tests require GCC, Clang or Zig")


def test_gate_acquisition_and_bearing(tmp_path):
    vadc = tmp_path / "Vadc/Std/IfxVadc.h"
    vadc.parent.mkdir(parents=True)
    vadc.write_text("""
typedef union { unsigned U; struct { unsigned data:31; unsigned VF:1; } B; } Ifx_VADC_RES;
typedef struct { Ifx_VADC_RES result[4]; } mock_group;
extern struct mock_vadc { mock_group G[1]; } MODULE_VADC;
static inline Ifx_VADC_RES IfxVadc_getResult(mock_group *g, unsigned ch) {
    Ifx_VADC_RES r = g->result[ch];
    g->result[ch].B.VF = 0;
    return r;
}
""")
    (tmp_path / "zf_driver_adc.h").write_text("""
#pragma once
typedef enum {ADC0_CH0_A0, ADC0_CH1_A1, ADC0_CH2_A2, ADC0_CH3_A3} adc_channel_enum;
enum {ADC_12BIT = 2};
void adc_init(adc_channel_enum channel, int bits);
""")
    (tmp_path / "zf_common_headfile.h").write_text("""
#include <stdint.h>
#include "zf_driver_adc.h"
typedef uint8_t uint8;
typedef uint16_t uint16;
typedef uint32_t uint32;
static inline uint32 interrupt_global_disable(void) { return 0; }
static inline void interrupt_global_enable(uint32 state) { (void)state; }
""")
    main = tmp_path / "test.c"
    main.write_text(r"""
#include "gate.h"
#include "bearing_candidate.h"
#include "Vadc/Std/IfxVadc.h"
#include "zf_driver_adc.h"
#include <assert.h>
#include <math.h>

struct mock_vadc MODULE_VADC;
unsigned configured;
void adc_init(adc_channel_enum ch, int bits) {
    assert(bits == ADC_12BIT);
    configured |= 1u << ch;
}
static void feed(const double values[4], unsigned mask) {
    for (unsigned i = 0; i < 4; ++i) {
        assert(values[i] >= 0 && values[i] < 4096);
        MODULE_VADC.G[0].result[i].U = (unsigned)(values[i]+0.5);
        MODULE_VADC.G[0].result[i].B.VF = (mask >> i) & 1;
    }
}
static float pitch, roll, yaw;
static unsigned valid = 1;
static void advance(unsigned count) {
    for (unsigned i = 0; i < count; ++i) gate_capture_1ms(pitch, roll, yaw, valid);
    gate_poll();
}
static void sample(const double values[4], unsigned mask) {
    feed(values,mask);
    advance(1);
}
int main(void) {
    gate_observation_t out;
    double adc[4], zero[4] = {0}, spike[4] = {4000,4000,4000,4000};
    gate_init();
    assert(configured == 15 && !gate_get(&out));
    assert(gate_get_adc().fresh_mask == 0);
    adc[0]=134; adc[1]=869; adc[2]=2005; adc[3]=149;
    sample(adc, 7);
    assert(!gate_get(&out));
    gate_adc_snapshot_t channels = gate_get_adc();
    assert(channels.fresh_mask == 7 && channels.raw[0] == (unsigned)(adc[0]+0.5));
    feed(adc, 8);
    gate_poll(); /* foreground solves, the 1 ms ISR owns conversions */
    assert(gate_get_adc().fresh_mask == 7 && !gate_get(&out));
    advance(1);
    assert(gate_get(&out) && out.available && out.sample_seq == 1);
    assert(gate_get_adc().fresh_mask == 15);
    assert(fabs(out.bearing_deg - 38) < 1 && out.yaw_deg == 0);
    for (int i = 1; i <= 10; ++i) {
        sample(i == 10 ? spike : adc, 15);
        assert(gate_get(&out));
        assert(out.sample_seq == (i == 10 ? 11u : 1u));
    }
    assert(out.raw[0] == 4000 && fabs(out.filtered[0]-adc[0]) < 1);
    assert(out.available && fabs(out.bearing_deg - 38) < 1);
    advance(80);
    assert(gate_get(&out) && out.available && out.age_ms == 80);
    sample(adc, 7);
    assert(gate_get(&out) && !out.available && (out.flags & BC_STALE) && isnan(out.bearing_deg));
    advance(2);
    sample(adc, 8);
    assert(gate_get(&out) && out.sample_seq == 11); /* more than 2 ms between channels */
    assert(gate_get_adc().fresh_mask == 15); /* individually still useful */
    advance(78);
    assert(gate_get_adc().fresh_mask == 8);
    advance(3);
    assert(gate_get_adc().fresh_mask == 0);
    sample(zero, 15);
    assert(gate_get(&out) && !out.available && (out.flags & BC_NO_SIGNAL) && out.age_ms == 0);
    advance(10);
    pitch = 12; roll = -7; yaw = 36;
    adc[0]=136; adc[1]=729; adc[2]=745; adc[3]=1445;
    sample(adc, 15);
    assert(gate_get(&out) && out.available && fabs(out.bearing_deg + 24) < 1);
    assert(out.pitch_deg == pitch && out.roll_deg == roll && out.yaw_deg == yaw);
    assert(out.raw[2] == (unsigned)(adc[2]+0.5));
    advance(10);
    adc[0]=3550;
    sample(adc, 15);
    assert(gate_get(&out) && out.available && (out.flags & BC_SATURATED));
    advance(10);
    adc[1]=3550;
    sample(adc, 15);
    assert(gate_get(&out) && !out.available && (out.flags & BC_SATURATED));
    valid = 0;
    advance(10);
    sample(adc, 15);
    assert(gate_get(&out) && !out.available && isnan(out.bearing_deg));
    return 0;
}
""")
    exe = tmp_path / "gate.exe"
    includes = [tmp_path, ROOT / "code", GATE]
    subprocess.run([*host_cc(), "-std=c99", *["-I" + str(p) for p in includes],
                    str(main), *map(str, GATE.glob("*.c")), "-lm", "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True, timeout=10)


def test_gate_menu_snapshot_display(tmp_path):
    main = tmp_path / "menu_gate.c"
    main.write_text(r"""
#include <assert.h>
#include <stdio.h>
#include <math.h>
enum { RGB565_CYAN, RGB565_RED, RGB565_GRAY };
typedef unsigned uint32;
typedef struct { int initialized, valid, device_id, revision_id, filtered_mm, min_zone, zone_valid[16], zone_mm[16]; } tof_snapshot_t;
static void tof_get(tof_snapshot_t *t, uint32 now) { (void)t; (void)now; }
static void show_columns(int y,const char *a,int b,const char *c,int d) {
    (void)y; (void)a; (void)b; (void)c; (void)d;
}
#include <string.h>
#include "gate.h"
#include "bearing_candidate.h"
typedef uint16_t uint16;
enum { RGB565_WHITE, RGB565_GREEN, RGB565_YELLOW };
static gate_observation_t sample;
static gate_adc_snapshot_t channels;
static int seen;
static char screen[240][39];
int gate_get(gate_observation_t *out) { if (seen) *out=sample; return seen; }
gate_adc_snapshot_t gate_get_adc(void) { return channels; }
static void show_line(uint16 y,const char *s,uint16 color) {
    (void)color;
    assert(y+16 <= 240 && strlen(s) < sizeof(screen[y]));
    strcpy(screen[y],s);
}
#include "moto_gate_view.inc"
int main(void) {
    draw_gate();
    assert(strstr(screen[124],"0000  ADC WAIT") && strstr(screen[148],"B --"));
    channels.fresh_mask=7; channels.raw[0]=1234;
    draw_gate();
    assert(strstr(screen[40],"1234") && strstr(screen[124],"1110  ADC WAIT"));
    seen=1; sample.available=1; sample.bearing_deg=12.5f; sample.field_norm=.125f;
    channels.fresh_mask=15;
    for (int i=0;i<4;i++) { channels.raw[i]=4095-i; sample.filtered[i]=1000.5f+i; }
    draw_gate();
    assert(strstr(screen[124],"1111  VALID"));
    assert(strstr(screen[40],"4095") && strstr(screen[40],"1000.5"));
    assert(strstr(screen[148],"+12.5 deg") && strstr(screen[148],"0.125"));
    sample.flags=BC_SIGN_UNCERTAIN;
    draw_gate();
    assert(strstr(screen[124],"SIGN ?") && strstr(screen[148],"+12.5 deg"));
    sample.available=0; sample.flags=BC_STALE;
    draw_gate();
    assert(strstr(screen[124],"STALE") && strstr(screen[148],"B --"));
    assert(strstr(screen[40],"4095") && !strstr(screen[40],"1000.5"));
    channels.fresh_mask=0;
    draw_gate();
    assert(strstr(screen[124],"0000  ADC WAIT") && !strstr(screen[40],"4095"));
    return 0;
}
""")
    exe = tmp_path / "menu_gate.exe"
    subprocess.run([*host_cc(), "-std=c99", "-I" + str(GATE),
                    "-I" + str(ROOT / "code/Menu"), str(main), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True, timeout=10)


def test_gate_navigation_saturation_and_progress(tmp_path):
    main = tmp_path / "navigation.c"
    main.write_text(r"""
#include "gate_navigation.h"
#include <assert.h>

static gate_run_t run;
static gate_command_t tick(unsigned ms, float bearing, float field, unsigned flags, int counts)
{
    gate_observation_t g = {0};
    g.sample_ms = ms;
    g.field_norm = field;
    g.bearing_deg = bearing;
    g.flags = flags;
    g.available = isfinite(bearing);
    gate_command_t cmd = gate_command(&g);
    gate_step(&run, &cmd, ms, 0, 0, counts);
    return cmd;
}

int main(void)
{
    gate_start(&run, 0);
    gate_command_t cmd0 = tick(0, -20, 4, 0, 0);
    const float full = cmd0.roll;
    assert(full > 0.29f && full < 0.31f); /* conservative lateral: 0.03*(20-10) */
    assert(cmd0.pitch > 0.99f && cmd0.pitch < 1.01f); /* open forward: (45-20)/25 */
    assert(tick(2, -20, 6, BC_SATURATED, 0).roll == 0.5f * full);
    tick(10, NAN, 5, BC_FIELD_INCOHERENT, 0);
    assert(run.phase == NAV_APPROACH);
    assert(tick(20, 20, 6, BC_EXTRAPOLATED, 0).roll < 0);
    for (unsigned t=30; t<=200; t+=10) tick(t, 2, 6.5f, BC_EXTRAPOLATED, 0);
    assert(run.centered && run.phase == NAV_APPROACH);
    for (unsigned t=210; t<=1300; t+=10) {
        gate_command_t c = tick(t, NAN, 13.3f, BC_SATURATED, 0);
        assert(run.phase == (t < 250 ? NAV_APPROACH : NAV_CROSS));
        assert(c.pitch > 0 && c.roll == 0);
    }
    assert(run.near_seen);
    for (unsigned t=1310; t<=1600; t+=10) tick(t, NAN, 8, BC_SATURATED, -12);
    assert(run.phase == NAV_CROSS);
    tick(1610, NAN, 13.3f, BC_SATURATED, 10);
    for (unsigned t=1620; t<1760; t+=10) {
        tick(t, NAN, 9, BC_SATURATED, 12);
        assert(run.phase == NAV_CROSS);
    }
    tick(1760, NAN, 9, BC_SATURATED, 12);
    assert(run.phase == NAV_CROSS);
    for (unsigned t=1770; t<2010; t+=10) {
        tick(t, NAN, 9, BC_FIELD_INCOHERENT, 12);
        assert(run.phase == NAV_CROSS);
    }
    tick(2010, 0, 9, BC_EXTRAPOLATED, 12);
    assert(run.phase == NAV_PASSED);

    gate_start(&run, 2000);
    tick(2000, -25, 4, 0, 0);
    for (unsigned t=2010; t<=2220; t+=10) tick(t, NAN, 13.3f, BC_SATURATED, 20);
    assert(run.phase == NAV_HOLD);
    tick(2230, 0, 5, 0, 30);
    assert(run.phase == NAV_HOLD);

    gate_start(&run, 0);
    gate_command_t c = tick(0, 0, 4, 0, 0);
    c.roll = -0.1f;
    gate_step(&run, &c, 2, -4, -20, 0);
    assert(c.roll == -0.1f);
    c.roll = 0.1f;
    gate_step(&run, &c, 4, 4, 20, 0);
    assert(c.roll == 0.1f);
    gate_step(&run, &c, 81, 0, 0, 0);
    assert(run.phase == NAV_HOLD);

    gate_observation_t probe = {0};
    probe.field_norm = 4; probe.available = 1; probe.bearing_deg = 30;
    gate_command_t open = gate_command(&probe);
    assert(open.roll < -0.59f && open.roll > -0.61f); /* lateral capped at 0.6 */
    assert(open.pitch > 0.59f && open.pitch < 0.61f);
    probe.bearing_deg = 9;
    assert(gate_command(&probe).roll == 0); /* 10 deg lateral deadband */
    probe.bearing_deg = 50;
    assert(gate_command(&probe).pitch == 0);

    gate_start(&run, 3000);
    tick(3000, -20, 4, 0, 0);
    for (unsigned t=3010; t<=3200; t+=10) tick(t, 2, 6.5f, BC_EXTRAPOLATED, 0);
    assert(run.centered);
    for (unsigned t=3210; t<=3300; t+=10) tick(t, NAN, 13.3f, BC_SATURATED, 0);
    assert(run.phase == NAV_CROSS);
    for (unsigned t=3310; t<=3420; t+=10) tick(t, NAN, 13.3f, BC_SATURATED, 0);
    gate_command_t fast = tick(3450, NAN, 13.3f, BC_SATURATED, 60);
    assert(run.phase == NAV_CROSS && fast.pitch < 0); /* backward tilt brakes */
    return 0;
}
""")
    exe = tmp_path / "navigation.exe"
    subprocess.run([*host_cc(), "-std=c99", "-I" + str(GATE), str(main),
                    "-lm", "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True, timeout=10)
