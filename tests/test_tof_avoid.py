"""Exercise the VL53L8CX ToF avoidance state machine and orientation mapping."""
from pathlib import Path
import shutil
import subprocess


ROOT = Path(__file__).resolve().parents[1]


def host_cc():
    for name in ("gcc", "clang", "zig"):
        compiler = shutil.which(name)
        if compiler:
            return [compiler, "cc"] if name == "zig" else [compiler]
    for candidate in (
        Path(r"D:\Syslab 2026b\Tools\SyslabCC\mingw64\bin\gcc.exe"),
        Path(r"C:\mingw64\bin\gcc.exe"),
        Path(r"C:\msys64\ucrt64\bin\gcc.exe"),
        Path(r"C:\msys64\mingw64\bin\gcc.exe"),
        Path(r"C:\Program Files\LLVM\bin\clang.exe"),
    ):
        if candidate.exists():
            return [str(candidate)]
    raise RuntimeError("ToF tests require GCC, Clang or Zig")


def compile_and_run(tmp_path, source, extra_flags=()):
    (tmp_path / "zf_common_typedef.h").write_text(
        "#pragma once\n"
        "#include <stdint.h>\n"
        "typedef uint8_t uint8;\n"
        "typedef uint16_t uint16;\n"
        "typedef uint32_t uint32;\n"
        "typedef int16_t int16;\n"
        "typedef int32_t int32;\n"
    )
    main = tmp_path / "test_tof.c"
    main.write_text(source)
    exe = tmp_path / "test_tof.exe"
    includes = [tmp_path, ROOT / "code"]
    subprocess.run(
        [
            *host_cc(),
            "-std=c99",
            *extra_flags,
            *["-I" + str(p) for p in includes],
            str(main),
            "-lm",
            "-o",
            str(exe),
        ],
        check=True,
    )
    subprocess.run([str(exe)], check=True, timeout=10)


def test_tof_avoid_behavior_and_hysteresis(tmp_path):
    compile_and_run(
        tmp_path,
        r"""
#include "Estimation/TOF/tof_avoid.h"
#include <assert.h>
#include <math.h>

static tof_snapshot_t make_grid(uint16_t fill_mm, uint32_t seq) {
    tof_snapshot_t s;
    memset(&s, 0, sizeof(s));
    s.initialized = 1;
    s.valid = fill_mm <= MOTO_TOF_MAX_MM ? 1 : 0;
    s.sample_seq = seq;
    s.age_ms = 10;
    for (unsigned i = 0; i < 16; ++i) {
        s.zone_mm[i] = fill_mm;
        s.zone_valid[i] = fill_mm <= MOTO_TOF_MAX_MM ? 1 : 0;
    }
    return s;
}

int main(void) {
    tof_avoid_state_t st;
    tof_avoid_reset(&st, 0);
    uint32_t t = 0;
    uint32_t seq = 0;

    /* 1. Open space (> 1000 mm) + close ground in bottom row 3 must stay CLEAR. */
    for (int i = 0; i < 10; ++i) {
        t += 50;
        tof_snapshot_t s = make_grid(2000, ++seq);
        for (unsigned c = 0; c < 4; ++c) {
            s.zone_mm[3 * 4 + c] = 250; /* Ground in row 3 -> masked out */
        }
        tof_avoid_command_t cmd = tof_avoid_step(&st, &s, t, 0.6f, 0);
        assert(cmd.fresh && cmd.usable);
        assert(cmd.phase == TOF_AVOID_CLEAR);
        assert(fabsf(cmd.roll_deg) < 1e-4f);
        assert(cmd.pitch_scale == 1.0f);
    }
    assert(fabsf(st.last_cmd.pitch_deg - 0.6f) < 0.05f);

    /* 2. Obstacle on the LEFT (col 0,1 = 650 mm) -> slide RIGHT (+roll) & slow down. */
    for (int i = 0; i < 8; ++i) {
        t += 50;
        tof_snapshot_t s = make_grid(2000, ++seq);
        s.zone_mm[1 * 4 + 0] = 650;
        s.zone_mm[1 * 4 + 1] = 650;
        tof_avoid_command_t cmd = tof_avoid_step(&st, &s, t, 0.6f, 0);
        if (i >= 1) {
            assert(cmd.phase == TOF_AVOID_STEER);
            assert(cmd.steer_dir == 1);
            assert(cmd.roll_deg > 0.0f && cmd.roll_deg <= TOF_AVOID_MAX_ROLL_DEG + 1e-4f);
            assert(cmd.pitch_scale < 1.0f && cmd.pitch_scale > 0.2f);
        }
    }

    /* 3. Slew-rate check: sudden single-frame step cannot jump more than 4 dps * 0.05 s = 0.2 deg. */
    float prev_roll = st.last_cmd.roll_deg;
    t += 50;
    tof_snapshot_t s_clear = make_grid(2500, ++seq);
    tof_avoid_command_t cmd_slew = tof_avoid_step(&st, &s_clear, t, 0.6f, 0);
    assert(fabsf(cmd_slew.roll_deg - prev_roll) <= TOF_AVOID_ROLL_SLEW_DPS * 0.05f + 1e-3f);

    /* 4. Wait until clear & unlocked, then test RIGHT obstacle -> slide LEFT (-roll). */
    for (int i = 0; i < 20; ++i) {
        t += 50;
        tof_snapshot_t s = make_grid(2500, ++seq);
        tof_avoid_step(&st, &s, t, 0.6f, 0);
    }
    assert(st.last_cmd.phase == TOF_AVOID_CLEAR && st.last_cmd.steer_dir == 0);

    for (int i = 0; i < 8; ++i) {
        t += 50;
        tof_snapshot_t s = make_grid(2000, ++seq);
        s.zone_mm[1 * 4 + 2] = 600;
        s.zone_mm[1 * 4 + 3] = 600;
        tof_avoid_command_t cmd = tof_avoid_step(&st, &s, t, 0.6f, 0);
        if (i >= 1) {
            assert(cmd.steer_dir == -1);
            assert(cmd.roll_deg < 0.0f);
        }
    }

    /* 5. Direction lock hysteresis: while locked LEFT (-1), noisy flip to left side must NOT oscillate. */
    for (int i = 0; i < 4; ++i) {
        t += 50;
        tof_snapshot_t s = make_grid(2000, ++seq);
        s.zone_mm[1 * 4 + 1] = 580; /* slightly closer on left during lock */
        s.zone_mm[1 * 4 + 2] = 620;
        tof_avoid_command_t cmd = tof_avoid_step(&st, &s, t, 0.6f, 0);
        assert(cmd.steer_dir == -1);
    }

    /* 6. Blocked (< 400 mm in front) -> pitch_scale = 0, phase = BLOCKED. */
    for (int i = 0; i < 6; ++i) {
        t += 50;
        tof_snapshot_t s = make_grid(2000, ++seq);
        s.zone_mm[1 * 4 + 1] = 320;
        s.zone_mm[1 * 4 + 2] = 320;
        tof_avoid_command_t cmd = tof_avoid_step(&st, &s, t, 0.6f, 0);
        if (i >= 1) {
            assert(cmd.phase == TOF_AVOID_BLOCKED);
            assert(cmd.pitch_scale == 0.0f);
        }
    }
    assert(st.last_cmd.pitch_deg < 0.05f);

    /* 7. Suppress flag overrides avoidance for future gate-crossing integration. */
    for (int i = 0; i < 10; ++i) {
        t += 50;
        tof_snapshot_t s = make_grid(300, ++seq);
        tof_avoid_command_t cmd = tof_avoid_step(&st, &s, t, 0.6f, 1);
        assert(cmd.phase == TOF_AVOID_SUPPRESSED);
        assert(cmd.pitch_scale == 1.0f);
    }
    assert(fabsf(st.last_cmd.roll_deg) < 0.05f);

    /* 8. Sensor alive in >4m open room (valid=0, seq advancing) stays CLEAR after lock expires. */
    for (int i = 0; i < 16; ++i) {
        t += 50;
        tof_snapshot_t s = make_grid(MOTO_TOF_INVALID_MM, ++seq);
        tof_avoid_command_t cmd = tof_avoid_step(&st, &s, t, 0.6f, 0);
        assert(cmd.fresh);
        if (i >= 14) {
            assert(cmd.phase == TOF_AVOID_CLEAR);
        }
    }

    /* 9. Sensor freeze/disconnect (> 300 ms without seq advance) -> TOF_AVOID_OFF & decay to 0. */
    tof_snapshot_t stale = make_grid(MOTO_TOF_INVALID_MM, seq);
    stale.age_ms = 500;
    for (int i = 0; i < 10; ++i) {
        t += 50;
        tof_avoid_command_t cmd = tof_avoid_step(&st, &stale, t, 0.6f, 0);
        if (i >= 6) {
            assert(!cmd.fresh && cmd.phase == TOF_AVOID_OFF);
        }
    }
    assert(fabsf(st.last_cmd.roll_deg) < 0.05f && fabsf(st.last_cmd.pitch_deg) < 0.05f);
    return 0;
}
""",
    )


def test_tof_avoid_orientation_macros(tmp_path):
    compile_and_run(
        tmp_path,
        r"""
#include "Estimation/TOF/tof_avoid.h"
#include <assert.h>

int main(void) {
    /* With FLIP_COL=1 and FLIP_ROW=1, logical (0,0) maps to raw (3,3) = index 15. */
    assert(tof_avoid_zone_index(0, 0) == 15);
    assert(tof_avoid_zone_index(3, 3) == 0);
    assert(tof_avoid_zone_index(1, 0) == 11);
    return 0;
}
""",
        extra_flags=("-DTOF_AVOID_FLIP_ROW=1", "-DTOF_AVOID_FLIP_COL=1"),
    )
