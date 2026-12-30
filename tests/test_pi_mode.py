"""Verify Mode 2 (PI Mode) 4-loop cascade, 5 ms motor velocity PI, Mode 0/1 isolation, and menu capacity."""
from pathlib import Path
import re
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
    raise RuntimeError("PI mode tests require GCC, Clang or Zig")


def compile_and_run(tmp_path, source):
    (tmp_path / "zf_common_typedef.h").write_text(
        "#pragma once\n"
        "#include <stdint.h>\n"
        "typedef uint8_t uint8;\n"
        "typedef uint16_t uint16;\n"
        "typedef uint32_t uint32;\n"
        "typedef int16_t int16;\n"
        "typedef int32_t int32;\n"
    )
    main = tmp_path / "test_pi.c"
    main.write_text(source)
    exe = tmp_path / "test_pi.exe"
    includes = [tmp_path, ROOT / "code"]
    subprocess.run(
        [
            *host_cc(),
            "-std=c99",
            *["-I" + str(p) for p in includes],
            str(main),
            str(ROOT / "code/PID.c"),
            "-lm",
            "-o",
            str(exe),
        ],
        check=True,
    )
    subprocess.run([str(exe)], check=True, timeout=10)


def test_pi_mode_motor_loop_and_modes_isolation(tmp_path):
    compile_and_run(
        tmp_path,
        r"""
#include "PID.h"
#include "moto_board.h"
#include "moto_params.h"
#include <assert.h>
#include <math.h>

float moto_parameter[MP_COUNT];

static void load_defaults(void) {
    moto_parameter[MP_ROLL_ZERO] = 0.0f;
    moto_parameter[MP_PITCH_ZERO] = 0.0f;
    moto_parameter[MP_ANGLE_KP] = MOTO_ANGLE_KP;
    moto_parameter[MP_ANGLE_KD] = MOTO_ANGLE_KD;
    moto_parameter[MP_ANGLE_KI] = MOTO_ANGLE_KI;
    moto_parameter[MP_ANGLE_KP_OUTER] = MOTO_ANGLE_KP_OUTER;
    moto_parameter[MP_ANGLE_BREAK] = MOTO_ANGLE_BREAK_DEG;
    moto_parameter[MP_RATE_KP] = MOTO_RATE_KP;
    moto_parameter[MP_RATE_KI] = MOTO_RATE_KI;
    moto_parameter[MP_RATE_KD] = MOTO_RATE_KD;
    moto_parameter[MP_PWM_LIMIT] = MOTO_RATE_PWM_LIMIT;
    moto_parameter[MP_P_RATE_KP] = MOTO_P_RATE_KP;
    moto_parameter[MP_P_RATE_KI] = MOTO_P_RATE_KI;
    moto_parameter[MP_P_RATE_KD] = MOTO_P_RATE_KD;
    moto_parameter[MP_P_PWM_LIMIT] = MOTO_P_PWM_LIMIT;
    moto_parameter[MP_P_ANGLE_KP] = MOTO_P_ANGLE_KP;
    moto_parameter[MP_P_ANGLE_KD] = MOTO_P_ANGLE_KD;
    moto_parameter[MP_P_ANGLE_KI] = MOTO_P_ANGLE_KI;
    moto_parameter[MP_P_DIR] = 0.0f;
    moto_parameter[MP_R_VEL_KP] = 0.0f;
    moto_parameter[MP_R_VEL_KI] = 0.0f;
    moto_parameter[MP_P_VEL_KP] = 0.0f;
    moto_parameter[MP_P_VEL_KI] = 0.0f;
    moto_parameter[MP_CTRL_MODE] = 0.0f;
    moto_parameter[MP_R_LQI_K1] = MOTO_R_LQI_K1;
    moto_parameter[MP_R_LQI_K2] = MOTO_R_LQI_K2;
    moto_parameter[MP_R_LQI_K3] = MOTO_R_LQI_K3;
    moto_parameter[MP_R_LQI_K4] = MOTO_R_LQI_K4;
    moto_parameter[MP_P_LQI_K1] = MOTO_P_LQI_K1;
    moto_parameter[MP_P_LQI_K2] = MOTO_P_LQI_K2;
    moto_parameter[MP_P_LQI_K3] = MOTO_P_LQI_K3;
    moto_parameter[MP_P_LQI_K4] = MOTO_P_LQI_K4;
    moto_parameter[MP_LQI_DZ] = 0.0f;
    moto_parameter[MP_M_VEL_KP] = MOTO_M_VEL_KP;
    moto_parameter[MP_M_VEL_KI] = MOTO_M_VEL_KI;
    moto_parameter[MP_M_VEL_KFF] = MOTO_M_VEL_KFF;
    moto_parameter[MP_M_VEL_LIM] = MOTO_M_VEL_LIM;
    moto_parameter[MP_M_ACC_SCALE] = MOTO_M_ACC_SCALE;
    moto_parameter[MP_PI_R_RATE_KP] = MOTO_PI_R_RATE_KP;
    moto_parameter[MP_PI_R_RATE_KI] = MOTO_PI_R_RATE_KI;
    moto_parameter[MP_PI_R_ANGLE_KP] = MOTO_PI_R_ANGLE_KP;
    moto_parameter[MP_PI_R_ANGLE_KD] = 0.0f;
    moto_parameter[MP_PI_R_VEL_KP] = 0.0f;
    moto_parameter[MP_PI_R_VEL_KI] = 0.0f;
    moto_parameter[MP_PI_P_RATE_KP] = MOTO_PI_P_RATE_KP;
    moto_parameter[MP_PI_P_RATE_KI] = MOTO_PI_P_RATE_KI;
    moto_parameter[MP_PI_P_ANGLE_KP] = MOTO_PI_P_ANGLE_KP;
    moto_parameter[MP_PI_P_ANGLE_KD] = 0.0f;
    moto_parameter[MP_PI_P_VEL_KP] = 0.0f;
    moto_parameter[MP_PI_P_VEL_KI] = 0.0f;
}

int main(void) {
    load_defaults();
    moto_pid_reset();

    /* 1. Mode 0 (PID) and Mode 1 (LQI) still dispatch correctly. */
    assert(moto_pid_ctrl_mode() == 0u);
    float u0 = moto_pid_balance_2ms(5.0f, 0.0f, 0.0f, 0.0f, 0u);
    assert(u0 < 0.0f);

    moto_parameter[MP_CTRL_MODE] = 1.0f;
    moto_pid_reset();
    assert(moto_pid_ctrl_mode() == 1u);
    float u1 = moto_pid_balance_2ms(2.0f, 0.0f, 0.0f, 0.0f, 0u);
    assert(fabsf(u1 - (-2.0f * MOTO_R_LQI_K1)) < 1e-2f);

    /* 2. Mode 2 (PI Mode): corrected damping sign (-kd * rate / 100). */
    moto_parameter[MP_CTRL_MODE] = 2.0f;
    moto_parameter[MP_PI_R_ANGLE_KD] = 50.0f;
    moto_pid_reset();
    assert(moto_pid_ctrl_mode() == 2u);
    (void)moto_pid_balance_2ms(0.0f, 40.0f, 0.0f, 0.0f, 0u);
    assert(fabsf(moto_pid_target_rate() - (-20.0f)) < 1e-3f);

    /* 3. Mode 2 integration: tilting positive integrates negative target wheel velocity (clamped to limit). */
    moto_parameter[MP_PI_R_ANGLE_KD] = 0.0f;
    moto_parameter[MP_M_ACC_SCALE] = 1.0f;
    moto_parameter[MP_PI_R_RATE_KI] = 0.8f;
    moto_pid_reset();
    float v_last = 0.0f;
    for (int i = 0; i < 100; ++i) {
        v_last = moto_pid_balance_2ms(5.0f, 0.0f, 0.0f, 0.0f, 0u);
    }
    assert(v_last < -50.0f && v_last >= -MOTO_M_VEL_LIM);

    /* 4. Independent 5 ms motor velocity PI loop overcomes simulated 900-PWM static deadzone. */
    moto_parameter[MP_M_VEL_KP] = 4.0f;
    moto_parameter[MP_M_VEL_KI] = 25.0f;
    moto_parameter[MP_M_VEL_KFF] = 3.0f;
    moto_pid_reset();
    float spd_l = 0.0f, spd_r = 0.0f;
    moto_pid_motor_vel_targets(200.0f, -200.0f);
    for (int i = 0; i < 400; ++i) {
        moto_pid_motor_vel_5ms(spd_l, spd_r, 1u);
        float pwm_l = moto_pid_motor_pwm_left();
        float pwm_r = moto_pid_motor_pwm_right();
        float eff_l = fabsf(pwm_l) > 900.0f ? (pwm_l > 0.0f ? pwm_l - 900.0f : pwm_l + 900.0f) : 0.0f;
        float eff_r = fabsf(pwm_r) > 900.0f ? (pwm_r > 0.0f ? pwm_r - 900.0f : pwm_r + 900.0f) : 0.0f;
        spd_l += 0.15f * (eff_l * 0.25f - spd_l);
        spd_r += 0.15f * (eff_r * 0.25f - spd_r);
    }
    assert(fabsf(spd_l - 200.0f) < 5.0f);
    assert(fabsf(spd_r - (-200.0f)) < 5.0f);

    /* 5. Deactivating motor PI loop resets PWM and integral cleanly. */
    moto_pid_motor_vel_5ms(0.0f, 0.0f, 0u);
    assert(moto_pid_motor_pwm_left() == 0.0f && moto_pid_motor_pwm_right() == 0.0f);

    /* 6. Anti-windup: stalled wheel must clamp at +/-MOTO_PWM_MAX and unwind immediately when error reverses. */
    moto_parameter[MP_M_VEL_KP] = 4.0f;
    moto_parameter[MP_M_VEL_KI] = 25.0f;
    moto_parameter[MP_M_VEL_KFF] = 3.0f;
    moto_pid_motor_vel_targets(400.0f, 0.0f);
    for (int i = 0; i < 200; ++i) {
        moto_pid_motor_vel_5ms(0.0f, 0.0f, 1u);
    }
    assert(fabsf(moto_pid_motor_pwm_left() - (float)MOTO_PWM_MAX) < 1e-2f);
    moto_pid_motor_vel_targets(-400.0f, 0.0f);
    moto_pid_motor_vel_5ms(0.0f, 0.0f, 1u);
    assert(moto_pid_motor_pwm_left() < (float)MOTO_PWM_MAX);
    return 0;
}
""",
    )


def test_menu_tree_capacity_covers_pi_mode():
    tree_h = (ROOT / "code/Menu/menu_tree.h").read_text(encoding="utf-8")
    cap_match = re.search(r"#define\s+MENU_TREE_CAPACITY\s+(\d+)u?", tree_h)
    assert cap_match, "MENU_TREE_CAPACITY not found"
    capacity = int(cap_match.group(1))
    menu_c = (ROOT / "code/Menu/moto_menu.c").read_text(encoding="utf-8")
    # Count approximate upper bound of menu items: folders + actions + add_back + item_param + loops.
    folders = len(re.findall(r"\bfolder\s*\(", menu_c))
    actions = len(re.findall(r"\baction\s*\(", menu_c))
    backs = len(re.findall(r"\badd_back\s*\(", menu_c))
    single_params = len(re.findall(r"\bitem_param\s*\(", menu_c))
    # Loops in moto_menu_init contribute: LQI (9), Motor PWM (2), Motor PI (5), PI Roll (6), PI Pitch (6) = 28.
    estimated_total = folders + actions + backs + single_params + 28
    assert estimated_total <= capacity, f"Menu nodes {estimated_total} exceed capacity {capacity}"
