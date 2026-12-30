#include "zf_common_headfile.h"
#include "Protocols/moto_wireless.h"
#include "Protocols/station_wifi.h"
#include "Estimation/Attitude/attitude.h"
#include "Estimation/Gate/gate.h"
#include "HW_Drivers/IMU/imu.h"
#include "HW_Drivers/TOF/tof.h"
#include "moto_app.h"
#include "moto_params.h"
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define MOTO_WIFI_TX_SIZE       2048u
#define MOTO_WIFI_TX_MASK       (MOTO_WIFI_TX_SIZE - 1u)
#define MOTO_WIFI_TX_RESERVE    384u
#define MOTO_WIFI_STAT_MS       100u
#define MOTO_WIFI_ATT_MS        40u
/* 200 Hz while the motor is enabled (shaking / loop diagnosis), 20 Hz idle. */
#define MOTO_WIFI_RUN_MS        5u
#define MOTO_WIFI_RUN_IDLE_MS   50u
#define MOTO_WIFI_SCHEMA_MS     30u
#define MOTO_WIFI_TOF_MS        100u
#define MOTO_WIFI_DIAG_MS       1000u
#define MOTO_WIFI_SAVE_IDLE_MS  100u

static uint8 s_tx_buf[MOTO_WIFI_TX_SIZE];
static uint32 s_tx_head, s_tx_tail;
static uint8 s_wifi_frame[STATION_WIFI_FRAME_MAX];

static char request[64], save_group[24];
static uint16 schema_seq, save_seq;
static uint32 last_att, last_run, last_status, last_schema, last_tof, last_diag, last_rx_ms;
static uint32 cfg_rx_error, cfg_tx_drop;
static uint8 connected, schema_index, rx_used, dropping, run_active;

static uint32 tx_used(void)
{
    return s_tx_head - s_tx_tail;
}

static uint8 tx_push(const uint8 *dat, uint32 len)
{
    const uint32 used = tx_used();
    if (len == 0u || len > STATION_WIFI_FRAME_MAX || len > (MOTO_WIFI_TX_SIZE - used))
    {
        cfg_tx_drop++;
        return 0;
    }
    for (uint32 i = 0; i < len; ++i)
        s_tx_buf[(s_tx_head + i) & MOTO_WIFI_TX_MASK] = dat[i];
    s_tx_head += len;
    return 1;
}

static uint8 push_line(uint32 reserve, const char *pattern, ...)
{
    char line[256];
    va_list args;
    va_start(args, pattern);
    const int n = vsnprintf(line, sizeof(line), pattern, args);
    va_end(args);
    if (n <= 0 || n >= (int)sizeof(line))
    {
        cfg_tx_drop++;
        return 0;
    }
    /* reserve = bytes that must stay free for higher-priority frames. */
    if (tx_used() + (uint32)n + reserve > MOTO_WIFI_TX_SIZE)
        return 0;
    return tx_push((const uint8 *)line, (uint32)n);
}

static int pid_mask_bit(const char *name)
{
    if (!strcmp(name, "r_rate_kp")) return 0;
    if (!strcmp(name, "r_rate_ki")) return 1;
    if (!strcmp(name, "r_rate_kd")) return 2;
    if (!strcmp(name, "r_angle_kp")) return 3;
    if (!strcmp(name, "r_angle_ki")) return 4;
    if (!strcmp(name, "r_angle_kd")) return 5;
    if (!strcmp(name, "r_vel_kp")) return 6;
    if (!strcmp(name, "r_vel_ki")) return 7;
    if (!strcmp(name, "p_rate_kp")) return 9;
    if (!strcmp(name, "p_rate_ki")) return 10;
    if (!strcmp(name, "p_rate_kd")) return 11;
    if (!strcmp(name, "p_angle_kp")) return 12;
    if (!strcmp(name, "p_angle_ki")) return 13;
    if (!strcmp(name, "p_angle_kd")) return 14;
    if (!strcmp(name, "p_vel_kp")) return 15;
    if (!strcmp(name, "p_vel_ki")) return 16;
    if (!strcmp(name, "r_lqi_k1")) return 17;
    if (!strcmp(name, "r_lqi_k2")) return 18;
    if (!strcmp(name, "r_lqi_k3")) return 19;
    if (!strcmp(name, "r_lqi_k4")) return 20;
    if (!strcmp(name, "p_lqi_k1")) return 21;
    if (!strcmp(name, "p_lqi_k2")) return 22;
    if (!strcmp(name, "p_lqi_k3")) return 23;
    if (!strcmp(name, "p_lqi_k4")) return 24;
    if (!strcmp(name, "lqi_dz")) return 25;
    if (!strncmp(name, "pi_r_", 5)) return 26;
    if (!strncmp(name, "pi_p_", 5)) return 27;
    if (!strncmp(name, "m_vel_", 6) || !strcmp(name, "m_acc_scale") ||
        !strcmp(name, "tri_amp") || !strcmp(name, "tri_period")) return 28;
    return -1;
}

static uint8 param_dangerous(const moto_parameter_desc *d)
{
    return (uint8)(!strcmp(d->group, "Zero") || !strcmp(d->group, "Motor") ||
                   !strcmp(d->name, "p_dir") || !strcmp(d->name, "ctrl_mode"));
}

static uint32 current_pid_mask(const moto_status_t *s)
{
    if (s->vel_test) return (1u << 28); /* MOTO_VEL_TEST: allow live m_vel_* and tri_* tuning */
    if (s->motor_test) return 0u;
    uint32 mask = 0u;
    if (s->roll_on || !s->active)
        mask |= s->rate_test ? 0x00000007u : 0x161E00FFu; /* r_rate_* + r_angle_* + r_vel_* + r_lqi_k1..4 + lqi_dz + pi_r_* + m_vel_* */
    if (s->pitch_on || !s->active)
        mask |= s->rate_test ? 0x00000E00u : 0x1BE1FE00u; /* p_rate_* + p_angle_* + p_vel_* + p_lqi_k1..4 + lqi_dz + pi_p_* + m_vel_* */
    return mask;
}

static uint8 group_exists(const char *group)
{
    if (!strcmp(group, "all")) return 1;
    for (unsigned i = 0; i < MP_COUNT; ++i)
        if (!strcmp(moto_parameter_table[i].group, group)) return 1;
    return 0;
}

uint8 moto_wifi_connect(void)
{
    if (!moto_stopped()) return 0;
    s_tx_head = s_tx_tail = 0;
    schema_seq = save_seq = 0;
    schema_index = rx_used = dropping = 0;
    run_active = 0;
    cfg_rx_error = cfg_tx_drop = 0;
    save_group[0] = 0;
    connected = station_wifi_init();
    const uint32 now = gate_uptime_ms();
    last_att = last_run = last_status = last_schema = last_tof = last_diag = last_rx_ms = now;
    return connected;
}

void moto_wifi_disconnect(void)
{
    connected = 0;
    s_tx_head = s_tx_tail = 0;
    schema_seq = save_seq = 0;
    schema_index = rx_used = dropping = 0;
    run_active = 0;
    save_group[0] = 0;
    moto_remote_drive_clear();
    station_wifi_disable();
}

uint8 moto_wifi_connected(void) { return connected; }

static void reply(unsigned seq, const char *state, const char *content)
{
    (void)push_line(0, "rsp:%u,%s,%s\n", seq, state, content);
}

static uint8 push_status(uint32 now)
{
    moto_status_t s;
    moto_status_snapshot(&s);
    const uint32 start_mode = (s.active && !s.motor_test && !s.rate_test) ? 2u : 0u;
    const uint32 test_mode = s.rate_test ? 1u : 0u;
    const uint32 jog_mode = s.motor_test ? 1u : 0u;
    const uint32 pid_mask = current_pid_mask(&s);
    return push_line(0, "stat:%lu,%lu,0,%lu,%lu,%u,1,0,%u,0,0,%lu,%lu,%lu,%lu\n",
        (unsigned long)now,
        (unsigned long)start_mode,
        (unsigned long)test_mode,
        (unsigned long)jog_mode,
        (unsigned)s.imu_bits,
        (unsigned)s.att_bits,
        (unsigned long)moto_params_revision(),
        (unsigned long)cfg_rx_error,
        (unsigned long)cfg_tx_drop,
        (unsigned long)pid_mask);
}

static void gate_status(unsigned seq)
{
    gate_observation_t g;
    if (!gate_get(&g))
    {
        reply(seq, "ok", "gate_status,NONE");
        return;
    }
    (void)push_line(0,
        "rsp:%u,ok,gate_status,%lu,%lu,%u,%lu,%.2f,%.4g,%u,%u,%u,%u,%.1f,%.1f,%.1f,%.1f,%.2f,%.2f,%.2f\n",
        seq, (unsigned long)g.sample_seq, (unsigned long)g.age_ms, (unsigned)g.available,
        (unsigned long)g.flags, (double)g.bearing_deg, (double)g.field_norm,
        (unsigned)g.raw[0], (unsigned)g.raw[1], (unsigned)g.raw[2], (unsigned)g.raw[3],
        (double)g.filtered[0], (double)g.filtered[1], (double)g.filtered[2], (double)g.filtered[3],
        (double)g.pitch_deg, (double)g.roll_deg, (double)g.yaw_deg);
}

static void tof_status(unsigned seq, uint32 now)
{
    tof_snapshot_t t;
    tof_get(&t, now);
    (void)push_line(0, "rsp:%u,ok,tof_status,%u,%u,%lu,%lu,%u,%u,%u,%u,%u\n",
        seq, (unsigned)t.initialized, (unsigned)t.valid,
        (unsigned long)t.sample_seq, (unsigned long)t.age_ms,
        (unsigned)t.raw_mm, (unsigned)t.filtered_mm,
        (unsigned)t.min_zone, (unsigned)t.device_id, (unsigned)t.revision_id);
}

static void tof_grid(unsigned seq, uint32 now)
{
    tof_snapshot_t t;
    tof_get(&t, now);
    (void)push_line(0,
        "rsp:%u,ok,tof_grid,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u\n",
        seq,
        (unsigned)t.zone_mm[0],  (unsigned)t.zone_mm[1],  (unsigned)t.zone_mm[2],  (unsigned)t.zone_mm[3],
        (unsigned)t.zone_mm[4],  (unsigned)t.zone_mm[5],  (unsigned)t.zone_mm[6],  (unsigned)t.zone_mm[7],
        (unsigned)t.zone_mm[8],  (unsigned)t.zone_mm[9],  (unsigned)t.zone_mm[10], (unsigned)t.zone_mm[11],
        (unsigned)t.zone_mm[12], (unsigned)t.zone_mm[13], (unsigned)t.zone_mm[14], (unsigned)t.zone_mm[15]);
}

static void tof_avoid_rsp(unsigned seq)
{
    tof_avoid_command_t a;
    moto_tof_avoid_snapshot(&a);
    (void)push_line(0,
        "rsp:%u,ok,tof_avoid,%u,%u,%d,%u,%u,%u,%u,%.2f,%.2f\n",
        seq, (unsigned)a.fresh, (unsigned)a.phase, (int)a.steer_dir,
        (unsigned)a.col_mm[0], (unsigned)a.col_mm[1],
        (unsigned)a.col_mm[2], (unsigned)a.col_mm[3],
        (double)a.roll_deg, (double)a.pitch_deg);
}

static void imu_status(unsigned seq)
{
    const uint32 irq = interrupt_global_disable();
    const uint8 lost = imu_link_lost();
    const uint8 ready = attitude_converged();
    const uint8 fault = attitude_diverged();
    const char *fault_text = lost ? imu_fault_text() : attitude_fault_text();
    const float period_us = att_diag.period_us;
    const float update_us = att_diag.update_us;
    const float max_update_us = att_diag.max_update_us;
    interrupt_global_enable(irq);
    (void)push_line(0, "rsp:%u,ok,imu_status,%u,%u,%u,%s,%.1f,%.1f,%.1f\n",
        seq, (unsigned)lost, (unsigned)ready, (unsigned)fault, fault_text,
        (double)period_us, (double)update_us, (double)max_update_us);
}

static void imu_fault_raw(unsigned seq)
{
    int16 sample[6];
    const uint32 irq = interrupt_global_disable();
    const uint8 valid = imu_get_saturation_raw(sample);
    interrupt_global_enable(irq);
    if (valid)
        (void)push_line(0, "rsp:%u,ok,imu_fault_raw,%d,%d,%d,%d,%d,%d\n",
            seq, (int)sample[0], (int)sample[1], (int)sample[2],
            (int)sample[3], (int)sample[4], (int)sample[5]);
    else
        reply(seq, "ok", "imu_fault_raw,NONE");
}

static void remote_status(unsigned seq, uint32 now)
{
    moto_remote_status_t r;
    moto_remote_status_snapshot(now, &r);
    (void)push_line(0, "rsp:%u,ok,remote,1,%u,%.3f,%.3f,%lu,%u\n",
        seq, (unsigned)r.active, (double)r.roll_cmd, (double)r.pitch_cmd,
        (unsigned long)r.age_ms, (unsigned)r.seen);
}

static void handle_drive_line(char *payload, uint32 now)
{
    char *f[3], *end;
    unsigned count = 1u;
    f[0] = payload;
    for (char *q = payload; *q; ++q)
    {
        if (*q != ',') continue;
        if (count == 3u) { cfg_rx_error++; return; }
        *q = 0;
        f[count++] = q + 1;
    }
    if (count != 3u) { cfg_rx_error++; return; }
    const long mode = strtol(f[0], &end, 10);
    if (end == f[0] || *end || (mode != 0L && mode != 1L)) { cfg_rx_error++; return; }
    const double roll_cmd = strtod(f[1], &end);
    if (end == f[1] || *end || !isfinite(roll_cmd)) { cfg_rx_error++; return; }
    const double pitch_cmd = strtod(f[2], &end);
    if (end == f[2] || *end || !isfinite(pitch_cmd)) { cfg_rx_error++; return; }
    (void)moto_remote_drive_set((uint8)mode, (float)roll_cmd, (float)pitch_cmd, now);
}

static void execute(char *line, uint32 now)
{
    char *field[4], *end;
    unsigned count = 1, seq = 0;
    if (strncmp(line, "cfg:", 4) != 0)
    {
        cfg_rx_error++;
        return;
    }
    field[0] = line + 4;
    for (char *q = field[0]; *q; ++q)
    {
        if (*q != ',') continue;
        if (count == 4u) { cfg_rx_error++; return; }
        *q = 0;
        field[count++] = q + 1;
    }
    if (count < 2u || !field[1][0]) { cfg_rx_error++; return; }
    for (const char *q = field[1]; *q; ++q)
    {
        if (*q < '0' || *q > '9') { cfg_rx_error++; return; }
        seq = seq * 10u + (unsigned)(*q - '0');
        if (seq > 65535u) { cfg_rx_error++; return; }
    }
    if (!seq) { cfg_rx_error++; return; }

    if (count == 2u && !strcmp(field[0], "hello"))
    {
        reply(seq, "ok", "hello,1,tc264-cfg1-v26bal,63");
    }
    else if (count == 2u && !strcmp(field[0], "status"))
    {
        if (push_status(now))
        {
            last_status = now;
            reply(seq, "ok", "status");
        }
        else reply(seq, "err", "BUSY,Status TX unavailable");
    }
    else if (count == 2u && !strcmp(field[0], "schema"))
    {
        if (schema_seq || save_seq) reply(seq, "err", "BUSY,Operation pending");
        else
        {
            schema_seq = (uint16)seq;
            schema_index = 0;
            last_schema = now - MOTO_WIFI_SCHEMA_MS;
        }
    }
    else if (count == 2u && !strcmp(field[0], "gate_status")) gate_status(seq);
    else if (count == 2u && !strcmp(field[0], "nav_status"))
    {
        moto_status_t s;
        moto_status_snapshot(&s);
        (void)push_line(0, "rsp:%u,ok,nav_status,%lu,%s,%.3f,%d,%d,%d\n",
                        (unsigned)seq, (unsigned long)now, s.state, (double)s.nav_peak,
                        s.nav_counts, s.encoder_left, s.encoder_right);
    }
    else if (count == 2u && !strcmp(field[0], "tof_status")) tof_status(seq, now);
    else if (count == 2u && !strcmp(field[0], "tof_grid")) tof_grid(seq, now);
    else if (count == 2u && !strcmp(field[0], "tof_avoid")) tof_avoid_rsp(seq);
    else if (count == 2u && !strcmp(field[0], "imu_status")) imu_status(seq);
    else if (count == 2u && !strcmp(field[0], "imu_fault_raw")) imu_fault_raw(seq);
    else if (count == 2u && !strcmp(field[0], "remote")) remote_status(seq, now);
    else if ((count == 3u && !strcmp(field[0], "get")) ||
             (count == 4u && !strcmp(field[0], "set")))
    {
        unsigned i;
        if (!strcmp(field[2], "bal_zero")) i = MP_ROLL_ZERO;
        else
        {
            for (i = 0; i < MP_COUNT; ++i)
                if (!strcmp(field[2], moto_parameter_table[i].name)) break;
        }
        if (i == MP_COUNT) { reply(seq, "err", "UNKNOWN_PARAM,Unknown name"); return; }
        const moto_parameter_desc *d = &moto_parameter_table[i];
        if (count == 3u)
        {
            (void)push_line(0, "rsp:%u,ok,get,%s,%.9g\n", seq, field[2], (double)moto_parameter[i]);
            return;
        }
        if (save_seq) { reply(seq, "err", "BUSY,Save pending"); return; }
        const double value = strtod(field[3], &end);
        if (end == field[3] || *end || !isfinite(value) || (d->integer && value != floor(value)))
        {
            reply(seq, "err", "INVALID_VALUE,Finite typed value required");
            return;
        }
        moto_status_t s;
        moto_status_snapshot(&s);
        const int bit = pid_mask_bit(d->name);
        const uint8 allowed = (uint8)(moto_stopped() ||
            (bit >= 0 && (current_pid_mask(&s) & (1u << (unsigned)bit)) != 0u));
        if (!allowed)
        {
            reply(seq, "err", param_dangerous(d) ? "UNSAFE_PARAM,Stop required" : "RUNNING_LOCKED,Not an active PID");
            return;
        }
        const float raw_val = (float)value;
        const float actual = raw_val < d->minimum ? d->minimum :
                             (raw_val > d->maximum ? d->maximum : raw_val);
        const uint8 clamped = (uint8)(raw_val < d->minimum || raw_val > d->maximum);
        const uint32 irq = interrupt_global_disable();
        const uint8 ok = moto_params_set(i, actual);
        interrupt_global_enable(irq);
        if (!ok) { reply(seq, "err", "INVALID_VALUE,Check type and limits"); return; }
        (void)push_line(0, "rsp:%u,ok,set,%s,%.9g,%s\n",
            seq, field[2], (double)moto_parameter[i], clamped ? "CLAMPED" : "APPLIED");
    }
    else if (count == 3u && !strcmp(field[0], "save"))
    {
        if (!moto_stopped()) reply(seq, "err", "SAVE_BLOCKED,Stop required");
        else if (save_seq || schema_seq) reply(seq, "err", "BUSY,Operation pending");
        else if (strlen(field[2]) >= sizeof(save_group) || !group_exists(field[2]))
            reply(seq, "err", "BAD_FORMAT,Unknown group");
        else
        {
            save_seq = (uint16)seq;
            strcpy(save_group, field[2]);
        }
    }
    else reply(seq, "err", "UNKNOWN_COMMAND,Unsupported operation or arity");
}

static void receive(const uint8 *bytes, uint16 size, uint32 now)
{
    for (unsigned i = 0; i < size; ++i)
    {
        const uint8 c = bytes[i];
        if (c == '\n' || c == '\r')
        {
            if (rx_used && !dropping)
            {
                request[rx_used] = 0;
                if (!strcmp(request, "stop") || !strcmp(request, "STOP"))
                {
                    schema_seq = 0;
                    save_seq = 0;
                    moto_remote_drive_clear();
                    moto_stop_request();
                }
                else if (!strncmp(request, "drive:", 6))
                {
                    handle_drive_line(request + 6, now);
                }
                else execute(request, now);
            }
            else if (dropping)
            {
                cfg_rx_error++;
            }
            rx_used = dropping = 0;
        }
        else if (!dropping)
        {
            if (c < 32u || c > 126u || rx_used >= sizeof(request) - 1u)
                dropping = 1;
            else
                request[rx_used++] = (char)c;
        }
    }
}

static void wifi_step_poll(uint32 now)
{
    uint8 rx[STATION_WIFI_RX_MAX];
    uint16 length = 0, scanned = 0, received = 0;
    const uint32 tail = s_tx_tail;
    const uint32 queued = s_tx_head - tail;

    while (scanned < queued && scanned < sizeof(s_wifi_frame))
    {
        const uint8 byte = s_tx_buf[(tail + scanned) & MOTO_WIFI_TX_MASK];
        s_wifi_frame[scanned++] = byte;
        if (byte == '\n') length = scanned;
    }

    const int sent = station_wifi_step(s_wifi_frame, length, rx, &received, now);
    if (sent > 0 && queued) s_tx_tail = tail + (uint32)sent;
    if (received == STATION_WIFI_RX_DROPPED)
    {
        rx_used = 0;
        dropping = 1;
        cfg_rx_error++;
    }
    else if (received > 0u)
    {
        last_rx_ms = now;
        receive(rx, received, now);
    }
}

void moto_wifi_poll(uint32 now)
{
    if (!connected) return;

    wifi_step_poll(now);

    if ((uint32)(now - last_status) >= MOTO_WIFI_STAT_MS)
    {
        last_status = now;
        (void)push_status(now);
    }

    if (schema_seq && (uint32)(now - last_schema) >= MOTO_WIFI_SCHEMA_MS &&
        tx_used() < MOTO_WIFI_TX_SIZE - 640u)
    {
        last_schema = now;
        if (schema_index < MP_COUNT)
        {
            const moto_parameter_desc *d = &moto_parameter_table[schema_index];
            const uint8 flags = (uint8)(4u |
                (pid_mask_bit(d->name) >= 0 ? 1u : 0u) |
                (param_dangerous(d) ? 2u : 0u));
            if (push_line(0, "par:%u,%s,%s,%.9g,%.9g,%.9g,%s,%.6g,%u\n",
                (unsigned)schema_seq, d->name, d->integer ? "int" : "float",
                (double)moto_parameter[schema_index],
                (double)d->minimum, (double)d->maximum,
                d->group, (double)d->step, (unsigned)flags))
            {
                schema_index++;
            }
        }
        else
        {
            if (push_line(0, "rsp:%u,ok,schema,%u\n", (unsigned)schema_seq, (unsigned)MP_COUNT))
                schema_seq = 0;
        }
    }

    if (save_seq && rx_used == 0u && !dropping &&
        (uint32)(now - last_rx_ms) >= MOTO_WIFI_SAVE_IDLE_MS)
    {
        const unsigned seq = save_seq;
        save_seq = 0;
        if (!moto_stopped())
        {
            reply(seq, "err", "SAVE_BLOCKED,Stop required");
        }
        else if (moto_save_parameters())
        {
            (void)push_line(0, "rsp:%u,ok,save,%s,VERIFIED\n", seq, save_group);
        }
        else
        {
            reply(seq, "err", "FLASH_FAILED,Readback verification failed");
        }
    }

    if ((uint32)(now - last_att) >= MOTO_WIFI_ATT_MS)
    {
        moto_status_t s;
        last_att = now;
        moto_status_snapshot(&s);
        (void)push_line(MOTO_WIFI_TX_RESERVE, "att:%.3f,%.3f,%.3f\n",
            (double)s.roll, (double)s.pitch, (double)s.yaw);
    }

    /* Sample as fast as the poll runs while the motor is enabled: the balance
     * loop and the shake we are chasing live well above the old 20 Hz. */
    if ((uint32)(now - last_run) >=
        (run_active ? MOTO_WIFI_RUN_MS : MOTO_WIFI_RUN_IDLE_MS))
    {
        moto_status_t s;
        last_run = now;
        moto_status_snapshot(&s);
        run_active = (uint8)(s.active || s.motor_test || s.rate_test);
        const float pwm_l = (s.dir_left ? -1.0f : 1.0f) * (float)s.pwm_left;
        const float pwm_r = (s.dir_right ? -1.0f : 1.0f) * (float)s.pwm_right;
        const float enc_diff = (float)(s.speed_left - s.speed_right);
        const float enc_avg = 0.5f * (float)(s.speed_left + s.speed_right);
        const unsigned flags = (s.active ? 2u : 0u) | (s.ready ? 16u : 0u);
        /* Higher reserve than the others: at 200 Hz this stream is the one
         * allowed to be dropped when the link saturates, never att/stat. */
        (void)push_line(MOTO_WIFI_TX_RESERVE + 128u,
            "run:%lu,%.3f,%.3f,%.2f,%.0f,%.3f,%.0f,%.3f,"
            "0,0,%.2f,%.0f,0,%.0f,%.0f,0,0,0,0,0,0,0,0,0,%u\n",
            (unsigned long)now,
            (double)s.roll,
            (double)moto_parameter[MP_ROLL_ZERO],
            (double)s.roll_rate,
            (double)enc_diff,
            (double)s.target_rate,
            (double)pwm_l,
            (double)moto_parameter[MP_PITCH_ZERO],
            (double)s.pitch_rate,
            (double)pwm_r,
            (double)enc_avg,
            (double)cfg_tx_drop,
            flags);
    }

    if ((uint32)(now - last_tof) >= MOTO_WIFI_TOF_MS)
    {
        tof_snapshot_t t;
        last_tof = now;
        tof_get(&t, now);
        (void)push_line(MOTO_WIFI_TX_RESERVE, "tof:%lu,%u,%u,%u,%u,%u,%lu\n",
            (unsigned long)now, (unsigned)t.initialized, (unsigned)t.valid,
            (unsigned)t.raw_mm, (unsigned)t.filtered_mm,
            (unsigned)t.min_zone, (unsigned long)t.sample_seq);
    }

    if ((uint32)(now - last_diag) >= MOTO_WIFI_DIAG_MS)
    {
        station_wifi_diag_t d;
        last_diag = now;
        station_wifi_get_diag(&d);
        (void)push_line(MOTO_WIFI_TX_RESERVE,
            "wdiag:%lu,%u,%u,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu\n",
            (unsigned long)now, (unsigned)d.ready, (unsigned)d.phase,
            (unsigned long)d.submitted, (unsigned long)d.acknowledged,
            (unsigned long)d.errors, (unsigned long)d.poll_gap_max_ms,
            (unsigned long)d.wait_count[0], (unsigned long)d.wait_max_ms[0],
            (unsigned long)d.wait_count[1], (unsigned long)d.wait_max_ms[1],
            (unsigned long)d.wait_count[2], (unsigned long)d.wait_max_ms[2]);
    }
}
