#include "zf_common_headfile.h"
#include "Menu/moto_menu.h"
#include "Menu/menu_tree.h"
#include "Estimation/Gate/gate_navigation.h"
#include "Estimation/Gate/bearing_candidate.h"
#include "HW_Drivers/TOF/tof.h"
#include "Protocols/moto_wireless.h"
#include "Protocols/station_wifi.h"
#include "moto_app.h"
#include "moto_board.h"
#include "moto_params.h"
#include "PID.h"
#include <math.h>
#include <stdio.h>

enum { PAGE_ROOT, PAGE_PID, PAGE_LQI, PAGE_ROLL_PID, PAGE_PITCH_PID, PAGE_YAW_PID,
       PAGE_PI_MODE, PAGE_MOTOR_PI, PAGE_PI_ROLL, PAGE_PI_PITCH, PAGE_ZERO,
       PAGE_ATTITUDE, PAGE_MOTOR, PAGE_GATE, PAGE_NAV, PAGE_TOF_AVOID, PAGE_WIFI, PAGE_STORAGE };
enum { ACT_BALANCE, ACT_ROLL_RATE, ACT_ROLL_BAL, ACT_PITCH_RATE, ACT_PITCH_BAL,
       ACT_YAW_RATE, ACT_ROLL_YAW, ACT_MOTOR_LEFT, ACT_MOTOR_RIGHT, ACT_MOTOR_BOTH,
       ACT_VEL_TEST, ACT_TRI_TEST, ACT_GATE_NAV, ACT_TOF_AVOID, ACT_ZERO, ACT_IMU, ACT_TOF, ACT_WIFI,
       ACT_SAVE, ACT_LOAD, ACT_DEFAULTS };
/* IPS200 in portrait, 240 x 320 with 8 x 16 characters. */
#define UI_COLUMNS     30u
#define UI_CHAR_WIDTH   8u
#define UI_ROW_HEIGHT  16u
#define UI_LIST_Y      21u
#define UI_VALUE_COL   14u
#define UI_PAGE_COL    22u
#define UI_STATUS_Y   277u
#define UI_FOOTER_Y   302u
#define VISIBLE        13u

static unsigned visible_rows(uint8 p)
{
    if (p == PAGE_ROOT) return 7u;
    if (p == PAGE_MOTOR) return 8u;
    return VISIBLE;
}

static Menu_Item *page, *editing, *confirm;
static const char *notice;
static struct
{
    float reference, sum, minimum, maximum;
} zero_samples[2];
static int motor_pwm[2];
static const moto_parameter_desc motor_pwm_desc[2] = {
    {"", "Left PWM", "Motor", 0, -MOTO_JOG_PWM_LIMIT, MOTO_JOG_PWM_LIMIT, 100, 1},
    {"", "Right PWM", "Motor", 0, -MOTO_JOG_PWM_LIMIT, MOTO_JOG_PWM_LIMIT, 100, 1}
};
static int vel_test_target = 4000;
static const moto_parameter_desc vel_test_desc = {
    "", "Test Vel", "PIMode", 4000.0f, -10000.0f, 10000.0f, 200.0f, 1
};
static uint32 last_draw, last_revision, notice_ms, confirm_ms, zero_ms, release_ms;
static uint8 dirty, last_active, zero_count, zero_pending, ignore_enter, release_seen;

static void show_field(uint16 column,uint16 y,unsigned width,const char *text,uint16 color)
{
    char line[UI_COLUMNS+1u];
    (void)snprintf(line,sizeof(line),"%-*.*s",(int)width,(int)width,text);
    ips200_set_color(color,RGB565_BLACK);
    ips200_show_string((uint16)(column*UI_CHAR_WIDTH),y,line);
}

static void show_line(uint16 y,const char *text,uint16 color)
{
    show_field(0,y,UI_COLUMNS,text,color);
}

static void show_columns(uint16 y,const char *label,uint16 label_color,const char *value,uint16 value_color)
{
    show_field(0,y,UI_VALUE_COL,label,label_color);
    show_field(UI_VALUE_COL,y,UI_COLUMNS-UI_VALUE_COL,value,value_color);
}

#include "moto_gate_view.inc"

static Menu_Item *folder(Menu_Item *parent,const char *name,uint8 id)
{
    return Menu_Tree_Add(parent,name,MENU_Folder,id,0,0);
}

static void item_param(Menu_Item *parent,unsigned id)
{
    const moto_parameter_desc *d=&moto_parameter_table[id];
    (void)Menu_Tree_Add(parent,d->label,MENU_Parameter,parent->page,0,d);
}

static void action(Menu_Item *parent,const char *name,uint8 id)
{
    (void)Menu_Tree_Add(parent,name,MENU_Action,parent->page,id,0);
}

static void add_back(Menu_Item *parent)
{
    (void)Menu_Tree_Add(parent,"Back",MENU_Back,parent->page,0,0);
}

static uint8 fixed_step(const moto_parameter_desc *d)
{
    return d->integer && d->minimum>=-1.0f && d->maximum<=2.0f;
}

static float parameter_step(const Menu_Item *node)
{
    const moto_parameter_desc *d=node->data;
    return Menu_Edit_Step(node,d->step,d->integer,fixed_step(d));
}

static uint8 is_motor_pwm_param(const moto_parameter_desc *d)
{
    return (uint8)(d >= motor_pwm_desc && d < motor_pwm_desc + 2u);
}

static uint8 is_vel_test_param(const moto_parameter_desc *d)
{
    return (uint8)(d == &vel_test_desc);
}

static float parameter_value(const Menu_Item *node)
{
    const moto_parameter_desc *d=node->data;
    if (is_motor_pwm_param(d)) return (float)motor_pwm[d-motor_pwm_desc];
    if (is_vel_test_param(d)) return (float)vel_test_target;
    return moto_parameter[d-moto_parameter_table];
}

/* Adapted from the previous OneWheel menu: each Up/Down applies one step. */
static void edit_current_parameter(float direction)
{
    const moto_parameter_desc *d=editing->data;
    float value=parameter_value(editing)+direction*parameter_step(editing);
    if (value<d->minimum) value=d->minimum;
    if (value>d->maximum) value=d->maximum;
    if (is_motor_pwm_param(d)) motor_pwm[d-motor_pwm_desc]=(int)value;
    else if (is_vel_test_param(d)) vel_test_target=(int)value;
    else (void)moto_params_set((unsigned)(d-moto_parameter_table),value);
    dirty=1;
}

static void open_page(Menu_Item *next)
{
    page=next;
    editing=confirm=0;
    notice=0;
    zero_pending=0;
    dirty=1;
    ips200_full(RGB565_BLACK);
}

void moto_menu_init(void)
{
    Menu_Tree_Reset();
    Menu_Item *root=folder(0,"OneWheel V2.6",PAGE_ROOT);
    action(root,"Start balance",ACT_BALANCE);
    Menu_Item *pid=folder(root,"PID",PAGE_PID);
    item_param(pid,MP_CTRL_MODE);

    Menu_Item *pi_mode=folder(pid,"PI Mode",PAGE_PI_MODE);
    Menu_Item *motor_pi=folder(pi_mode,"Motor PI",PAGE_MOTOR_PI);
    for (unsigned i=MP_M_VEL_KP;i<=MP_M_ACC_SCALE;++i) item_param(motor_pi,i);
    (void)Menu_Tree_Add(motor_pi,vel_test_desc.label,MENU_Parameter,PAGE_MOTOR_PI,0,&vel_test_desc);
    action(motor_pi,"Start Vel Test",ACT_VEL_TEST);
    action(motor_pi,"Start Tri Test",ACT_TRI_TEST);
    action(motor_pi,"Save to Flash",ACT_SAVE);
    add_back(motor_pi);

    Menu_Item *pi_roll=folder(pi_mode,"PI Roll",PAGE_PI_ROLL);
    for (unsigned i=MP_PI_R_RATE_KP;i<=MP_PI_R_VEL_KI;++i) item_param(pi_roll,i);
    action(pi_roll,"Balance Test",ACT_ROLL_BAL);
    action(pi_roll,"Save to Flash",ACT_SAVE);
    add_back(pi_roll);

    Menu_Item *pi_pitch=folder(pi_mode,"PI Pitch",PAGE_PI_PITCH);
    for (unsigned i=MP_PI_P_RATE_KP;i<=MP_PI_P_VEL_KI;++i) item_param(pi_pitch,i);
    action(pi_pitch,"Balance Test",ACT_PITCH_BAL);
    action(pi_pitch,"Save to Flash",ACT_SAVE);
    add_back(pi_pitch);

    action(pi_mode,"Dual Balance",ACT_BALANCE);
    action(pi_mode,"Save to Flash",ACT_SAVE);
    add_back(pi_mode);

    Menu_Item *lqi=folder(pid,"LQI",PAGE_LQI);
    for (unsigned i=MP_R_LQI_K1;i<=MP_LQI_DZ;++i) item_param(lqi,i);
    action(lqi,"Roll Balance",ACT_ROLL_BAL);
    action(lqi,"Pitch Balance",ACT_PITCH_BAL);
    action(lqi,"Dual Balance",ACT_BALANCE);
    action(lqi,"Save to Flash",ACT_SAVE);
    add_back(lqi);

    Menu_Item *roll_pid=folder(pid,"Roll",PAGE_ROLL_PID);
    item_param(roll_pid,MP_RATE_KP);
    item_param(roll_pid,MP_RATE_KI);
    item_param(roll_pid,MP_PWM_LIMIT);
    item_param(roll_pid,MP_ANGLE_KP);
    item_param(roll_pid,MP_ANGLE_KD);
    item_param(roll_pid,MP_R_VEL_KP);
    item_param(roll_pid,MP_R_VEL_KI);
    action(roll_pid,"Rate Test",ACT_ROLL_RATE);
    action(roll_pid,"Balance Test",ACT_ROLL_BAL);
    action(roll_pid,"Dual Balance",ACT_BALANCE);
    action(roll_pid,"Save to Flash",ACT_SAVE);
    add_back(roll_pid);

    Menu_Item *pitch_pid=folder(pid,"Pitch",PAGE_PITCH_PID);
    item_param(pitch_pid,MP_P_RATE_KP);
    item_param(pitch_pid,MP_P_RATE_KI);
    item_param(pitch_pid,MP_P_PWM_LIMIT);
    item_param(pitch_pid,MP_P_ANGLE_KP);
    item_param(pitch_pid,MP_P_ANGLE_KD);
    item_param(pitch_pid,MP_P_DIR);
    item_param(pitch_pid,MP_P_VEL_KP);
    item_param(pitch_pid,MP_P_VEL_KI);
    action(pitch_pid,"Rate Test",ACT_PITCH_RATE);
    action(pitch_pid,"Balance Test",ACT_PITCH_BAL);
    action(pitch_pid,"Dual Balance",ACT_BALANCE);
    action(pitch_pid,"Save to Flash",ACT_SAVE);
    add_back(pitch_pid);

    action(pid,"Save to Flash",ACT_SAVE);
    add_back(pid);

    Menu_Item *zero=folder(root,"Zero",PAGE_ZERO);
    item_param(zero,MP_ROLL_ZERO);
    item_param(zero,MP_PITCH_ZERO);
    action(zero,"Capture both upright",ACT_ZERO);
    action(zero,"Save to Flash",ACT_SAVE);
    add_back(zero);

    Menu_Item *imu_page=folder(root,"Attitude",PAGE_ATTITUDE);
    action(imu_page,"Recalibrate IMU",ACT_IMU);
    action(imu_page,"Re-init ToF",ACT_TOF);
    add_back(imu_page);
    Menu_Item *motor=folder(root,"Motor",PAGE_MOTOR);
    for (unsigned i=0;i<2u;++i)
        (void)Menu_Tree_Add(motor,motor_pwm_desc[i].label,MENU_Parameter,PAGE_MOTOR,0,&motor_pwm_desc[i]);
    item_param(motor,MP_LEFT_DIR);
    item_param(motor,MP_RIGHT_DIR);
    item_param(motor,MP_LEFT_ENC_DIR);
    item_param(motor,MP_RIGHT_ENC_DIR);
    item_param(motor,MP_LEFT_DZ);
    item_param(motor,MP_RIGHT_DZ);
    action(motor,"Test Left",ACT_MOTOR_LEFT);
    action(motor,"Test Right",ACT_MOTOR_RIGHT);
    action(motor,"Test Both",ACT_MOTOR_BOTH);
    action(motor,"Save to Flash",ACT_SAVE);
    add_back(motor);
    (void)folder(root,"Gate / ToF",PAGE_GATE);
    Menu_Item *nav=folder(root,"Gate Nav",PAGE_NAV);
    action(nav,"Start slide + forward",ACT_GATE_NAV);
    add_back(nav);
    Menu_Item *tof_nav=folder(root,"ToF Avoid",PAGE_TOF_AVOID);
    action(tof_nav,"Start cruise + avoid",ACT_TOF_AVOID);
    add_back(tof_nav);
    Menu_Item *wifi=folder(root,"WiFi SPI",PAGE_WIFI);
    action(wifi,"Connect / Disconnect",ACT_WIFI);
    add_back(wifi);
    Menu_Item *storage=folder(root,"Storage",PAGE_STORAGE);
    action(storage,"Save to Flash",ACT_SAVE);
    action(storage,"Load saved set",ACT_LOAD);
    action(storage,"Restore defaults",ACT_DEFAULTS);
    add_back(storage);
    open_page(root);
}

static const char *label_for(const Menu_Item *node,const moto_status_t *s)
{
    if (node->kind!=MENU_Action) return node->name;
    if (s->active && node==page->cursor) return "Stop";
    if (node->group==ACT_BALANCE) return node->name;
    if (node->group==ACT_WIFI) return moto_wifi_connected() ? "Disconnect" : "Connect";
    return node->name;
}

static void draw_list(const moto_status_t *s)
{
    char text[40], value[24];
    const unsigned selected=page->cursor ? (unsigned)page->cursor->rank+1u : 1u;
    const unsigned total=page->sons ? (unsigned)page->sons : 1u;

    show_field(0,2,UI_PAGE_COL,page->name,editing?RGB565_RED:RGB565_WHITE);
    (void)snprintf(text,sizeof(text),"%u/%u",selected,total);
    show_field(UI_PAGE_COL,2,UI_COLUMNS-UI_PAGE_COL,text,RGB565_GRAY);

    const unsigned vis=visible_rows(page->page);
    for (unsigned i=0;i<vis && page->top+i<page->sons;++i)
    {
        const Menu_Item *node=Menu_Tree_Child(page,(uint16)(page->top+i));
        const uint8 chosen=(uint8)(node==page->cursor);
        const uint16 color=chosen?RGB565_YELLOW:RGB565_WHITE;
        const uint16 y=(uint16)(UI_LIST_Y+i*UI_ROW_HEIGHT);
        const char marker=editing==node?'*':chosen?'>':' ';
        (void)snprintf(text,sizeof(text),"%c %s",marker,label_for(node,s));
        if (node->kind!=MENU_Parameter)
        {
            show_line(y,text,color);
            continue;
        }

        const moto_parameter_desc *d=node->data;
        const float setting=parameter_value(node);
        const float step=parameter_step(node);
        const int decimals=d->integer?0:(int)Menu_Edit_Decimals(step,3u);
        if (d==&moto_parameter_table[MP_P_DIR] ||
            d==&moto_parameter_table[MP_LEFT_DIR] ||
            d==&moto_parameter_table[MP_RIGHT_DIR] ||
            d==&moto_parameter_table[MP_LEFT_ENC_DIR] ||
            d==&moto_parameter_table[MP_RIGHT_ENC_DIR])
            (void)snprintf(value,sizeof(value),"%s",setting!=0.0f?"-1":"+1");
        else if (d==&moto_parameter_table[MP_CTRL_MODE])
        {
            const unsigned char cm = moto_pid_ctrl_mode();
            (void)snprintf(value,sizeof(value),"%s",cm==2u?"PI Mode":cm==1u?"LQI":"PID");
        }
        else
            (void)snprintf(value,sizeof(value),"%.*f",decimals,(double)setting);
        show_columns(y,text,color,value,editing==node?RGB565_RED:RGB565_GREEN);
    }
}

static void draw(uint32 now,uint8 redraw)
{
    moto_status_t s;
    char line[64];
    moto_status_snapshot(&s);
    const uint32 revision=moto_params_revision();
    if (redraw || s.active!=last_active || revision!=last_revision) draw_list(&s);
    last_active=s.active;
    last_revision=revision;

    switch (page->page)
    {
    case PAGE_ROOT:
        show_columns(149,"Balance",RGB565_WHITE,s.state,s.active?RGB565_GREEN:RGB565_YELLOW);
        (void)snprintf(line,sizeof(line),"%+.1f / %+.1f",(double)s.roll,(double)s.pitch);
        show_columns(165,"Dual R / P",RGB565_WHITE,line,RGB565_CYAN);
        (void)snprintf(line,sizeof(line),"%+.1f / %+.1f",(double)s.roll_rate,(double)s.pitch_rate);
        show_columns(181,"Rate R / P",RGB565_WHITE,line,RGB565_CYAN);
        (void)snprintf(line,sizeof(line),"L %u / R %u",(unsigned)s.pwm_left,(unsigned)s.pwm_right);
        show_columns(197,"PWM",RGB565_WHITE,line,RGB565_CYAN);
        (void)snprintf(line,sizeof(line),"%+d / %+d",s.speed_left,s.speed_right);
        show_columns(213,"SPD L/R p/s",RGB565_WHITE,line,RGB565_CYAN);
        show_columns(229,"IMU",RGB565_WHITE,s.imu_state,s.ready?RGB565_GREEN:RGB565_YELLOW);
        show_columns(245,"WiFi",RGB565_WHITE,moto_wifi_connected()?"UDP CONFIGURED":"OFF",
                     moto_wifi_connected()?RGB565_GREEN:RGB565_GRAY);
        show_line(261,s.imu_fault,RGB565_RED);
        break;
    case PAGE_PID:
    {
        const unsigned char cm = moto_pid_ctrl_mode();
        show_columns(165,"Controller",RGB565_WHITE,
                     cm==2u?"PI Mode (4-loop)":cm==1u?"LQI (4-state)":"Cascade PID",RGB565_CYAN);
        show_columns(252,"State",RGB565_WHITE,s.state,s.active?RGB565_GREEN:RGB565_GRAY);
        break;
    }
    case PAGE_PI_MODE:
        show_columns(165,"Mode",RGB565_WHITE,
                     moto_pid_ctrl_mode()==2u?"ACTIVE":"Set Ctrl Mode=2",
                     moto_pid_ctrl_mode()==2u?RGB565_GREEN:RGB565_YELLOW);
        (void)snprintf(line,sizeof(line),"%+d / %+d",s.speed_left,s.speed_right);
        show_columns(232,"SPD L/R p/s",RGB565_WHITE,line,RGB565_CYAN);
        show_columns(252,"PI Mode",RGB565_WHITE,s.state,s.active?RGB565_GREEN:RGB565_GRAY);
        break;
    case PAGE_MOTOR_PI:
        (void)snprintf(line,sizeof(line),"%+d / %+d",s.speed_left,s.speed_right);
        show_columns(196,"SPD L / R",RGB565_WHITE,line,RGB565_CYAN);
        (void)snprintf(line,sizeof(line),"%u / %u",(unsigned)s.pwm_left,(unsigned)s.pwm_right);
        show_columns(214,"PWM L / R",RGB565_WHITE,line,RGB565_CYAN);
        show_columns(252,"Motor PI",RGB565_WHITE,s.state,s.active?RGB565_GREEN:RGB565_GRAY);
        break;
    case PAGE_PI_ROLL:
        (void)snprintf(line,sizeof(line),"%+.1f / %+.1f",(double)s.roll_rate,(double)s.target_rate);
        show_columns(232,"R Rate Act/Tgt",RGB565_WHITE,line,RGB565_CYAN);
        show_columns(252,"PI Roll",RGB565_WHITE,s.state,s.active?RGB565_GREEN:RGB565_GRAY);
        break;
    case PAGE_PI_PITCH:
        (void)snprintf(line,sizeof(line),"%+.1f / %+.1f",(double)s.pitch_rate,(double)s.pitch_target_rate);
        show_columns(232,"P Rate Act/Tgt",RGB565_WHITE,line,RGB565_CYAN);
        show_columns(252,"PI Pitch",RGB565_WHITE,s.state,s.active?RGB565_GREEN:RGB565_GRAY);
        break;
    case PAGE_LQI:
        (void)snprintf(line,sizeof(line),"%+d / %+d",s.speed_left,s.speed_right);
        show_columns(232,"SPD L/R p/s",RGB565_WHITE,line,RGB565_CYAN);
        show_columns(252,"LQI",RGB565_WHITE,s.state,s.active?RGB565_GREEN:RGB565_GRAY);
        break;
    case PAGE_ROLL_PID:
        (void)snprintf(line,sizeof(line),"%+.1f / %+.1f",(double)s.roll_rate,(double)s.target_rate);
        show_columns(232,"R Rate Act/Tgt",RGB565_WHITE,line,RGB565_CYAN);
        show_columns(252,"Roll",RGB565_WHITE,s.state,s.active?RGB565_GREEN:RGB565_GRAY);
        break;
    case PAGE_PITCH_PID:
        (void)snprintf(line,sizeof(line),"%+.1f / %+.1f",(double)s.pitch_rate,(double)s.pitch_target_rate);
        show_columns(232,"P Rate Act/Tgt",RGB565_WHITE,line,RGB565_CYAN);
        show_columns(252,"Pitch",RGB565_WHITE,s.state,s.active?RGB565_GREEN:RGB565_GRAY);
        break;
    case PAGE_YAW_PID:
        (void)snprintf(line,sizeof(line),"%+.1f / %+.1f",(double)s.yaw,(double)s.yaw_rate);
        show_columns(232,"Yaw / Rate",RGB565_WHITE,line,RGB565_CYAN);
        show_columns(252,"Yaw",RGB565_WHITE,s.state,s.active?RGB565_GREEN:RGB565_GRAY);
        break;
    case PAGE_ZERO:
    case PAGE_ATTITUDE:
        (void)snprintf(line,sizeof(line),"%+.2f deg",(double)s.roll);
        show_columns(112,"Roll",RGB565_WHITE,line,RGB565_CYAN);
        (void)snprintf(line,sizeof(line),"%+.2f deg",(double)s.pitch);
        show_columns(130,"Pitch",RGB565_WHITE,line,RGB565_CYAN);
        (void)snprintf(line,sizeof(line),"%+.2f deg",(double)s.yaw);
        show_columns(148,"Yaw",RGB565_WHITE,line,RGB565_CYAN);
        (void)snprintf(line,sizeof(line),"%+.1f / %+.1f",(double)s.roll_rate,(double)s.pitch_rate);
        show_columns(166,"Rate R / P",RGB565_WHITE,line,RGB565_CYAN);
        show_line(188,s.imu_state,s.ready?RGB565_GREEN:RGB565_YELLOW);
        show_line(206,s.imu_fault,RGB565_RED);
        break;
    case PAGE_MOTOR:
        (void)snprintf(line,sizeof(line),"%u / %u",(unsigned)s.pwm_left,(unsigned)s.dir_left);
        show_columns(160,"L PWM/DIR",RGB565_WHITE,line,RGB565_CYAN);
        (void)snprintf(line,sizeof(line),"%u / %u",(unsigned)s.pwm_right,(unsigned)s.dir_right);
        show_columns(178,"R PWM/DIR",RGB565_WHITE,line,RGB565_CYAN);
        (void)snprintf(line,sizeof(line),"%+d / %+d",s.encoder_left,s.encoder_right);
        show_columns(196,"ENC L / R",RGB565_WHITE,line,RGB565_CYAN);
        (void)snprintf(line,sizeof(line),"%+d / %+d",s.speed_left,s.speed_right);
        show_columns(214,"SPD L / R",RGB565_WHITE,line,RGB565_CYAN);
        (void)snprintf(line,sizeof(line),"%+d p/s",(s.speed_left+s.speed_right)/2);
        show_columns(232,"AVG Speed",RGB565_WHITE,line,RGB565_CYAN);
        show_columns(252,"Motor",RGB565_WHITE,s.state,s.motor_test?RGB565_GREEN:RGB565_GRAY);
        break;
    case PAGE_NAV:
    {
        gate_observation_t g = {0};
        gate_get(&g);
        const gate_command_t cmd = gate_command(&g);
        show_line(72,"Cross gate / 12s max",RGB565_YELLOW);
        show_columns(100,"State",RGB565_WHITE,s.state,RGB565_CYAN);
        show_columns(120,"Gate",RGB565_WHITE,s.nav_crossing ? "IMU + ENC" : cmd.saturated ? "CLIPPED" : cmd.usable ? "READY" : "CHECK",
                     cmd.usable ? RGB565_GREEN : RGB565_YELLOW);
        if (g.available)
            (void)snprintf(line,sizeof(line),"B %+.1f deg   F %.2f",(double)g.bearing_deg,(double)g.field_norm);
        else (void)snprintf(line,sizeof(line),"B --   F %.2f",(double)g.field_norm);
        show_line(144,line,RGB565_WHITE);
        show_line(172,s.active ? "Drive offsets (deg)" : "Preview offsets (deg)",RGB565_CYAN);
        (void)snprintf(line,sizeof(line),"R %+.2f   P %+.2f",
                       (double)(s.active ? moto_pid_roll_cmd_deg() : cmd.roll),
                       (double)(s.active ? moto_pid_pitch_cmd_deg() : cmd.pitch));
        show_line(192,line,RGB565_WHITE);
        (void)snprintf(line,sizeof(line),"Peak %.2f   Sum %+d",(double)s.nav_peak,s.nav_counts);
        show_line(218,line,RGB565_CYAN);
        show_line(240,"HOLD = balance only",RGB565_GRAY);
        break;
    }
    case PAGE_TOF_AVOID:
    {
        tof_avoid_command_t a;
        moto_tof_avoid_snapshot(&a);
        const char *dir = a.steer_dir > 0 ? "RIGHT" : a.steer_dir < 0 ? "LEFT" : "CENTER";
        show_line(72,"ToF avoid / preset dir",RGB565_YELLOW);
        show_columns(100,"State",RGB565_WHITE,s.state,RGB565_CYAN);
        show_columns(120,"ToF",RGB565_WHITE,tof_avoid_phase_text(a.phase),
                     a.phase==TOF_AVOID_CLEAR ? RGB565_GREEN :
                     a.phase==TOF_AVOID_BLOCKED ? RGB565_RED : RGB565_YELLOW);
        (void)snprintf(line,sizeof(line),"C %4u %4u %4u %4u",
                       (unsigned)(a.col_mm[0] > 4000u ? 0u : a.col_mm[0]),
                       (unsigned)(a.col_mm[1] > 4000u ? 0u : a.col_mm[1]),
                       (unsigned)(a.col_mm[2] > 4000u ? 0u : a.col_mm[2]),
                       (unsigned)(a.col_mm[3] > 4000u ? 0u : a.col_mm[3]));
        show_line(144,line,RGB565_WHITE);
        show_line(172,s.active ? "Drive offsets (deg)" : "Preview offsets (deg)",RGB565_CYAN);
        (void)snprintf(line,sizeof(line),"R %+.2f   P %+.2f",
                       (double)(s.active ? moto_pid_roll_cmd_deg() : a.roll_deg),
                       (double)(s.active ? moto_pid_pitch_cmd_deg() : a.pitch_deg));
        show_line(192,line,RGB565_WHITE);
        show_columns(218,"Steer",RGB565_WHITE,dir,RGB565_CYAN);
        show_line(240,"0=CLEAR >4m  R+=Right",RGB565_GRAY);
        break;
    }
    case PAGE_GATE:
        show_line(20,"LEVEL   RAW      FILTERED",RGB565_CYAN);
        draw_gate();
        draw_tof(now);
        break;
    case PAGE_WIFI:
    {
        station_wifi_diag_t d;
        station_wifi_get_diag(&d);
        show_line(60,moto_wifi_connected()?"UDP CONFIGURED":"OFF",moto_wifi_connected()?RGB565_GREEN:RGB565_YELLOW);
        (void)snprintf(line,sizeof(line),"PC %s:%s",STATION_WIFI_PC_IP,STATION_WIFI_PC_PORT);
        show_line(77,line,RGB565_WHITE);
        (void)snprintf(line,sizeof(line),"UDP local %s",STATION_WIFI_LOCAL_PORT);
        show_line(100,line,RGB565_WHITE);
        (void)snprintf(line,sizeof(line),"ACK %lu  ERR %lu",(unsigned long)d.acknowledged,(unsigned long)d.errors);
        show_line(123,line,RGB565_WHITE);
        break;
    }
    case PAGE_STORAGE:
        show_line(104,moto_params_status(),RGB565_WHITE);
        break;
    default: break;
    }

    if (editing)
    {
        (void)snprintf(line,sizeof(line),"Step %.3g  (RAM)",(double)parameter_step(editing));
        show_line(UI_STATUS_Y,line,RGB565_YELLOW);
        show_line(UI_FOOTER_Y,"K4/3 +/-  K2 Step  K1 Back",RGB565_GRAY);
    }
    else
    {
        if (confirm) show_line(UI_STATUS_Y,"K2 again to confirm",RGB565_YELLOW);
        else if (notice && now-notice_ms<3000u) show_line(UI_STATUS_Y,notice,RGB565_YELLOW);
        else if (zero_pending) show_line(UI_STATUS_Y,"Keep still: sampling zero",RGB565_YELLOW);
        else if (moto_imu_initializing()) show_line(UI_STATUS_Y,"IMU INIT... KEEP STILL",RGB565_YELLOW);
        else show_line(UI_STATUS_Y,"",RGB565_WHITE);
        const char *keys=s.active?"K2 / K1 Stop":page->sons?"K4 Up K3 Dn K2 OK K1 Back":"K1 Back";
        show_line(UI_FOOTER_Y,keys,RGB565_GRAY);
    }
}

static void message(const char *text,uint32 now)
{
    notice=text; notice_ms=now; dirty=1;
}

static void start_test(uint8 ok,const char *ok_msg,uint32 now)
{
    if (ok) { message(ok_msg,now); return; }
    const uint8 st=moto_ensure_imu_init();
    if (st==2u) message("IMU RE-INIT... KEEP STILL",now);
    else if (st==1u) message("IMU INIT... KEEP STILL",now);
    else message("IMU INIT FAIL",now);
}

static void run_action(uint8 id,uint32 now)
{
    if (!moto_stopped())
    {
        message("STOP FIRST",now);
        return;
    }
    switch (id)
    {
    case ACT_GATE_NAV:
        message(moto_gate_nav_request() ? "NAV REQUESTED" : "CHECK GATE / IMU",now);
        break;
    case ACT_TOF_AVOID:
        message(moto_tof_avoid_request() ? "TOF AVOID REQUESTED" : "CHECK TOF / IMU",now);
        break;
    case ACT_BALANCE:
        start_test(moto_start_request(),"DUAL R+P REQUESTED",now);
        break;
    case ACT_ROLL_RATE:
        start_test(moto_roll_rate_test_request(),"ROLL RATE REQUESTED",now);
        break;
    case ACT_ROLL_BAL:
        start_test(moto_roll_balance_test_request(),"ROLL BAL REQUESTED",now);
        break;
    case ACT_PITCH_RATE:
        start_test(moto_pitch_rate_test_request(),"PITCH RATE REQUESTED",now);
        break;
    case ACT_PITCH_BAL:
        start_test(moto_pitch_balance_test_request(),"PITCH BAL REQUESTED",now);
        break;
    case ACT_YAW_RATE:
        start_test(moto_yaw_rate_test_request(),"YAW RATE REQUESTED",now);
        break;
    case ACT_ROLL_YAW:
        start_test(moto_roll_yaw_test_request(),"ROLL+YAW REQUESTED",now);
        break;
    case ACT_MOTOR_LEFT:
    case ACT_MOTOR_RIGHT:
    case ACT_MOTOR_BOTH:
    {
        const int left=id==ACT_MOTOR_RIGHT?0:motor_pwm[0];
        const int right=id==ACT_MOTOR_LEFT?0:motor_pwm[1];
        message((!left && !right)?"SET PWM FIRST":
                moto_motor_test_request(left,right)?"PWM TEST RUNNING":"START BLOCKED",now);
        break;
    }
    case ACT_VEL_TEST:
        message(moto_vel_test_request(vel_test_target,vel_test_target)?"VEL TEST RUNNING":"START BLOCKED",now);
        break;
    case ACT_TRI_TEST:
        message(moto_tri_test_request()?"TRI TEST RUNNING":"START BLOCKED",now);
        break;
    case ACT_ZERO:
        zero_pending=1;
        zero_count=0;
        zero_ms=now-20u;
        notice=0;
        break;
    case ACT_IMU:
        message(moto_recalibrate_imu()?"IMU CAL STARTED":"IMU INIT FAIL",now);
        break;
    case ACT_TOF:
        message(tof_init()?"VL53L8CX OK":"VL53L8CX FAIL",gate_uptime_ms());
        break;
    case ACT_WIFI:
        if (moto_wifi_connected())
        {
            moto_wifi_disconnect();
            message("WiFi OFF",now);
        }
        else
        {
            show_line(UI_STATUS_Y,"CONNECTING ...",RGB565_YELLOW);
            const uint8 ok=moto_wifi_connect();
            message(ok?"UDP CONFIGURED":"WiFi CONNECT FAIL",gate_uptime_ms());
        }
        break;
    case ACT_SAVE:
        show_line(UI_STATUS_Y,"SAVING ...",RGB565_YELLOW);
        message(moto_save_parameters()?"ALL SAVED / KEEP STILL":"SAVE FAILED",gate_uptime_ms());
        break;
    case ACT_LOAD:
        message(moto_params_load()?"FLASH SET LOADED":"NO VALID SAVED SET",now);
        break;
    case ACT_DEFAULTS:
        moto_params_defaults();
        message("DEFAULTS LOADED TO RAM",now);
        break;
    default: break;
    }
}

static void capture_zero(uint32 now)
{
    if (!zero_pending || now-zero_ms<20u) return;
    zero_ms=now;
    moto_status_t s;
    moto_status_snapshot(&s);
    const float angle[2]={s.roll,s.pitch};
    const float rate[2]={s.roll_rate,s.pitch_rate};
    if (!moto_stopped() || !s.ready)
    {
        zero_pending=0;
        message("ZERO FAILED / IMU NOT READY",now);
        return;
    }
    for (unsigned i=0;i<2u;++i)
    {
        if (!isfinite(angle[i]) || !isfinite(rate[i]) || fabsf(rate[i])>3.0f)
        {
            zero_pending=0;
            message("ZERO FAILED / KEEP STILL",now);
            return;
        }
        if (zero_count==0u)
        {
            zero_samples[i].reference=angle[i];
            zero_samples[i].sum=zero_samples[i].minimum=zero_samples[i].maximum=0.0f;
        }
        const float offset=moto_angle_delta_deg(angle[i],zero_samples[i].reference);
        if (offset<zero_samples[i].minimum) zero_samples[i].minimum=offset;
        if (offset>zero_samples[i].maximum) zero_samples[i].maximum=offset;
        if (zero_samples[i].maximum-zero_samples[i].minimum>.35f)
        {
            zero_pending=0;
            message("ZERO FAILED / CAR MOVED",now);
            return;
        }
        zero_samples[i].sum+=offset;
    }
    if (++zero_count==40u)
    {
        zero_pending=0;
        const float roll=moto_angle_delta_deg(zero_samples[0].reference+zero_samples[0].sum/40.0f,0.0f);
        const float pitch=moto_angle_delta_deg(zero_samples[1].reference+zero_samples[1].sum/40.0f,0.0f);
        if (fabsf(roll)<=180.0f && fabsf(pitch)<=180.0f)
        {
            (void)moto_params_set(MP_ROLL_ZERO,roll);
            (void)moto_params_set(MP_PITCH_ZERO,pitch);
            message("BOTH ZEROS APPLIED TO RAM",now);
        }
        else message("ZERO OUT OF RANGE",now);
    }
}

/* Previous menu repeat behavior for Up/Down, with a single event for K3/K4. */
static uint8 take_key(key_index_enum key,uint32 now,uint8 repeat)
{
    static uint8 long_seen[KEY_NUMBER];
    static uint32 last_repeat[KEY_NUMBER];
    const uint32 irq=interrupt_global_disable();
    const key_state_enum state=key_get_state(key);
    if (state==KEY_SHORT_PRESS) key_clear_state(key);
    interrupt_global_enable(irq);

    if (state!=KEY_LONG_PRESS)
    {
        long_seen[key]=0;
        return state==KEY_SHORT_PRESS;
    }
    if (repeat && (!long_seen[key] || now-last_repeat[key]>=120u))
    {
        long_seen[key]=1;
        last_repeat[key]=now;
        return 1;
    }
    return 0;
}

void moto_menu_poll(uint32 now)
{
    const uint8 up=take_key(KEY_1,now,1), down=take_key(KEY_2,now,1);
    const uint8 back=take_key(KEY_4,now,0);
    uint8 enter=take_key(KEY_3,now,0);
    if (moto_take_stop_key()) { ignore_enter=1; release_seen=0; }
    if (ignore_enter)
    {
        enter=0;
        if (gpio_get_level(MOTO_KEY_STOP_PIN)==GPIO_LOW) release_seen=0;
        else if (!release_seen) { release_seen=1; release_ms=now; }
        else if (now-release_ms>=20u) ignore_enter=0;
    }

    if (!moto_stopped())
    {
        if (back) moto_stop_request();
    }
    else
    {
        if (confirm && now-confirm_ms>=3000u) { confirm=0; dirty=1; }
        if (up || down || back) { confirm=0; zero_pending=0; }
        if (back)
        {
            if (editing) { editing=0; dirty=1; }
            else if (page->Father) open_page(page->Father);
        }
        else if (editing)
        {
            if (up || down) edit_current_parameter(up?1.0f:-1.0f);
            if (enter)
            {
                const moto_parameter_desc *d=editing->data;
                (void)Menu_Edit_Cycle(editing,d->step,d->integer,fixed_step(d));
                dirty=1;
            }
        }
        else if (up || down)
        {
            Menu_Tree_Move(page,up?-1:1,(uint16_t)visible_rows(page->page));
            dirty=1;
        }
        else if (enter && page->cursor)
        {
            Menu_Item *node=page->cursor;
            if (node->kind==MENU_Folder) open_page(node);
            else if (node->kind==MENU_Parameter)
            {
                editing=node;
                dirty=1;
            }
            else if (node->kind==MENU_Back && page->Father) open_page(page->Father);
            else if (node->kind==MENU_Action)
            {
                if (node->group==ACT_WIFI || confirm==node)
                {
                    confirm=0;
                    run_action(node->group,now);
                    now=gate_uptime_ms();
                    dirty=1;
                }
                else { confirm=node; confirm_ms=now; dirty=1; }
            }
        }
    }
    capture_zero(now);
    if (dirty || now-last_draw>=125u)
    {
        last_draw=now;
        const uint8 redraw=dirty;
        dirty=0;
        draw(now,redraw);
    }
}
