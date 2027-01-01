/* Run actual robot_control + position_controller; only I/O and the plant are
 * mocked. Each CLI scenario starts a new process (production boot state). */
#include "robot_control.h"
#include "position_controller.h"
#include "motion_config.h"
#include "remote_control.h"
#include "chassis_odometry.h"
#include "swerve_chassis.h"
#include "swerve_module.h"
#include "led_indicator.h"
#include "imu_filter.h"
#include "host_comm.h"
#include "scheduler.h"
#include "response_test.h"
#if VISION_NO_OPS_RESPONSE_TEST
#include "CAN_receive.h"
static uint8_t response_can_ok = 1;
static uint8_t response_frames_live = 1;
static float response_steering_error;
static int16_t response_rpm;
static motor_measure_t response_motors[4];
uint8_t CAN_copy_drive_feedback(uint8_t i, motor_measure_t *m)
{ if (i >= 4) return 0; *m=response_motors[i]; return 1; }
#endif
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

/* HAL tick starts before the scheduler, as on the actual board. */
static uint32_t now = 4000, zero_count, presteer_count, arm_started;
static RC_ctrl_t rc;
static uint8_t online = 1, stalled, manual, drive_limited, vision;
volatile int32_t uart_x, uart_y;
volatile host_comm_debug_t g_host_comm;
static chassis_pose_t odom;
static float y, speed, command, accel_limit = MOTION_ACCEL_MM_S2, peak;
static uint8_t reset_pending, protection;
static uint32_t presteer_start;
static float drive_scale=1, gain=1, manual_vx, manual_vy, manual_wz;
/* 新增：记录固定舵角接口的调用次数，便于检查待命逻辑的作用范围。 */
static unsigned standby_count;
static unsigned steer_integral_reset_count; // 新增（视觉首落点清积分）：记录清积分调用次数。

uint32_t HAL_GetTick(void) { return now; }
int HAL_GPIO_ReadPin(void *p, uint16_t n) { (void)p; (void)n; return 0; }
void can_filter_init(void) {}
void remote_control_init(void) {}
const RC_ctrl_t *get_remote_control_point(void) { return &rc; }
uint8_t remote_control_is_online(void) { return online; }
void chassis_odometry_init(void) {}
void chassis_odometry_update(uint32_t now_ms, float gyro_z_rad_s,
                             uint8_t imu_valid, uint8_t allow_zeroing)
{ (void)now_ms; (void)gyro_z_rad_s; (void)imu_valid; (void)allow_zeroing; }
void chassis_odometry_copy(chassis_pose_t *pose) { *pose = odom; }
uint8_t chassis_odometry_ready(void) { return 1; }
uint8_t chassis_odometry_zero(uint32_t now_ms)
{
    assert(fabsf(speed) <= MOTION_STOP_SPEED_MM_S);
    odom.x = odom.y = odom.angle = 0.0f;
    odom.sample_ms = now_ms;
    odom.valid = 1;
    ++zero_count;
    return 1;
}
void swerve_chassis_init(void) {}
void swerve_chassis_set_auto_protection(uint8_t enabled, uint32_t t)
{ (void)t; protection = enabled; }
uint8_t swerve_chassis_feedback_ready(uint32_t t) { (void)t;
#if VISION_NO_OPS_RESPONSE_TEST
    return response_can_ok;
#else
    return 1;
#endif
}
uint8_t swerve_chassis_steering_ready(uint8_t coarse) { (void)coarse; return 1; }
float swerve_chassis_steering_error_deg(void) {
#if VISION_NO_OPS_RESPONSE_TEST
    return response_steering_error;
#else
    return 0;
#endif
}
uint8_t swerve_chassis_drive_limited(void) { return drive_limited; }
uint8_t swerve_chassis_prepare_translation(float vx, float vy)
{
    if (vision) {
#if VISION_NO_OPS_RESPONSE_TEST
        manual_vx=manual_vy=manual_wz=0;
#endif
        return 1;
    }
    assert(fabsf(vy) < .001f);
    assert(g_auto_route.route_index < 2);
    assert(g_auto_route.route_index ? vx < 0 : vx > 0);
    command = 0;
    if (!presteer_start) { presteer_start = now; ++presteer_count; }
    return now - presteer_start >= 30;
}
void swerve_chassis_set_velocity(float vx, float vy, float wz)
{
    if (vision) {
        manual_vx=vx; manual_vy=vy; manual_wz=wz;
        return;
    }
    if (manual) {
        assert(!protection);
        manual_vx=vx;manual_vy=vy;manual_wz=wz;
        return;
    }
    assert(fabsf(vy) < .001f && fabsf(wz) < .001f);
    if (fabsf(vx) > .000001f) assert(protection);
    if (fabsf(vx) > .000001f) assert(drive_scale == MOTION_AUTO_DRIVE_SCALE);
    command = vx * MOTION_FULL_SPEED_MM_S * drive_scale;
    presteer_start = 0;
}
void swerve_chassis_home(void) { command = 0;
#if VISION_NO_OPS_RESPONSE_TEST
    manual_vx=manual_vy=manual_wz=0;
#endif
}
/* 新增：模拟固定舵角接口，核对双上、自动保护和待命舵角，并模拟零驱动目标。 */
void swerve_chassis_set_stationary_angle(float angle_rad)
{
    assert(vision && protection && rc.rc.s[0] == RC_SW_UP && rc.rc.s[1] == RC_SW_UP);
    assert(fabsf(angle_rad - MOTION_VISION_STANDBY_STEER_DEG * 0.01745329252f) < 0.0001f);
    ++standby_count;
    manual_vx = manual_vy = manual_wz = 0.0f;
}
/* 新增（视觉首落点清积分）：用计数模拟四轮清积分接口。 */
void swerve_chassis_reset_steer_integrals(void)
{
    ++steer_integral_reset_count; // 每调用一次就记录一次。
}
void swerve_chassis_stop(void) { command=manual_vx=manual_vy=manual_wz=0; }
void swerve_chassis_set_drive_scale(float scale) { drive_scale=scale; }
void swerve_chassis_update(void) {}
// 四轮对准诊断版停用左后初调接口的测试替身：
// void swerve_module_set_vision_presteer(uint8_t enabled) { (void)enabled; }
void swerve_module_set_presteer_feedforward(uint8_t enabled) { (void)enabled; } // 新增：路由测试替代底层前馈接口。
void led_init(void) {}
void led_set_init(void) {}
void led_set_running(void) {}
void led_update(uint32_t t) { (void)t; }
void sched_tick(uint32_t t) { (void)t; }
void process_uart_queue(void) {}
static char last_reply[128];
static unsigned diagnostic_targets, diagnostic_samples, diagnostic_states;
static unsigned diagnostic_wheels, diagnostic_raw;
static uint32_t diagnostic_first_sample;
static uint32_t diagnostic_last_sample;
static int diagnostic_sample_session = -1;
static uint32_t diagnostic_state_mask;
const swerve_module_state_t *swerve_module_get_state(uint8_t i)
{
    static const swerve_module_state_t state = {.wheel_speed=120, .target_speed=150, .drive_output=250};
    return i < 4 ? &state : NULL;
}
void host_comm_send_diagnostic(const char *p, uint16_t n)
{
    assert(n < 128 && n == strlen(p));
    int session;
    unsigned stamp;
    char kind;
    assert(sscanf(p, "DIAG %c %d %u", &kind, &session, &stamp) == 3);
    assert(stamp == now);
    if (kind == 'T') ++diagnostic_targets;
    if (kind == 'E') {
        unsigned mode, state;
        assert(sscanf(p, "DIAG E %d %u %u %u", &session, &stamp, &mode, &state) == 4);
        assert(state <= POSITION_FAULT);
        diagnostic_state_mask |= 1U << state;
        ++diagnostic_states;
    }
    if (kind == 'D') {
        if (session == diagnostic_sample_session) {
            unsigned interval = stamp - diagnostic_first_sample < 500 ? 10 : 50;
            assert(stamp - diagnostic_last_sample >= interval);
        } else diagnostic_first_sample = stamp;
        diagnostic_sample_session = session; diagnostic_last_sample = stamp;
        ++diagnostic_samples;
    }
    if (kind == 'R') {
        unsigned sample, sequence; long x, y, raw;
        assert(sscanf(p, "DIAG R %d %u %u %u %ld %ld %ld",
            &session, &stamp, &sample, &sequence, &x, &y, &raw) == 7);
        assert(stamp - diagnostic_first_sample < 500);
        ++diagnostic_raw;
    }
    if (kind == 'W') ++diagnostic_wheels;
    if (kind == 'G') {
        unsigned blockers; long raw, yaw;
        assert(sscanf(p, "DIAG G %d %u %u %ld %ld",
            &session, &stamp, &blockers, &raw, &yaw) == 5);
        assert(blockers <= 63U);
    }
    if (kind == 'S') {
        static unsigned last[4];
        static int previous_session[4] = {-1,-1,-1,-1};
        unsigned module; long measured, reference, output, integral;
        assert(sscanf(p, "DIAG S %d %u %u %ld %ld %ld %ld",
            &session, &stamp, &module, &measured, &reference, &output, &integral) == 7);
        assert(module < 4);
        if (previous_session[module] == session) assert(stamp - last[module] >= 50);
        last[module] = stamp; previous_session[module] = session;
    }
}
void uart_queue_send(const char *p, uint16_t n) {
    assert(n < sizeof last_reply); memcpy(last_reply,p,n); last_reply[n]=0;
}
void kalman_filter_accel(float a, float *v, float *b, int axis)
{ (void)a; (void)v; (void)b; (void)axis; }

static void tick(void)
{
    ++now;
#if VISION_NO_OPS_RESPONSE_TEST
    /* Broken OPS for this entire scenario; only real CAN-shaped feedback advances. */
    if (response_can_ok && response_frames_live) for (unsigned i=0;i<4;++i) {
        response_motors[i].speed_rpm=response_rpm;
        response_motors[i].last_rx_ms=now;
        ++response_motors[i].rx_cnt;
    }
#else
    if (now % 10 == 0) {
        odom = (chassis_pose_t){.y=y, .sample_ms=now, .sequence=odom.sequence+1U, .valid=1};
    }
#endif
    robot_control_tick(now - 4000);
    float dv = (gain*command-speed) * .001f/.08f;
    float limit = (speed*dv >= 0 ? accel_limit : MOTION_BRAKE_MM_S2) * .001f;
    drive_limited = fabsf(dv) > limit;
    speed += fmaxf(-limit, fminf(limit,dv));
    if (stalled) speed = 0;
    y += speed * .001f;
    peak = fmaxf(peak, fabsf(speed));
}
static void ticks(unsigned n) { while(n--) tick(); }
static void boot_and_arm(void)
{
    /* Down at boot/reconnection must not auto-start, even after odometry is ready. */
    rc.rc.s[0] = RC_SW_DOWN;
    robot_control_init(); robot_control_start();
    ticks(16500);
    assert(g_auto_route.odometry_ready && zero_count == 1);
    assert(command == 0 && g_auto_route.state == AUTO_ROUTE_IDLE);
    online = 0; ticks(30); online = 1; ticks(50);
    assert(command == 0 && zero_count == 1 && g_auto_route.mode == 3);
    rc.rc.s[0] = RC_SW_MID; ticks(20);
    arm_started = now;
    rc.rc.s[0] = RC_SW_DOWN;
    ticks(400);
    assert(zero_count == 2);
    assert(g_auto_route.target[1] == 6000);
}

static void test_manual(void)
{
    manual=1;
    rc.rc.s[0]=RC_SW_UP;
    robot_control_init();robot_control_start();
    for (int sign=-1; sign<=1; sign+=2) {
        for (int multiplier=0; multiplier<=2; ++multiplier) {
            rc.rc.ch[0]=sign*660;rc.rc.ch[1]=(multiplier-1)*660;
            rc.rc.ch[2]=sign*330;rc.rc.ch[3]=sign*660;
            tick();
            assert(fabsf(manual_wz + sign)<.000001f);
            assert(fabsf(manual_vx+sign)<.000001f && fabsf(manual_vy-.5f*sign)<.000001f);
            assert(fabsf(drive_scale-multiplier)<.000001f);
        }
    }
    rc.rc.ch[0]=10;tick();assert(manual_wz==0);
    rc.rc.ch[0]=0;tick();assert(manual_wz==0);
    /* 新增：手动控制期间不能调用视觉待命舵角。 */
    assert(standby_count == 0);
    puts("manual translation rotated 180 degrees both ways; yaw, deadband and scale 0/1/2 preserved");
#if !VISION_NO_OPS_RESPONSE_TEST
    int32_t test_request[5]={1,1,1,0,0};
    robot_control_host_packet(4,test_request);
    assert(strstr(last_reply,"test_disabled"));
#endif
}

static void send_coordinate(int32_t forward, int32_t left)
{
    uart_y = forward; uart_x = left;
    ++g_host_comm.valid_lines;
    g_host_comm.last_frame_ms = now;
}

/* 新增：验证待命舵角只在视觉等待落点期间生效，收目标或切手动后停止下发。 */
static void test_vision_standby(void)
{
    vision = 1;
    rc.rc.s[0] = RC_SW_UP;
    rc.rc.s[1] = RC_SW_MID;
    robot_control_init();
    robot_control_start();
    ticks(30);
    assert(g_auto_route.mode == 1 && standby_count == 0);
    rc.rc.s[1] = RC_SW_UP;
    ticks(30);
    assert(g_auto_route.mode == 4 && g_auto_route.state == AUTO_ROUTE_WAIT_COMMAND);
    assert(standby_count > 0 && manual_vx == 0 && manual_vy == 0 && manual_wz == 0);
    unsigned before_target = standby_count;
    assert(steer_integral_reset_count == 0); // 新增：手动和视觉待命期间均不清积分。
    int32_t target[5] = {1, 1, 1200, 0, 1};
    target[0] = 0; // 新增：构造会话号错误的落点。
    robot_control_host_packet(3, target); // 新增：检查拒绝路径。
    assert(steer_integral_reset_count == 0); // 新增：被拒绝的落点不清积分。
    target[0] = 1; // 新增：恢复有效会话号。
    robot_control_host_packet(3, target);
    assert(strstr(last_reply, "ACCEPTED final"));
    assert(steer_integral_reset_count == 1); // 新增：受理首个落点时清一次。
    ticks(20);
    assert(standby_count == before_target);
    robot_control_host_packet(3, target); // 新增：重发同一个落点。
    assert(steer_integral_reset_count == 1); // 新增：控制循环和重复落点都不再次清零。
    rc.rc.s[1] = RC_SW_MID;
    ticks(20);
    assert(g_auto_route.mode == 1 && standby_count == before_target);
    puts("vision standby angle applies only while waiting for the first target");
}

static void test_vision(void)
{
    vision = 1;
    rc.rc.s[0] = rc.rc.s[1] = RC_SW_UP;
    robot_control_init(); robot_control_start();
    send_coordinate(120, 80);
    ticks(16500);
    assert(g_auto_route.mode == 3 && g_auto_route.odometry_ready);
    rc.rc.s[1] = RC_SW_MID; ticks(20);
    assert(g_auto_route.mode == 1);
    rc.rc.s[1] = RC_SW_UP; ticks(50);
    assert(g_auto_route.mode == 4 && protection);
    assert(g_auto_route.state == AUTO_ROUTE_WAIT_COMMAND); // ignore old USB data
    send_coordinate(120, 80); ticks(1);
    assert(g_position_debug.state == POSITION_MOVING);
    ticks(149);
    assert(g_auto_route.target[0] == -800 && g_auto_route.target[1] == 1200);
    assert(manual_vx > 0 && manual_vy > 0); // forward + left in body frame
    send_coordinate(500, 100); ticks(20);
    assert(g_auto_route.target[0] == -800 && g_auto_route.target[1] == 1200);
    online = 0; ticks(20);
    assert(g_auto_route.mode == 3);
    online = 1; ticks(20);
    assert(g_auto_route.mode == 3); // reconnect must not rearm
    rc.rc.s[0] = RC_SW_MID; ticks(20);
    rc.rc.s[0] = RC_SW_UP; ticks(20);
    assert(g_auto_route.state == AUTO_ROUTE_WAIT_COMMAND);
    send_coordinate(0, 0); ticks(300);
    assert(g_auto_route.state == AUTO_ROUTE_COMPLETE);
    send_coordinate(120, 80); ticks(20);
    assert(g_auto_route.state == AUTO_ROUTE_COMPLETE && manual_vx == 0 && manual_vy == 0);
    rc.rc.s[0] = RC_SW_MID; ticks(20);
    rc.rc.s[0] = RC_SW_UP; ticks(20);
    send_coordinate(INT32_MAX, INT32_MIN); ticks(20);
    assert(g_auto_route.state == AUTO_ROUTE_MOTION_FAULT);
    assert(manual_vx == 0 && manual_vy == 0);
    // A nonzero heading rotates body-relative forward/left into field coordinates.
    rc.rc.s[0] = RC_SW_MID; ticks(20);
    rc.rc.s[0] = RC_SW_UP; ticks(20);
    ops.angle = 90; send_coordinate(20, -80); tick();
    assert(fabsf(g_auto_route.target[0] + 200) < .01f);
    assert(fabsf(g_auto_route.target[1] - 800) < .01f);
    puts("vision: RC arming, stale/repeated commands, body axes, completion, reconnect and bounds passed");
}

static void test_rolling(void)
{
    vision = 1;
    rc.rc.s[0] = RC_SW_MID; rc.rc.s[1] = RC_SW_UP;
    robot_control_init(); robot_control_start(); ticks(16500);
    int32_t request[5] = {42};
    robot_control_host_packet(2, request);
    assert(strstr(last_reply, "POSE 42 "));
    int32_t target[5] = {1, 1, 1200, 800, 0};
    robot_control_host_packet(3,target); assert(strstr(last_reply,"not_armed"));
    rc.rc.s[0]=RC_SW_UP; ticks(20);
    target[0]=99; robot_control_host_packet(3,target); assert(strstr(last_reply,"session_or_sequence"));
    target[0]=1; robot_control_host_packet(3,target); assert(strstr(last_reply,"ACCEPTED early"));
    assert(diagnostic_targets == 1);
    ticks(150);
    assert(diagnostic_samples >= 14 && diagnostic_wheels == diagnostic_samples * 4);
    assert(diagnostic_raw == diagnostic_samples);
    /* A prepared, aligned target can start in the same control cycle. */
    assert(diagnostic_state_mask & (1U << POSITION_MOVING));
    assert(g_auto_route.target[0]==-800 && g_auto_route.target[1]==1200);
    robot_control_host_packet(3,target); assert(strstr(last_reply,"session_or_sequence"));
    target[1]=2; target[2]=7000; target[4]=1;
    robot_control_host_packet(3,target); assert(strstr(last_reply,"bounds"));
    target[2]=2200; robot_control_host_packet(3,target); assert(strstr(last_reply,"correction_jump"));
    target[2]=1400; target[3]=600;
    robot_control_host_packet(3,target); assert(strstr(last_reply,"CORRECTED final"));
    assert(diagnostic_targets == 2);
    assert(g_auto_route.target[0]==-600 && g_auto_route.target[1]==1400);
    assert(!position_controller_faulted());
    target[1]=3; target[2]=1500; robot_control_host_packet(3,target); assert(strstr(last_reply,"locked"));
    rc.rc.s[0]=RC_SW_MID; ticks(20); rc.rc.s[0]=RC_SW_UP; ticks(20);
    robot_control_host_packet(3,target); assert(strstr(last_reply,"session_or_sequence"));
    target[0]=2; target[1]=1; target[2]=target[3]=target[4]=0;
    robot_control_host_packet(3,target); assert(strstr(last_reply,"ACCEPTED early"));
    ticks(1600);
    target[1]=2; target[2]=100; target[4]=1;
    robot_control_host_packet(3,target); assert(strstr(last_reply,"correction_window"));
    assert(g_auto_route.target[1]==0);
    online=0; ticks(20); robot_control_host_packet(3,target); assert(strstr(last_reply,"not_armed"));
    puts("rolling vision: odometry, arming/session/sequence, absolute correction, bounds/window/final lock passed");
}
#if VISION_NO_OPS_RESPONSE_TEST
static void test_response_integration(void)
{
    vision=1;
    rc.rc.s[0]=rc.rc.s[1]=RC_SW_UP;
    robot_control_init(); robot_control_start(); ticks(30);
    assert(g_auto_route.mode==3 && !g_auto_route.ops_ready && !ops.valid && zero_count==0);
    int32_t query[5]={1};
    robot_control_host_packet(2,query);
    assert(strstr(last_reply,"RESPONSE_INFO"));
    rc.rc.s[0]=RC_SW_MID; ticks(2);
    rc.rc.s[0]=RC_SW_UP; ticks(20);
    assert(g_response_test.state==RESPONSE_READY);
    assert(g_auto_route.mode==4 && !g_auto_route.ops_ready);
    send_coordinate(120,80); ticks(2);
    assert(manual_vx==0 && manual_vy==0 && g_response_test.state==RESPONSE_READY);
    int32_t target[5]={g_response_test.session,1,1200,-800,1};
    robot_control_host_packet(3,target);
    assert(strstr(last_reply,"response_test_requires_R"));
    int32_t request[5]={g_response_test.session,1,0,1,0};
    response_steering_error=30;
    robot_control_host_packet(4,request);
    assert(strstr(last_reply,"RESPONSE_RX"));
    ticks(10); assert(g_response_test.state==RESPONSE_ALIGN && manual_vy==0);
    response_steering_error=0; tick();
    assert(g_response_test.state==RESPONSE_DRIVE && protection);
    assert(fabsf(manual_vy-.05f)<.000001f && manual_vx==0 && manual_wz==0);
    uint32_t command_time=g_response_test.command_ms;
    response_rpm=100; ticks(3);
    assert(g_response_test.wheel_mask==15);
    assert(g_response_test.first_ms[0]>command_time);
    robot_control_host_packet(4,request);
    assert(strstr(last_reply,"rearm_required"));
    while (g_response_test.state==RESPONSE_DRIVE) tick();
    assert(now-command_time==RESPONSE_PULSE_MS && manual_vy==0);
    response_rpm=0; ticks(55);
    assert(g_response_test.state==RESPONSE_DONE && g_auto_route.state==AUTO_ROUTE_COMPLETE);
    assert(strstr(last_reply,"RESPONSE_END"));
    rc.rc.s[0]=RC_SW_MID; ticks(2); rc.rc.s[0]=RC_SW_UP; ticks(2);
    request[0]=g_response_test.session;
    robot_control_host_packet(4,request); tick();
    assert(g_response_test.state==RESPONSE_DRIVE);
    online=0; tick();
    assert(g_response_test.fault==RESPONSE_CANCELLED && manual_vy==0);
    online=1; ticks(20); /* Reconnect with both switches up cannot re-arm. */
    assert(g_auto_route.mode==3);
    rc.rc.s[0]=RC_SW_MID; ticks(2); rc.rc.s[0]=RC_SW_UP; ticks(2);
    request[0]=g_response_test.session;
    robot_control_host_packet(4,request); tick();
    response_can_ok=0; tick();
    assert(g_response_test.fault==RESPONSE_CAN_LOST && manual_vy==0);
    response_can_ok=1;
    rc.rc.s[0]=RC_SW_MID; ticks(2); rc.rc.s[0]=RC_SW_UP; ticks(2);
    request[0]=g_response_test.session;
    robot_control_host_packet(4,request); tick();
    response_frames_live=0; ticks(51);
    assert(g_response_test.fault==RESPONSE_CAN_LOST && manual_vy==0);
    assert(!ops.valid && zero_count==0);
    puts("no-OPS robot integration: arming edge, explicit protocol, bounded pulse, per-wheel timing, RC loss and CAN loss passed");
}
#endif

int main(int argc, char **argv)
{
    assert(argc == 2);
#if VISION_NO_OPS_RESPONSE_TEST
    if (!strcmp(argv[1], "response")) { test_response_integration(); return 0; }
#endif
    if (!strcmp(argv[1], "rolling")) { test_rolling(); return 0; }
    if (!strcmp(argv[1], "vision")) { test_vision(); return 0; }
    /* 新增：允许测试脚本单独运行视觉待命用例。 */
    if (!strcmp(argv[1], "standby")) { test_vision_standby(); return 0; }
    if (!strcmp(argv[1], "manual")) { test_manual(); return 0; }
    if (!strcmp(argv[1], "low-gain")) gain=.75f;
    if (!strcmp(argv[1], "half-gain")) gain=.5f;
    stalled = !strcmp(argv[1], "stall");
    if (!strcmp(argv[1], "slow")) accel_limit = 1000;
    boot_and_arm();
    uint32_t start = arm_started, dwell_start[2] = {0};
    uint8_t last_index = 0;
    for (unsigned i=0; i<20000; ++i) {
        tick();
        assert(zero_count == 2); /* No re-zero at the turn-around. */
        assert(y <= 6001 && y >= -1);
        if (!g_auto_route.route_index) assert(command >= -.001f);
        else assert(command <= .001f);
        if (g_auto_route.state == AUTO_ROUTE_DWELL) {
            unsigned k = g_auto_route.route_index;
            assert(k < 2);
            if (!dwell_start[k]) dwell_start[k] = now;
            assert(fabsf(command) < .001f && fabsf(speed) <= MOTION_STOP_SPEED_MM_S);
        }
        if (g_auto_route.route_index != last_index) {
            assert(dwell_start[last_index] && now-dwell_start[last_index] >= 1000);
            last_index = g_auto_route.route_index;
        }
        if (stalled && position_controller_faulted()) break;
        assert(stalled || !position_controller_faulted());
        if (g_auto_route.state == AUTO_ROUTE_COMPLETE) break;
    }
    if (stalled) {
        assert(g_auto_route.state == AUTO_ROUTE_MOTION_FAULT && !g_auto_route.route_index);
        assert(g_position_debug.fault == POSITION_NO_PROGRESS);
        position_fault_snapshot_t saved = g_position_fault;
        assert(saved.controller.fault == POSITION_NO_PROGRESS);
        assert(saved.target_y == 6000 && saved.timestamp_ms > start);
        ticks(2500);
        position_fault_snapshot_t after = g_position_fault;
        assert(memcmp(&saved, &after, sizeof saved) == 0);
        assert(command == 0 && g_auto_route.route_index == 0);
        rc.rc.s[0] = RC_SW_MID; ticks(50);
        after = g_position_fault;
        assert(memcmp(&saved, &after, sizeof saved) == 0);
        /* Only explicit auto re-arm clears the frozen first-fault evidence. */
        rc.rc.s[0] = RC_SW_DOWN; tick();
        assert(g_position_fault.controller.fault == POSITION_OK);
        assert(g_auto_route.state == AUTO_ROUTE_ZEROING);
        puts("route stall: fault latched, no return, snapshot survives braking/disable; explicit re-arm resets");
    } else {
        assert(g_auto_route.state == AUTO_ROUTE_COMPLETE && g_auto_route.route_index == 2);
        assert(fabsf(y) <= MOTION_POSITION_TOL_MM && fabsf(speed) <= MOTION_STOP_SPEED_MM_S);
        assert(fabsf(g_auto_route.arrival[0][1]-6000) <= MOTION_POSITION_TOL_MM);
        assert(fabsf(g_auto_route.arrival[1][1]) <= MOTION_POSITION_TOL_MM);
        assert(presteer_count == 2);
        if (gain==.75f) assert(peak>=2900);
        if (gain==.5f) assert(peak>=2800);
        float final_y = y;
        ticks(1500);
        assert(command == 0 && g_auto_route.state == AUTO_ROUTE_COMPLETE);
        printf("route %s: 6m out/dwell/back/dwell complete, %ums, endpoint %.2f, final %.2f mm, peak %.0f mm/s\n",
               argv[1], now-start-1500, g_auto_route.arrival[0][1], final_y, peak);
    }
}
