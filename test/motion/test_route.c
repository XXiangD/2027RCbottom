/* Run actual robot_control + position_controller; only I/O and the plant are
 * mocked. Each CLI scenario starts a new process (production boot state). */
#include "robot_control.h"
#include "position_controller.h"
#include "motion_config.h"
#include "remote_control.h"
#include "ops_positioning.h"
#include "swerve_chassis.h"
#include "led_indicator.h"
#include "imu_filter.h"
#include "host_comm.h"
#include "scheduler.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

/* HAL tick starts before the scheduler, as on the actual board. */
static uint32_t now = 4000, zero_count, presteer_count, arm_started;
static RC_ctrl_t rc;
static uint8_t online = 1, stalled, manual, drive_limited;
static ops_position_t ops;
volatile ops_link_stats_t g_ops_link;
static float y, speed, command, accel_limit = 4000, peak;
static uint8_t reset_pending, protection;
static uint32_t presteer_start;
static float drive_scale=1, gain=1, manual_vx, manual_vy, manual_wz;

uint32_t HAL_GetTick(void) { return now; }
int HAL_GPIO_ReadPin(void *p, uint16_t n) { (void)p; (void)n; return 0; }
void can_filter_init(void) {}
void remote_control_init(void) {}
const RC_ctrl_t *get_remote_control_point(void) { return &rc; }
uint8_t remote_control_is_online(void) { return online; }
void ops_positioning_init(void) {}
void ops_positioning_poll(void) {}
void ops_copy_position(ops_position_t *p) { *p = ops; }
HAL_StatusTypeDef ops_reset_position(void)
{
    assert(fabsf(speed) <= MOTION_STOP_SPEED_MM_S);
    reset_pending = 1;
    ++zero_count;
    return HAL_OK;
}
void swerve_chassis_init(void) {}
void swerve_chassis_set_auto_protection(uint8_t enabled, uint32_t t)
{ (void)t; protection = enabled; }
uint8_t swerve_chassis_feedback_ready(uint32_t t) { (void)t; return 1; }
uint8_t swerve_chassis_drive_limited(void) { return drive_limited; }
uint8_t swerve_chassis_prepare_translation(float vx, float vy)
{
    assert(fabsf(vy) < .001f);
    assert(g_auto_route.route_index < 2);
    assert(g_auto_route.route_index ? vx < 0 : vx > 0);
    command = 0;
    if (!presteer_start) { presteer_start = now; ++presteer_count; }
    return now - presteer_start >= 30;
}
void swerve_chassis_set_velocity(float vx, float vy, float wz)
{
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
void swerve_chassis_home(void) { command = 0; }
void swerve_chassis_set_drive_scale(float scale) { drive_scale=scale; }
void swerve_chassis_update(void) {}
void led_init(void) {}
void led_set_init(void) {}
void led_set_running(void) {}
void led_update(uint32_t t) { (void)t; }
void sched_tick(uint32_t t) { (void)t; }
void process_uart_queue(void) {}
void uart_queue_send(const char *p, uint16_t n) { (void)p; (void)n; }
void kalman_filter_accel(float a, float *v, float *b, int axis)
{ (void)a; (void)v; (void)b; (void)axis; }

static void tick(void)
{
    ++now;
    if (now % 10 == 0) {
        if (reset_pending) { y = 0; reset_pending = 0; }
        ops = (ops_position_t){.y=y, .sample_ms=now, .sequence=++g_ops_link.frames, .valid=1};
    }
    robot_control_tick(now - 4000);
    float dv = (gain*command-speed) * .001f/.08f;
    float limit = (speed*dv >= 0 ? accel_limit : 4000) * .001f;
    drive_limited = fabsf(dv) > limit;
    speed += fmaxf(-limit, fminf(limit,dv));
    if (stalled) speed = 0;
    y += speed * .001f;
    peak = fmaxf(peak, fabsf(speed));
}
static void ticks(unsigned n) { while(n--) tick(); }
static void boot_and_arm(void)
{
    /* Down at boot/reconnection must not auto-start, even after OPS is ready. */
    rc.rc.s[0] = RC_SW_DOWN;
    robot_control_init(); robot_control_start();
    ticks(16500);
    assert(g_auto_route.ops_ready && zero_count == 1);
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
            assert(fabsf(manual_vx-sign)<.000001f && fabsf(manual_vy+.5f*sign)<.000001f);
            assert(fabsf(drive_scale-multiplier)<.000001f);
        }
    }
    rc.rc.ch[0]=10;tick();assert(manual_wz==0);
    rc.rc.ch[0]=0;tick();assert(manual_wz==0);
    puts("manual yaw swapped both ways; translation, deadband and scale 0/1/2 unchanged");
}

int main(int argc, char **argv)
{
    assert(argc == 2);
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
