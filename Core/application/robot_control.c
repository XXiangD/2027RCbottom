/**
  ******************************************************************************
  * @file    robot_control.c
  * @brief   主控制链、状态机、遥测和外部触发处理
  *
  *   robot_control_tick() 每个 1kHz 节拍更新遥控、编码器/IMU 里程计和底盘控制。
  ******************************************************************************
  */
#include "robot_control.h"

#include "main.h"
#include "bsp_can.h"
#include "scheduler.h"
#include "remote_control.h"
#include "BMI088driver.h"
#include "led_indicator.h"
#include "imu_filter.h"
#include "host_comm.h"
#include "swerve_chassis.h"
#include "swerve_module.h"
#include "chassis_odometry.h"
#include "position_controller.h"
#include "motion_config.h"
#include "diagnostic_event.h"
#include "response_test.h"
#if VISION_NO_OPS_RESPONSE_TEST
#include "CAN_receive.h"
#endif

#include <math.h>
#include <stdio.h>
#include <string.h>

#define DEBUG_PERIOD_MS        20U       // 调试快照周期(ms)，20=50Hz
#define RC_CH_MAX              660.0f    // 遥控通道归一化满量程
#define RC_DEADZONE            0.05f     // 摇杆死区(归一化)，5%

// 遥控四通道归一化结果。DJI 通道定义：
//   ch[0] 右摇杆左右  ch[1] 右摇杆前后  ch[2] 左摇杆左右  ch[3] 左摇杆前后
typedef struct {
    float rx;    // 右摇杆左右，右推为正 → 底盘旋转(wz)
    float lx;    // 左摇杆左右，右推为正 → 左右平移(vy)
    float ly;    // 左摇杆前后，前推为正 → 前进后退(vx)
    float speed; // 右摇杆前后，前推为正，无死区 → 速度倍率 [0, 2]
} remote_input_t;

static const RC_ctrl_t *rc_ctrl_point;               // 遥控器数据指针
static uint32_t current_time_stamp;

// 1=遥控、2=自动路线、3=失能、4=视觉相对位移。自动模式均需拨杆边沿使能。
static int control_mode = 3;
static char rc_sw_last, rc_left_last;
static uint32_t vision_frame_at_entry;
static int32_t vision_session, vision_sequence;
static uint8_t vision_stream, vision_final;
static uint32_t vision_started_ms;
static float vision_first_x, vision_first_y;
static uint8_t diagnostic_steering = 2; /* 0/1 during pre-steer, 2 = not checked */
#define VISION_CORRECTION_WINDOW_MS 1500U
#define VISION_MAX_CORRECTION_MM 800.0f
#define VISION_COMMAND_MAX_AGE_MS 250U
static uint8_t rc_online_last;

#if VISION_NO_OPS_RESPONSE_TEST
static uint8_t response_sent_command, response_sent_wheels, response_sent_end;

static response_feedback_t response_feedback(void)
{
    /* Keep HAL time and all CAN snapshots in one short observation window.
     * Otherwise an RX IRQ across a millisecond boundary can look "future". */
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint32_t now = HAL_GetTick();
    response_feedback_t f = {.valid=swerve_chassis_feedback_ready(now),
        .steering_error_deg=swerve_chassis_steering_error_deg()};
    for (uint8_t i = 0; i < 4; ++i) {
        motor_measure_t motor = {0};
        if (!CAN_copy_drive_feedback(i, &motor) || !motor.rx_cnt ||
            now - motor.last_rx_ms > 50U) f.valid = 0;
        f.rpm[i] = motor.speed_rpm;
        f.count[i] = motor.rx_cnt;
        f.rx_ms[i] = motor.last_rx_ms;
    }
    __set_PRIMASK(mask);
    return f;
}
static void response_reports(void)
{
    char line[128];
    if (g_response_test.commanded && !response_sent_command) {
        int n = snprintf(line, sizeof(line), "RESPONSE_CMD %ld %ld %lu\r\n",
            (long)g_response_test.session, (long)g_response_test.id,
            (unsigned long)g_response_test.command_ms);
        uart_queue_send(line, (uint16_t)n);
        response_sent_command = 1;
    }
    for (unsigned i = 0; i < 4; ++i) {
        if ((g_response_test.wheel_mask & (1U << i)) && !(response_sent_wheels & (1U << i))) {
            int n = snprintf(line, sizeof(line), "RESPONSE_WHEEL %ld %ld %u %lu %lu %lu\r\n",
                (long)g_response_test.session, (long)g_response_test.id, i,
                (unsigned long)g_response_test.first_ms[i],
                (unsigned long)g_response_test.confirm_ms[i],
                (unsigned long)g_response_test.observed_ms[i]);
            uart_queue_send(line, (uint16_t)n);
            response_sent_wheels |= (uint8_t)(1U << i);
        }
    }
    if (!response_sent_end && (g_response_test.state == RESPONSE_DONE ||
                              g_response_test.state == RESPONSE_FAULT)) {
        int n = snprintf(line, sizeof(line), "RESPONSE_END %ld %ld %lu %u %u %u %lu\r\n",
            (long)g_response_test.session, (long)g_response_test.id,
            (unsigned long)HAL_GetTick(), (unsigned)g_response_test.state,
            g_response_test.wheel_mask, (unsigned)g_response_test.fault,
            (unsigned long)g_host_comm.tx_dropped);
        uart_queue_send(line, (uint16_t)n);
        response_sent_end = 1;
    }
}
static void response_chassis_update(void)
{
    /* Set the intended steering target BEFORE measuring its error. */
    if (g_response_test.state == RESPONSE_ALIGN)
        swerve_chassis_prepare_translation(g_response_test.forward * 100.0f,
                                           g_response_test.left * 100.0f);
    response_feedback_t feedback = response_feedback();
    response_output_t out = response_test_update(&feedback, HAL_GetTick());
    swerve_chassis_set_drive_scale(1.0f);
    if (out.cut) swerve_chassis_stop();
    else if (!out.presteer)
        swerve_chassis_set_velocity(out.forward * out.speed, out.left * out.speed, 0.0f);
    if (g_response_test.state == RESPONSE_DONE) g_auto_route.state = AUTO_ROUTE_COMPLETE;
    if (g_response_test.state == RESPONSE_FAULT) g_auto_route.state = AUTO_ROUTE_MOTION_FAULT;
}
#endif
#define AUTO_REZERO_TIMEOUT_MS 3000U
static uint8_t odom_ready;
static uint8_t imu_ready;
static uint32_t auto_rezero_enter_ms;
static chassis_pose_t rezero_previous;
static uint32_t rezero_stationary_since;
static uint8_t rezero_have_sample, rezero_stationary;

// 里程计坐标：X 右、Y 前，单位 mm / 度，与原 AGX/USB 坐标帧一致。
// 每次拨入自动，当前位置重新定义为 (0,0,0)。
// 6m 直线往返；每端停稳后驻留 1s。起点前方必须留出整段空间和缓冲。
#define ROUTE_DWELL_MS         1000U
static const float route[][3] = {
    {    0.0f, MOTION_ROUTE_FORWARD_MM, 0.0f },
    {    0.0f,    0.0f, 0.0f },
};
#define ROUTE_LEN (sizeof(route) / sizeof(route[0]))
_Static_assert(ROUTE_LEN == AUTO_ROUTE_POINT_COUNT, "route debug size mismatch");
static uint32_t route_reached_ms;
static uint32_t route_start_ms;
volatile auto_route_debug_t g_auto_route;

// BMI088 读数与加速度滤波
static fp32 accel[3];
static fp32 gyro[3], temp;
static float accel_true[3], accel_bias[3];

static void route_set_target(void)
{
    uint8_t index = g_auto_route.route_index;
    for (uint8_t axis = 0; axis < 3; ++axis) {
        g_auto_route.target[axis] = route[index][axis];
    }
    // 仅停稳锁定后接受下一段目标；运动中换目标会锁定故障。
    position_controller_set_target(route[index][0], route[index][1], route[index][2]);
}

static void route_start(void)
{
    g_auto_route.route_index = 0;
    g_auto_route.state = AUTO_ROUTE_MOVING;
    route_start_ms = current_time_stamp;
    route_set_target();
}

static void auto_mode_enter(void)
{
    auto_route_debug_t empty = {0};
    g_auto_route = empty;
    g_auto_route.state = AUTO_ROUTE_ZEROING;
    auto_rezero_enter_ms = current_time_stamp;
    rezero_have_sample = rezero_stationary = 0;
    position_controller_reset();
}

// 摇杆死区：|归一化值| < 5% 视为 0，消除摇杆中位抖动
static float apply_deadzone(float value)
{
    return (fabsf(value) < RC_DEADZONE) ? 0.0f : value;  // fabsf：单精度，避免热路径双精度提升
}

// 读取遥控四通道并归一化(/660)。
//   运动三轴(平移/旋转)套死区；速度倍率轴(右摇杆前后)无死区，保持线性。
// 遥控掉线(指针为 NULL)时返回 0，调用方据此跳过本拍底盘更新。
static int read_remote_input(remote_input_t *input)
{
    if (rc_ctrl_point == NULL) {
        return 0;
    }

    input->rx    = apply_deadzone((float)rc_ctrl_point->rc.ch[0] / RC_CH_MAX);
    input->speed =            (float)rc_ctrl_point->rc.ch[1] / RC_CH_MAX;  // 无死区
    input->lx    = apply_deadzone((float)rc_ctrl_point->rc.ch[2] / RC_CH_MAX);
    input->ly    = apply_deadzone((float)rc_ctrl_point->rc.ch[3] / RC_CH_MAX);

    return 1;
}

// IMU 读取（BMI088，SPI1）
static void imu_update(void)
{
#ifndef SKIP_BMI088
    if (imu_ready) BMI088_read(gyro, accel, &temp);
#endif
}

// 遥控器读取 + 模式选择（右拨杆 s[0]，边沿触发）
static void remote_update(void)
{
    rc_ctrl_point = get_remote_control_point();

    // 遥控掉线：rc_ctrl 会停在最后一帧的值，必须主动停车
    if (!remote_control_is_online()) {
        rc_online_last = 0;
        control_mode = 3;
        if (g_auto_route.state != AUTO_ROUTE_COMPLETE &&
            g_auto_route.state != AUTO_ROUTE_ZERO_FAILED) {
            g_auto_route.state = AUTO_ROUTE_IDLE;
        }
        return;
    }

    char s = rc_ctrl_point->rc.s[0];
    char left = rc_ctrl_point->rc.s[1];
    // 上电/重连时两拨杆都在上档也不自动起步，必须重新拨入。
    if (!rc_online_last) {
        rc_online_last = 1;
        rc_sw_last = s;
        rc_left_last = left;
        control_mode = (s == RC_SW_UP && left != RC_SW_UP) ? 1 : 3;
        return;
    }

    uint8_t right_changed = s != rc_sw_last;
    uint8_t left_changed = left != rc_left_last;
    if (right_changed || (s == RC_SW_UP && left_changed)) {
        g_auto_route.state = AUTO_ROUTE_IDLE;
        if (s == RC_SW_UP && left == RC_SW_UP) {
            control_mode = 3;
            if (odom_ready || VISION_NO_OPS_RESPONSE_TEST) {
                position_controller_reset();
                position_controller_use_vision_profile();
                vision_frame_at_entry = g_host_comm.valid_lines;
                vision_session = vision_session == INT32_MAX ? 1 : vision_session + 1;
                vision_sequence = 0;
                vision_stream = vision_final = 0;
                g_auto_route.state = AUTO_ROUTE_WAIT_COMMAND;
                control_mode = 4;
#if VISION_NO_OPS_RESPONSE_TEST
                response_test_arm(vision_session);
                response_sent_command = response_sent_wheels = response_sent_end = 0;
#endif
            }
        } else if (s == RC_SW_UP) {
            control_mode = 1;
        } else if (s == RC_SW_DOWN && odom_ready) {
            auto_mode_enter();
            control_mode = 2;
        } else {
            control_mode = 3;
        }
    }
    rc_sw_last = s;
    rc_left_last = left;
}

// mode 1：遥控舵轮底盘
//   左摇杆前后(ch[3]) -> 反向前后(vx)：前推后退，后拉前进
//   左摇杆左右(ch[2]) -> 反向左右平移(vy)，右推为正
//   右摇杆左右(ch[0]) -> 底盘旋转(wz)
//   右摇杆前后(ch[1]) -> 速度倍率，最前=200% 最后=0%，无死区线性
static void manual_chassis_update(void)
{
    remote_input_t input;

    if (!read_remote_input(&input)) {
        return;
    }

    /* 速度倍率：右摇杆前后 [-1,1] → [0,2]，摇杆回中=100%，最前=200%，最后=0% */
    float speed_mult = input.speed + 1.0f;

    swerve_chassis_set_drive_scale(speed_mult);
    /* The drive polarity map was corrected against physical wheel direction.
     * Negate all RC axes here to preserve the established manual response. */
    swerve_chassis_set_velocity(input.ly, -input.lx, input.rx);
}

// 规划器确认位置与速度都达标后，再驻留 ROUTE_DWELL_MS。
static void route_update(const chassis_pose_t *pos)
{
    if (!position_controller_reached()) {
        g_auto_route.state = AUTO_ROUTE_MOVING;
        return;
    }
    if (g_auto_route.state != AUTO_ROUTE_DWELL) {
        route_reached_ms = current_time_stamp;
        g_auto_route.state = AUTO_ROUTE_DWELL;
    }
    if (current_time_stamp - route_reached_ms < ROUTE_DWELL_MS) {
        return;
    }

    uint8_t index = g_auto_route.route_index;
    g_auto_route.arrival[index][0] = pos->x;
    g_auto_route.arrival[index][1] = pos->y;
    g_auto_route.arrival[index][2] = pos->angle;
    g_auto_route.arrival_ms[index] = current_time_stamp - route_start_ms;
    g_auto_route.route_index++;
    if (g_auto_route.route_index < ROUTE_LEN) {
        route_set_target();
        g_auto_route.state = AUTO_ROUTE_MOVING;
    } else {
        g_auto_route.state = AUTO_ROUTE_COMPLETE;
    }
}

static void auto_chassis_update(void)
{
    chassis_pose_t pos;
    chassis_odometry_copy(&pos);

    if (g_auto_route.state == AUTO_ROUTE_ZEROING) {
        swerve_chassis_set_velocity(0.0f, 0.0f, 0.0f);
        /* Don't redefine the origin while the chassis is still sliding. */
        if (pos.valid && (!rezero_have_sample || pos.sequence != rezero_previous.sequence)) {
            uint32_t sample_dt = pos.sample_ms - rezero_previous.sample_ms;
            float speed = sample_dt && rezero_have_sample ?
                hypotf(pos.x - rezero_previous.x, pos.y - rezero_previous.y) * 1000.0f / sample_dt :
                MOTION_STOP_SPEED_MM_S + 1.0f;
            if (speed > MOTION_STOP_SPEED_MM_S || fabsf(pos.angular_rate) > 3.0f)
                rezero_stationary = 0;
            else if (!rezero_stationary) {
                rezero_stationary = 1;
                rezero_stationary_since = current_time_stamp;
            }
            rezero_previous = pos;
            rezero_have_sample = 1;
        }
        if (!pos.valid) rezero_stationary = 0;
        if (rezero_stationary && current_time_stamp - rezero_stationary_since >= 200U &&
            chassis_odometry_zero(HAL_GetTick())) {
            route_start();
        } else if (current_time_stamp - auto_rezero_enter_ms >= AUTO_REZERO_TIMEOUT_MS) {
            // 不能确认编码器/IMU 静止归零就结束本次尝试；重新拨入自动可重试。
            g_auto_route.state = AUTO_ROUTE_ZERO_FAILED;
            control_mode = 3;
        }
        return;
    }
    if (g_auto_route.state == AUTO_ROUTE_COMPLETE) {
        // 本轮结束后锁定停车，直到重新拨入自动，不再因位置漂移起步。
        swerve_chassis_set_velocity(0.0f, 0.0f, 0.0f);
        return;
    }
    /* Fixed auto headroom, paired with controller normalization; never inherit
     * RC scale. The physical cruise target remains MOTION_CRUISE_MM_S. */
    swerve_chassis_set_drive_scale(MOTION_AUTO_DRIVE_SCALE);
    position_feedback_t feedback = {
        .x = pos.x, .y = pos.y, .angle = pos.angle,
        .angular_rate = pos.angular_rate,
        .sample_ms = pos.sample_ms, .sequence = pos.sequence, .valid = pos.valid
    };
    feedback.actuators_valid = swerve_chassis_feedback_ready(HAL_GetTick());
    feedback.steering_ready = 1;
    feedback.drive_limited = swerve_chassis_drive_limited();
    if (g_position_debug.state == POSITION_WAIT_FEEDBACK) {
        float dx = g_auto_route.target[0] - pos.x;
        float dy = g_auto_route.target[1] - pos.y;
        float h = MOTION_ANGLE_SIGN * pos.angle * 0.01745329252f;
        feedback.steering_ready = swerve_chassis_prepare_translation(
            -dx * sinf(h) + dy * cosf(h), -dx * cosf(h) - dy * sinf(h));
        diagnostic_steering = feedback.steering_ready;
    }
    if (control_mode == 4) {
        feedback.steering_error_deg = swerve_chassis_steering_error_deg();
        feedback.steering_ready = feedback.steering_error_deg <= 5.0f;
        feedback.steering_coarse_ready = feedback.steering_error_deg <= 15.0f;
        diagnostic_steering = feedback.steering_ready;
    }
    float vx, vy, wz;
    /* Odometry timestamps use HAL tick, not the separate TIM6 scheduler epoch. */
    position_controller_update(&feedback, HAL_GetTick(), &vx, &vy, &wz);
    if (position_controller_faulted()) g_auto_route.state = AUTO_ROUTE_MOTION_FAULT;
    else if (control_mode == 4) {
        if (position_controller_reached()) {
            g_auto_route.state = AUTO_ROUTE_COMPLETE;
            static const char done[] = "VISION DONE\r\n";
            uart_queue_send(done, sizeof(done) - 1U);
        }
    } else route_update(&pos);
    /* Do not overwrite the zero-speed pre-steer target while still waiting. */
    if (g_position_debug.state != POSITION_WAIT_FEEDBACK)
        swerve_chassis_set_velocity(vx, vy, wz);
}

/* 传统两数协议每次拨入只执行一条；绝对坐标修正经独立的 T 处理入口。
 * 主控制与 CDC_Poll_FS 都在 main 前台运行，读取坐标不会与解析并发。 */
static void vision_chassis_update(void)
{
#if VISION_NO_OPS_RESPONSE_TEST
    response_chassis_update();
    return;
#endif
    if (g_auto_route.state == AUTO_ROUTE_WAIT_COMMAND) {
        /* 替换：原先给整车零速度并沿用目标舵角。现在驱动目标仍为零，
         * 四轮使用配置中的视觉待命舵角。接口使用弧度，因此先把角度换算成弧度。 */
        // 自动视觉待命舵角改为 +45° 时停用的原调用：
        // swerve_chassis_set_velocity(0.0f, 0.0f, 0.0f);
        swerve_chassis_set_stationary_angle(MOTION_VISION_STANDBY_STEER_DEG * 0.01745329252f);
        chassis_pose_t pos;
        chassis_odometry_copy(&pos);
        uint32_t now = HAL_GetTick();
        position_feedback_t idle_feedback = {
            .x=pos.x, .y=pos.y, .angle=pos.angle, .angular_rate=pos.angular_rate,
            .sample_ms=pos.sample_ms, .sequence=pos.sequence, .valid=pos.valid,
            .actuators_valid=swerve_chassis_feedback_ready(now)
        };
        position_controller_prepare(&idle_feedback, now);
        if (g_host_comm.valid_lines == vision_frame_at_entry) return;
        vision_frame_at_entry = g_host_comm.valid_lines;
        if (now - g_host_comm.last_frame_ms > VISION_COMMAND_MAX_AGE_MS ||
            !pos.valid || now - pos.sample_ms > MOTION_FEEDBACK_TIMEOUT_MS) return;

        // 输入单位 cm：第一值前为正，第二值左为正；里程计坐标为右/前，单位mm。
        float forward = (float)uart_y * 10.0f;
        float left = (float)uart_x * 10.0f;
        float h = MOTION_ANGLE_SIGN * pos.angle * 0.01745329252f;
        float x = pos.x - left * cosf(h) - forward * sinf(h);
        float y = pos.y - left * sinf(h) + forward * cosf(h);
        g_auto_route.target[0] = x;
        g_auto_route.target[1] = y;
        g_auto_route.target[2] = pos.angle;
        position_controller_set_target(x, y, pos.angle);
        if (!position_controller_faulted()) { // 新增（视觉首落点清积分）：旧协议目标校验通过后才清零。
            swerve_chassis_reset_steer_integrals(); // 从待命切到首个相对落点，四轮只清一次。
        }
        vision_final = 1; /* Legacy relative command is still one-shot. */
        g_auto_route.state = AUTO_ROUTE_MOVING;
        const char *reply = position_controller_faulted() ?
            "VISION REJECTED\r\n" : "VISION ACCEPTED\r\n";
        uart_queue_send(reply, (uint16_t)strlen(reply));
    }
    auto_chassis_update();
}

void robot_control_host_packet(int kind, const int32_t v[5])
{
#if VISION_NO_OPS_RESPONSE_TEST
    uint32_t response_now = HAL_GetTick();
    char response_line[128];
    const RC_ctrl_t *response_rc = get_remote_control_point();
    uint8_t response_armed = control_mode == 4 && remote_control_is_online() && response_rc &&
        response_rc->rc.s[0] == RC_SW_UP && response_rc->rc.s[1] == RC_SW_UP;
    if (kind == 2) {
        response_feedback_t f = response_feedback();
        uint8_t ready = response_armed && g_response_test.state == RESPONSE_READY && f.valid;
        for (unsigned i = 0; i < 4; ++i)
            if (f.rpm[i] > RESPONSE_STOP_RPM || f.rpm[i] < -RESPONSE_STOP_RPM) ready = 0;
        int n = snprintf(response_line, sizeof(response_line),
            "RESPONSE_INFO %ld %ld %u %u %u %u\r\n", (long)v[0], (long)vision_session,
            ready, (unsigned)g_response_test.state, (unsigned)RESPONSE_RPM, RESPONSE_PULSE_MS);
        uart_queue_send(response_line, (uint16_t)n);
    } else if (kind == 4) {
        response_feedback_t f = response_feedback();
        const char *reason = response_armed ? response_test_start(v[0], v[1], v[2], v[3],
            &f, response_now) : "not_armed";
        int n;
        if (reason) n = snprintf(response_line, sizeof(response_line),
            "RESPONSE_REJECT %ld %ld %s\r\n", (long)v[0], (long)v[1], reason);
        else {
            n = snprintf(response_line, sizeof(response_line), "RESPONSE_RX %ld %ld %lu\r\n",
                (long)v[0], (long)v[1], (unsigned long)response_now);
            g_auto_route.state = AUTO_ROUTE_MOVING;
        }
        uart_queue_send(response_line, (uint16_t)n);
    } else if (kind == 3) {
        int n = snprintf(response_line, sizeof(response_line),
            "TARGET %ld %ld REJECTED response_test_requires_R\r\n", (long)v[0], (long)v[1]);
        uart_queue_send(response_line, (uint16_t)n);
    }
    return;
#else
    if (kind == 4) {
        static const char disabled[] = "RESPONSE_REJECT 0 0 test_disabled\r\n";
        uart_queue_send(disabled, sizeof(disabled) - 1U);
        return;
    }
#endif
    chassis_pose_t pos;
    chassis_odometry_copy(&pos);
    uint32_t now = HAL_GetTick();
    uint32_t age = now - pos.sample_ms;
    uint8_t pose_ready = odom_ready && pos.valid && age <= MOTION_FEEDBACK_TIMEOUT_MS;
    char reply[128];
    if (kind == 2) {
        if (v[0] <= 0) return;
        /* Integer telemetry: local odometry X-right/Y-forward mm, heading millidegrees. */
        int stage = vision_final ? 2 : (vision_stream ? 1 : 0);
        if (vision_stream && now - vision_started_ms > VISION_CORRECTION_WINDOW_MS) stage = 3;
        int n = snprintf(reply, sizeof(reply), "POSE %ld %lu %ld %ld %ld %u %d %ld %d\r\n",
            (long)v[0], (unsigned long)(age > 10000U ? 10000U : age),
            (long)pos.x, (long)pos.y, (long)(pos.angle * 1000.0f),
            pose_ready, control_mode, (long)vision_session, stage);
        uart_queue_send(reply, (uint16_t)n);
        return;
    }
    if (kind != 3) return;
    const char *status = "REJECTED";
    const char *reason = "not_armed";
    /* Absolute coordinates use the existing x-right/y-forward field frame, mm. */
    float x = -(float)v[3], y = (float)v[2];
    const RC_ctrl_t *rc = get_remote_control_point();
    if (control_mode != 4 || !remote_control_is_online() || !rc ||
        rc->rc.s[0] != RC_SW_UP || rc->rc.s[1] != RC_SW_UP) goto reply_target;
    reason = "session_or_sequence";
    if (v[0] != vision_session || v[1] <= vision_sequence || v[1] <= 0) goto reply_target;
    reason = "invalid_or_stale_pose";
    if ((v[4] != 0 && v[4] != 1) || !pose_ready) goto reply_target;
    reason = "bounds";
    if (x < MOTION_FIELD_X_MIN_MM || x > MOTION_FIELD_X_MAX_MM ||
        y < MOTION_FIELD_Y_MIN_MM || y > MOTION_FIELD_Y_MAX_MM) goto reply_target;
    reason = "locked";
    if (vision_final || position_controller_faulted()) goto reply_target;
    if (!vision_stream) {
        if (g_auto_route.state != AUTO_ROUTE_WAIT_COMMAND) goto reply_target;
        position_controller_set_target(x, y, pos.angle);
        if (position_controller_faulted()) goto reply_target;
        swerve_chassis_reset_steer_integrals(); // 新增（视觉首落点清积分）：首个绝对落点受理后、预转舵前清一次。
        vision_stream = 1;
        vision_started_ms = now;
        vision_first_x = x; vision_first_y = y;
        g_auto_route.target[2] = pos.angle;
        status = "ACCEPTED";
    } else {
        reason = "correction_window";
        if (!v[4] || now - vision_started_ms > VISION_CORRECTION_WINDOW_MS) goto reply_target;
        reason = "correction_jump";
        if (hypotf(x - vision_first_x, y - vision_first_y) > VISION_MAX_CORRECTION_MM) goto reply_target;
        reason = "controller";
        if (!position_controller_retarget(x, y, g_auto_route.target[2])) goto reply_target;
        status = "CORRECTED";
    }
    vision_sequence = v[1];
    vision_final = (uint8_t)v[4];
    g_auto_route.target[0] = x; g_auto_route.target[1] = y;
    g_auto_route.state = AUTO_ROUTE_MOVING;
    reason = v[4] ? "final" : "early";
reply_target:
    {
        int n = snprintf(reply, sizeof(reply), "TARGET %ld %ld %s %s\r\n",
                         (long)v[0], (long)v[1], status, reason);
        uart_queue_send(reply, (uint16_t)n);
        if (strcmp(status, "REJECTED") != 0) {
            n = snprintf(reply, sizeof(reply), "DIAG T %ld %lu %ld %s %s %ld %ld\r\n",
                (long)vision_session, (unsigned long)now, (long)vision_sequence,
                status, reason, (long)v[2], (long)v[3]);
            if (n > 0 && n < (int)sizeof(reply)) host_comm_send_diagnostic(reply, (uint16_t)n);
        }
    }
}

/* Read-only, foreground diagnostics. No changes to controller timing/targets.
 * E: session,tick,mode,state,steer(2=unchecked),moving,fault.
 * D: session,tick,cmd,measured,accel,remaining,cap,drive_ref,age,limited,dropped.
 * W: session,tick,module,measured_rpm,target_rpm,current_command,limited.
 * X: session,tick,odometry_x,odometry_y,odometry_sequence. All times use HAL tick. */
static long diagnostic_integer(float value)
{
    if (!isfinite(value)) return 0;
    return (long)fmaxf(-9999999.0f, fminf(9999999.0f, value));
}
/* 新增（四轮对准诊断）：按最短角度计算单轮舵向误差。 */
static long diagnostic_steering_error_mdeg(const swerve_module_state_t *module)
{
    float error_rad = remainderf(module->target_angle - module->angle, 6.283185307f); // 处理跨越 ±180°。
    return diagnostic_integer(fabsf(error_rad) * 57295.7795f); // 上报误差绝对值，单位毫度。
}
static void vision_diagnostics(void)
{
    if (VISION_NO_OPS_RESPONSE_TEST) return;
    static int32_t session = -1;
    static uint32_t last_ms, last_sequence, last_event_ms, last_steer_ms, signature = UINT32_MAX;
    static uint8_t active, moving, moving_frames, capture_started;
    static uint32_t capture_start_ms;
    static uint32_t last_wheel_sample_ms; // 新增（2 ms 轮速复测）：记录上一帧四轮采样时刻。
    uint32_t now = HAL_GetTick();
    if (control_mode != 4 && !active) return;
    if (session != vision_session) {
        session = vision_session;
        signature = UINT32_MAX;
        moving = moving_frames = capture_started = 0;
        last_sequence = UINT32_MAX;
        last_ms = now - 50U;
        last_steer_ms = now - 50U;
    }
    chassis_pose_t p;
    chassis_odometry_copy(&p);
    float speed = hypotf(g_position_debug.measured_vx, g_position_debug.measured_vy);
    if (p.sequence != last_sequence) {
        last_sequence = p.sequence;
        if (control_mode == 4 && g_position_debug.state != POSITION_IDLE &&
            p.valid && now - p.sample_ms <= MOTION_FEEDBACK_TIMEOUT_MS && speed > 50.0f) {
            if (moving_frames < 3) ++moving_frames;
            if (moving_frames == 3) moving = 1;
        } else moving_frames = 0;
    }
    uint32_t sig = (uint32_t)control_mode | ((uint32_t)g_position_debug.state << 4) |
        ((uint32_t)diagnostic_steering << 8) | ((uint32_t)moving << 10) |
        ((uint32_t)g_position_debug.fault << 12);
    char line[128];
    if (diagnostic_event_due(signature, sig, now - last_event_ms)) {
        int n = snprintf(line, sizeof(line), "DIAG E %ld %lu %d %u %u %u %u\r\n",
            (long)session, (unsigned long)now, control_mode, (unsigned)g_position_debug.state,
            diagnostic_steering, moving, (unsigned)g_position_debug.fault);
        if (n > 0 && n < (int)sizeof(line)) host_comm_send_diagnostic(line, (uint16_t)n);
        signature = sig;
        last_event_ms = now;
    }
    active = control_mode == 4;
    if (!active || g_position_debug.state == POSITION_IDLE) return;
    /* A bounded startup burst; arming without a target does not consume it.
     * Retargets do not restart the burst. Unsigned subtraction handles rollover. */
    if (!capture_started) {
        capture_started = 1;
        capture_start_ms = now;
        last_wheel_sample_ms = now - 2U; // 新增（2 ms 轮速复测）：启动窗口立即采第一帧。
    }
    uint8_t fast_capture = now - capture_start_ms < 500U;
    /* 四轮对准诊断版：V 保留原字段，左后误差之后新增右后、左前、右前误差。 */
    if (fast_capture && now - last_wheel_sample_ms >= 2U && // 起步 500 ms 内每 2 ms 采样。
        g_position_debug.state != POSITION_HOLD && g_position_debug.state != POSITION_FAULT) { // 停稳或故障时停止。
        last_wheel_sample_ms = now; // 用实际 HAL tick 记录采样时刻。
        const swerve_module_state_t *rr = swerve_module_get_state(0); // 右后。
        const swerve_module_state_t *rl = swerve_module_get_state(1); // 左后。
        const swerve_module_state_t *fl = swerve_module_get_state(2); // 左前。
        const swerve_module_state_t *fr = swerve_module_get_state(3); // 右前。
        // 四轮对准诊断版替换的旧格式，只含左后误差：
        // int n = snprintf(line, sizeof(line), "DIAG V %ld %lu %ld %ld %ld %ld %ld %ld %ld %ld %ld\r\n",
        int n = snprintf(line, sizeof(line), "DIAG V %ld %lu %ld %ld %ld %ld %ld %ld %ld %ld %ld %ld %ld %ld\r\n", // 仍用一条记录发送。
            (long)session, (unsigned long)now, // 会话号与板端采样时间。
            diagnostic_integer(rr->wheel_speed), diagnostic_integer(rl->wheel_speed), // 后轮反馈 rpm。
            diagnostic_integer(fl->wheel_speed), diagnostic_integer(fr->wheel_speed), // 前轮反馈 rpm。
            diagnostic_integer(rr->effective_speed), diagnostic_integer(rl->effective_speed), // 后轮有效目标 rpm。
            diagnostic_integer(fl->effective_speed), diagnostic_integer(fr->effective_speed), // 前轮有效目标 rpm。
            // 四轮对准诊断版替换的旧左后误差写法：
            // diagnostic_integer(fabsf(remainderf(rl->target_angle - rl->angle, 6.283185307f)) * 57295.7795f));
            diagnostic_steering_error_mdeg(rl), diagnostic_steering_error_mdeg(rr), // 左后保留原位置，随后是右后。
            diagnostic_steering_error_mdeg(fl), diagnostic_steering_error_mdeg(fr)); // 追加左前和右前，单位毫度。
        // 起步诊断：前 60 ms 把左后目标舵速、实际舵速和输出追加到同一帧。
        if (now - capture_start_ms < 60U && n >= 2 && n < (int)sizeof(line)) { // 复用 2 ms 采样时间和 USB 队列槽。
            int body = n - 2; // 从原有 CRLF 前追加诊断字段。
            int added = snprintf(line + body, sizeof(line) - (size_t)body, " %ld %ld %d\r\n", // 依次记录目标、反馈和有符号 CAN 指令。
                diagnostic_integer(rl->steer_speed_ref), diagnostic_integer(rl->steer_speed), (int)rl->steer_output); // 舵速单位 rpm。
            n = added > 0 ? body + added : added; // 合并长度，沿用下方检查。
        }
        if (n > 0 && n < (int)sizeof(line)) host_comm_send_diagnostic(line, (uint16_t)n); // 成帧后入 USB 诊断队列。
    }
    if (now - last_ms < (fast_capture ? 10U : 50U)) {
        /* Offset this five-record burst from D/X/R/W. The diagnostic queue
         * admits only eight records; appending S to the main burst loses data.
         * 20 Hz per module, never on HOLD/FAULT, no increase to queue budget. */
        if (g_position_debug.state != POSITION_HOLD && g_position_debug.state != POSITION_FAULT &&
            now - last_ms >= 5U && now - last_steer_ms >= 50U) {
            last_steer_ms = now;
            int n = snprintf(line, sizeof(line), "DIAG G %ld %lu %u %ld %ld\r\n",
                (long)session, (unsigned long)now, g_position_debug.startup_blockers,
                diagnostic_integer(g_position_debug.raw_speed), diagnostic_integer(p.angular_rate * 1000.0f));
            if (n > 0 && n < (int)sizeof(line)) host_comm_send_diagnostic(line, (uint16_t)n);
            for (uint8_t i = 0; i < 4; ++i) {
                const swerve_module_state_t *m = swerve_module_get_state(i);
                if (!m) continue;
                n = snprintf(line, sizeof(line), "DIAG S %ld %lu %u %ld %ld %d %ld\r\n",
                    (long)session, (unsigned long)now, i,
                    diagnostic_integer(m->steer_speed), diagnostic_integer(m->steer_speed_ref),
                    m->steer_output, diagnostic_integer(m->steer_integral));
                if (n > 0 && n < (int)sizeof(line)) host_comm_send_diagnostic(line, (uint16_t)n);
            }
        }
        return;
    }
    /* Stop periodic logging after HOLD/FAULT; their transitions remain above. */
    if (g_position_debug.state == POSITION_HOLD || g_position_debug.state == POSITION_FAULT) return;
    last_ms = now;
    int n = snprintf(line, sizeof(line), "DIAG D %ld %lu %ld %ld %ld %ld %ld %ld %lu %u %lu\r\n",
        (long)session, (unsigned long)now, diagnostic_integer(g_position_debug.command_speed),
        diagnostic_integer(speed), diagnostic_integer(g_position_debug.command_accel),
        diagnostic_integer(g_position_debug.remaining_mm), diagnostic_integer(g_position_debug.speed_reference_cap_mm_s),
        diagnostic_integer(g_position_debug.drive_reference_mm_s), (unsigned long)(now - p.sample_ms),
        g_position_debug.drive_limited, (unsigned long)g_host_comm.tx_dropped);
    if (n > 0 && n < (int)sizeof(line)) host_comm_send_diagnostic(line, (uint16_t)n);
    n = snprintf(line, sizeof(line), "DIAG X %ld %lu %ld %ld %lu\r\n", (long)session,
        (unsigned long)now, diagnostic_integer(p.x), diagnostic_integer(p.y), (unsigned long)p.sequence);
    if (n > 0 && n < (int)sizeof(line)) host_comm_send_diagnostic(line, (uint16_t)n);
    if (fast_capture) {
        /* Separate record preserves X compatibility. Micrometres are encoding
         * precision, not a claim of physical sensor resolution. */
        n = snprintf(line, sizeof(line), "DIAG R %ld %lu %lu %lu %ld %ld %ld\r\n",
            (long)session, (unsigned long)now, (unsigned long)p.sample_ms,
            (unsigned long)p.sequence, diagnostic_integer(p.x * 1000.0f),
            diagnostic_integer(p.y * 1000.0f), diagnostic_integer(g_position_debug.raw_speed));
        if (n > 0 && n < (int)sizeof(line)) host_comm_send_diagnostic(line, (uint16_t)n);
    }
    if (fast_capture) return; // 2 ms 轮速复测：原起步窗口的四条 W 由一条 V 替代，窗口结束后继续发送 W。
    for (uint8_t i = 0; i < 4; ++i) {
        const swerve_module_state_t *m = swerve_module_get_state(i);
        if (!m) continue;
        n = snprintf(line, sizeof(line), "DIAG W %ld %lu %u %ld %ld %d %u %ld %ld %ld %u\r\n",
            (long)session, (unsigned long)now, i, diagnostic_integer(m->wheel_speed),
            diagnostic_integer(m->target_speed), m->drive_output, m->drive_limited,
            diagnostic_integer(m->angle * 57295.7795f),
            diagnostic_integer(m->target_angle * 57295.7795f),
            diagnostic_integer(m->effective_speed), m->drive_limit_flags);
        if (n > 0 && n < (int)sizeof(line)) host_comm_send_diagnostic(line, (uint16_t)n);

    }
}

// 状态机：按 control_mode 分发底盘目标
static void state_machine_update(void)
{
    if (control_mode == 1) {
        manual_chassis_update();   // 遥控
    } else if (control_mode == 2) {
        auto_chassis_update();     // 自动导航
    } else if (control_mode == 4) {
        vision_chassis_update();    // AGX 相对位移
    } else {
        swerve_chassis_home();     // 失能：舵向回零，等下次使能
    }
}

// 调试数据保存在内存中，不占用外设串口发送文本。
static void debug_update(void)
{
    chassis_pose_t pos;
    chassis_odometry_copy(&pos);
    g_auto_route.mode = (uint8_t)control_mode;
    g_auto_route.odometry_ready = odom_ready;
    g_auto_route.position_valid = pos.valid;
    g_auto_route.position[0] = pos.x;
    g_auto_route.position[1] = pos.y;
    g_auto_route.position[2] = pos.angle;
    for (uint8_t axis = 0; axis < 3; ++axis) {
        g_auto_route.error[axis] = g_auto_route.target[axis] - g_auto_route.position[axis];
    }
    float angle_error = fmodf(g_auto_route.error[2], 360.0f);
    if (angle_error > 180.0f) angle_error -= 360.0f;
    if (angle_error < -180.0f) angle_error += 360.0f;
    g_auto_route.error[2] = angle_error;
}

// 后台任务：LED 状态指示 + UART 发送队列
static void housekeeping(void)
{
    // RGB LED 状态指示（蓝=初始化/绿闪=运行/红绿码=错误），非阻塞由节拍驱动
    led_update(current_time_stamp);

    // 处理 UART 发送队列（内部自检 DMA 空闲后再发）
    process_uart_queue();
}

// 应用层初始化：通信、传感器、CAN、遥控、各路 PID
void robot_control_init(void)
{
    // 时间刻初始化
    current_time_stamp = HAL_GetTick();

    led_init();                         // LED 初始化(熄灭)
    led_set_init();                     // 初始化态
    led_update(0);                      // 立即点亮蓝灯(此时调度器尚未启动)

    // BMI088 失败时保留遥控能力，但里程计自动模式保持未就绪。
#ifndef SKIP_BMI088
    imu_ready = (BMI088_init() == BMI088_NO_ERROR);
#else
    imu_ready = 0;
#endif

    can_filter_init();                  // CAN 过滤器初始化
    remote_control_init();              // 遥控器初始化(USART3 DMA + 空闲中断)

    swerve_chassis_init();              // 舵轮底盘初始化
    chassis_odometry_init();            // 编码器 + IMU 本地里程计
    position_controller_init();         // 位置控制器初始化

}

// 初始化完成。LED 保持蓝色，编码器/IMU 静止归零后转绿闪。
void robot_control_start(void)
{
    led_set_init();
}

/* ============================================================================
 * 主控制节拍：由 TIM6 1kHz 节拍驱动(见 main 的 while(1))。
 * 控制链每拍执行(dt 恒为 1ms)；低频任务按节拍分频 + 相位错开调用。
 * ==========================================================================*/
void robot_control_tick(uint32_t tick_ms)
{
    current_time_stamp = tick_ms;

    /* ---- 1kHz 控制链 ---- */
    imu_update();             // BMI088 读取
    remote_update();          // 遥控器 + 模式选择
#if VISION_NO_OPS_RESPONSE_TEST
    if (control_mode != 4) response_test_cancel();
#endif
    swerve_chassis_set_auto_protection(control_mode == 2 || control_mode == 4, HAL_GetTick());
    diagnostic_steering = 2;
    state_machine_update();   // 状态机 + 舵轮解算
    // 四轮对准诊断版停用左后初调入口：
    // swerve_module_set_vision_presteer(!VISION_NO_OPS_RESPONSE_TEST && control_mode == 4 &&
    //     g_position_debug.state == POSITION_WAIT_FEEDBACK);
    swerve_module_set_presteer_feedforward(!VISION_NO_OPS_RESPONSE_TEST && control_mode == 4 &&
        g_position_debug.state == POSITION_WAIT_FEEDBACK); // 新增（左后预转舵前馈）：只在视觉预转舵期间启用。
    swerve_chassis_update();  // 舵轮底盘更新
#if VISION_NO_OPS_RESPONSE_TEST
    response_reports();
#endif
    uint8_t was_odom_ready = odom_ready;
    chassis_odometry_update(HAL_GetTick(), gyro[2], imu_ready, control_mode == 3);
    odom_ready = chassis_odometry_ready();
    if (!was_odom_ready && odom_ready) led_set_running();
    vision_diagnostics();
    for (uint8_t axis = 0; axis < 3; ++axis) {
        kalman_filter_accel(accel[axis], &accel_true[axis], &accel_bias[axis], axis);
    }

    /* ---- 低频任务：模运算分频 + 相位错开(避开 ==0 拥挤) ---- */
    if (tick_ms % DEBUG_PERIOD_MS == 7U) {   // 50Hz 调试快照
        debug_update();
    }

    sched_tick(tick_ms);      // 扫描到期的延时事件(击球时序等)
    housekeeping();           // LED 心跳 + UART 队列
}

// PB12 外部中断处理(由 main 的 HAL_GPIO_EXTI_Callback 转发)
void robot_control_handle_exti(uint16_t gpio_pin)
{
    if (gpio_pin != GPIO_PIN_12) {
        return;
    }

    static uint32_t last_interrupt_time = 0;
    uint32_t now = HAL_GetTick();
    char temp_buffer[64];

    if (now - last_interrupt_time <= 50U) {   // 消抖处理(50ms)
        return;
    }
    // 注：PH10(蓝灯)现由 led_indicator 模块统一管理，此处不再翻转

    if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_12) == GPIO_PIN_SET) {
        // 上升沿触发：仅记录
        snprintf(temp_buffer, sizeof(temp_buffer),
                 "[INT] PB12 Rising Edge at %lums\r\n", (unsigned long)now);
    } else {
        // 下降沿触发：仅记录(发球已改由遥控左拨杆 s[1] 驱动 striker 状态机)
        snprintf(temp_buffer, sizeof(temp_buffer),
                 "[INT] PB12 Falling Edge at %lums\r\n", (unsigned long)now);
    }

    uart_queue_send(temp_buffer, strlen(temp_buffer));
    last_interrupt_time = now;
}
