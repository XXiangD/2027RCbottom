/**
  ******************************************************************************
  * @file    swerve_chassis.c
  * @brief   舵轮底盘实现
  ******************************************************************************
  */
#include "swerve_chassis.h"
#include "swerve_module.h"
#include "CAN_receive.h"
#include "vision_launch.h"
#include <math.h>

#define DRIVE_MAX_RPM      6000.0f   // M3508 额定：输出轴约 469 rpm，转子约 8900 rpm

/* 接入的模组掩码：bit i = 模组 i+1 */
#define ACTIVE_MODULES     0x0FU

/* 各模组相对底盘中心的方向(单位向量，x 前 y 左)。
 * 实车布局(从车后往前看)：1 右后，2 左后，3 左前，4 右前，CAN ID 与序号对应。 */
static const float module_pos[SWERVE_MODULE_COUNT][2] = {
    {-0.7071f, -0.7071f },   // 模组1 右后
    {-0.7071f,  0.7071f },   // 模组2 左后
    { 0.7071f,  0.7071f },   // 模组3 左前
    { 0.7071f, -0.7071f },   // 模组4 右前
};

static float s_drive_scale = 1.0f;   // 速度倍率，由遥控右摇杆前后控制 [0, 2]

static int module_active(uint8_t i)
{
    return (ACTIVE_MODULES >> i) & 1U;
}

void swerve_chassis_set_auto_protection(uint8_t enabled, uint32_t now_ms)
{
    static uint32_t last_ms;
    uint32_t elapsed = now_ms - last_ms;
    last_ms = now_ms;
    swerve_module_set_auto_protection(enabled, elapsed * 0.001f);
}

uint8_t swerve_chassis_feedback_ready(uint32_t now_ms)
{
    for (uint8_t i = 0; i < SWERVE_MODULE_COUNT; ++i) {
        if (!module_active(i)) continue;
        const motor_measure_t *d = get_chassis_motor_measure_point(i);
        const motor_measure_t *s = get_swerve_steer_motor_measure_point(i);
        if (!d->rx_cnt || !s->rx_cnt || now_ms - d->last_rx_ms > 50U ||
            now_ms - s->last_rx_ms > 50U) return 0;
    }
    return 1;
}

uint8_t swerve_chassis_prepare_translation(float vx, float vy)
{
    if (hypotf(vx, vy) < 1.0f) {
        swerve_chassis_set_velocity(0, 0, 0);
        return 1;
    }
    float angle = atan2f(vy, vx);
    for (uint8_t i = 0; i < SWERVE_MODULE_COUNT; ++i) {
        if (module_active(i)) swerve_module_set_target(i, angle, 0.0f);
    }
    return swerve_chassis_steering_ready(0);
}

float swerve_chassis_steering_error_deg(void)
{
    float worst = 0.0f;
    for (uint8_t i = 0; i < SWERVE_MODULE_COUNT; ++i) {
        if (!module_active(i)) continue;
        const swerve_module_state_t *m = swerve_module_get_state(i);
        if (!vision_launch_finite(m->target_angle) || !vision_launch_finite(m->angle)) return 180.0f;
        float e = remainderf(m->target_angle - m->angle, 6.283185307f);
        if (!vision_launch_finite(e)) return 180.0f;
        worst = fmaxf(worst, fabsf(e) * 57.2957795f);
    }
    return worst;
}

uint8_t swerve_chassis_steering_ready(uint8_t coarse)
{
    return swerve_chassis_steering_error_deg() <= (coarse ? 15.0f : 5.0f);
}

void swerve_chassis_init(void)
{
    for (uint8_t i = 0; i < SWERVE_MODULE_COUNT; i++) {
        swerve_module_init(i);
    }
}

void swerve_chassis_set_velocity(float vx, float vy, float wz)
{
    float wheel_vx[SWERVE_MODULE_COUNT];
    float wheel_vy[SWERVE_MODULE_COUNT];
    float max_mag = 1.0f;

    /* 轮速矢量 = 平移 + wz × r */
    for (uint8_t i = 0; i < SWERVE_MODULE_COUNT; i++) {
        wheel_vx[i] = vx - wz * module_pos[i][1];
        wheel_vy[i] = vy + wz * module_pos[i][0];
        float mag = sqrtf(wheel_vx[i] * wheel_vx[i] + wheel_vy[i] * wheel_vy[i]);
        if (mag > max_mag) {
            max_mag = mag;
        }
    }

    for (uint8_t i = 0; i < SWERVE_MODULE_COUNT; i++) {
        if (!module_active(i)) {
            continue;
        }
        float mag = sqrtf(wheel_vx[i] * wheel_vx[i] + wheel_vy[i] * wheel_vy[i]) / max_mag;
        const swerve_module_state_t *m = swerve_module_get_state(i);

        if (mag < 1e-3f) {
            /* 无运动指令：舵向保持，轮子停 */
            swerve_module_set_target(i, m->target_angle, 0.0f);
        } else {
            swerve_module_set_target(i, atan2f(wheel_vy[i], wheel_vx[i]),
                                     mag * DRIVE_MAX_RPM * s_drive_scale);
        }
    }
}

void swerve_chassis_set_drive_scale(float scale)
{
    if (scale < 0.0f) { scale = 0.0f; }
    if (scale > 2.0f) { scale = 2.0f; }
    s_drive_scale = scale;
}

/* 替换：四轮循环原先逐轮回 0°，现在向所有启用模组下发指定舵角和零驱动目标。 */
void swerve_chassis_set_stationary_angle(float angle_rad)
{
    for (uint8_t i = 0; i < SWERVE_MODULE_COUNT; i++) {
        if (module_active(i)) {
            swerve_module_set_stationary_angle(i, angle_rad);
        }
    }
}

// 自动视觉待命舵角改为 +45° 时替换的原四轮回零实现：
// void swerve_chassis_home(void)
// {
//     /* 舵向强制归零(前侧朝前)、驱动停；上电及失能期间调用 */
//     for (uint8_t i = 0; i < SWERVE_MODULE_COUNT; i++) {
//         if (module_active(i)) {
//             swerve_module_home(i);
//         }
//     }
// }
/* 回零入口保留，原先在此逐轮回零，现在复用固定舵角接口并传入 0。 */
void swerve_chassis_home(void)
{
    swerve_chassis_set_stationary_angle(0.0f);
}

/* 新增（视觉首落点清积分）：让各轮以相同的积分起点转向落点。 */
void swerve_chassis_reset_steer_integrals(void)
{
    for (uint8_t i = 0; i < SWERVE_MODULE_COUNT; ++i) { // 遍历舵轮模组。
        if (module_active(i)) { // 仅处理已启用的模组。
            swerve_module_reset_steer_integral(i); // 清零该轮的舵向速度环积分。
        }
    }
}

void swerve_chassis_stop(void)
{
    for (uint8_t i = 0; i < SWERVE_MODULE_COUNT; i++) {
        swerve_module_stop(i);
    }
}

void swerve_chassis_update(void)
{
    int16_t drive[SWERVE_MODULE_COUNT] = {0};
    int16_t steer[SWERVE_MODULE_COUNT] = {0};

    for (uint8_t i = 0; i < SWERVE_MODULE_COUNT; i++) {
        if (!module_active(i)) {
            continue;
        }
        swerve_module_update(i);
        const swerve_module_state_t *m = swerve_module_get_state(i);
        drive[i] = m->drive_output;
        steer[i] = m->steer_output;
    }

    CAN_cmd_chassis(drive[0], drive[1], drive[2], drive[3]);  /* 驱动轮 M3508，CAN1 0x200 */
    CAN_cmd_steer(steer[0], steer[1], steer[2], steer[3]);    /* 转向 GM6020，CAN2 0x1FF */
}

/* Previous control tick: conservative OR, not a measured wheel-slip flag. */
uint8_t swerve_chassis_drive_limited(void)
{
    for (uint8_t i = 0; i < SWERVE_MODULE_COUNT; ++i) {
        const swerve_module_state_t *m = swerve_module_get_state(i);
        if (module_active(i) && m && m->enabled && m->drive_limited) return 1;
    }
    return 0;
}
