/**
  ******************************************************************************
  * @file    swerve_chassis.c
  * @brief   舵轮底盘实现
  ******************************************************************************
  */
#include "swerve_chassis.h"
#include "swerve_module.h"
#include "CAN_receive.h"
#include <math.h>

#define DRIVE_MAX_RPM      3000.0f   // 摇杆满量程对应的 M3508 转子转速(rpm)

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

void swerve_chassis_home(void)
{
    /* 舵向强制归零(前侧朝前)、驱动停；上电及失能期间调用 */
    for (uint8_t i = 0; i < SWERVE_MODULE_COUNT; i++) {
        if (module_active(i)) {
            swerve_module_home(i);
        }
    }
}

void swerve_chassis_set_steer_only(float angle)
{
    for (uint8_t i = 0; i < SWERVE_MODULE_COUNT; i++) {
        if (module_active(i)) {
            swerve_module_set_target(i, angle, 0.0f);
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

    CAN_cmd_chassis(drive[0], drive[1], drive[2], drive[3]);   // CAN1 0x200
    CAN_cmd_gimbal(steer[0], steer[1], steer[2], steer[3]);    // CAN2 0x1FF
}
