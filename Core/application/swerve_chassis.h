/**
  ******************************************************************************
  * @file    swerve_chassis.h
  * @brief   舵轮底盘：运动学逆解 + 四模组 CAN 统一下发
  *
  *   坐标系：x 向前，y 向左，wz 逆时针为正；舵向角 0 = 正前方，逆时针为正。
  *   CAN1 0x200 -> 四个 M3508，CAN2 0x1FF -> 四个 GM6020。
  ******************************************************************************
  */
#ifndef SWERVE_CHASSIS_H
#define SWERVE_CHASSIS_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

void swerve_chassis_init(void);
void swerve_chassis_set_auto_protection(uint8_t enabled, uint32_t now_ms);
uint8_t swerve_chassis_feedback_ready(uint32_t now_ms);
uint8_t swerve_chassis_drive_limited(void);
/* Zero drive speed, point modules along body-frame translation; 1 = aligned. */
uint8_t swerve_chassis_prepare_translation(float vx, float vy);
/* Read current optimized targets without changing wheel commands: 5 or 15 deg. */
uint8_t swerve_chassis_steering_ready(uint8_t coarse);
float swerve_chassis_steering_error_deg(void);

/* 底盘速度(归一化 [-1, 1])：vx 前后，vy 左右(左正)，wz 旋转(逆时针正)。
 * 全为 0 时舵向保持当前角度、轮速为 0。 */
void swerve_chassis_set_velocity(float vx, float vy, float wz);

/* 所有模组失能(输出 0) */
void swerve_chassis_stop(void);

/* 舵向回零、驱动停：上电及失能期间调用，把轮子拉回正前方 */
void swerve_chassis_home(void);

/* 新增：给所有启用模组设置相对车头的固定舵角（弧度），驱动目标置零。 */
void swerve_chassis_set_stationary_angle(float angle_rad);
/* 新增（视觉首落点清积分）：统一清除所有启用舵轮的速度环积分。 */
void swerve_chassis_reset_steer_integrals(void);

/* 设置驱动速度倍率，范围 [0, 2]，默认 1.0；0 完全停车，2 满量程翻倍 */
void swerve_chassis_set_drive_scale(float scale);

/* 每控制拍调用：各模组 PID + CAN1/CAN2 下发 */
void swerve_chassis_update(void);

#ifdef __cplusplus
}
#endif

#endif /* SWERVE_CHASSIS_H */
