/**
  ******************************************************************************
  * @file    swerve_module.h
  * @brief   单个舵轮模组：GM6020 转向(CAN2, 角度-速度串级) + M3508 驱动(CAN1, 速度环)
  *
  *   模组 i (0-3) 对应电机 ID i+1：
  *     M3508  反馈 0x201+i，控制帧 0x200 第 i 路
  *     GM6020 反馈 0x205+i，控制帧 0x1FF 第 i 路
  *   本模块只做 PID 计算，CAN 下发由 swerve_chassis 统一打包。
  ******************************************************************************
  */
#ifndef SWERVE_MODULE_H
#define SWERVE_MODULE_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

typedef enum {
    SWERVE_MODULE_1 = 0,
    SWERVE_MODULE_2 = 1,
    SWERVE_MODULE_3 = 2,
    SWERVE_MODULE_4 = 3,
    SWERVE_MODULE_COUNT = 4
} swerve_module_id_t;

typedef struct {
    float angle;          // 当前舵向角(rad, [-pi, pi], 已扣零点)
    float wheel_speed;    // 当前 M3508 转子转速(rpm)
    float target_angle;   // 目标舵向角(rad)
    float target_speed;   // 目标 M3508 转子转速(rpm)
    uint8_t enabled;      // 0 = 失能(输出 0 电流)
    int16_t steer_output; // 本拍 GM6020 输出
    int16_t drive_output; // 本拍 M3508 输出
    uint8_t drive_limited; // automatic current/slew saturation in error direction
    uint8_t drive_limit_flags; // diagnostic: bit0=current clamp, bit1=slew clamp
    float effective_speed; // target after steering attenuation, rotor rpm
    float steer_speed, steer_speed_ref, steer_integral; // diagnostic, normalized rpm / PID units
} swerve_module_state_t;

/* Auto-only current/traction guard; manual PID behavior is unchanged. */
void swerve_module_set_auto_protection(uint8_t enabled, float dt_s);

/* PID 初始化 */
void swerve_module_init(uint8_t module_id);

/* 设置目标(自动使能)。舵向超过 90° 时就近反转轮向，避免大角度转舵 */
void swerve_module_set_target(uint8_t module_id, float target_angle, float target_speed);

/* 失能：输出 0 电流并清积分 */
void swerve_module_stop(uint8_t module_id);

/* 强制舵向归零(角度 0)、轮速 0，绕过 set_target 的 90° 反转优化。
 * 用于上电/失能回零：宁可转 180° 也要把前侧转朝前。 */
void swerve_module_home(uint8_t module_id);
/* 新增：指定单个模组的物理舵角（弧度），驱动目标为零，跳过翻转优化。 */
void swerve_module_set_stationary_angle(uint8_t module_id, float angle_rad);
/* 新增（视觉首落点清积分）：只清指定 GM6020 的速度环积分。 */
void swerve_module_reset_steer_integral(uint8_t module_id);

/* 读取反馈 + PID 计算，结果写入 steer_output / drive_output */
void swerve_module_update(uint8_t module_id);

// 四轮对准诊断版停用左后初调接口：
// void swerve_module_set_vision_presteer(uint8_t enabled);
/* 新增（左后预转舵前馈）：按当前视觉状态启停限幅补偿。 */
void swerve_module_set_presteer_feedforward(uint8_t enabled);

const swerve_module_state_t *swerve_module_get_state(uint8_t module_id);

#ifdef __cplusplus
}
#endif

#endif /* SWERVE_MODULE_H */
