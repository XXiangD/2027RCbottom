/**
  ******************************************************************************
  * @file    motor_config.h
  * @brief   全部电机的集中配置：CAN 总线 / CAN ID / 各环 pid_init 参数
  *
  *   调参只改本文件一处。每组 = 一个电机(或控制轴)的总线、ID 与角度/速度环参数。
  *
  *   当前有效参数：
  *     - 底盘 4× M3508（CHASSIS_*）：CAN1，ID 0x201~0x204
  *
  *   已移除：击球臂（ARM_*）和抛球蓄力（TOSS_*）系列宏，
  *   对应机构已停用，无调用方。
  *
  *   注：参数沿用原工程作起点，1kHz 控制拍下仍需上板整定。
  ******************************************************************************
  */
#ifndef MOTOR_CONFIG_H
#define MOTOR_CONFIG_H

/* ============================ 底盘 4× M3508 ============================ *
 * 底盘参数（当前由 swerve_module.c 内部定义覆盖）。                         *
 * 以下值作为 pid_init 调用的备用参考，与 swerve_module.c 内部参数并存；     *
 * 若要切换回此处统一配置，需同步修改 swerve_module.c。                      *
 * CAN1，ID 0x201~0x204，四轮共用同一组参数。                               */
#define CHASSIS_BUS         1          /* CAN1 (注：CAN_receive.h 的 CHASSIS_CAN=hcan1 是 HAL 句柄别名) */
#define CHASSIS_ID_BASE     0x201      /* 连续 4 个：0x201..0x204 */
#define CHASSIS_SPD_KP      3.5f
#define CHASSIS_SPD_KI      0.01f
#define CHASSIS_SPD_KD      0.0f
#define CHASSIS_SPD_IMAX    30000.0f
#define CHASSIS_SPD_OUT     16384.0f

#endif /* MOTOR_CONFIG_H */
