/**
  * @file       dm4340_control.h
  * @brief      DM4340 达妙电机控制接口声明
  *             包含数据结构、PID参数宏、以及控制函数声明
  * @note
  *   已知问题：
  *   - DM4340_Control_Loop 角度环微分项使用了 esc_back_angle（未更新的字段），
  *     应改为上一拍误差 (f_p_last)，目前存在微分计算错误。
  *   - TODO: 速度环 Kd 参数 (DM4340_SPEED_KD) 当前在控制循环中未被使用，
  *     如需 D 项需在 DM4340_Control_Loop 中补充实现。
  */

#ifndef DM4340_CONTROL_H
#define DM4340_CONTROL_H

#include <stdint.h>

/* ---- PID 参数宏 ---- */
#define DM4340_ANGLE_KP       4.0f
#define DM4340_ANGLE_KI       0.0f
#define DM4340_ANGLE_KD       2.0f
#define DM4340_ANGLE_OUT_MAX  30.0f

#define DM4340_SPEED_KP       2.0f
#define DM4340_SPEED_KI       0.0f
/* TODO: DM4340_SPEED_KD 当前在控制循环中未使用，需要时补充实现 */
#define DM4340_SPEED_KD       1.0f
#define DM4340_SPEED_OUT_MAX  3.0f

/* ---- DM4340 电机数据结构体 ---- */
typedef struct
{
    int id;                    // 帧ID
    int state;                 // 状态

    float f_kp;                // 位置环增益
    float f_p;                 // 位置环偏差（当前拍）
    float f_kd;                // 速度环增益
    float f_v;                 // 速度环偏差
    float f_t;                 // 转矩

    float esc_back_position;   // 反馈位置
    float esc_back_speed;      // 反馈速度
    float esc_back_current;    // 反馈电流/扭矩
    float esc_back_angle;      // 反馈角度（当前未使用，保留字段）
    float Kp;                  // 速度环比例增益
    float Kd;                  // 速度环微分增益（TODO: 当前控制循环未使用）
    float Tmos;                // MOS 温度
    float Tcoil;               // 线圈温度

    float real_angle;          // 上电零点第一次反馈位置

    float target_speed;        // 目标速度
    float set_speed;           // 设置速度
    double target_position;    // 目标位置
    float target_angle;        // 目标角度
    int target_state;

    float out_current;         // 输出电流
} s_motor_data_t;

/* ---- 全局数据数组 ---- */
extern s_motor_data_t DM4340_Date[3]; // 支持 3 个电机

/* ---- 函数声明 ---- */

/**
  * @brief  DM电机数据解包（CAN 回调中调用）
  * @param  motor: 电机数据结构体指针
  * @param  RxData: 接收的 8 字节 CAN 数据
  * @note   角度环微分项 bug：DM4340_Control_Loop 中使用了 esc_back_angle
  *         而非上一拍误差，导致微分计算不正确，待修正。
  */
void MD_CanReceive(s_motor_data_t *motor, uint8_t RxData[8]);

/**
  * @brief  DM4340 控制器初始化
  * @param  motor_id: 电机索引 (0-2)
  */
void DM4340_Control_Init(uint8_t motor_id);

/**
  * @brief  设置 DM4340 目标角度
  * @param  motor_id: 电机索引 (0-2)
  * @param  angle: 目标角度（弧度）
  */
void DM4340_Set_Target_Angle(uint8_t motor_id, float angle);

/**
  * @brief  DM4340 控制循环（每控制周期调用一次）
  * @param  motor_id: 电机索引 (0-2)
  */
void DM4340_Control_Loop(uint8_t motor_id);

#endif /* DM4340_CONTROL_H */
