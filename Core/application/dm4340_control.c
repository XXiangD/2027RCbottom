/**
  * @file       dm4340_control.c
  * @brief      DM4340 达妙电机控制逻辑实现
  *             包含数据解包、PID 控制初始化与控制循环
  */

#include "dm4340_control.h"
#include "CAN_receive.h"

/* DM4340 电机数据数组，支持 3 个电机 */
s_motor_data_t DM4340_Date[3];

/* ---- 内部辅助：数值裁剪 ---- */
static float dm_constrain(float value, float min, float max)
{
    if (value < min) return min;
    if (value > max) return max;
    return value;
}

/**
  * @brief  DM电机数据解包
  * @note   三个 motor ID (0x01/0x02/0x03) 的解包逻辑完全相同，
  *         合并为一段代码以消除重复。
  */
void MD_CanReceive(s_motor_data_t *motor, uint8_t RxData[8])
{
    int p_int = (RxData[1] << 8) | RxData[2];
    int v_int = (RxData[3] << 4) | (RxData[4] >> 4);
    int i_int = ((RxData[4] & 0xF) << 8) | RxData[5];

    /* 所有有效 ID (0x01–0x03) 解包逻辑相同，统一处理 */
    if (motor->id >= 0x01 && motor->id <= 0x03)
    {
        motor->state           = (RxData[0]) >> 4;
        motor->esc_back_position = uint_to_float(p_int, DM4340_P_MIN, DM4340_P_MAX, 16); // 电机位置
        motor->esc_back_speed    = uint_to_float(v_int, DM4340_V_MIN, DM4340_V_MAX, 12); // 电机速度
        motor->esc_back_current  = uint_to_float(i_int, DM4340_T_MIN, DM4340_T_MAX, 12); // 电机扭矩/电流
        motor->Tmos  = (float)(RxData[6]);
        motor->Tcoil = (float)(RxData[7]);
    }
}

/**
  * @brief  DM4340 控制初始化
  */
void DM4340_Control_Init(uint8_t motor_id)
{
    if (motor_id > 2) return;

    DM4340_Date[motor_id].f_kp = DM4340_ANGLE_KP;
    DM4340_Date[motor_id].f_p  = 0;
    DM4340_Date[motor_id].f_kd = DM4340_ANGLE_KD;

    DM4340_Date[motor_id].f_v = 0;
    DM4340_Date[motor_id].Kp  = DM4340_SPEED_KP;
    DM4340_Date[motor_id].Kd  = DM4340_SPEED_KD;
}

/**
  * @brief  设置 DM4340 目标角度
  */
void DM4340_Set_Target_Angle(uint8_t motor_id, float angle)
{
    if (motor_id > 2) return;
    DM4340_Date[motor_id].target_angle = angle;
}

/**
  * @brief  DM4340 控制循环
  * @note   Bug（待修复）：角度环微分项当前使用 esc_back_angle（未更新字段），
  *         正确做法应保存上一拍误差 f_p_last 并用 (f_p - f_p_last) 作为微分输入。
  *         速度环 Kd 项（DM4340_SPEED_KD）当前未使用，如需 D 项需在此补充。
  */
void DM4340_Control_Loop(uint8_t motor_id)
{
    if (motor_id > 2) return;

    s_motor_data_t *motor = &DM4340_Date[motor_id];

    /* 1. 角度环 */
    float angle_error = motor->target_angle - motor->esc_back_position;
    motor->f_p = angle_error;
    /* BUG: 微分项应为 (f_p - f_p_last)，esc_back_angle 不是上一拍误差 */
    float speed_set = motor->f_kp * motor->f_p
                    + motor->f_kd * (motor->f_p - motor->esc_back_angle);
    speed_set = dm_constrain(speed_set, -DM4340_ANGLE_OUT_MAX, DM4340_ANGLE_OUT_MAX);

    /* 2. 速度环（TODO: Kd 项未使用） */
    float speed_error = speed_set - motor->esc_back_speed;
    float current_set = motor->Kp * speed_error;
    current_set = dm_constrain(current_set, -DM4340_SPEED_OUT_MAX, DM4340_SPEED_OUT_MAX);

    /* 3. 输出 */
    motor->out_current = current_set;
    MD4340_motor_PID_Control(motor->id, motor->out_current);
}
