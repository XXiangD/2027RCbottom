/**
  ****************************(C) COPYRIGHT 2019 DJI****************************
  * @file       can_receive.c/h
  * @brief      there is CAN interrupt function  to receive motor data,
  *             and CAN send function to send motor current to control motor.
  *             这里是CAN中断接收函数，接收电机数据,CAN发送函数发送电机电流控制电机.
  * @note
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Dec-26-2018     RM              1. done
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2019 DJI****************************
  */

#ifndef CAN_RECEIVE_H
#define CAN_RECEIVE_H

#include "struct_typedef.h"
#include <stdbool.h>
#include <stdint.h>

#define CHASSIS_CAN hcan1
#define STEER_CAN hcan2

/* DM4340 motor parameters */
#define DM4340_P_MIN -12.5f // 位置最小值
#define DM4340_P_MAX 12.5f  // 位置最大值
#define DM4340_V_MIN -10.0f   // 速度最小值
#define DM4340_V_MAX 10.0f    // 速度最大值
#define DM4340_KP_MIN 0.0f    // Kp最小值
#define DM4340_KP_MAX 500.0f  // Kp最大值
#define DM4340_KD_MIN 0.0f    // Kd最小值
#define DM4340_KD_MAX 5.0f    // Kd最大值
#define DM4340_T_MIN -10.0f   // 转矩最小值
#define DM4340_T_MAX 10.0f    // 转矩最大值

/* Math constants */
#define PI 3.141592653589793f
#define PI_2 6.283185307179586f

/* CAN send and receive ID */
typedef enum
{
    CAN_CHASSIS_ALL_ID = 0x200,
    CAN_3508_M1_ID = 0x201,
    CAN_3508_M2_ID = 0x202,
    CAN_3508_M3_ID = 0x203,
    CAN_3508_M4_ID = 0x204,

    CAN_STEER_M1_ID = 0x205,
    CAN_STEER_M2_ID = 0x206,
    CAN_STEER_M3_ID = 0x207,
    CAN_STEER_ALL_ID = 0x1FF,

    /* DM4340 motor IDs */
    DM4340_M1_MASTER  = 0x01,
    DM4340_M2_MASTER  = 0x02,
    DM4340_M3_MASTER  = 0x03,
    DM4340_M1 = 0x11,
    DM4340_M2 = 0x12,
    DM4340_M3 = 0x13,

} can_msg_id_e;

//rm motor data
typedef struct
{
    uint16_t ecd;           /* 转子机械角度(0-8191) */
    int16_t speed_rpm;      /* 转子转速 */
    int16_t given_current;  /* 实际转矩电流 */
    uint8_t temperate;      /* 电机温度 */
    int16_t last_ecd;       /* 上次转子机械角度 */
    float    real_angle;    /* 转子角度(度, ecd/8192×360)，供多圈累加 */
    uint32_t last_rx_ms;    /* HAL tick for freshness checks */
    uint32_t rx_cnt;        /* 收到的反馈帧计数，0 表示电机从未在线 */
} motor_measure_t;

/* Coherent feedback snapshot for event timing in foreground diagnostics. */
uint8_t CAN_copy_drive_feedback(uint8_t index, motor_measure_t *result);


/**
  * @brief          GM6020 转向电机 CAN2 0x1FF
  * @param[in]      m1: (0x205) GM6020 转向电机控制电流, 范围 [-30000,30000]
  * @param[in]      m2: (0x206) GM6020 转向电机控制电流, 范围 [-30000,30000]
  * @param[in]      m3: (0x207) GM6020 转向电机控制电流, 范围 [-30000,30000]
  * @param[in]      m4: (0x208) GM6020 转向电机控制电流
  * @retval         none
  */
extern void CAN_cmd_steer(int16_t m1, int16_t m2, int16_t m3, int16_t m4);

/**
  * @brief          send CAN packet of ID 0x700, it will set chassis motor 3508 to quick ID setting
  * @param[in]      none
  * @retval         none
  */
/**
  * @brief          发送ID为0x700的CAN包,它会设置3508电机进入快速设置ID
  * @param[in]      none
  * @retval         none
  */
extern void CAN_cmd_chassis_reset_ID(void);

/**
  * @brief          send control current of motor (0x201, 0x202, 0x203, 0x204)
  * @param[in]      motor1: (0x201) 3508 motor control current, range [-16384,16384]
  * @param[in]      motor2: (0x202) 3508 motor control current, range [-16384,16384]
  * @param[in]      motor3: (0x203) 3508 motor control current, range [-16384,16384]
  * @param[in]      motor4: (0x204) 3508 motor control current, range [-16384,16384]
  * @retval         none
  */
/**
  * @brief          发送电机控制电流(0x201,0x202,0x203,0x204)
  * @param[in]      motor1: (0x201) 3508电机控制电流, 范围 [-16384,16384]
  * @param[in]      motor2: (0x202) 3508电机控制电流, 范围 [-16384,16384]
  * @param[in]      motor3: (0x203) 3508电机控制电流, 范围 [-16384,16384]
  * @param[in]      motor4: (0x204) 3508电机控制电流, 范围 [-16384,16384]
  * @retval         none
  */
extern void CAN_cmd_chassis(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4);
/**
  * @brief          返回模组1 GM6020 转向电机数据指针
  * @param[in]      none
  * @retval         电机数据指针
  */
extern const motor_measure_t *get_steer_m1_motor_measure_point(void);

/**
  * @brief          返回模组2 GM6020 转向电机数据指针
  * @param[in]      none
  * @retval         电机数据指针
  */
extern const motor_measure_t *get_steer_m2_motor_measure_point(void);

/**
  * @brief          返回模组3 GM6020 转向电机数据指针
  * @param[in]      none
  * @retval         电机数据指针
  */
extern const motor_measure_t *get_steer_m3_motor_measure_point(void);

/**
  * @brief          return the chassis 3508 motor data point
  * @param[in]      i: motor number,range [0,3]
  * @retval         motor data point
  */
/**
  * @brief          返回底盘电机 3508电机数据指针
  * @param[in]      i: 电机编号,范围[0,3]
  * @retval         电机数据指针
  */
extern const motor_measure_t *get_chassis_motor_measure_point(uint8_t i);

/* GM6020 转向电机数据指针（模组1-3）*/
extern const motor_measure_t *get_steer_m1_motor_measure_point(void);
extern const motor_measure_t *get_steer_m2_motor_measure_point(void);
extern const motor_measure_t *get_steer_m3_motor_measure_point(void);
extern const motor_measure_t *get_swerve_steer_motor_measure_point(uint8_t i);

/* DM4340 相关声明已移至 dm4340_control.h */
#include "dm4340_control.h"

/* DM4340 低层收发接口（仍在 CAN_receive.c 中实现）*/
extern void CAN_cmd_motor_control(uint16_t can_id, uint16_t mode_offset, bool enable);
extern void CAN_cmd_motor_set_zero(uint16_t can_id);
extern void MD4340_motor_PID_Control(uint32_t id, float torq);
extern float uint_to_float(int x_int, float x_min, float x_max, int bits);

void DM4340_Set_Target_Angle(uint8_t motor_id, float angle); // 设置目标角度
void DM4340_Control_Loop(uint8_t motor_id);  // 执行控制循环

#endif
