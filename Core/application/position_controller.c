/**
  ******************************************************************************
  * @file    position_controller.c
  * @brief   位置闭环控制 - 三轴独立PID
  *
  *   OPS 坐标系：本轮出发位置为原点，X 右、Y 前，角度单位为度。
  *   底盘坐标系(swerve_chassis)：x 前、y 左、wz 逆时针为正，输出归一化 [-1, 1]。
  ******************************************************************************
  */
#include "position_controller.h"
#include "pid.h"
#include <math.h>

#define POSITION_THRESHOLD   50.0f   // 位置到达阈值 (mm)
#define ANGLE_THRESHOLD      5.0f    // 角度到达阈值 (度)
#define REACHED_HYSTERESIS   2.0f    // 到达后误差超过阈值的该倍数才重新起步，防止边界抖动
#define MAX_LINEAR           1.0f    // 平移速度上限(归一化，1.0 = 满量程 3000 rpm 转子)
#define MAX_ANGULAR          1.0f    // 旋转速度上限(归一化)
/* OPS 角度正方向与底盘 wz(逆时针为正)一致时为 1.0f，相反时改为 -1.0f */
#define OPS_ANGLE_SIGN       1.0f
#define DEG_TO_RAD           0.01745329f

static motor_pid_t pid_x;
static motor_pid_t pid_y;
static motor_pid_t pid_angle;

static float target_x = 0.0f;
static float target_y = 0.0f;
static float target_angle = 0.0f;
static uint8_t reached = 0;

/* 角度差归一化到 [-180, 180] */
static float angle_diff(float target, float current)
{
    float diff = target - current;
    while (diff > 180.0f) diff -= 360.0f;
    while (diff < -180.0f) diff += 360.0f;
    return diff;
}

void position_controller_init(void)
{
    /* 300 mm 误差 × 0.002 = 0.6，被 MAX_LINEAR 限住；45° × 0.01 = 0.45，被 MAX_ANGULAR 限住 */
    pid_init(&pid_x, 0.002f, 0.0f, 0.001f, 500.0f, MAX_LINEAR);
    pid_init(&pid_y, 0.002f, 0.0f, 0.001f, 500.0f, MAX_LINEAR);
    pid_init(&pid_angle, 0.01f, 0.0f, 0.005f, 500.0f, MAX_ANGULAR);
    position_controller_reset();
}
void position_controller_reset(void)
{
    pid_x.err[0] = pid_x.err[1] = pid_x.i_out = 0.0f;
    pid_y.err[0] = pid_y.err[1] = pid_y.i_out = 0.0f;
    pid_angle.err[0] = pid_angle.err[1] = pid_angle.i_out = 0.0f;
    reached = 0;
}

void position_controller_set_target(float x, float y, float angle)
{
    target_x = x;
    target_y = y;
    target_angle = angle;
    position_controller_reset();
}

void position_controller_update(float current_x, float current_y, float current_angle,
                                float *vx_out, float *vy_out, float *wz_out)
{
    float err_x = target_x - current_x;
    float err_y = target_y - current_y;
    float err_angle = angle_diff(target_angle, current_angle);
    float scale = reached ? REACHED_HYSTERESIS : 1.0f;

    /* 到达目标则输出0 */
    if (fabsf(err_x) < POSITION_THRESHOLD * scale &&
        fabsf(err_y) < POSITION_THRESHOLD * scale &&
        fabsf(err_angle) < ANGLE_THRESHOLD * scale) {
        if (!reached) {
            position_controller_reset();
            reached = 1;
        }
        *vx_out = 0.0f;
        *vy_out = 0.0f;
        *wz_out = 0.0f;
        return;
    }
    reached = 0;

    /* 场地系速度(OPS X右 Y前)。角度用已归一化的误差，避免 ±180° 处跳变 */
    float vx_field = pid_calc(&pid_x, err_x, 0.0f);
    float vy_field = pid_calc(&pid_y, err_y, 0.0f);
    float wz = pid_calc(&pid_angle, err_angle, 0.0f);

    /* 合速度按矢量限幅，斜向走时不超过 MAX_LINEAR */
    float mag = sqrtf(vx_field * vx_field + vy_field * vy_field);
    if (mag > MAX_LINEAR) {
        vx_field *= MAX_LINEAR / mag;
        vy_field *= MAX_LINEAR / mag;
    }

    /* 场地系 → 车体系：车身转过 heading 后，场地速度要反向旋转 heading */
    float heading = OPS_ANGLE_SIGN * current_angle * DEG_TO_RAD;
    float c = cosf(heading);
    float s = sinf(heading);
    float vx_body_right = vx_field * c + vy_field * s;
    float vy_body_fwd   = -vx_field * s + vy_field * c;

    /* 车体系(右/前) → 底盘接口(x前/y左) */
    *vx_out = vy_body_fwd;
    *vy_out = -vx_body_right;
    *wz_out = OPS_ANGLE_SIGN * wz;
}

uint8_t position_controller_reached(void)
{
    return reached;
}
