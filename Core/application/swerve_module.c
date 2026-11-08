/**
  ******************************************************************************
  * @file    swerve_module.c
  * @brief   单个舵轮模组实现
  *
  *   GM6020 舵向：角度环(rad -> rpm) 串 速度环(rpm -> 电压指令)
  *   M3508  轮向：速度环(rpm -> 电流指令)
  ******************************************************************************
  */
#include "swerve_module.h"
#include "CAN_receive.h"
#include "pid.h"
#include <math.h>
#include <string.h>

#define SWERVE_PI                3.14159265f
#define SWERVE_2PI               6.28318531f
#define GM6020_ECD_RANGE         8192.0f

/* 舵向零点(ecd, 0-8191)：轮子朝正前方、且 M3508 正转 = 向前 时的编码器值。
 * 实车标定值(布局：0右后 1左后 2左前 3右前，从车后往前看)。
 * -1 表示上电后取第一帧反馈作为零点(上电前须手动把轮子摆正)。 */
static const int32_t steer_zero_ecd_cfg[SWERVE_MODULE_COUNT] = { 5444, 5, 6666, 6792 };

/* 舵向正转方向：+1 = GM6020 正转时逆时针(从上往下看)，-1 = 顺时针。
 * 若旋转时四个舵向角方向全部反转，把所有值改为 -1。 */
static const float steer_dir[SWERVE_MODULE_COUNT] = { -1.0f, -1.0f, -1.0f, -1.0f };

/* 轮向正转方向：+1 = M3508 正转时车轮向前，-1 = 向后(镜像安装)。
 * 左侧两个模组(1左后 2左前)镜像安装，正转向后，取 -1。 */
static const float drive_dir[SWERVE_MODULE_COUNT] = { 1.0f, -1.0f, -1.0f, 1.0f };

/* GM6020 角度环：误差(rad) -> 目标转速(rpm) */
#define STEER_ANGLE_KP           150.0f
#define STEER_ANGLE_KI           0.0f
#define STEER_ANGLE_KD           0.0f
#define STEER_ANGLE_IMAX         0.0f
#define STEER_ANGLE_OUTMAX       200.0f     // rpm，GM6020 空载约 320rpm

/* GM6020 速度环：rpm -> 电压指令(0x1FF, ±25000) */
#define STEER_SPEED_KP           40.0f
#define STEER_SPEED_KI           0.5f
#define STEER_SPEED_KD           0.0f
#define STEER_SPEED_IMAX         10000.0f
#define STEER_SPEED_OUTMAX       25000.0f

/* M3508 速度环：转子 rpm -> 电流指令(0x200, ±16384) */
#define DRIVE_SPEED_KP           15.0f
#define DRIVE_SPEED_KI           0.1f
#define DRIVE_SPEED_KD           0.0f
#define DRIVE_SPEED_IMAX         3000.0f
#define DRIVE_SPEED_OUTMAX       16384.0f

static swerve_module_state_t module_states[SWERVE_MODULE_COUNT];
static motor_pid_t steer_angle_pid[SWERVE_MODULE_COUNT];
static motor_pid_t steer_speed_pid[SWERVE_MODULE_COUNT];
static motor_pid_t drive_pid[SWERVE_MODULE_COUNT];
static int32_t steer_zero_ecd[SWERVE_MODULE_COUNT];

/* 角度归一化到 [-pi, pi] */
static float wrap_angle(float angle)
{
    while (angle > SWERVE_PI) {
        angle -= SWERVE_2PI;
    }
    while (angle < -SWERVE_PI) {
        angle += SWERVE_2PI;
    }
    return angle;
}

static void reset_pid_state(motor_pid_t *pid)
{
    pid->err[0] = 0.0f;
    pid->err[1] = 0.0f;
    pid->i_out  = 0.0f;
}

void swerve_module_init(uint8_t module_id)
{
    if (module_id >= SWERVE_MODULE_COUNT) {
        return;
    }

    memset(&module_states[module_id], 0, sizeof(swerve_module_state_t));
    steer_zero_ecd[module_id] = steer_zero_ecd_cfg[module_id];

    pid_init(&steer_angle_pid[module_id], STEER_ANGLE_KP, STEER_ANGLE_KI, STEER_ANGLE_KD,
             STEER_ANGLE_IMAX, STEER_ANGLE_OUTMAX);
    pid_init(&steer_speed_pid[module_id], STEER_SPEED_KP, STEER_SPEED_KI, STEER_SPEED_KD,
             STEER_SPEED_IMAX, STEER_SPEED_OUTMAX);
    pid_init(&drive_pid[module_id], DRIVE_SPEED_KP, DRIVE_SPEED_KI, DRIVE_SPEED_KD,
             DRIVE_SPEED_IMAX, DRIVE_SPEED_OUTMAX);
}

void swerve_module_set_target(uint8_t module_id, float target_angle, float target_speed)
{
    if (module_id >= SWERVE_MODULE_COUNT) {
        return;
    }

    swerve_module_state_t *m = &module_states[module_id];
    target_angle = wrap_angle(target_angle);

    /* 舵向偏差超过 90°：目标角转 180°、轮向反转，等效且转舵更少 */
    if (fabsf(wrap_angle(target_angle - m->angle)) > SWERVE_PI / 2.0f) {
        target_angle = wrap_angle(target_angle + SWERVE_PI);
        target_speed = -target_speed;
    }

    m->target_angle = target_angle;
    m->target_speed = target_speed;
    m->enabled = 1;
}

void swerve_module_stop(uint8_t module_id)
{
    if (module_id >= SWERVE_MODULE_COUNT) {
        return;
    }

    swerve_module_state_t *m = &module_states[module_id];
    m->enabled = 0;
    m->target_angle = m->angle;
    m->target_speed = 0.0f;
    reset_pid_state(&steer_angle_pid[module_id]);
    reset_pid_state(&steer_speed_pid[module_id]);
    reset_pid_state(&drive_pid[module_id]);
}

void swerve_module_home(uint8_t module_id)
{
    if (module_id >= SWERVE_MODULE_COUNT) {
        return;
    }

    swerve_module_state_t *m = &module_states[module_id];
    /* 直接锁目标到 0(前侧朝前)，不走 set_target 的 90° 反转优化，
     * 即使当前舵向在 π 附近也会物理转 180° 回到正前方。 */
    m->target_angle = 0.0f;
    m->target_speed = 0.0f;
    m->enabled = 1;
}

void swerve_module_update(uint8_t module_id)
{
    if (module_id >= SWERVE_MODULE_COUNT) {
        return;
    }

    swerve_module_state_t *m = &module_states[module_id];
    const motor_measure_t *drive_motor = get_chassis_motor_measure_point(module_id);
    const motor_measure_t *steer_motor = get_swerve_steer_motor_measure_point(module_id);

    m->steer_output = 0;
    m->drive_output = 0;

    /* 舵向电机未上线：无法得知角度，整个模组不输出 */
    if (steer_motor->rx_cnt == 0) {
        return;
    }

    if (steer_zero_ecd[module_id] < 0) {
        steer_zero_ecd[module_id] = steer_motor->ecd;
        m->target_angle = 0.0f;
    }

    float ecd_diff = (float)steer_motor->ecd - (float)steer_zero_ecd[module_id];
    m->angle = wrap_angle(ecd_diff / GM6020_ECD_RANGE * SWERVE_2PI * steer_dir[module_id]);
    m->wheel_speed = (float)drive_motor->speed_rpm * drive_dir[module_id];

    if (!m->enabled) {
        return;
    }

    /* 角度误差先归一化，避免 ±pi 附近绕远路 */
    float angle_err = wrap_angle(m->target_angle - m->angle);
    float steer_speed_ref = pid_calc(&steer_angle_pid[module_id], angle_err, 0.0f);
    m->steer_output = (int16_t)(pid_calc(&steer_speed_pid[module_id], steer_speed_ref,
                                         (float)steer_motor->speed_rpm * steer_dir[module_id])
                                * steer_dir[module_id]);

    if (drive_motor->rx_cnt != 0) {
        m->drive_output = (int16_t)(pid_calc(&drive_pid[module_id], m->target_speed,
                                             m->wheel_speed) * drive_dir[module_id]);
    }
}

const swerve_module_state_t *swerve_module_get_state(uint8_t module_id)
{
    if (module_id >= SWERVE_MODULE_COUNT) {
        return NULL;
    }
    return &module_states[module_id];
}
