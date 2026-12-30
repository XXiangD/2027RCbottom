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
#include "motion_config.h"
#include <math.h>
#include <string.h>

#define SWERVE_PI                3.14159265f
#define SWERVE_2PI               6.28318531f
#define GM6020_ECD_RANGE         8192.0f
#define SWERVE_DEG30_RAD         0.5236f    /* 30° 转弧度 */

/* 舵向零点(ecd, 0-8191)：轮子朝正前方、且 M3508 正转 = 向前 时的编码器值。
 * 实车标定值(布局：0右后 1左后 2左前 3右前，从车后往前看)。
 * -1 表示上电后取第一帧反馈作为零点(上电前须手动把轮子摆正)。 */
/* 实车标定值（上电把轮子摆正后通过 GDB 读取 steer_zero_ecd[] 得到）
 * 布局：0=右后 1=左后 2=左前 3=右前（从车后往前看）
 * 标定日期：2026-11-08 */
static const int32_t steer_zero_ecd_cfg[SWERVE_MODULE_COUNT] = { 5444, 5, 6666, 6792 };

/* 舵向正转方向：+1 = GM6020 正转时逆时针(从上往下看)，-1 = 顺时针。
 * 若旋转时四个舵向角方向全部反转，把所有值改为 -1。 */
static const float steer_dir[SWERVE_MODULE_COUNT] = { -1.0f, -1.0f, -1.0f, -1.0f };

/* M3508 sign map from the lifted chassis direction test. This sign is used
 * for both motor output and measured wheel speed, so odometry follows the
 * same physical-forward convention as the automatic controller. */
static const float drive_dir[SWERVE_MODULE_COUNT] = { -1.0f, 1.0f, 1.0f, -1.0f };

/* GM6020 角度环：误差(rad) -> 目标转速(rpm)
 *   纯比例控制，先不加积分(Ki)和微分(Kd)，避免上电振荡。
 *   Kp 适中保证响应硬度即可。 */
#define STEER_ANGLE_KP           200.0f
#define STEER_ANGLE_KI           0.0f
#define STEER_ANGLE_KD           0.0f
#define STEER_ANGLE_IMAX         0.0f
#define STEER_ANGLE_OUTMAX       300.0f     // rpm，GM6020 空载约 320rpm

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
static uint8_t auto_protection;
static float control_dt = 0.001f;
static float last_current[SWERVE_MODULE_COUNT], last_speed_ref[SWERVE_MODULE_COUNT];

void swerve_module_set_auto_protection(uint8_t enabled, float dt_s)
{
    if (enabled != auto_protection) {
        for (unsigned i = 0; i < SWERVE_MODULE_COUNT; ++i) {
            drive_pid[i].i_out = 0.0f;
            last_current[i] = module_states[i].drive_output * drive_dir[i];
            last_speed_ref[i] = module_states[i].wheel_speed;
        }
    }
    auto_protection = enabled;
    control_dt = fminf(0.020f, fmaxf(0.001f, dt_s));
}

static float automatic_drive(uint8_t id, float ref, float feedback)
{
    motor_pid_t *pid = &drive_pid[id];
    float error = ref - feedback;
    float old_i = pid->i_out;
    /* Preserve original Ki interpretation at 1kHz, but account for elapsed dt. */
    pid->i_out = fminf(pid->i_max, fmaxf(-pid->i_max,
                         old_i + pid->ki * error * control_dt * 1000.0f));
    float acceleration = (ref - last_speed_ref[id]) / control_dt;
    last_speed_ref[id] = ref;
    float ff = MOTION_DRIVE_KV * ref + MOTION_DRIVE_KA * acceleration;
    if (fabsf(ref) > 1.0f) ff += copysignf(MOTION_DRIVE_KS, ref);
    float desired = pid->kp * error + pid->i_out + ff;
    /* No integral-driven reverse creep at standstill; braking current while
     * wheels still move is allowed and is NOT a reverse velocity command. */
    if (fabsf(ref) < 1.0f && fabsf(feedback) < 20.0f) {
        pid->i_out = 0.0f;
        last_current[id] = 0.0f;
        pid->ref = ref; pid->fdb = feedback; pid->output = 0.0f;
        /* At rest, release braking current immediately rather than slewing
         * a stale reverse torque through zero and pushing the robot backward.
         * This intentional torque-release exception may exceed current slew. */
        return 0.0f;
    }
    float output = fminf(MOTION_DRIVE_CURRENT_LIMIT,
                        fmaxf(-MOTION_DRIVE_CURRENT_LIMIT, desired));
    if (fabsf(desired) > MOTION_DRIVE_CURRENT_LIMIT)
        module_states[id].drive_limit_flags |= 1U;
    float delta = MOTION_DRIVE_CURRENT_SLEW_S * control_dt;
    if (fabsf(output - last_current[id]) > delta)
        module_states[id].drive_limit_flags |= 2U;
    output = fminf(last_current[id] + delta, fmaxf(last_current[id] - delta, output));
    /* Clamp also after mode transition from a larger manual current. */
    output = fminf(MOTION_DRIVE_CURRENT_LIMIT, fmaxf(-MOTION_DRIVE_CURRENT_LIMIT, output));
    if (error * (desired - output) > 0.0f) {
        pid->i_out = old_i;
        module_states[id].drive_limited = 1;
    }
    last_current[id] = output;
    pid->ref = ref; pid->fdb = feedback; pid->output = output;
    return output;
}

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

/* 清除 PID 状态（积分和历史误差归零），切换模式时调用避免积分饱和 */
static void reset_pid_state(motor_pid_t *pid)
{
    pid->err[0] = 0.0f;
    pid->err[1] = 0.0f;
    pid->i_out  = 0.0f;
}

/* 新增（视觉首落点清积分）：丢弃上一段转舵留下的积分。 */
void swerve_module_reset_steer_integral(uint8_t module_id)
{
    if (module_id >= SWERVE_MODULE_COUNT) { // 拒绝无效的模组编号。
        return; // 编号无效时结束，避免访问数组越界。
    }
    steer_speed_pid[module_id].i_out = 0.0f; // 只清 GM6020 速度环的积分项。
}

/* 初始化指定模组：清零状态、加载零点配置、初始化三路 PID */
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

/* 设置目标舵向角(rad)和目标驱动转速(rpm)，使能该模组。
 * 内部会进行 90° 反转优化：若偏差超 90° 则翻转方向、轮向取反，减少物理转舵量。 */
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

/* 立即失能模组：轮速置 0，舵向保持当前角，清除 PID 状态 */
void swerve_module_stop(uint8_t module_id)
{
    if (module_id >= SWERVE_MODULE_COUNT) {
        return;
    }

    swerve_module_state_t *m = &module_states[module_id];
    last_current[module_id] = last_speed_ref[module_id] = 0.0f;
    m->enabled = 0;
    m->target_angle = m->angle;
    m->target_speed = 0.0f;
    reset_pid_state(&steer_angle_pid[module_id]);
    reset_pid_state(&steer_speed_pid[module_id]);
    reset_pid_state(&drive_pid[module_id]);
}

/* 替换：从原回零实现中提取固定舵角接口。目标舵角由写死的 0 改为传入角度，
 * 驱动目标仍为零，并继续跳过 180° 翻转优化，保证物理舵角与命令一致。 */
void swerve_module_set_stationary_angle(uint8_t module_id, float angle_rad)
{
    if (module_id >= SWERVE_MODULE_COUNT) {
        return;
    }

    swerve_module_state_t *m = &module_states[module_id];
    m->target_angle = wrap_angle(angle_rad);
    m->target_speed = 0.0f;
    m->enabled = 1;
}

// 自动视觉待命舵角改为 +45° 时替换的原单轮回零实现：
// /* 归零模组：舵向强制回到正前方(0 rad)，轮速置 0，使能模组。
//  * 跳过 90° 反转优化，确保物理上回到正前方位置。 */
// void swerve_module_home(uint8_t module_id)
// {
//     if (module_id >= SWERVE_MODULE_COUNT) {
//         return;
//     }
//
//     swerve_module_state_t *m = &module_states[module_id];
//     /* 直接锁目标到 0(前侧朝前)，不走 set_target 的 90° 反转优化，
//      * 即使当前舵向在 π 附近也会物理转 180° 回到正前方。 */
//     m->target_angle = 0.0f;
//     m->target_speed = 0.0f;
//     m->enabled = 1;
// }
/* 回零入口保留，现在向固定舵角接口传 0，模组仍回到正前方。 */
void swerve_module_home(uint8_t module_id)
{
    swerve_module_set_stationary_angle(module_id, 0.0f);
}

/* 每控制拍调用：读取电机反馈 -> 更新角度/转速 -> 运行 PID -> 计算输出。
 * 结果存入 m->steer_output(GM6020 电压指令)和 m->drive_output(M3508 电流指令)。 */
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
    m->drive_limited = 0;
    m->drive_limit_flags = 0;
    m->effective_speed = 0.0f;
    m->steer_speed_ref = m->steer_integral = 0.0f;
    m->steer_speed = (float)steer_motor->speed_rpm * steer_dir[module_id];

    /* Automatic mode must not keep driving on stale CAN feedback. Loss of
     * an actuator is a hard output cut, not a promise of smooth braking. */
    if (auto_protection && (!drive_motor->rx_cnt || !steer_motor->rx_cnt ||
        HAL_GetTick() - drive_motor->last_rx_ms > 50U ||
        HAL_GetTick() - steer_motor->last_rx_ms > 50U)) {
        last_current[module_id] = 0.0f;
        reset_pid_state(&drive_pid[module_id]);
        reset_pid_state(&steer_speed_pid[module_id]);
        return;
    }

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
    m->steer_speed_ref = steer_speed_ref;
    m->steer_integral = steer_speed_pid[module_id].i_out;

    /* 舵向没到位时按比例衰减轮速，避免"舵没转好轮先反"导致短暂脱离轨迹。
     * 30° 内全速，30°~90° 线性降到 0，超过 90° 完全停轮等舵向到位。 */
    float drive_scale = 1.0f;
    float abs_err = fabsf(angle_err);
    if (abs_err > SWERVE_PI / 2.0f) {
        drive_scale = 0.0f;
    } else if (abs_err > SWERVE_DEG30_RAD) {   // 超过 30° 开始线性衰减
        drive_scale = 1.0f - (abs_err - SWERVE_DEG30_RAD) / (SWERVE_PI / 2.0f - SWERVE_DEG30_RAD);
    }

    if (auto_protection) drive_scale = fmaxf(0.0f, cosf(angle_err));
    if (drive_motor->rx_cnt != 0) {
        float effective_target = m->target_speed * drive_scale;
        m->effective_speed = effective_target;
        float current = auto_protection ? automatic_drive(module_id, effective_target, m->wheel_speed)
            : pid_calc(&drive_pid[module_id], effective_target, m->wheel_speed);
        m->drive_output = (int16_t)(current * drive_dir[module_id]);
    }
}

/* 获取指定模组的状态指针（只读），调用方据此读取角度、转速、输出等 */
const swerve_module_state_t *swerve_module_get_state(uint8_t module_id)
{
    if (module_id >= SWERVE_MODULE_COUNT) {
        return NULL;
    }
    return &module_states[module_id];
}
