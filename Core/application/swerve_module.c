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
// 左后视觉预转舵角度环第二轮：停用上一轮的 220 试验增益。
// #define LEFT_REAR_PRESTEER_ANGLE_KP 220.0f // 左后视觉预转舵的大角差试验增益。
// 左后视觉预转舵角度环第三轮：停用上一轮的 240 试验增益。
// #define LEFT_REAR_PRESTEER_ANGLE_KP 240.0f // 提高大角差目标舵速，仍受试验指令限幅约束。
// 左后视觉预转舵角度环第四轮：停用上一轮的 260 试验增益。
// #define LEFT_REAR_PRESTEER_ANGLE_KP 260.0f // 提高大角差目标舵速，沿用 10000 指令限幅。
// 左后视觉预转舵角度环第五轮：停用第四轮的 250 试验增益。
// #define LEFT_REAR_PRESTEER_ANGLE_KP 250.0f // 左后大角差试验增益调为 250，沿用 10000 指令限幅。
// 左后视觉预转舵角度环第六轮：停用第五轮的 300 试验增益。
// #define LEFT_REAR_PRESTEER_ANGLE_KP 300.0f // 左后大角差试验增益调为 300，沿用 10000 指令限幅。
// 四轮统一预转舵增益：停用左后独立的 320 试验值。
// #define LEFT_REAR_PRESTEER_ANGLE_KP 320.0f // 左后大角差试验增益调为 320，沿用 10000 指令限幅。
// 右后角度环第二轮：停用首轮的 220 试验增益。
// #define RIGHT_REAR_PRESTEER_ANGLE_KP 220.0f // 右后角度环首轮从基础 200 提高到 220。
// 右后角度环第三轮：停用第二轮的 240 试验增益。
// #define RIGHT_REAR_PRESTEER_ANGLE_KP 240.0f // 右后大角差增益调到 240，沿用原输出限幅。
// 右后角度环第四轮：停用第三轮的 260 试验增益。
// #define RIGHT_REAR_PRESTEER_ANGLE_KP 260.0f // 右后大角差增益调到 260，沿用原输出限幅。
// 右后角度环第五轮：停用第四轮的 280 试验增益。
// #define RIGHT_REAR_PRESTEER_ANGLE_KP 280.0f // 右后大角差增益调到 280，沿用原输出限幅。
// 四轮统一预转舵增益：停用右后独立的 300 定义。
// #define RIGHT_REAR_PRESTEER_ANGLE_KP 300.0f // 右后大角差增益调到 300，沿用原输出限幅。
#define PRESTEER_ANGLE_KP 300.0f // 自动视觉预转舵大角差时四轮统一使用 300。
#define STEER_ANGLE_KI           0.0f
#define STEER_ANGLE_KD           0.0f
#define STEER_ANGLE_IMAX         0.0f
#define STEER_ANGLE_OUTMAX       300.0f     // rpm，GM6020 空载约 320rpm

/* GM6020 速度环：rpm -> 电压指令(0x1FF, ±25000) */
#define STEER_SPEED_KP           40.0f
// 四轮对准诊断版停用左后初调增益：
// #define LEFT_REAR_NEGATIVE_PRESTEER_KP 44.0f
#define STEER_SPEED_KI           0.5f
#define STEER_SPEED_KD           0.0f
#define STEER_SPEED_IMAX         10000.0f
#define STEER_SPEED_OUTMAX       25000.0f
// 左后双向预转舵调参：停用 800 版的前馈系数。
// #define LEFT_REAR_PRESTEER_FF_PER_RPM 5.0f // 新增（左后预转舵前馈）：按目标转速算额外输出。
// 左后双向预转舵第三轮：停用第二轮的前馈系数 10。
// #define LEFT_REAR_PRESTEER_FF_PER_RPM 10.0f // 双向按目标舵速计算前馈。
// 左后双向预转舵第四轮：停用前馈系数 14 版的旧设置。
// #define LEFT_REAR_PRESTEER_FF_PER_RPM 14.0f // 提高未到限幅时的前馈，仍受 1400 前馈上限和输出余量保护。
// 左后双向预转舵第五轮：停用系数 28 版的设置。
// #define LEFT_REAR_PRESTEER_FF_PER_RPM 28.0f // 提高左后双向预转舵前馈，仍需满足方向和速度误差条件。
// 左后双向预转舵第六轮：停用系数 48 版的设置。
// #define LEFT_REAR_PRESTEER_FF_PER_RPM 48.0f // 加强左后双向预转舵前馈，缩小实际舵速与目标舵速的差距。
// 四轮对齐后的左后第二轮微调：停用前馈系数 72。
// #define LEFT_REAR_PRESTEER_FF_PER_RPM 72.0f // 加强左后轮双向预转舵中段的速度前馈。
// 系数 84 版复测后停用的设置：
// #define LEFT_REAR_PRESTEER_FF_PER_RPM 84.0f // 加强左后低目标舵速时的前馈，沿用 5600 前馈上限。
#define LEFT_REAR_PRESTEER_FF_PER_RPM 72.0f // 恢复到 5600 上限对照组使用的系数。
// 左后双向预转舵调参：停用 800 版的前馈上限。
// #define LEFT_REAR_PRESTEER_FF_MAX     800.0f // 新增（左后预转舵前馈）：额外输出上限，单位为 CAN 指令值。
// 左后双向预转舵第四轮：停用前馈系数 14 版的旧设置。
// #define LEFT_REAR_PRESTEER_FF_MAX     1400.0f // 前馈上限 1400 个 CAN 指令单位，仍受输出余量保护。
// 左后双向预转舵第五轮：停用系数 28 版的设置。
// #define LEFT_REAR_PRESTEER_FF_MAX     2400.0f // 提高前馈上限，实际补偿继续受 10000 指令单位的输出余量限制。
// 左后双向预转舵第六轮：停用系数 48 版的设置。
// #define LEFT_REAR_PRESTEER_FF_MAX     3600.0f // 前馈上限为 3600，叠加后仍受原 10000 指令单位输出余量限制。
// 四轮对齐后的左后微调：停用上轮的 5000 前馈上限。
// #define LEFT_REAR_PRESTEER_FF_MAX     5000.0f // 前馈上限为 5000，仍按原 10000 指令单位计算可叠加余量。
#define LEFT_REAR_PRESTEER_FF_MAX     5600.0f // 提高左后转舵中段前馈，继续受 10000 指令单位的输出余量限制。
// 右前预转舵第一轮：停用仅指左后轮的旧名称。
// #define LEFT_REAR_PRESTEER_FF_LIMIT 10000.0f
#define PRESTEER_FF_LIMIT 10000.0f // 各预转舵前馈共用同一个补偿输出余量阈值。
#define RIGHT_FRONT_PRESTEER_FF_PER_RPM 48.0f // 右前首轮使用独立的双向前馈系数。
#define RIGHT_FRONT_PRESTEER_FF_MAX 3600.0f // 右前首轮前馈上限，单位为 CAN 指令值。
#define RIGHT_REAR_PRESTEER_FF_PER_RPM 40.0f // 右后首轮使用独立的双向前馈系数。
#define RIGHT_REAR_PRESTEER_FF_MAX 3000.0f // 右后首轮前馈上限，单位为 CAN 指令值。
#define LEFT_FRONT_PRESTEER_FF_PER_RPM 40.0f // 左前首轮双向前馈系数，后续可单独调节。
#define LEFT_FRONT_PRESTEER_FF_MAX 3000.0f // 左前首轮前馈上限，单位为 CAN 指令值。
#define LEFT_REAR_NEGATIVE_I_GAIN 0.20f // 左后负向预转舵调参：积分输出额外增加 20%。
// 左后负向预转舵第三轮：停用上轮的 500 指令单位积分补偿上限。
// #define LEFT_REAR_NEGATIVE_I_MAX  500.0f // 左后负向预转舵调参：额外积分输出最多 500 个 CAN 指令单位。
// 左后负向预转舵第四轮：停用第三轮的 650 指令单位积分补偿上限。
// #define LEFT_REAR_NEGATIVE_I_MAX  650.0f // 本轮仅提高额外积分输出上限，继续受总输出余量限制。
#define LEFT_REAR_NEGATIVE_I_MAX  800.0f // 提高负向预转舵的额外积分上限，仍受原输出余量保护。

/* M3508 速度环：转子 rpm -> 电流指令(0x200, ±16384) */
#define DRIVE_SPEED_KP           15.0f
#define DRIVE_SPEED_KI           0.1f
#define DRIVE_SPEED_KD           0.0f
#define DRIVE_SPEED_IMAX         3000.0f
#define DRIVE_SPEED_OUTMAX       16384.0f

static swerve_module_state_t module_states[SWERVE_MODULE_COUNT];
static motor_pid_t steer_angle_pid[SWERVE_MODULE_COUNT];
static motor_pid_t steer_speed_pid[SWERVE_MODULE_COUNT];
// 四轮对准诊断版停用左后初调的状态标记：
// static uint8_t vision_presteer;
// void swerve_module_set_vision_presteer(uint8_t enabled)
// {
//     vision_presteer = enabled;
// }
static motor_pid_t drive_pid[SWERVE_MODULE_COUNT];
static uint8_t vision_presteer_feedforward; // 新增（左后预转舵前馈）：仅保存本拍的启用状态。

/* 新增（左后预转舵前馈）：由视觉状态机每拍更新启用状态。 */
void swerve_module_set_presteer_feedforward(uint8_t enabled)
{
    vision_presteer_feedforward = enabled; // 离开视觉预转舵后立即关闭补偿。
}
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
    // 左后角度环试验：停用所有阶段直接使用同一个角度环增益的旧写法。
    // float steer_speed_ref = pid_calc(&steer_angle_pid[module_id], angle_err, 0.0f);
    const uint8_t left_rear = module_id == SWERVE_MODULE_2; // 左后轮编号。
    const float presteer_error_deg = fabsf(angle_err) * 57.2957795f; // 用度数确定增益衰减区间。
    // 右后角度环首轮：停用只给左后轮启用试验增益的条件。
    // const uint8_t boost_angle_kp = left_rear && vision_presteer_feedforward && auto_protection &&
    //     presteer_error_deg > 15.0f; // 只在左后轮视觉预转舵且尚未达到起步门槛时试验。
    const uint8_t right_rear = module_id == SWERVE_MODULE_1; // 提前识别右后轮，供角度环和前馈共用。
    // 四轮统一预转舵增益：停用只给后轮启用试验增益的条件。
    // const uint8_t boost_angle_kp = (left_rear || right_rear) && vision_presteer_feedforward && auto_protection &&
    //     presteer_error_deg > 15.0f; // 后轮仅在受保护的视觉预转舵阶段启用独立增益。
    const uint8_t boost_angle_kp = vision_presteer_feedforward && auto_protection &&
        presteer_error_deg > 15.0f; // 四轮仅在受保护的视觉预转舵阶段启用增益与输出限幅。
    if (boost_angle_kp) { // 临时调整本拍的角度环增益。
        const float gain_scale = fminf(1.0f, (presteer_error_deg - 15.0f) / 5.0f); // 20° 起使用全量，15° 回到基础值。
        // 右后角度环首轮：停用固定读取左后增益的旧式。
        // steer_angle_pid[module_id].kp = STEER_ANGLE_KP +
        //     gain_scale * (LEFT_REAR_PRESTEER_ANGLE_KP - STEER_ANGLE_KP); // 只提高比例项。
        // 四轮统一预转舵增益：停用左右后轮独立选择增益的旧式。
        // const float presteer_kp = right_rear ? RIGHT_REAR_PRESTEER_ANGLE_KP : LEFT_REAR_PRESTEER_ANGLE_KP; // 分别读取右后、左后试验值。
        // steer_angle_pid[module_id].kp = STEER_ANGLE_KP +
        //     gain_scale * (presteer_kp - STEER_ANGLE_KP); // 在 20° 至 15° 间逐步恢复基础比例增益。
        steer_angle_pid[module_id].kp = STEER_ANGLE_KP +
            gain_scale * (PRESTEER_ANGLE_KP - STEER_ANGLE_KP); // 四轮共用 300，在 20° 至 15° 间降回 200。
    }
    float steer_speed_ref = pid_calc(&steer_angle_pid[module_id], angle_err, 0.0f); // 用本拍增益计算目标舵速。
    steer_angle_pid[module_id].kp = STEER_ANGLE_KP; // 计算完恢复基础增益，避免影响后续控制。
    // 四轮对准诊断版停用左后初调补偿，四轮使用初始化时设定的 Kp=40：
    // if (module_id == SWERVE_MODULE_2) {
    //     float blend = 0.0f;
    //     if (vision_presteer && auto_protection) {
    //         blend = fminf(1.0f, fmaxf(0.0f, -angle_err * 57.2957795f / 15.0f - 1.0f));
    //     }
    //     steer_speed_pid[module_id].kp = STEER_SPEED_KP +
    //         blend * (LEFT_REAR_NEGATIVE_PRESTEER_KP - STEER_SPEED_KP);
    // }
    // 左后预转舵前馈版替换的旧输出：
    // m->steer_output = (int16_t)(pid_calc(&steer_speed_pid[module_id], steer_speed_ref,
    //                                      (float)steer_motor->speed_rpm * steer_dir[module_id])
    //                             * steer_dir[module_id]);
    float steer_command = pid_calc(&steer_speed_pid[module_id], steer_speed_ref, m->steer_speed); // 保留原速度环，使用同一归一化反馈。
    // 右前预转舵第一轮：停用仅对左后轮开放的入口。
    // if (vision_presteer_feedforward && auto_protection && module_id == SWERVE_MODULE_2 &&
    //     steer_speed_ref * steer_command > 0.0f &&
    //     steer_speed_ref * (steer_speed_ref - m->steer_speed) > 0.0f) { // 仅在左后轮速度落后且 PID 正在沿目标方向驱动时补偿。
    // 左后角度环试验：左后轮标记前移到计算目标舵速之前。
    // const uint8_t left_rear = module_id == SWERVE_MODULE_2;
    const uint8_t right_front = module_id == SWERVE_MODULE_4; // 识别右前轮。
    // 右后角度环首轮：将右后轮标记前移至角度环计算之前。
    // const uint8_t right_rear = module_id == SWERVE_MODULE_1; // 识别右后轮。
    // 右后预转舵第一轮：停用只启用左后和右前的条件。
    // if (vision_presteer_feedforward && auto_protection && (left_rear || right_front) &&
    const uint8_t left_front = module_id == SWERVE_MODULE_3; // 识别左前轮。
    // 左前预转舵第一轮：停用只启用左后、右前和右后的条件。
    // if (vision_presteer_feedforward && auto_protection && (left_rear || right_front || right_rear) &&
    if (vision_presteer_feedforward && auto_protection &&
        (left_rear || right_front || right_rear || left_front) && // 左前加入预转舵补偿。
        steer_speed_ref * steer_command > 0.0f &&
        steer_speed_ref * (steer_speed_ref - m->steer_speed) > 0.0f) { // 舵速落后且 PID 同向出力时才补偿。
        // 左后双向预转舵调参：停用 800 版从 30° 开始的前馈衰减。
        // float blend = fminf(1.0f, fmaxf(0.0f, fabsf(angle_err) * 57.2957795f / 15.0f - 1.0f)); // 15° 内归零，30° 起使用全量补偿。
        // 左后双向预转舵第二轮：停用 1400 版从 25° 开始的补偿衰减。
        // float blend = fminf(1.0f, fmaxf(0.0f, (fabsf(angle_err) * 57.2957795f - 15.0f) / 10.0f)); // 前馈与积分补偿共用 25° 至 15° 的衰减。
        // 左后双向预转舵第七轮：停用从 20° 开始衰减的设置。
        // float blend = fminf(1.0f, fmaxf(0.0f, (fabsf(angle_err) * 57.2957795f - 15.0f) / 5.0f)); // 两项补偿从 20° 开始衰减，15° 归零。
        // 右前预转舵第一轮：停用所有参与轮共用左后衰减区间的写法。
        // float blend = fminf(1.0f, fmaxf(0.0f, (fabsf(angle_err) * 57.2957795f - 15.0f) / 2.5f)); // 两项补偿从 17.5° 开始线性衰减，15° 归零。
        // 右后预转舵第一轮：停用只区分左后和右前的衰减选择。
        // const float taper_width_deg = right_front ? 5.0f : 2.5f; // 右前从 20° 衰减，左后从 17.5° 衰减。
        const float taper_width_deg = left_rear ? 2.5f : 5.0f; // 左后从 17.5° 衰减，其余轮从 20° 衰减。
        float blend = fminf(1.0f, fmaxf(0.0f, (fabsf(angle_err) * 57.2957795f - 15.0f) / taper_width_deg)); // 参与补偿的各轮均在 15° 归零。
        // 左后负向预转舵调参前：只使用基于目标转速的前馈。
        // float extra = blend * fminf(LEFT_REAR_PRESTEER_FF_MAX,
        //     LEFT_REAR_PRESTEER_FF_PER_RPM * fabsf(steer_speed_ref));
        // 右前预转舵第一轮：停用仅使用左后前馈参数的旧式。
        // float feedforward = fminf(LEFT_REAR_PRESTEER_FF_MAX,
        //     LEFT_REAR_PRESTEER_FF_PER_RPM * fabsf(steer_speed_ref));
        // 右后预转舵第一轮：停用只选左右两个已调模组的旧式。
        // const float feedforward_gain = right_front ? RIGHT_FRONT_PRESTEER_FF_PER_RPM : LEFT_REAR_PRESTEER_FF_PER_RPM; // 按轮选系数。
        // const float feedforward_max = right_front ? RIGHT_FRONT_PRESTEER_FF_MAX : LEFT_REAR_PRESTEER_FF_MAX; // 按轮选前馈上限。
        float feedforward_gain = right_front ? RIGHT_FRONT_PRESTEER_FF_PER_RPM : LEFT_REAR_PRESTEER_FF_PER_RPM; // 读取右前或左后的已有系数。
        float feedforward_max = right_front ? RIGHT_FRONT_PRESTEER_FF_MAX : LEFT_REAR_PRESTEER_FF_MAX; // 读取对应的已有前馈上限。
        if (right_rear) { // 右后使用本轮独立前馈参数。
            feedforward_gain = RIGHT_REAR_PRESTEER_FF_PER_RPM; // 设定右后系数。
            feedforward_max = RIGHT_REAR_PRESTEER_FF_MAX; // 设定右后前馈上限。
        } else if (left_front) { // 左前使用独立的前馈参数。
            feedforward_gain = LEFT_FRONT_PRESTEER_FF_PER_RPM; // 设定左前系数。
            feedforward_max = LEFT_FRONT_PRESTEER_FF_MAX; // 设定左前前馈上限。
        }
        float feedforward = fminf(feedforward_max, feedforward_gain * fabsf(steer_speed_ref)); // 按目标舵速计算限幅前馈。
        float integral_extra = 0.0f; // 正向预转舵仅使用前馈。
        // 右前预转舵第一轮：停用依赖外层只选左后轮的旧条件。
        // if (steer_speed_ref < 0.0f) {
        if (left_rear && steer_speed_ref < 0.0f) { // 额外积分只给左后负向转舵。
            integral_extra = fminf(LEFT_REAR_NEGATIVE_I_MAX,
                fmaxf(0.0f, -steer_speed_pid[module_id].i_out * LEFT_REAR_NEGATIVE_I_GAIN)); // 只增强与目标同向的积分，不写回积分状态。
        }
        // 左后负向积分补偿第二轮：停用前馈和积分共用 30° 至 15° 衰减的旧式。
        // float extra = blend * (feedforward + integral_extra);
        // 左后双向预转舵调参：积分沿用原衰减曲线，改为直接复用 blend。
        // float integral_blend = fminf(1.0f, fmaxf(0.0f, (fabsf(angle_err) * 57.2957795f - 15.0f) / 10.0f)); // 积分补偿在 25° 开始衰减，15° 归零。
        // 左后双向预转舵调参：停用分别衰减的旧式。
        // float extra = blend * feedforward + integral_blend * integral_extra; // 前馈仍在 30° 开始衰减，两项共用下方的输出余量保护。
        float extra = blend * (feedforward + integral_extra); // 两项在误差 15° 归零，再受下方输出余量保护。
        // 右前预转舵第一轮：停用使用左后阈值名称的旧式。
        // float headroom = fmaxf(0.0f, LEFT_REAR_PRESTEER_FF_LIMIT - fabsf(steer_command));
        float headroom = fmaxf(0.0f, PRESTEER_FF_LIMIT - fabsf(steer_command)); // 按相同阈值计算各轮可叠加的输出。
        steer_command += copysignf(fminf(extra, headroom), steer_speed_ref); // 只加有余量的部分，原 PID 限幅继续生效。
    }
    if (boost_angle_kp) { // 试验增益启用时，限制基础环与补偿叠加后的指令。
        steer_command = fminf(PRESTEER_FF_LIMIT, fmaxf(-PRESTEER_FF_LIMIT, steer_command)); // 双向均限制在原余量阈值内。
    }
    m->steer_output = (int16_t)(steer_command * steer_dir[module_id]); // 转换成电机接线对应的 CAN 指令方向。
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
