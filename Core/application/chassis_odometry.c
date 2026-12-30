#include "chassis_odometry.h"

#include "swerve_chassis.h"
#include "swerve_module.h"

#include <math.h>
#include <string.h>

#define ODOM_CALIBRATION_SAMPLES  1500U
#define ODOM_CAL_GYRO_MAX_RAD_S   0.20f
#define ODOM_CAL_WHEEL_MAX_RPM    30.0f
#define ODOM_GYRO_BLEND           0.98f
#define ODOM_MAX_DT_MS            20U
#define RAD_TO_DEG                57.2957795131f
#define DEG_TO_RAD                0.0174532925199f

/* Module order matches swerve_module: rear-right, rear-left, front-left,
 * front-right. Body coordinates are x forward and y left. */
static const float module_xy_mm[SWERVE_MODULE_COUNT][2] = {
    {-ODOM_WHEELBASE_MM * 0.5f, -ODOM_TRACK_MM * 0.5f},
    {-ODOM_WHEELBASE_MM * 0.5f,  ODOM_TRACK_MM * 0.5f},
    { ODOM_WHEELBASE_MM * 0.5f,  ODOM_TRACK_MM * 0.5f},
    { ODOM_WHEELBASE_MM * 0.5f, -ODOM_TRACK_MM * 0.5f},
};

static chassis_pose_t current_pose;
static uint8_t calibrated;
static uint32_t calibration_count;
static float gyro_bias_sum;
static float gyro_bias;
static uint32_t previous_update_ms;

void chassis_odometry_init(void)
{
    memset(&current_pose, 0, sizeof(current_pose));
    calibrated = 0;
    calibration_count = 0;
    gyro_bias_sum = 0.0f;
    gyro_bias = 0.0f;
    previous_update_ms = 0;
}

static uint8_t chassis_stationary(float gyro_z_rad_s)
{
    if (!isfinite(gyro_z_rad_s) || fabsf(gyro_z_rad_s) > ODOM_CAL_GYRO_MAX_RAD_S)
        return 0;
    for (uint8_t i = 0; i < SWERVE_MODULE_COUNT; ++i) {
        const swerve_module_state_t *m = swerve_module_get_state(i);
        if (!m || fabsf(m->wheel_speed) > ODOM_CAL_WHEEL_MAX_RPM ||
            fabsf(m->steer_speed) > ODOM_CAL_WHEEL_MAX_RPM)
            return 0;
    }
    return 1;
}

uint8_t chassis_odometry_ready(void)
{
    return calibrated;
}

void chassis_odometry_update(uint32_t now_ms, float gyro_z_rad_s,
                             uint8_t imu_valid, uint8_t allow_zeroing)
{
    if (!imu_valid || !isfinite(gyro_z_rad_s) ||
        !swerve_chassis_feedback_ready(now_ms)) {
        current_pose.valid = 0;
        previous_update_ms = now_ms;
        if (!calibrated) {
            calibration_count = 0;
            gyro_bias_sum = 0.0f;
        }
        return;
    }

    if (!calibrated) {
        current_pose.valid = 0;
        if (!allow_zeroing || !chassis_stationary(gyro_z_rad_s)) {
            calibration_count = 0;
            gyro_bias_sum = 0.0f;
            previous_update_ms = now_ms;
            return;
        }
        gyro_bias_sum += gyro_z_rad_s;
        ++calibration_count;
        previous_update_ms = now_ms;
        if (calibration_count >= ODOM_CALIBRATION_SAMPLES) {
            gyro_bias = gyro_bias_sum / (float)calibration_count;
            current_pose.x = 0.0f;
            current_pose.y = 0.0f;
            current_pose.angle = 0.0f;
            current_pose.angular_rate = 0.0f;
            current_pose.sample_ms = now_ms;
            current_pose.sequence++;
            current_pose.valid = 1;
            calibrated = 1;
        }
        return;
    }

    uint32_t elapsed_ms = now_ms - previous_update_ms;
    /* TIM6's 1 kHz control tick and HAL's 1 kHz SysTick are independent.
     * Two control calls can therefore share one HAL millisecond. Keep the
     * last fresh pose for that duplicate tick; invalidating it makes the
     * position controller fault immediately on an otherwise healthy sensor. */
    if (elapsed_ms == 0U) return;
    previous_update_ms = now_ms;
    if (elapsed_ms > ODOM_MAX_DT_MS) {
        current_pose.valid = 0;
        return;
    }

    float dt = (float)elapsed_ms * 0.001f;
    float wheel_vx[SWERVE_MODULE_COUNT];
    float wheel_vy[SWERVE_MODULE_COUNT];
    float radius_sq_sum = 0.0f;
    float wheel_yaw_rate = 0.0f;
    const float mm_per_rotor_rev =
        3.14159265359f * ODOM_WHEEL_DIAMETER_MM / ODOM_M3508_RATIO;

    for (uint8_t i = 0; i < SWERVE_MODULE_COUNT; ++i) {
        const swerve_module_state_t *m = swerve_module_get_state(i);
        float speed_mm_s = m->wheel_speed * mm_per_rotor_rev / 60.0f;
        wheel_vx[i] = speed_mm_s * cosf(m->angle);
        wheel_vy[i] = speed_mm_s * sinf(m->angle);
        float x = module_xy_mm[i][0];
        float y = module_xy_mm[i][1];
        wheel_yaw_rate += -y * wheel_vx[i] + x * wheel_vy[i];
        radius_sq_sum += x * x + y * y;
    }

    float gyro_rate = (gyro_z_rad_s - gyro_bias) * ODOM_GYRO_Z_SIGN;
    float encoder_rate = radius_sq_sum > 1.0f ? wheel_yaw_rate / radius_sq_sum : 0.0f;
    float yaw_rate = ODOM_GYRO_BLEND * gyro_rate + (1.0f - ODOM_GYRO_BLEND) * encoder_rate;

    float vx_body = 0.0f;
    float vy_body = 0.0f;
    for (uint8_t i = 0; i < SWERVE_MODULE_COUNT; ++i) {
        float x = module_xy_mm[i][0];
        float y = module_xy_mm[i][1];
        vx_body += wheel_vx[i] + yaw_rate * y;
        vy_body += wheel_vy[i] - yaw_rate * x;
    }
    vx_body *= 0.25f;
    vy_body *= 0.25f;

    float heading_rad = current_pose.angle * DEG_TO_RAD;
    float midpoint = heading_rad + yaw_rate * dt * 0.5f;
    /* Export the pre-existing OPS/AGX field frame (x right, y forward) so the
     * unchanged USB protocol and AGX coordinate transform keep their meaning. */
    current_pose.x += (-vx_body * sinf(midpoint) - vy_body * cosf(midpoint)) * dt;
    current_pose.y += ( vx_body * cosf(midpoint) - vy_body * sinf(midpoint)) * dt;
    current_pose.angle += yaw_rate * dt * RAD_TO_DEG;
    if (current_pose.angle > 180.0f) current_pose.angle -= 360.0f;
    else if (current_pose.angle < -180.0f) current_pose.angle += 360.0f;
    current_pose.angular_rate = yaw_rate * RAD_TO_DEG;
    current_pose.sample_ms = now_ms;
    current_pose.sequence++;
    current_pose.valid = 1;
}

void chassis_odometry_copy(chassis_pose_t *pose)
{
    if (pose) *pose = current_pose;
}

uint8_t chassis_odometry_zero(uint32_t now_ms)
{
    if (!calibrated || !current_pose.valid) return 0;
    current_pose.x = 0.0f;
    current_pose.y = 0.0f;
    current_pose.angle = 0.0f;
    current_pose.angular_rate = 0.0f;
    current_pose.sample_ms = now_ms;
    current_pose.sequence++;
    previous_update_ms = now_ms;
    return 1;
}
