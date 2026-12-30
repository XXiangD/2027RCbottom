#ifndef CHASSIS_ODOMETRY_H
#define CHASSIS_ODOMETRY_H

#include <stdint.h>

/* Preserve the existing host/route frame: x right, y forward, millimetres;
 * heading in degrees, positive counter-clockwise when viewed from above. */
typedef struct {
    float x, y, angle;
    float angular_rate;
    uint32_t sample_ms;
    uint32_t sequence;
    uint8_t valid;
} chassis_pose_t;

/* Temporary commissioning values. Confirm M3508 reduction and chassis geometry
 * on the physical robot before relying on distance or landing accuracy. */
#define ODOM_WHEEL_DIAMETER_MM  55.0f
#define ODOM_M3508_RATIO        19.0f
#define ODOM_WHEELBASE_MM       650.0f
#define ODOM_TRACK_MM           650.0f
#define ODOM_GYRO_Z_SIGN        1.0f

void chassis_odometry_init(void);
/* Called at 1 kHz after module feedback and BMI088 have been sampled. */
void chassis_odometry_update(uint32_t now_ms, float gyro_z_rad_s,
                             uint8_t imu_valid, uint8_t allow_zeroing);
void chassis_odometry_copy(chassis_pose_t *pose);
uint8_t chassis_odometry_ready(void);
/* Establish a new local (0,0,0) at the current stopped pose. */
uint8_t chassis_odometry_zero(uint32_t now_ms);

#endif
