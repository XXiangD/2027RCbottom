#ifndef MOTION_CONFIG_H
#define MOTION_CONFIG_H

/* Automatic mode is enabled with PROVISIONAL parameters, not a calibration
 * certificate. Set to 0 at build time to disable automatic targets. Manual
 * operation is unaffected. Selecting auto on the RC is still required. */
#ifndef MOTION_AUTO_ENABLED
#define MOTION_AUTO_ENABLED             1
#endif

/* Provisional values, NOT measurements of this robot.
 * Conditional seed: IF the reported 0.9 m stop began at 3 m/s, equivalent
 * constant deceleration is 5 m/s^2. We command at most 4 and predict stops
 * with 3 m/s^2, plus jerk and delay; the report does not establish traction.
 * Mapping: OPS speed at 6000 rotor rpm, drive_scale=1, straight steady motion.
 * Do not confuse this with RC scale=2 (12000 rpm), or motor no-load speed. */
#define MOTION_FULL_SPEED_MM_S         3000.0f
#define MOTION_CRUISE_MM_S             3000.0f
/* Same rotor-command headroom as RC multiplier=2, not twice the ground-speed
 * target. Normalize BOTH translation and yaw by this independent auto scale. */
#define MOTION_AUTO_DRIVE_SCALE         2.0f
#define MOTION_ACTUATOR_FULL_MM_S       (MOTION_FULL_SPEED_MM_S * MOTION_AUTO_DRIVE_SCALE)
/* Bounded OPS ground-speed correction for the provisional rotor/ground map.
 * Multiplicative: zero reference always means zero drive speed. These are
 * commissioning gains, not a slip observer. Freeze learning during braking
 * and upward learning while the inner current loop is limited. */
#define MOTION_SPEED_TRIM_MIN           0.5f
#define MOTION_SPEED_TRIM_MAX           2.0f
#define MOTION_SPEED_TRIM_KI            3.0f
#define MOTION_SPEED_TRIM_RATE_S        0.5f
#define MOTION_SPEED_TRIM_LAG_S         0.150f
#define MOTION_SPEED_TRIM_MIN_MM_S      300.0f
#define MOTION_SPEED_TRIM_OBS_MIN_MM_S  150.0f
#define MOTION_SPEED_TRIM_DEADBAND      60.0f
#define MOTION_ACCEL_MM_S2             4000.0f
#define MOTION_BRAKE_MM_S2             4000.0f
/* Stop-distance prediction reserves 25% deceleration authority. */
#define MOTION_STOP_BRAKE_MM_S2        3000.0f
#define MOTION_JERK_MM_S3              20000.0f
/* Aligned vision launch only: reach the existing acceleration ceiling sooner.
 * Brake prediction and braking retain the conservative ordinary jerk. */
#ifndef MOTION_VISION_LAUNCH_JERK_MM_S3
#define MOTION_VISION_LAUNCH_JERK_MM_S3 60000.0f
#endif
#define MOTION_VISION_LAUNCH_MS         200U
#define MOTION_LATERAL_ACCEL_MM_S2      200.0f
#define MOTION_LATERAL_JERK_MM_S3       750.0f
#define MOTION_LATERAL_SPEED_MM_S       120.0f
#define MOTION_END_BIAS_MM              15.0f
#define MOTION_POSITION_TOL_MM          40.0f
#define MOTION_STOP_SPEED_MM_S          30.0f
#define MOTION_SETTLE_MS                100U
#define MOTION_START_SETTLE_MS          100U
/* Vision-only pre-steer qualification and creep reference before full alignment. */
#define MOTION_VISION_START_SETTLE_MS    20U
#define MOTION_VISION_CREEP_MM_S        150.0f
/* Provisional actuator + transport + estimator delay budget.
 * Sample age is also included explicitly; no claim of a formal safety bound. */
#define MOTION_RESPONSE_DELAY_S        0.200f
#define MOTION_VELOCITY_FILTER_S        0.020f
#define MOTION_FEEDBACK_TIMEOUT_MS      50U
#define MOTION_MAX_CONTROL_DT_MS        20U
#define MOTION_SEGMENT_TIMEOUT_MS       15000U
#define MOTION_MAX_CROSS_TRACK_MM       150.0f
#define MOTION_MAX_TRACKING_ERROR_MM_S  600.0f
#define MOTION_TRACKING_FAULT_MS        150U
/* Keep the velocity reference close to OPS during acceleration, before the
 * hard tracking fault. This is NOT a wheel slip detector or brake estimator. */
#define MOTION_SPEED_LEAD_MM_S         300.0f
/* Vision-only launch headroom above measured OPS speed. Physical gain must
 * be measured; acceleration, braking, current and fault limits still apply. */
#define MOTION_VISION_SPEED_LEAD_MM_S  480.0f
#define MOTION_STALL_COMMAND_MM_S      150.0f
#define MOTION_STALL_PROGRESS_MM        10.0f
#define MOTION_STALL_WINDOW_MS          500U
#define MOTION_ROUTE_FORWARD_MM       6000.0f

/* Only small heading-hold correction during translation. Large target heading
 * changes are rejected; a dedicated rotate-in-place planner is not provided. */
#define MOTION_ANGLE_SIGN               1.0f
#define MOTION_HEADING_TOL_DEG          3.0f
#define MOTION_MAX_HEADING_ERROR_DEG    12.0f
#define MOTION_YAW_FULL_DEG_S           180.0f /* provisional yaw mapping */
#define MOTION_YAW_SPEED_DEG_S          8.0f
#define MOTION_YAW_ACCEL_DEG_S2         30.0f
#define MOTION_YAW_JERK_DEG_S3          120.0f

/* Relative OPS-origin commissioning box, already intended for robot CENTER.
 * Not an automatic badminton boundary detector: measure chassis radius,
 * orientation and clearance, then set these inside the actual free space. */
#define MOTION_FIELD_X_MIN_MM           (-2000.0f)
#define MOTION_FIELD_X_MAX_MM           2000.0f
#define MOTION_FIELD_Y_MIN_MM           (-500.0f)
#define MOTION_FIELD_Y_MAX_MM           6500.0f

/* Automatic-mode M3508 current command protection (CAN units, NOT amperes).
 * These are commissioning placeholders; torque/traction must be measured.
 * Feedforward gains are CURRENT-command units: do NOT copy voltage kS/kV/kA. */
#define MOTION_DRIVE_CURRENT_LIMIT      5000.0f
#define MOTION_DRIVE_CURRENT_SLEW_S     40000.0f
#define MOTION_DRIVE_KS                 0.0f
#define MOTION_DRIVE_KV                 0.0f  /* CAN units / rotor rpm */
#define MOTION_DRIVE_KA                 0.0f  /* CAN units / (rotor rpm/s) */
#endif
