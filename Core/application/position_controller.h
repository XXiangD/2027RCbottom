#ifndef POSITION_CONTROLLER_H
#define POSITION_CONTROLLER_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    POSITION_IDLE = 0, POSITION_WAIT_FEEDBACK, POSITION_MOVING,
    POSITION_BRAKING, POSITION_SETTLING, POSITION_HOLD, POSITION_FAULT
} position_state_t;
typedef enum {
    POSITION_OK = 0, POSITION_AUTO_DISABLED, POSITION_BAD_INPUT,
    POSITION_FEEDBACK_LOST, POSITION_TIMING_FAULT, POSITION_OUT_OF_FIELD,
    POSITION_OVERSHOOT, POSITION_CROSS_TRACK, POSITION_HEADING_ERROR,
    POSITION_MOVING_RETARGET, POSITION_TRACKING_ERROR, POSITION_TIMEOUT,
    POSITION_HOLD_DRIFT, POSITION_ACTUATOR_LOST, POSITION_NO_PROGRESS
} position_fault_t;

/* Atomic OPS snapshot metadata, not the 1 kHz control tick masquerading as
 * sensor sample time. Duplicate frames never update the velocity estimate. */
typedef struct {
    float x, y, angle, angular_rate;
    uint32_t sample_ms, sequence;
    uint8_t valid;
    uint8_t actuators_valid, steering_ready;
    uint8_t steering_coarse_ready; /* all modules within 15 degrees */
    uint8_t drive_limited; /* previous inner-loop current/slew saturation */
    float steering_error_deg; /* worst active module, absolute wrapped error */
} position_feedback_t;

typedef struct {
    position_state_t state;
    position_fault_t fault;
    float remaining_mm, cross_track_mm;
    float measured_vx, measured_vy, raw_speed;
    float command_speed, command_accel, lateral_speed;
    float stop_distance_mm, heading_error;
    float tracking_error_mm_s, speed_reference_cap_mm_s;
    float speed_trim, drive_reference_mm_s; /* latter is rotor-equivalent, NOT OPS speed */
    uint8_t drive_limited;
    /* WAIT blockers: steering=1, no velocity=2, speed=4, yaw=8,
     * ordinary-auto settling=16, fault=32. Zero outside WAIT; observational only. */
    uint8_t startup_blockers;
    uint32_t sample_age_ms, elapsed_ms;
} position_debug_t;
extern volatile position_debug_t g_position_debug;
/* Frozen on the first fault, preserved while fault braking updates live debug.
 * Reset explicitly on controller reset, not when the RC goes to disabled. */
typedef struct {
    position_debug_t controller;
    uint32_t timestamp_ms;
    float target_x, target_y, feedback_x, feedback_y;
} position_fault_snapshot_t;
extern volatile position_fault_snapshot_t g_position_fault;

void position_controller_init(void);
/* Explicit re-arm only while stopped. A fault never clears on fresh OPS data. */
void position_controller_reset(void);
/* Select vision launch response only while idle, after explicit RC re-arm. */
void position_controller_use_vision_profile(void);
/* Observe standstill while vision is armed without issuing any motion. */
void position_controller_prepare(const position_feedback_t *feedback, uint32_t now_ms);
void position_controller_set_target(float x, float y, float angle);
/* Vision correction: brake on the current axis, then replan only at rest.
 * Does not clear faults or reset the segment watchdog during braking. */
uint8_t position_controller_retarget(float x, float y, float angle);
void position_controller_update(const position_feedback_t *feedback, uint32_t now_ms,
                                float *vx_out, float *vy_out, float *wz_out);
uint8_t position_controller_reached(void);
uint8_t position_controller_faulted(void);
#ifdef __cplusplus
}
#endif
#endif
