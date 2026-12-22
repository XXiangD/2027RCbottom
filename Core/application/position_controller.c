/* Low-traction point-to-point controller. Fixed approach axis, no reverse
 * position chasing. This is a provisional-model governor, not a guarantee of
 * zero physical overshoot on unknown friction or failed odometry. */
#include "position_controller.h"
#include "motion_config.h"
#include "motion_profile.h"
#include <math.h>
#include <string.h>

volatile position_debug_t g_position_debug;
volatile position_fault_snapshot_t g_position_fault;
static float target_x, target_y, target_angle;
static float origin_x, origin_y, axis_x, axis_y, length;
static float measured_x, measured_y, raw_x, raw_y, heading;
static float last_vx, last_vy, last_wz;
static position_feedback_t previous;
static motion_state_t forward, lateral, yaw;
static uint32_t last_tick, start_ms, settle_ms, tracking_ms, ready_ms;
static uint8_t have_tick, have_sample, have_velocity, have_path;
static uint8_t settling, tracking, ready, waiting_started, terminal_capture;
static uint32_t waiting_since, progress_since;
static float progress_origin;
static uint8_t progress_active;
static float speed_trim;
static float speed_lead = MOTION_SPEED_LEAD_MM_S;
static uint8_t retarget_pending, vision_profile;
static float pending_x, pending_y, pending_angle;
static uint32_t prepare_since, prepare_last;
static uint8_t preparing, prepared;

/* Unlike isfinite(), bit validation survives the project's -Ofast flags. */
static int finite_value(float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    return (bits & 0x7f800000U) != 0x7f800000U;
}
static float clamp(float x, float lo, float hi) { return fminf(hi, fmaxf(lo, x)); }
static float angle_error(float target, float current)
{
    float e = fmodf(target - current, 360.0f);
    if (e > 180.0f) e -= 360.0f;
    if (e < -180.0f) e += 360.0f;
    return e;
}
static int in_field(float x, float y)
{
    return x >= MOTION_FIELD_X_MIN_MM && x <= MOTION_FIELD_X_MAX_MM &&
           y >= MOTION_FIELD_Y_MIN_MM && y <= MOTION_FIELD_Y_MAX_MM;
}
static void fault(position_fault_t reason)
{
    if (g_position_debug.state != POSITION_FAULT) {
        g_position_debug.fault = reason;
        g_position_fault.controller = g_position_debug;
        g_position_fault.timestamp_ms = last_tick;
        g_position_fault.target_x = target_x;
        g_position_fault.target_y = target_y;
        g_position_fault.feedback_x = previous.x;
        g_position_fault.feedback_y = previous.y;
    }
    g_position_debug.state = POSITION_FAULT;
}
void position_controller_reset(void)
{
    position_debug_t empty = {0};
    position_fault_snapshot_t fault_empty = {0};
    g_position_fault = fault_empty;
    g_position_debug = empty;
    forward = lateral = yaw = (motion_state_t){0};
    speed_trim = 1.0f;
    speed_lead = MOTION_SPEED_LEAD_MM_S;
    g_position_debug.speed_trim = speed_trim;
    measured_x = measured_y = raw_x = raw_y = heading = 0.0f;
    last_vx = last_vy = last_wz = 0.0f;
    have_tick = have_sample = have_velocity = have_path = 0;
    retarget_pending = vision_profile = 0;
    preparing = prepared = 0;
    prepare_since = prepare_last = 0;
    settling = tracking = ready = terminal_capture = progress_active = waiting_started = 0;
    previous = (position_feedback_t){0};
    target_x = target_y = target_angle = 0.0f;
    last_tick = start_ms = settle_ms = tracking_ms = ready_ms = 0;
}
void position_controller_init(void) { position_controller_reset(); }
void position_controller_use_vision_profile(void)
{
    if (g_position_debug.state == POSITION_IDLE) {
        speed_lead = MOTION_VISION_SPEED_LEAD_MM_S;
        vision_profile = 1;
    }
}
void position_controller_set_target(float x, float y, float angle)
{
    if (g_position_debug.state == POSITION_FAULT) return;
    /* Same target may be sent repeatedly by a host; do not restart a move. */
    if (g_position_debug.state != POSITION_IDLE &&
        x == target_x && y == target_y && angle == target_angle) return;
    if (g_position_debug.state != POSITION_IDLE && g_position_debug.state != POSITION_HOLD) {
        fault(POSITION_MOVING_RETARGET);
        return;
    }
    if (!finite_value(x) || !finite_value(y) || !finite_value(angle)) {
        fault(POSITION_BAD_INPUT); return;
    }
    if (!in_field(x, y)) { fault(POSITION_OUT_OF_FIELD); return; }
    if (!MOTION_AUTO_ENABLED) { fault(POSITION_AUTO_DISABLED); return; }
    target_x = x; target_y = y; target_angle = angle;
    speed_trim = 1.0f; /* No learned mismatch carried across a stopped segment. */
    g_position_debug.speed_trim = speed_trim;
    have_path = ready = settling = tracking = waiting_started = terminal_capture = progress_active = 0;
    g_position_debug.state = POSITION_WAIT_FEEDBACK;
}

uint8_t position_controller_retarget(float x, float y, float angle)
{
    if (g_position_debug.state == POSITION_FAULT || !MOTION_AUTO_ENABLED ||
        !finite_value(x) || !finite_value(y) || !finite_value(angle) || !in_field(x, y)) return 0;
    if (x == target_x && y == target_y && angle == target_angle) return 1;
    if (g_position_debug.state == POSITION_IDLE || g_position_debug.state == POSITION_HOLD) {
        position_controller_set_target(x, y, angle);
    } else if (g_position_debug.state == POSITION_WAIT_FEEDBACK && !have_path) {
        target_x = x; target_y = y; target_angle = angle;
        ready = 0; /* New pre-steer direction must settle; retain waiting timeout. */
    } else {
        pending_x = x; pending_y = y; pending_angle = angle;
        retarget_pending = 1;
    }
    return !position_controller_faulted();
}

static void observe(const position_feedback_t *p, uint32_t now)
{
    g_position_debug.sample_age_ms = now - p->sample_ms;
    if (!p->valid || now - p->sample_ms > MOTION_FEEDBACK_TIMEOUT_MS) {
        fault(POSITION_FEEDBACK_LOST); return;
    }
    if (!finite_value(p->x) || !finite_value(p->y) || !finite_value(p->angle) ||
        !finite_value(p->angular_rate)) { fault(POSITION_BAD_INPUT); return; }
    if (!in_field(p->x, p->y)) { fault(POSITION_OUT_OF_FIELD); return; }
    heading = p->angle;
    if (have_sample && p->sequence == previous.sequence) return;
    if (have_sample) {
        uint32_t elapsed = p->sample_ms - previous.sample_ms;
        /* Two frames in one millisecond are not differentiated with dt=0. */
        if (!elapsed) return;
        if (elapsed > MOTION_FEEDBACK_TIMEOUT_MS) { fault(POSITION_FEEDBACK_LOST); return; }
        float dt = elapsed * 0.001f;
        raw_x = (p->x - previous.x) / dt;
        raw_y = (p->y - previous.y) / dt;
        if (hypotf(raw_x, raw_y) > MOTION_FULL_SPEED_MM_S * 1.5f) {
            fault(POSITION_BAD_INPUT); return;
        }
        float alpha = dt / (MOTION_VELOCITY_FILTER_S + dt);
        measured_x += alpha * (raw_x - measured_x);
        measured_y += alpha * (raw_y - measured_y);
        have_velocity = 1;
    }
    previous = *p;
    have_sample = 1;
    g_position_debug.measured_vx = measured_x;
    g_position_debug.measured_vy = measured_y;
    g_position_debug.raw_speed = hypotf(raw_x, raw_y);
}

/* Stationarity and steering alignment are independent prerequisites. Keep
 * qualifying fresh standstill while steering turns, but invalidate immediately
 * on motion, data gaps or faults. A target never inherits stale qualification. */
static void qualify_standstill(const position_feedback_t *p, uint32_t now)
{
    if (preparing && now - prepare_last > MOTION_MAX_CONTROL_DT_MS)
        preparing = prepared = 0;
    prepare_last = now;
    if (position_controller_faulted() || !p->valid || !p->actuators_valid ||
        now - p->sample_ms > MOTION_FEEDBACK_TIMEOUT_MS || !have_velocity ||
        hypotf(measured_x, measured_y) > MOTION_STOP_SPEED_MM_S ||
        hypotf(raw_x, raw_y) > MOTION_STOP_SPEED_MM_S || fabsf(p->angular_rate) > 3.0f) {
        preparing = prepared = 0;
        return;
    }
    if (!preparing) { preparing = 1; prepare_since = now; }
    prepared = now - prepare_since >= MOTION_VISION_START_SETTLE_MS;
}

/* No target, no output: reuse the real OPS velocity observer, not tick count
 * as evidence of stationarity. Invalid idle data cancels preparation only. */
void position_controller_prepare(const position_feedback_t *p, uint32_t now)
{
    if (!vision_profile || g_position_debug.state != POSITION_IDLE) return;
    if (!p || !p->actuators_valid || !p->valid ||
        now - p->sample_ms > MOTION_FEEDBACK_TIMEOUT_MS ||
        (preparing && now - prepare_last > MOTION_MAX_CONTROL_DT_MS)) {
        position_controller_reset();
        position_controller_use_vision_profile();
        return;
    }
    observe(p, now);
    if (position_controller_faulted()) {
        position_controller_reset();
        position_controller_use_vision_profile();
        return;
    }
    qualify_standstill(p, now);
}

static float forward_jerk(float wanted, const position_feedback_t *p, uint32_t now)
{
    if (vision_profile && have_path && !retarget_pending && p && p->steering_ready &&
        (g_position_debug.state == POSITION_MOVING || g_position_debug.state == POSITION_BRAKING) &&
        now - start_ms < MOTION_VISION_LAUNCH_MS &&
        forward.acceleration >= 0.0f && wanted > forward.velocity)
        return MOTION_VISION_LAUNCH_JERK_MM_S3;
    return MOTION_JERK_MM_S3;
}

void position_controller_update(const position_feedback_t *p, uint32_t now,
                                float *vx, float *vy, float *wz)
{
    *vx = *vy = *wz = 0.0f;
    if (g_position_debug.state == POSITION_IDLE) return;
    uint32_t elapsed = have_tick ? now - last_tick : 1U;
    last_tick = now;
    have_tick = 1;
    if (!elapsed) { *vx = last_vx; *vy = last_vy; *wz = last_wz; return; }
    if (elapsed > MOTION_MAX_CONTROL_DT_MS) fault(POSITION_TIMING_FAULT);
    /* On a missed deadline, don't simulate a giant jump in motor setpoint. */
    float dt = fminf((float)elapsed, (float)MOTION_MAX_CONTROL_DT_MS) * 0.001f;
    g_position_debug.drive_limited = p ? p->drive_limited : 1;
    if (!p) fault(POSITION_BAD_INPUT);
    else {
        observe(p, now);
        if (!p->actuators_valid) fault(POSITION_ACTUATOR_LOST);
    }

    float wanted_forward = 0.0f, wanted_lateral = 0.0f, wanted_yaw = 0.0f;
    g_position_debug.startup_blockers = 0;
    if (g_position_debug.state != POSITION_FAULT) {
        float angle = angle_error(target_angle, p->angle);
        g_position_debug.heading_error = angle;
        if (fabsf(angle) > MOTION_MAX_HEADING_ERROR_DEG) fault(POSITION_HEADING_ERROR);
        if (g_position_debug.state == POSITION_WAIT_FEEDBACK) {
            if (vision_profile) qualify_standstill(p, now);
            if (!waiting_started) { waiting_since = now; waiting_started = 1; }
            if (now - waiting_since > 3000U) fault(POSITION_TIMEOUT);
            uint8_t blockers = 0;
            if (!(p->steering_ready || (vision_profile && p->steering_coarse_ready))) blockers |= 1U;
            if (!have_velocity) blockers |= 2U;
            if (hypotf(measured_x, measured_y) > MOTION_STOP_SPEED_MM_S ||
                hypotf(raw_x, raw_y) > MOTION_STOP_SPEED_MM_S) blockers |= 4U;
            if (fabsf(p->angular_rate) > 3.0f) blockers |= 8U;
            if (vision_profile && !prepared) blockers |= 16U;
            if (position_controller_faulted()) blockers |= 32U;
            g_position_debug.startup_blockers = blockers;
            if (!(p->steering_ready || (vision_profile && p->steering_coarse_ready)) || !have_velocity || hypotf(measured_x, measured_y) > MOTION_STOP_SPEED_MM_S ||
                hypotf(raw_x, raw_y) > MOTION_STOP_SPEED_MM_S ||
                fabsf(p->angular_rate) > 3.0f) ready = 0;
            else {
                if (!ready) {
                    ready = 1;
                    ready_ms = now;
                }
                if ((vision_profile ? prepared : now - ready_ms >= MOTION_START_SETTLE_MS) &&
                     g_position_debug.state != POSITION_FAULT) {
                    origin_x = p->x; origin_y = p->y;
                    float dx = target_x - origin_x, dy = target_y - origin_y;
                    length = hypotf(dx, dy);
                    axis_x = length > 0.001f ? dx / length : 0.0f;
                    axis_y = length > 0.001f ? dy / length : 1.0f;
                    have_path = 1;
                    start_ms = now;
                    g_position_debug.state = POSITION_MOVING;
                    preparing = prepared = 0; /* Consume only on launch. */
                } else g_position_debug.startup_blockers |= 16U;
            }
        }
        if (have_path && g_position_debug.state != POSITION_FAULT) {
            float px = p->x - origin_x, py = p->y - origin_y;
            float remaining = length - px * axis_x - py * axis_y;
            float cross = -px * axis_y + py * axis_x;
            float measured_forward = measured_x * axis_x + measured_y * axis_y;
            float raw_forward = raw_x * axis_x + raw_y * axis_y;
            float measured_lateral = -measured_x * axis_y + measured_y * axis_x;
            float distance = hypotf(target_x - p->x, target_y - p->y);
            g_position_debug.remaining_mm = remaining;
            g_position_debug.cross_track_mm = cross;
            g_position_debug.elapsed_ms = now - start_ms;
            if (!retarget_pending && remaining < -1.0f) fault(POSITION_OVERSHOOT); /* old goal is superseded */
            if (fabsf(cross) > MOTION_MAX_CROSS_TRACK_MM) fault(POSITION_CROSS_TRACK);
            if (g_position_debug.state == POSITION_HOLD) {
                if (distance > MOTION_POSITION_TOL_MM ||
                    fabsf(angle) > MOTION_HEADING_TOL_DEG ||
                    hypotf(measured_x, measured_y) > MOTION_STOP_SPEED_MM_S)
                    fault(POSITION_HOLD_DRIFT);
                /* HOLD is latched. Never re-start to chase a drifting target. */
            } else if (g_position_debug.state != POSITION_FAULT) {
                if (now - start_ms > MOTION_SEGMENT_TIMEOUT_MS) fault(POSITION_TIMEOUT);
                float tracking_error = hypotf(measured_forward - forward.velocity,
                                              measured_lateral - lateral.velocity);
                g_position_debug.tracking_error_mm_s = tracking_error;
                if (tracking_error > MOTION_MAX_TRACKING_ERROR_MM_S) {
                    if (!tracking) { tracking = 1; tracking_ms = now; }
                    else if (now - tracking_ms >= MOTION_TRACKING_FAULT_MS)
                        fault(POSITION_TRACKING_ERROR);
                } else tracking = 0;

                /* A limited reference must not conceal a blocked chassis or
                 * frozen-but-fresh OPS forever. Check displacement over a
                 * window, rather than noisy per-frame near-zero velocity. */
                if (forward.velocity >= MOTION_STALL_COMMAND_MM_S) {
                    float progress = length - remaining;
                    if (!progress_active) {
                        progress_active = 1;
                        progress_since = now;
                        progress_origin = progress;
                    } else if (now - progress_since >= MOTION_STALL_WINDOW_MS) {
                        if (progress - progress_origin < MOTION_STALL_PROGRESS_MM)
                            fault(POSITION_NO_PROGRESS);
                        progress_since = now;
                        progress_origin = progress;
                    }
                } else progress_active = 0;

                if (g_position_debug.state != POSITION_FAULT) {
                    /* Command is velocity feedforward from the motion governor, NOT
                     * a position PID allowed to change sign at the destination. */
                    wanted_forward = clamp(6.0f * (remaining - MOTION_END_BIAS_MM),
                                           0.0f, MOTION_CRUISE_MM_S);
                    /* Do not integrate a fast open-loop ramp far ahead of the
                     * actual ground speed. Only lower the requested speed; the
                     * profile still enforces acceleration/jerk, and the hard
                     * tracking / no-progress monitors remain active. */
                    float reference_cap = fminf(MOTION_CRUISE_MM_S,
                        fmaxf(0.0f, measured_forward) + speed_lead);
                    /* Live alignment guard, including after startup/retarget.
                     * On alignment loss request a profiled slowdown; do not reset
                     * velocity/acceleration or claim an instantaneous physical cap.
                     * Divide by worst-case trim so creep cannot be amplified. */
                    if (vision_profile && !p->steering_ready)
                        reference_cap = fminf(reference_cap, p->steering_coarse_ready ?
                            MOTION_VISION_CREEP_MM_S / MOTION_SPEED_TRIM_MAX : 0.0f);
                    g_position_debug.speed_reference_cap_mm_s = reference_cap;
                    wanted_forward = fminf(wanted_forward, reference_cap);
                    motion_state_t candidate = forward;
                    motion_velocity_step(&candidate, wanted_forward,
                                         wanted_forward < forward.velocity ? MOTION_BRAKE_MM_S2 : MOTION_ACCEL_MM_S2,
                                         forward_jerk(wanted_forward, p, now), dt);
                    float model_stop = motion_stop_distance(candidate,
                                                MOTION_STOP_BRAKE_MM_S2, MOTION_JERK_MM_S3);
                    float speed = fmaxf(0.0f, fmaxf(measured_forward, raw_forward));
                    /* Conservative sensor check: assume no useful deceleration yet.
                     * Filtered speed alone can underestimate speed during startup. */
                    motion_state_t observed = {speed, fmaxf(0.0f, forward.acceleration)};
                    float observed_stop = motion_stop_distance(observed,
                                                MOTION_STOP_BRAKE_MM_S2, MOTION_JERK_MM_S3);
                    float delay = MOTION_RESPONSE_DELAY_S + (now - p->sample_ms) * 0.001f;
                    float stop = fmaxf(model_stop, observed_stop) +
                                 fmaxf(speed, candidate.velocity) * delay +
                                 fmaxf(0.0f, candidate.velocity) * dt;
                    g_position_debug.stop_distance_mm = stop;
                    if (remaining - MOTION_END_BIAS_MM <= stop) {
                        wanted_forward = 0.0f;
                        g_position_debug.state = POSITION_BRAKING;
                    } else g_position_debug.state = POSITION_MOVING;
                    /* Capture the tolerance region once entered: do not spend
                     * seconds asymptotically crawling toward the biased endpoint.
                     * Velocity still follows the same jerk-limited stop; arrival
                     * remains contingent on measured speed AND position. */
                    if (distance <= MOTION_POSITION_TOL_MM) terminal_capture = 1;
                    if (terminal_capture) {
                        wanted_forward = 0.0f;
                        g_position_debug.state = POSITION_BRAKING;
                    }
                    /* Independent lateral budget; vector acceleration <= hypot(A,B),
                     * not A per world axis. No unbounded rotation of the drive vector. */
                    float side_cap = fminf(MOTION_LATERAL_SPEED_MM_S,
                                           fmaxf(0.0f, forward.velocity) * 0.25f);
                    wanted_lateral = clamp(-2.0f * cross - 0.3f * measured_lateral,
                                           -side_cap, side_cap);
                    wanted_yaw = clamp(1.5f * angle - 0.3f * p->angular_rate,
                                       -MOTION_YAW_SPEED_DEG_S, MOTION_YAW_SPEED_DEG_S);
                    if (vision_profile && !p->steering_ready)
                        wanted_lateral = wanted_yaw = 0.0f;
                    if (!retarget_pending && distance <= MOTION_POSITION_TOL_MM &&
                        hypotf(measured_x, measured_y) <= MOTION_STOP_SPEED_MM_S &&
                        hypotf(raw_x, raw_y) <= MOTION_STOP_SPEED_MM_S &&
                        fabsf(angle) <= MOTION_HEADING_TOL_DEG && fabsf(p->angular_rate) <= 3.0f &&
                        fabsf(forward.velocity) < 1.0f && fabsf(lateral.velocity) < 1.0f &&
                        fabsf(yaw.velocity) < 0.5f) {
                        wanted_forward = wanted_lateral = wanted_yaw = 0.0f;
                        g_position_debug.state = POSITION_SETTLING;
                        if (!settling) { settling = 1; settle_ms = now; }
                        else if (now - settle_ms >= MOTION_SETTLE_MS)
                            g_position_debug.state = POSITION_HOLD;
                    } else settling = 0;
                }
            }
        }
    }
    if (retarget_pending && g_position_debug.state != POSITION_FAULT) {
        wanted_forward = wanted_lateral = wanted_yaw = 0.0f;
        g_position_debug.state = POSITION_BRAKING;
        if (fabsf(forward.velocity) < 1.0f && fabsf(lateral.velocity) < 1.0f &&
            fabsf(yaw.velocity) < 0.5f && hypotf(measured_x, measured_y) <= MOTION_STOP_SPEED_MM_S &&
            hypotf(raw_x, raw_y) <= MOTION_STOP_SPEED_MM_S && fabsf(p->angular_rate) <= 3.0f) {
            target_x = pending_x; target_y = pending_y; target_angle = pending_angle;
            retarget_pending = 0;
            have_path = ready = settling = tracking = waiting_started = terminal_capture = progress_active = 0;
            /* Deliberately retain measured velocity and motion profile state. */
            g_position_debug.state = POSITION_WAIT_FEEDBACK;
        }
    }
    if (g_position_debug.state == POSITION_FAULT || g_position_debug.state == POSITION_HOLD)
        wanted_forward = wanted_lateral = wanted_yaw = 0.0f;
    /* Faults brake along the LAST approach axis, not toward the old position.
     * A sensor/model failure can still cause physical overshoot: not hidden. */
    motion_velocity_step(&forward, wanted_forward,
        wanted_forward < forward.velocity ? MOTION_BRAKE_MM_S2 : MOTION_ACCEL_MM_S2,
        forward_jerk(wanted_forward, p, now), dt);
    motion_velocity_step(&lateral, wanted_lateral, MOTION_LATERAL_ACCEL_MM_S2,
                         MOTION_LATERAL_JERK_MM_S3, dt);
    motion_velocity_step(&yaw, wanted_yaw, MOTION_YAW_ACCEL_DEG_S2, MOTION_YAW_JERK_DEG_S3, dt);
    /* Never intentionally command reverse along approach axis, even in an
     * infeasible braking state. Fault braking is not a nominal jerk guarantee. */
    if (forward.velocity < 0.0f) {
        if (forward.velocity < -1.0f) {
            fault(POSITION_TRACKING_ERROR);
            forward = (motion_state_t){0};
        } else {
            /* Roundoff near v=0 must not reset a and create a jerk spike. */
            forward.velocity = 0.0f;
        }
    }
    /* Correct steady mapping error rather than widening the launch lead guard.
     * Do not integrate normal acceleration lag, standstill, braking, faults,
     * or a request for more torque than the protected inner loop can supply.
     * Keep the learned factor through braking so commanded speed reaches zero
     * with the planner, without an additive integral causing reverse creep. */
    float measured_forward = measured_x * axis_x + measured_y * axis_y;
    if (g_position_debug.state == POSITION_MOVING && forward.acceleration >= 0.0f &&
        forward.velocity >= MOTION_SPEED_TRIM_MIN_MM_S &&
        measured_forward >= MOTION_SPEED_TRIM_OBS_MIN_MM_S) {
        float residual = forward.velocity - measured_forward;
        float error = residual > 0.0f ?
            fmaxf(0.0f, residual - MOTION_SPEED_TRIM_LAG_S * forward.acceleration) : residual;
        if (fabsf(error) > MOTION_SPEED_TRIM_DEADBAND) {
            float rate = clamp(MOTION_SPEED_TRIM_KI * error / forward.velocity,
                               -MOTION_SPEED_TRIM_RATE_S, MOTION_SPEED_TRIM_RATE_S);
            if (rate <= 0.0f || !p->drive_limited)
                speed_trim = clamp(speed_trim + rate * dt,
                                   MOTION_SPEED_TRIM_MIN, MOTION_SPEED_TRIM_MAX);
        }
    }
    float drive_reference = forward.velocity * speed_trim;
    g_position_debug.speed_trim = speed_trim;
    g_position_debug.drive_reference_mm_s = drive_reference;
    g_position_debug.command_speed = forward.velocity;
    g_position_debug.command_accel = forward.acceleration;
    g_position_debug.lateral_speed = lateral.velocity;
    float field_x = axis_x * drive_reference - axis_y * lateral.velocity;
    float field_y = axis_y * drive_reference + axis_x * lateral.velocity;
    float h = MOTION_ANGLE_SIGN * heading * 0.01745329252f;
    /* OPS X-right,Y-forward -> chassis x-forward,y-left. */
    *vx = (-field_x * sinf(h) + field_y * cosf(h)) / MOTION_ACTUATOR_FULL_MM_S;
    *vy = -(field_x * cosf(h) + field_y * sinf(h)) / MOTION_ACTUATOR_FULL_MM_S;
    *wz = MOTION_ANGLE_SIGN * yaw.velocity / (MOTION_YAW_FULL_DEG_S * MOTION_AUTO_DRIVE_SCALE);
    last_vx = *vx; last_vy = *vy; last_wz = *wz;
}
uint8_t position_controller_reached(void) { return g_position_debug.state == POSITION_HOLD; }
uint8_t position_controller_faulted(void) { return g_position_debug.state == POSITION_FAULT; }
