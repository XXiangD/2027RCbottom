#ifndef MOTION_PROFILE_H
#define MOTION_PROFILE_H

/* SI-like units throughout: mm, s (or deg, s for angular motion). */
typedef struct { float velocity, acceleration; } motion_state_t;

/* Exact integration of a jerk-limited velocity transition, including phase
 * boundaries inside dt. Acceleration/deceleration limits are symmetric here. */
void motion_velocity_step(motion_state_t *state, float target_velocity,
                          float acceleration_limit, float jerk_limit, float dt);
/* Distance until v=a=0, including the initial acceleration and jerk ramps.
 * The caller must ensure a physically stoppable, forward-moving state. */
float motion_stop_distance(motion_state_t state, float deceleration, float jerk);
#endif
