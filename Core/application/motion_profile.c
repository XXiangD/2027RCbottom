#include "motion_profile.h"
#include <math.h>

typedef struct { float time[3], jerk[3]; } transition_t;

static transition_t transition(motion_state_t state, float target, float limit, float jerk)
{
    transition_t p = {{0}, {0}};
    float error = target - state.velocity;
    float release = state.acceleration * fabsf(state.acceleration) / (2.0f * jerk);
    float sign = error >= release ? 1.0f : -1.0f;
    float a = sign * state.acceleration;
    float dv = sign * error;
    float peak = sqrtf(fmaxf(0.0f, jerk * dv + 0.5f * a * a));
    /* Initial acceleration may exceed the NEW braking limit. Do not jump it. */
    float cap = fmaxf(limit, a);
    if (peak > cap) {
        p.time[1] = fmaxf(0.0f, (dv - (2.0f * cap * cap - a * a) / (2.0f * jerk)) / cap);
        peak = cap;
    }
    p.time[0] = fmaxf(0.0f, (peak - a) / jerk);
    p.time[2] = peak / jerk;
    p.jerk[0] = sign * jerk;
    p.jerk[2] = -sign * jerk;
    return p;
}

static float integrate(motion_state_t *s, float jerk, float t)
{
    float distance = s->velocity * t + 0.5f * s->acceleration * t * t
                   + jerk * t * t * t / 6.0f;
    s->velocity += s->acceleration * t + 0.5f * jerk * t * t;
    s->acceleration += jerk * t;
    return distance;
}

void motion_velocity_step(motion_state_t *s, float target, float limit, float jerk, float dt)
{
    if (dt <= 0.0f || limit <= 0.0f || jerk <= 0.0f) return;
    transition_t p = transition(*s, target, limit, jerk);
    for (unsigned i = 0; i < 3; ++i) {
        float t = fminf(dt, p.time[i]);
        integrate(s, p.jerk[i], t);
        dt -= t;
        if (dt <= 0.0f) return;
    }
    s->velocity = target;
    s->acceleration = 0.0f;
}

float motion_stop_distance(motion_state_t s, float deceleration, float jerk)
{
    transition_t p = transition(s, 0.0f, deceleration, jerk);
    float distance = 0.0f;
    for (unsigned i = 0; i < 3; ++i) distance += integrate(&s, p.jerk[i], p.time[i]);
    return fmaxf(0.0f, distance);
}
