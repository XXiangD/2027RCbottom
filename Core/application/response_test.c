#include "response_test.h"
#include "vision_launch.h"
#include <math.h>
#include <string.h>

response_debug_t g_response_test;
static float direction_forward, direction_left;
static uint32_t last_ms, seen[4], candidate_ms[4], stopped_since;
static uint8_t consecutive[4], have_tick, stopping_settled;

static uint8_t stopped(const response_feedback_t *f)
{
    for (unsigned i = 0; i < 4; ++i)
        if (f->rpm[i] > RESPONSE_STOP_RPM || f->rpm[i] < -RESPONSE_STOP_RPM) return 0;
    return 1;
}
static void fail(response_fault_t reason)
{
    if (g_response_test.state != RESPONSE_FAULT) g_response_test.fault = reason;
    g_response_test.state = RESPONSE_FAULT;
}
void response_test_arm(int32_t session)
{
    memset(&g_response_test, 0, sizeof(g_response_test));
    memset(consecutive, 0, sizeof(consecutive));
    g_response_test.session = session;
    g_response_test.state = RESPONSE_READY;
    have_tick = stopping_settled = 0;
}
void response_test_cancel(void)
{
    if (g_response_test.state >= RESPONSE_ALIGN && g_response_test.state <= RESPONSE_STOPPING)
        fail(RESPONSE_CANCELLED);
    else if (g_response_test.state == RESPONSE_READY)
        g_response_test.state = RESPONSE_DISARMED;
}
const char *response_test_start(int32_t session, int32_t id, int32_t forward,
                                int32_t left, const response_feedback_t *f, uint32_t now)
{
    if (g_response_test.state != RESPONSE_READY) return "rearm_required";
    if (session != g_response_test.session || id <= 0) return "session_or_id";
    if (forward < -10000 || forward > 10000 || left < -10000 || left > 10000 ||
        (!forward && !left)) return "direction";
    if (!f || !f->valid) return "can_not_ready";
    if (!stopped(f)) return "wheels_not_stopped";
    float magnitude = hypotf((float)forward, (float)left);
    direction_forward = (float)forward / magnitude;
    direction_left = (float)left / magnitude;
    g_response_test.forward = direction_forward;
    g_response_test.left = direction_left;
    g_response_test.id = id;
    g_response_test.received_ms = now;
    g_response_test.state = RESPONSE_ALIGN;
    last_ms = now;
    have_tick = 1;
    return NULL;
}
response_output_t response_test_update(const response_feedback_t *f, uint32_t now)
{
    response_output_t out = {.forward=direction_forward, .left=direction_left};
    response_state_t state = g_response_test.state;
    if (state == RESPONSE_DISARMED || state == RESPONSE_DONE || state == RESPONSE_FAULT) {
        out.cut = 1;
        return out;
    }
    if (state == RESPONSE_READY) return out;
    if (have_tick && now - last_ms > 20U) fail(RESPONSE_TIMING);
    last_ms = now;
    have_tick = 1;
    if (!f || !f->valid) fail(RESPONSE_CAN_LOST);
    if (g_response_test.state == RESPONSE_FAULT) { out.cut = 1; return out; }
    if (g_response_test.state == RESPONSE_ALIGN) {
        out.presteer = 1;
        if (now - g_response_test.received_ms >= RESPONSE_ALIGN_TIMEOUT_MS) {
            fail(RESPONSE_ALIGN_TIMEOUT); out.cut = 1; return out;
        }
        if (vision_launch_finite(f->steering_error_deg) &&
            f->steering_error_deg >= 0.0f && f->steering_error_deg <= 5.0f && stopped(f)) {
            g_response_test.state = RESPONSE_DRIVE;
            g_response_test.command_ms = now;
            g_response_test.commanded = 1;
            for (unsigned i = 0; i < 4; ++i) seen[i] = f->count[i];
            out.presteer = 0;
        }
    }
    if (g_response_test.state == RESPONSE_DRIVE) {
        if (!vision_launch_finite(f->steering_error_deg) || f->steering_error_deg > 15.0f ||
            f->steering_error_deg < 0.0f) {
            fail(RESPONSE_ALIGNMENT_LOST); out.cut = 1; return out;
        }
        /* New CAN frames only. Preserve the first qualifying frame timestamp,
         * but require two consecutive frames to confirm each wheel. */
        for (unsigned i = 0; i < 4; ++i) {
            if (f->count[i] == seen[i]) continue;
            if (f->count[i] - seen[i] != 1U) consecutive[i] = 0;
            seen[i] = f->count[i];
            if (now - f->rx_ms[i] > 50U ||
                f->rx_ms[i] - g_response_test.command_ms > now - g_response_test.command_ms)
                continue;
            if (f->rpm[i] >= RESPONSE_THRESHOLD_RPM || f->rpm[i] <= -RESPONSE_THRESHOLD_RPM) {
                if (!consecutive[i]) candidate_ms[i] = f->rx_ms[i];
                if (consecutive[i] < 2) ++consecutive[i];
                if (consecutive[i] == 2 && !(g_response_test.wheel_mask & (1U << i))) {
                    g_response_test.first_ms[i] = candidate_ms[i];
                    g_response_test.confirm_ms[i] = f->rx_ms[i];
                    g_response_test.observed_ms[i] = now;
                    g_response_test.wheel_mask |= (uint8_t)(1U << i);
                }
            } else consecutive[i] = 0;
        }
        if (now - g_response_test.command_ms < RESPONSE_PULSE_MS) {
            out.speed = RESPONSE_RPM / 6000.0f;
            return out;
        }
        g_response_test.stop_ms = now;
        g_response_test.state = RESPONSE_STOPPING;
    }
    if (g_response_test.state == RESPONSE_STOPPING) {
        if (now - g_response_test.stop_ms >= RESPONSE_STOP_TIMEOUT_MS) {
            fail(RESPONSE_STOP_TIMEOUT); out.cut = 1;
        } else if (stopped(f)) {
            if (!stopping_settled) { stopping_settled = 1; stopped_since = now; }
            if (now - stopped_since >= 50U) { g_response_test.state = RESPONSE_DONE; out.cut = 1; }
        } else stopping_settled = 0;
    }
    return out;
}
