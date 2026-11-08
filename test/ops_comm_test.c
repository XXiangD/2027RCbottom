/** UART1-only bench test. No CAN, chassis, remote or BMI088 dependencies. */
#include "ops_comm_test.h"
#include "led_indicator.h"
#include <string.h>

#define OPS_BOOT_WAIT_MS 16000U
#define OPS_READBACK_TIMEOUT_MS 2000U
#define OPS_TEST_COMMAND_GAP_MS 50U

volatile ops_test_status_t g_ops_test;
static uint32_t boot_ms;
static uint32_t sent_ms;
static uint32_t sent_frame;
static uint32_t rate_ms;
static uint32_t rate_frames;
static uint8_t run_sequence;
static uint8_t indicator;
static float expected;
static ops_position_t baseline;

static float abs_value(float value) { return value < 0.0f ? -value : value; }
static float angle_error(float target, float actual)
{
    /* OPS outputs [-180,180]. Test inputs are restricted to the same range. */
    float error = target - actual;
    if (error > 180.0f) error -= 360.0f;
    if (error < -180.0f) error += 360.0f;
    return error;
}

static void start_test(uint32_t step, uint8_t sequence)
{
    g_ops_test.step = step;
    g_ops_test.failure = 0;
    g_ops_test.verified_mask = 0;
    g_ops_test.phase = OPS_TEST_SEND;
    run_sequence = sequence;
}

void ops_comm_test_init(void)
{
    memset((void *)&g_ops_test, 0, sizeof(g_ops_test));
    memset(&baseline, 0, sizeof(baseline));
    g_ops_test.test_x_mm = 300.0f;
    g_ops_test.test_y_mm = 300.0f;
    g_ops_test.test_angle_deg = 45.0f;
    boot_ms = HAL_GetTick();
    rate_ms = boot_ms;
    rate_frames = 0;
    sent_ms = boot_ms;
    run_sequence = 0;
    indicator = 0;
    led_init();
    led_set_init();
    led_update(0);
    ops_positioning_init();
}

static void update_indicator(const ops_position_t *position)
{
    uint8_t next;
    if (g_ops_test.uptime_ms < OPS_BOOT_WAIT_MS) {
        next = 0;  /* blue: leave OPS stationary during initialization */
    } else if (!position->valid) {
        next = 1;  /* error 1: no fresh valid frames */
    } else if (g_ops_test.phase == OPS_TEST_FAILED) {
        next = 2;  /* error 2: TX or readback verification failed */
    } else if (g_ops_test.phase == OPS_TEST_MONITOR) {
        next = 3;  /* green blink: requested test verified */
    } else {
        next = 0;
    }
    if (next != indicator) {
        if (next == 0) led_set_init();
        else if (next == 3) led_set_running();
        else led_set_error(next);
        indicator = next;
    }
    led_update(g_ops_test.uptime_ms);
}

void ops_comm_test_tick(void)
{
    ops_position_t position;
    uint32_t now = HAL_GetTick();
    ops_positioning_poll();
    ops_copy_position(&position);
    g_ops_test.position = position;
    g_ops_test.uptime_ms = now - boot_ms;
    g_ops_test.rx_age_ms = now - g_ops_link.last_frame_ms;
    g_ops_test.delta_x_mm = position.x - baseline.x;
    g_ops_test.delta_y_mm = position.y - baseline.y;
    g_ops_test.delta_angle_deg = angle_error(position.angle, baseline.angle);
    if (now - rate_ms >= 1000U) {
        uint32_t frames = g_ops_link.frames;
        g_ops_test.frames_per_second =
            (frames - rate_frames) * 1000U / (now - rate_ms);
        rate_frames = frames;
        rate_ms = now;
    }

    if (g_ops_test.uptime_ms < OPS_BOOT_WAIT_MS) {
        update_indicator(&position);
        return;
    }
    if (g_ops_test.phase == OPS_TEST_WAIT_INIT) {
        g_ops_test.phase = OPS_TEST_WAIT_LINK;
    }
    /* Keep a debugger request pending until a live receive link is available. */
    if (position.valid && g_ops_test.request != OPS_TEST_REQUEST_NONE) {
        uint32_t request = g_ops_test.request;
        g_ops_test.request = OPS_TEST_REQUEST_NONE;
        if (request == OPS_TEST_REQUEST_RUN) {
            start_test(0, 1);
        } else if (request >= OPS_TEST_REQUEST_ZERO &&
                   request <= OPS_TEST_REQUEST_ANGLE) {
            start_test(request - OPS_TEST_REQUEST_ZERO, 0);
        }
    } else if (position.valid && g_ops_test.phase == OPS_TEST_WAIT_LINK) {
        start_test(0, 1); /* One automatic test, only after OPS starts streaming. */
    }

    if (g_ops_test.phase == OPS_TEST_SEND && position.valid &&
        now - sent_ms >= OPS_TEST_COMMAND_GAP_MS) {
        HAL_StatusTypeDef result;
        switch (g_ops_test.step) {
        case 0:
            expected = 0.0f;
            result = ops_reset_position();
            break;
        case 1:
            expected = g_ops_test.test_x_mm;
            result = ops_set_x(expected);
            break;
        case 2:
            expected = g_ops_test.test_y_mm;
            result = ops_set_y(expected);
            break;
        default:
            expected = g_ops_test.test_angle_deg;
            result = (expected >= -180.0f && expected <= 180.0f)
                   ? ops_set_angle(expected) : HAL_ERROR;
            break;
        }
        if (result == HAL_OK) {
            /* Require a frame received AFTER TX completion, not a cached value. */
            sent_frame = g_ops_link.frames;
            sent_ms = HAL_GetTick();
            g_ops_test.phase = OPS_TEST_VERIFY;
        } else if (result != HAL_BUSY) {
            g_ops_test.failure = 1;
            g_ops_test.phase = OPS_TEST_FAILED;
        }
    }

    if (g_ops_test.phase == OPS_TEST_VERIFY) {
        uint8_t matches = 0;
        if (position.valid && g_ops_link.frames != sent_frame) {
            switch (g_ops_test.step) {
            case 0:
                matches = abs_value(position.x) <= 2.0f &&
                          abs_value(position.y) <= 2.0f &&
                          abs_value(angle_error(0.0f, position.angle)) <= 1.0f;
                break;
            case 1: matches = abs_value(position.x - expected) <= 2.0f; break;
            case 2: matches = abs_value(position.y - expected) <= 2.0f; break;
            default:
                matches = abs_value(angle_error(expected, position.angle)) <= 1.0f;
                break;
            }
        }
        if (matches) {
            g_ops_test.verified_mask |= 1U << g_ops_test.step;
            if (run_sequence && g_ops_test.step < 3) {
                g_ops_test.step++;
                g_ops_test.phase = OPS_TEST_SEND;
            } else {
                baseline = position;
                g_ops_test.phase = OPS_TEST_MONITOR;
            }
        } else if (now - sent_ms >= OPS_READBACK_TIMEOUT_MS) {
            g_ops_test.failure = 2;
            g_ops_test.phase = OPS_TEST_FAILED;
        }
    }
    update_indicator(&position);
}
