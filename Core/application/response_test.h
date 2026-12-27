#ifndef RESPONSE_TEST_H
#define RESPONSE_TEST_H
#include <stdint.h>

#ifndef VISION_NO_OPS_RESPONSE_TEST
#define VISION_NO_OPS_RESPONSE_TEST 0
#endif

/* Rotor commands, not calibrated chassis ground speed. */
#define RESPONSE_RPM 300.0f
#define RESPONSE_PULSE_MS 300U
#define RESPONSE_ALIGN_TIMEOUT_MS 1000U
#define RESPONSE_STOP_TIMEOUT_MS 1000U
#define RESPONSE_THRESHOLD_RPM 50
#define RESPONSE_STOP_RPM 20

typedef enum {
    RESPONSE_DISARMED, RESPONSE_READY, RESPONSE_ALIGN,
    RESPONSE_DRIVE, RESPONSE_STOPPING, RESPONSE_DONE, RESPONSE_FAULT
} response_state_t;
typedef enum {
    RESPONSE_OK, RESPONSE_CANCELLED, RESPONSE_CAN_LOST,
    RESPONSE_TIMING, RESPONSE_ALIGN_TIMEOUT, RESPONSE_ALIGNMENT_LOST,
    RESPONSE_STOP_TIMEOUT
} response_fault_t;
typedef struct {
    uint8_t valid;
    float steering_error_deg;
    int16_t rpm[4];
    uint32_t count[4], rx_ms[4];
} response_feedback_t;
typedef struct {
    float forward, left, speed; /* direction and normalized drive reference */
    uint8_t presteer, cut;
} response_output_t;
typedef struct {
    response_state_t state;
    response_fault_t fault;
    int32_t session, id;
    float forward, left;
    uint32_t received_ms, command_ms, stop_ms;
    uint32_t first_ms[4], confirm_ms[4], observed_ms[4];
    uint8_t wheel_mask, commanded;
} response_debug_t;
extern response_debug_t g_response_test;

void response_test_arm(int32_t session);
void response_test_cancel(void);
const char *response_test_start(int32_t session, int32_t id, int32_t forward,
                                int32_t left, const response_feedback_t *feedback,
                                uint32_t now);
response_output_t response_test_update(const response_feedback_t *feedback, uint32_t now);
#endif
