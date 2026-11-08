#ifndef OPS_COMM_TEST_H
#define OPS_COMM_TEST_H

#include "ops_positioning.h"

typedef enum {
    OPS_TEST_WAIT_INIT = 0, /* MCU has not yet waited 16 s */
    OPS_TEST_WAIT_LINK = 1,
    OPS_TEST_SEND = 2,
    OPS_TEST_VERIFY = 3,
    OPS_TEST_MONITOR = 4,
    OPS_TEST_FAILED = 5
} ops_test_phase_t;

typedef enum {
    OPS_TEST_REQUEST_NONE = 0,
    OPS_TEST_REQUEST_RUN = 1,   /* ACT0 -> X -> Y -> angle */
    OPS_TEST_REQUEST_ZERO = 2,
    OPS_TEST_REQUEST_X = 3,
    OPS_TEST_REQUEST_Y = 4,
    OPS_TEST_REQUEST_ANGLE = 5
} ops_test_request_t;

typedef struct {
    ops_position_t position;
    float test_x_mm;
    float test_y_mm;
    float test_angle_deg;
    float delta_x_mm;       /* relative to most recent successful test */
    float delta_y_mm;
    float delta_angle_deg;
    uint32_t uptime_ms;
    uint32_t rx_age_ms;
    uint32_t frames_per_second;
    uint32_t phase;         /* ops_test_phase_t */
    uint32_t step;          /* 0=ACT0, 1=ACTX, 2=ACTY, 3=ACTJ */
    uint32_t verified_mask; /* bit0=zero, bit1=X, bit2=Y, bit3=heading */
    uint32_t failure;       /* 0=none, 1=TX failure, 2=readback timeout */
    uint32_t request;       /* write ops_test_request_t from debugger */
} ops_test_status_t;

extern volatile ops_test_status_t g_ops_test;
void ops_comm_test_init(void);
void ops_comm_test_tick(void);

#endif
