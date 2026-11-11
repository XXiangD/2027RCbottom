/** OPS-9 V3.3: USART1, 115200 8N1, 0D 0A + 6 float32 LE + 0A 0D. */
#ifndef OPS_POSITIONING_H
#define OPS_POSITIONING_H

#include "stm32f4xx_hal.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* UART1 is dedicated to OPS. Legacy host text must not be sent to this port. */
#define OPS_UART1_ENABLED 1
#define OPS_RX_TIMEOUT_MS 100U

typedef struct {
    float x;             /* mm */
    float y;             /* mm */
    float angle;         /* heading, degrees */
    float pitch;         /* degrees */
    float roll;          /* degrees */
    float angular_rate;  /* degrees/s */
    uint32_t sample_ms;   /* HAL_GetTick at frame completion; atomic with pose */
    uint32_t sequence;    /* increments only on accepted complete frames */
    uint8_t valid;        /* finite, complete frame received within 100 ms */
} ops_position_t;

typedef struct {
    uint32_t rx_bytes;
    uint32_t frames;
    uint32_t bad_tail;
    uint32_t nonfinite_frames;
    uint32_t uart_errors;
    uint32_t last_uart_error;
    uint32_t rx_rearm_errors;
    uint32_t last_frame_ms;
    uint32_t tx_frames;
    uint32_t tx_errors;
    uint32_t last_tx_ms;
    uint8_t last_tx[8];
    uint8_t last_tx_len;
} ops_link_stats_t;

/* Live debugger counters. A successful TX alone does not prove OPS accepted it. */
extern volatile ops_link_stats_t g_ops_link;

void ops_positioning_init(void);
void ops_positioning_poll(void); /* main loop: timeout and UART error recovery */
const ops_position_t *ops_get_position(void); /* legacy pointer; prefer snapshot */
void ops_copy_position(ops_position_t *position);

/* Main context only. Binary commands, no NUL/CR/LF; >=10 ms between commands.
 * HAL_BUSY means retry later. ACTR calibration is deliberately not exposed. */
HAL_StatusTypeDef ops_reset_position(void);
HAL_StatusTypeDef ops_set_x(float x_mm);
HAL_StatusTypeDef ops_set_y(float y_mm);
HAL_StatusTypeDef ops_set_angle(float angle_deg);

#ifdef __cplusplus
}
#endif
#endif
