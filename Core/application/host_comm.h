#ifndef HOST_COMM_H
#define HOST_COMM_H
#include <stdint.h>
/* USB: out_x,out_y\n -> uart_y,uart_x (legacy mapping). USART1 stays on OPS.
 * Vision mode consumes these as forward_cm,left_cm after explicit RC arming. */
extern volatile int32_t uart_x;
extern volatile int32_t uart_y;
typedef struct {
    uint32_t rx_bytes, valid_lines, invalid_lines, tx_dropped, last_frame_ms;
} host_comm_debug_t;
extern volatile host_comm_debug_t g_host_comm;
void host_comm_init(void);
void host_comm_receive(const uint8_t *data, uint32_t length);
void host_comm_reset_session(void);
/* Existing application API names; transport is now USB CDC. */
void uart_queue_send(const char *data, uint16_t length);
/* Best effort telemetry; reserve queue capacity for command/pose replies. */
void host_comm_send_diagnostic(const char *data, uint16_t length);
void process_uart_queue(void);
#endif
