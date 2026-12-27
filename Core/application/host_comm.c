#include "host_comm.h"
#include "host_protocol.h"
#include "main.h"
#include "usbd_cdc_if.h"
#include "robot_control.h"
#include "response_test.h"
#include <stdio.h>
#include <string.h>

volatile int32_t uart_x;
volatile int32_t uart_y;
volatile host_comm_debug_t g_host_comm;
static host_parser_t parser;
#define TX_QUEUE_SIZE 32U
typedef struct { uint8_t data[128]; uint16_t length; } tx_item_t;
static tx_item_t tx_queue[TX_QUEUE_SIZE];
static volatile uint16_t tx_head;
static volatile uint16_t tx_tail;

void host_comm_reset_session(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    host_parser_reset(&parser);
    tx_head = tx_tail = 0;
    __set_PRIMASK(mask);
}
void host_comm_init(void)
{
    host_comm_reset_session();
    uart_x = uart_y = 0;
    memset((void *)&g_host_comm, 0, sizeof(g_host_comm));
}
void uart_queue_send(const char *data, uint16_t length)
{
    if (!data || !length) return;
    if (length > sizeof(tx_queue[0].data)) length = sizeof(tx_queue[0].data);
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint16_t next = (tx_head + 1U) % TX_QUEUE_SIZE;
    if (next == tx_tail) {
        ++g_host_comm.tx_dropped;
    } else {
        memcpy(tx_queue[tx_head].data, data, length);
        tx_queue[tx_head].length = length;
        tx_head = next;
    }
    __set_PRIMASK(mask);
}
void process_uart_queue(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (tx_tail != tx_head) {
        uint8_t result = CDC_Transmit_FS(tx_queue[tx_tail].data, tx_queue[tx_tail].length);
        /* USB copies accepted data. Retain busy items; drop disconnected logs. */
        if (result != USBD_BUSY) tx_tail = (tx_tail + 1U) % TX_QUEUE_SIZE;
    }
    __set_PRIMASK(mask);
}
void host_comm_send_diagnostic(const char *data, uint16_t length)
{
    if (!data || !length || length >= sizeof(tx_queue[0].data)) return;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint16_t used = (tx_head + TX_QUEUE_SIZE - tx_tail) % TX_QUEUE_SIZE;
    if (used < 8U) uart_queue_send(data, length);
    else ++g_host_comm.tx_dropped;
    __set_PRIMASK(mask);
}
static void line_received(void *context, int valid, int32_t y, int32_t x)
{
    (void)context;
#if VISION_NO_OPS_RESPONSE_TEST
    (void)valid; (void)y; (void)x;
    static const char requires_test[] = "ERR response_test_requires_R\r\n";
    uart_queue_send(requires_test, sizeof(requires_test) - 1U);
    return;
#endif
    char reply[80];
    if (valid) {
        uint32_t mask = __get_PRIMASK();
        __disable_irq();
        uart_y = y;
        uart_x = x;
        ++g_host_comm.valid_lines;
        g_host_comm.last_frame_ms = HAL_GetTick();
        __set_PRIMASK(mask);
        int n = snprintf(reply, sizeof(reply), "OK uart_y=%ld uart_x=%ld\r\n", (long)y, (long)x);
        uart_queue_send(reply, (uint16_t)n);
    } else {
        ++g_host_comm.invalid_lines;
        static const char error[] = "ERR invalid coordinates\r\n";
        uart_queue_send(error, sizeof(error) - 1U);
    }
}
static void packet_received(void *context, int kind, const int32_t values[5])
{
    if (kind >= 2 && kind <= 4) robot_control_host_packet(kind, values);
    else line_received(context, kind == 1, values[0], values[1]);
}
void host_comm_receive(const uint8_t *data, uint32_t length)
{
    g_host_comm.rx_bytes += length;
    host_parser_feed_packets(&parser, data, length, packet_received, NULL);
}
