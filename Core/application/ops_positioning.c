#include "ops_positioning.h"
#include "usart.h"
#include <string.h>

#define OPS_FRAME_SIZE 28U
#define OPS_COMMAND_GAP_MS 10U

static uint8_t rx_byte;
static uint8_t frame[OPS_FRAME_SIZE];
static uint8_t frame_used;
static volatile uint8_t recovery_pending;
static ops_position_t current_position;
volatile ops_link_stats_t g_ops_link;

/* Check IEEE754 bits explicitly: this also works in the project's -Ofast build. */
static int finite_float(float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    return (bits & 0x7F800000U) != 0x7F800000U;
}

static float read_float_le(const uint8_t *bytes)
{
    uint32_t bits = (uint32_t)bytes[0] | ((uint32_t)bytes[1] << 8) |
                    ((uint32_t)bytes[2] << 16) | ((uint32_t)bytes[3] << 24);
    float value;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

/* Preserve any possible next header after a corrupt/truncated frame. */
static void resync_frame(void)
{
    for (uint8_t i = 1; i < OPS_FRAME_SIZE; ++i) {
        if (frame[i] == 0x0D &&
            (i == OPS_FRAME_SIZE - 1U || frame[i + 1U] == 0x0A)) {
            frame_used = OPS_FRAME_SIZE - i;
            memmove(frame, frame + i, frame_used);
            return;
        }
    }
    frame_used = 0;
}

/* Same six-float order as the manual's STM32F407 example. Fragments and
 * consecutive frames are handled as one byte stream, without relying on IDLE. */
static void receive_byte(uint8_t byte)
{
    g_ops_link.rx_bytes++;
    if (frame_used == 0 && byte != 0x0D) {
        return;
    }
    if (frame_used == 1 && byte != 0x0A) {
        frame_used = (byte == 0x0D) ? 1U : 0U;
        return;
    }
    frame[frame_used++] = byte;
    if (frame_used != OPS_FRAME_SIZE) {
        return;
    }
    if (frame[26] != 0x0A || frame[27] != 0x0D) {
        g_ops_link.bad_tail++;
        resync_frame();
        return;
    }

    float values[6];
    for (uint8_t i = 0; i < 6; ++i) {
        values[i] = read_float_le(&frame[2U + 4U * i]);
        if (!finite_float(values[i])) {
            g_ops_link.nonfinite_frames++;
            current_position.valid = 0;
            frame_used = 0;
            return;
        }
    }
    current_position.angle = values[0];
    current_position.pitch = values[1];
    current_position.roll = values[2];
    current_position.x = values[3];
    current_position.y = values[4];
    current_position.angular_rate = values[5];
    current_position.valid = 1;
    current_position.sample_ms = HAL_GetTick();
    current_position.sequence++;
    g_ops_link.last_frame_ms = current_position.sample_ms;
    g_ops_link.frames++;
    frame_used = 0;
}

static void arm_receive(void)
{
    if (HAL_UART_Receive_IT(&huart1, &rx_byte, 1) != HAL_OK) {
        g_ops_link.rx_rearm_errors++;
        recovery_pending = 1;
    }
}

void ops_positioning_init(void)
{
    memset(&current_position, 0, sizeof(current_position));
    memset((void *)&g_ops_link, 0, sizeof(g_ops_link));
    frame_used = 0;
    recovery_pending = 0;
    /* The official example uses RXNE. No UART RX DMA stream is needed. */
    arm_receive();
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart->Instance == USART1) {
        receive_byte(rx_byte);
        arm_receive();
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart->Instance == USART1) {
        g_ops_link.uart_errors++;
        g_ops_link.last_uart_error = uart->ErrorCode;
        current_position.valid = 0;
        recovery_pending = 1;
    }
}

void ops_positioning_poll(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (recovery_pending) {
        /* Defer recovery until HAL_UART_IRQHandler has finished handling ORE/FE. */
        recovery_pending = 0;
        HAL_UART_AbortReceive(&huart1);
        frame_used = 0;
        arm_receive();
    }
    if (HAL_GetTick() - g_ops_link.last_frame_ms > OPS_RX_TIMEOUT_MS) {
        current_position.valid = 0;
    }
    __set_PRIMASK(primask);
}

const ops_position_t *ops_get_position(void)
{
    return &current_position;
}

void ops_copy_position(ops_position_t *position)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    *position = current_position;
    __set_PRIMASK(primask);
}

static HAL_StatusTypeDef send_command(uint8_t command, const float *value)
{
    uint8_t bytes[8] = {'A', 'C', 'T', command};
    uint16_t length = 4;
    if (value != NULL) {
        if (!finite_float(*value)) {
            return HAL_ERROR;
        }
        uint32_t bits;
        memcpy(&bits, value, sizeof(bits));
        for (uint8_t i = 0; i < 4; ++i) {
            bytes[4U + i] = (uint8_t)(bits >> (8U * i));
        }
        length = 8;
    }
    if (g_ops_link.last_tx_len != 0 &&
        HAL_GetTick() - g_ops_link.last_tx_ms < OPS_COMMAND_GAP_MS) {
        return HAL_BUSY;
    }

    /* At most 8 bytes (~0.7 ms at 115200); receive IRQ remains enabled. */
    HAL_StatusTypeDef result = HAL_UART_Transmit(&huart1, bytes, length, 20);
    if (result == HAL_BUSY) {
        return result;
    }
    g_ops_link.last_tx_ms = HAL_GetTick();
    g_ops_link.last_tx_len = (uint8_t)length;
    for (uint16_t i = 0; i < length; ++i) {
        g_ops_link.last_tx[i] = bytes[i];
    }
    if (result == HAL_OK) {
        g_ops_link.tx_frames++;
    } else {
        g_ops_link.tx_errors++;
    }
    return result;
}

HAL_StatusTypeDef ops_reset_position(void) { return send_command('0', NULL); }
HAL_StatusTypeDef ops_set_x(float x_mm) { return send_command('X', &x_mm); }
HAL_StatusTypeDef ops_set_y(float y_mm) { return send_command('Y', &y_mm); }
HAL_StatusTypeDef ops_set_angle(float angle_deg) { return send_command('J', &angle_deg); }
