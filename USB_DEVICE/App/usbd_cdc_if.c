#include "usbd_cdc_if.h"
#include "usb_device.h"
#include "host_comm.h"

static uint8_t rx_buffer[CDC_DATA_FS_MAX_PACKET_SIZE];
static uint8_t tx_buffer[128];
static uint8_t line_coding[7] = {0x00, 0xc2, 0x01, 0x00, 0, 0, 8};
static volatile uint32_t rx_length;
static volatile uint8_t rx_pending;
static volatile uint8_t port_open;
static volatile uint32_t session;

void CDC_Reset_FS(void)
{
    rx_pending = 0;
    port_open = 0;
    ++session;
}
static int8_t CDC_Init_FS(void)
{
    CDC_Reset_FS();
    USBD_CDC_SetTxBuffer(&hUsbDeviceFS, tx_buffer, 0);
    USBD_CDC_SetRxBuffer(&hUsbDeviceFS, rx_buffer);
    return USBD_OK;
}
static int8_t CDC_DeInit_FS(void)
{
    CDC_Reset_FS();
    return USBD_OK;
}
static int8_t CDC_Control_FS(uint8_t command, uint8_t *buffer, uint16_t length)
{
    switch (command) {
    case CDC_SET_LINE_CODING:
        if (length == sizeof(line_coding)) memcpy(line_coding, buffer, length);
        break;
    case CDC_GET_LINE_CODING:
        if (length == sizeof(line_coding)) memcpy(buffer, line_coding, length);
        break;
    case CDC_SET_CONTROL_LINE_STATE: {
        const USBD_SetupReqTypedef *request = (const USBD_SetupReqTypedef *)buffer;
        uint8_t open = (request->wValue & 1U) != 0;
        if (open != port_open) {
            port_open = open;
            ++session;
        }
        break;
    }
    default: break;
    }
    return USBD_OK;
}
static int8_t CDC_Receive_FS(uint8_t *buffer, uint32_t *length)
{
    (void)buffer;
    rx_length = *length;
    __DMB();
    rx_pending = 1;
    /* Keep OUT NAKed until foreground consumes the packet. */
    return USBD_OK;
}
static int8_t CDC_TransmitCplt_FS(uint8_t *buffer, uint32_t *length, uint8_t ep)
{
    (void)buffer; (void)length; (void)ep;
    return USBD_OK;
}
USBD_CDC_ItfTypeDef USBD_Interface_fops_FS = {
    CDC_Init_FS, CDC_DeInit_FS, CDC_Control_FS, CDC_Receive_FS, CDC_TransmitCplt_FS
};

void CDC_Poll_FS(void)
{
    static uint32_t observed_session;
    uint8_t packet[CDC_DATA_FS_MAX_PACKET_SIZE];
    uint32_t length = 0;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint32_t current_session = session;
    if (rx_pending && hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED) {
        length = rx_length <= sizeof(packet) ? rx_length : 0;
        memcpy(packet, rx_buffer, length);
        rx_pending = 0;
        USBD_CDC_SetRxBuffer(&hUsbDeviceFS, rx_buffer);
        USBD_CDC_ReceivePacket(&hUsbDeviceFS);
    }
    __set_PRIMASK(mask);
    if (observed_session != current_session) {
        observed_session = current_session;
        host_comm_reset_session();
    }
    if (length) host_comm_receive(packet, length);
    process_uart_queue();
}

uint8_t CDC_Transmit_FS(uint8_t *buffer, uint16_t length)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint8_t result = USBD_FAIL;
    USBD_CDC_HandleTypeDef *cdc = hUsbDeviceFS.pClassData;
    if (hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED && port_open && cdc &&
        length <= sizeof(tx_buffer)) {
        if (cdc->TxState) {
            result = USBD_BUSY;
        } else {
            /* Own the in-flight data so caller can immediately reuse its queue slot. */
            memcpy(tx_buffer, buffer, length);
            USBD_CDC_SetTxBuffer(&hUsbDeviceFS, tx_buffer, length);
            result = USBD_CDC_TransmitPacket(&hUsbDeviceFS);
        }
    }
    __set_PRIMASK(mask);
    return result;
}
