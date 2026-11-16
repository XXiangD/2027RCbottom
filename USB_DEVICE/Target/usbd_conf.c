#include "usbd_core.h"
#include "usbd_cdc.h"
#include "usb_otg.h"
#include "usbd_cdc_if.h"

static USBD_StatusTypeDef status(HAL_StatusTypeDef result)
{
    return result == HAL_OK ? USBD_OK : result == HAL_BUSY ? USBD_BUSY : USBD_FAIL;
}

USBD_StatusTypeDef USBD_LL_Init(USBD_HandleTypeDef *pdev)
{
    pdev->pData = &hpcd_USB_OTG_FS;
    hpcd_USB_OTG_FS.pData = pdev;
    MX_USB_OTG_FS_PCD_Init();
    /* FIFO sizes are 32-bit words: 128 + 64 + 112 + 16 = 320 (FS capacity). */
    if (HAL_PCDEx_SetRxFiFo(&hpcd_USB_OTG_FS, 128) != HAL_OK ||
        HAL_PCDEx_SetTxFiFo(&hpcd_USB_OTG_FS, 0, 64) != HAL_OK ||
        HAL_PCDEx_SetTxFiFo(&hpcd_USB_OTG_FS, 1, 112) != HAL_OK ||
        HAL_PCDEx_SetTxFiFo(&hpcd_USB_OTG_FS, 2, 16) != HAL_OK) {
        return USBD_FAIL;
    }
    return USBD_OK;
}
USBD_StatusTypeDef USBD_LL_DeInit(USBD_HandleTypeDef *pdev)
{ return status(HAL_PCD_DeInit(pdev->pData)); }
USBD_StatusTypeDef USBD_LL_Start(USBD_HandleTypeDef *pdev)
{ return status(HAL_PCD_Start(pdev->pData)); }
USBD_StatusTypeDef USBD_LL_Stop(USBD_HandleTypeDef *pdev)
{ return status(HAL_PCD_Stop(pdev->pData)); }
USBD_StatusTypeDef USBD_LL_OpenEP(USBD_HandleTypeDef *pdev, uint8_t addr, uint8_t type, uint16_t size)
{ return status(HAL_PCD_EP_Open(pdev->pData, addr, size, type)); }
USBD_StatusTypeDef USBD_LL_CloseEP(USBD_HandleTypeDef *pdev, uint8_t addr)
{ return status(HAL_PCD_EP_Close(pdev->pData, addr)); }
USBD_StatusTypeDef USBD_LL_FlushEP(USBD_HandleTypeDef *pdev, uint8_t addr)
{ return status(HAL_PCD_EP_Flush(pdev->pData, addr)); }
USBD_StatusTypeDef USBD_LL_StallEP(USBD_HandleTypeDef *pdev, uint8_t addr)
{ return status(HAL_PCD_EP_SetStall(pdev->pData, addr)); }
USBD_StatusTypeDef USBD_LL_ClearStallEP(USBD_HandleTypeDef *pdev, uint8_t addr)
{ return status(HAL_PCD_EP_ClrStall(pdev->pData, addr)); }
uint8_t USBD_LL_IsStallEP(USBD_HandleTypeDef *pdev, uint8_t addr)
{
    PCD_HandleTypeDef *pcd = pdev->pData;
    return (addr & 0x80) ? pcd->IN_ep[addr & 0x7f].is_stall : pcd->OUT_ep[addr].is_stall;
}
USBD_StatusTypeDef USBD_LL_SetUSBAddress(USBD_HandleTypeDef *pdev, uint8_t addr)
{ return status(HAL_PCD_SetAddress(pdev->pData, addr)); }
USBD_StatusTypeDef USBD_LL_Transmit(USBD_HandleTypeDef *pdev, uint8_t addr, uint8_t *buf, uint32_t size)
{ return status(HAL_PCD_EP_Transmit(pdev->pData, addr, buf, size)); }
USBD_StatusTypeDef USBD_LL_PrepareReceive(USBD_HandleTypeDef *pdev, uint8_t addr, uint8_t *buf, uint32_t size)
{ return status(HAL_PCD_EP_Receive(pdev->pData, addr, buf, size)); }
uint32_t USBD_LL_GetRxDataSize(USBD_HandleTypeDef *pdev, uint8_t addr)
{ return HAL_PCD_EP_GetRxCount(pdev->pData, addr); }
void USBD_LL_Delay(uint32_t delay) { HAL_Delay(delay); }

void HAL_PCD_SetupStageCallback(PCD_HandleTypeDef *pcd)
{ USBD_LL_SetupStage(pcd->pData, (uint8_t *)pcd->Setup); }
void HAL_PCD_DataOutStageCallback(PCD_HandleTypeDef *pcd, uint8_t ep)
{ USBD_LL_DataOutStage(pcd->pData, ep, pcd->OUT_ep[ep].xfer_buff); }
void HAL_PCD_DataInStageCallback(PCD_HandleTypeDef *pcd, uint8_t ep)
{ USBD_LL_DataInStage(pcd->pData, ep, pcd->IN_ep[ep].xfer_buff); }
void HAL_PCD_SOFCallback(PCD_HandleTypeDef *pcd) { USBD_LL_SOF(pcd->pData); }
void HAL_PCD_ResetCallback(PCD_HandleTypeDef *pcd)
{
    CDC_Reset_FS();
    USBD_LL_SetSpeed(pcd->pData, USBD_SPEED_FULL);
    USBD_LL_Reset(pcd->pData);
}
void HAL_PCD_SuspendCallback(PCD_HandleTypeDef *pcd)
{
    USBD_LL_Suspend(pcd->pData);
    /* Keep the CPU and remote-control scheduler running while USB is idle. */
}
void HAL_PCD_ResumeCallback(PCD_HandleTypeDef *pcd) { USBD_LL_Resume(pcd->pData); }
void HAL_PCD_ConnectCallback(PCD_HandleTypeDef *pcd) { USBD_LL_DevConnected(pcd->pData); }
void HAL_PCD_DisconnectCallback(PCD_HandleTypeDef *pcd)
{
    CDC_Reset_FS();
    USBD_LL_DevDisconnected(pcd->pData);
}
void HAL_PCD_ISOINIncompleteCallback(PCD_HandleTypeDef *pcd, uint8_t ep)
{ USBD_LL_IsoINIncomplete(pcd->pData, ep); }
void HAL_PCD_ISOOUTIncompleteCallback(PCD_HandleTypeDef *pcd, uint8_t ep)
{ USBD_LL_IsoOUTIncomplete(pcd->pData, ep); }

void *USBD_static_malloc(uint32_t size)
{
    static uint32_t memory[(sizeof(USBD_CDC_HandleTypeDef) + 3) / 4];
    return size <= sizeof(memory) ? memory : NULL;
}
void USBD_static_free(void *ptr) { (void)ptr; }
