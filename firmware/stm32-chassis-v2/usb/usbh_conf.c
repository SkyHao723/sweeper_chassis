#include "usbh_conf.h"
#include "usbh_core.h"
#include "stm32f1xx_hal.h"

extern void Delay_ms(uint32_t ms);

HCD_HandleTypeDef hhcd;
USBH_HandleTypeDef hUsbHostFS;

void HAL_Delay(uint32_t Delay)
{
  Delay_ms(Delay);
}

void USBH_Delay(uint32_t Delay)
{
  Delay_ms(Delay);
}

void HAL_HCD_MspInit(HCD_HandleTypeDef *hcdHandle)
{
  (void)hcdHandle;
  RCC->AHBENR |= RCC_AHBENR_OTGFSEN;
  __DSB();
  NVIC_SetPriority(OTG_FS_IRQn, 5U);
  NVIC_EnableIRQ(OTG_FS_IRQn);
}

void HAL_HCD_MspDeInit(HCD_HandleTypeDef *hcdHandle)
{
  (void)hcdHandle;
  NVIC_DisableIRQ(OTG_FS_IRQn);
  RCC->AHBENR &= ~RCC_AHBENR_OTGFSEN;
}

void OTG_FS_IRQHandler(void)
{
  HAL_HCD_IRQHandler(&hhcd);
}

void HAL_HCD_SOF_Callback(HCD_HandleTypeDef *hhcdHandle)
{
  USBH_LL_IncTimer(hhcdHandle->pData);
}

void HAL_HCD_Connect_Callback(HCD_HandleTypeDef *hhcdHandle)
{
  USBH_LL_Connect(hhcdHandle->pData);
}

void HAL_HCD_Disconnect_Callback(HCD_HandleTypeDef *hhcdHandle)
{
  USBH_LL_Disconnect(hhcdHandle->pData);
}

void HAL_HCD_PortEnabled_Callback(HCD_HandleTypeDef *hhcdHandle)
{
  USBH_LL_PortEnabled(hhcdHandle->pData);
}

void HAL_HCD_PortDisabled_Callback(HCD_HandleTypeDef *hhcdHandle)
{
  USBH_LL_PortDisabled(hhcdHandle->pData);
}

void HAL_HCD_HC_NotifyURBChange_Callback(HCD_HandleTypeDef *hhcdHandle,
                                         uint8_t chnum,
                                         HCD_URBStateTypeDef urb_state)
{
  (void)hhcdHandle;
  (void)chnum;
  (void)urb_state;
}

USBH_StatusTypeDef USBH_LL_Init(USBH_HandleTypeDef *phost)
{
  hhcd.Instance = USB_OTG_FS;
  hhcd.Init.Host_channels = 8U;
  hhcd.Init.low_power_enable = 0U;
  hhcd.Init.lpm_enable = 0U;
  hhcd.Init.phy_itface = HCD_PHY_EMBEDDED;
  hhcd.Init.Sof_enable = 1U;
  hhcd.Init.speed = HCD_SPEED_FULL;
  hhcd.Init.vbus_sensing_enable = 0U;
  hhcd.Init.use_dedicated_ep1 = 0U;
  hhcd.pData = phost;
  phost->pData = &hhcd;

  if (HAL_HCD_Init(&hhcd) != HAL_OK)
    return USBH_FAIL;

  USBH_LL_SetTimer(phost, HAL_HCD_GetCurrentFrame(&hhcd));
  return USBH_OK;
}

USBH_StatusTypeDef USBH_LL_DeInit(USBH_HandleTypeDef *phost)
{
  hhcd.pData = phost;
  return (HAL_HCD_DeInit(&hhcd) == HAL_OK) ? USBH_OK : USBH_FAIL;
}

USBH_StatusTypeDef USBH_LL_Start(USBH_HandleTypeDef *phost)
{
  hhcd.pData = phost;
  return (HAL_HCD_Start(&hhcd) == HAL_OK) ? USBH_OK : USBH_FAIL;
}

USBH_StatusTypeDef USBH_LL_Stop(USBH_HandleTypeDef *phost)
{
  hhcd.pData = phost;
  return (HAL_HCD_Stop(&hhcd) == HAL_OK) ? USBH_OK : USBH_FAIL;
}

USBH_SpeedTypeDef USBH_LL_GetSpeed(USBH_HandleTypeDef *phost)
{
  uint32_t speed = HAL_HCD_GetCurrentSpeed(&hhcd);
  phost->device.speed = speed;
  if (speed == HCD_DEVICE_SPEED_FULL)
    return USBH_SPEED_FULL;
  if (speed == HCD_DEVICE_SPEED_LOW)
    return USBH_SPEED_LOW;
  return USBH_SPEED_HIGH;
}

USBH_StatusTypeDef USBH_LL_ResetPort(USBH_HandleTypeDef *phost)
{
  (void)phost;
  return (HAL_HCD_ResetPort(&hhcd) == HAL_OK) ? USBH_OK : USBH_FAIL;
}

uint32_t USBH_LL_GetLastXferSize(USBH_HandleTypeDef *phost, uint8_t pipe)
{
  (void)phost;
  return HAL_HCD_HC_GetXferCount(&hhcd, pipe);
}

USBH_StatusTypeDef USBH_LL_OpenPipe(USBH_HandleTypeDef *phost,
                                           uint8_t pipe,
                                           uint8_t epnum,
                                           uint8_t dev_address,
                                           uint8_t speed,
                                           uint8_t ep_type,
                                           uint16_t mps)
{
  (void)phost;
  return (HAL_HCD_HC_Init(&hhcd, pipe, epnum, dev_address, speed, ep_type, mps) == HAL_OK)
           ? USBH_OK : USBH_FAIL;
}

USBH_StatusTypeDef USBH_LL_ClosePipe(USBH_HandleTypeDef *phost, uint8_t pipe)
{
  (void)phost;
  return (HAL_HCD_HC_Halt(&hhcd, pipe) == HAL_OK) ? USBH_OK : USBH_FAIL;
}

USBH_StatusTypeDef USBH_LL_SubmitURB(USBH_HandleTypeDef *phost,
                                            uint8_t pipe,
                                            uint8_t direction,
                                            uint8_t ep_type,
                                            uint8_t token,
                                            uint8_t *pbuff,
                                            uint16_t length,
                                            uint8_t do_ping)
{
  (void)phost;
  return (HAL_HCD_HC_SubmitRequest(&hhcd, pipe, direction, ep_type, token,
                                   pbuff, length, do_ping) == HAL_OK)
           ? USBH_OK : USBH_FAIL;
}

USBH_URBStateTypeDef USBH_LL_GetURBState(USBH_HandleTypeDef *phost, uint8_t pipe)
{
  (void)phost;
  return (USBH_URBStateTypeDef)HAL_HCD_HC_GetURBState(&hhcd, pipe);
}

USBH_StatusTypeDef USBH_LL_DriverVBUS(USBH_HandleTypeDef *phost, uint8_t state)
{
  (void)phost;
  if (state != 0U)
  {
    GPIOA->BSRR = GPIO_BSRR_BS8;
    USBH_Delay(50U);
  }
  else
  {
    GPIOA->BSRR = GPIO_BSRR_BR8;
  }
  return USBH_OK;
}

USBH_StatusTypeDef USBH_LL_SetToggle(USBH_HandleTypeDef *phost, uint8_t pipe, uint8_t toggle)
{
  (void)phost;
  if ((phost->Pipes[pipe] & 0x80U) != 0U)
    hhcd.hc[pipe].toggle_in = toggle;
  else
    hhcd.hc[pipe].toggle_out = toggle;
  return USBH_OK;
}

uint8_t USBH_LL_GetToggle(USBH_HandleTypeDef *phost, uint8_t pipe)
{
  if ((phost->Pipes[pipe] & 0x80U) != 0U)
    return hhcd.hc[pipe].toggle_in;
  return hhcd.hc[pipe].toggle_out;
}
