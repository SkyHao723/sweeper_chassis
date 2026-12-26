#include "usbh_conf.h"
#include "usbh_core.h"
#include "usbh_ioreq.h"
#include "usbh_pipes.h"
#include "usbh_ctlreq.h"
#include "usb_gamepad.h"
#include <stdio.h>

extern USBH_HandleTypeDef hUsbHostFS;
extern void Board_UartSend(const char *text);

typedef struct
{
  uint8_t state;
  uint8_t in_pipe;
  uint8_t in_ep;
  uint8_t report_len;
  uint8_t poll;
  uint8_t enabled;
  uint32_t timer;
  uint8_t buf[64];
} Gamepad_ClassDataTypeDef;

static Gamepad_ClassDataTypeDef s_class;
static Gamepad_StateTypeDef s_state;
static uint32_t s_last_log_task;

static USBH_StatusTypeDef Gamepad_InterfaceInit(USBH_HandleTypeDef *phost);
static USBH_StatusTypeDef Gamepad_InterfaceDeInit(USBH_HandleTypeDef *phost);
static USBH_StatusTypeDef Gamepad_ClassRequests(USBH_HandleTypeDef *phost);
static USBH_StatusTypeDef Gamepad_ClassBgndProcess(USBH_HandleTypeDef *phost);
static USBH_StatusTypeDef Gamepad_ClassSOFProcess(USBH_HandleTypeDef *phost);

static USBH_ClassTypeDef Gamepad_Class =
{
  "Gamepad",
  0x03U,
  Gamepad_InterfaceInit,
  Gamepad_InterfaceDeInit,
  Gamepad_ClassRequests,
  Gamepad_ClassBgndProcess,
  Gamepad_ClassSOFProcess,
  NULL
};

static void Gamepad_LogState(void)
{
  char line[160];
  (void)snprintf(line, sizeof(line),
                 "[gamepad] X=%u Y=%u RX=%u RY=%u Z=%u BTN=%02X LS=%u RS=%u HAT=%u FRAMES=%lu\r\n",
                 (unsigned)s_state.x_raw,
                 (unsigned)s_state.y_raw,
                 (unsigned)s_state.rx_raw,
                 (unsigned)s_state.ry_raw,
                 (unsigned)s_state.z_raw,
                 (unsigned)s_state.buttons,
                 (unsigned)s_state.ls,
                 (unsigned)s_state.rs,
                 (unsigned)s_state.hat,
                 (unsigned long)s_state.frames);
  Board_UartSend(line);
  s_last_log_task = s_state.task_ticks;
}

static void Gamepad_ParseReport(const uint8_t *raw, uint32_t length)
{
  uint8_t i;
  uint8_t changed;
  uint8_t old_buttons;
  uint8_t old_hat;
  uint8_t old_ls;
  uint8_t old_rs;
  uint16_t old_x;
  uint16_t old_y;
  uint16_t old_rx;
  uint16_t old_ry;
  uint16_t old_z;

  if (length < 15U)
    return;

  old_buttons = s_state.buttons;
  old_hat = s_state.hat;
  old_ls = s_state.ls;
  old_rs = s_state.rs;
  old_x = s_state.x_raw;
  old_y = s_state.y_raw;
  old_rx = s_state.rx_raw;
  old_ry = s_state.ry_raw;
  old_z = s_state.z_raw;

  for (i = 0U; i < 15U; i++)
    s_state.raw[i] = raw[i];

  s_state.x_raw = (uint16_t)((uint16_t)raw[1] | ((uint16_t)raw[2] << 8));
  s_state.y_raw = (uint16_t)((uint16_t)raw[3] | ((uint16_t)raw[4] << 8));
  s_state.rx_raw = (uint16_t)((uint16_t)raw[5] | ((uint16_t)raw[6] << 8));
  s_state.ry_raw = (uint16_t)((uint16_t)raw[7] | ((uint16_t)raw[8] << 8));
  s_state.z_raw = (uint16_t)((uint16_t)raw[9] | ((uint16_t)raw[10] << 8));
  s_state.lx = (int32_t)s_state.x_raw - 32768;
  s_state.ly = 32767 - (int32_t)s_state.y_raw;
  s_state.rx = (int32_t)s_state.rx_raw - 32768;
  s_state.ry = 32767 - (int32_t)s_state.ry_raw;
  s_state.z = (int32_t)s_state.z_raw - 32768;
  s_state.buttons = raw[11];
  s_state.ls = (uint8_t)(raw[12] & 0x01U);
  s_state.rs = (uint8_t)((raw[12] >> 1) & 0x01U);
  s_state.hat = (uint8_t)((raw[12] >> 2) & 0x0FU);
  s_state.frames++;
  s_state.report_valid = 1U;

  if (s_state.frames == 1U)
  {
    Board_UartSend("[gamepad] first report:\r\n");
  }

  changed = (uint8_t)((s_state.buttons != old_buttons) ||
                      (s_state.hat != old_hat) ||
                      (s_state.ls != old_ls) ||
                      (s_state.rs != old_rs) ||
                      (s_state.x_raw != old_x) ||
                      (s_state.y_raw != old_y) ||
                      (s_state.rx_raw != old_rx) ||
                      (s_state.ry_raw != old_ry) ||
                      (s_state.z_raw != old_z));

  if ((s_state.frames == 1U) ||
      (changed && ((s_state.task_ticks - s_last_log_task) >= 20U)))
  {
    Gamepad_LogState();
  }
}

static USBH_StatusTypeDef Gamepad_InterfaceInit(USBH_HandleTypeDef *phost)
{
  USBH_InterfaceDescTypeDef *itf;
  USBH_EpDescTypeDef *ep;
  uint8_t interface;
  uint8_t i;
  uint8_t found;
  uint8_t pipe;
  uint8_t ep_addr;
  uint16_t mps;
  uint8_t poll;

  interface = USBH_FindInterface(phost, 0x03U, 0xFFU, 0xFFU);
  if ((interface == 0xFFU) || (interface >= USBH_MAX_NUM_INTERFACES))
  {
    Board_UartSend("[usb] no HID interface\r\n");
    return USBH_FAIL;
  }

  if (USBH_SelectInterface(phost, interface) != USBH_OK)
    return USBH_FAIL;

  itf = &phost->device.CfgDesc.Itf_Desc[interface];
  found = 0U;
  ep_addr = 0U;
  mps = 0U;
  poll = 1U;
  for (i = 0U; i < itf->bNumEndpoints && i < USBH_MAX_NUM_ENDPOINTS; i++)
  {
    ep = &itf->Ep_Desc[i];
    if (((ep->bEndpointAddress & 0x80U) != 0U) &&
        ((ep->bmAttributes & 0x03U) == USB_EP_TYPE_INTR))
    {
      ep_addr = ep->bEndpointAddress;
      mps = ep->wMaxPacketSize;
      poll = ep->bInterval;
      found = 1U;
      break;
    }
  }

  if ((found == 0U) || (mps == 0U))
  {
    Board_UartSend("[usb] no interrupt IN endpoint\r\n");
    return USBH_FAIL;
  }

  pipe = USBH_AllocPipe(phost, ep_addr);
  if (pipe == 0xFFU)
    return USBH_FAIL;

  if (USBH_OpenPipe(phost, pipe, ep_addr, phost->device.address,
                    phost->device.speed, USB_EP_TYPE_INTR, mps) != USBH_OK)
  {
    (void)USBH_FreePipe(phost, pipe);
    return USBH_FAIL;
  }

  USBH_LL_SetToggle(phost, pipe, 0U);
  s_class.state = 0U;
  s_class.in_pipe = pipe;
  s_class.in_ep = ep_addr;
  s_class.report_len = (uint8_t)((mps >= 15U) ? 15U : mps);
  s_class.poll = (uint8_t)((poll == 0U) ? 1U : poll);
  s_class.timer = 0U;
  s_class.enabled = 1U;

  {
    char line[96];
    (void)snprintf(line, sizeof(line), "[usb] HID ep=0x%02X mps=%u poll=%u\r\n",
                   (unsigned)ep_addr, (unsigned)mps, (unsigned)s_class.poll);
    Board_UartSend(line);
  }
  return USBH_OK;
}

static USBH_StatusTypeDef Gamepad_InterfaceDeInit(USBH_HandleTypeDef *phost)
{
  if (s_class.in_pipe < 16U)
  {
    (void)USBH_ClosePipe(phost, s_class.in_pipe);
    (void)USBH_FreePipe(phost, s_class.in_pipe);
  }
  s_class.enabled = 0U;
  s_class.state = 0U;
  s_class.in_pipe = 0xFFU;
  return USBH_OK;
}

static USBH_StatusTypeDef Gamepad_ClassRequests(USBH_HandleTypeDef *phost)
{
  (void)phost;
  return USBH_OK;
}

static USBH_StatusTypeDef Gamepad_ClassBgndProcess(USBH_HandleTypeDef *phost)
{
  USBH_URBStateTypeDef urb;
  uint32_t xfer;

  if (s_class.enabled == 0U)
    return USBH_OK;

  if (s_class.state == 0U)
  {
    if (USBH_InterruptReceiveData(phost, s_class.buf, s_class.report_len,
                                  s_class.in_pipe) == USBH_OK)
    {
      s_class.state = 1U;
      s_class.timer = phost->Timer;
    }
  }
  else
  {
    urb = USBH_LL_GetURBState(phost, s_class.in_pipe);
    if (urb == USBH_URB_DONE)
    {
      xfer = USBH_LL_GetLastXferSize(phost, s_class.in_pipe);
      Gamepad_ParseReport(s_class.buf, xfer);
      s_class.state = 0U;
    }
    else if (urb == USBH_URB_STALL)
    {
      (void)USBH_ClrFeature(phost, s_class.in_ep);
      s_class.state = 0U;
    }
  }
  return USBH_OK;
}

static USBH_StatusTypeDef Gamepad_ClassSOFProcess(USBH_HandleTypeDef *phost)
{
  if ((s_class.enabled != 0U) && (s_class.state == 1U) &&
      ((phost->Timer - s_class.timer) >= (uint32_t)s_class.poll))
  {
    s_class.state = 0U;
  }
  return USBH_OK;
}

static void Gamepad_UsrCallback(USBH_HandleTypeDef *phost, uint8_t id)
{
  (void)phost;
  switch (id)
  {
    case HOST_USER_CONNECTION:
      s_state.connected = 1U;
      Board_UartSend("[usb] device connected\r\n");
      break;
    case HOST_USER_CLASS_ACTIVE:
      s_state.ready = 1U;
      Board_UartSend("[usb] gamepad class active\r\n");
      break;
    case HOST_USER_DISCONNECTION:
      s_state.connected = 0U;
      s_state.ready = 0U;
      s_state.report_valid = 0U;
      s_class.enabled = 0U;
      Board_UartSend("[usb] disconnected\r\n");
      break;
    case HOST_USER_UNRECOVERED_ERROR:
      s_state.connected = 0U;
      s_state.ready = 0U;
      Board_UartSend("[usb] unrecovered error\r\n");
      break;
    default:
      break;
  }
}

void Gamepad_Init(void)
{
  s_state.connected = 0U;
  s_state.ready = 0U;
  s_state.report_valid = 0U;
  s_state.frames = 0U;
  s_state.task_ticks = 0U;
  s_class.in_pipe = 0xFFU;
  s_class.enabled = 0U;

  if (USBH_Init(&hUsbHostFS, Gamepad_UsrCallback, 0U) != USBH_OK)
  {
    Board_UartSend("[usb] host init failed\r\n");
    return;
  }
  if (USBH_RegisterClass(&hUsbHostFS, &Gamepad_Class) != USBH_OK)
  {
    Board_UartSend("[usb] register class failed\r\n");
    return;
  }
  if (USBH_Start(&hUsbHostFS) != USBH_OK)
  {
    Board_UartSend("[usb] host start failed\r\n");
    return;
  }
  Board_UartSend("[usb] host started\r\n");
}

void Gamepad_Task(void)
{
  s_state.task_ticks++;
  (void)USBH_Process(&hUsbHostFS);

  /* 每秒输出一次当前状态，方便网页/监控在没有按键变化时也能判断数据新鲜度 */
  if ((s_state.report_valid != 0U) &&
      ((s_state.task_ticks - s_last_log_task) >= 1000U))
  {
    Gamepad_LogState();
  }
}

const Gamepad_StateTypeDef *Gamepad_GetState(void)
{
  return &s_state;
}
