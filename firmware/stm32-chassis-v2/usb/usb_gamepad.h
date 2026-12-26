#ifndef __USB_GAMEPAD_H
#define __USB_GAMEPAD_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

typedef struct
{
  uint8_t connected;
  uint8_t ready;
  uint8_t report_valid;
  uint8_t raw[15];
  uint16_t x_raw;
  uint16_t y_raw;
  uint16_t rx_raw;
  uint16_t ry_raw;
  uint16_t z_raw;
  int32_t lx;
  int32_t ly;
  int32_t rx;
  int32_t ry;
  int32_t z;
  uint8_t buttons;
  uint8_t ls;
  uint8_t rs;
  uint8_t hat;
  uint32_t frames;
  uint32_t task_ticks;
} Gamepad_StateTypeDef;

void Gamepad_Init(void);
void Gamepad_Task(void);
const Gamepad_StateTypeDef *Gamepad_GetState(void);

#ifdef __cplusplus
}
#endif

#endif /* __USB_GAMEPAD_H */
