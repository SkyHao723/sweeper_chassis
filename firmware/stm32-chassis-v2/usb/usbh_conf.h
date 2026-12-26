#ifndef __USBH_CONF__H__
#define __USBH_CONF__H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include "stm32f1xx.h"

#define USBH_MAX_NUM_ENDPOINTS         4U
#define USBH_MAX_NUM_INTERFACES        4U
#define USBH_MAX_NUM_CONFIGURATION     1U
#define USBH_MAX_NUM_SUPPORTED_CLASS   1U
#define USBH_KEEP_CFG_DESCRIPTOR       0U
#define USBH_MAX_SIZE_CONFIGURATION    0x200U
#define USBH_MAX_DATA_BUFFER           0x200U
#define USBH_DEBUG_LEVEL               0U
#define USBH_USE_OS                    0U

#define USBH_malloc                    malloc
#define USBH_free                      free
#define USBH_memset                    memset
#define USBH_memcpy                    memcpy

#define USBH_UsrLog(...)               do { } while (0)
#define USBH_ErrLog(...)               do { } while (0)

#if (USBH_USE_OS == 1U)
#error "USBH_USE_OS must be 0 in this project"
#endif

#ifdef __cplusplus
}
#endif

#endif /* __USBH_CONF__H__ */
