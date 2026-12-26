#ifndef __STM32F1xx_HAL_CONF_H
#define __STM32F1xx_HAL_CONF_H

#ifdef __cplusplus
extern "C" {
#endif

#define HAL_HCD_MODULE_ENABLED

#define USE_HAL_HCD_REGISTER_CALLBACKS 0U

#ifndef HSE_VALUE
#define HSE_VALUE               8000000U
#endif
#define HSE_STARTUP_TIMEOUT     0x5000U
#define HSI_VALUE               8000000U
#define LSI_VALUE               40000U
#define LSE_VALUE               32768U
#define LSE_STARTUP_TIMEOUT     5000U

#define VDD_VALUE               3300U
#define TICK_INT_PRIORITY       0U
#define USE_RTOS                0U
#define PREFETCH_ENABLE         1U

#define assert_param(expr) ((void)0U)

#ifndef __UNALIGNED_UINT32_READ
#define __UNALIGNED_UINT32_READ(addr) (*(const volatile uint32_t *)(addr))
#endif
#ifndef __UNALIGNED_UINT32_WRITE
#define __UNALIGNED_UINT32_WRITE(addr, val) (*(volatile uint32_t *)(addr) = (val))
#endif

#ifdef __cplusplus
}
#endif

#endif /* __STM32F1xx_HAL_CONF_H */
