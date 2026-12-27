/* Hardware-only boundary for native tests of the production route controller. */
#ifndef ROBOT_HOST_SHIM_H
#define ROBOT_HOST_SHIM_H
#include "host_shim.h"
#define __STM32F4xx_HAL_H
#define __BSP_CAN_H_
typedef float fp32;
typedef unsigned char bool_t;
typedef enum { HAL_OK = 0, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
#define GPIO_PIN_12 (1U << 12)
#define GPIO_PIN_SET 1
#define GPIOB ((void *)0)
static inline uint32_t __get_PRIMASK(void) { return 0; }
static inline void __disable_irq(void) {}
static inline void __set_PRIMASK(uint32_t value) { (void)value; }
int HAL_GPIO_ReadPin(void *port, uint16_t pin);
void can_filter_init(void);
#endif
