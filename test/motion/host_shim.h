/* Native tests reuse production PID/module code, replacing hardware only.
 * Skip ARM hardware headers and legacy int64 typedefs incompatible with LP64. */
#ifndef MOTION_HOST_SHIM_H
#define MOTION_HOST_SHIM_H
#include <stdint.h>
#define STRUCT_TYPEDEF_H
#define __MAIN_H
#define __STM32F4xx_H
uint32_t HAL_GetTick(void);
#endif
