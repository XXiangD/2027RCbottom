/**
  ******************************************************************************
  * @file    position_controller.h
  * @brief   位置闭环控制器 - X/Y/Angle 三轴PID
  ******************************************************************************
  */
#ifndef POSITION_CONTROLLER_H
#define POSITION_CONTROLLER_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

void position_controller_init(void);
void position_controller_reset(void);   /* 清 PID 历史，进入自动模式时调用 */
void position_controller_set_target(float x, float y, float angle);
void position_controller_update(float current_x, float current_y, float current_angle,
                                float *vx_out, float *vy_out, float *wz_out);
uint8_t position_controller_reached(void);  /* 1 = 已在目标阈值内 */

#ifdef __cplusplus
}
#endif

#endif /* POSITION_CONTROLLER_H */
