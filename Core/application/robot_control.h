/**
  ******************************************************************************
  * @file    robot_control.h
  * @brief   排球机器人应用控制调度入口
  ******************************************************************************
  */
#ifndef ROBOT_CONTROL_H
#define ROBOT_CONTROL_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define AUTO_ROUTE_POINT_COUNT 2U

typedef enum {
    AUTO_ROUTE_IDLE = 0,
    AUTO_ROUTE_ZEROING,
    AUTO_ROUTE_MOVING,
    AUTO_ROUTE_DWELL,
    AUTO_ROUTE_COMPLETE,
    AUTO_ROUTE_ZERO_FAILED,
    AUTO_ROUTE_MOTION_FAULT,
    AUTO_ROUTE_WAIT_COMMAND
} auto_route_state_t;

typedef struct {
    auto_route_state_t state;
    uint8_t mode;
    uint8_t ops_ready;
    uint8_t position_valid;
    uint8_t route_index;    /* 0=去程，1=回程，2=完成 */
    float position[3];     /* x(mm), y(mm), angle(deg)，50Hz 快照 */
    float target[3];
    float error[3];        /* 目标 - 当前，角度归一化到 [-180,180] */
    float arrival[AUTO_ROUTE_POINT_COUNT][3]; /* 每个点停留结束时的反馈位姿 */
    uint32_t arrival_ms[AUTO_ROUTE_POINT_COUNT]; /* 归零确认起算，含停留时间 */
} auto_route_debug_t;

/* 可由 GDB/调试器直接读取，不占用 OPS 串口。 */
extern volatile auto_route_debug_t g_auto_route;

void robot_control_init(void);
void robot_control_start(void);
void robot_control_tick(uint32_t tick_ms);
void robot_control_handle_exti(uint16_t gpio_pin);
/* Called only from CDC foreground polling, never from the USB ISR. */
void robot_control_host_packet(int kind, const int32_t values[5]);

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_CONTROL_H */
