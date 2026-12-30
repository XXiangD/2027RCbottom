#include "swerve_chassis.h"
#include "swerve_module.h"
#include "CAN_receive.h"
#include "motion_config.h"
#include "diagnostic_event.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static motor_measure_t drives[4],steers[4];
static uint32_t now;
uint32_t HAL_GetTick(void) { return now; }
const motor_measure_t *get_chassis_motor_measure_point(uint8_t i) { return &drives[i]; }
const motor_measure_t *get_swerve_steer_motor_measure_point(uint8_t i) { return &steers[i]; }
void CAN_cmd_chassis(int16_t a,int16_t b,int16_t c,int16_t d) { (void)a;(void)b;(void)c;(void)d; }
void CAN_cmd_steer(int16_t a,int16_t b,int16_t c,int16_t d) { (void)a;(void)b;(void)c;(void)d; }
static void refresh(void)
{
    for (unsigned i=0;i<4;++i) { drives[i].last_rx_ms=steers[i].last_rx_ms=now; }
}
int main(void)
{
    /* Sustained state chatter must not become 1kHz USB logging. */
    uint32_t signature = 4U | (2U << 4), sent_ms = 0;
    unsigned events = 0;
    for (unsigned t = 1; t <= 1000; ++t) {
        uint32_t next = 4U | ((t % 2 ? 3U : 2U) << 4);
        if (diagnostic_event_due(signature, next, t - sent_ms)) {
            ++events; signature = next; sent_ms = t;
        }
    }
    assert(events <= 20 && events >= 19);
    assert(diagnostic_event_due(signature, 4U | (6U << 4) | (14U << 12), 0));
    assert(diagnostic_event_due(4U | (1U << 4), 4U | (2U << 4), 0));
    assert(diagnostic_event_due(signature, signature | (1U << 10), 0));
    assert(!diagnostic_event_due(signature, signature, 100));
    const uint16_t zero[]={5444,5,6666,6792};
    for (unsigned i=0;i<4;++i) {
        drives[i].rx_cnt=steers[i].rx_cnt=1;steers[i].ecd=zero[i];
    }
    swerve_chassis_init();swerve_chassis_set_auto_protection(1,now);
    swerve_chassis_update();
    assert(swerve_chassis_feedback_ready(now));
    assert(swerve_chassis_prepare_translation(1000,0));
    assert(!swerve_chassis_prepare_translation(0,1000));
    assert(!swerve_chassis_steering_ready(1));
    /* Check all four modules and optimized angles at both launch thresholds. */
    assert(!swerve_chassis_prepare_translation(cosf(.174532925f),sinf(.174532925f)));
    assert(swerve_chassis_steering_ready(1)); /* 10 degrees */
    assert(fabsf(swerve_chassis_steering_error_deg()-10.0f)<.01f);
    assert(!swerve_chassis_steering_ready(0));
    assert(!swerve_chassis_prepare_translation(cosf(.27925268f),sinf(.27925268f)));
    assert(!swerve_chassis_steering_ready(1)); /* 16 degrees */
    assert(fabsf(swerve_chassis_steering_error_deg()-16.0f)<.01f);
    assert(swerve_chassis_prepare_translation(cosf(.06981317f),sinf(.06981317f)));
    assert(swerve_chassis_steering_ready(1)); /* 4 degrees */
    assert(swerve_chassis_prepare_translation(-1,0)); /* optimized reversal */
    assert(swerve_chassis_steering_ready(1));
    /* Same maximum target rpm as manual multiplier=2, current cap unchanged. */
    swerve_chassis_set_drive_scale(2);
    swerve_chassis_set_auto_protection(0,now);
    swerve_chassis_set_velocity(1,0,0);
    for(unsigned i=0;i<4;++i)
        assert(fabsf(swerve_module_get_state(i)->target_speed)==12000);
    swerve_chassis_set_auto_protection(1,now);
    swerve_chassis_set_drive_scale(MOTION_AUTO_DRIVE_SCALE);
    swerve_chassis_set_velocity(1,0,0);
    for(unsigned i=0;i<4;++i)
        assert(fabsf(swerve_module_get_state(i)->target_speed)==12000);
    float previous[4]={0};
    for (now=1;now<500;++now) {
        refresh();swerve_chassis_set_auto_protection(1,now);swerve_chassis_update();
        assert(swerve_chassis_drive_limited());
        for (unsigned i=0;i<4;++i) {
            float current=swerve_module_get_state(i)->drive_output;
            assert(swerve_module_get_state(i)->drive_limit_flags & 1U);
            if (now == 1) assert(swerve_module_get_state(i)->drive_limit_flags & 2U);
            assert(swerve_module_get_state(i)->effective_speed == 12000);
            assert(fabsf(current)<=MOTION_DRIVE_CURRENT_LIMIT);
            assert(fabsf(current-previous[i])<=MOTION_DRIVE_CURRENT_SLEW_S*.001f+1);
            previous[i]=current;
        }
    }
    /* Saturation should not leave enough integral to drive a stopped wheel. */
    swerve_chassis_set_velocity(0,0,0);
    for(unsigned i=0;i<4;++i) drives[i].speed_rpm = (i==1 || i==2) ? -1000 : 1000;
    for (;now<900;++now) {
        refresh();swerve_chassis_set_auto_protection(1,now);swerve_chassis_update();
        for(unsigned i=0;i<4;++i) {
            float current=swerve_module_get_state(i)->drive_output;
            assert(fabsf(current-previous[i])<=MOTION_DRIVE_CURRENT_SLEW_S*.001f+1);
            previous[i]=current;
        }
    }
    for(unsigned i=0;i<4;++i) drives[i].speed_rpm=0;
    refresh();swerve_chassis_update();
    /* Standstill releases brake torque immediately: explicit slew exception. */
    for(unsigned i=0;i<4;++i) assert(swerve_module_get_state(i)->drive_output==0);
    for(unsigned i=0;i<4;++i) assert(swerve_module_get_state(i)->drive_limit_flags==0);
    assert(!swerve_chassis_drive_limited());
    /* Freshness, not merely rx_cnt!=0. */
    now+=100;
    assert(!swerve_chassis_feedback_ready(now));
    swerve_chassis_set_velocity(1,0,0);swerve_chassis_update();
    for(unsigned i=0;i<4;++i) {
        assert(swerve_module_get_state(i)->drive_output==0);
        assert(swerve_module_get_state(i)->steer_output==0);
    }
    /* 新增：从接近 180° 的位置测试，待命仍使用指定舵角，驱动为零，回位仍到 0°。 */
    ++now;
    for (unsigned i = 0; i < 4; ++i)
        steers[i].ecd = (zero[i] + 4096U) % 8192U;
    refresh();
    swerve_chassis_update();
    const float standby_angle_rad = -0.78539816f;
    swerve_chassis_set_stationary_angle(standby_angle_rad);
    swerve_chassis_update();
    for (unsigned i = 0; i < 4; ++i) {
        const swerve_module_state_t *module = swerve_module_get_state(i);
        assert(fabsf(module->target_angle - standby_angle_rad) < 0.0001f);
        assert(module->target_speed == 0.0f && module->drive_output == 0);
    }
    for (unsigned tick = 0; tick < 3; ++tick) { // 新增：保持角度偏差，让模组积累旧积分。
        ++now; // 推进模拟时钟。
        refresh(); // 更新模拟 CAN 反馈时间。
        swerve_chassis_update(); // 运行一拍舵向速度环。
    }
    for (unsigned i = 0; i < 4; ++i) { // 新增（视觉首落点清积分）：确认四轮已积累旧值。
        assert(swerve_module_get_state(i)->steer_integral != 0.0f); // 每轮都有非零积分。
    }
    swerve_chassis_reset_steer_integrals(); // 新增：模拟受理首个落点后的单次清零。
    swerve_chassis_update(); // 新增：运行清零后的第一拍舵向 PID。
    for (unsigned i = 0; i < 4; ++i) { // 新增：核对每轮清零后的积分。
        const swerve_module_state_t *module = swerve_module_get_state(i); // 读取该轮的 PID 诊断。
        float speed_error = module->steer_speed_ref - module->steer_speed; // 计算这一拍的速度误差。
        assert(fabsf(module->steer_integral - 0.5f * speed_error) < 0.001f); // 积分只含清零后的第一拍。
    }
    swerve_chassis_home();
    for (unsigned i = 0; i < 4; ++i)
        assert(swerve_module_get_state(i)->target_angle == 0.0f);
    puts("swerve current bounds, pre-steer, saturation recovery and CAN timeout passed");
}
