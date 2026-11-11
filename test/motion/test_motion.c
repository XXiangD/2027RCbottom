#include "position_controller.h"
#include "motion_config.h"
#include "motion_profile.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>

static void test_profile(void)
{
    motion_state_t s = {0};
    for (unsigned i = 0; i < 4000; ++i) {
        float old_a = s.acceleration;
        motion_velocity_step(&s, i < 2000 ? 600 : 0, 700, 3000, .001f);
        assert(fabsf(s.acceleration) <= 700.01f);
        assert(fabsf(s.acceleration - old_a) <= 3.01f);
        assert(s.velocity >= -0.01f && s.velocity <= 600.01f);
    }
    assert(fabsf(s.velocity) < .001f && fabsf(s.acceleration) < .001f);
    /* Analytic stop vs numerical integration, including positive initial a. */
    s = (motion_state_t){600, 300};
    float d = motion_stop_distance(s, 700, 3000), actual = 0;
    for (unsigned i = 0; i < 30000; ++i) {
        float before = s.velocity;
        motion_velocity_step(&s, 0, 700, 3000, .0001f);
        actual += (before + s.velocity) * .00005f;
    }
    assert(fabsf(actual - d) < .1f);
}

/* Simple acceleration-limited lagged plant: not a tyre/steering validation. */
static uint8_t force_drive_limited;
static float run_move(float distance, float dx, float dy, float lag, unsigned frame_ms, float gain, float traction, float brake_traction, position_fault_t expected_fault)
{
    float x=0,y=0,vx=0,vy=0, max_progress=0, peak_speed=0, previous_cmd=0, previous_a=0, previous_ref=0, previous_trim=1;
    const float origin_y=(dy<0 && distance>500) ? distance : 0;
    y=origin_y;
    position_feedback_t f = {.valid=1,.actuators_valid=1,.steering_ready=1};
    position_controller_reset();
    position_controller_set_target(dx*distance,origin_y+dy*distance,0);
    unsigned t, cruise_ms=0;
    for (t=1;t<15000;++t) {
        if (t % frame_ms == 0 || t == 1) {
            f.x=x;f.y=y;f.sample_ms=t;f.sequence++;
        }
        float bx,by,w;
        position_controller_update(&f,t,&bx,&by,&w);
        float command_x=-by*MOTION_ACTUATOR_FULL_MM_S;
        float command_y= bx*MOTION_ACTUATOR_FULL_MM_S;
        float command=command_x*dx+command_y*dy;
        assert(command >= -.01f);
        /* Ground-reference and rotor-equivalent bounds are distinct. */
        assert(g_position_debug.command_speed <= MOTION_CRUISE_MM_S+.01f);
        assert(fabsf(g_position_debug.command_speed-previous_ref) <= (MOTION_ACCEL_MM_S2+1)*.001f);
        assert(fabsf(g_position_debug.command_accel) <= MOTION_ACCEL_MM_S2+.01f);
        assert(g_position_debug.speed_trim >= MOTION_SPEED_TRIM_MIN &&
               g_position_debug.speed_trim <= MOTION_SPEED_TRIM_MAX);
        assert(fabsf(g_position_debug.speed_trim-previous_trim) <= MOTION_SPEED_TRIM_RATE_S*.001f+.00001f);
        assert(command <= MOTION_ACTUATOR_FULL_MM_S+.1f);
        float actuator_slew = MOTION_SPEED_TRIM_MAX*MOTION_ACCEL_MM_S2 +
                              MOTION_SPEED_TRIM_RATE_S*MOTION_CRUISE_MM_S;
        assert(fabsf(command-previous_cmd) <= (actuator_slew+1)*.001f);
        if(g_position_debug.state != POSITION_MOVING)
            assert(g_position_debug.speed_trim == previous_trim);
        if(f.drive_limited) assert(g_position_debug.speed_trim <= previous_trim);
        previous_ref=g_position_debug.command_speed;previous_trim=g_position_debug.speed_trim;
        if(fabsf(g_position_debug.command_accel-previous_a)>MOTION_JERK_MM_S3*.001f+.1f) printf("jerk failure t=%u cmd=%f prev_v=%f a=%f prev_a=%f state=%d\n",t,command,previous_cmd,g_position_debug.command_accel,previous_a,g_position_debug.state);
        assert(fabsf(g_position_debug.command_accel-previous_a) <= MOTION_JERK_MM_S3*.001f+.1f);
        peak_speed=fmaxf(peak_speed,hypotf(vx,vy));
        if (hypotf(vx,vy)>=2900.0f) cruise_ms++;
        previous_cmd=command;previous_a=g_position_debug.command_accel;
        float dvx=(gain*command_x-vx)*.001f/lag;
        float dvy=(gain*command_y-vy)*.001f/lag;
        float limit=(vx*dvx+vy*dvy>=0 ? MOTION_ACCEL_MM_S2*traction : MOTION_BRAKE_MM_S2*brake_traction)*.001f;
        float scale=fminf(1.0f,limit/fmaxf(.000001f,hypotf(dvx,dvy)));
        /* Surrogate actuator saturation, not a measured tyre-slip flag. */
        f.drive_limited = force_drive_limited || scale < .999f;
        vx+=dvx*scale;vy+=dvy*scale;
        x+=vx*.001f;y+=vy*.001f;
        max_progress=fmaxf(max_progress,x*dx+(y-origin_y)*dy);
        if (position_controller_faulted()) {
            if(expected_fault != POSITION_OK) {
                assert(g_position_debug.fault==expected_fault);
                assert(!position_controller_reached());
                if(command<.001f && hypotf(vx,vy)<MOTION_STOP_SPEED_MM_S) break;
                continue;
            }
            printf("FAULT d=%.0f lag=%.3f t=%u reason=%d rem=%.2f cmd=%.2f a=%.2f\n", distance,lag,t,g_position_debug.fault,g_position_debug.remaining_mm,command,g_position_debug.command_accel);
            assert(!position_controller_faulted());
        }
        if (position_controller_reached()) break;
    }
    printf("move %5.0f mm, lag %.3f, OPS %ums, gain %.2f, accel/brake %.2f/%.2f: %ums, error %.2f mm, peak position %.2f mm, speed %.0f mm/s, >=2.9m/s %ums\n",
           distance,lag,frame_ms,gain,traction,brake_traction,t,hypotf(dx*distance-x,origin_y+dy*distance-y),max_progress,peak_speed,cruise_ms);
    if(expected_fault != POSITION_OK) {
        assert(t<15000 && position_controller_faulted());
        assert(max_progress<=distance+1);
        printf("expected tracking fault latched; stopped without reverse pursuit\n");
        return peak_speed;
    }
    if (distance>=6000 && gain==1 && traction==1 && lag<=.08f) {
        assert(peak_speed>=2900 && cruise_ms>=300);
    }
    assert(t<15000);
    assert(max_progress <= distance+1);
    assert(hypotf(dx*distance-x,origin_y+dy*distance-y)<=MOTION_POSITION_TOL_MM);
    assert(hypotf(vx,vy)<=MOTION_STOP_SPEED_MM_S);
    assert(g_position_debug.command_speed==0 && g_position_debug.drive_reference_mm_s==0);
    if(distance>=6000 && gain==.75f && !force_drive_limited) assert(peak_speed>=2900);
    if(distance>=6000 && gain==.5f && !force_drive_limited) assert(peak_speed>=2800);
    return peak_speed;
}

static void test_faults(void)
{
    position_feedback_t f={.valid=1,.actuators_valid=1,.steering_ready=1}; float x,y,w;
    position_controller_reset();position_controller_set_target(0,1000,0);
    position_controller_update(&f,1,&x,&y,&w);
    f.valid=0;position_controller_update(&f,2,&x,&y,&w);
    assert(g_position_debug.fault==POSITION_FEEDBACK_LOST);
    f.valid=1;f.sample_ms=3;f.sequence++;
    position_controller_update(&f,3,&x,&y,&w);
    assert(position_controller_faulted());
    position_controller_set_target(0,500,0);
    assert(position_controller_faulted());
    position_controller_reset();position_controller_set_target(0,10000,0);
    assert(g_position_debug.fault==POSITION_OUT_OF_FIELD);
    position_controller_reset();position_controller_set_target(NAN,1000,0);
    assert(g_position_debug.fault==POSITION_BAD_INPUT);
    position_controller_reset();position_controller_set_target(0,1000,0);
    position_controller_set_target(0,500,0);
    assert(g_position_debug.fault==POSITION_MOVING_RETARGET);
    position_controller_reset();position_controller_set_target(0,1000,0);
    f=(position_feedback_t){.valid=1,.actuators_valid=1,.steering_ready=1};
    position_controller_update(&f,1,&x,&y,&w);
    position_controller_update(&f,30,&x,&y,&w);
    assert(g_position_debug.fault==POSITION_TIMING_FAULT);
}

static position_feedback_t valid_feedback(void)
{
    return (position_feedback_t){.valid=1,.actuators_valid=1,.steering_ready=1};
}
static void test_observation_and_lock(void)
{
    position_feedback_t f=valid_feedback();float x,y,w;
    position_controller_reset();position_controller_set_target(0,1000,0);
    /* Pre-steer blocks startup; fresh samples alone aren't sufficient. */
    f.steering_ready=0;
    for (unsigned t=1;t<300;++t) {
        f.sample_ms=t;f.sequence++;
        position_controller_update(&f,t,&x,&y,&w);
        assert(x==0 && y==0);
        assert(g_position_debug.state==POSITION_WAIT_FEEDBACK);
    }
    f.steering_ready=1;
    for (unsigned t=300;t<550;++t) {
        f.sample_ms=t;f.sequence++;
        position_controller_update(&f,t,&x,&y,&w);
    }
    assert(g_position_debug.command_speed>0);
    float old_x=x,old_y=y;
    position_controller_update(&f,549,&x,&y,&w); /* duplicate control timestamp */
    assert(x==old_x && y==old_y);
    float measured=g_position_debug.measured_vy;
    /* Duplicate sensor packet at a different control time: no velocity decay. */
    position_controller_update(&f,550,&x,&y,&w);
    assert(g_position_debug.measured_vy==measured);
    f.actuators_valid=0;f.sample_ms=551;f.sequence++;
    position_controller_update(&f,551,&x,&y,&w);
    assert(g_position_debug.fault==POSITION_ACTUATOR_LOST);

    /* A robot already at target cannot declare arrival while it is moving. */
    position_controller_reset();position_controller_set_target(0,0,0);
    f=valid_feedback();
    for (unsigned t=1;t<90;++t) {
        f.y=t;f.sample_ms=t;f.sequence++;
        position_controller_update(&f,t,&x,&y,&w);
        assert(!position_controller_reached());
    }
    /* A stationary target locks; subsequent drift is a fault, not reverse chase. */
    position_controller_reset();position_controller_set_target(0,0,0);
    f=valid_feedback();
    for (unsigned t=1;t<300;++t) {
        f.sample_ms=t;f.sequence++;
        position_controller_update(&f,t,&x,&y,&w);
    }
    assert(position_controller_reached());
    f.x=0.1f;f.y=2;f.sample_ms=300;f.sequence++;
    position_controller_update(&f,300,&x,&y,&w);
    assert(g_position_debug.fault==POSITION_OVERSHOOT);
    assert(x>=0 && fabsf(y)<.001f);

    /* Overshooting while still moving latches fault, never reverse chase. */
    position_controller_reset();position_controller_set_target(0,50,0);
    f=valid_feedback();
    for (unsigned t=1;t<=180;++t) {
        f.y=t>120 ? (float)(t-120) : 0.0f;
        f.sample_ms=t;f.sequence++;
        position_controller_update(&f,t,&x,&y,&w);
        assert(x>=0);
    }
    assert(g_position_debug.fault==POSITION_OVERSHOOT);
    assert(!position_controller_reached());

    /* Float validation must also work in the project's -Ofast configuration. */
    position_controller_reset();position_controller_set_target(0,1000,0);
    f=valid_feedback();f.x=NAN;
    position_controller_update(&f,1,&x,&y,&w);
    assert(g_position_debug.fault==POSITION_BAD_INPUT);

    /* Rollover uses unsigned time subtraction; timestamps share HAL epoch. */
    position_controller_reset();position_controller_set_target(0,1000,0);
    f=valid_feedback();
    for (unsigned i=0;i<300;++i) {
        uint32_t t=UINT32_MAX-100+i;
        f.sample_ms=t;f.sequence++;
        position_controller_update(&f,t,&x,&y,&w);
        assert(!position_controller_faulted());
    }
}

static void test_moving_fault(void)
{
    position_controller_reset();position_controller_set_target(0,1000,0);
    position_feedback_t f=valid_feedback();float x=0,y=0,w=0,position=0;
    for (unsigned t=1;t<1800;++t) {
        f.y=position;f.sample_ms=t;f.sequence++;
        if(t>=600) f.valid=0;
        position_controller_update(&f,t,&x,&y,&w);
        position+=x*MOTION_ACTUATOR_FULL_MM_S*.001f;
        assert(x>=0 && y==0);
        if(t>=600) assert(position_controller_faulted());
    }
    assert(g_position_debug.command_speed==0);
    assert(!position_controller_reached());
    f.valid=1;f.sample_ms=1800;f.sequence++;
    position_controller_update(&f,1800,&x,&y,&w);
    assert(position_controller_faulted() && x==0);
}
static void test_stall_fault_latched(void)
{
    position_controller_reset();position_controller_set_target(0,4000,0);
    position_feedback_t f=valid_feedback();float x,y,w;
    unsigned first_fault=0;
    /* Fresh OPS at rest while wheel command rises: cannot overwrite fault
     * with MOVING/BRAKING later in the same governor update. */
    for(unsigned t=1;t<2500;++t) {
        f.sample_ms=t;f.sequence++;
        position_controller_update(&f,t,&x,&y,&w);
        if(position_controller_faulted() && !first_fault) first_fault=t;
        if(first_fault) {
            assert(g_position_debug.fault==POSITION_NO_PROGRESS);
            assert(position_controller_faulted());
        }
        assert(x>=0 && y==0);
    }
    assert(first_fault>0 && first_fault<1500);
    assert(g_position_debug.command_speed==0);
}
static void test_trim_limit_and_auto_heading(void)
{
    /* Measured progress with a saturated inner drive: no upward adaptation. */
    force_drive_limited=1;
    assert(run_move(6000,0,1,.08f,10,.75f,1,1,POSITION_OK)<1000);
    assert(g_position_debug.speed_trim==1);
    force_drive_limited=0;
    run_move(6000,0,1,.08f,10,.75f,1,1,POSITION_OK);
    assert(g_position_debug.speed_trim>1);
    position_controller_set_target(0,0,0);
    assert(g_position_debug.speed_trim==1); /* stopped segment reset */
    for(int sign=-1;sign<=1;sign+=2) {
        position_controller_reset();position_controller_set_target(0,6000,0);
        position_feedback_t f=valid_feedback();
        f.angle=sign*4;
        float x,y,w;
        for(unsigned t=1;t<350;++t) {
            f.sample_ms=t;f.sequence++;
            position_controller_update(&f,t,&x,&y,&w);
            assert(!position_controller_faulted());
            assert(w*sign<=0); /* auto feedback sign is NOT swapped */
            assert(fabsf(w)*MOTION_AUTO_DRIVE_SCALE*MOTION_YAW_FULL_DEG_S<=MOTION_YAW_SPEED_DEG_S+.01f);
        }
        assert(w*sign<0);
    }
}
int main(void)
{
    test_trim_limit_and_auto_heading();
    test_stall_fault_latched();test_profile();test_faults();test_observation_and_lock();test_moving_fault();
    const float lengths[]={20,50,100,300,1000,3000,4000,6000};
    for (unsigned i=0;i<sizeof(lengths)/sizeof(*lengths);++i) {
        run_move(lengths[i],0,1,.03f,5,1,1,1,POSITION_OK);
        run_move(lengths[i],0,1,.08f,10,1,1,1,POSITION_OK);
    }
    run_move(1000,-.70710678f,.70710678f,.05f,10,1,1,1,POSITION_OK);
    run_move(300,0,-1,.05f,20,1,1,1,POSITION_OK);
    run_move(1000,1,0,.05f,20,1,1,1,POSITION_OK);
    run_move(4000,0,-1,.08f,10,1,1,1,POSITION_OK);
    run_move(4000,0,1,.12f,20,1,1,1,POSITION_OK);
    run_move(4000,0,1,.08f,10,.9f,1,1,POSITION_OK);
    run_move(4000,0,1,.08f,10,1.1f,.75f,.75f,POSITION_TRACKING_ERROR);
    run_move(4000,0,1,.03f,10,.95f,1,1,POSITION_OK);
    run_move(4000,0,1,.03f,10,1.05f,1,1,POSITION_OK);
    run_move(6000,0,-1,.08f,10,1,1,1,POSITION_OK);
    run_move(6000,0,1,.08f,10,1,.25f,1,POSITION_OK);
    run_move(6000,0,1,.08f,10,1,.4f,1,POSITION_OK);
    run_move(6000,0,1,.08f,10,1.1f,.75f,.75f,POSITION_TRACKING_ERROR);
    run_move(6000,0,1,.08f,10,.75f,1,1,POSITION_OK);
    run_move(6000,0,1,.08f,10,.5f,1,1,POSITION_OK);
    run_move(6000,0,-1,.08f,20,.75f,1,1,POSITION_OK);
    puts("motion tests passed");
}
