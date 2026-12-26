#include "position_controller.h"
#include "motion_config.h"
#include "vision_launch.h"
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
static uint8_t vision_profile;
static unsigned last_move_ms;
static float run_move(float distance, float dx, float dy, float lag, unsigned frame_ms, float gain, float traction, float brake_traction, position_fault_t expected_fault)
{
    float x=0,y=0,vx=0,vy=0, max_progress=0, peak_speed=0, previous_cmd=0, previous_a=0, previous_ref=0, previous_trim=1;
    const float origin_y=(dy<0 && distance>500) ? distance : 0;
    y=origin_y;
    position_feedback_t f = {.valid=1,.actuators_valid=1,.steering_ready=1};
    position_controller_reset();
    if (vision_profile) position_controller_use_vision_profile();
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
        float jerk_limit=vision_profile ? MOTION_VISION_LAUNCH_JERK_MM_S3 : MOTION_JERK_MM_S3;
        if(fabsf(g_position_debug.command_accel-previous_a)>jerk_limit*.001f+.1f) printf("jerk failure t=%u cmd=%f prev_v=%f a=%f prev_a=%f state=%d\n",t,command,previous_cmd,g_position_debug.command_accel,previous_a,g_position_debug.state);
        assert(fabsf(g_position_debug.command_accel-previous_a) <= jerk_limit*.001f+.1f);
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
    last_move_ms = t;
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
    f.steering_ready=1; f.steering_error_deg=0;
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
static void test_retarget(float target_x, float target_y)
{
    position_controller_reset();
    if (vision_profile) position_controller_use_vision_profile();
    position_controller_set_target(0, 1200, 0);
    position_feedback_t p = {.valid=1, .actuators_valid=1, .steering_ready=1};
    float x=0, y=0, vx=0, vy=0, last_ref=0;
    int stopped_for_replan=0;
    for (uint32_t t=1; t<10000; ++t) {
        if (t == 450) {
            assert(g_position_debug.command_speed > 100);
            assert(!position_controller_retarget(99999, 0, 0));
            assert(position_controller_retarget(target_x, target_y, 0));
        }
        if (t == 1 || t % 10 == 0) {
            p.x=x; p.y=y; p.sample_ms=t; ++p.sequence;
        }
        float forward, left, yaw;
        position_controller_update(&p, t, &forward, &left, &yaw);
        assert(!position_controller_faulted());
        assert(fabsf(g_position_debug.command_speed-last_ref) <= MOTION_ACCEL_MM_S2 * .001f + .01f);
        last_ref = g_position_debug.command_speed;
        if (t > 450 && g_position_debug.state == POSITION_WAIT_FEEDBACK) {
            assert(hypotf(vx,vy) <= MOTION_STOP_SPEED_MM_S + 1);
            stopped_for_replan = 1;
        }
        vx += (-left*MOTION_ACTUATOR_FULL_MM_S-vx)*.001f/.08f;
        vy += (forward*MOTION_ACTUATOR_FULL_MM_S-vy)*.001f/.08f;
        x += vx*.001f; y += vy*.001f;
        if (t > 450 && position_controller_reached()) {
            assert(stopped_for_replan);
            assert(hypotf(x-target_x,y-target_y) <= MOTION_POSITION_TOL_MM);
            printf("vision correction (%.0f,%.0f): stopped/replanned, error %.2f mm\n",
                   target_x,target_y,hypotf(x-target_x,y-target_y));
            return;
        }
    }
    assert(!"retarget timed out");
}
/* Exercise the vision guard with a following plant, including loss/recovery
 * of alignment after release. Route must retain the original strict gate. */
static void test_progressive_start(void)
{
    for (unsigned vision=0; vision<2; ++vision) {
        position_controller_reset();
        if (vision) position_controller_use_vision_profile();
        position_controller_set_target(0,3000,0);
        position_feedback_t f=valid_feedback();
        f.steering_ready=0;
        float x=0,y=0,w=0;
        for (unsigned t=1;t<=100;++t) {
            f.sample_ms=t; ++f.sequence;
            position_controller_update(&f,t,&x,&y,&w);
            assert(x==0 && y==0 && w==0);
            assert(g_position_debug.state==POSITION_WAIT_FEEDBACK);
        }
        f.steering_coarse_ready=1; f.steering_error_deg=10;
        for (unsigned t=101;t<=450;++t) {
            f.y += x*MOTION_ACTUATOR_FULL_MM_S*.001f;
            f.sample_ms=t; ++f.sequence;
            position_controller_update(&f,t,&x,&y,&w);
            assert(!position_controller_faulted());
            assert(g_position_debug.drive_reference_mm_s<=VISION_TRANSVERSE_REFERENCE_MM_S / sinf(10*.01745329252f)+.01f);
            if (!vision) assert(x==0 && g_position_debug.state==POSITION_WAIT_FEEDBACK);
            if (vision && t==130) assert(x>0);
        }
        if (!vision) continue;
        assert(x>0);
        f.steering_ready=1; f.steering_error_deg=0;
        for (unsigned t=451;t<=700;++t) {
            f.y += x*MOTION_ACTUATOR_FULL_MM_S*.001f;
            f.sample_ms=t; ++f.sequence;
            position_controller_update(&f,t,&x,&y,&w);
            assert(!position_controller_faulted());
        }
        assert(g_position_debug.drive_reference_mm_s>150.0f);
        f.steering_ready=f.steering_coarse_ready=0;
        for (unsigned t=701;t<=1600;++t) {
            f.y += x*MOTION_ACTUATOR_FULL_MM_S*.001f;
            f.sample_ms=t; ++f.sequence;
            float old_accel=g_position_debug.command_accel;
            position_controller_update(&f,t,&x,&y,&w);
            assert(!position_controller_faulted());
            assert(g_position_debug.speed_reference_cap_mm_s==0);
            assert(fabsf(g_position_debug.command_accel-old_accel)<=MOTION_JERK_MM_S3*.001f+.01f);
        }
        assert(fabsf(x)<.000001f);
        f.steering_ready=1; f.steering_error_deg=0;
        for (unsigned t=1601;t<=1750;++t) {
            f.y += x*MOTION_ACTUATOR_FULL_MM_S*.001f;
            f.sample_ms=t; ++f.sequence;
            position_controller_update(&f,t,&x,&y,&w);
            assert(!position_controller_faulted());
        }
        assert(x>0);
        f.actuators_valid=0; f.sample_ms=1751; ++f.sequence;
        position_controller_update(&f,1751,&x,&y,&w);
        assert(g_position_debug.fault==POSITION_ACTUATOR_LOST);
    }
    /* Fresh control ticks cannot substitute for fresh OPS packets. */
    position_controller_reset(); position_controller_use_vision_profile();
    position_controller_set_target(0,1000,0);
    position_feedback_t f=valid_feedback();
    f.steering_ready=0; f.steering_coarse_ready=1; f.steering_error_deg=10;
    float x,y,w;
    for (unsigned t=1;t<=60;++t) position_controller_update(&f,t,&x,&y,&w);
    assert(g_position_debug.fault==POSITION_FEEDBACK_LOST);
}
/* Verify the fast ramp is conditional, and an interrupted launch still uses
 * ordinary braking jerk without resetting acceleration. */
static void test_launch_ramp(void)
{
    for (unsigned scenario=0; scenario<4; ++scenario) {
        position_controller_reset();
        if (scenario) position_controller_use_vision_profile();
        position_controller_set_target(0,3000,0);
        position_feedback_t f=valid_feedback();
        if (scenario==2) { f.steering_ready=0; f.steering_coarse_ready=1; f.steering_error_deg=10; }
        float x=0,y=0,w=0,old_a=0,peak_jerk=0,at100=0;
        for (unsigned t=1;t<=750;++t) {
            f.y+=x*MOTION_ACTUATOR_FULL_MM_S*.001f;
            f.sample_ms=t; ++f.sequence;
            if (scenario==3 && t==80) f.valid=0;
            position_controller_update(&f,t,&x,&y,&w);
            float jerk=fabsf(g_position_debug.command_accel-old_a)*1000;
            if (t<80) peak_jerk=fmaxf(peak_jerk,jerk);
            if (scenario==0 || (scenario==3 && t>=80) || t>=225)
                assert(jerk<=MOTION_JERK_MM_S3+2);
            assert(fabsf(g_position_debug.command_accel)<=MOTION_ACCEL_MM_S2+.01f);
            if (scenario==2) assert(g_position_debug.drive_reference_mm_s<=VISION_TRANSVERSE_REFERENCE_MM_S / sinf(10*.01745329252f)+.01f);
            if (scenario==3 && t>=80) assert(position_controller_faulted());
            else assert(!position_controller_faulted());
            if (t==100) at100=g_position_debug.command_speed;
            old_a=g_position_debug.command_accel;
        }
        if (scenario==1 || scenario==3)
            assert(peak_jerk>=MOTION_VISION_LAUNCH_JERK_MM_S3-2);
        if (scenario==1) printf("aligned vision command at100ms: %.2f mm/s\n",at100);
        if (scenario==3) assert(g_position_debug.command_speed==0);
    }
}
static void test_prepared_launch(void)
{
    for (unsigned scenario=0;scenario<8;++scenario) {
        position_controller_reset(); position_controller_use_vision_profile();
        position_feedback_t f=valid_feedback(); float x,y,w;
        for (unsigned t=1;t<=100;++t) {
            f.sample_ms=t; ++f.sequence;
            if (scenario==1) f.y=t; /* still moving */
            if (scenario==2) { f.sample_ms=1; f.sequence=1; }
            position_controller_prepare(&f,t);
            assert(g_position_debug.state==POSITION_IDLE);
            assert(g_position_debug.command_speed==0);
        }
        unsigned now=101;
        if (scenario==3) now=130; /* preparation expired */
        if (scenario==4) { f.actuators_valid=0; position_controller_prepare(&f,101); now=102; f.actuators_valid=1; }
        if (scenario==5) { position_controller_reset(); position_controller_use_vision_profile(); }
        if (scenario==6) f.steering_ready=0;
        f.sample_ms=now; ++f.sequence;
        if (scenario==7) f.y+=2; /* movement after preparation */
        position_controller_set_target(0,1000,0);
        position_controller_update(&f,now,&x,&y,&w);
        assert(!position_controller_faulted());
        if (scenario==0 || scenario==3) {
            assert(g_position_debug.state==POSITION_MOVING && x>0);
            puts("prepared vision: first target update starts motion without repeated settling");
        } else assert(g_position_debug.state==POSITION_WAIT_FEEDBACK && x==0);
    }
}
static void test_prepared_wait_for_steering(void)
{
    for (unsigned scenario=0; scenario<5; ++scenario) {
        position_controller_reset(); position_controller_use_vision_profile();
        position_feedback_t f=valid_feedback(); float x,y,w;
        for (unsigned t=1;t<=100;++t) {
            f.sample_ms=t; ++f.sequence; position_controller_prepare(&f,t);
        }
        position_controller_set_target(0,1000,0);
        f.steering_ready=f.steering_coarse_ready=0;
        for (unsigned t=101;t<=180;++t) {
            f.sample_ms=t; ++f.sequence;
            if (scenario==1 && t>=170) f.y+=1.0f;
            if (scenario==2 && t>=170) f.angular_rate=4.0f;
            position_controller_update(&f,t,&x,&y,&w);
            assert(!position_controller_faulted());
            assert(g_position_debug.state==POSITION_WAIT_FEEDBACK && x==0 && y==0);
            assert(g_position_debug.startup_blockers & 1U);
        }
        f.steering_ready=1; f.steering_error_deg=0; f.angular_rate=0;
        f.sample_ms=181; ++f.sequence;
        if (scenario==3) f.actuators_valid=0;
        if (scenario==4) f.sample_ms=100;
        position_controller_update(&f,181,&x,&y,&w);
        if (scenario==0 || scenario==2) {
            assert(g_position_debug.state==POSITION_MOVING && x>0);
        } else if (scenario<=2) {
            assert(g_position_debug.state==POSITION_WAIT_FEEDBACK && x==0);
            for (unsigned t=182;t<=350;++t) {
                f.sample_ms=t; ++f.sequence;
                position_controller_update(&f,t,&x,&y,&w);
                if (g_position_debug.state==POSITION_MOVING) break;
            }
            assert(g_position_debug.state==POSITION_MOVING);
        } else assert(position_controller_faulted());
    }
    puts("prepared steering wait: no extra settle, motion/yaw invalidate, stale OPS/CAN fault");
}

int main(void)
{
    test_prepared_wait_for_steering();
    test_prepared_launch();
    test_progressive_start();
    test_launch_ramp();
    for (unsigned i=0; i<2; ++i) {
        float distance = i ? 1200 : 300;
        vision_profile=0;
        run_move(distance,0,1,.08f,10,1,1,1,POSITION_OK);
        unsigned baseline_ms=last_move_ms;
        vision_profile=1;
        run_move(distance,0,1,.08f,10,1,1,1,POSITION_OK);
        printf("vision response %.0f mm: baseline %u ms -> %u ms\n",distance,baseline_ms,last_move_ms);
        assert(last_move_ms < baseline_ms);
    }
    /* Vision profile: short moves, reversal, slow feedback and weak traction. */
    const float vision_lengths[]={20,50,100,300,1200,3000};
    for(unsigned i=0;i<sizeof(vision_lengths)/sizeof(*vision_lengths);++i) {
        run_move(vision_lengths[i],0,1,.08f,10,1,1,1,POSITION_OK);
        run_move(vision_lengths[i],0,1,.12f,20,1,.4f,1,POSITION_OK);
    }
    run_move(300,0,-1,.08f,10,1,1,1,POSITION_OK);
    run_move(1000,-.70710678f,.70710678f,.08f,10,1,1,1,POSITION_OK);
    test_retarget(-300,1600); test_retarget(300,800); test_retarget(0,0);
    vision_profile=0;
    test_retarget(-300, 1600);
    test_retarget(300, 800);
    test_retarget(0, 0); /* Correction behind robot requires a stopped reversal. */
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
