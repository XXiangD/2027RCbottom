#include "vision_launch.h"
#include "position_controller.h"
#include <assert.h>
#include <stdio.h>

int main(void)
{
    assert(vision_alignment_cap(NAN,1)==0);
    assert(vision_alignment_cap(180,1)==0);
    assert(vision_alignment_cap(15.01f,1)==0);
    assert(vision_alignment_cap(0,0)==0);
    assert(vision_launch_blockers(1,0,0,0,0)&2);
    assert(vision_launch_blockers(1,1,0,31,0)&4);
    assert(vision_launch_blockers(1,1,0,0,4)&8);
    float previous=MOTION_CRUISE_MM_S;
    for (unsigned i=0;i<=1500;++i) {
        float deg=i*.01f, cap=vision_alignment_cap(deg,2);
        assert(cap<=previous+.01f);
        assert(cap*2*sinf(deg*.01745329252f)<=40.001f);
        previous=cap;
    }
    assert(fabsf(vision_alignment_cap(4.99f,2)-vision_alignment_cap(5.01f,2))<2);
    assert(vision_alignment_cap(5.2f,2)>200); /* old reference cap was 75 */
    const float errors[]={0,5.2f,10,15,62};
    for (unsigned k=0;k<5;++k) {
        position_controller_reset();position_controller_use_vision_profile();
        position_feedback_t f={.valid=1,.actuators_valid=1};
        for(unsigned t=5;t<=100;t+=5) {
            f.sample_ms=t;++f.sequence;position_controller_prepare(&f,t);
        }
        position_controller_set_target(0,1200,0);
        f.steering_error_deg=errors[k];
        f.steering_ready=errors[k]<=5;
        f.steering_coarse_ready=errors[k]<=15;
        unsigned first=0, above50=0;
        float vx,vy,w;
        for(unsigned t=101;t<=160;++t) {
            if(t%5==0) {f.sample_ms=t;++f.sequence;}
            position_controller_update(&f,t,&vx,&vy,&w);
            assert(!position_controller_faulted());
            /* No motor plant simulated: stationary OPS, output commands only.
             * >=6 mm/s clears chassis normalized 0.001 vector deadband. */
            if(!first && vx*MOTION_ACTUATOR_FULL_MM_S>=6) first=t-100;
            if(!above50 && g_position_debug.drive_reference_mm_s>=50) above50=t-100;
        }
        if(k<4) {assert(first>0 && first<=60);assert(above50>0 && above50<=60);}
        else {assert(first==0 && above50==0);assert(g_position_debug.state==POSITION_WAIT_FEEDBACK);}
        printf("angle=%.1f deg: command>=6 mm/s at %u ms; command>=50 mm/s at %u ms (0=not reached; NOT physical motion)\n",errors[k],first,above50);
    }
    puts("vision launch policy and command latency passed");
}
