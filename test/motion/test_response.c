#include "response_test.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static response_feedback_t feedback;
static void frames(uint32_t now, int rpm)
{
    for (unsigned i=0; i<4; ++i) {
        ++feedback.count[i]; feedback.rx_ms[i]=now;
        feedback.rpm[i]=(int16_t)(i&1 ? -rpm : rpm);
    }
}
static void setup(uint32_t now)
{
    memset(&feedback, 0, sizeof feedback);
    feedback.valid=1;
    frames(now,0);
    response_test_arm(7);
}
static void test_pulse(uint32_t base)
{
    setup(base);
    assert(response_test_start(6,1,1,0,&feedback,base));
    assert(response_test_start(7,0,1,0,&feedback,base));
    assert(response_test_start(7,1,0,0,&feedback,base));
    assert(response_test_start(7,1,10001,0,&feedback,base));
    feedback.valid=0; assert(response_test_start(7,1,1,0,&feedback,base));
    feedback.valid=1; frames(base,30);
    assert(response_test_start(7,1,1,0,&feedback,base));
    frames(base,0);
    assert(!response_test_start(7,1,0,-1,&feedback,base));
    response_output_t out=response_test_update(&feedback,base+1);
    assert(g_response_test.state==RESPONSE_DRIVE && out.speed==RESPONSE_RPM/6000);
    assert(out.forward==0 && out.left==-1);
    assert(response_test_start(7,2,1,0,&feedback,base+1));
    frames(base+2,60); response_test_update(&feedback,base+2);
    assert(g_response_test.wheel_mask==0);
    response_test_update(&feedback,base+3); /* A duplicate frame cannot confirm. */
    assert(g_response_test.wheel_mask==0);
    frames(base+4,40); response_test_update(&feedback,base+4); /* Noise resets streak. */
    frames(base+5,60); response_test_update(&feedback,base+5);
    frames(base+6,60); response_test_update(&feedback,base+6);
    assert(g_response_test.wheel_mask==15);
    assert(g_response_test.first_ms[0]==base+5 && g_response_test.confirm_ms[0]==base+6);
    for (uint32_t t=7; t<=RESPONSE_PULSE_MS+1; ++t) {
        frames(base+t,60); out=response_test_update(&feedback,base+t);
        if (t<RESPONSE_PULSE_MS+1) assert(out.speed>0);
    }
    assert(out.speed==0 && g_response_test.state==RESPONSE_STOPPING);
    for (uint32_t t=RESPONSE_PULSE_MS+2; t<=RESPONSE_PULSE_MS+52; ++t) {
        frames(base+t,0); out=response_test_update(&feedback,base+t);
    }
    assert(out.cut && g_response_test.state==RESPONSE_DONE);
    assert(response_test_start(7,3,1,0,&feedback,base+400));
}
int main(void)
{
    test_pulse(100);
    test_pulse(UINT32_MAX-20U); /* millisecond wraparound */
    setup(200); assert(!response_test_start(7,1,1,0,&feedback,200));
    response_test_update(&feedback,201);
    frames(202,60); response_test_update(&feedback,202);
    frames(203,60);
    for (unsigned i=0;i<4;++i) ++feedback.count[i]; /* an unobserved intermediate frame */
    response_test_update(&feedback,203);
    assert(!g_response_test.wheel_mask);
    frames(204,60); response_test_update(&feedback,204);
    assert(g_response_test.wheel_mask==15 && g_response_test.first_ms[0]==203);
    setup(100); assert(!response_test_start(7,1,1,0,&feedback,100));
    for (uint32_t t=101;t<=452;++t) {
        frames(t,0); response_test_update(&feedback,t);
    }
    assert(g_response_test.state==RESPONSE_DONE && !g_response_test.wheel_mask);
    setup(100); feedback.steering_error_deg=30;
    assert(!response_test_start(7,1,1,0,&feedback,100));
    for (uint32_t t=101;t<=1100;++t) {
        frames(t,0); response_output_t out=response_test_update(&feedback,t);
        assert(out.speed==0);
    }
    assert(g_response_test.fault==RESPONSE_ALIGN_TIMEOUT);
    setup(100); assert(!response_test_start(7,1,1,0,&feedback,100));
    response_test_update(&feedback,101); feedback.valid=0;
    assert(response_test_update(&feedback,102).cut);
    assert(g_response_test.fault==RESPONSE_CAN_LOST);
    setup(100); assert(!response_test_start(7,1,1,0,&feedback,100));
    assert(response_test_update(&feedback,121).cut);
    assert(g_response_test.fault==RESPONSE_TIMING);
    setup(100); assert(!response_test_start(7,1,1,0,&feedback,100));
    response_test_update(&feedback,101); feedback.steering_error_deg=16;
    assert(response_test_update(&feedback,102).cut);
    assert(g_response_test.fault==RESPONSE_ALIGNMENT_LOST);
    setup(100); assert(!response_test_start(7,1,1,0,&feedback,100));
    response_test_cancel(); assert(response_test_update(&feedback,101).cut);
    assert(g_response_test.fault==RESPONSE_CANCELLED);
    setup(100); assert(!response_test_start(7,1,1,0,&feedback,100));
    for (uint32_t t=101;t<=1401;++t) {
        frames(t,t==101?0:60); response_test_update(&feedback,t);
    }
    assert(g_response_test.fault==RESPONSE_STOP_TIMEOUT);
    setup(100); feedback.steering_error_deg=NAN;
    assert(!response_test_start(7,1,1,0,&feedback,100));
    assert(response_test_update(&feedback,101).speed==0);
    response_test_cancel();
    puts("no-OPS response: bounded pulse, fresh-frame confirmation, rollover, re-arm, CAN/timing/alignment/cancel/stop faults passed");
}
