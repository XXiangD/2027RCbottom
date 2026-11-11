#include "position_controller.h"
#include <assert.h>
#include <stdio.h>
int main(void)
{
    float x,y,w;
    position_controller_init();
    position_controller_set_target(0,1000,0);
    assert(g_position_debug.fault == POSITION_AUTO_DISABLED);
    position_feedback_t f = {.valid=1,.actuators_valid=1,.steering_ready=1};
    for (unsigned t=1;t<1000;++t) {
        f.sample_ms=t;f.sequence++;
        position_controller_update(&f,t,&x,&y,&w);
        assert(x==0 && y==0 && w==0);
        assert(!position_controller_reached());
    }
    puts("explicitly disabled auto interlock passed");
}
