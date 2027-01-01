/* Simulated position and torque feedback at the servo cache boundary. */
#include "fixtures/F429-V6.2/APP/servo/servo_bus.c"

void sample_servos(void){
    bus.closed=1150; bus.open=2070; bus.cal=1;
    for(unsigned i=0;i<2;i++){
        j[i].stamp=HAL_GetTick();
        j[i].known=j[i].torque=j[i].valid=1;
        j[i].pos=i?1150:2070;
    }
}
