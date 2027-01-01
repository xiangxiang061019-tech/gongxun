/* Poll the very same snapshot assembler for both live telemetry frames. */
#include "fixtures/F429-V6.2/APP/rk/rk_tx.c"
void chain_snapshot(robot_state_t *s,diag_t *d,uint32_t ms){snapshot(s,d,ms);}
