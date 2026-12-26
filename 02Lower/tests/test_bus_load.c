/* Replay the production DMA scheduler with continuous 20 ms chassis changes,
 * a 100 ms rotating health poll and idle Z/X/R position reads every 200 ms.
 * Config overrides affect only this test translation unit. */
#include "config/config_app.h"
#ifdef TEST_PERIOD
#undef CHASSIS_WHEEL_UPDATE_MS
#define CHASSIS_WHEEL_UPDATE_MS TEST_PERIOD
#undef MOTOR_BUS_DRIVE_QUERY_MS
#define MOTOR_BUS_DRIVE_QUERY_MS MOTOR_BUS_QUERY_PERIOD_MS
#endif
#define main base_dma_suite
#include "test_bus_dma.c"
#undef main
int main(int argc,char **argv)
{
    (void)argv;
    assert(motor_bus_x42s_transport_init()==HAL_OK);
    test_chassis_exchange();
    feedback_enabled=1;
    uint32_t prev[8]={0}, longest=0U, count[8]={0}, last_sync=0U;
    unsigned sync=0U, bytes=0U, delayed=argc>1, gap=0, health=0;
    unsigned start=now, v_due=1, x_due=1, s_due=1;
    for (unsigned t=1;t<=20000;t++) {
        if (t>=v_due) {
            v_due+=20;
            int16_t r=(int16_t)(700+t%1300);
            int16_t w[4]={r,-r,r,r};
            motor_bus_chassis_set_velocity(w);
        }
        if (t>=x_due) {
            x_due+=200;
            for(uint8_t addr=5;addr<=7;addr++) (void)motor_bus_x42s_request_position(addr);
        }
        if (t>=s_due) {s_due+=100; (void)motor_bus_x42s_request_status((uint8_t)(1U+(t/100U)%4));}
        bus_tick(1);
        if (phase!=BUS_TX) continue;
        uint8_t addr=sent_bytes[0], fn=sent_bytes[1];
        if (fn==X42S_SYNC || fn==X42S_VELOCITY) {
            bytes+=fn==X42S_SYNC ? 4U : X42S_VELOCITY_SIZE+4U;
            if (fn==X42S_SYNC) {
                sync++;
                if (last_sync && now-last_sync>gap) gap=now-last_sync;
                last_sync=now;
            }
            /* Bound the tick rounding cost of a 176 us velocity frame. */
            if (delayed) bus_tick(1);
            complete_dma(fn==X42S_SYNC?0U:2U);
        } else {
            unsigned len=fn==X42S_READ_RPM?6U:(fn==X42S_READ_POSITION?8U:4U);
            assert(addr>=1&&addr<=7);
            uint8_t reply[8]={addr,fn,0,0,0,0,0,0};
            reply[len-1]=X42S_FRAME_END;
            bytes+=3+len;
            if(fn==X42S_READ_STATUS) health++;
            else {
                count[addr]++;
                if (addr<5 && prev[addr] && now-prev[addr]>longest)
                    longest=now-prev[addr];
                prev[addr]=now;
            }
            motor_bus_x42s_uart_tx_complete();
            if (delayed) bus_tick(1);
            rx_write(reply,len);service_bus();
        }
        t=now-start;
    }
    printf("period=%d slow=%u sync=%u max_group_gap=%u rpm=%u,%u,%u,%u max_gap=%u pos=%u,%u,%u health=%u tx_failed=%lu q_timeout=%u wire=%.2f%%\n",
          CHASSIS_WHEEL_UPDATE_MS,delayed,sync,gap,count[1],count[2],count[3],count[4],
          longest,count[5],count[6],count[7],health,(unsigned long)tx_failed,query_timeout_count,
          100.*bytes*10./(20.*MOTOR_BUS_UART_BAUDRATE));
    #ifndef TEST_PERIOD
    assert(!tx_failed && !query_timeout_count && sync>300);
    assert(longest<CHASSIS_PID_FEEDBACK_FRESH_MS && health>=180);
    for(int i=5;i<=7;i++) assert(count[i]>=90);
#endif
    return 0;
}
