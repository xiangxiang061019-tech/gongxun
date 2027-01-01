/* Exercise the DMA byte ring and transfer ownership in the actual UART drivers. */
#include <assert.h>
#include <stdio.h>

#include "../APP/motor_bus/motor_bus_x42s.c"
#include "../APP/motor_bus/motor_bus_chassis.c"
#define TEST_UART huart3
#define RX_EVENT() motor_bus_x42s_rx_event()

static DMA_HandleTypeDef dma;
static test_uart_regs_t uart_regs;
UART_HandleTypeDef TEST_UART = {.Instance = &uart_regs, .hdmarx = &dma, .Init.BaudRate = 1000000U};
struct test_core_debug test_core_debug;
struct test_dwt test_dwt;
uint32_t SystemCoreClock = 180000000U;
static uint8_t *rx_data;
static uint16_t rx_size, rx_pos;
static uint32_t now, mask;
static const uint8_t *sent_bytes;
static uint8_t tx_starts, reject_abort, reject_tx;
typedef struct {
    uint32_t count, head, tail, item_size, depth;
    uint8_t items[32U][64U];
} test_queue_t;
static test_queue_t queue_pool[12];
static unsigned queue_used;
#define test_tx_queue (*(test_queue_t *)(id))

osMessageQueueId_t osMessageQueueNew(uint32_t count, uint32_t size, const void *attr)
{
    (void)attr;
    assert(queue_used<12);
    osMessageQueueId_t id=&queue_pool[queue_used++];
    assert(count <= 32U && size <= sizeof(test_tx_queue.items[0]));
    memset(&test_tx_queue, 0, sizeof(test_tx_queue));
    test_tx_queue.depth = count;
    test_tx_queue.item_size = size;
    return &test_tx_queue;
}

uint32_t osMessageQueueGetSpace(osMessageQueueId_t id)
{
    (void)id;
    return test_tx_queue.depth - test_tx_queue.count;
}

uint32_t osMessageQueueGetCount(osMessageQueueId_t id)
{
    (void)id;
    return test_tx_queue.count;
}

int osMessageQueueReset(osMessageQueueId_t id)
{
    (void)id;
    test_tx_queue.count = test_tx_queue.head = test_tx_queue.tail = 0U;
    return osOK;
}

int osMessageQueueGet(osMessageQueueId_t id, void *item, uint8_t *priority, uint32_t timeout)
{
    (void)id;
    (void)priority;
    assert(timeout == 0U);
    if (test_tx_queue.count == 0U) return osError;
    memcpy(item, test_tx_queue.items[test_tx_queue.head], test_tx_queue.item_size);
    test_tx_queue.head = (test_tx_queue.head + 1U) % test_tx_queue.depth;
    --test_tx_queue.count;
    return osOK;
}

int osMessageQueuePut(osMessageQueueId_t id, const void *item, uint8_t priority, uint32_t timeout)
{
    (void)id;
    (void)priority;
    assert(timeout == 0U);
    if (test_tx_queue.count == test_tx_queue.depth) return osError;
    memcpy(test_tx_queue.items[
               (test_tx_queue.head + test_tx_queue.count) % test_tx_queue.depth],
           item, test_tx_queue.item_size);
    ++test_tx_queue.count;
    return osOK;
}

static uint8_t estop;
static void rx_write(const uint8_t *data, uint16_t len);
uint8_t safety_is_estop(void) { return estop; }
void safety_beat(uint8_t id) { (void)id; }

HAL_StatusTypeDef HAL_UART_AbortTransmit_IT(UART_HandleTypeDef *uart)
{
    assert(uart == &huart3);
    if (reject_abort) return HAL_ERROR;
    motor_bus_x42s_uart_tx_aborted();
    return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_AbortReceive_IT(UART_HandleTypeDef *uart)
{
    assert(uart == &huart3);
    motor_bus_x42s_uart_rx_aborted();
    return HAL_OK;
}

uint32_t HAL_GetTick(void) { return now; }
uint32_t __get_PRIMASK(void) { return mask; }
void __disable_irq(void) { mask = 1U; }
void __enable_irq(void) { mask = 0U; }
void __set_PRIMASK(uint32_t key) { mask = key; }
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *uart, uint8_t *buffer, uint16_t len)
{
    rx_data = buffer;
    rx_size = len;
    rx_pos = 0U;
    uart->hdmarx->remaining = len;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *uart, const uint8_t *buffer, uint16_t len)
{
    (void)uart;
    assert(len >= 3U);
    if (reject_tx) return HAL_BUSY;
    sent_bytes = buffer;
    ++tx_starts;
    return HAL_OK;
}


static void rx_write(const uint8_t *data, uint16_t len)
{
    for (uint16_t i = 0U; i < len; ++i) {
        rx_data[rx_pos] = data[i];
        rx_pos = (uint16_t)((rx_pos + 1U) % rx_size);
        dma.remaining = rx_size - rx_pos;
        if (rx_pos == 0U || rx_pos == rx_size / 2U) RX_EVENT();
    }
    RX_EVENT();
}


#include "../APP/arm/arm_control.c"
#include "../APP/arm/arm_profile.c"
#include "../APP/arm/arm_homing.c"
#include "../APP/arm/arm_arch.c"
static uint8_t mock_loaded,tray_trigger,mock_path_running,mock_tray_ok,mock_claimed;
uint8_t servo_tray_claim(uint16_t pos)
{
    assert(pos<=4095);
    if(mock_claimed) return 0;
    mock_claimed=1;
    return 1;
}
uint8_t servo_tray_ready(uint16_t pos) { return mock_tray_ok && pos<=4095; }
uint8_t servo_tray_start(uint16_t pos,uint16_t speed)
{
    assert(mock_claimed);
    return servo_tray_ready(pos) || servo_set_aux_position(2,pos,speed,0);
}
void servo_tray_release(void) { mock_claimed=0; }
uint8_t chassis_has_command(void) { return mock_path_running; }
void chassis_post_stop(void) { mock_path_running=0; motor_bus_chassis_stop(); }
uint8_t servo_empty_confirmed(void) { return !mock_loaded; }
uint8_t servo_set_aux_position(uint8_t id,uint16_t pos,uint16_t speed,uint16_t ms)
{
    (void)speed;(void)ms;
    assert(id==2 && pos<=4095);
    ++tray_trigger;
    return 1;
}
static inline uint16_t u16be(const uint8_t *p) { return (uint16_t)(p[0]*256U+p[1]); }
static inline int32_t goal(const uint8_t *p)
{
    int32_t m = (int32_t)(((uint32_t)u16be(p+9)<<16) | u16be(p+11));
    return p[2] ? -m : m;
}

static inline void position_reply(uint8_t *p, int32_t pos)
{
    uint32_t n = pos<0 ? (uint32_t)-(int64_t)pos : (uint32_t)pos;
    p[2] = (pos<0);
    p[3] = (uint8_t)(n>>24); p[4] = (uint8_t)(n>>16);
    p[5] = (uint8_t)(n>>8); p[6] = (uint8_t)n; p[7] = 0x6B;
}
