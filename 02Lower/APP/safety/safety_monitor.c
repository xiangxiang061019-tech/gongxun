/* 安全监控任务 + 独立看门狗（IWDG）
 *
 * 设计要点（v3）：
 *  - 最高优先级任务，5ms 周期，独占 IWDG 刷新
 *  - 只有「所有关键任务心跳新鲜」且「没有锁存急停」时才喂狗；
 *    任一条件不满足 → 停止喂狗，约 2s 后 IWDG 复位整机
 *  - 心跳超时需连续确认（SAFETY_BEAT_CONFIRM_CHECKS 次）才锁存 ESTOP，
 *    避免单次调度抖动误触发；恢复后自动清除 BEAT_MISS
 *  - safety_request_estop() 可被底盘（反馈丢失）/机械臂（限位硬停）调用，
 *    底盘与机械臂在各自任务周期内检查 safety_is_estop() 并执行停机
 *  - 不直接操作电机总线：停机动作由 chassisTask/armTask 在任务上下文完成
 */

#include "safety/safety_monitor.h"
#include "config/config_app.h"
#include "main.h"
#include "cmsis_os.h"
#include "chassis/chassis_control.h"
#include "motor_bus/motor_bus_x42s.h"
#include "servo/servo_bus.h"
#include "system/system_timing.h"

static volatile uint32_t beats[SAFETY_BEAT_COUNT];
static volatile uint8_t  flags;
static volatile uint8_t  wdg_on;
static volatile uint8_t  estop_latched;
static volatile uint8_t  miss_streak;   /* 心跳缺失连续确认计数 */
static volatile uint8_t  miss_count;    /* 累计异常次数（诊断用） */

void safety_beat(uint8_t id)
{
    if (id < SAFETY_BEAT_COUNT)
        beats[id] = HAL_GetTick();
}

#if SAFETY_IWDG_ENABLE
static void iwdg_start(void)
{
    /* 使能 LSI */
    RCC->CSR |= RCC_CSR_LSION;
    while ((RCC->CSR & RCC_CSR_LSIRDY) == 0U)
    {
    }
    IWDG->KR = 0x5555U;          /* 解锁 PR/RLR */
    IWDG->PR = 4U;               /* LSI/32 = 1kHz */
    IWDG->RLR = 2000U;           /* 约 2.0s */
    IWDG->KR = 0xCCCCU;          /* 启动 */
    wdg_on = 1U;
    flags |= SAFETY_FLAG_IWDG_ON;
}

static void iwdg_feed(void)
{
    IWDG->KR = 0xAAAAU;
}
#else
static void iwdg_start(void) { wdg_on = 0U; }
static void iwdg_feed(void)  { }
#endif

void safety_request_estop(uint8_t reason_flags)
{
    uint32_t irq = __get_PRIMASK();
    uint8_t newly_latched;

    __disable_irq();
    newly_latched = !estop_latched;
    flags |= (uint8_t)(SAFETY_FLAG_ESTOP | reason_flags);
    estop_latched = 1U;
    __set_PRIMASK(irq);
    if (newly_latched) {
        chassis_post_stop(1U);
    }
}

uint8_t safety_is_estop(void)
{
    return estop_latched;
}

void safety_clear_estop(void)
{
    uint32_t irq = __get_PRIMASK();

    __disable_irq();
    estop_latched = 0U;
    miss_streak = 0U;
    flags &= (uint8_t)~(SAFETY_FLAG_ESTOP | SAFETY_FLAG_BEAT_MISS);
    __set_PRIMASK(irq);
}

void safety_task(void *argument)
{
    uint32_t next = osKernelGetTickCount();
    uint32_t last_check = HAL_GetTick();
    uint8_t i;

    (void)argument;
    iwdg_start();
    for (;;)
    {
        uint32_t now = HAL_GetTick();

        if ((uint32_t)(now - last_check) >= SAFETY_CHECK_MS)
        {
            uint8_t beat_miss = 0U;

            last_check = now;

            /* 1) 心跳新鲜度：任一关键任务超时即视为缺失 */
            for (i = 0U; i < SAFETY_BEAT_COUNT; ++i)
            {
#if !SERVO_ENABLE
                if (i == SAFETY_BEAT_SERVO) continue;
#endif
                if ((uint32_t)(now - beats[i]) > SAFETY_BEAT_TIMEOUT_MS)
                {
                    beat_miss = 1U;
                    break;
                }
            }
            if (beat_miss != 0U)
            {
                if (miss_streak < 0xFFU)
                    miss_streak++;
                if (miss_streak >= SAFETY_BEAT_CONFIRM_CHECKS)
                {
                    flags |= SAFETY_FLAG_BEAT_MISS;
                    safety_request_estop(SAFETY_FLAG_BEAT_MISS);
                }
            }
            else
            {
                miss_streak = 0U;
                flags &= (uint8_t)~SAFETY_FLAG_BEAT_MISS;
            }

            /* 2) 电机总线故障位 */
            {
                motor_bus_x42s_stats_t st;
                flags &= (uint8_t)~SAFETY_FLAG_MOTOR_FAULT;
                motor_bus_x42s_get_stats(&st);
                if (st.faulted != 0U || st.motion_blocked != 0U)
                    flags |= SAFETY_FLAG_MOTOR_FAULT;
            }

            /* 3) 舵机在线状态 */
#if SERVO_ENABLE
            {
                uint8_t online = 0U;
                servo_get_status(&online, NULL);
                if (online == 0U)
                    flags |= SAFETY_FLAG_SERVO_OFF;
                else
                    flags &= (uint8_t)~SAFETY_FLAG_SERVO_OFF;
            }
#endif
        }

        /* 4) 看门狗：只有无急停且心跳全部新鲜时才喂 */
        if (estop_latched == 0U && (flags & SAFETY_FLAG_BEAT_MISS) == 0U)
            iwdg_feed();

        system_wait_period(&next, 5U);
    }
}

void safety_init(void)
{
    uint32_t now = HAL_GetTick();
    uint8_t i;

    for (i = 0U; i < SAFETY_BEAT_COUNT; ++i)
        beats[i] = now;
    flags = 0U;
    miss_streak = 0U;
    miss_count = 0U;
    estop_latched = 0U;
    wdg_on = 0U;
}

uint8_t safety_get_flags(void)      { return flags; }
uint8_t safety_get_miss_count(void) { return miss_count; }
uint8_t safety_is_wdg_enabled(void) { return wdg_on; }
