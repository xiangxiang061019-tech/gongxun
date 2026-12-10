#ifndef SAFETY_H
#define SAFETY_H

#include <stdint.h>

/* 安全监控任务（最高优先级，5ms 周期，独占看门狗）：
 *  - 汇总所有关键任务心跳；只有全部心跳新鲜且无急停时才喂 IWDG
 *  - 心跳超时经确认后锁存 ESTOP：底盘/机械臂检测到该标志必须先停机，
 *    随后看门狗停止喂狗，约 2s 后 IWDG 复位整机
 *  - 汇总总线/舵机故障位供状态帧上报
 */

enum {
    SAFETY_BEAT_CHASSIS,
    SAFETY_BEAT_ARM,
    SAFETY_BEAT_SERVO,
    SAFETY_BEAT_OPS,
    SAFETY_BEAT_MOTOR_BUS,
    SAFETY_BEAT_RKTX,
    SAFETY_BEAT_RKRX,
    SAFETY_BEAT_COUNT
};

/* 故障位 */
#define SAFETY_FLAG_BEAT_MISS   0x01U
#define SAFETY_FLAG_IWDG_ON     0x02U
#define SAFETY_FLAG_MOTOR_FAULT 0x04U
#define SAFETY_FLAG_SERVO_OFF   0x08U
#define SAFETY_FLAG_ESTOP       0x10U
#define SAFETY_FLAG_STARTUP     0x80U  /* FreeRTOS resource creation failed */

void safety_init(void);
void safety_task(void *argument);
void safety_beat(uint8_t id);

/* 请求急停（可被安全任务或底盘/机械臂模块调用）：锁存标志，禁止喂狗 */
void safety_request_estop(uint8_t reason_flags);
/* 急停是否锁存：底盘/机械臂必须在每个周期检查并执行停机 */
uint8_t safety_is_estop(void);
/* 显式清除急停（仅在确认故障排除后，由调试命令调用） */
void safety_clear_estop(void);

uint8_t safety_get_flags(void);
uint8_t safety_get_miss_count(void);
uint8_t safety_is_wdg_enabled(void);

#endif /* SAFETY_H */
