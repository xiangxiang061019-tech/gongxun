#ifndef MOTOR_BUS_ACK_H
#define MOTOR_BUS_ACK_H
#include <stdint.h>

typedef struct {
    uint32_t until_ms;
    uint8_t active;
} motor_bus_quiet_t;

static inline uint8_t motor_bus_before(uint32_t now, uint32_t deadline)
{
    return (int32_t)(now - deadline) < 0;
}

static inline uint8_t motor_bus_reply_matches(uint8_t expected_address, uint8_t expected_function,
                                              uint8_t address, uint8_t function, uint8_t code,
                                              uint8_t control, uint32_t now, uint32_t deadline)
{
    if (!motor_bus_before(now, deadline) || address != expected_address) return 0U;
    if (function == 0U) return code == 0xEEU;
    if (function != expected_function) return 0U;
    if (!control) return 1U;
    /* 0x9F is an unsolicited move-complete message, not a command ACK. */
    return code == 0x02U || code == 0xE2U || code == 0xEEU || code == 0x12U || code == 0x22U;
}

static inline void motor_bus_begin_quiet(motor_bus_quiet_t *quiet, uint32_t now, uint32_t duration)
{
    quiet->active = 1U;
    quiet->until_ms = now + duration;
}

static inline uint8_t motor_bus_is_quiet(const motor_bus_quiet_t *quiet, uint32_t now)
{
    return quiet->active && motor_bus_before(now, quiet->until_ms);
}
#endif
