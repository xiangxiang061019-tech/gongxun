#ifndef F429_FAULT_CAPTURE_H
#define F429_FAULT_CAPTURE_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
/* Terminal fault path only. Does not rely on scheduler, DMA callbacks or HAL tick. */
__attribute__((noreturn)) void fault_capture(uint32_t kind);
#ifdef __cplusplus
}
#endif
#endif
