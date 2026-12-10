#ifndef SYSTEM_TASKS_H
#define SYSTEM_TASKS_H
#include <stdint.h>
uint8_t system_tasks_create(void);
void system_tasks_read_stack_space(uint8_t free_words[8]);
#endif
