#ifndef OPS9_SESSION_H
#define OPS9_SESSION_H
#include "stm32f1xx_hal.h"
typedef enum { OPS9_WAIT_START = 0, OPS9_CALIBRATING, OPS9_RUNNING, OPS9_POSE_ERROR } ops9_session_state_t;
void Ops9_session_init(void);
void Ops9_session_task(void);
ops9_session_state_t Ops9_session_state(void);
#endif
