#ifndef OPS_LINK_H
#define OPS_LINK_H
#include "protocol.h"
void Link_init(void);
void Link_poll(uint32_t now);
void Link_discard_rx(void);
const ops_request_t *Link_next(void);
uint8_t Link_free(void);
void Link_queue(uint8_t type, const void *payload);
void Link_tx_complete(uint8_t ok);
#endif
