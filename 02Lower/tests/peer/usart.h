/* Host substitute for the F103 serial and interrupt primitives only. */
#ifndef PEER_STUB_USART_H
#define PEER_STUB_USART_H
#include <stdint.h>
#include <stddef.h>
typedef enum { SENSOR, LINK } serial_port_t;
void Serial_reset_rx(serial_port_t port);
int Serial_take(serial_port_t port,uint8_t *dst);
void Serial_tx_start(serial_port_t port,const uint8_t *data,uint16_t n);
void Serial_tx_watchdog(serial_port_t port,uint32_t now);
uint32_t Serial_lock(void);
void Serial_unlock(uint32_t old);
#ifdef OPS_HOST
#define HAL_OK 0
#define FLASH_PAGE_SIZE 1024U
#define FLASH_TYPEERASE_PAGES 2U
#define FLASH_TYPEPROGRAM_HALFWORD 1U
#define __HAL_FLASH_CLEAR_FLAG(x) ((void)0)
typedef struct { uint32_t TypeErase,PageAddress,NbPages; } FLASH_EraseInitTypeDef;
uint8_t *host_flash_page(uint32_t addr);
int HAL_FLASH_Unlock(void);
int HAL_FLASH_Lock(void);
int HAL_FLASHEx_Erase(const FLASH_EraseInitTypeDef *page,uint32_t *err);
int HAL_FLASH_Program(uint32_t kind,uint32_t addr,uint16_t half);
#endif
#endif
