#ifndef APP_UART_H_
#define APP_UART_H_

#include <stdint.h>
#include <stdbool.h>

#include "app_data.h"

#ifdef __cplusplus
extern "C" {
#endif

void uart3_init(void);

void uart3_send_packet(SystemData_t *pkt);

bool uart3_wait_ack(uint32_t timeout_ms);

bool uart3_check_connection(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_UART_H_ */
