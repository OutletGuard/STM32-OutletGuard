#ifndef OG_HOST_H
#define OG_HOST_H

#include "stm32g4xx_hal.h"

void OG_Init(UART_HandleTypeDef *console_uart, UART_HandleTypeDef *temperature_uart);
void OG_Tick(void);
void OG_OnUartRxCplt(UART_HandleTypeDef *huart);
void OG_OnUartTxCplt(UART_HandleTypeDef *huart);
void OG_OnUartError(UART_HandleTypeDef *huart);

#endif
