#ifndef __NTA8A01_H
#define __NTA8A01_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32g4xx_hal.h"
#include <stdint.h>

/* NTA8A01 默认 Modbus RTU 参数 */
#define NTA8A01_DEFAULT_ADDR      0x01U
#define NTA8A01_REG_TEMP          0x0000U
#define NTA8A01_PROBE_OPEN_CODE   0xF555U  /* -2731 -> -273.1 C, 探头未插或开路 */

typedef enum {
  NTA8A01_OK = 0,
  NTA8A01_ERR_TX,
  NTA8A01_ERR_TIMEOUT,
  NTA8A01_ERR_FRAME,
  NTA8A01_ERR_CRC,
  NTA8A01_ERR_PROBE_OPEN
} NTA8A01_Status_t;

typedef struct {
  NTA8A01_Status_t status;
  int16_t          temp_x10;   /* 温度 * 10, 例如 254 表示 25.4 C */
  uint16_t         raw_reg;    /* 寄存器 0x0000 原始 16-bit 值 */
  uint8_t          tx_buf[8];  /* 本次发送的 8 字节请求帧 */
  uint8_t          rx_buf[7];  /* 实际收到的应答字节 */
  uint8_t          rx_len;     /* 实际收到的字节数 (正常应为 7) */
} NTA8A01_Reading_t;

/**
 * @brief 计算 Modbus RTU CRC-16 (多项式 0xA001, 初值 0xFFFF)
 */
uint16_t NTA8A01_CRC16(const uint8_t *data, uint16_t len);

/**
 * @brief 通过 Modbus RTU 读取 NTA8A01 温度 (寄存器 0x0000)
 * @param huart       连接到 NTA8A01 的 UART 句柄 (USART3, 9600 8N1)
 * @param slave_addr  从机地址 (默认 0x01)
 * @param timeout_ms  单次应答超时时间 (建议 200 ms)
 * @param out         输出结果与原始调试帧
 */
NTA8A01_Status_t NTA8A01_ReadTemp(UART_HandleTypeDef *huart,
                                  uint8_t slave_addr,
                                  uint32_t timeout_ms,
                                  NTA8A01_Reading_t *out);

/**
 * @brief 将状态枚举转为简短可读字符串
 */
const char *NTA8A01_StatusStr(NTA8A01_Status_t status);

#ifdef __cplusplus
}
#endif

#endif /* __NTA8A01_H */
