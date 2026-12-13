#include "nta8a01.h"
#include <string.h>

uint16_t NTA8A01_CRC16(const uint8_t *data, uint16_t len)
{
  uint16_t crc = 0xFFFFU;
  for (uint16_t i = 0; i < len; i++)
  {
    crc ^= (uint16_t)data[i];
    for (uint8_t bit = 0; bit < 8U; bit++)
    {
      if ((crc & 0x0001U) != 0U)
      {
        crc = (uint16_t)((crc >> 1U) ^ 0xA001U);
      }
      else
      {
        crc >>= 1U;
      }
    }
  }
  return crc;
}

static void NTA8A01_FlushRx(UART_HandleTypeDef *huart)
{
  __HAL_UART_CLEAR_OREFLAG(huart);
  __HAL_UART_CLEAR_FEFLAG(huart);
  __HAL_UART_CLEAR_NEFLAG(huart);
  __HAL_UART_CLEAR_PEFLAG(huart);

  while (__HAL_UART_GET_FLAG(huart, UART_FLAG_RXNE) != RESET)
  {
    volatile uint32_t dummy = huart->Instance->RDR;
    (void)dummy;
  }
}

NTA8A01_Status_t NTA8A01_ReadTemp(UART_HandleTypeDef *huart,
                                  uint8_t slave_addr,
                                  uint32_t timeout_ms,
                                  NTA8A01_Reading_t *out)
{
  if ((huart == NULL) || (out == NULL))
  {
    return NTA8A01_ERR_FRAME;
  }

  memset(out, 0, sizeof(*out));

  /* 组装 Modbus RTU 读保持寄存器请求: [addr] 03 00 00 00 01 [crc_lo] [crc_hi] */
  out->tx_buf[0] = slave_addr;
  out->tx_buf[1] = 0x03U;
  out->tx_buf[2] = (uint8_t)((NTA8A01_REG_TEMP >> 8U) & 0xFFU);
  out->tx_buf[3] = (uint8_t)(NTA8A01_REG_TEMP & 0xFFU);
  out->tx_buf[4] = 0x00U;
  out->tx_buf[5] = 0x01U;

  uint16_t tx_crc = NTA8A01_CRC16(out->tx_buf, 6U);
  out->tx_buf[6] = (uint8_t)(tx_crc & 0xFFU);         /* CRC Low */
  out->tx_buf[7] = (uint8_t)((tx_crc >> 8U) & 0xFFU); /* CRC High */

  /* 发送前清空残留接收字节与错误标志 */
  NTA8A01_FlushRx(huart);

  if (HAL_UART_Transmit(huart, out->tx_buf, 8U, 50U) != HAL_OK)
  {
    out->status = NTA8A01_ERR_TX;
    return out->status;
  }

  /* 逐字节带总超时接收 7 字节应答，便于在超时/错帧时保留已收到的调试数据 */
  uint32_t start = HAL_GetTick();
  while (out->rx_len < 7U)
  {
    if (__HAL_UART_GET_FLAG(huart, UART_FLAG_ORE) != RESET)
    {
      __HAL_UART_CLEAR_OREFLAG(huart);
    }
    if (__HAL_UART_GET_FLAG(huart, UART_FLAG_FE) != RESET)
    {
      __HAL_UART_CLEAR_FEFLAG(huart);
    }
    if (__HAL_UART_GET_FLAG(huart, UART_FLAG_NE) != RESET)
    {
      __HAL_UART_CLEAR_NEFLAG(huart);
    }

    if (__HAL_UART_GET_FLAG(huart, UART_FLAG_RXNE) != RESET)
    {
      out->rx_buf[out->rx_len++] = (uint8_t)(huart->Instance->RDR & 0xFFU);
      continue;
    }

    if ((HAL_GetTick() - start) >= timeout_ms)
    {
      out->status = NTA8A01_ERR_TIMEOUT;
      return out->status;
    }
  }

  /* 校验地址、功能码与字节数: [addr] 03 02 [hi] [lo] [crc_lo] [crc_hi] */
  if ((out->rx_buf[0] != slave_addr) ||
      (out->rx_buf[1] != 0x03U) ||
      (out->rx_buf[2] != 0x02U))
  {
    out->status = NTA8A01_ERR_FRAME;
    return out->status;
  }

  uint16_t rx_crc   = (uint16_t)out->rx_buf[5] | ((uint16_t)out->rx_buf[6] << 8U);
  uint16_t calc_crc = NTA8A01_CRC16(out->rx_buf, 5U);
  if (rx_crc != calc_crc)
  {
    out->status = NTA8A01_ERR_CRC;
    return out->status;
  }

  out->raw_reg  = ((uint16_t)out->rx_buf[3] << 8U) | (uint16_t)out->rx_buf[4];
  out->temp_x10 = (int16_t)out->raw_reg;

  if (out->raw_reg == NTA8A01_PROBE_OPEN_CODE)
  {
    out->status = NTA8A01_ERR_PROBE_OPEN;
    return out->status;
  }

  out->status = NTA8A01_OK;
  return out->status;
}

const char *NTA8A01_StatusStr(NTA8A01_Status_t status)
{
  switch (status)
  {
    case NTA8A01_OK:             return "OK";
    case NTA8A01_ERR_TX:         return "TX_ERR";
    case NTA8A01_ERR_TIMEOUT:    return "TIMEOUT";
    case NTA8A01_ERR_FRAME:      return "BAD_FRAME";
    case NTA8A01_ERR_CRC:        return "CRC_ERR";
    case NTA8A01_ERR_PROBE_OPEN: return "PROBE_OPEN(0xF555)";
    default:                     return "UNKNOWN";
  }
}
