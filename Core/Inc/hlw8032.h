#ifndef __HLW8032_H
#define __HLW8032_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32g4xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

/* Default voltage divider coeff: 4 x 470k / 1k = 1.88 -> scaled x100 = 188 */
#define HLW8032_VOLT_COEFF_X100   188U

/* Shunt resistor current coeff (mA scale = 1000 / R_mohm):
 *   R002 (2 mOhm, seen on user's green board) -> coeff = 0.5 -> 500
 *   R001 (1 mOhm)                             -> coeff = 1.0 -> 1000
 */
#define HLW8032_SHUNT_R002_MA     500U
#define HLW8032_SHUNT_R001_MA     1000U

#define HLW8032_FRAME_LEN         24U
#define HLW8032_TIMEOUT_MS        1500U
#define HLW8032_POWER_TIMEOUT_MS  5000U
#define HLW8032_LOAD_STEP_MS      HLW8032_POWER_TIMEOUT_MS
#define HLW8032_LIGHT_POWER_TIMEOUT_MS 20000U
#define HLW8032_LIGHT_VA          10U

typedef struct {
  bool     valid;           /* At least one valid frame received recently */
  bool     cal_invalid;     /* State REG == 0xAA or param invalid bit0 */
  bool     v_overflow;      /* Voltage near 0 / overflow */
  bool     i_overflow;      /* Current near 0 / no load */
  bool     p_overflow;      /* Power near 0 / no load */
  bool     power_valid;     /* A power sample exists in this receive session */
  bool     power_pending;   /* A load step needs a new P update before reuse */

  uint32_t voltage_x100;    /* Vrms * 100  (e.g. 22045 -> 220.45 V) */
  uint32_t current_mA;      /* Irms in mA  (e.g. 221   -> 0.221 A)  */
  uint32_t power_x10;       /* Active P*10 (e.g. 489   -> 48.9 W)   */
  uint32_t apparent_x10;    /* Apparent S*10                        */
  uint16_t pf_x100;         /* Power factor * 100 (0..100)          */
  uint16_t pf_cnt;          /* Raw PF pulse counter                 */

  /* Raw registers from last valid frame */
  uint8_t  state_reg;
  uint8_t  check_reg;
  uint32_t v_param;
  uint32_t v_reg;
  uint32_t i_param;
  uint32_t i_reg;
  uint32_t p_param;
  uint32_t p_reg;
  uint8_t  data_upd_reg;
  uint8_t  last_frame[HLW8032_FRAME_LEN];

  /* Diagnostics */
  uint32_t last_rx_tick;    /* HAL_GetTick() of last valid frame */
  uint32_t frame_ok_cnt;    /* Valid frames parsed */
  uint32_t frame_err_cnt;   /* Checksum / sync mismatches */
  uint32_t uart_err_cnt;    /* UART PE/FE/NE/ORE errors */
  uint32_t rx_byte_cnt;     /* Total raw bytes received on USART1 */
  uint8_t  recent_raw[24];  /* Last 24 raw bytes for debugging even if unsynced */
  uint8_t  recent_raw_len;
  uint32_t last_power_tick; /* Only advanced by a usable active power update */
  uint32_t load_step_tick;  /* First load threshold crossing since the last P update */
} HLW8032_Data_t;

bool HLW8032_IsLightLoad(const HLW8032_Data_t *meter);
bool HLW8032_PowerFresh(const HLW8032_Data_t *meter, uint32_t now);
bool HLW8032_PowerPending(const HLW8032_Data_t *meter, uint32_t now);

/**
 * @brief Initialize HLW8032 interrupt-driven receiver on given UART (USART1)
 */
void HLW8032_Init(UART_HandleTypeDef *huart, uint32_t shunt_coeff_mA);

/**
 * @brief Change shunt resistor coefficient at runtime (500 for R002, 1000 for R001)
 */
void HLW8032_SetShuntCoeff(uint32_t shunt_coeff_mA);
uint32_t HLW8032_GetShuntCoeff(void);

/**
 * @brief Call periodically from main loop to parse buffered frames
 */
void HLW8032_Process(void);

/**
 * @brief Get snapshot of latest HLW8032 measurements & diagnostics
 */
void HLW8032_GetData(HLW8032_Data_t *out);

/**
 * @brief Reset statistics & ring buffer (e.g. after changing parity 8E1/8N1)
 */
void HLW8032_Reset(void);

/**
 * @brief Forward HAL UART callbacks from main.c
 */
void HLW8032_OnRxCplt(UART_HandleTypeDef *huart);
void HLW8032_OnError(UART_HandleTypeDef *huart);

#ifdef __cplusplus
}
#endif

#endif /* __HLW8032_H */
