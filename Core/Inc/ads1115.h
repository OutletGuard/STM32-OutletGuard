/**
 * @file    ads1115.h
 * @brief   ADS1115 16-bit I2C ADC driver for OutletGuard (触安 Gen-1 Lite V2.1.2)
 */

#ifndef ADS1115_H
#define ADS1115_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32g4xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

/* Default 7-bit I2C address when ADDR pin is connected to GND */
#define ADS1115_I2C_ADDR_GND        (0x48U)
#define ADS1115_I2C_ADDR_7BIT_TO_8(a) ((uint16_t)((a) << 1U))

/* Register pointers */
#define ADS1115_REG_CONVERSION      (0x00U)
#define ADS1115_REG_CONFIG          (0x01U)
#define ADS1115_REG_LO_THRESH       (0x02U)
#define ADS1115_REG_HI_THRESH       (0x03U)

/* Config register bitmasks */
#define ADS1115_CFG_OS_SINGLE       (0x8000U) /* Write: start single conversion; Read: 1 = ready */
#define ADS1115_CFG_MODE_CONT       (0x0000U)
#define ADS1115_CFG_MODE_SINGLE     (0x0100U)
#define ADS1115_CFG_COMP_QUE_DIS    (0x0003U) /* Disable comparator */

typedef enum {
    ADS1115_MUX_DIFF_0_1 = 0x0000U, /* AIN0 - AIN1 (V2.1.2: RL voltage H - L) */
    ADS1115_MUX_DIFF_0_3 = 0x1000U, /* AIN0 - AIN3 */
    ADS1115_MUX_DIFF_1_3 = 0x2000U, /* AIN1 - AIN3 */
    ADS1115_MUX_DIFF_2_3 = 0x3000U, /* AIN2 - AIN3 (V2.1.2: 5 mOhm shunt K1 - K2) */
    ADS1115_MUX_SE_0     = 0x4000U, /* AIN0 - GND */
    ADS1115_MUX_SE_1     = 0x5000U, /* AIN1 - GND */
    ADS1115_MUX_SE_2     = 0x6000U, /* AIN2 - GND */
    ADS1115_MUX_SE_3     = 0x7000U  /* AIN3 - GND */
} ADS1115_Mux_t;

typedef enum {
    ADS1115_PGA_6_144V = 0x0000U, /* +/-6.144 V (187.5 uV/LSB) */
    ADS1115_PGA_4_096V = 0x0200U, /* +/-4.096 V (125.0 uV/LSB) */
    ADS1115_PGA_2_048V = 0x0400U, /* +/-2.048 V (62.5  uV/LSB) */
    ADS1115_PGA_1_024V = 0x0600U, /* +/-1.024 V (31.25 uV/LSB) */
    ADS1115_PGA_0_512V = 0x0800U, /* +/-0.512 V (15.625 uV/LSB) */
    ADS1115_PGA_0_256V = 0x0A00U  /* +/-0.256 V (7.8125 uV/LSB) */
} ADS1115_Pga_t;

typedef enum {
    ADS1115_DR_8SPS   = 0x0000U,
    ADS1115_DR_16SPS  = 0x0020U,
    ADS1115_DR_32SPS  = 0x0040U,
    ADS1115_DR_64SPS  = 0x0060U,
    ADS1115_DR_128SPS = 0x0080U,
    ADS1115_DR_250SPS = 0x00A0U,
    ADS1115_DR_475SPS = 0x00C0U,
    ADS1115_DR_860SPS = 0x00E0U
} ADS1115_DataRate_t;

typedef struct {
    I2C_HandleTypeDef *hi2c;
    uint8_t            addr_7bit;
    uint32_t           i2c_timeout_ms;
} ADS1115_Handle_t;

void              ADS1115_Init(ADS1115_Handle_t *dev, I2C_HandleTypeDef *hi2c, uint8_t addr_7bit);
HAL_StatusTypeDef ADS1115_IsReady(const ADS1115_Handle_t *dev);
HAL_StatusTypeDef ADS1115_ReadReg(const ADS1115_Handle_t *dev, uint8_t reg, uint16_t *out_val);
HAL_StatusTypeDef ADS1115_WriteReg(const ADS1115_Handle_t *dev, uint8_t reg, uint16_t val);

/**
 * @brief Verify I2C register write/readback against Config register (0x01).
 */
HAL_StatusTypeDef ADS1115_SelfTestConfigReg(const ADS1115_Handle_t *dev,
                                            uint16_t *initial_cfg,
                                            uint16_t *readback_cfg);

/**
 * @brief Trigger one single-shot conversion, wait for OS=1, and read raw signed 16-bit code.
 */
HAL_StatusTypeDef ADS1115_ReadSingleShot(const ADS1115_Handle_t *dev,
                                         ADS1115_Mux_t mux,
                                         ADS1115_Pga_t pga,
                                         ADS1115_DataRate_t dr,
                                         int16_t *out_raw,
                                         uint32_t *out_elapsed_ms);

/**
 * @brief Convert raw 16-bit signed code to microvolts (uV) using exact integer arithmetic.
 */
int32_t ADS1115_RawToMicrovolts(int16_t raw, ADS1115_Pga_t pga);

#ifdef __cplusplus
}
#endif

#endif /* ADS1115_H */
