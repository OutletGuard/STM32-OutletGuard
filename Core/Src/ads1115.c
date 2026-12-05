/**
 * @file    ads1115.c
 * @brief   ADS1115 16-bit I2C ADC driver for OutletGuard (触安 Gen-1 Lite V2.1.2)
 */

#include "ads1115.h"

#define ADS1115_CONV_TIMEOUT_MS     (150U)

void ADS1115_Init(ADS1115_Handle_t *dev, I2C_HandleTypeDef *hi2c, uint8_t addr_7bit)
{
    dev->hi2c           = hi2c;
    dev->addr_7bit      = addr_7bit;
    dev->i2c_timeout_ms = 50U;
}

HAL_StatusTypeDef ADS1115_IsReady(const ADS1115_Handle_t *dev)
{
    return HAL_I2C_IsDeviceReady(dev->hi2c,
                                 ADS1115_I2C_ADDR_7BIT_TO_8(dev->addr_7bit),
                                 3U,
                                 dev->i2c_timeout_ms);
}

HAL_StatusTypeDef ADS1115_ReadReg(const ADS1115_Handle_t *dev, uint8_t reg, uint16_t *out_val)
{
    uint8_t buf[2] = {0};
    HAL_StatusTypeDef st = HAL_I2C_Mem_Read(dev->hi2c,
                                            ADS1115_I2C_ADDR_7BIT_TO_8(dev->addr_7bit),
                                            reg,
                                            I2C_MEMADD_SIZE_8BIT,
                                            buf,
                                            2U,
                                            dev->i2c_timeout_ms);
    if (st != HAL_OK) {
        return st;
    }
    *out_val = (uint16_t)(((uint16_t)buf[0] << 8U) | (uint16_t)buf[1]);
    return HAL_OK;
}

HAL_StatusTypeDef ADS1115_WriteReg(const ADS1115_Handle_t *dev, uint8_t reg, uint16_t val)
{
    uint8_t buf[2];
    buf[0] = (uint8_t)((val >> 8U) & 0xFFU);
    buf[1] = (uint8_t)(val & 0xFFU);
    return HAL_I2C_Mem_Write(dev->hi2c,
                             ADS1115_I2C_ADDR_7BIT_TO_8(dev->addr_7bit),
                             reg,
                             I2C_MEMADD_SIZE_8BIT,
                             buf,
                             2U,
                             dev->i2c_timeout_ms);
}

HAL_StatusTypeDef ADS1115_SelfTestConfigReg(const ADS1115_Handle_t *dev,
                                            uint16_t *initial_cfg,
                                            uint16_t *readback_cfg)
{
    uint16_t orig = 0U;
    uint16_t rb   = 0U;

    HAL_StatusTypeDef st = ADS1115_ReadReg(dev, ADS1115_REG_CONFIG, &orig);
    if (st != HAL_OK) {
        return st;
    }
    if (initial_cfg != NULL) {
        *initial_cfg = orig;
    }

    /* Non-converting test pattern: MUX=AIN0-AIN1, PGA=+/-2.048V, MODE=single-shot, DR=475SPS, COMP_QUE=disable */
    const uint16_t test_cfg = (uint16_t)(ADS1115_MUX_DIFF_0_1 |
                                         ADS1115_PGA_2_048V |
                                         ADS1115_CFG_MODE_SINGLE |
                                         ADS1115_DR_475SPS |
                                         ADS1115_CFG_COMP_QUE_DIS);

    st = ADS1115_WriteReg(dev, ADS1115_REG_CONFIG, test_cfg);
    if (st != HAL_OK) {
        return st;
    }

    st = ADS1115_ReadReg(dev, ADS1115_REG_CONFIG, &rb);
    if (st != HAL_OK) {
        return st;
    }
    if (readback_cfg != NULL) {
        *readback_cfg = rb;
    }

    /* Mask out bit 15 (OS status flag), compare bits [14:0] */
    if ((rb & 0x7FFFU) != (test_cfg & 0x7FFFU)) {
        return HAL_ERROR;
    }
    return HAL_OK;
}

HAL_StatusTypeDef ADS1115_ReadSingleShot(const ADS1115_Handle_t *dev,
                                         ADS1115_Mux_t mux,
                                         ADS1115_Pga_t pga,
                                         ADS1115_DataRate_t dr,
                                         int16_t *out_raw,
                                         uint32_t *out_elapsed_ms)
{
    const uint16_t cfg = (uint16_t)(ADS1115_CFG_OS_SINGLE |
                                    (uint16_t)mux |
                                    (uint16_t)pga |
                                    ADS1115_CFG_MODE_SINGLE |
                                    (uint16_t)dr |
                                    ADS1115_CFG_COMP_QUE_DIS);

    uint32_t t_start = HAL_GetTick();
    HAL_StatusTypeDef st = ADS1115_WriteReg(dev, ADS1115_REG_CONFIG, cfg);
    if (st != HAL_OK) {
        return st;
    }

    /* Poll OS bit (bit 15) until conversion finishes (OS == 1) */
    uint16_t status_cfg = 0U;
    while (1) {
        st = ADS1115_ReadReg(dev, ADS1115_REG_CONFIG, &status_cfg);
        if (st != HAL_OK) {
            return st;
        }
        if ((status_cfg & ADS1115_CFG_OS_SINGLE) != 0U) {
            break;
        }
        if ((HAL_GetTick() - t_start) > ADS1115_CONV_TIMEOUT_MS) {
            return HAL_TIMEOUT;
        }
    }

    if (out_elapsed_ms != NULL) {
        *out_elapsed_ms = HAL_GetTick() - t_start;
    }

    uint16_t raw_u16 = 0U;
    st = ADS1115_ReadReg(dev, ADS1115_REG_CONVERSION, &raw_u16);
    if (st != HAL_OK) {
        return st;
    }
    *out_raw = (int16_t)raw_u16;
    return HAL_OK;
}

int32_t ADS1115_RawToMicrovolts(int16_t raw, ADS1115_Pga_t pga)
{
    int32_t r = (int32_t)raw;
    switch (pga) {
        case ADS1115_PGA_6_144V:
            return (r * 375) / 2;   /* 187.5 uV/LSB */
        case ADS1115_PGA_4_096V:
            return r * 125;         /* 125.0 uV/LSB */
        case ADS1115_PGA_2_048V:
            return (r * 125) / 2;   /* 62.5 uV/LSB */
        case ADS1115_PGA_1_024V:
            return (r * 125) / 4;   /* 31.25 uV/LSB */
        case ADS1115_PGA_0_512V:
            return (r * 125) / 8;   /* 15.625 uV/LSB */
        case ADS1115_PGA_0_256V:
            return (r * 125) / 16;  /* 7.8125 uV/LSB */
        default:
            return 0;
    }
}
