/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : OutletGuard V2.1.2 - ADS1115 ADC Verification Firmware
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "ads1115.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define LED_GPIO_PORT          GPIOC
#define LED_GPIO_PIN           GPIO_PIN_13
#define BUZZER_GPIO_PORT       GPIOB
#define BUZZER_GPIO_PIN        GPIO_PIN_0

/* V2.1.2 H/L passive bias expected window around 1.65 V (100k/100k on 3.3V) */
#define V212_BIAS_MIN_MV       (1350)
#define V212_BIAS_MAX_MV       (1950)
#define V212_HL_DIV_RATIO      (21)   /* (1 MOhm + 50 kOhm) / 50 kOhm */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
static ADS1115_Handle_t g_ads;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */
static void uart_printf(const char *fmt, ...);
static void i2c1_bus_recover(void);
static bool run_ads1115_selftest(void);
static void format_mv_signed(char *buf, size_t len, int32_t uv);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void uart_printf(const char *fmt, ...)
{
  char buf[256];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);

  if (n > 0) {
    uint16_t tx_len = (n < (int)sizeof(buf)) ? (uint16_t)n : (uint16_t)(sizeof(buf) - 1U);
    (void)HAL_UART_Transmit(&huart2, (uint8_t *)buf, tx_len, 100U);
  }
}

/**
 * @brief Release a stuck I2C1 bus (e.g., MCU reset mid-transaction) by clocking 9 SCL pulses.
 */
static void i2c1_bus_recover(void)
{
  GPIO_InitTypeDef gpio = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* Configure PA15 (SCL) and PB7 (SDA) as open-drain GPIO outputs */
  gpio.Mode  = GPIO_MODE_OUTPUT_OD;
  gpio.Pull  = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;

  gpio.Pin = GPIO_PIN_15;
  HAL_GPIO_Init(GPIOA, &gpio);

  gpio.Pin = GPIO_PIN_7;
  HAL_GPIO_Init(GPIOB, &gpio);

  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);
  HAL_Delay(1U);

  for (int i = 0; i < 9; ++i) {
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_RESET);
    HAL_Delay(1U);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_SET);
    HAL_Delay(1U);
  }

  /* Generate STOP condition: SDA low -> SCL high -> SDA high */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET);
  HAL_Delay(1U);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_SET);
  HAL_Delay(1U);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);
  HAL_Delay(1U);
}

/**
 * @brief Format microvolts as signed millivolts with 2 decimal digits (e.g., "+1650.25 mV").
 */
static void format_mv_signed(char *buf, size_t len, int32_t uv)
{
  char sign = '+';
  uint32_t abs_uv;
  if (uv < 0) {
    sign = '-';
    abs_uv = (uint32_t)(-uv);
  } else {
    abs_uv = (uint32_t)uv;
  }
  uint32_t mv_int  = abs_uv / 1000U;
  uint32_t mv_frac = (abs_uv % 1000U) / 10U; /* 0.01 mV resolution */
  (void)snprintf(buf, len, "%c%lu.%02lu mV", sign, (unsigned long)mv_int, (unsigned long)mv_frac);
}

static bool run_ads1115_selftest(void)
{
  uart_printf("\r\n============================================================\r\n");
  uart_printf("[OutletGuard V2.1.2] ADS1115 ADC Verification Firmware\r\n");
  uart_printf("MCU: STM32G431CBT6 | SYSCLK: %lu Hz\r\n", (unsigned long)HAL_RCC_GetSysClockFreq());
  uart_printf("I2C1: PA15(SCL) / PB7(SDA) 400kHz | USART2: PA2/PA3 115200\r\n");
  uart_printf("Target ADS1115 7-bit addr: 0x%02X (ADDR->GND)\r\n", ADS1115_I2C_ADDR_GND);
  uart_printf("============================================================\r\n");

  /* Step 1: Full I2C1 bus scan */
  uart_printf("[1/3] Scanning I2C1 bus (0x03..0x77)...\r\n");
  int found_count = 0;
  bool found_0x48 = false;
  for (uint8_t addr = 0x03U; addr <= 0x77U; ++addr) {
    if (HAL_I2C_IsDeviceReady(&hi2c1, ADS1115_I2C_ADDR_7BIT_TO_8(addr), 2U, 10U) == HAL_OK) {
      uart_printf("  -> Found I2C device at 0x%02X", addr);
      if (addr == ADS1115_I2C_ADDR_GND) {
        uart_printf("  <-- ADS1115 (ADDR=GND)");
        found_0x48 = true;
      } else if (addr >= 0x49U && addr <= 0x4BU) {
        uart_printf("  <-- Possible ADS1115 (check ADDR->GND wiring!)");
      }
      uart_printf("\r\n");
      found_count++;
    }
  }
  if (found_count == 0) {
    uart_printf("  [FAIL] No I2C device responded! Check 3V3, GND, PA15(SCL), PB7(SDA), pull-ups.\r\n");
    return false;
  }
  if (!found_0x48) {
    uart_printf("  [FAIL] Expected ADS1115 at 0x48 not found.\r\n");
    return false;
  }
  uart_printf("  [PASS] ADS1115 ACK at 0x48.\r\n");

  /* Step 2: Config register write / readback test */
  uart_printf("[2/3] Testing ADS1115 Config register (0x01) write/readback...\r\n");
  uint16_t init_cfg = 0U, rb_cfg = 0U;
  HAL_StatusTypeDef st = ADS1115_SelfTestConfigReg(&g_ads, &init_cfg, &rb_cfg);
  if (st != HAL_OK) {
    uart_printf("  [FAIL] Config reg test failed (st=%d, init=0x%04X, rb=0x%04X).\r\n",
                (int)st, init_cfg, rb_cfg);
    return false;
  }
  uart_printf("  [PASS] init_cfg=0x%04X, readback=0x%04X (bits[14:0] matched).\r\n", init_cfg, rb_cfg);

  /* Step 3: Single-shot conversion timing & OS flag transition test */
  uart_printf("[3/3] Testing single-shot conversion (475 SPS, OS polling)...\r\n");
  int16_t raw = 0;
  uint32_t elapsed_ms = 0U;
  st = ADS1115_ReadSingleShot(&g_ads,
                              ADS1115_MUX_SE_0,
                              ADS1115_PGA_4_096V,
                              ADS1115_DR_475SPS,
                              &raw,
                              &elapsed_ms);
  if (st != HAL_OK) {
    uart_printf("  [FAIL] Conversion failed (st=%d).\r\n", (int)st);
    return false;
  }
  char vbuf[24];
  format_mv_signed(vbuf, sizeof(vbuf), ADS1115_RawToMicrovolts(raw, ADS1115_PGA_4_096V));
  uart_printf("  [PASS] Conversion completed in %lu ms (AIN0 raw=%d, %s).\r\n",
              (unsigned long)elapsed_ms, (int)raw, vbuf);
  uart_printf("------------------------------------------------------------\r\n");
  uart_printf("ALL ADS1115 SELF-TESTS PASSED! Starting live 1 Hz readout...\r\n");
  uart_printf("------------------------------------------------------------\r\n");
  return true;
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  i2c1_bus_recover();
  MX_I2C1_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  ADS1115_Init(&g_ads, &hi2c1, ADS1115_I2C_ADDR_GND);
  HAL_Delay(50U);

  bool adc_ok = run_ads1115_selftest();
  uint32_t sample_idx = 0U;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    if (!adc_ok) {
      /* Fast blink PC13 LED on error and retry every 2 seconds */
      for (int i = 0; i < 6; ++i) {
        HAL_GPIO_TogglePin(LED_GPIO_PORT, LED_GPIO_PIN);
        HAL_Delay(150U);
      }
      HAL_I2C_DeInit(&hi2c1);
      i2c1_bus_recover();
      MX_I2C1_Init();
      adc_ok = run_ads1115_selftest();
      continue;
    }

    /* Read all 4 single-ended channels at +/-4.096 V (covers 0..3.3 V rail) */
    const ADS1115_Mux_t se_mux[4] = {
      ADS1115_MUX_SE_0, ADS1115_MUX_SE_1, ADS1115_MUX_SE_2, ADS1115_MUX_SE_3
    };
    int16_t se_raw[4] = {0};
    int32_t se_uv[4]  = {0};
    bool ok = true;

    for (int ch = 0; ch < 4; ++ch) {
      if (ADS1115_ReadSingleShot(&g_ads, se_mux[ch], ADS1115_PGA_4_096V,
                                 ADS1115_DR_475SPS, &se_raw[ch], NULL) != HAL_OK) {
        ok = false;
        break;
      }
      se_uv[ch] = ADS1115_RawToMicrovolts(se_raw[ch], ADS1115_PGA_4_096V);
    }

    /* Read V2.1.2 differential channels:
     *   AIN0-AIN1 (RL voltage via 1/21 divider): FSR = +/-2.048 V
     *   AIN2-AIN3 (5 mOhm shunt):                FSR = +/-0.256 V
     */
    int16_t diff01_raw = 0, diff23_raw = 0;
    if (ok) {
      if (ADS1115_ReadSingleShot(&g_ads, ADS1115_MUX_DIFF_0_1, ADS1115_PGA_2_048V,
                                 ADS1115_DR_475SPS, &diff01_raw, NULL) != HAL_OK) {
        ok = false;
      }
    }
    if (ok) {
      if (ADS1115_ReadSingleShot(&g_ads, ADS1115_MUX_DIFF_2_3, ADS1115_PGA_0_256V,
                                 ADS1115_DR_475SPS, &diff23_raw, NULL) != HAL_OK) {
        ok = false;
      }
    }

    if (!ok) {
      uart_printf("[ERROR] ADS1115 I2C read failed at t=%lu ms! Re-running self-test...\r\n",
                  (unsigned long)HAL_GetTick());
      adc_ok = false;
      continue;
    }

    int32_t diff01_uv = ADS1115_RawToMicrovolts(diff01_raw, ADS1115_PGA_2_048V);
    int32_t diff23_uv = ADS1115_RawToMicrovolts(diff23_raw, ADS1115_PGA_0_256V);
    int32_t est_vrl_mv = (diff01_uv * V212_HL_DIV_RATIO) / 1000; /* Instantaneous RL voltage (mV) */
    int32_t est_i_ma   = diff23_uv / 5;                          /* Instantaneous current: uV / 5 mOhm = mA */

    int32_t ain0_mv = se_uv[0] / 1000;
    int32_t ain1_mv = se_uv[1] / 1000;
    int32_t ain2_mv = se_uv[2] / 1000;
    int32_t ain3_mv = se_uv[3] / 1000;

    const char *hl_bias_tag = (ain0_mv >= V212_BIAS_MIN_MV && ain0_mv <= V212_BIAS_MAX_MV &&
                               ain1_mv >= V212_BIAS_MIN_MV && ain1_mv <= V212_BIAS_MAX_MV)
                              ? "BIAS_OK" : "CHECK_BIAS";
    const char *k_gnd_tag   = (ain2_mv > -100 && ain2_mv < 100 && ain3_mv > -100 && ain3_mv < 100)
                              ? "SHUNT_GND_OK" : "SHUNT_OPEN_OR_OFFSET";

    char s_d01[24], s_d23[24];
    format_mv_signed(s_d01, sizeof(s_d01), diff01_uv);
    format_mv_signed(s_d23, sizeof(s_d23), diff23_uv);

    sample_idx++;
    uart_printf("#%04lu t=%lums | SE(mV): A0=%ld A1=%ld [%s] A2=%ld A3=%ld [%s]\r\n",
                (unsigned long)sample_idx,
                (unsigned long)HAL_GetTick(),
                (long)ain0_mv, (long)ain1_mv, hl_bias_tag,
                (long)ain2_mv, (long)ain3_mv, k_gnd_tag);
    uart_printf("               | DIFF: (A0-A1)=%d (%s, RL~%ldmV) | (A2-A3)=%d (%s, I~%ldmA)\r\n",
                (int)diff01_raw, s_d01, (long)est_vrl_mv,
                (int)diff23_raw, s_d23, (long)est_i_ma);

    HAL_GPIO_TogglePin(LED_GPIO_PORT, LED_GPIO_PIN);
    HAL_Delay(1000U);
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{
  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  /* RM0440 16 MHz PCLK1 -> 400 kHz Fast-mode timing preset */
  hi2c1.Init.Timing = 0x10320309U;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */
}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart2, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart2, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* Configure GPIO pin Output Level:
   *   PC13 HIGH = LED off (DevEBox active-low)
   *   PB0  HIGH = V2.1.2 active-low buzzer off
   */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);

  /* Configure GPIO pin : PC13 (Status LED) */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /* Configure GPIO pin : PB0 (Buzzer module I/O, active-low) */
  GPIO_InitStruct.Pin = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
