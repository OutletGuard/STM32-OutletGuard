/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
#include "hlw8032.h"
#include "nta8a01.h"
#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* ---- Hardware Pin Mapping (OutletGuard V3.0) ---- */
#define BUZZER_PORT           GPIOB
#define BUZZER_PIN            GPIO_PIN_0
/* Blue MH-FMD 3.3V buzzer: Active-LOW (RESET=ON, SET=OFF, VCC MUST be 3.3V) */
#define BUZZER_ON_STATE       GPIO_PIN_RESET
#define BUZZER_OFF_STATE      GPIO_PIN_SET

#define RELAY_K1_PORT         GPIOB
#define RELAY_K1_PIN          GPIO_PIN_1
#define RELAY_K2_PORT         GPIOB
#define RELAY_K2_PIN          GPIO_PIN_2
/* Default Active-HIGH relays (swap if your relay module is Active-LOW) */
#define RELAY_ON_STATE        GPIO_PIN_SET
#define RELAY_OFF_STATE       GPIO_PIN_RESET

#define LED_G_PORT            GPIOB
#define LED_G_PIN             GPIO_PIN_3
#define LED_Y_PORT            GPIOB
#define LED_Y_PIN             GPIO_PIN_4
#define LED_R_PORT            GPIOB
#define LED_R_PIN             GPIO_PIN_5
#define LED_ON_STATE          GPIO_PIN_SET
#define LED_OFF_STATE         GPIO_PIN_RESET

/* DevEBox on-board LED (PC13, Active-LOW) & Key K1 (PA0, Active-LOW) */
#define BOARD_LED_PORT        GPIOC
#define BOARD_LED_PIN         GPIO_PIN_13
#define BOARD_KEY_PORT        GPIOA
#define BOARD_KEY_PIN         GPIO_PIN_0

/* Auto temperature LED thresholds (unit: 0.1 C) */
#define TEMP_WARN_X10         450   /* >= 45.0 C -> Yellow */
#define TEMP_ALARM_X10        600   /* >= 60.0 C -> Red blink */
#define TEMP_POLL_MS          1000U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
UART_HandleTypeDef huart3;

/* USER CODE BEGIN PV */
static bool g_k1_on = false;
static bool g_k2_on = false;
static bool g_beep_on = false;
static bool g_led_g = false;
static bool g_led_y = false;
static bool g_led_r = false;
static bool g_manual_led_mode = false;
static bool g_hlw_use_8e1 = true;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART3_UART_Init(void);
/* USER CODE BEGIN PFP */
static void UART2_Printf(const char *fmt, ...);
static void Set_Buzzer(bool on);
static void Buzzer_Beep(uint32_t ms);
static void Set_RelayK1(bool on);
static void Set_RelayK2(bool on);
static void Set_LEDs(bool g, bool y, bool r);
static void Print_Hex(const uint8_t *buf, uint8_t len);
static void Print_HLW_Summary(const HLW8032_Data_t *h);
static void Print_HLW_Dump(const HLW8032_Data_t *h);
static void Toggle_HLW_Parity(void);
static void Print_TempReading(const NTA8A01_Reading_t *rd, bool verbose_hex);
static void Print_Help(void);
static void Run_SelfTest(void);
static void Handle_SerialCommand(uint8_t ch);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void UART2_Printf(const char *fmt, ...)
{
  char buf[256];
  va_list args;
  va_start(args, fmt);
  int n = vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);

  if (n > 0)
  {
    uint16_t len = (n < (int)sizeof(buf)) ? (uint16_t)n : (uint16_t)(sizeof(buf) - 1U);
    HAL_UART_Transmit(&huart2, (uint8_t *)buf, len, 100U);
  }
}

static void Set_Buzzer(bool on)
{
  g_beep_on = on;
  HAL_GPIO_WritePin(BUZZER_PORT, BUZZER_PIN, on ? BUZZER_ON_STATE : BUZZER_OFF_STATE);
}

static void Buzzer_Beep(uint32_t ms)
{
  Set_Buzzer(true);
  HAL_Delay(ms);
  Set_Buzzer(false);
}

static void Set_RelayK1(bool on)
{
  g_k1_on = on;
  HAL_GPIO_WritePin(RELAY_K1_PORT, RELAY_K1_PIN, on ? RELAY_ON_STATE : RELAY_OFF_STATE);
}

static void Set_RelayK2(bool on)
{
  g_k2_on = on;
  HAL_GPIO_WritePin(RELAY_K2_PORT, RELAY_K2_PIN, on ? RELAY_ON_STATE : RELAY_OFF_STATE);
}

static void Set_LEDs(bool g, bool y, bool r)
{
  g_led_g = g;
  g_led_y = y;
  g_led_r = r;
  HAL_GPIO_WritePin(LED_G_PORT, LED_G_PIN, g ? LED_ON_STATE : LED_OFF_STATE);
  HAL_GPIO_WritePin(LED_Y_PORT, LED_Y_PIN, y ? LED_ON_STATE : LED_OFF_STATE);
  HAL_GPIO_WritePin(LED_R_PORT, LED_R_PIN, r ? LED_ON_STATE : LED_OFF_STATE);
}

static void Print_Hex(const uint8_t *buf, uint8_t len)
{
  if (len == 0U)
  {
    UART2_Printf("(none)");
    return;
  }
  for (uint8_t i = 0; i < len; i++)
  {
    UART2_Printf("%02X%s", buf[i], (i + 1U < len) ? " " : "");
  }
}

static void Print_HLW_Summary(const HLW8032_Data_t *h)
{
  if (!h->valid)
  {
    UART2_Printf("HLW=NO_DATA(rx=%lu uerr=%lu ferr=%lu %s)",
                 (unsigned long)h->rx_byte_cnt,
                 (unsigned long)h->uart_err_cnt,
                 (unsigned long)h->frame_err_cnt,
                 g_hlw_use_8e1 ? "8E1" : "8N1");
    return;
  }

  if (h->cal_invalid)
  {
    UART2_Printf("HLW=CAL_ERR(st=0x%02X)", h->state_reg);
    return;
  }

  UART2_Printf("V=%lu.%02luV I=%lu.%03luA P=%lu.%01luW PF=%u.%02u (ok=%lu err=%lu)",
               (unsigned long)(h->voltage_x100 / 100U),
               (unsigned long)(h->voltage_x100 % 100U),
               (unsigned long)(h->current_mA / 1000U),
               (unsigned long)(h->current_mA % 1000U),
               (unsigned long)(h->power_x10 / 10U),
               (unsigned long)(h->power_x10 % 10U),
               (unsigned int)(h->pf_x100 / 100U),
               (unsigned int)(h->pf_x100 % 100U),
               (unsigned long)h->frame_ok_cnt,
               (unsigned long)(h->frame_err_cnt + h->uart_err_cnt));
}

static void Print_HLW_Dump(const HLW8032_Data_t *h)
{
  UART2_Printf("\r\n--- [HLW8032 DUMP | %s | Shunt=%s] ---\r\n",
               g_hlw_use_8e1 ? "4800 8E1" : "4800 8N1",
               (HLW8032_GetShuntCoeff() == HLW8032_SHUNT_R002_MA) ? "R002(2mR,0.5)" : "R001(1mR,1.0)");
  UART2_Printf("  Stats: rx_bytes=%lu ok=%lu frame_err=%lu uart_err=%lu\r\n",
               (unsigned long)h->rx_byte_cnt,
               (unsigned long)h->frame_ok_cnt,
               (unsigned long)h->frame_err_cnt,
               (unsigned long)h->uart_err_cnt);
  UART2_Printf("  RecentRaw(%u): ", h->recent_raw_len);
  Print_Hex(h->recent_raw, h->recent_raw_len);
  UART2_Printf("\r\n");

  if (h->frame_ok_cnt > 0U)
  {
    UART2_Printf("  LastFrame(24): ");
    Print_Hex(h->last_frame, HLW8032_FRAME_LEN);
    UART2_Printf("\r\n");
    UART2_Printf("  State=0x%02X Check=0x%02X DataUpd=0x%02X PF_cnt=%u\r\n",
                 h->state_reg, h->check_reg, h->data_upd_reg, (unsigned int)h->pf_cnt);
    UART2_Printf("  V_param=%lu V_reg=%lu | I_param=%lu I_reg=%lu | P_param=%lu P_reg=%lu\r\n",
                 (unsigned long)h->v_param, (unsigned long)h->v_reg,
                 (unsigned long)h->i_param, (unsigned long)h->i_reg,
                 (unsigned long)h->p_param, (unsigned long)h->p_reg);
    UART2_Printf("  Parsed: ");
    Print_HLW_Summary(h);
    UART2_Printf("\r\n");
  }
  else
  {
    UART2_Printf("  [HINT] If rx_bytes==0: check HLW8032 5V/GND and TX->PA10.\r\n");
    UART2_Printf("  [HINT] If rx_bytes>0 but ok==0: send 'p' to toggle 8E1 <-> 8N1.\r\n");
  }
  UART2_Printf("----------------------------------------------\r\n");
}

static void Toggle_HLW_Parity(void)
{
  g_hlw_use_8e1 = !g_hlw_use_8e1;

  (void)HAL_UART_AbortReceive_IT(&huart1);
  (void)HAL_UART_DeInit(&huart1);

  huart1.Init.BaudRate = 4800;
  if (g_hlw_use_8e1)
  {
    huart1.Init.WordLength = UART_WORDLENGTH_9B;
    huart1.Init.Parity     = UART_PARITY_EVEN;
  }
  else
  {
    huart1.Init.WordLength = UART_WORDLENGTH_8B;
    huart1.Init.Parity     = UART_PARITY_NONE;
  }
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Mode     = UART_MODE_TX_RX;

  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    UART2_Printf("[ERR] USART1 re-init failed!\r\n");
  }
  HLW8032_Reset();
  UART2_Printf("[CMD] USART1 (HLW8032) switched to 4800 %s\r\n", g_hlw_use_8e1 ? "8E1" : "8N1");
}

static void Print_TempReading(const NTA8A01_Reading_t *rd, bool verbose_hex)
{
  if (verbose_hex)
  {
    UART2_Printf("  [NTA8A01] TX(8): ");
    Print_Hex(rd->tx_buf, 8U);
    UART2_Printf("\r\n  [NTA8A01] RX(%u): ", rd->rx_len);
    Print_Hex(rd->rx_buf, rd->rx_len);
    UART2_Printf("\r\n");
  }

  if (rd->status == NTA8A01_OK)
  {
    int16_t t = rd->temp_x10;
    const char *sign = (t < 0) ? "-" : "";
    int16_t abs_t = (t < 0) ? (int16_t)(-t) : t;
    UART2_Printf("T=%s%d.%d C (raw=0x%04X)", sign, abs_t / 10, abs_t % 10, rd->raw_reg);
  }
  else
  {
    UART2_Printf("T=ERR[%s]", NTA8A01_StatusStr(rd->status));
  }
}

static void Print_Help(void)
{
  UART2_Printf("\r\n====================================================\r\n");
  UART2_Printf("  OutletGuard V3.0 Meter & Hardware Test Firmware\r\n");
  UART2_Printf("  USART1: PA10<-HLW8032 TX (4800 %s, %s)\r\n",
               g_hlw_use_8e1 ? "8E1" : "8N1",
               (HLW8032_GetShuntCoeff() == HLW8032_SHUNT_R002_MA) ? "R002=2mR" : "R001=1mR");
  UART2_Printf("  USART3: PB10/PB11 (NTA8A01 9600 8N1)\r\n");
  UART2_Printf("  GPIO:   PB0=BEEP(Lo) PB1=K1 PB2=K2 PB3/4/5=G/Y/R\r\n");
  UART2_Printf("  NOTE:   K1 & K2 stay OFF on boot for 220V safety!\r\n");
  UART2_Printf("----------------------------------------------------\r\n");
  UART2_Printf("  Commands (single char, no Enter needed):\r\n");
  UART2_Printf("    d : Dump HLW8032 raw 24B HEX & register values\r\n");
  UART2_Printf("    p : Toggle HLW8032 UART parity (8E1 <-> 8N1)\r\n");
  UART2_Printf("    s : Toggle shunt coeff (R002 2mR <-> R001 1mR)\r\n");
  UART2_Printf("    t : Read NTA8A01 once with raw HEX dump\r\n");
  UART2_Printf("    1 : Toggle Relay K1 (PB1, probe branch)\r\n");
  UART2_Printf("    2 : Toggle Relay K2 (PB2, load socket)\r\n");
  UART2_Printf("    0 : ALL OFF (K1/K2/Beep OFF, LED auto mode)\r\n");
  UART2_Printf("    b / m : Buzzer short beep / toggle ON-OFF\r\n");
  UART2_Printf("    g / y / r : Toggle Green / Yellow / Red LED\r\n");
  UART2_Printf("    a : Run full self-test (caution: pulses K1 & K2!)\r\n");
  UART2_Printf("    h : Show this help\r\n");
  UART2_Printf("====================================================\r\n");
}

static void Run_SelfTest(void)
{
  UART2_Printf("\r\n>>> [SELF-TEST START] <<<\r\n");

  /* Safe initial state */
  Set_RelayK1(false);
  Set_RelayK2(false);
  Set_Buzzer(false);
  Set_LEDs(false, false, false);

  /* 1. Tri-color LED test */
  UART2_Printf("1) LED test: GREEN (PB3)...\r\n");
  Set_LEDs(true, false, false);
  HAL_Delay(400U);

  UART2_Printf("   LED test: YELLOW (PB4)...\r\n");
  Set_LEDs(false, true, false);
  HAL_Delay(400U);

  UART2_Printf("   LED test: RED (PB5)...\r\n");
  Set_LEDs(false, false, true);
  HAL_Delay(400U);

  UART2_Printf("   LED test: ALL ON...\r\n");
  Set_LEDs(true, true, true);
  HAL_Delay(400U);
  Set_LEDs(false, false, false);

  /* 2. Buzzer test */
  UART2_Printf("2) Buzzer test (PB0 Active-LOW): 2 short beeps...\r\n");
  Buzzer_Beep(120U);
  HAL_Delay(120U);
  Buzzer_Beep(120U);
  HAL_Delay(250U);

  /* 3. Relay K1 & K2 test */
  UART2_Printf("3) Relay K1 (PB1) ON for 500 ms...\r\n");
  Set_RelayK1(true);
  HAL_Delay(500U);
  Set_RelayK1(false);
  UART2_Printf("   Relay K1 OFF.\r\n");
  HAL_Delay(350U);

  UART2_Printf("4) Relay K2 (PB2) ON for 500 ms...\r\n");
  Set_RelayK2(true);
  HAL_Delay(500U);
  Set_RelayK2(false);
  UART2_Printf("   Relay K2 OFF.\r\n");
  HAL_Delay(200U);

  /* 4. NTA8A01 Temperature sensor test */
  UART2_Printf("5) NTA8A01 Modbus RTU test (USART3 9600 8N1)...\r\n");
  NTA8A01_Reading_t rd;
  NTA8A01_ReadTemp(&huart3, NTA8A01_DEFAULT_ADDR, 250U, &rd);
  UART2_Printf("   Result: ");
  Print_TempReading(&rd, true);
  UART2_Printf("\r\n");

  if (rd.status == NTA8A01_ERR_TIMEOUT)
  {
    UART2_Printf("   [HINT] No reply: check 5V/GND and TX/RX crossover:\r\n");
    UART2_Printf("          NTA8A01 A+T(TXD) -> PB11(RX), B-R(RXD) <- PB10(TX)\r\n");
  }
  else if (rd.status == NTA8A01_ERR_PROBE_OPEN)
  {
    UART2_Printf("   [HINT] Module replied OK, but NTC probe is unplugged/open (0xF555)!\r\n");
  }

  g_manual_led_mode = false;
  UART2_Printf(">>> [SELF-TEST DONE] <<<\r\n\r\n");
}

static void Handle_SerialCommand(uint8_t ch)
{
  if ((ch == '\r') || (ch == '\n') || (ch == ' '))
  {
    return;
  }

  /* Lowercase fold */
  if ((ch >= 'A') && (ch <= 'Z'))
  {
    ch = (uint8_t)(ch - 'A' + 'a');
  }

  switch (ch)
  {
    case 'a':
      Run_SelfTest();
      break;

    case '1':
      Set_RelayK1(!g_k1_on);
      UART2_Printf("[CMD] Relay K1 (PB1) -> %s\r\n", g_k1_on ? "ON" : "OFF");
      break;

    case '2':
      Set_RelayK2(!g_k2_on);
      UART2_Printf("[CMD] Relay K2 (PB2) -> %s\r\n", g_k2_on ? "ON" : "OFF");
      break;

    case '0':
      Set_RelayK1(false);
      Set_RelayK2(false);
      Set_Buzzer(false);
      g_manual_led_mode = false;
      Set_LEDs(false, false, false);
      UART2_Printf("[CMD] ALL OFF, LED restored to AUTO mode.\r\n");
      break;

    case 'b':
      UART2_Printf("[CMD] Buzzer beep 150 ms\r\n");
      Buzzer_Beep(150U);
      break;

    case 'm':
      Set_Buzzer(!g_beep_on);
      UART2_Printf("[CMD] Buzzer (PB0) -> %s\r\n", g_beep_on ? "ON" : "OFF");
      break;

    case 'g':
      g_manual_led_mode = true;
      Set_LEDs(!g_led_g, g_led_y, g_led_r);
      UART2_Printf("[CMD] Manual LED -> G:%d Y:%d R:%d\r\n", g_led_g, g_led_y, g_led_r);
      break;

    case 'y':
      g_manual_led_mode = true;
      Set_LEDs(g_led_g, !g_led_y, g_led_r);
      UART2_Printf("[CMD] Manual LED -> G:%d Y:%d R:%d\r\n", g_led_g, g_led_y, g_led_r);
      break;

    case 'r':
      g_manual_led_mode = true;
      Set_LEDs(g_led_g, g_led_y, !g_led_r);
      UART2_Printf("[CMD] Manual LED -> G:%d Y:%d R:%d\r\n", g_led_g, g_led_y, g_led_r);
      break;

    case 'd':
    {
      HLW8032_Data_t h;
      HLW8032_GetData(&h);
      Print_HLW_Dump(&h);
      break;
    }

    case 'p':
      Toggle_HLW_Parity();
      break;

    case 's':
    {
      uint32_t next = (HLW8032_GetShuntCoeff() == HLW8032_SHUNT_R002_MA)
                        ? HLW8032_SHUNT_R001_MA
                        : HLW8032_SHUNT_R002_MA;
      HLW8032_SetShuntCoeff(next);
      UART2_Printf("[CMD] Shunt coeff -> %s\r\n",
                   (next == HLW8032_SHUNT_R002_MA) ? "R002 (2mR, coeff=0.5)" : "R001 (1mR, coeff=1.0)");
      break;
    }

    case 't':
    {
      NTA8A01_Reading_t rd;
      NTA8A01_ReadTemp(&huart3, NTA8A01_DEFAULT_ADDR, 250U, &rd);
      UART2_Printf("[CMD] ");
      Print_TempReading(&rd, true);
      UART2_Printf("\r\n");
      break;
    }

    case 'h':
    case '?':
      Print_Help();
      break;

    default:
      UART2_Printf("[CMD] Unknown '%c' (send 'h' for help)\r\n", ch);
      break;
  }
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
  MX_USART2_UART_Init();
  MX_USART1_UART_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */
  /* Turn off on-board PC13 LED (Active-LOW) initially */
  HAL_GPIO_WritePin(BOARD_LED_PORT, BOARD_LED_PIN, GPIO_PIN_SET);
  /* Ensure safe default outputs (K1 & K2 OFF on boot!) */
  Set_RelayK1(false);
  Set_RelayK2(false);
  Set_Buzzer(false);
  Set_LEDs(false, false, false);

  /* Start interrupt-driven HLW8032 capture on USART1 (default R002 = 2 mOhm) */
  HLW8032_Init(&huart1, HLW8032_SHUNT_R002_MA);

  HAL_Delay(150U);
  Print_Help();

  uint32_t last_poll_tick = HAL_GetTick();
  uint32_t poll_cnt = 0U;
  bool red_blink = false;
  bool key_latched = false;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* 0. Parse incoming HLW8032 frames from ring buffer */
    HLW8032_Process();

    /* 1. Non-blocking USART2 command check */
    if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_ORE) != RESET)
    {
      __HAL_UART_CLEAR_OREFLAG(&huart2);
    }
    if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_RXNE) != RESET)
    {
      uint8_t cmd = (uint8_t)(huart2.Instance->RDR & 0xFFU);
      Handle_SerialCommand(cmd);
    }

    /* 2. On-board Key K1 (PA0, Active-LOW) dumps HLW8032 frame safely (no relay pulse) */
    if (HAL_GPIO_ReadPin(BOARD_KEY_PORT, BOARD_KEY_PIN) == GPIO_PIN_RESET)
    {
      if (!key_latched)
      {
        HAL_Delay(30U);
        if (HAL_GPIO_ReadPin(BOARD_KEY_PORT, BOARD_KEY_PIN) == GPIO_PIN_RESET)
        {
          key_latched = true;
          HLW8032_Data_t h;
          HLW8032_GetData(&h);
          UART2_Printf("[KEY] PA0 pressed -> HLW8032 dump:\r\n");
          Print_HLW_Dump(&h);
        }
      }
    }
    else
    {
      key_latched = false;
    }

    /* 3. Periodic 1 Hz status printout (HLW8032 + NTA8A01) & heartbeat */
    uint32_t now = HAL_GetTick();
    if ((now - last_poll_tick) >= TEMP_POLL_MS)
    {
      last_poll_tick = now;
      poll_cnt++;

      HAL_GPIO_TogglePin(BOARD_LED_PORT, BOARD_LED_PIN);

      HLW8032_Data_t hlw;
      HLW8032_GetData(&hlw);

      NTA8A01_Reading_t rd;
      NTA8A01_ReadTemp(&huart3, NTA8A01_DEFAULT_ADDR, 150U, &rd);

      if (!g_manual_led_mode)
      {
        if ((rd.status == NTA8A01_OK) && (rd.temp_x10 >= TEMP_ALARM_X10))
        {
          red_blink = !red_blink;
          Set_LEDs(false, false, red_blink);
        }
        else if (!hlw.valid || hlw.cal_invalid)
        {
          red_blink = !red_blink;
          Set_LEDs(false, false, red_blink);
        }
        else if ((rd.status == NTA8A01_OK) && (rd.temp_x10 >= TEMP_WARN_X10))
        {
          Set_LEDs(false, true, false);
        }
        else
        {
          /* HLW8032 OK: Green steady (even if NTA8A01 not attached during meter test) */
          Set_LEDs(true, false, false);
        }
      }

      UART2_Printf("[%4lus] ", (unsigned long)poll_cnt);
      Print_HLW_Summary(&hlw);
      UART2_Printf(" | ");
      Print_TempReading(&rd, false);
      UART2_Printf(" | K1=%s K2=%s\r\n",
                   g_k1_on ? "ON" : "OFF",
                   g_k2_on ? "ON" : "OFF");
    }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 4800;
  huart1.Init.WordLength = UART_WORDLENGTH_9B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_EVEN;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart1, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart1, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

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
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 9600;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  huart3.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart3.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart3, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart3, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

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

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_3|GPIO_PIN_4
                          |GPIO_PIN_5, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : PA0 */
  GPIO_InitStruct.Pin = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PB0 */
  GPIO_InitStruct.Pin = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : PB1 PB2 */
  GPIO_InitStruct.Pin = GPIO_PIN_1|GPIO_PIN_2;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : PB3 PB4 PB5 */
  GPIO_InitStruct.Pin = GPIO_PIN_3|GPIO_PIN_4|GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  HLW8032_OnRxCplt(huart);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  HLW8032_OnError(huart);
}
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
