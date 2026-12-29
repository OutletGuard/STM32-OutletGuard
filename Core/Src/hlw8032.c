#include "hlw8032.h"
#include <string.h>

#define HLW_RING_SIZE  128U

static UART_HandleTypeDef *s_huart = NULL;
static uint32_t s_shunt_coeff_mA = HLW8032_SHUNT_R002_MA;

static volatile uint8_t  s_ring[HLW_RING_SIZE];
static volatile uint16_t s_head = 0U;
static volatile uint16_t s_tail = 0U;
static uint8_t           s_rx_byte = 0U;

static HLW8032_Data_t    s_data;

static uint16_t Ring_Count(void)
{
  uint16_t head = s_head;
  uint16_t tail = s_tail;
  return (uint16_t)((head - tail + HLW_RING_SIZE) % HLW_RING_SIZE);
}

static uint8_t Ring_Peek(uint16_t offset)
{
  return s_ring[(s_tail + offset) % HLW_RING_SIZE];
}

static void Ring_Drop(uint16_t n)
{
  s_tail = (uint16_t)((s_tail + n) % HLW_RING_SIZE);
}

static uint32_t ReadU24(const uint8_t *p)
{
  return ((uint32_t)p[0] << 16U) | ((uint32_t)p[1] << 8U) | (uint32_t)p[2];
}

static void Rearm_RxIT(void)
{
  if (s_huart == NULL)
  {
    return;
  }
  __HAL_UART_CLEAR_OREFLAG(s_huart);
  __HAL_UART_CLEAR_FEFLAG(s_huart);
  __HAL_UART_CLEAR_NEFLAG(s_huart);
  __HAL_UART_CLEAR_PEFLAG(s_huart);
  (void)HAL_UART_Receive_IT(s_huart, &s_rx_byte, 1U);
}

void HLW8032_Init(UART_HandleTypeDef *huart, uint32_t shunt_coeff_mA)
{
  s_huart = huart;
  s_shunt_coeff_mA = (shunt_coeff_mA != 0U) ? shunt_coeff_mA : HLW8032_SHUNT_R002_MA;
  HLW8032_Reset();
}

void HLW8032_SetShuntCoeff(uint32_t shunt_coeff_mA)
{
  if (shunt_coeff_mA != 0U)
  {
    s_shunt_coeff_mA = shunt_coeff_mA;
  }
}

uint32_t HLW8032_GetShuntCoeff(void)
{
  return s_shunt_coeff_mA;
}

void HLW8032_Reset(void)
{
  if (s_huart != NULL)
  {
    (void)HAL_UART_AbortReceive_IT(s_huart);
  }
  s_head = 0U;
  s_tail = 0U;
  memset(&s_data, 0, sizeof(s_data));
  Rearm_RxIT();
}

void HLW8032_OnRxCplt(UART_HandleTypeDef *huart)
{
  if ((s_huart == NULL) || (huart->Instance != s_huart->Instance))
  {
    return;
  }

  uint8_t b = s_rx_byte;
  uint16_t next = (uint16_t)((s_head + 1U) % HLW_RING_SIZE);
  if (next != s_tail)
  {
    s_ring[s_head] = b;
    s_head = next;
  }
  else
  {
    /* Overwrite oldest byte if main loop falls behind */
    s_tail = (uint16_t)((s_tail + 1U) % HLW_RING_SIZE);
    s_ring[s_head] = b;
    s_head = next;
  }

  s_data.rx_byte_cnt++;
  if (s_data.recent_raw_len < 24U)
  {
    s_data.recent_raw[s_data.recent_raw_len++] = b;
  }
  else
  {
    memmove(&s_data.recent_raw[0], &s_data.recent_raw[1], 23U);
    s_data.recent_raw[23] = b;
  }

  (void)HAL_UART_Receive_IT(s_huart, &s_rx_byte, 1U);
}

void HLW8032_OnError(UART_HandleTypeDef *huart)
{
  if ((s_huart == NULL) || (huart->Instance != s_huart->Instance))
  {
    return;
  }
  s_data.uart_err_cnt++;
  Rearm_RxIT();
}

static bool HasVoltageAndCurrent(const HLW8032_Data_t *meter)
{
  return meter->valid && !meter->cal_invalid && !meter->v_overflow && !meter->i_overflow &&
         !meter->p_overflow && (meter->data_upd_reg & 0x60U) == 0x60U &&
         meter->v_reg != 0U && meter->i_reg != 0U && meter->current_mA != 0U;
}

bool HLW8032_IsLightLoad(const HLW8032_Data_t *meter)
{
  /* V_x100 * mA = VA * 100000. */
  return HasVoltageAndCurrent(meter) &&
         (uint64_t)meter->voltage_x100 * meter->current_mA <= HLW8032_LIGHT_VA * 100000ULL;
}

bool HLW8032_PowerFresh(const HLW8032_Data_t *meter, uint32_t now)
{
  uint32_t limit = HLW8032_POWER_TIMEOUT_MS;
  if (meter->power_x10 <= HLW8032_LIGHT_VA * 10U && HLW8032_IsLightLoad(meter)) {
    limit = HLW8032_LIGHT_POWER_TIMEOUT_MS;
  }
  return meter->power_valid && !meter->power_pending && (now - meter->last_power_tick) <= limit;
}

bool HLW8032_PowerPending(const HLW8032_Data_t *meter, uint32_t now)
{
  return meter->power_pending && meter->power_valid && HasVoltageAndCurrent(meter) &&
         (now - meter->last_rx_tick) <= HLW8032_TIMEOUT_MS &&
         (now - meter->load_step_tick) <= HLW8032_LOAD_STEP_MS;
}

static void Parse_Frame(const uint8_t f[HLW8032_FRAME_LEN])
{
  uint32_t now = HAL_GetTick();
  if (now - s_data.last_rx_tick > HLW8032_TIMEOUT_MS) {
    s_data.power_valid = false;
    s_data.power_pending = false;
  }
  const bool had_vi = HasVoltageAndCurrent(&s_data);
  const bool was_light = HLW8032_IsLightLoad(&s_data);
  const bool had_fresh_power = HLW8032_PowerFresh(&s_data, now);
  memcpy(s_data.last_frame, f, HLW8032_FRAME_LEN);

  s_data.state_reg    = f[0];
  s_data.check_reg    = f[1];
  s_data.v_param      = ReadU24(&f[2]);
  s_data.v_reg        = ReadU24(&f[5]);
  s_data.i_param      = ReadU24(&f[8]);
  s_data.i_reg        = ReadU24(&f[11]);
  s_data.p_param      = ReadU24(&f[14]);
  s_data.p_reg        = ReadU24(&f[17]);
  s_data.data_upd_reg = f[20];
  s_data.pf_cnt       = ((uint16_t)f[21] << 8U) | (uint16_t)f[22];

  s_data.frame_ok_cnt++;
  s_data.last_rx_tick = now;
  s_data.valid = true;

  bool is_fx = ((f[0] & 0xF0U) == 0xF0U);
  s_data.cal_invalid = (f[0] == 0xAAU) || (is_fx && ((f[0] & 0x01U) != 0U));
  if (s_data.cal_invalid)
  {
    s_data.power_valid = false;
    s_data.power_pending = false;
    return;
  }

  s_data.v_overflow = is_fx && ((f[0] & 0x08U) != 0U);
  s_data.i_overflow = is_fx && ((f[0] & 0x04U) != 0U);
  s_data.p_overflow = is_fx && ((f[0] & 0x02U) != 0U);

  /* Voltage: V_x100 = (V_param * 188) / V_reg */
  if (s_data.v_overflow)
  {
    s_data.voltage_x100 = 0U;
  }
  else if (((s_data.data_upd_reg & 0x40U) != 0U) && (s_data.v_reg > 0U))
  {
    s_data.voltage_x100 = (uint32_t)(((uint64_t)s_data.v_param * (uint64_t)HLW8032_VOLT_COEFF_X100) / s_data.v_reg);
  }

  /* Current: I_mA = (I_param * shunt_coeff_mA) / I_reg */
  if (s_data.i_overflow)
  {
    s_data.current_mA = 0U;
  }
  else if (((s_data.data_upd_reg & 0x20U) != 0U) && (s_data.i_reg > 0U))
  {
    s_data.current_mA = (uint32_t)(((uint64_t)s_data.i_param * (uint64_t)s_shunt_coeff_mA) / s_data.i_reg);
  }

  /* Active Power: P_x10 = (P_param * 188 * shunt_coeff_mA) / (P_reg * 10000) */
  if (s_data.p_overflow || s_data.i_overflow || s_data.v_overflow ||
      ((s_data.data_upd_reg & 0x10U) != 0U && s_data.p_reg == 0U))
  {
    s_data.power_valid = false;
    s_data.power_pending = false;
    s_data.power_x10 = 0U;
  }
  else if ((s_data.data_upd_reg & 0x10U) != 0U)
  {
    uint64_t num = (uint64_t)s_data.p_param * (uint64_t)HLW8032_VOLT_COEFF_X100 * (uint64_t)s_shunt_coeff_mA;
    uint64_t den = (uint64_t)s_data.p_reg * 10000ULL;
    s_data.power_x10 = (uint32_t)(num / den);
    s_data.last_power_tick = now;
    s_data.power_valid = true;
    s_data.power_pending = false;
  }
  else if (had_fresh_power && had_vi && HasVoltageAndCurrent(&s_data) &&
           was_light != HLW8032_IsLightLoad(&s_data))
  {
    /* V/I may lead P. Start once, without backdating or refreshing the power sample.
       PowerFresh stays false while pending, so chatter cannot restart the timer. */
    s_data.load_step_tick = now;
    s_data.power_pending = true;
  }
  else if (!HLW8032_PowerPending(&s_data, now) &&
           (!had_fresh_power || !HLW8032_PowerFresh(&s_data, now)))
  {
    /* A later drop in load must not revive an expired reading. */
    s_data.power_valid = false;
    s_data.power_pending = false;
  }

  /* Apparent Power S_x10 = (V_x100 * I_mA) / 10000 */
  s_data.apparent_x10 = (uint32_t)(((uint64_t)s_data.voltage_x100 * (uint64_t)s_data.current_mA) / 10000ULL);
  if (s_data.apparent_x10 > 0U)
  {
    uint32_t pf = (s_data.power_x10 * 100U) / s_data.apparent_x10;
    s_data.pf_x100 = (pf > 100U) ? 100U : (uint16_t)pf;
  }
  else
  {
    s_data.pf_x100 = 0U;
  }
}

void HLW8032_Process(void)
{
  /* Make sure UART RX interrupt stays armed */
  if ((s_huart != NULL) && (s_huart->RxState == HAL_UART_STATE_READY))
  {
    Rearm_RxIT();
  }

  while (Ring_Count() >= HLW8032_FRAME_LEN)
  {
    uint8_t b0 = Ring_Peek(0U);
    uint8_t b1 = Ring_Peek(1U);

    bool header_ok = (b1 == 0x5AU) && ((b0 == 0x55U) || (b0 == 0xAAU) || ((b0 & 0xF0U) == 0xF0U));
    if (!header_ok)
    {
      Ring_Drop(1U);
      continue;
    }

    uint8_t frame[HLW8032_FRAME_LEN];
    uint8_t sum = 0U;
    for (uint16_t i = 0U; i < HLW8032_FRAME_LEN; i++)
    {
      frame[i] = Ring_Peek(i);
      if ((i >= 2U) && (i <= 22U))
      {
        sum = (uint8_t)(sum + frame[i]);
      }
    }

    if (sum != frame[23])
    {
      s_data.frame_err_cnt++;
      Ring_Drop(1U);
      continue;
    }

    Ring_Drop(HLW8032_FRAME_LEN);
    Parse_Frame(frame);
  }
}

void HLW8032_GetData(HLW8032_Data_t *out)
{
  if (out == NULL)
  {
    return;
  }
  __disable_irq();
  *out = s_data;
  __enable_irq();

  if (out->valid && ((HAL_GetTick() - out->last_rx_tick) > HLW8032_TIMEOUT_MS))
  {
    out->valid = false;
  }
}
