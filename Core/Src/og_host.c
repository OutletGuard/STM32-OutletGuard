#include "og_host.h"
#include "hlw8032.h"
#include "nta8a01.h"
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define OG_LINE_MAX             191U
#define OG_RX_RING_SIZE         256U
#define OG_TX_QUEUE_DEPTH       12U
#define OG_TX_FRAME_MAX         256U
#define OG_MANUAL_K1_MAX_MS     800U
#define OG_PROBE_MAX_MS         5000U
#define OG_PROBE_SAMPLES        4U
#define OG_PROBE_MIN_OFF_MS     10000U
#define OG_TEMP_POLL_MS         1000U
#define OG_TELEMETRY_MS         1000U
#define OG_METER_BOOT_TIMEOUT   10000U
#define OG_PROBE_SETTLE_MS      2000U
#define OG_MEASURE_PRE_TIMEOUT  HLW8032_POWER_TIMEOUT_MS
#define OG_LIGHT_BASELINE_MS    HLW8032_LIGHT_POWER_TIMEOUT_MS
#define OG_BASELINE_WINDOW_MS   1000U
#define OG_PROBE_R_MOHM         1000000U  /* Single 1 kOhm resistor in the K1 branch */
#define OG_R_TRIP_MOHM          10000U
#define OG_DELTA_TRIP_MOHM      10000U
_Static_assert(OG_PROBE_SETTLE_MS < OG_PROBE_MAX_MS, "Missing probe sample window");
#define OG_LOG_RECORD_SIZE      40U
#define OG_LOG_MAGIC            0x314C474FU
#define OG_LOG_COMMIT           0xA55AU
#define OG_SETTINGS_MAGIC       0x31474643U
#define OG_LOG_PAGE_SIZE        2048U
#define OG_LOG_PAGE_COUNT       (OG_LOG_REGION_SIZE / OG_LOG_PAGE_SIZE)
#define OG_LOG_SLOTS_PER_PAGE   (OG_LOG_PAGE_SIZE / OG_LOG_RECORD_SIZE)
#define OG_LOG_REGION_SIZE      (8U * 1024U)
#define OG_SETTINGS_PAGE_SIZE   2048U
#define OG_LOG_CODE_BOOT        1U
#define OG_LOG_CODE_READY       2U
#define OG_LOG_CODE_FAULT       3U
#define OG_LOG_CODE_OUTPUT      4U
#define OG_LOG_CODE_MEASURE     5U
#define OG_LOG_CODE_CONFIG      6U
#define OG_LOG_CODE_TIME        7U
#define OG_LOG_CODE_SCHEDULE    8U

extern UART_HandleTypeDef huart2;

extern uint8_t __og_log_start__[];
extern uint8_t __og_log_end__[];
extern uint8_t __og_settings_start__[];
extern uint8_t __og_settings_end__[];

typedef struct {
  uint8_t check_enabled;
  uint16_t period_min;
  uint16_t local_minute;
  uint8_t week_mask;
  uint16_t power_warn_w;
  uint16_t power_trip_w;
  uint16_t temp_warn_x10;
  uint16_t temp_trip_x10;
  uint32_t baseline_r_mohm;
  uint16_t delta_warn_mohm;
  uint16_t delta_trip_mohm;
} OG_Config;

typedef enum {
  OG_BOOT_SELF_TEST = 0,
  OG_BOOT_WAIT_METER,
  OG_BOOT_READY,
  OG_BOOT_DEGRADED
} OG_BootState;

typedef enum {
  OG_MEAS_IDLE = 0,
  OG_MEAS_PRE_COLLECT,
  OG_MEAS_PROBE_SETTLE,
  OG_MEAS_PROBE_COLLECT,
  OG_MEAS_FINISH
} OG_MeasureState;

typedef struct {
  uint32_t magic;
  uint32_t sequence;
  uint32_t utc;
  uint16_t code;
  uint16_t flags;
  uint32_t voltage_x100;
  uint32_t current_mA;
  uint32_t power_x10;
  int16_t temp_x10;
  uint16_t reserved0;
  uint32_t extra;
  uint16_t crc;
  uint16_t commit;
} OG_LogRecord;

_Static_assert(sizeof(OG_LogRecord) == OG_LOG_RECORD_SIZE, "OG_LogRecord size must remain 40 bytes");

typedef struct {
  uint32_t magic;
  uint32_t sequence;
  uint32_t baseline_r_mohm;
  uint16_t period_min;
  uint16_t local_minute;
  uint16_t power_warn_w;
  uint16_t power_trip_w;
  uint16_t temp_warn_x10;
  uint16_t temp_trip_x10;
  uint16_t delta_warn_mohm;
  uint16_t delta_trip_mohm;
  uint8_t week_mask;
  uint8_t check_enabled;
  uint16_t persisted_fault;
  uint16_t crc;
  uint16_t commit;
  uint32_t reserved2;
} OG_SettingsRecord;

_Static_assert(sizeof(OG_SettingsRecord) == OG_LOG_RECORD_SIZE, "OG_SettingsRecord size must remain 40 bytes");

typedef struct {
  OG_MeasureState state;
  uint32_t id;
  uint16_t request_seq;
  uint32_t started_ms;
  uint32_t last_frame_count;
  uint32_t pre_count;
  uint32_t probe_count;
  uint32_t pre_power_count;
  uint64_t pre_v_sum;
  uint64_t pre_i_sum;
  uint64_t pre_p_sum;
  uint64_t probe_v_sum;
  uint64_t probe_i_sum;
  uint64_t probe_p_sum;
  uint32_t probe_started_ms;
  uint32_t pre_window_ms;
  uint32_t v_min;
  uint32_t v_max;
  uint32_t p_min;
  uint32_t p_max;
  uint32_t pre_v_x100;
  uint32_t pre_i_mA;
  uint32_t pre_p_x10;
  uint32_t result_r_mohm;
  uint16_t error;
  bool light_baseline;
  bool previous_r_trip;
  bool result_valid;  /* A completed measurement can legitimately return zero. */
} OG_Measurement;

static UART_HandleTypeDef *s_console_uart;
static UART_HandleTypeDef *s_temperature_uart;
static uint8_t s_rx_byte;
static volatile uint8_t s_rx_ring[OG_RX_RING_SIZE];
static volatile uint16_t s_rx_head;
static volatile uint16_t s_rx_tail;
static volatile bool s_rx_overflow;
static char s_line[OG_LINE_MAX + 1U];
static uint16_t s_line_len;
static bool s_line_drop;
static char s_tx_queue[OG_TX_QUEUE_DEPTH][OG_TX_FRAME_MAX];
static uint16_t s_tx_len[OG_TX_QUEUE_DEPTH];
static volatile uint8_t s_tx_head;
static volatile uint8_t s_tx_tail;
static volatile bool s_tx_active;
static uint32_t s_tx_dropped;

static OG_Config s_config;
static OG_BootState s_boot_state;
static OG_Measurement s_measure;
static HLW8032_Data_t s_hlw;
static NTA8A01_Reading_t s_temp_reading;
static bool s_temp_valid;
static bool s_k1_on;
static bool s_k2_on;
static bool s_fault_latched;
static uint16_t s_fault_code;
static uint16_t s_latched_fault_code;
static uint32_t s_boot_ms;
static uint32_t s_last_temp_ms;
static uint32_t s_last_telemetry_ms;
static uint32_t s_last_status_ms;
static uint32_t s_probe_last_off_ms;
static uint32_t s_next_measure_ms;
static uint32_t s_measure_id;
static uint32_t s_boot_frame_count;
static uint32_t s_boot_last_frame;
static uint32_t s_valid_measure_seq;
static uint32_t s_fault_measure_seq;
static uint32_t s_utc_base;
static uint32_t s_utc_tick_base;
static int16_t s_tz_min;
static bool s_time_valid;
static int32_t s_last_calendar_day;
static uint32_t s_log_next;
static uint32_t s_log_seq;
static uint32_t s_settings_seq;
static bool s_log_ready;
static bool s_log_full;
static uint32_t s_log_pending[8];
static uint8_t s_log_pending_head;
static uint8_t s_log_pending_tail;
static uint32_t s_rx_errors;
static bool s_meter_reported;
static bool s_temp_reported;
static bool s_led_test_reported;
static bool s_buzzer_test_reported;
static bool s_meter_recovered_reported;

static uint32_t OG_UtcNow(uint32_t now_ms)
{
  if (!s_time_valid) return 0U;
  return s_utc_base + ((now_ms - s_utc_tick_base) / 1000U);
}

static uint16_t OG_Crc16(const uint8_t *data, uint16_t len)
{
  uint16_t crc = 0xFFFFU;
  for (uint16_t i = 0U; i < len; i++) {
    crc ^= (uint16_t)data[i] << 8U;
    for (uint8_t bit = 0U; bit < 8U; bit++) {
      crc = ((crc & 0x8000U) != 0U) ? (uint16_t)((crc << 1U) ^ 0x1021U) : (uint16_t)(crc << 1U);
    }
  }
  return crc;
}

static void OG_TxKick(void)
{
  if ((s_console_uart == NULL) || s_tx_active || (s_tx_tail == s_tx_head)) return;
  if (HAL_UART_Transmit_IT(s_console_uart, (uint8_t *)s_tx_queue[s_tx_tail], s_tx_len[s_tx_tail]) == HAL_OK) {
    s_tx_active = true;
  }
}

static void OG_Send(uint16_t seq, const char *type, const char *fields)
{
  char body[OG_TX_FRAME_MAX];
  char frame[OG_TX_FRAME_MAX];
  int body_len = snprintf(body, sizeof(body), "OG1,%04X,%s%s%s", (unsigned)seq, type,
                          (fields != NULL && fields[0] != '\0') ? "," : "",
                          (fields != NULL) ? fields : "");
  if (body_len <= 0 || (size_t)body_len >= sizeof(body)) return;
  uint16_t crc = OG_Crc16((const uint8_t *)body, (uint16_t)body_len);
  int frame_len = snprintf(frame, sizeof(frame), "@%s*%04X\r\n", body, crc);
  if (frame_len <= 0 || (size_t)frame_len >= sizeof(frame)) return;

  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  uint8_t next = (uint8_t)((s_tx_head + 1U) % OG_TX_QUEUE_DEPTH);
  if (next == s_tx_tail) {
    s_tx_dropped++;
    if (primask == 0U) __enable_irq();
    return;
  }
  memcpy(s_tx_queue[s_tx_head], frame, (size_t)frame_len);
  s_tx_len[s_tx_head] = (uint16_t)frame_len;
  s_tx_head = next;
  if (primask == 0U) __enable_irq();
  OG_TxKick();
}

static void OG_Event(uint16_t code, const char *name, const char *detail)
{
  char fields[96];
  (void)snprintf(fields, sizeof(fields), "CODE=%u,NAME=%s,DETAIL=%s", (unsigned)code,
                 name, detail != NULL ? detail : "NONE");
  OG_Send(0xFFFFU, "EVENT", fields);
  if (s_log_pending_head - s_log_pending_tail < 8U) {
    s_log_pending[s_log_pending_head & 7U] = code;
    s_log_pending_head++;
  }
}

static const char *OG_MeterError(const HLW8032_Data_t *meter, uint32_t now)
{
  if (!meter->valid || now - meter->last_rx_tick > HLW8032_TIMEOUT_MS) return "NO_FRAME";
  if (meter->cal_invalid) return "CAL_INVALID";
  if ((meter->data_upd_reg & 0x40U) == 0U || meter->v_reg == 0U || meter->v_overflow ||
      meter->voltage_x100 < 8000U || meter->voltage_x100 > 28000U) return "V_INVALID";
  if (meter->p_overflow || meter->i_overflow ||
      ((meter->data_upd_reg & 0x10U) && meter->p_reg == 0U)) return "P_INVALID";
  if (!HLW8032_PowerFresh(meter, now) && !HLW8032_PowerPending(meter, now)) return "P_STALE";
  /* Never rely on held power if fresh apparent power could reach the trip limit. */
  if ((meter->data_upd_reg & 0x10U) == 0U && s_config.power_trip_w > 0U &&
      ((meter->data_upd_reg & 0x20U) == 0U || meter->i_reg == 0U ||
       meter->apparent_x10 >= (uint32_t)s_config.power_trip_w * 10U)) return "P_UNCERTAIN";
  return NULL;
}

/* The transition window may sustain an existing output, never authorize a new one. */
static bool OG_MeterReady(const HLW8032_Data_t *meter, uint32_t now)
{
  return !meter->power_pending && OG_MeterError(meter, now) == NULL;
}

static bool OG_IsHex(char c)
{
  return ((c >= '0') && (c <= '9')) || ((c >= 'A') && (c <= 'F')) || ((c >= 'a') && (c <= 'f'));
}

static int OG_HexValue(char c)
{
  if ((c >= '0') && (c <= '9')) return c - '0';
  if ((c >= 'A') && (c <= 'F')) return c - 'A' + 10;
  return c - 'a' + 10;
}

static bool OG_ParseHex4(const char *s, uint16_t *out)
{
  if ((s == NULL) || (out == NULL)) return false;
  uint16_t value = 0U;
  for (uint8_t i = 0U; i < 4U; i++) {
    if (!OG_IsHex(s[i])) return false;
    value = (uint16_t)((value << 4U) | (uint16_t)OG_HexValue(s[i]));
  }
  *out = value;
  return true;
}

static bool OG_ParseU32(const char *s, uint32_t min_value, uint32_t max_value, uint32_t *out)
{
  if ((s == NULL) || (*s == '\0') || (out == NULL)) return false;
  uint32_t value = 0U;
  for (const char *p = s; *p != '\0'; p++) {
    if ((*p < '0') || (*p > '9')) return false;
    uint32_t digit = (uint32_t)(*p - '0');
    if (value > (UINT32_MAX - digit) / 10U) return false;
    value = value * 10U + digit;
  }
  if ((value < min_value) || (value > max_value)) return false;
  *out = value;
  return true;
}

static bool OG_ParseS32(const char *s, int32_t min_value, int32_t max_value, int32_t *out)
{
  if ((s == NULL) || (out == NULL) || (*s == '\0')) return false;
  bool neg = (*s == '-');
  if (neg) s++;
  uint32_t limit = neg ? (uint32_t)(-(min_value + 1)) + 1U : (uint32_t)max_value;
  uint32_t magnitude = 0U;
  if (!OG_ParseU32(s, 0U, limit, &magnitude)) return false;
  int32_t value = neg ? -(int32_t)magnitude : (int32_t)magnitude;
  if ((value < min_value) || (value > max_value)) return false;
  *out = value;
  return true;
}

static bool OG_GetField(char *fields, const char *key, char *value, size_t value_size)
{
  if (fields == NULL || key == NULL || value == NULL || value_size == 0U) return false;
  size_t key_len = strlen(key);
  const char *cursor = fields;
  while (cursor != NULL && *cursor != '\0') {
    const char *end = strchr(cursor, ',');
    if (end == NULL) end = cursor + strlen(cursor);
    const char *equals = memchr(cursor, '=', (size_t)(end - cursor));
    if (equals != NULL && (size_t)(equals - cursor) == key_len && strncmp(cursor, key, key_len) == 0) {
      size_t len = (size_t)(end - equals - 1);
      if (len >= value_size) return false;
      memcpy(value, equals + 1, len);
      value[len] = '\0';
      return true;
    }
    if (*end == '\0') break;
    cursor = end + 1;
  }
  return false;
}

static void OG_SetRelayK1(bool on)
{
  s_k1_on = on;
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void OG_SetRelayK2(bool on)
{
  s_k2_on = on;
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void OG_SetLeds(bool green, bool yellow, bool red)
{
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, green ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, yellow ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, red ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void OG_SetBuzzer(bool on)
{
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static uint16_t OG_LogCrc(const OG_LogRecord *record)
{
  return OG_Crc16((const uint8_t *)record, 36U);
}

static bool OG_LogRecordValid(const OG_LogRecord *record)
{
  return record->magic == OG_LOG_MAGIC && record->commit == OG_LOG_COMMIT &&
         record->crc == OG_LogCrc(record);
}

static void OG_LogInit(void)
{
  uint32_t start = (uint32_t)(uintptr_t)__og_log_start__;
  uint32_t end = (uint32_t)(uintptr_t)__og_log_end__;
  uint32_t best_addr = start;
  uint32_t best_seq = 0U;
  s_log_full = false;
  if (end <= start || end - start != OG_LOG_REGION_SIZE) {
    s_log_ready = false;
    return;
  }
  for (uint32_t page = 0U; page < OG_LOG_PAGE_COUNT; page++) {
    uint32_t page_base = start + page * OG_LOG_PAGE_SIZE;
    for (uint32_t slot = 0U; slot < OG_LOG_SLOTS_PER_PAGE; slot++) {
      uint32_t address = page_base + slot * OG_LOG_RECORD_SIZE;
      const OG_LogRecord *record = (const OG_LogRecord *)(uintptr_t)address;
      if (OG_LogRecordValid(record) && record->sequence >= best_seq) {
        best_seq = record->sequence;
        best_addr = address;
      }
    }
  }
  s_log_seq = best_seq;
  if (best_seq == 0U) s_log_next = start;
  else {
    uint32_t page_index = (best_addr - start) / OG_LOG_PAGE_SIZE;
    uint32_t slot_index = ((best_addr - start) % OG_LOG_PAGE_SIZE) / OG_LOG_RECORD_SIZE;
    slot_index++;
    if (slot_index >= OG_LOG_SLOTS_PER_PAGE) {
      page_index = (page_index + 1U) % OG_LOG_PAGE_COUNT;
      slot_index = 0U;
    }
    s_log_next = start + page_index * OG_LOG_PAGE_SIZE + slot_index * OG_LOG_RECORD_SIZE;
  }
  s_log_ready = true;
}

static bool OG_IsFlashPageErased(uint32_t page_base)
{
  const uint64_t *words = (const uint64_t *)(uintptr_t)page_base;
  for (uint32_t offset = 0U; offset < OG_LOG_PAGE_SIZE; offset += 8U) {
    if (words[offset / 8U] != UINT64_MAX) return false;
  }
  return true;
}

static bool OG_EraseFlashPage(uint32_t page_base)
{
  FLASH_EraseInitTypeDef erase;
  uint32_t page_error = 0U;
  memset(&erase, 0, sizeof(erase));
  erase.TypeErase = FLASH_TYPEERASE_PAGES;
  erase.Banks = FLASH_BANK_1;
  erase.Page = (page_base - FLASH_BASE) / OG_LOG_PAGE_SIZE;
  erase.NbPages = 1U;
  HAL_FLASH_Unlock();
  bool ok = HAL_FLASHEx_Erase(&erase, &page_error) == HAL_OK;
  HAL_FLASH_Lock();
  return ok;
}

static uint16_t OG_SettingsCrc(const OG_SettingsRecord *record)
{
  return OG_Crc16((const uint8_t *)record, 32U);
}

static bool OG_SettingsRecordValid(const OG_SettingsRecord *record)
{
  return record->magic == OG_SETTINGS_MAGIC && record->commit == OG_LOG_COMMIT &&
         record->crc == OG_SettingsCrc(record);
}

static void OG_ConfigFromRecord(const OG_SettingsRecord *record)
{
  s_config.check_enabled = record->check_enabled;
  s_config.period_min = record->period_min;
  s_config.local_minute = record->local_minute;
  s_config.week_mask = record->week_mask;
  s_config.power_warn_w = record->power_warn_w;
  s_config.power_trip_w = record->power_trip_w;
  s_config.temp_warn_x10 = record->temp_warn_x10;
  s_config.temp_trip_x10 = record->temp_trip_x10;
  s_config.baseline_r_mohm = record->baseline_r_mohm;
  s_config.delta_warn_mohm = record->delta_warn_mohm;
  /* Legacy records contain the former 800 mOhm limit. Keep the record layout,
     baseline and persisted latch, but use the firmware's current trip policy. */
  s_config.delta_trip_mohm = OG_DELTA_TRIP_MOHM;
}

static void OG_LoadSettings(void)
{
  uint32_t start = (uint32_t)(uintptr_t)__og_settings_start__;
  uint32_t end = (uint32_t)(uintptr_t)__og_settings_end__;
  const OG_SettingsRecord *best = NULL;
  if (end <= start || end - start < (OG_SETTINGS_PAGE_SIZE * 2U)) return;
  for (uint32_t page = 0U; page < 2U; page++) {
    const OG_SettingsRecord *record = (const OG_SettingsRecord *)(uintptr_t)(start + page * OG_SETTINGS_PAGE_SIZE);
    if (OG_SettingsRecordValid(record) && (best == NULL || record->sequence > best->sequence)) best = record;
  }
  if (best != NULL) {
    OG_ConfigFromRecord(best);
    s_settings_seq = best->sequence;
    if (best->persisted_fault != 0xFFFFU && (best->persisted_fault & 0x8000U) != 0U) {
      s_latched_fault_code = (uint16_t)(best->persisted_fault & 0x7FFFU);
      s_fault_code = s_latched_fault_code;
      s_fault_latched = s_latched_fault_code != 0U;
    }
    OG_Event(OG_LOG_CODE_CONFIG, "CONFIG_LOADED", "FLASH_CRC_OK");
  } else {
    s_settings_seq = 0U;
    OG_Event(OG_LOG_CODE_CONFIG, "CONFIG_DEFAULTS", "NO_VALID_FLASH_COPY");
  }
}

static bool OG_SaveSettings(void)
{
  uint32_t start = (uint32_t)(uintptr_t)__og_settings_start__;
  uint32_t end = (uint32_t)(uintptr_t)__og_settings_end__;
  if (end <= start || end - start < (OG_SETTINGS_PAGE_SIZE * 2U) || s_k1_on) return false;
  OG_SettingsRecord record;
  memset(&record, 0xFF, sizeof(record));
  record.magic = OG_SETTINGS_MAGIC;
  record.sequence = s_settings_seq + 1U;
  record.period_min = s_config.period_min;
  record.local_minute = s_config.local_minute;
  record.week_mask = s_config.week_mask;
  record.power_warn_w = s_config.power_warn_w;
  record.power_trip_w = s_config.power_trip_w;
  record.temp_warn_x10 = s_config.temp_warn_x10;
  record.temp_trip_x10 = s_config.temp_trip_x10;
  record.baseline_r_mohm = s_config.baseline_r_mohm;
  record.check_enabled = s_config.check_enabled;
  record.delta_warn_mohm = s_config.delta_warn_mohm;
  record.delta_trip_mohm = s_config.delta_trip_mohm;
  record.persisted_fault = s_fault_latched ? (uint16_t)(0x8000U | (s_latched_fault_code & 0x7FFFU)) : 0U;
  record.crc = OG_SettingsCrc(&record);
  record.commit = OG_LOG_COMMIT;
  uint32_t page_base = start + (record.sequence % 2U) * OG_SETTINGS_PAGE_SIZE;
  if (!OG_IsFlashPageErased(page_base) && !OG_EraseFlashPage(page_base)) return false;
  HAL_FLASH_Unlock();
  bool ok = true;
  for (uint8_t i = 0U; i < (OG_LOG_RECORD_SIZE / 8U) - 1U; i++) {
    uint64_t value;
    memcpy(&value, ((const uint8_t *)&record) + (i * 8U), sizeof(value));
    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, page_base + (uint32_t)i * 8U, value) != HAL_OK) {
      ok = false;
      break;
    }
  }
  if (ok) {
    uint64_t final_word;
    memcpy(&final_word, ((const uint8_t *)&record) + 32U, sizeof(final_word));
    ok = HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, page_base + 32U, final_word) == HAL_OK;
  }
  HAL_FLASH_Lock();
  if (ok) s_settings_seq = record.sequence;
  return ok;
}

static void OG_LatchFault(uint16_t code)
{
  s_fault_latched = true;
  s_fault_code = code;
  s_latched_fault_code = code;
  if (!OG_SaveSettings()) {
    OG_Event(OG_LOG_CODE_FAULT, "FAULT_LATCH_PERSIST_FAILED", "K2_REMAINS_OFF");
  }
}

static bool OG_LogAppend(uint16_t code)
{
  if (!s_log_ready || s_log_full || s_k1_on) return false;
  uint32_t start = (uint32_t)(uintptr_t)__og_log_start__;
  uint32_t end = (uint32_t)(uintptr_t)__og_log_end__;
  if (s_log_next < start || s_log_next + OG_LOG_RECORD_SIZE > end) s_log_next = start;
  uint32_t page_base = start + ((s_log_next - start) / OG_LOG_PAGE_SIZE) * OG_LOG_PAGE_SIZE;
  uint32_t slot_index = (s_log_next - page_base) / OG_LOG_RECORD_SIZE;
  if (slot_index >= OG_LOG_SLOTS_PER_PAGE) {
    uint32_t page_index = ((page_base - start) / OG_LOG_PAGE_SIZE + 1U) % OG_LOG_PAGE_COUNT;
    page_base = start + page_index * OG_LOG_PAGE_SIZE;
    s_log_next = page_base;
    slot_index = 0U;
  }
  if (slot_index == 0U && !OG_IsFlashPageErased(page_base)) {
    if (!OG_EraseFlashPage(page_base)) {
      s_log_full = true;
      return false;
    }
  } else {
    const uint64_t *slot = (const uint64_t *)(uintptr_t)s_log_next;
    bool erased = true;
    for (uint8_t i = 0U; i < OG_LOG_RECORD_SIZE / 8U; i++) {
      if (slot[i] != UINT64_MAX) { erased = false; break; }
    }
    if (!erased) {
      slot_index++;
      if (slot_index >= OG_LOG_SLOTS_PER_PAGE) {
        uint32_t page_index = ((page_base - start) / OG_LOG_PAGE_SIZE + 1U) % OG_LOG_PAGE_COUNT;
        page_base = start + page_index * OG_LOG_PAGE_SIZE;
        s_log_next = page_base;
        if (!OG_IsFlashPageErased(page_base) && !OG_EraseFlashPage(page_base)) {
          s_log_full = true;
          return false;
        }
      } else s_log_next = page_base + slot_index * OG_LOG_RECORD_SIZE;
    }
  }
  OG_LogRecord record;
  memset(&record, 0xFF, sizeof(record));
  record.magic = OG_LOG_MAGIC;
  record.sequence = ++s_log_seq;
  record.utc = OG_UtcNow(HAL_GetTick());
  record.code = code;
  record.flags = (uint16_t)((s_k1_on ? 1U : 0U) | (s_k2_on ? 2U : 0U) |
                            (s_temp_valid ? 4U : 0U) | (s_time_valid ? 8U : 0U));
  record.voltage_x100 = s_hlw.voltage_x100;
  record.current_mA = s_hlw.current_mA;
  record.power_x10 = s_hlw.power_x10;
  record.temp_x10 = s_temp_valid ? s_temp_reading.temp_x10 : INT16_MIN;
  record.extra = (code == OG_LOG_CODE_MEASURE) ? s_measure.result_r_mohm : UINT32_MAX;
  record.crc = OG_LogCrc(&record);
  record.commit = OG_LOG_COMMIT;

  HAL_FLASH_Unlock();
  for (uint8_t i = 0U; i < (OG_LOG_RECORD_SIZE / 8U) - 1U; i++) {
    uint64_t value;
    memcpy(&value, ((const uint8_t *)&record) + (i * 8U), sizeof(value));
    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, s_log_next + (uint32_t)i * 8U, value) != HAL_OK) {
      HAL_FLASH_Lock();
      return false;
    }
  }
  uint64_t final_word;
  memcpy(&final_word, ((const uint8_t *)&record) + 32U, sizeof(final_word));
  bool ok = HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, s_log_next + 32U, final_word) == HAL_OK;
  HAL_FLASH_Lock();
  if (ok) {
    uint32_t next_slot = (s_log_next - page_base) / OG_LOG_RECORD_SIZE + 1U;
    if (next_slot >= OG_LOG_SLOTS_PER_PAGE) {
      uint32_t page_index = ((page_base - start) / OG_LOG_PAGE_SIZE + 1U) % OG_LOG_PAGE_COUNT;
      s_log_next = start + page_index * OG_LOG_PAGE_SIZE;
    } else s_log_next = page_base + next_slot * OG_LOG_RECORD_SIZE;
  } else s_log_full = true;
  return ok;
}

static void OG_LogTick(void)
{
  if (s_log_pending_tail == s_log_pending_head) return;
  uint16_t code = (uint16_t)s_log_pending[s_log_pending_tail & 7U];
  if (OG_LogAppend(code)) s_log_pending_tail++;
  else if (s_log_full) s_log_pending_tail++;
}

static bool OG_ResistanceTrip(void)
{
  const uint32_t r = s_measure.result_r_mohm;
  const uint32_t base = s_config.baseline_r_mohm;
  return s_measure.previous_r_trip || r >= OG_R_TRIP_MOHM ||
         (base > 0U && r > base && s_config.delta_trip_mohm > 0U &&
          r - base >= s_config.delta_trip_mohm);
}

static void OG_SendStatus(uint16_t seq)
{
  const char *boot = (s_boot_state == OG_BOOT_SELF_TEST) ? "SELF_TEST" :
                     (s_boot_state == OG_BOOT_WAIT_METER) ? "WAIT_METER" :
                     (s_boot_state == OG_BOOT_READY) ? "READY" : "DEGRADED";
  const char *health = "UNKNOWN";
  const char *op = "IDLE";
  bool meter_ok = OG_MeterError(&s_hlw, HAL_GetTick()) == NULL;
  bool impedance_valid = s_measure.result_valid;
  bool temp_warning = s_temp_valid && s_config.temp_warn_x10 > 0U &&
                      s_temp_reading.temp_x10 >= (int16_t)s_config.temp_warn_x10;
  bool temp_trip = s_temp_valid && s_config.temp_trip_x10 > 0U &&
                   s_temp_reading.temp_x10 >= (int16_t)s_config.temp_trip_x10;
  bool high_load = meter_ok && !s_hlw.power_pending && s_config.power_warn_w > 0U &&
                   s_hlw.power_x10 >= (uint32_t)s_config.power_warn_w * 10U;
  uint32_t delta_r_mohm = 0U;
  uint8_t health_level = 0U;
  uint32_t boot_pct = 0U;
  char fields[OG_TX_FRAME_MAX];
  uint32_t age = HAL_GetTick() - s_boot_ms;
  if (s_boot_state == OG_BOOT_READY || s_boot_state == OG_BOOT_DEGRADED) boot_pct = 100U;
  else if (s_boot_state == OG_BOOT_SELF_TEST) boot_pct = (age >= 1200U) ? 30U : (age * 30U) / 1200U;
  else if (age < OG_METER_BOOT_TIMEOUT) boot_pct = 30U + ((age - 1200U) * 65U) / (OG_METER_BOOT_TIMEOUT - 1200U);
  else boot_pct = 95U;
  /* Resistance sets the health grade. Temperature only corroborates or escalates it. */
  if (impedance_valid) {
    delta_r_mohm = s_config.baseline_r_mohm > 0U && s_measure.result_r_mohm > s_config.baseline_r_mohm ?
                   s_measure.result_r_mohm - s_config.baseline_r_mohm : 0U;
    if (OG_ResistanceTrip()) health_level = 2U;
    else if (s_config.delta_warn_mohm > 0U && delta_r_mohm >= s_config.delta_warn_mohm) health_level = 1U;
    bool low_load = meter_ok && !s_hlw.power_pending && s_config.power_warn_w > 0U &&
                    s_hlw.power_x10 < (uint32_t)s_config.power_warn_w * 10U;
    if (health_level == 1U && temp_warning && low_load) health_level = 2U;
    health = (health_level >= 2U) ? "DANGER" : (health_level == 1U) ? "WARNING" : "NORMAL";
  }
  if (!s_temp_valid && health_level == 0U) health = "UNKNOWN";
  if (s_fault_latched) health = "DANGER";
  if (s_measure.state != OG_MEAS_IDLE) op = "MEASURING";
  else if (temp_trip) op = "OVER_TEMP";
  else if (high_load && temp_warning && (!impedance_valid || s_config.delta_warn_mohm == 0U ||
                                         delta_r_mohm < s_config.delta_warn_mohm)) op = "HIGH_LOAD";
  else if (temp_warning) op = "TEMP_RISE";
  else if (high_load) op = "HIGH_LOAD";
  else if (s_k2_on) op = "LOAD_ON";
  (void)snprintf(fields, sizeof(fields),
                 "BOOT=%s,BOOT_PCT=%lu,K1=%u,K2=%u,LED_G=%u,LED_Y=%u,LED_R=%u,BUZZER=%u,METER_OK=%u,TEMP_OK=%u,HEALTH=%s,OPERATING=%s,LOCK=%u,FAULT=%u,UTC=%lu,TIME_VALID=%u,LOG_FULL=%u",
                 boot, (unsigned long)boot_pct, s_k1_on ? 1U : 0U, s_k2_on ? 1U : 0U,
                 HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_3) == GPIO_PIN_SET ? 1U : 0U,
                 HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_4) == GPIO_PIN_SET ? 1U : 0U,
                 HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_5) == GPIO_PIN_SET ? 1U : 0U,
                 HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_0) == GPIO_PIN_RESET ? 1U : 0U,
                  meter_ok ? 1U : 0U,
                 s_temp_valid ? 1U : 0U, health, op,
                  s_fault_latched ? 1U : 0U,
                  (unsigned)(s_fault_latched ? s_latched_fault_code : s_fault_code),
                 (unsigned long)OG_UtcNow(HAL_GetTick()), s_time_valid ? 1U : 0U, s_log_full ? 1U : 0U);
  OG_Send(seq, "STATUS", fields);
}

static void OG_SendTelemetry(uint16_t seq)
{
  char fields[OG_TX_FRAME_MAX];
  uint32_t now = HAL_GetTick();
  const char *error = OG_MeterError(&s_hlw, now);
  bool meter_ok = error == NULL;
  (void)snprintf(fields, sizeof(fields),
                 "VALID=%u,METER_OK=%u,TEMP_OK=%u,METER_ERR=%s,TEMP_ERR=%s,V_X100=%lu,I_MA=%lu,P_X10=%lu,PF_X100=%u,T_X10=%d,METER_AGE_MS=%lu,P_AGE_MS=%lu,K1=%u,K2=%u,UTC=%lu",
                 meter_ok && !s_hlw.power_pending ? 1U : 0U, meter_ok ? 1U : 0U, s_temp_valid ? 1U : 0U,
                 error != NULL ? error : (s_hlw.power_pending ? "P_WAIT" : "NONE"),
                 s_temp_valid ? "NONE" : NTA8A01_StatusStr(s_temp_reading.status),
                 (unsigned long)s_hlw.voltage_x100, (unsigned long)s_hlw.current_mA,
                 (unsigned long)s_hlw.power_x10, (unsigned)s_hlw.pf_x100,
                 s_temp_valid ? (int)s_temp_reading.temp_x10 : (int)INT16_MIN,
                 s_hlw.valid ? (unsigned long)(now - s_hlw.last_rx_tick) : 0xFFFFFFFFUL,
                 s_hlw.power_valid ? (unsigned long)(now - s_hlw.last_power_tick) : 0xFFFFFFFFUL,
                 s_k1_on ? 1U : 0U, s_k2_on ? 1U : 0U,
                 (unsigned long)OG_UtcNow(HAL_GetTick()));
  OG_Send(seq, "TELEMETRY", fields);
}

static bool OG_StableRange(uint32_t min, uint32_t max, uint32_t mean, uint32_t pct, uint32_t floor)
{
  uint32_t range = max - min;
  uint32_t allowed = (mean * pct) / 100U;
  if (allowed < floor) allowed = floor;
  return range <= allowed;
}

static uint32_t OG_ExpectedProbePowerX10(uint32_t voltage_x100)
{
  if (OG_PROBE_R_MOHM == 0U) return 0U;
  return (uint32_t)(((uint64_t)voltage_x100 * (uint64_t)voltage_x100) / OG_PROBE_R_MOHM);
}

static bool OG_ProbeWouldExceedPowerTrip(void)
{
  if (s_config.power_trip_w == 0U) return false;
  uint32_t step_x10 = OG_ExpectedProbePowerX10(s_hlw.voltage_x100);
  uint64_t total_x10 = (uint64_t)s_hlw.power_x10 + step_x10;
  return total_x10 >= (uint64_t)s_config.power_trip_w * 10ULL;
}

static bool OG_LightBaseline(void)
{
  return HLW8032_IsLightLoad(&s_hlw) && s_hlw.power_x10 <= HLW8032_LIGHT_VA * 10U;
}

static void OG_MeasureReset(uint32_t now, uint16_t request_seq)
{
  /* Only a new valid result may supersede a previous high-resistance interlock. */
  bool previous_r_trip = OG_ResistanceTrip();
  memset(&s_measure, 0, sizeof(s_measure));
  s_measure.previous_r_trip = previous_r_trip;
  s_measure.id = ++s_measure_id;
  s_measure.request_seq = request_seq;
  s_measure.state = OG_MEAS_PRE_COLLECT;
  s_measure.light_baseline = OG_LightBaseline();
  s_measure.started_ms = now;
  s_measure.last_frame_count = s_hlw.frame_ok_cnt;
  OG_Event(20U, "MEASURE_STARTED", s_measure.light_baseline ? "LIGHT_BASELINE" : "WAIT_BASELINE");
}

static void OG_MeasureFail(uint16_t error, const char *name)
{
  if (s_k1_on) {
    OG_SetRelayK1(false);
    s_probe_last_off_ms = HAL_GetTick();
  }
  s_measure.error = error;
  s_measure.state = OG_MEAS_IDLE;
  char detail[48];
  (void)snprintf(detail, sizeof(detail), "ID=%lu", (unsigned long)s_measure.id);
  char result[OG_TX_FRAME_MAX];
  (void)snprintf(result, sizeof(result),
                 "ID=%lu,RESULT=ERROR,ERROR=%u,NAME=%s,N1=%lu,NP1=%lu,N2=%lu,V1_X100=%lu,V2_X100=%lu",
                 (unsigned long)s_measure.id, (unsigned)error, name,
                 (unsigned long)s_measure.pre_count, (unsigned long)s_measure.pre_power_count,
                 (unsigned long)s_measure.probe_count, (unsigned long)s_measure.pre_v_x100,
                 (unsigned long)(s_measure.probe_count ? s_measure.probe_v_sum / s_measure.probe_count : 0U));
  OG_Send(s_measure.request_seq, "MEASURE_RESULT", result);
  OG_Event(error, name, detail);
}

static void OG_EvaluateProbeWindow(void)
{
  OG_SetRelayK1(false);
  s_probe_last_off_ms = HAL_GetTick();
  uint32_t pre_v = (uint32_t)(s_measure.pre_v_sum / s_measure.pre_count);
  uint32_t pre_i = (uint32_t)(s_measure.pre_i_sum / s_measure.pre_count);
  uint32_t pre_p = (uint32_t)(s_measure.pre_p_sum / s_measure.pre_power_count);
  uint32_t probe_v = (uint32_t)(s_measure.probe_v_sum / s_measure.probe_count);
  uint32_t probe_i = (uint32_t)(s_measure.probe_i_sum / s_measure.probe_count);
  uint32_t probe_p = (uint32_t)(s_measure.probe_p_sum / s_measure.probe_count);
  uint64_t pre_ip_ma = (pre_v > 0U) ? ((uint64_t)pre_p * 10000ULL / pre_v) : 0ULL;
  uint64_t probe_ip_ma = (probe_v > 0U) ? ((uint64_t)probe_p * 10000ULL / probe_v) : 0ULL;
  if (probe_ip_ma <= pre_ip_ma + 100ULL) {
    OG_MeasureFail(31U, "MEASURE_BAD_STEP");
    return;
  }
  uint32_t expected_dp_x10 = OG_ExpectedProbePowerX10(probe_v);
  uint32_t measured_dp_x10 = (probe_p > pre_p) ? (probe_p - pre_p) : 0U;
  if (expected_dp_x10 == 0U || measured_dp_x10 < (expected_dp_x10 * 70U) / 100U ||
      measured_dp_x10 > (expected_dp_x10 * 130U) / 100U) {
    OG_MeasureFail(39U, "MEASURE_POWER_STEP_INVALID");
    return;
  }
  /* Clamp before unsigned subtraction. A supply rise can mask a real drop,
     so preserve both voltages and identify this method in the result. */
  const bool clamp_zero = probe_v >= pre_v;
  if (!clamp_zero && s_measure.v_max >= pre_v) {
    OG_MeasureFail(31U, "MEASURE_UNSTABLE_DROP");
    return;
  }
  uint64_t delta_i_ma = probe_ip_ma - pre_ip_ma;
  uint64_t delta_v_x100 = clamp_zero ? 0U : pre_v - probe_v;
  /* With the external branch open, the known resistor gives the probe current.
     Still require a plausible measured power step in both modes. */
  bool probe_only = !s_k2_on && s_measure.light_baseline;
  uint64_t resistance_mohm = probe_only ? delta_v_x100 * OG_PROBE_R_MOHM / probe_v :
                                         delta_v_x100 * 10000ULL / delta_i_ma;
  if (resistance_mohm > 2000000ULL) {
    OG_MeasureFail(32U, "MEASURE_OUT_OF_RANGE");
    return;
  }
  s_measure.pre_v_x100 = pre_v;
  s_measure.pre_i_mA = pre_i;
  s_measure.pre_p_x10 = pre_p;
  s_measure.result_r_mohm = (uint32_t)resistance_mohm;
  s_measure.result_valid = true;
  s_measure.previous_r_trip = false;
  s_valid_measure_seq++;
  s_measure.state = OG_MEAS_IDLE;
  if (s_config.baseline_r_mohm == 0U && s_measure.result_r_mohm > 0U) {
    s_config.baseline_r_mohm = s_measure.result_r_mohm;
    if (OG_SaveSettings()) OG_Event(OG_LOG_CODE_CONFIG, "BASELINE_ESTABLISHED", "FIRST_VALID_MEASUREMENT");
    else OG_Event(OG_LOG_CODE_FAULT, "BASELINE_FLASH_SAVE_FAILED", "BASELINE_VOLATILE");
  }
  char fields[OG_TX_FRAME_MAX];
  (void)snprintf(fields, sizeof(fields),
                 "ID=%lu,RESULT=OK,R_MOHM=%lu,BASE_R_MOHM=%lu,V1_X100=%lu,I1_MA=%lu,P1_X10=%lu,V2_X100=%lu,I2_MA=%lu,P2_X10=%lu,N1=%lu,N2=%lu,NP1=%lu,METHOD=%s",
                 (unsigned long)s_measure.id, (unsigned long)s_measure.result_r_mohm,
                 (unsigned long)s_config.baseline_r_mohm,
                 (unsigned long)pre_v, (unsigned long)pre_i, (unsigned long)pre_p,
                 (unsigned long)probe_v, (unsigned long)probe_i, (unsigned long)probe_p,
                 (unsigned long)s_measure.pre_count, (unsigned long)s_measure.probe_count,
                 (unsigned long)s_measure.pre_power_count, clamp_zero ? "CLAMP_ZERO" : (probe_only ? "RATIO" : "DELTA_I"));
  OG_Send(s_measure.request_seq, "MEASURE_RESULT", fields);
  OG_Event(OG_LOG_CODE_MEASURE, "MEASURE_COMPLETE", "OK");
}

static void OG_ResetBaselineSamples(void)
{
  s_measure.pre_count = 0U;
  s_measure.pre_power_count = 0U;
  s_measure.pre_v_sum = 0U;
  s_measure.pre_i_sum = 0U;
  s_measure.pre_p_sum = 0U;
}

static void OG_CollectBaseline(uint32_t now)
{
  const bool power_updated = (s_hlw.data_upd_reg & 0x10U) != 0U;
  if (s_hlw.power_pending || s_measure.light_baseline != OG_LightBaseline()) {
    OG_MeasureFail(37U, "BASELINE_LOAD_CHANGED");
    return;
  }
  if ((s_hlw.data_upd_reg & 0x20U) == 0U || s_hlw.i_reg == 0U) {
    OG_ResetBaselineSamples();
    return;
  }
  if (s_measure.light_baseline && s_measure.pre_count &&
      (now - s_measure.pre_window_ms > OG_BASELINE_WINDOW_MS ||
       s_hlw.current_mA > s_measure.pre_i_mA + 5U || s_hlw.current_mA + 5U < s_measure.pre_i_mA)) {
    OG_ResetBaselineSamples();
  }
  /* Light load may produce a single P update in many seconds. Anchor the V/I
     window to that actual update and average each channel with its own count. */
  if (!power_updated && (!s_measure.light_baseline || !s_measure.pre_count)) return;
  if (!s_measure.pre_count) {
    s_measure.pre_window_ms = now;
    s_measure.pre_i_mA = s_hlw.current_mA;
    s_measure.v_min = s_measure.v_max = s_hlw.voltage_x100;
    s_measure.p_min = s_measure.p_max = s_hlw.power_x10;
  }
  if (s_hlw.voltage_x100 < s_measure.v_min) s_measure.v_min = s_hlw.voltage_x100;
  if (s_hlw.voltage_x100 > s_measure.v_max) s_measure.v_max = s_hlw.voltage_x100;
  s_measure.pre_v_sum += s_hlw.voltage_x100;
  s_measure.pre_i_sum += s_hlw.current_mA;
  s_measure.pre_count++;
  if (power_updated) {
    if (s_hlw.power_x10 < s_measure.p_min) s_measure.p_min = s_hlw.power_x10;
    if (s_hlw.power_x10 > s_measure.p_max) s_measure.p_max = s_hlw.power_x10;
    s_measure.pre_p_sum += s_hlw.power_x10;
    s_measure.pre_power_count++;
  }
  if (s_measure.pre_count < 5U) return;
  uint32_t mean_v = (uint32_t)(s_measure.pre_v_sum / s_measure.pre_count);
  uint32_t mean_p = (uint32_t)(s_measure.pre_p_sum / s_measure.pre_power_count);
  if (!OG_StableRange(s_measure.v_min, s_measure.v_max, mean_v, 1U, 100U) ||
      !OG_StableRange(s_measure.p_min, s_measure.p_max, mean_p, 10U, s_measure.light_baseline ? 10U : 100U)) {
    OG_ResetBaselineSamples();
    return;
  }
  s_measure.pre_v_x100 = mean_v;
  s_measure.pre_i_mA = (uint32_t)(s_measure.pre_i_sum / s_measure.pre_count);
  s_measure.pre_p_x10 = mean_p;
  /* Check again at the actual edge, after the possibly long baseline wait. */
  if (s_probe_last_off_ms != 0U && now - s_probe_last_off_ms < OG_PROBE_MIN_OFF_MS) {
    OG_MeasureFail(36U, "PROBE_COOLDOWN");
    return;
  }
  if (OG_ProbeWouldExceedPowerTrip()) {
    OG_MeasureFail(38U, "PROBE_POWER_INTERLOCK");
    return;
  }
  if (s_temp_valid && s_config.temp_trip_x10 > 0U &&
      s_temp_reading.temp_x10 >= (int16_t)s_config.temp_trip_x10) {
    OG_MeasureFail(45U, "TEMP_TRIP_ABORT");
    return;
  }
  s_measure.state = OG_MEAS_PROBE_SETTLE;
  OG_SetRelayK1(true);
  s_measure.probe_started_ms = HAL_GetTick();
}

static void OG_CollectProbe(void)
{
  typedef struct { uint32_t v, i, p; } ProbeSample;
  /* probe_count is reset for each request. Never reuse a previous pulse. */
  static ProbeSample window[OG_PROBE_SAMPLES];
  if (s_measure.probe_count == OG_PROBE_SAMPLES) {
    memmove(window, window + 1, sizeof(window) - sizeof(window[0]));
  } else {
    s_measure.probe_count++;
  }
  window[s_measure.probe_count - 1U] = (ProbeSample){
    s_hlw.voltage_x100, s_hlw.current_mA, s_hlw.power_x10
  };
  s_measure.probe_v_sum = s_measure.probe_i_sum = s_measure.probe_p_sum = 0U;
  s_measure.v_min = s_measure.v_max = window[0].v;
  s_measure.p_min = s_measure.p_max = window[0].p;
  for (uint32_t n = 0U; n < s_measure.probe_count; ++n) {
    const ProbeSample sample = window[n];
    s_measure.probe_v_sum += sample.v;
    s_measure.probe_i_sum += sample.i;
    s_measure.probe_p_sum += sample.p;
    if (sample.v < s_measure.v_min) s_measure.v_min = sample.v;
    if (sample.v > s_measure.v_max) s_measure.v_max = sample.v;
    if (sample.p < s_measure.p_min) s_measure.p_min = sample.p;
    if (sample.p > s_measure.p_max) s_measure.p_max = sample.p;
  }
  if (s_measure.probe_count < OG_PROBE_SAMPLES) return;
  uint32_t mean_v = (uint32_t)(s_measure.probe_v_sum / OG_PROBE_SAMPLES);
  uint32_t mean_p = (uint32_t)(s_measure.probe_p_sum / OG_PROBE_SAMPLES);
  if (OG_StableRange(s_measure.v_min, s_measure.v_max, mean_v, 1U, 100U) &&
      OG_StableRange(s_measure.p_min, s_measure.p_max, mean_p, 10U, 100U)) {
    OG_EvaluateProbeWindow();
  }
}

static void OG_MeasureTick(uint32_t now)
{
  const uint32_t limit_ms = s_measure.state == OG_MEAS_FINISH ? OG_MANUAL_K1_MAX_MS : OG_PROBE_MAX_MS;
  if (s_k1_on && (now - s_measure.probe_started_ms >= limit_ms)) {
    OG_SetRelayK1(false);
    s_probe_last_off_ms = now;
    if (s_measure.state != OG_MEAS_PROBE_COLLECT) OG_MeasureFail(33U, "PROBE_TIMEOUT");
    else OG_MeasureFail(33U, "MEASURE_STABILITY_TIMEOUT");
    return;
  }
  if (s_measure.state == OG_MEAS_IDLE) return;
  if (s_measure.state == OG_MEAS_PRE_COLLECT &&
      now - s_measure.started_ms > (s_measure.light_baseline ? OG_LIGHT_BASELINE_MS : OG_MEASURE_PRE_TIMEOUT)) {
    OG_MeasureFail(34U, "BASELINE_TIMEOUT");
    return;
  }
  if (OG_MeterError(&s_hlw, now) != NULL) {
    OG_MeasureFail(35U, "METER_LOST_DURING_MEASURE");
    return;
  }
  if (s_hlw.frame_ok_cnt == s_measure.last_frame_count) return;
  s_measure.last_frame_count = s_hlw.frame_ok_cnt;
  if (s_measure.state == OG_MEAS_PRE_COLLECT) {
    OG_CollectBaseline(now);
    return;
  }
  /* Count only frames with V, I and P updates. Protection runs during settling. */
  if ((s_hlw.data_upd_reg & 0x70U) != 0x70U || s_hlw.i_reg == 0U) return;
  if (s_measure.state == OG_MEAS_PROBE_SETTLE) {
    /* Count the first fresh frame after settling, never a pre-settle reading. */
    if (s_hlw.last_rx_tick - s_measure.probe_started_ms < OG_PROBE_SETTLE_MS) return;
    s_measure.state = OG_MEAS_PROBE_COLLECT;
  }
  if (s_measure.state == OG_MEAS_PROBE_COLLECT) OG_CollectProbe();
}

static void OG_StartMeasure(uint16_t seq)
{
  uint32_t now = HAL_GetTick();
  bool latched_resistance_recheck = s_fault_latched && s_latched_fault_code == 12U && !s_k2_on;
  if (s_boot_state != OG_BOOT_READY && !(s_boot_state == OG_BOOT_DEGRADED && latched_resistance_recheck)) {
    OG_Send(seq, "NACK", "CODE=NOT_READY");
    return;
  }
  if (s_measure.state != OG_MEAS_IDLE || s_k1_on) {
    OG_Send(seq, "NACK", "CODE=BUSY");
    return;
  }
  if (s_fault_latched && !(s_latched_fault_code == 12U && !s_k2_on)) {
    OG_Send(seq, "NACK", "CODE=FAULT_LATCHED");
    return;
  }
  if (!OG_MeterReady(&s_hlw, now)) {
    OG_Send(seq, "NACK", "CODE=METER_FAULT");
    return;
  }
  if (OG_ProbeWouldExceedPowerTrip()) {
    OG_Send(seq, "NACK", "CODE=PROBE_POWER_INTERLOCK");
    return;
  }
  if (s_probe_last_off_ms != 0U && (now - s_probe_last_off_ms) < OG_PROBE_MIN_OFF_MS) {
    OG_Send(seq, "NACK", "CODE=PROBE_COOLDOWN");
    return;
  }
  OG_MeasureReset(now, seq);
  char response[64];
  (void)snprintf(response, sizeof(response), "CMD=RUN_MEASURE,STATE=QUEUED,PRE_MS=%lu",
                 (unsigned long)(s_measure.light_baseline ? OG_LIGHT_BASELINE_MS : OG_MEASURE_PRE_TIMEOUT));
  OG_Send(seq, "ACK", response);
}

static void OG_SendConfig(uint16_t seq)
{
  char fields[OG_TX_FRAME_MAX];
  (void)snprintf(fields, sizeof(fields),
                 "CHECK_ENABLED=%u,PERIOD_MIN=%u,LOCAL_MIN=%u,WEEK_MASK=%u,POWER_WARN_W=%u,POWER_TRIP_W=%u,TEMP_WARN_X10=%u,TEMP_TRIP_X10=%u,"
                 "BASE_R_MOHM=%lu,R_TRIP_MOHM=%u,DELTA_TRIP_MOHM=%u",
                 (unsigned)s_config.check_enabled, (unsigned)s_config.period_min, (unsigned)s_config.local_minute,
                 (unsigned)s_config.week_mask, (unsigned)s_config.power_warn_w,
                 (unsigned)s_config.power_trip_w, (unsigned)s_config.temp_warn_x10,
                 (unsigned)s_config.temp_trip_x10, (unsigned long)s_config.baseline_r_mohm,
                 (unsigned)OG_R_TRIP_MOHM, (unsigned)s_config.delta_trip_mohm);
  OG_Send(seq, "CONFIG", fields);
}

static bool OG_SetConfig(char *fields)
{
  if (s_k1_on || s_measure.state != OG_MEAS_IDLE) return false;
  char value[24];
  uint32_t number;
  OG_Config next = s_config;
  if (OG_GetField(fields, "CHECK_ENABLED", value, sizeof(value))) {
    if (!OG_ParseU32(value, 0U, 1U, &number)) return false;
    next.check_enabled = (uint8_t)number;
  }
  if (OG_GetField(fields, "PERIOD_MIN", value, sizeof(value))) {
    if (!OG_ParseU32(value, 0U, 10080U, &number)) return false;
    next.period_min = (uint16_t)number;
  }
  if (OG_GetField(fields, "LOCAL_MIN", value, sizeof(value))) {
    if (!OG_ParseU32(value, 0U, 1439U, &number)) return false;
    next.local_minute = (uint16_t)number;
  }
  if (OG_GetField(fields, "WEEK_MASK", value, sizeof(value))) {
    if (!OG_ParseU32(value, 0U, 127U, &number)) return false;
    next.week_mask = (uint8_t)number;
  }
  if (OG_GetField(fields, "POWER_WARN_W", value, sizeof(value))) {
    if (!OG_ParseU32(value, 0U, 5000U, &number)) return false;
    next.power_warn_w = (uint16_t)number;
  }
  if (OG_GetField(fields, "POWER_TRIP_W", value, sizeof(value))) {
    if (!OG_ParseU32(value, 0U, 5000U, &number)) return false;
    next.power_trip_w = (uint16_t)number;
  }
  if (OG_GetField(fields, "TEMP_WARN_X10", value, sizeof(value))) {
    if (!OG_ParseU32(value, 0U, 1500U, &number)) return false;
    next.temp_warn_x10 = (uint16_t)number;
  }
  if (OG_GetField(fields, "TEMP_TRIP_X10", value, sizeof(value))) {
    if (!OG_ParseU32(value, 0U, 1500U, &number)) return false;
    next.temp_trip_x10 = (uint16_t)number;
  }
  if ((next.power_warn_w > 0U && next.power_trip_w > 0U && next.power_trip_w < next.power_warn_w) ||
      (next.temp_warn_x10 > 0U && next.temp_trip_x10 > 0U && next.temp_trip_x10 < next.temp_warn_x10)) return false;
  if (s_fault_latched &&
      ((s_latched_fault_code == 10U && next.power_trip_w == 0U) ||
       (s_latched_fault_code == 11U && next.temp_trip_x10 == 0U))) return false;
  OG_Config old = s_config;
  s_config = next;
  if (!OG_SaveSettings()) {
    s_config = old;
    return false;
  }
  s_next_measure_ms = (next.check_enabled != 0U && next.period_min > 0U) ?
                      HAL_GetTick() + ((uint32_t)next.period_min * 60000U) : 0U;
  OG_Event(OG_LOG_CODE_CONFIG, "CONFIG_UPDATED", "FLASH_CRC_OK");
  return true;
}

static void OG_SetOutput(uint16_t seq, char *fields)
{
  char device[12];
  char value[12];
  bool direct_key = false;
  if (OG_GetField(fields, "K1", value, sizeof(value))) {
    (void)strcpy(device, "K1");
    direct_key = true;
  } else if (OG_GetField(fields, "K2", value, sizeof(value))) {
    (void)strcpy(device, "K2");
    direct_key = true;
  } else if (!OG_GetField(fields, "DEVICE", device, sizeof(device)) ||
             !OG_GetField(fields, "VALUE", value, sizeof(value))) {
    OG_Send(seq, "NACK", "CODE=BAD_ARGUMENT");
    return;
  }
  bool on;
  if (strcmp(value, "1") == 0 || strcmp(value, "ON") == 0) on = true;
  else if (strcmp(value, "0") == 0 || strcmp(value, "OFF") == 0) on = false;
  else { OG_Send(seq, "NACK", "CODE=BAD_VALUE"); return; }
  if (strcmp(device, "K1") == 0) {
    uint32_t now = HAL_GetTick();
    if (on) {
      if (s_boot_state != OG_BOOT_READY || !OG_MeterReady(&s_hlw, now) || s_fault_latched) {
        OG_Send(seq, "NACK", "CODE=SAFETY_INTERLOCK");
        return;
      }
      if (OG_ProbeWouldExceedPowerTrip()) {
        OG_Send(seq, "NACK", "CODE=PROBE_POWER_INTERLOCK");
        return;
      }
      if (s_k1_on || s_measure.state != OG_MEAS_IDLE ||
          (s_probe_last_off_ms != 0U && now - s_probe_last_off_ms < OG_PROBE_MIN_OFF_MS)) {
        OG_Send(seq, "NACK", "CODE=PROBE_BUSY_OR_COOLDOWN");
        return;
      }
      OG_SetRelayK1(true);
      s_measure.probe_started_ms = now;
      s_measure.state = OG_MEAS_FINISH;
      s_measure.request_seq = 0xFFFFU;
    } else {
      if (s_measure.state != OG_MEAS_IDLE) OG_MeasureFail(46U, "MEASURE_CANCELLED_K1_OFF");
      else {
        if (s_k1_on) s_probe_last_off_ms = now;
        OG_SetRelayK1(false);
      }
    }
  } else if (strcmp(device, "K2") == 0) {
    bool power_trip_active = s_config.power_trip_w > 0U &&
                             s_hlw.power_x10 >= (uint32_t)s_config.power_trip_w * 10U;
    bool temperature_trip_active = s_temp_valid && s_config.temp_trip_x10 > 0U &&
                                   s_temp_reading.temp_x10 >= (int16_t)s_config.temp_trip_x10;
    if (on && (s_measure.state != OG_MEAS_IDLE || !OG_MeterReady(&s_hlw, HAL_GetTick()) || s_fault_latched ||
               s_boot_state != OG_BOOT_READY || power_trip_active || temperature_trip_active ||
               OG_ResistanceTrip())) {
      OG_Send(seq, "NACK", "CODE=SAFETY_INTERLOCK");
      return;
    }
    if (!on && (s_k1_on || s_measure.state != OG_MEAS_IDLE)) {
      OG_MeasureFail(41U, "MEASURE_CANCELLED_K2_OFF");
    }
    OG_SetRelayK2(on);
  } else if (strcmp(device, "BUZZER") == 0) {
    OG_SetBuzzer(on);
  } else if (strcmp(device, "LED_G") == 0) {
    OG_SetLeds(on, HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_4) == GPIO_PIN_SET,
               HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_5) == GPIO_PIN_SET);
  } else if (strcmp(device, "LED_Y") == 0) {
    OG_SetLeds(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_3) == GPIO_PIN_SET, on,
               HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_5) == GPIO_PIN_SET);
  } else if (strcmp(device, "LED_R") == 0) {
    OG_SetLeds(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_3) == GPIO_PIN_SET,
               HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_4) == GPIO_PIN_SET, on);
  } else {
    OG_Send(seq, "NACK", "CODE=UNKNOWN_DEVICE");
    return;
  }
  char response[128];
  (void)direct_key;
  (void)snprintf(response, sizeof(response),
                 "RESULT=OK,K1=%u,K2=%u,K1_MAX_MS=%u,LED_G=%u,LED_Y=%u,LED_R=%u,BUZZER=%u,FB=GPIO_COMMAND_ONLY",
                 s_k1_on ? 1U : 0U, s_k2_on ? 1U : 0U,
                 OG_MANUAL_K1_MAX_MS,
                 HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_3) == GPIO_PIN_SET ? 1U : 0U,
                 HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_4) == GPIO_PIN_SET ? 1U : 0U,
                 HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_5) == GPIO_PIN_SET ? 1U : 0U,
                 HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_0) == GPIO_PIN_RESET ? 1U : 0U);
  OG_Send(seq, "ACK", response);
  OG_Event(OG_LOG_CODE_OUTPUT, "OUTPUT_SET", response);
}

static void OG_ClearFault(uint16_t seq)
{
  uint32_t now = HAL_GetTick();
  if (!s_fault_latched) {
    OG_Send(seq, "ACK", "RESULT=NO_FAULT,K2=0");
    return;
  }
  if (s_k1_on || s_measure.state != OG_MEAS_IDLE) {
    OG_Send(seq, "NACK", "CODE=BUSY");
    return;
  }
  if (!OG_MeterReady(&s_hlw, now) || s_boot_frame_count < 3U) {
    OG_Send(seq, "NACK", "CODE=METER_NOT_RECOVERED");
    return;
  }
  if ((s_latched_fault_code == 2U || s_latched_fault_code == 3U) && !s_temp_valid) {
    OG_Send(seq, "NACK", "CODE=TEMP_NOT_RECOVERED");
    return;
  }
  if ((s_latched_fault_code == 10U && s_config.power_trip_w > 0U &&
       s_hlw.power_x10 >= (uint32_t)s_config.power_trip_w * 10U) ||
      (s_latched_fault_code == 11U && (!s_temp_valid ||
       (s_config.temp_trip_x10 > 0U && s_temp_reading.temp_x10 >= (int16_t)s_config.temp_trip_x10))) ||
      (s_latched_fault_code == 12U && (s_valid_measure_seq <= s_fault_measure_seq ||
       s_config.baseline_r_mohm == 0U || !s_measure.result_valid ||
       s_measure.error != 0U || OG_ResistanceTrip()))) {
    OG_Send(seq, "NACK", "CODE=FAULT_STILL_ACTIVE");
    return;
  }
  if (s_latched_fault_code != 0U && s_latched_fault_code != 1U && s_latched_fault_code != 2U &&
      s_latched_fault_code != 3U && s_latched_fault_code != 10U && s_latched_fault_code != 11U &&
      s_latched_fault_code != 12U) {
    OG_Send(seq, "NACK", "CODE=FAULT_CLEAR_UNSUPPORTED");
    return;
  }

  uint16_t previous_latch = s_latched_fault_code;
  OG_SetRelayK1(false);
  OG_SetRelayK2(false);
  s_fault_latched = false;
  s_fault_code = 0U;
  s_latched_fault_code = 0U;
  if (!OG_SaveSettings()) {
    s_fault_latched = true;
    s_fault_code = previous_latch;
    s_latched_fault_code = previous_latch;
    OG_Send(seq, "NACK", "CODE=FAULT_CLEAR_PERSIST_FAILED");
    return;
  }
  s_boot_state = OG_BOOT_READY;
  OG_Send(seq, "ACK", "RESULT=OK,FAULT=0,K2=0,REARM_REQUIRED=1");
  OG_Event(OG_LOG_CODE_READY, "FAULT_CLEARED", "K2_HELD_OFF_REARM_REQUIRED");
}

static uint32_t OG_ParseDateDay(uint32_t local_epoch, uint16_t *minute_of_day)
{
  uint32_t day = local_epoch / 86400U;
  uint32_t second = local_epoch % 86400U;
  if (minute_of_day != NULL) *minute_of_day = (uint16_t)(second / 60U);
  return day;
}

static void OG_ScheduleTick(uint32_t now)
{
  if (s_boot_state != OG_BOOT_READY || s_config.check_enabled == 0U) return;
  if (s_config.period_min > 0U && (s_next_measure_ms == 0U || (int32_t)(now - s_next_measure_ms) >= 0)) {
    if (!s_fault_latched && s_measure.state == OG_MEAS_IDLE && !s_k1_on) OG_StartMeasure(0xFFFFU);
    s_next_measure_ms = now + (uint32_t)s_config.period_min * 60000U;
  }
  if (!s_time_valid) return;
  uint32_t utc = OG_UtcNow(now);
  int64_t local_signed = (int64_t)utc + ((int64_t)s_tz_min * 60LL);
  if (local_signed < 0 || local_signed > UINT32_MAX) return;
  uint16_t minute;
  uint32_t day = OG_ParseDateDay((uint32_t)local_signed, &minute);
  if (minute == s_config.local_minute && (s_last_calendar_day != (int32_t)day) &&
      ((s_config.week_mask & (uint8_t)(1U << ((day + 4U) % 7U))) != 0U)) {
    s_last_calendar_day = (int32_t)day;
    if (!s_fault_latched && s_measure.state == OG_MEAS_IDLE && !s_k1_on) OG_StartMeasure(0xFFFFU);
    OG_Event(OG_LOG_CODE_SCHEDULE, "SCHEDULE_TRIGGER", "LOCAL_TIME");
  }
}

static void OG_HandleGetLog(uint16_t seq, char *fields)
{
  uint32_t from = 0U;
  uint32_t count = 8U;
  char value[24];
  if (OG_GetField(fields, "FROM", value, sizeof(value)) && !OG_ParseU32(value, 0U, UINT32_MAX, &from)) {
    OG_Send(seq, "NACK", "CODE=BAD_FROM");
    return;
  }
  if (OG_GetField(fields, "COUNT", value, sizeof(value)) && !OG_ParseU32(value, 1U, 8U, &count)) {
    OG_Send(seq, "NACK", "CODE=BAD_COUNT");
    return;
  }
  uint32_t start = (uint32_t)(uintptr_t)__og_log_start__;
  uint32_t end = (uint32_t)(uintptr_t)__og_log_end__;
  uint32_t max_id = 0U;
  for (uint32_t address = start; address + OG_LOG_RECORD_SIZE <= end; address += OG_LOG_RECORD_SIZE) {
    const OG_LogRecord *record = (const OG_LogRecord *)(uintptr_t)address;
    if (OG_LogRecordValid(record) && record->sequence > max_id) max_id = record->sequence;
  }
  uint32_t sent = 0U;
  uint32_t cursor = (from == 0U) ? 0U : (from - 1U);
  while (sent < count) {
    const OG_LogRecord *record = NULL;
    uint32_t smallest_id = UINT32_MAX;
    for (uint32_t address = start; address + OG_LOG_RECORD_SIZE <= end; address += OG_LOG_RECORD_SIZE) {
      const OG_LogRecord *candidate = (const OG_LogRecord *)(uintptr_t)address;
      if (OG_LogRecordValid(candidate) && candidate->sequence >= from && candidate->sequence > cursor &&
          candidate->sequence < smallest_id) {
        record = candidate;
        smallest_id = candidate->sequence;
      }
    }
    if (record == NULL) break;
    char log_fields[OG_TX_FRAME_MAX];
    (void)snprintf(log_fields, sizeof(log_fields),
                   "ID=%lu,UTC=%lu,CODE=%u,FLAGS=%u,V_X100=%lu,I_MA=%lu,P_X10=%lu,T_X10=%d,R_MOHM=%lu",
                   (unsigned long)record->sequence, (unsigned long)record->utc, (unsigned)record->code,
                   (unsigned)record->flags, (unsigned long)record->voltage_x100,
                   (unsigned long)record->current_mA, (unsigned long)record->power_x10,
                   (int)record->temp_x10, (unsigned long)record->extra);
    OG_Send(seq, "LOG", log_fields);
    cursor = record->sequence;
    sent++;
  }
  char page[64];
  uint32_t next_from = (cursor == UINT32_MAX) ? UINT32_MAX : cursor + 1U;
  (void)snprintf(page, sizeof(page), "COUNT=%lu,MORE=%u,NEXT_FROM=%lu",
                 (unsigned long)sent, (cursor < max_id) ? 1U : 0U, (unsigned long)next_from);
  OG_Send(seq, "LOG", page);
}

static void OG_HandleCommand(char *line)
{
  if (line[0] != '@') return;
  char *star = strchr(line, '*');
  if (star == NULL || strlen(star + 1) < 4U) return;
  uint16_t received_crc;
  if (!OG_ParseHex4(star + 1, &received_crc)) return;
  uint16_t actual_crc = OG_Crc16((const uint8_t *)(line + 1), (uint16_t)(star - (line + 1)));
  if (actual_crc != received_crc) {
    s_rx_errors++;
    return;
  }
  *star = '\0';
  char *cursor = line + 1;
  char *version = cursor;
  char *comma = strchr(cursor, ',');
  if (comma == NULL) return;
  *comma++ = '\0';
  if (strcmp(version, "OG1") != 0) return;
  char *seq_text = comma;
  comma = strchr(seq_text, ',');
  if (comma == NULL) return;
  *comma++ = '\0';
  uint16_t seq;
  if (strlen(seq_text) != 4U || !OG_ParseHex4(seq_text, &seq)) return;
  char *type = comma;
  char *fields = strchr(type, ',');
  if (fields != NULL) *fields++ = '\0';
  if (fields == NULL) fields = (char *)"";

  if (strcmp(type, "PING") == 0) OG_Send(seq, "PONG", "DEVICE=OUTLETGUARD,VERSION=1.0");
  else if (strcmp(type, "GET_STATUS") == 0) {
    OG_Send(seq, "ACK", "CMD=GET_STATUS");
    OG_SendStatus(seq);
  }
  else if (strcmp(type, "GET_CONFIG") == 0) {
    OG_Send(seq, "ACK", "CMD=GET_CONFIG");
    OG_SendConfig(seq);
  }
  else if (strcmp(type, "GET_LOG") == 0) {
    OG_Send(seq, "ACK", "CMD=GET_LOG");
    OG_HandleGetLog(seq, fields);
  }
  else if (strcmp(type, "RUN_MEASURE") == 0) OG_StartMeasure(seq);
  else if (strcmp(type, "SET_OUTPUT") == 0) OG_SetOutput(seq, fields);
  else if (strcmp(type, "SET_CONFIG") == 0) {
    if (OG_SetConfig(fields)) { OG_Send(seq, "ACK", "CMD=SET_CONFIG,STORE=FLASH"); OG_SendConfig(0xFFFFU); }
    else OG_Send(seq, "NACK", "CODE=CONFIG_RANGE");
  } else if (strcmp(type, "SET_TIME") == 0) {
    char value[24];
    uint32_t epoch;
    int32_t tz;
    if (!OG_GetField(fields, "UTC", value, sizeof(value)) || !OG_ParseU32(value, 1U, UINT32_MAX, &epoch) ||
        !OG_GetField(fields, "TZ_MIN", value, sizeof(value)) || !OG_ParseS32(value, -720, 840, &tz)) {
      OG_Send(seq, "NACK", "CODE=BAD_TIME");
    } else {
      s_utc_base = epoch;
      s_utc_tick_base = HAL_GetTick();
      s_tz_min = (int16_t)tz;
      s_time_valid = true;
      s_next_measure_ms = (s_config.check_enabled != 0U && s_config.period_min > 0U) ?
                          HAL_GetTick() + ((uint32_t)s_config.period_min * 60000U) : 0U;
      OG_Send(seq, "ACK", "CMD=SET_TIME,TIME_VALID=1");
      OG_Event(OG_LOG_CODE_TIME, "TIME_SET", "FROM_CLIENT");
    }
  } else if (strcmp(type, "CLEAR_FAULT") == 0) OG_ClearFault(seq);
  else OG_Send(seq, "NACK", "CODE=UNKNOWN_COMMAND");
}

static void OG_ProcessRx(void)
{
  while (s_rx_tail != s_rx_head) {
    uint8_t ch = s_rx_ring[s_rx_tail];
    s_rx_tail = (uint16_t)((s_rx_tail + 1U) % OG_RX_RING_SIZE);
    if (ch == '\n') {
      if (!s_line_drop && s_line_len > 0U) {
        if (s_line_len > 0U && s_line[s_line_len - 1U] == '\r') s_line_len--;
        s_line[s_line_len] = '\0';
        OG_HandleCommand(s_line);
      }
      s_line_len = 0U;
      s_line_drop = false;
    } else if (!s_line_drop) {
      if (s_line_len >= OG_LINE_MAX) s_line_drop = true;
      else s_line[s_line_len++] = (char)ch;
    }
  }
  if (s_rx_overflow) {
    s_rx_overflow = false;
    s_line_len = 0U;
    s_line_drop = true;
    s_rx_errors++;
  }
}

static void OG_BootTick(uint32_t now)
{
  uint32_t age = now - s_boot_ms;
  if (age < 500U) OG_SetLeds(true, true, true);
  else {
    OG_SetLeds(false, false, false);
    if (!s_led_test_reported) {
      s_led_test_reported = true;
      OG_Event(OG_LOG_CODE_BOOT, "MODULE_RESULT", "MODULE=LED,RESULT=SEQUENCE_ISSUED");
    }
  }
  if (age >= 650U && age < 750U) OG_SetBuzzer(true);
  else if (age >= 750U && age < 900U) OG_SetBuzzer(false);
  else if (age >= 900U && age < 1150U) OG_SetBuzzer(true);
  else if (age >= 1150U) {
    OG_SetBuzzer(false);
    if (!s_buzzer_test_reported) {
      s_buzzer_test_reported = true;
      OG_Event(OG_LOG_CODE_BOOT, "MODULE_RESULT", "MODULE=BUZZER,RESULT=2_DURATION_PULSES_ISSUED");
    }
  }
  if (age >= 1200U && s_boot_state == OG_BOOT_SELF_TEST) {
    s_boot_state = OG_BOOT_WAIT_METER;
    OG_Event(OG_LOG_CODE_BOOT, "BOOT_SELF_TEST_DONE", "METER_CHECK");
  }
  if (!OG_MeterReady(&s_hlw, now)) {
    s_boot_frame_count = 0U;
    s_meter_recovered_reported = false;
  } else if (s_hlw.frame_ok_cnt != s_boot_last_frame) {
    s_boot_last_frame = s_hlw.frame_ok_cnt;
    if (s_boot_frame_count < 3U) s_boot_frame_count++;
    if (!s_meter_reported) {
      s_meter_reported = true;
      OG_Event(OG_LOG_CODE_BOOT, "MODULE_RESULT", "MODULE=METER,RESULT=VALID_FRAMES");
    }
  }
  if (s_boot_state == OG_BOOT_WAIT_METER && s_boot_frame_count >= 3U) {
    if (s_fault_latched) {
      s_boot_state = OG_BOOT_DEGRADED;
      OG_SetRelayK2(false);
      OG_SetLeds(false, false, true);
      OG_Event(OG_LOG_CODE_FAULT, "BOOT_READY_WITH_LATCH", "CLEAR_FAULT_REQUIRED_K2_OFF");
    } else {
      s_boot_state = OG_BOOT_READY;
      s_fault_code = 0U;
      s_latched_fault_code = 0U;
      OG_SetRelayK2(true);
      OG_SetLeds(true, false, false);
      OG_Event(OG_LOG_CODE_READY, "BOOT_READY", "K2_ON_METER_OK");
    }
  } else if (s_boot_state == OG_BOOT_WAIT_METER && age >= OG_METER_BOOT_TIMEOUT &&
             (!HLW8032_IsLightLoad(&s_hlw) || age >= HLW8032_LIGHT_POWER_TIMEOUT_MS)) {
    s_boot_state = OG_BOOT_DEGRADED;
    if (!s_fault_latched) OG_LatchFault(1U);
    OG_SetRelayK2(false);
    OG_SetLeds(false, false, true);
    OG_Event(OG_LOG_CODE_BOOT, "MODULE_RESULT", "MODULE=METER,RESULT=TIMEOUT");
    OG_Event(OG_LOG_CODE_FAULT, "BOOT_METER_FAULT", "K2_HELD_OFF");
  }
  if (s_boot_state == OG_BOOT_DEGRADED && s_boot_frame_count >= 3U &&
      !s_meter_recovered_reported) {
    s_meter_recovered_reported = true;
    OG_Event(OG_LOG_CODE_READY, "METER_RECOVERED_WAITING_ACK", "CLEAR_FAULT_REQUIRED_K2_OFF");
  }
}

static void OG_TemperatureTick(uint32_t now)
{
  if ((now - s_last_temp_ms) < OG_TEMP_POLL_MS || s_k1_on) return;
  s_last_temp_ms = now;
  NTA8A01_Reading_t reading;
  NTA8A01_Status_t status = NTA8A01_ReadTemp(s_temperature_uart, NTA8A01_DEFAULT_ADDR, 100U, &reading);
  s_temp_reading = reading;
  s_temp_valid = status == NTA8A01_OK;
  if (status == NTA8A01_ERR_PROBE_OPEN) {
    if (s_fault_code != 3U) {
      OG_Event(OG_LOG_CODE_FAULT, "TEMP_PROBE_OPEN", "TEMP_INVALID");
      OG_Event(OG_LOG_CODE_BOOT, "MODULE_RESULT", "MODULE=TEMP,RESULT=PROBE_OPEN");
    }
    s_fault_code = 3U;
  } else if (status != NTA8A01_OK && s_fault_code != 2U) {
    OG_Event(OG_LOG_CODE_FAULT, "TEMP_SENSOR_FAULT", NTA8A01_StatusStr(status));
    s_fault_code = 2U;
    char detail[64];
    (void)snprintf(detail, sizeof(detail), "MODULE=TEMP,RESULT=%s", NTA8A01_StatusStr(status));
    OG_Event(OG_LOG_CODE_BOOT, "MODULE_RESULT", detail);
  } else if (status == NTA8A01_OK && !s_temp_reported) {
    s_temp_reported = true;
    if (s_fault_code == 2U || s_fault_code == 3U) {
      s_fault_code = 0U;
      OG_Event(OG_LOG_CODE_READY, "TEMP_RECOVERED", "TEMP=OK");
    }
    OG_Event(OG_LOG_CODE_BOOT, "MODULE_RESULT", "MODULE=TEMP,RESULT=OK");
  } else if (status == NTA8A01_OK && (s_fault_code == 2U || s_fault_code == 3U)) {
    s_fault_code = 0U;
    OG_Event(OG_LOG_CODE_READY, "TEMP_RECOVERED", "TEMP=OK");
  }
}

static void OG_ProtectionTick(uint32_t now)
{
  const char *meter_error = OG_MeterError(&s_hlw, now);
  if (s_k2_on && meter_error != NULL) {
    if (s_measure.state != OG_MEAS_IDLE || s_k1_on) OG_MeasureFail(42U, "METER_LOST_ABORT");
    else OG_SetRelayK1(false);
    OG_SetRelayK2(false);
    OG_LatchFault(1U);
    s_boot_state = OG_BOOT_DEGRADED;
    s_boot_frame_count = 0U;
    s_meter_recovered_reported = false;
    OG_SetLeds(false, false, true);
    OG_Event(OG_LOG_CODE_FAULT, "METER_LOST_K2_OFF", meter_error);
  }
  if (s_k2_on && s_config.power_trip_w > 0U && s_hlw.power_x10 >= (uint32_t)s_config.power_trip_w * 10U) {
    if (s_measure.state != OG_MEAS_IDLE || s_k1_on) OG_MeasureFail(43U, "POWER_TRIP_ABORT");
    else OG_SetRelayK1(false);
    OG_SetRelayK2(false);
    OG_LatchFault(10U);
    OG_SetLeds(false, false, true);
    OG_Event(OG_LOG_CODE_FAULT, "POWER_TRIP", "K2_OFF_LATCHED");
  }
  if (s_k2_on && OG_ResistanceTrip()) {
    if (s_measure.state != OG_MEAS_IDLE || s_k1_on) OG_MeasureFail(44U, "HIGH_DELTA_R_ABORT");
    else OG_SetRelayK1(false);
    OG_SetRelayK2(false);
    OG_LatchFault(12U);
    s_fault_measure_seq = s_valid_measure_seq;
    OG_SetLeds(false, false, true);
    OG_SetBuzzer(true);
    OG_Event(OG_LOG_CODE_FAULT, "HIGH_DELTA_R", "K2_OFF_LATCHED");
  }
  if (s_k2_on && s_temp_valid && s_config.temp_trip_x10 > 0U && s_temp_reading.temp_x10 >= (int16_t)s_config.temp_trip_x10) {
    if (s_measure.state != OG_MEAS_IDLE || s_k1_on) OG_MeasureFail(45U, "TEMP_TRIP_ABORT");
    else OG_SetRelayK1(false);
    OG_SetRelayK2(false);
    OG_LatchFault(11U);
    OG_SetLeds(false, false, true);
    OG_SetBuzzer(true);
    OG_Event(OG_LOG_CODE_FAULT, "TEMP_TRIP", "K2_OFF_LATCHED");
  }
  if (s_fault_latched) return;
  if (s_temp_valid && s_config.temp_warn_x10 > 0U && s_temp_reading.temp_x10 >= (int16_t)s_config.temp_warn_x10) OG_SetLeds(false, true, false);
  else if (s_hlw.power_x10 >= (uint32_t)s_config.power_warn_w * 10U && s_config.power_warn_w > 0U) OG_SetLeds(false, true, false);
  else if (s_measure.result_r_mohm > 0U && s_config.baseline_r_mohm > 0U &&
           s_measure.result_r_mohm >= s_config.baseline_r_mohm + s_config.delta_warn_mohm) OG_SetLeds(false, true, false);
  else if (s_k2_on) OG_SetLeds(true, false, false);
  else OG_SetLeds(false, false, false);
}

void OG_Init(UART_HandleTypeDef *console_uart, UART_HandleTypeDef *temperature_uart)
{
  s_console_uart = console_uart;
  s_temperature_uart = temperature_uart;
  s_boot_ms = HAL_GetTick();
  s_boot_state = OG_BOOT_SELF_TEST;
  s_config.period_min = 0U;
  s_config.check_enabled = 0U;
  s_config.local_minute = 180U;
  s_config.week_mask = 0x7FU;
  s_config.power_warn_w = 0U;
  s_config.power_trip_w = 0U;
  s_config.temp_warn_x10 = 650U;
  s_config.temp_trip_x10 = 800U;
  s_config.baseline_r_mohm = 0U;
  s_config.delta_warn_mohm = 250U;
  s_config.delta_trip_mohm = OG_DELTA_TRIP_MOHM;
  s_temp_valid = false;
  s_temp_reading.status = NTA8A01_ERR_TIMEOUT;
  s_time_valid = false;
  s_tz_min = 0;
  s_last_calendar_day = -1;
  s_probe_last_off_ms = 0U;
  s_log_pending_head = 0U;
  s_log_pending_tail = 0U;
  s_meter_reported = false;
  s_temp_reported = false;
  s_led_test_reported = false;
  s_buzzer_test_reported = false;
  s_meter_recovered_reported = false;
  OG_SetRelayK1(false);
  OG_SetRelayK2(false);
  OG_SetBuzzer(false);
  OG_SetLeds(false, false, false);
  OG_LogInit();
  OG_LoadSettings();
  (void)HAL_UART_Receive_IT(s_console_uart, &s_rx_byte, 1U);
  OG_Event(OG_LOG_CODE_BOOT, "BOOT_BEGIN", "HOST_V1");
  OG_Event(OG_LOG_CODE_BOOT, "MODULE_RESULT",
           (s_settings_seq > 0U) ? "MODULE=CONFIG,RESULT=FLASH_CRC_OK" : "MODULE=CONFIG,RESULT=DEFAULTS_VOLATILE");
}

void OG_Tick(void)
{
  HLW8032_Process();
  HLW8032_GetData(&s_hlw);
  OG_ProcessRx();
  /* Parse_Frame can timestamp a new frame on the next millisecond. */
  uint32_t now = HAL_GetTick();
  OG_BootTick(now);
  OG_ProtectionTick(now);
  OG_MeasureTick(now);
  OG_TemperatureTick(now);
  OG_ScheduleTick(now);
  OG_LogTick();
  if ((now - s_last_telemetry_ms) >= OG_TELEMETRY_MS) {
    s_last_telemetry_ms = now;
    OG_SendTelemetry(0xFFFFU);
  }
  if ((now - s_last_status_ms) >= 1000U) {
    s_last_status_ms = now;
    OG_SendStatus(0xFFFFU);
  }
  OG_TxKick();
}

void OG_OnUartRxCplt(UART_HandleTypeDef *huart)
{
  if (huart == s_console_uart) {
    uint16_t next = (uint16_t)((s_rx_head + 1U) % OG_RX_RING_SIZE);
    if (next != s_rx_tail) {
      s_rx_ring[s_rx_head] = s_rx_byte;
      s_rx_head = next;
    } else s_rx_overflow = true;
    (void)HAL_UART_Receive_IT(s_console_uart, &s_rx_byte, 1U);
  }
}

void OG_OnUartTxCplt(UART_HandleTypeDef *huart)
{
  if (huart != s_console_uart) return;
  if (s_tx_tail != s_tx_head) s_tx_tail = (uint8_t)((s_tx_tail + 1U) % OG_TX_QUEUE_DEPTH);
  s_tx_active = false;
  OG_TxKick();
}

void OG_OnUartError(UART_HandleTypeDef *huart)
{
  if (huart == s_console_uart) {
    s_rx_errors++;
    (void)HAL_UART_AbortReceive_IT(s_console_uart);
    (void)HAL_UART_Receive_IT(s_console_uart, &s_rx_byte, 1U);
  }
}
