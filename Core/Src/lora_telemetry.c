#include "lora_telemetry.h"

#include <stdio.h>
#include <string.h>

#define LORA_TELEMETRY_REQUEST_PULSE 0x77U
#define LORA_TELEMETRY_MAX_REQUEST_PULSES 16U
#define LORA_TELEMETRY_UART_TIMEOUT_MS 100U

static UART_HandleTypeDef *s_lora_uart = NULL;
static uint8_t s_departure_started = 0U;
static uint32_t s_departure_start_tick_ms = 0U;
static uint8_t s_has_beijing_time = 0U;
static char s_beijing_time[LORA_TELEMETRY_TIME_STR_LEN] = {0};

static const char *LoraTelemetry_SkipSpaces(const char *text)
{
  while ((text != NULL) && ((*text == ' ') || (*text == '\t'))) {
    text++;
  }

  return text;
}

void LoraTelemetry_Init(UART_HandleTypeDef *lora_uart)
{
  s_lora_uart = lora_uart;
  LoraTelemetry_Reset();
}

void LoraTelemetry_Reset(void)
{
  s_departure_started = 0U;
  s_departure_start_tick_ms = 0U;
  s_has_beijing_time = 0U;
  memset(s_beijing_time, 0, sizeof(s_beijing_time));
}

void LoraTelemetry_SetDepartureStartTick(uint32_t tick_ms)
{
  s_departure_started = 1U;
  s_departure_start_tick_ms = tick_ms;
}

void LoraTelemetry_SetDepartureStartNow(void)
{
  LoraTelemetry_SetDepartureStartTick(HAL_GetTick());
}

uint8_t LoraTelemetry_HasDepartureStarted(void)
{
  return s_departure_started;
}

uint32_t LoraTelemetry_GetElapsedMs(uint32_t event_tick_ms)
{
  if (!s_departure_started || (event_tick_ms < s_departure_start_tick_ms)) {
    return 0U;
  }

  return event_tick_ms - s_departure_start_tick_ms;
}

uint8_t LoraTelemetry_UpdateBeijingTimeFromLine(const char *line)
{
  const char *time_value = NULL;

  if ((line == NULL) || (strncmp(line, "TIME:", 5) != 0)) {
    return 0U;
  }

  time_value = LoraTelemetry_SkipSpaces(line + 5);
  if ((time_value == NULL) || (*time_value == '\0')) {
    return 0U;
  }

  snprintf(s_beijing_time, sizeof(s_beijing_time), "%s", time_value);
  s_has_beijing_time = 1U;

  return 1U;
}

uint8_t LoraTelemetry_HasBeijingTime(void)
{
  return s_has_beijing_time;
}

const char *LoraTelemetry_GetBeijingTime(void)
{
  return s_beijing_time;
}

HAL_StatusTypeDef LoraTelemetry_RequestBeijingTime(UART_HandleTypeDef *camera_uart,
                                                   uint8_t pulse_count)
{
  uint8_t request_buffer[LORA_TELEMETRY_MAX_REQUEST_PULSES];

  if ((camera_uart == NULL) || (pulse_count == 0U)) {
    return HAL_ERROR;
  }

  if (pulse_count > LORA_TELEMETRY_MAX_REQUEST_PULSES) {
    pulse_count = LORA_TELEMETRY_MAX_REQUEST_PULSES;
  }

  memset(request_buffer, LORA_TELEMETRY_REQUEST_PULSE, pulse_count);
  return HAL_UART_Transmit(camera_uart, request_buffer, pulse_count,
                           LORA_TELEMETRY_UART_TIMEOUT_MS);
}

HAL_StatusTypeDef LoraTelemetry_BuildTelemetryMessageAtTick(char *buffer,
                                                            size_t buffer_size,
                                                            uint32_t event_tick_ms)
{
  uint32_t elapsed_ms = 0U;
  uint32_t total_seconds = 0U;
  uint32_t hours = 0U;
  uint32_t minutes = 0U;
  uint32_t seconds = 0U;
  int written = 0;

  if ((buffer == NULL) || (buffer_size == 0U) || !s_has_beijing_time) {
    return HAL_ERROR;
  }

  elapsed_ms = LoraTelemetry_GetElapsedMs(event_tick_ms);
  total_seconds = elapsed_ms / 1000U;
  hours = total_seconds / 3600U;
  minutes = (total_seconds % 3600U) / 60U;
  seconds = total_seconds % 60U;

  written = snprintf(buffer, buffer_size, "BJTIME:%s,RUNTIME:%02lu:%02lu:%02lu\r\n",
                     s_beijing_time, (unsigned long)hours, (unsigned long)minutes,
                     (unsigned long)seconds);
  if ((written < 0) || ((size_t)written >= buffer_size)) {
    return HAL_ERROR;
  }

  return HAL_OK;
}

HAL_StatusTypeDef LoraTelemetry_SendTelemetryAtTick(uint32_t event_tick_ms)
{
  char message[LORA_TELEMETRY_MESSAGE_MAX_LEN];

  if ((s_lora_uart == NULL) ||
      (LoraTelemetry_BuildTelemetryMessageAtTick(message, sizeof(message),
                                                 event_tick_ms) != HAL_OK)) {
    return HAL_ERROR;
  }

  return HAL_UART_Transmit(s_lora_uart, (uint8_t *)message, strlen(message),
                           LORA_TELEMETRY_UART_TIMEOUT_MS);
}
