#ifndef __LORA_TELEMETRY_H__
#define __LORA_TELEMETRY_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stddef.h>
#include <stdint.h>

#define LORA_TELEMETRY_TIME_STR_LEN 32U
#define LORA_TELEMETRY_MESSAGE_MAX_LEN 96U

void LoraTelemetry_Init(UART_HandleTypeDef *lora_uart);
void LoraTelemetry_Reset(void);

void LoraTelemetry_SetDepartureStartTick(uint32_t tick_ms);
void LoraTelemetry_SetDepartureStartNow(void);
uint8_t LoraTelemetry_HasDepartureStarted(void);
uint32_t LoraTelemetry_GetElapsedMs(uint32_t event_tick_ms);

uint8_t LoraTelemetry_UpdateBeijingTimeFromLine(const char *line);
uint8_t LoraTelemetry_HasBeijingTime(void);
const char *LoraTelemetry_GetBeijingTime(void);

HAL_StatusTypeDef LoraTelemetry_RequestBeijingTime(UART_HandleTypeDef *camera_uart,
                                                   uint8_t pulse_count);
HAL_StatusTypeDef LoraTelemetry_BuildTelemetryMessageAtTick(char *buffer,
                                                            size_t buffer_size,
                                                            uint32_t event_tick_ms);
HAL_StatusTypeDef LoraTelemetry_SendTelemetryAtTick(uint32_t event_tick_ms);

#ifdef __cplusplus
}
#endif

#endif /* __LORA_TELEMETRY_H__ */
