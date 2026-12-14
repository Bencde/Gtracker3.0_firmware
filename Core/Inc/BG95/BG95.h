/* Interface between the BG95 service, main loop, UART receiver and TIM2 ISR. */
#ifndef INC_BG95_H_
#define INC_BG95_H_

#include "stm32u5xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t raw;
    uint32_t adc_mv;
    uint32_t battery_mv;
    bool valid;
} BG95_AdcSample;

/* main.c owns this instance. Pairing, ADC and modem commands update it in the foreground. */
typedef struct {
    char app_id[23];           /* 22-character installation ID plus its terminator. */
    char session_token[65];    /* An empty string marks an unpaired tracker. */
    bool gps_enabled;
    bool recording;
    BG95_AdcSample adc;
    int16_t signal_dbm;
    uint8_t battery_percent;
    bool signal_dbm_valid;
    bool battery_percent_valid;
} BG95_StatusApp;

extern BG95_StatusApp tracker;

typedef enum {
    BG95_RX_OTHER, BG95_RX_HANDLED, BG95_RX_FULL
} BG95_RxResult;

typedef enum {
    BG95_NO_EVENT, BG95_REPLY_SENT, BG95_REPLY_FAILED, BG95_NEEDS_RECOVERY
} BG95_TaskResult;

/* Establish the board's idle signal levels before applying modem power. */
void BG95_SetPinsToIdle(void);
/* Pulse PWRKEY and wait for startup with the 3.9 V rail already stable. */
void BG95_PowerOn(void);
/* Pulse PWRKEY for shutdown and wait delay_ms after releasing it. */
void BG95_PowerOff(unsigned delay_ms);

/* Bind the writable tracker state and reset the command queue with modem TX stopped. */
void BG95_StatusInit(UART_HandleTypeDef *uart, BG95_StatusApp *app);
/* Locate the first free route slot after external flash initialization. */
HAL_StatusTypeDef route_flash_init(void);
/* Schedule registration, PDP, TLS and MQTT startup from the foreground. */
void BG95_MQTT_Init(void);
/* Report whether the command subscription has completed and the task can use it. */
bool BG95_MQTT_IsReady(void);

/* UART_ReadLine calls this before interpreting any UART4 byte as text. */
bool BG95_RawRxByte(uint8_t byte);
/* Consume the modem's send prompt when the raw transport is waiting for it. */
bool BG95_OnPrompt(void);
/* Dispatch one complete UART4 text line from UART_Poll. */
BG95_RxResult BG95_OnLine(const char *line);
/* Advance one foreground iteration after UART_Poll and report the resulting event. */
BG95_TaskResult MQTT_TaskStep(void);
/* Latch one sampling request from the TIM2 update interrupt. */
void BG95_RecordingTimerElapsed(void);

/* Existing board sources also obtain the flash and clock declarations through this header.
 * Include them after the public types so board header include cycles are harmless. */
#include "tracker_flash_layout.h"
#include "gtracker_system_clock.h"

#endif
