/* Board power sequencing and the nonblocking ATE0, network, PDP and TLS startup sequence. */
#include "BG95_internal.h"
#include "BG95_config.h"
#include "BG95_mqtt.h"
#include "uart_log.h"
#include <stdio.h>
#include <string.h>

/* Set inactive pin levels before enabling the BG95 supply and UART peripheral. */
void BG95_SetPinsToIdle(void)
{
    GPIO_InitTypeDef gpio = {0};

    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;

    /* Release PWRKEY before switching PH1 to open-drain output. */
    gpio.Pin  = GPIO_PIN_1;
    gpio.Mode = GPIO_MODE_INPUT;
    HAL_GPIO_Init(GPIOH, &gpio);

    HAL_GPIO_WritePin(GPIOH, GPIO_PIN_1, GPIO_PIN_SET);

    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    HAL_GPIO_Init(GPIOH, &gpio);

    /* Drive AP_READY, MAIN_DTR and PON_TRIG low. */
    HAL_GPIO_WritePin(GPIOC,
                     GPIO_PIN_13 | GPIO_PIN_14,
                     GPIO_PIN_RESET);

    gpio.Pin  = GPIO_PIN_13 | GPIO_PIN_14;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    HAL_GPIO_Init(GPIOC, &gpio);

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET);

    gpio.Pin = GPIO_PIN_8;
    HAL_GPIO_Init(GPIOB, &gpio);

    /* Release module GPIO, RI, DCD, UART4_TX and GNSS lines at startup. */
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pin  = GPIO_PIN_0;
    HAL_GPIO_Init(GPIOH, &gpio);

    gpio.Pin = GPIO_PIN_3 | GPIO_PIN_5;
    HAL_GPIO_Init(GPIOB, &gpio);

    gpio.Pin = GPIO_PIN_15;
    HAL_GPIO_Init(GPIOC, &gpio);

    gpio.Pin = GPIO_PIN_0 | GPIO_PIN_2;
    HAL_GPIO_Init(GPIOA, &gpio);

    /* Route PA1 to the UART4 receive peripheral. */
    gpio.Pin       = GPIO_PIN_1;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Alternate = GPIO_AF8_UART4;
    HAL_GPIO_Init(GPIOA, &gpio);
}

/* Release PWRKEY for 50 ms, pulse low for 700 ms and allow 6.5 s for boot. */
void BG95_PowerOn(void)
{
    HAL_GPIO_WritePin(GPIOH, GPIO_PIN_1, GPIO_PIN_SET);
    HAL_Delay(50);

    HAL_GPIO_WritePin(GPIOH, GPIO_PIN_1, GPIO_PIN_RESET);
    HAL_Delay(700);

    HAL_GPIO_WritePin(GPIOH, GPIO_PIN_1, GPIO_PIN_SET);

    HAL_Delay(6500);
}

/* Hold PWRKEY low for one second, release it and allow the caller-specified shutdown delay. */
void BG95_PowerOff(unsigned delay_ms)
{
    HAL_GPIO_WritePin(GPIOH, GPIO_PIN_1, GPIO_PIN_RESET);
    HAL_Delay(1000u);
    HAL_GPIO_WritePin(GPIOH, GPIO_PIN_1, GPIO_PIN_SET);
    HAL_Delay(delay_ms);
}

enum { BOOT_ECHO, BOOT_REG, BOOT_PDP, BOOT_APN, BOOT_ACT, BOOT_TLS };
enum { ACK_OK, ACK_OPEN };

static const struct {
    const char *cmd;
    uint32_t timeout_ms;
    unsigned ack;
} boot[] = {
    [BOOT_ECHO] = { "ATE0\r", 2000, ACK_OK },
    [BOOT_REG]  = { "AT+CEREG?\r", 3000, ACK_OK },
    [BOOT_PDP]  = { "AT+QIACT?\r", 3000, ACK_OK },
    [BOOT_APN]  = { "AT+QICSGP=1,1,\"" MQTT_APN "\",\"\",\"\",1\r", 3000, ACK_OK },
    [BOOT_ACT]  = { "AT+QIACT=1\r", 155000, ACK_OK },

    [BOOT_TLS]  = { "AT+QSSLCFG=\"sslversion\",0,3\r", 3000, ACK_OK },
    { "AT+QSSLCFG=\"ciphersuite\",0,0xC02F\r", 3000, ACK_OK },
    { "AT+QSSLCFG=\"cacert\",0,\"" MQTT_CA "\"\r", 3000, ACK_OK },
    { "AT+QSSLCFG=\"seclevel\",0,1\r", 3000, ACK_OK },
    { "AT+QSSLCFG=\"sni\",0,1\r", 3000, ACK_OK },
    { "AT+QSSLCFG=\"checkhost\",0,1\r", 3000, ACK_OK },
    { "AT+QSSLCFG=\"ignorelocaltime\",0,0\r", 3000, ACK_OK },

    { "AT+QSSLOPEN=1,0,7,\"" MQTT_HOST "\",8883,1\r", 155000, ACK_OPEN }
};

/* Startup state belongs to this module. The main task owns the SEND/WAIT transitions. */
static struct {
    unsigned step;
    uint32_t started;
    bool got_ok, condition;
} startup;

/* Suppress APN contents in the startup trace. */
static const char *boot_log_cmd(void)
{
    return startup.step == BOOT_APN ? "AT+QICSGP (APN)" : boot[startup.step].cmd;
}

/* Prepare the next AT step or hand the open TLS socket to the MCU MQTT client. */
static void boot_next(unsigned step)
{
    startup.step = step;
    startup.got_ok = false;
    startup.condition = false;
    if (step < sizeof boot / sizeof boot[0]) {
        bg95_enter(ST_BOOT_SEND);
    } else {
        bg95.mqtt_ready = false;
        bg95_mqtt_opened(bg95.uart);
        bg95_enter(ST_COMMAND);
    }
}

/* Start the network registration deadline from the initial ATE0 request. */
void bg95_boot_start(void)
{
    startup.started = HAL_GetTick();
    boot_next(BOOT_ECHO);
}

/* Update registration/PDP observations, consume the final result and select the next step. */
static BG95_RxResult boot_response(const char *line)
{
    if (strcmp(line, "ERROR") == 0 || strncmp(line, "+CME ERROR:", 11) == 0) {
        bg95_enter(ST_RECOVER);
        return BG95_RX_HANDLED;
    }
    if (strcmp(line, "OK") == 0) {
        if (boot[startup.step].ack == ACK_OPEN) {
            startup.got_ok = true;
        } else if (startup.step == BOOT_REG && !startup.condition) {
            if (HAL_GetTick() - startup.started >= 180000u) bg95_enter(ST_RECOVER);
            else boot_next(BOOT_REG);
        } else {
            /* An already-active PDP context can proceed directly to TLS setup. */
            boot_next(startup.step == BOOT_PDP && startup.condition ? BOOT_TLS : startup.step + 1u);
        }
        return BG95_RX_HANDLED;
    }

    const char *p = line;
    unsigned first, second;
    if (startup.step == BOOT_REG && bg95_take(&p, "+CEREG:") &&
        bg95_read_number(&p, &first) && bg95_take(&p, ",") && bg95_read_number(&p, &second)) {
        startup.condition = second == 1u || second == 5u;
        return BG95_RX_HANDLED;
    }
    if (startup.step == BOOT_PDP && bg95_take(&p, "+QIACT:") &&
        bg95_read_number(&p, &first) && bg95_take(&p, ",") && bg95_read_number(&p, &second)) {
        if (first == 1u && second == 1u) startup.condition = true;
        return BG95_RX_HANDLED;
    }

    /* Preserve the original client-zero open-result fallback after the immediate OK. */
    if (boot[startup.step].ack == ACK_OPEN && startup.got_ok && bg95_take(&p, "+QMTOPEN:") &&
        bg95_read_number(&p, &first) && first == 0u && bg95_take(&p, ",")) {
        if (bg95_read_number(&p, &second) && second == 0u && !*bg95_skip_spaces(p))
            boot_next(startup.step + 1u);
        else
            bg95_enter(ST_RECOVER);
        return BG95_RX_HANDLED;
    }
    return BG95_RX_OTHER;
}

/* Accept the asynchronous open result for socket 7 independently of its immediate OK. */
BG95_RxResult bg95_boot_on_line(const char *line)
{
    unsigned socket;
    int result;
    if (boot[startup.step].ack == ACK_OPEN &&
        sscanf(line, " +QSSLOPEN: %u , %d", &socket, &result) == 2 && socket == RAW_SOCKET) {
        if (result == 0) boot_next(startup.step + 1u);
        else bg95_enter(ST_RECOVER);
        return BG95_RX_HANDLED;
    }

    const char *command = boot_log_cmd();
    BG95_RxResult rx = boot_response(line);
    if (rx == BG95_RX_HANDLED) {
        uart_log_mqtt("RX", line);
        if (bg95.state == ST_RECOVER) uart_log_mqtt("FAIL", command);
        else if (BG95_MQTT_IsReady()) uart_log_mqtt("READY", BG95_TRACKER_PREFIX "/cmd");
    }
    return rx;
}

/* Pace registration polls and retry echo while the modem is starting up. */
void bg95_boot_step(void)
{
    const uint32_t elapsed = HAL_GetTick() - bg95.started;
    if (bg95.state == ST_BOOT_SEND) {
        const uint32_t delay = startup.step == BOOT_REG ? 1000u : 0u;
        if (elapsed < delay) return;
        const char *command = boot[startup.step].cmd;
        HAL_StatusTypeDef result = HAL_UART_Transmit_IT(bg95.uart, (const uint8_t *)command,
                                                       (uint16_t)strlen(command));
        if (result == HAL_OK) {
            bg95_enter(ST_BOOT_WAIT);
            uart_log_mqtt("TX", boot_log_cmd());
        } else if (result != HAL_BUSY || elapsed - delay >= 1000u) {
            bg95_enter(ST_RECOVER);
            uart_log_mqtt("UART4 TX FAIL", boot_log_cmd());
        }
    } else if (elapsed >= boot[startup.step].timeout_ms) {
        bool retry = startup.step == BOOT_ECHO && HAL_GetTick() - startup.started < 30000u;
        uart_log_mqtt(retry ? "RETRY (nincs valasz)" : "TIMEOUT", boot_log_cmd());
        if (retry) boot_next(BOOT_ECHO);
        else bg95_enter(ST_RECOVER);
    }
}
