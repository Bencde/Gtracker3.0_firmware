/* Device-level app commands for telemetry, peripheral diagnostics and acknowledged power-down. */
#include "BG95_internal.h"
#include "BG95_mqtt.h"
#include "UART_system.h"
#include "uart_log.h"
#include "Gtracker_system.h"
#include "BME280.h"
#include "i2c.h"
#include "tracker_flash_layout.h"
#include <stdio.h>
#include <string.h>


static int status_fix = -1;
static int status_cn0 = -1;

static void uart_log_status(const BG95_StatusApp *app)
{
    if (!uart_log_is_enabled())
        return;

    char bat[12] = "N/A";
    char lte[16] = "N/A";
    char cn0[20] = "N/A";

    // Battery
    if (app->battery_percent_valid &&
        app->battery_percent <= 100u)
    {
        snprintf(bat, sizeof bat, "%u %%",
                 (unsigned)app->battery_percent);
    }

    // LTE signal strength
    if (app->signal_dbm_valid)
    {
        snprintf(lte, sizeof lte, "%d dBm",
                 (int)app->signal_dbm);
    }

    // GNSS signal strength
    if (status_cn0 >= 0)
    {
        snprintf(cn0, sizeof cn0, "%d dB-Hz",
                 status_cn0);
    }

    // Complete status block
    uart_log_block("STATUS",
                   "Battery:       %s\r\n"
                   "LTE signal:    %s\r\n"
                   "GPS enabled:   %s\r\n"
                   "GPS fix:       %s\r\n"
                   "GPS CN0:       %s\r\n"
                   "Recording:     %s",
                   bat,
                   lte,
                   app->gps_enabled ? "YES" : "NO",
                   status_fix < 0 ? "N/A" :
                   status_fix ? "YES" : "NO",
                   cn0,
                   app->recording ? "YES" : "NO");
}


/* Refresh GNSS diagnostics first, then acquire UART4 for a nonblocking signal-quality query. */
static bool refresh_status(void)
{
    const uint32_t elapsed = HAL_GetTick() - bg95.started;
    switch (bg95.state) {
    case ST_COMMAND: {
        bg95.app->signal_dbm_valid = false;
        status_cn0 = -1;

        status_fix = bg95.app->gps_enabled
                   ? bg95_refresh_fix(&status_cn0)
                   : -1;
        if (bg95.state == ST_COMMAND) bg95_enter(ST_CSQ_SEND);
        break;
    }
    case ST_CSQ_SEND: {
        /* Yield to pending MQTT traffic for up to two seconds before returning unknown RSSI. */
        if (elapsed >= 2000u) {
            bg95_enter(ST_CSQ_DONE);
            return true;
        }
        if (!bg95_mqtt_at_available()) break;
        static uint8_t cmd[] = "AT+CSQ\r";
        HAL_StatusTypeDef result = HAL_UART_Transmit_IT(bg95.uart, cmd, (uint16_t)(sizeof cmd - 1u));
        if (result == HAL_OK) bg95_enter(ST_CSQ_WAIT);
        else if (result != HAL_BUSY) bg95_enter(ST_RECOVER);
        break;
    }
    case ST_CSQ_WAIT:
        /* An outstanding query requires its terminator before another AT owner can run. */
        if (elapsed >= 2000u) bg95_enter(ST_RECOVER);
        break;
    case ST_CSQ_DONE:
        return true;
    default:
        break;
    }
    return false;
}

/* Decode +CSQ into dBm and await the terminal OK or error before finishing status.get. */
bool bg95_status_on_line(const char *line)
{
    if (bg95.state != ST_CSQ_WAIT) return false;

    if (strncmp(line, "+CSQ:", 5u) == 0) {
        unsigned rssi, ber;
        char extra;
        bg95.app->signal_dbm_valid =
            sscanf(line + 5u, " %2u , %2u %c", &rssi, &ber, &extra) == 2 && rssi <= 31u;
        if (bg95.app->signal_dbm_valid)
            bg95.app->signal_dbm = (int16_t)(-113 + 2 * (int)rssi);
        return true;
    }

    const bool error = strncmp(line, "+CME ERROR:", 11u) == 0 || strcmp(line, "ERROR") == 0;
    if (!error && strcmp(line, "OK") != 0) return false;

    if (error) bg95.app->signal_dbm_valid = false;
    bg95_enter(ST_CSQ_DONE);
    return true;
}

/* Sample the ADC and encode the existing Flutter status fields, using JSON null for unavailable values. */
void bg95_status_get(const Bg95Request *req)
{
    if (!refresh_status()) return;
    ReadAndFillAdc();

    // Print complete status
    uart_log_status(bg95.app);

    const BG95_StatusApp *app = bg95.app;
    char signal[8] = "null";
    char battery[5] = "null";
    char fields[112];

    if (app->signal_dbm_valid)
        (void)snprintf(signal, sizeof signal, "%d", (int)app->signal_dbm);

    if (app->battery_percent_valid && app->battery_percent <= 100u)
        (void)snprintf(battery, sizeof battery, "%u", (unsigned)app->battery_percent);

    const int n = snprintf(fields, sizeof fields,
                           "\"ok\":true,\"data\":{"
                           "\"gps_enabled\":%s,\"recording\":%s,"
                           "\"signal_dbm\":%s,\"battery_percent\":%s}",
                           app->gps_enabled ? "true" : "false",
                           app->recording ? "true" : "false",
                           signal, battery);

    if (n < 0 || (size_t)n >= sizeof fields) {
        bg95_publish_reply(req, "\"ok\":false,\"error\":\"status_encode_failed\"");
        return;
    }

    bg95_publish_reply(req, fields);
}

/* Take a BME280 reading, initialize on demand, and fit optional diagnostics into the reply budget. */
void bg95_sensor_test(const Bg95Request *req)
{
    BME280_Data_t data;
    BME280_Status_t status = BME280_ReadOnce(&data);

    if (status == BME280_STATUS_NOT_INITIALIZED) {
        status = BME280_Init(&hi2c2, BME280_ADDRESS_LOW);
        if (status == BME280_STATUS_OK) status = BME280_ReadOnce(&data);
    }

    /* Reserve the outer ID envelope before deciding whether diagnostics fit. */
    char fields[160];
    const size_t envelope = strlen(req->id) + sizeof "{\"id\":\"\",}" - 1u;
    size_t capacity = BG95_REPLY_BYTES > envelope ? BG95_REPLY_BYTES - envelope : 0u;
    if (capacity > sizeof fields) capacity = sizeof fields;

    const char *fallback;
    int len;

    if (status == BME280_STATUS_OK) {
        /* Encode tenths and pascals with integers for the embedded printf configuration. */
        const int t10 = (int)(data.temperature_c * 10.0f +
                             (data.temperature_c < 0.0f ? -0.5f : 0.5f));
        const unsigned t = (unsigned)(t10 < 0 ? -t10 : t10);
        const unsigned h = (unsigned)(data.humidity_percent * 10.0f + 0.5f);
        const unsigned pa = (unsigned)(data.pressure_hpa * 100.0f + 0.5f);

        len = snprintf(fields, capacity,
            "\"ok\":true,\"data\":{\"sensor\":\"BME280\",\"temperature_c\":%s%u.%u,"
            "\"humidity_percent\":%u.%u,\"pressure_pa\":%u}",
            t10 < 0 ? "-" : "", t / 10u, t % 10u, h / 10u, h % 10u, pa);
        fallback = "\"ok\":false,\"error\":\"sensor_reply_too_large\"";

        /* Expand the existing data object only if its longest diagnostics form fits. */
        const size_t diag_size = sizeof ",\"diagnostics\":{\"mode\":255,\"sleep_ok\":false}}";
        if (len > 0 && (size_t)len - 1u + diag_size <= capacity) {
            uint8_t mode;
            const BME280_Status_t mode_status = BME280_GetMode(&mode);
            char *end = fields + len - 1;

            if (mode_status == BME280_STATUS_OK) {
                snprintf(end, diag_size, ",\"diagnostics\":{\"mode\":%u,\"sleep_ok\":%s}}",
                         (unsigned)mode, mode == BME280_MODE_SLEEP ? "true" : "false");
            } else {
                snprintf(end, diag_size, ",\"diagnostics\":{\"mode_status\":%u}}",
                         (unsigned)mode_status);
            }
        }
    } else {
        const BME280_Diagnostics_t d = BME280_GetDiagnostics();
        fallback = "\"ok\":false,\"error\":\"sensor_error\"";
        len = snprintf(fields, capacity,
            "%s,\"diagnostics\":{\"status\":%u,\"bosch_result\":%d,"
            "\"hal_status\":%u,\"hal_error\":%lu}", fallback, (unsigned)status,
            (int)d.bosch_result, (unsigned)d.hal_status, (unsigned long)d.hal_error);
    }

    bg95_publish_reply(req, len > 0 && (size_t)len < capacity ? fields : fallback);
}

/* Verify one ECC-unit write in the dedicated test sector and return its address and JEDEC ID. */
void bg95_flash_test(const Bg95Request *req)
{
    static uint32_t next_address = TRACKER_TEST_FLASH_END;
    static const uint8_t pattern[] = {
        0xA5, 0x5A, 0xA5, 0x5A, 0xA5, 0x5A, 0xA5, 0x5A,
        0x5A, 0xA5, 0x5A, 0xA5, 0x5A, 0xA5, 0x5A, 0xA5
    };
    _Static_assert(sizeof pattern == FLASH_ECC_UNIT_SIZE_BYTES,
                   "The test pattern must fill one flash ECC unit");

    uint8_t id[3], status, readback[sizeof pattern];
    const bool needs_erase = next_address == TRACKER_TEST_FLASH_END;
    const uint32_t address = needs_erase ? TRACKER_TEST_FLASH_BASE : next_address;
    const char *error = NULL;

    /* Erasing the diagnostic sector is deferred while a route is being recorded. */
    if (needs_erase && bg95.app->recording) {
        error = "flash_test_needs_erase";
    } else if (FLASH_Wake() != HAL_OK || FLASH_ReadStatus(&status) != HAL_OK) {
        error = "flash_read_error";
    } else if (status & (FLASH_SR1_P_ERR | FLASH_SR1_E_ERR)) {
        error = "flash_status_error";
    } else if (status & FLASH_SR1_WIP) {
        error = "busy";
    } else if (FLASH_ReadID(id) != HAL_OK) {
        error = "flash_read_error";
    } else if (needs_erase && FLASH_Erase256K(TRACKER_TEST_FLASH_BASE) != HAL_OK) {
        error = "flash_erase_error";
    } else {
        /* A failed program or readback forces fresh sector preparation on the next test. */
        next_address = TRACKER_TEST_FLASH_END;

        if (FLASH_ProgramPage(address, pattern, sizeof pattern) != HAL_OK) {
            error = "flash_write_error";
        } else if (FLASH_Read(address, readback, sizeof readback) != HAL_OK) {
            error = "flash_read_error";
        } else if (memcmp(readback, pattern, sizeof pattern) != 0) {
            error = "flash_verify_failed";
        } else {
            next_address = address + sizeof pattern;
        }
    }

    char fields[128];
    if (error) {
        snprintf(fields, sizeof fields, "\"ok\":false,\"error\":\"%s\"", error);
    } else {
        snprintf(fields, sizeof fields,
                 "\"ok\":true,\"data\":{\"jedec_id\":\"%02X %02X %02X\","
                 "\"address\":\"0x%08lX\",\"read_ok\":true,\"write_readback_ok\":true}",
                 (unsigned)id[0], (unsigned)id[1], (unsigned)id[2], (unsigned long)address);
    }
    bg95_publish_reply(req, fields);
}

/* Request a fresh ADC result, restore the previous sample on error, and format millivolts as volts. */
void bg95_adc_test(const Bg95Request *req)
{
    BG95_AdcSample *sample = &bg95.app->adc;
    const BG95_AdcSample previous_sample = *sample;

    sample->valid = false;
    ReadAndFillAdc();

    if (!sample->valid) {
        *sample = previous_sample;
        bg95_publish_reply(req, "\"ok\":false,\"error\":\"adc_error\"");
        return;
    }

    const unsigned long adc_mv = sample->adc_mv;
    const unsigned long battery_mv = sample->battery_mv;
    char fields[128];

    snprintf(fields, sizeof fields,
             "\"ok\":true,\"data\":{\"raw\":%lu,\"adc_voltage_v\":%lu.%03lu,"
             "\"battery_voltage_v\":%lu.%03lu}",
             (unsigned long)sample->raw,
             adc_mv / 1000ul, adc_mv % 1000ul,
             battery_mv / 1000ul, battery_mv % 1000ul);

    bg95_publish_reply(req, fields);
}

/* Publish the shutdown reply and wait for its PUBACK before transmitting DISCONNECT. */
static bool shutdown_mqtt(void)
{
    uint32_t started = HAL_GetTick();
    bool disconnect_sent = false, socket_closed = false;
    for (;;) {
        const bool acknowledged = bg95.state == ST_SENT;
        const char *line = UART_ReadLine(&rx4);
        unsigned socket;
        /* A peer-initiated close after PUBACK also completes the disconnect stage. */
        if (line && acknowledged && sscanf(line, " +QSSLURC: \"closed\" , %u", &socket) == 1 &&
            socket == RAW_SOCKET) {
            socket_closed = true;
        } else if (line) {
            (void)bg95_mqtt_on_line(line);
        }
        if (bg95_mqtt_phase() != RAW_ONLINE || HAL_GetTick() - started >= (acknowledged ? 6000u : 9000u))
            break;
        if (acknowledged && bg95_mqtt_tx_idle()) {
            if (disconnect_sent || socket_closed) break;
            bg95_mqtt_disconnect();
            disconnect_sent = true;
        }

        /* The raw engine handles the send prompt and broker acknowledgment on the same UART. */
        bg95_mqtt_step();
        if (bg95_mqtt_phase() != RAW_ONLINE) break;
        if (bg95.state == ST_PUBLISH) {
            bg95_submit_reply();
            if (bg95.state == ST_FAILED) return false;
        } else if (!acknowledged && bg95_mqtt_take_puback()) {
            bg95_enter(ST_SENT);
            bg95_clear_pairing();
            started = HAL_GetTick();
        }
        if (!line) HAL_Delay(1u);
    }

    if (bg95.state == ST_SENT) return true;
    bg95_enter(bg95.state == ST_PUBLISH && bg95_mqtt_phase() == RAW_ONLINE ? ST_FAILED : ST_RECOVER);
    return false;
}

/* Complete one teardown command. A socket already closed by the peer may report ERROR. */
static bool shutdown_command(const char *command, uint32_t timeout, bool allow_error)
{
    if (HAL_UART_Transmit(bg95.uart, (const uint8_t *)command, (uint16_t)strlen(command), 200u) != HAL_OK)
        return false;
    const uint32_t started = HAL_GetTick();
    while (HAL_GetTick() - started < timeout) {
        const char *line = bg95_at_read_line();
        if (!line) continue;
        Bg95AtResult result = bg95_at_result(line);
        if (result == BG95_AT_OK) return true;
        if (result == BG95_AT_ERROR || result == BG95_AT_CME_ERROR) return allow_error;
    }
    return false;
}

/* Put flash to sleep, deliver the app confirmation, close PDP, then cut modem and device power. */
void bg95_device_off(const Bg95Request *req)
{
    TurnOnRedLed();
    bg95.app->recording = false;
    if (FLASH_Sleep() != HAL_OK) {
        bg95_publish_reply(req, "\"ok\":false,\"error\":\"flash_shutdown_error\"");
        return;
    }
    bg95_publish_reply(req, "\"ok\":true");
    if (bg95.state != ST_PUBLISH || !shutdown_mqtt()) return;

    /* Only take the UART back when no raw data write can still use it. */
    bg95.mqtt_ready = false;
    char close_cmd[24];
    snprintf(close_cmd, sizeof close_cmd, "AT+QSSLCLOSE=%u\r", (unsigned)RAW_SOCKET);
    if (!bg95_mqtt_release_socket() || !shutdown_command(close_cmd, 11000u, true) ||
        !shutdown_command("AT+QIDEACT=1\r", 41000u, false)) {
        bg95_enter(ST_FAILED);
        return;
    }
    BG95_PowerOff(1500u);
    TurnOff3V9Supply(2000);
    TurnOffDevice();
}
