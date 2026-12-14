/* GNSS session control, radio handover, fix freshness and one-shot app position requests. */
#include "BG95_internal.h"
#include "BG95_mqtt.h"
#include "UART_system.h"
#include "uart_log.h"
#include <stdio.h>
#include <string.h>

enum { GNSS_FIX_MAX_AGE_MS = 60000u, GNSS_FIX_SEARCH_MS = 60000u };

typedef struct {
    bool valid;
    char lat[16], lon[16];
} GnssPosition;

typedef struct {
    int value, radio_state;
    uint64_t fix_utc;
    GnssPosition position;
} GnssAtReply;

typedef enum {
    GNSS_AT_POWER, GNSS_AT_START, GNSS_AT_STOP, GNSS_AT_PRIORITY, GNSS_AT_FIX, GNSS_AT_CN0
} GnssAtCommand;

static struct {
    uint64_t utc;
    uint32_t measured_ms;
    int peak_cn0;
    GnssPosition position;
} gnss_last_fix;

/* Validate QGPSLOC coordinate fields and preserve decimal precision, including a negative zero degree. */
static GnssPosition gnss_parse_position(const char *fields)
{
    GnssPosition position = {0};
    const char *lat = strchr(fields, ',');
    if (lat == NULL) return position;
    ++lat;

    const char *lon = strchr(lat, ',');
    if (lon == NULL) return position;
    ++lon;
    lat += strspn(lat, " \t");
    lon += strspn(lon, " \t");

    /* The phone expects decimal numbers with bounded latitude and longitude. */
    int lat_deg, lon_deg;
    char lat_frac[10], lon_frac[10], comma;
    if (sscanf(lat, "%4d.%9[0123456789] , %4d.%9[0123456789] %c",
               &lat_deg, lat_frac, &lon_deg, lon_frac, &comma) != 5 ||
        comma != ',' || lat_deg < -90 || lat_deg > 90 ||
        lon_deg < -180 || lon_deg > 180 ||
        ((lat_deg == -90 || lat_deg == 90) && lat_frac[strspn(lat_frac, "0")] != '\0') ||
        ((lon_deg == -180 || lon_deg == 180) && lon_frac[strspn(lon_frac, "0")] != '\0'))
        return position;

    const int lat_len = snprintf(position.lat, sizeof position.lat, "%s%d.%s",
                                 lat_deg == 0 && *lat == '-' ? "-" : "", lat_deg, lat_frac);
    const int lon_len = snprintf(position.lon, sizeof position.lon, "%s%d.%s",
                                 lon_deg == 0 && *lon == '-' ? "-" : "", lon_deg, lon_frac);
    position.valid = lat_len > 0 && (size_t)lat_len < sizeof position.lat &&
                     lon_len > 0 && (size_t)lon_len < sizeof position.lon;
    return position;
}

/* Extract a sortable YYYYMMDD and millisecond UTC key from a valid 2D or 3D QGPSLOC report. */
uint64_t bg95_fix_utc(const char *fields)
{
    const char *utc = fields + strspn(fields, " \t");
    const char *date = utc;
    for (unsigned field = 1u; field <= 9u; ++field) {
        const char *comma = strchr(date, ',');
        if (comma == NULL) return 0u;
        date = comma + 1u + strspn(comma + 1u, " \t");
        if (field == 5u &&
            ((date[0] != '2' && date[0] != '3') ||
             date[1u + strspn(date + 1u, " \t")] != ','))
            return 0u;
    }

    const char digits[] = "0123456789";
    unsigned hour, minute, second, day, month, year;
    if (strspn(utc, digits) != 6u || strspn(date, digits) != 6u ||
        date[6u + strspn(date + 6u, " \t")] != ',' ||
        sscanf(utc, "%2u%2u%2u", &hour, &minute, &second) != 3 ||
        sscanf(date, "%2u%2u%2u", &day, &month, &year) != 3 ||
        hour > 23u || minute > 59u || second > 60u ||
        day == 0u || day > 31u || month == 0u || month > 12u)
        return 0u;

    /* Scale just the first three fractional digits to milliseconds. */
    const char *end = utc + 6u;
    unsigned milliseconds = 0u;
    if (*end == '.') {
        const char *fraction = ++end;
        unsigned place = 100u;
        while (*end >= '0' && *end <= '9') {
            milliseconds += (unsigned)(*end++ - '0') * place;
            place /= 10u;
        }
        if (end == fraction) return 0u;
    }
    if (end[strspn(end, " \t")] != ',') return 0u;

    /* The two-digit year spans 1980 through 2079. */
    const unsigned full_year = (year < 80u ? 2000u : 1900u) + year;
    const unsigned ymd = full_year * 10000u + month * 100u + day;
    const unsigned hms_ms = ((hour * 100u + minute) * 100u + second) * 1000u
                            + milliseconds;
    return (uint64_t)ymd * 1000000000u + hms_ms;
}

/* Scan the C/N0 field of each satellite group in a GSV sentence and keep the strongest in dB-Hz. */
static void gnss_read_gsv_cn0(const char *line, int *peak)
{
    const char *field = strchr(line, '$');
    if (field == NULL || strlen(field) < 7u || strncmp(field + 3u, "GSV,", 4u) != 0)
        return;

    field += 7u;
    for (unsigned i = 0u; ; ++i) {
        const size_t len = strcspn(field, ",*\r\n");
        if (i >= 6u && (i - 6u) % 4u == 0u && len >= 1u && len <= 2u &&
            strspn(field, "0123456789") == len) {
            int cn0 = field[0] - '0';
            if (len == 2u) cn0 = 10 * cn0 + field[1] - '0';
            if (cn0 > *peak) *peak = cn0;
        }
        if (field[len] != ',') break;
        field += len + 1u;
    }
}

/* Finish pending MQTT work on LTE before taking the shared UART for GNSS. */
static HAL_StatusTypeDef gnss_drain_mqtt(void)
{
    uint32_t start = HAL_GetTick();
    for (;;) {
        if (bg95_mqtt_phase() == RAW_FAILED) return HAL_ERROR;
        if (bg95_mqtt_at_available()) return HAL_OK;
        if (HAL_GetTick() - start >= 1000u) return HAL_BUSY;
        UART_Poll();
        bg95_mqtt_step();
        HAL_Delay(1u);
    }
}

/* Decode the data line belonging to the current command. Its terminal result is handled separately. */
static void gnss_parse_reply(GnssAtCommand command, const char *line, GnssAtReply *reply)
{
    if (!reply) return;
    switch (command) {
    case GNSS_AT_POWER: {
        int value;
        char extra;
        if (sscanf(line, "+QGPS: %1d %c", &value, &extra) == 1) reply->value = value;
        break;
    }
    case GNSS_AT_PRIORITY: {
        int priority, state = -1;
        char extra;
        if (sscanf(line, "+QGPSCFG: \"priority\" , %1d , %1d %c", &priority, &state, &extra) == 2 ||
            sscanf(line, "+QGPSCFG: \"priority\" , %1d %c", &priority, &extra) == 1) {
            reply->value = priority;
            reply->radio_state = state;
        }
        break;
    }
    case GNSS_AT_FIX:
        if (strncmp(line, "+QGPSLOC:", 9u) == 0) {
            const char *fields = line + 9u;
            reply->fix_utc = bg95_fix_utc(fields);
            reply->value = reply->fix_utc != 0u ? 1 : -1;
            reply->position = reply->value == 1 ? gnss_parse_position(fields) : (GnssPosition){0};
        }
        break;
    case GNSS_AT_CN0:
        if (strncmp(line, "+QGPSGNMEA:", 11u) == 0) gnss_read_gsv_cn0(line + 11u, &reply->value);
        break;
    default:
        break;
    }
}

/* Treat an already stopped receiver, a busy fix and a missing fix as distinct outcomes. */
static HAL_StatusTypeDef gnss_cme(GnssAtCommand command, const char *line, GnssAtReply *reply)
{
    unsigned code;
    char extra;
    if (sscanf(line + 11u, " %3u %c", &code, &extra) == 1) {
        if (command == GNSS_AT_STOP && code == 505u) return HAL_OK;
        if (command == GNSS_AT_FIX && code == 503u) return HAL_BUSY;
        if (command == GNSS_AT_FIX && code == 516u) {
            reply->value = 0;
            return HAL_OK;
        }
    }
    return HAL_ERROR;
}

/* Transmit one GNSS command, then consume its data and final result while servicing socket notices. */
static HAL_StatusTypeDef gnss_command(GnssAtCommand command, GnssAtReply *reply)
{
    static const char *const commands[] = {
        [GNSS_AT_POWER] = "AT+QGPS?\r",
        [GNSS_AT_START] = "AT+QGPS=1\r",
        [GNSS_AT_STOP] = "AT+QGPSEND\r",
        [GNSS_AT_PRIORITY] = "AT+QGPSCFG=\"priority\"\r",
        [GNSS_AT_FIX] = "AT+QGPSLOC=2\r",
        [GNSS_AT_CN0] = "AT+QGPSGNMEA=\"GSV\"\r",
    };
    if (bg95.state != ST_COMMAND || !bg95_mqtt_tx_idle()) return HAL_BUSY;
    if (reply) *reply = (GnssAtReply){ .value = -1, .radio_state = -1 };

    const char *cmd = commands[command];
    if (UART_LOG_RAW)
    {
        uart_log_block("GPS TX",
                       "Command:       %s", cmd);
    }
    HAL_StatusTypeDef result = HAL_UART_Transmit(bg95.uart, (const uint8_t *)cmd,
                                                 (uint16_t)strlen(cmd), 200u);
    if (result != HAL_OK) {
        if (result != HAL_BUSY) bg95_enter(ST_RECOVER);
        return result;
    }

    /* QGPSEND has a longer response budget than the other queries. */
    const uint32_t timeout = command == GNSS_AT_STOP ? 5000u : 1000u;
    const uint32_t start = HAL_GetTick();
    while (HAL_GetTick() - start < timeout) {
        const char *line = bg95_at_read_line();
        if (!line) continue;
        if (UART_LOG_RAW)
        {
            uart_log_block("GPS RX",
                           "Response:      %s", line);
        }
        line += strspn(line, " \t\r\n");
        switch (bg95_at_result(line)) {
        case BG95_AT_OK:        return HAL_OK;
        case BG95_AT_ERROR:     return HAL_ERROR;
        case BG95_AT_CME_ERROR: return gnss_cme(command, line, reply);
        case BG95_AT_MORE:      gnss_parse_reply(command, line, reply); break;
        }
    }
    /* A late terminator could otherwise complete the next AT transaction. */
    bg95_enter(ST_RECOVER);
    return HAL_TIMEOUT;
}

/* Submit the single-argument priority command used by interactive GNSS operations. */
static HAL_StatusTypeDef gnss_set_priority(bool prefer_gnss)
{
    if (!bg95.uart) return HAL_ERROR;
    if (bg95.state != ST_COMMAND || !bg95_mqtt_tx_idle()) return HAL_BUSY;
    const char *cmd = prefer_gnss ? "AT+QGPSCFG=\"priority\",0\r" : "AT+QGPSCFG=\"priority\",1\r";
    HAL_StatusTypeDef tx = HAL_UART_Transmit(bg95.uart, (const uint8_t *)cmd, (uint16_t)strlen(cmd), 200u);
    if (tx != HAL_OK) {
        if (tx != HAL_BUSY) bg95_enter(ST_RECOVER);
        return tx;
    }
    const uint32_t started = HAL_GetTick();
    while (HAL_GetTick() - started < 1000u) {
        const char *line = bg95_at_read_line();
        if (!line) continue;
        Bg95AtResult result = bg95_at_result(line);
        if (result == BG95_AT_OK) return HAL_OK;
        if (result == BG95_AT_ERROR || result == BG95_AT_CME_ERROR) return HAL_ERROR;
    }
    bg95_enter(ST_RECOVER);
    return HAL_TIMEOUT;
}

/* Query GNSS power and change it only if the requested session state differs. */
static HAL_StatusTypeDef gnss_set_session(bool enabled, bool *was_on)
{
    GnssAtReply power;
    const HAL_StatusTypeDef result = gnss_command(GNSS_AT_POWER, &power);
    if (result != HAL_OK) return result;
    if (power.value != 0 && power.value != 1) return HAL_ERROR;

    const bool active = power.value == 1;
    if (was_on != NULL) *was_on = active;
    if (active == enabled) return HAL_OK;
    return gnss_command(enabled ? GNSS_AT_START : GNSS_AT_STOP, NULL);
}

/* Request radio ownership and poll for the matching priority and optional radio-state field. */
static HAL_StatusTypeDef gnss_select_radio(bool use_gnss)
{
    if (bg95.state != ST_COMMAND || !bg95_mqtt_tx_idle()) return HAL_BUSY;

    /* The readback decides whether the handover succeeded. */
    (void)gnss_set_priority(use_gnss);

    if (bg95.state != ST_COMMAND) return HAL_ERROR;

    const int expected_priority = use_gnss ? 0 : 1;
    const int expected_state = use_gnss ? 4 : 3;
    const uint32_t start = HAL_GetTick();
    uint32_t last_query = start - 100u;

    while (HAL_GetTick() - start < 5000u) {
        const uint32_t now = HAL_GetTick();

        if (now - last_query >= 100u) {
            GnssAtReply reply;
            last_query = now;

            HAL_StatusTypeDef result = gnss_command(GNSS_AT_PRIORITY, &reply);
            if (result != HAL_OK) return result;

            if (reply.value == expected_priority &&
                (reply.radio_state == -1 || reply.radio_state == expected_state))
                return HAL_OK;
        }

        (void)bg95_at_read_line();
    }

    return HAL_TIMEOUT;
}

/* Wait up to 60 seconds for an acceptable fix, yielding the radio for pending QoS 1 acknowledgments. */
static HAL_StatusTypeDef gnss_wait_fix(bool require_new_fix, GnssAtReply *fix, int *fix_state)
{
    const uint32_t poll_interval_ms = 1000u;
    const uint32_t start = HAL_GetTick();
    uint32_t last_poll = start - poll_interval_ms;
    uint64_t previous_utc = gnss_last_fix.utc;
    bool observed = false;

    while (HAL_GetTick() - start < GNSS_FIX_SEARCH_MS) {
        if (bg95_mqtt_phase() == RAW_FAILED) return HAL_ERROR;
        const uint32_t now = HAL_GetTick();
        if (now - last_poll >= poll_interval_ms) {
            last_poll = now;
            GnssAtReply reply;
            HAL_StatusTypeDef result = bg95_mqtt_ack_pending()
                ? HAL_BUSY : gnss_command(GNSS_AT_FIX, &reply);
            if (result != HAL_OK && result != HAL_BUSY) return result;
            if (bg95.state != ST_COMMAND || bg95_mqtt_phase() == RAW_FAILED) return HAL_ERROR;
            if (HAL_GetTick() - start >= GNSS_FIX_SEARCH_MS) return HAL_TIMEOUT;

            if (result == HAL_OK && reply.value != -1) {
                /* A fresh measurement must advance past a UTC value observed during this search. */
                if (reply.value == 1) {
                    if (!require_new_fix || (observed && reply.fix_utc > previous_utc)) {
                        *fix = reply;
                        *fix_state = 1;
                        return HAL_OK;
                    }
                    if (reply.fix_utc > previous_utc) previous_utc = reply.fix_utc;
                    *fix_state = -1;
                } else {
                    *fix_state = 0;
                }
                observed = true;
            } else if (result == HAL_OK) {
                *fix_state = -1;
            }

            /* Service a queued PUBACK on LTE, then restart GNSS within the original time budget. */
            if (result == HAL_BUSY && bg95_mqtt_ack_pending()) {
                result = gnss_select_radio(false);
                if (result == HAL_OK) result = gnss_drain_mqtt();
                if (result != HAL_OK) return result;
                if (HAL_GetTick() - start >= GNSS_FIX_SEARCH_MS) return HAL_TIMEOUT;
                result = gnss_set_session(true, NULL);
                if (result != HAL_OK) return result;
                if (HAL_GetTick() - start >= GNSS_FIX_SEARCH_MS) return HAL_TIMEOUT;
                result = gnss_select_radio(true);
                if (result != HAL_OK) return result;
            }
        }
        (void)bg95_at_read_line();
    }
    return HAL_TIMEOUT;
}

/* Own the entire GNSS measurement and hand the radio back to LTE before the app reply. */
static HAL_StatusTypeDef gnss_measure(bool enabled, bool require_new_fix,
                                      int *fix_state, int *peak_cn0)
{
    *fix_state = -1;
    *peak_cn0 = -1;
    if (bg95.uart == NULL) return HAL_ERROR;
    if (bg95.state != ST_COMMAND) return HAL_BUSY;

    HAL_StatusTypeDef result = gnss_drain_mqtt();
    if (result != HAL_OK) {
        if (bg95_mqtt_phase() == RAW_FAILED) bg95_enter(ST_RECOVER);
        return result;
    }

    bool was_on;
    result = gnss_set_session(enabled, &was_on);
    if (result != HAL_OK) return result;
    if (!enabled) {
        gnss_last_fix.utc = 0u;
        gnss_last_fix.position.valid = false;
        return HAL_OK;
    }

    result = gnss_select_radio(true);
    if (result == HAL_OK) {
        GnssAtReply fix = {0};
        result = gnss_wait_fix(require_new_fix, &fix, fix_state);
        const uint32_t measured_ms = HAL_GetTick();

        if (bg95.state == ST_COMMAND && bg95_mqtt_phase() != RAW_FAILED &&
            (result == HAL_OK || (require_new_fix && result == HAL_TIMEOUT))) {
            GnssAtReply signal;
            /* Read GSV while GNSS still owns the radio. */
            if (gnss_command(GNSS_AT_CN0, &signal) == HAL_OK)
                *peak_cn0 = signal.value;
        }
        if (result == HAL_OK && fix.fix_utc > gnss_last_fix.utc) {
            gnss_last_fix.utc = fix.fix_utc;
            gnss_last_fix.measured_ms = measured_ms;
            gnss_last_fix.peak_cn0 = *peak_cn0;
            gnss_last_fix.position = fix.position;
        }
    }
    if (bg95.state != ST_COMMAND) return result == HAL_OK ? HAL_ERROR : result;

    /* Restore LTE even after a fix timeout, then undo a newly started GNSS session on failure. */
    const HAL_StatusTypeDef lte = gnss_select_radio(false);
    if (lte != HAL_OK) result = lte;
    if (bg95_mqtt_phase() == RAW_FAILED) result = HAL_ERROR;

    if (result != HAL_OK && !was_on && bg95.state == ST_COMMAND) {
        const HAL_StatusTypeDef stop = gnss_command(GNSS_AT_STOP, NULL);
        if (stop != HAL_OK) {
            bg95_enter(ST_RECOVER);
            return stop;
        }
    }
    if (lte != HAL_OK || bg95_mqtt_phase() == RAW_FAILED) bg95_enter(ST_RECOVER);
    return result;
}

/* Reuse a recent fix for status.get, otherwise measure freshness before reporting -1, 0 or 1. */
int bg95_refresh_fix(int *peak_cn0)
{
    if (gnss_last_fix.utc != 0u &&
        HAL_GetTick() - gnss_last_fix.measured_ms < GNSS_FIX_MAX_AGE_MS) {
        *peak_cn0 = gnss_last_fix.peak_cn0;
        return 1;
    }

    int fix_state;
    const HAL_StatusTypeDef result = gnss_measure(true, true, &fix_state, peak_cn0);
    if (result == HAL_OK) return 1;
    return result == HAL_TIMEOUT && bg95.state == ST_COMMAND && fix_state == 0 ? 0 : -1;
}

static void uart_log_gps_set(bool enabled,
                             HAL_StatusTypeDef result,
                             int fix,
                             int peak_cn0)
{
    if (!uart_log_is_enabled())
        return;

    char cn0[20] = "N/A";

    if (peak_cn0 >= 0)
    {
        snprintf(cn0, sizeof cn0,
                 "%d dB-Hz", peak_cn0);
    }

    // Convert HAL result to readable text
    const char *state =
        result == HAL_OK      ? "OK" :
        result == HAL_BUSY    ? "BUSY" :
        result == HAL_TIMEOUT ? "TIMEOUT" :
                                "ERROR";

    uart_log_block("GPS SET",
                   "Requested:     %s\r\n"
                   "GNSS result:   %s\r\n"
                   "GPS fix:       %s\r\n"
                   "GPS CN0:       %s\r\n"
                   "Modem state:   %d\r\n"
                   "MQTT error:    %d",
                   enabled ? "ON" : "OFF",
                   state,
                   fix < 0 ? "N/A" : fix ? "YES" : "NO",
                   cn0,
                   (int)bg95.state,
                   bg95_mqtt_error());
}

/* Set GNSS power for the phone, rejecting shutdown during recording and replying after LTE handover. */
void bg95_gps_set(const Bg95Request *req)
{
    if (!req->enabled && bg95.app->recording) {
    	uart_log_block("GPS SET",
    	                   "Requested:     OFF\r\n"
    	                   "Result:        RECORDING ACTIVE");
        bg95_publish_reply(req, "\"ok\":false,\"error\":\"recording_active\"");
        return;
    }
    int fix_state, peak_cn0;
    HAL_StatusTypeDef result = gnss_measure(req->enabled, false, &fix_state, &peak_cn0);
    uart_log_gps_set(req->enabled,
                     result,
                     fix_state,
                     peak_cn0);
    if (bg95.state == ST_RECOVER) return;

    if (result != HAL_OK) {
        bg95_publish_reply(req, result == HAL_BUSY ? "\"ok\":false,\"error\":\"busy\""
                                                   : "\"ok\":false,\"error\":\"gps_error\"");
        return;
    }
    bg95.app->gps_enabled = req->enabled;
    if (!req->enabled) {
        /* The disable path explicitly requests WWAN priority before publishing success. */
        (void)gnss_set_priority(false);

        if (bg95.state == ST_RECOVER) return;
    }
    bg95_publish_reply(req, "\"ok\":true");
}

/* Request a fresh position and return the validated modem coordinates as JSON numbers. */
void bg95_position_get(const Bg95Request *req)
{
    if (!bg95.app->gps_enabled) {
    	uart_log_block("POSITION",
    	               "Result:        GPS DISABLED");
        bg95_publish_reply(req, "\"ok\":false,\"error\":\"gps_disabled\"");
        return;
    }

    int fix_state, peak_cn0;
    const HAL_StatusTypeDef result = gnss_measure(true, true, &fix_state, &peak_cn0);
    if (bg95.state != ST_COMMAND) return;
    if (bg95_mqtt_phase() != RAW_ONLINE) {
        bg95_enter(ST_RECOVER);
        return;
    }

    /* The cached position is committed only after an advancing fix. */
    if (result == HAL_OK && gnss_last_fix.position.valid) {
        char fields[80];
        const int n = snprintf(fields, sizeof fields,
                               "\"ok\":true,\"data\":{\"lat\":%s,\"lon\":%s}",
                               gnss_last_fix.position.lat, gnss_last_fix.position.lon);
        if (n > 0 && (size_t)n < sizeof fields) {
        	uart_log_block("POSITION",
        	                   "Latitude:      %s\r\n"
        	                   "Longitude:     %s",
        	                   gnss_last_fix.position.lat,
        	                   gnss_last_fix.position.lon);

        	    bg95_publish_reply(req, fields);
        	    return;
        }
    }

    const char *error = "\"ok\":false,\"error\":\"gps_error\"";
    if (result == HAL_TIMEOUT) error = "\"ok\":false,\"error\":\"no_fix\"";
    else if (result == HAL_BUSY) error = "\"ok\":false,\"error\":\"busy\"";
    uart_log_block("POSITION",
                   "Result:        %s",
                   result == HAL_TIMEOUT ? "NO FIX" :
                   result == HAL_BUSY ? "BUSY" :
                                        "GPS ERROR");
    bg95_publish_reply(req, error);
}
