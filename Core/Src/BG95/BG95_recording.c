/* Periodic GNSS recording. The TIM2 interrupt sets a flag, and all modem and flash work runs in foreground. */
#include "BG95_internal.h"
#include "BG95_mqtt.h"
#include "tim.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef enum {
    REC_IDLE, REC_SET_GNSS, REC_START_GNSS, REC_FIX, REC_SET_LTE, REC_CHECK_LTE, REC_DONE
} RecordingPhase;
enum {
    REC_GNSS_WINDOW_MS = 3000u, REC_FIX_POLL_MS = 500u,
    REC_AT_TIMEOUT_MS = 1000u, REC_LTE_TIMEOUT_MS = 5000u
};
static volatile bool recording_sample_due;
static struct {
    RecordingPhase phase;
    bool waiting, observed_fix_state, lte_ready;
    uint32_t since, delay, gnss_since, lte_since;
    uint64_t last_utc, reply_utc;
    struct {
        int32_t lat_e6, lon_e6;
        uint32_t utc_seconds;
    } point;
} rec;

/* Start a new recording only after the timer is ready and the new route header is durable. */
static const char *recording_start(void)
{
    if (bg95.app->recording) return NULL;
    if (!bg95.app->gps_enabled) return "gps_disabled";

    if (HAL_TIM_Base_GetState(&htim2) != HAL_TIM_STATE_READY)
        return "timer_error";

    /* Prepare the sector once, before arming the timer. A repeated ON is already satisfied. */
    const HAL_StatusTypeDef result = bg95_route_begin();
    if (result == HAL_BUSY) return "busy";
    if (result != HAL_OK) return "flash_error";

    recording_sample_due = false;
    rec.last_utc = 0u;

    /* The first sample is due after one complete hardware period. */
    __HAL_TIM_SET_COUNTER(&htim2, 0u);
    __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_UPDATE);

    if (HAL_TIM_Base_Start_IT(&htim2) != HAL_OK)
        return "timer_error";

    bg95.app->recording = true;
    return NULL;
}

/* Stop TIM2 updates and clear the pending sample only after the HAL confirms success. */
static HAL_StatusTypeDef recording_stop_timer(void)
{
    const HAL_StatusTypeDef result = HAL_TIM_Base_Stop_IT(&htim2);
    if (result == HAL_OK) {
        __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_UPDATE);
        recording_sample_due = false;
        bg95.app->recording = false;
    }
    return result;
}

/* Execute recording.set once and return the result of that same operation. */
void bg95_recording_set(const Bg95Request *req)
{
    const char *error = NULL;
    if (req->enabled) {
        error = recording_start();
    } else if (bg95.app->recording && recording_stop_timer() != HAL_OK) {
        error = "timer_error";
    }
    if (!error) {
        bg95_publish_reply(req, "\"ok\":true");
        return;
    }
    char fields[64];
    snprintf(fields, sizeof fields, "\"ok\":false,\"error\":\"%s\"", error);
    bg95_publish_reply(req, fields);
}

/* Read one comma-terminated decimal degree and scale its first six fractional digits to microdegrees. */
static bool route_read_coord(const char **fields, int32_t limit, int32_t *value)
{
    const char *p = *fields + strspn(*fields, " \t");
    char *end;
    const long degrees = strtol(p, &end, 10);
    if (end == p || degrees < -limit || degrees > limit) return false;

    int32_t fraction = 0;
    if (*end == '.') {
        ++end;
        if (*end < '0' || *end > '9') return false;
        for (int32_t place = 100000; *end >= '0' && *end <= '9'; ++end, place /= 10) {
            if ((degrees == limit || degrees == -limit) && *end != '0') return false;
            fraction += (*end - '0') * place;
        }
    }

    end += strspn(end, " \t");
    if (*end != ',') return false;
    *value = (int32_t)degrees * 1000000 + (*p == '-' ? -fraction : fraction);
    *fields = end + 1;
    return true;
}

/* Convert a validated GNSS fix key (1980..2079) into whole UTC Unix seconds. */
static uint32_t route_utc_seconds(uint64_t utc)
{
    static const uint16_t month_start[] = {
        0, 31, 59, 90, 120, 151, 181, 212, 243, 273, 304, 334, 365
    };
    const uint32_t date = (uint32_t)(utc / 1000000000u);
    const uint32_t time = (uint32_t)(utc % 1000000000u) / 1000u;
    const uint32_t year = date / 10000u;
    const uint32_t month = date / 100u % 100u, day = date % 100u;

    /* The supported century range needs only the divide-by-four leap year rule. */
    const bool leap = year % 4u == 0u;
    const uint32_t month_days = month_start[month] - month_start[month - 1u];
    if (day > month_days + (month == 2u && leap)) return 0u;

    const uint32_t years = year - 1970u;
    const uint32_t days = years * 365u + (years + 1u) / 4u + month_start[month - 1u] +
                          (month > 2u && leap) + day - 1u;
    return days * 86400u + (time / 10000u) * 3600u + (time / 100u % 100u) * 60u +
           time % 100u;
}

/* Start a recording phase and arm its delay. The LTE deadline starts at the priority change. */
static void recording_enter(RecordingPhase phase, uint32_t delay)
{
    rec.phase = phase;
    rec.since = HAL_GetTick();
    rec.delay = delay;
    rec.waiting = rec.lte_ready = false;
    rec.reply_utc = 0u;
    if (phase == REC_SET_LTE) rec.lte_since = rec.since;
}

/* Release sampling ownership and enter modem recovery after an ambiguous AT timeout. */
static void recording_at_fault(void)
{
    recording_enter(REC_IDLE, 0u);
    recording_sample_due = false;
    bg95_enter(ST_RECOVER);
}

/* Advance the outstanding recording command on its response lines and validate fix freshness. */
bool bg95_recording_on_line(const char *line)
{
    if (!rec.waiting || bg95.state != ST_COMMAND) return false;
    line += strspn(line, " \t\r\n");

    /* Stage coordinates and UTC until the final OK confirms this particular observation. */
    if (rec.phase == REC_FIX && strncmp(line, "+QGPSLOC:", 9u) == 0) {
        const char *fields = line + 9u;
        const uint64_t utc = bg95_fix_utc(fields);
        rec.reply_utc = 0u;

        if (utc != 0u) {
            const char *coords = strchr(fields, ',') + 1u;
            rec.point.utc_seconds = route_utc_seconds(utc);
            if (rec.point.utc_seconds != 0u &&
                route_read_coord(&coords, 90, &rec.point.lat_e6) &&
                route_read_coord(&coords, 180, &rec.point.lon_e6))
                rec.reply_utc = utc;
        }
        return true;
    }

    /* Sampling resumes normal MQTT work only after observing WWAN priority and ready state. */
    unsigned priority, state;
    char extra;
    if (rec.phase == REC_CHECK_LTE &&
        sscanf(line, "+QGPSCFG: \"priority\" , %1u , %1u %c",
               &priority, &state, &extra) == 2) {
        rec.lte_ready = priority == 1u && state == 3u;
        return true;
    }

    Bg95AtResult result = bg95_at_result(line);
    if (result == BG95_AT_MORE) return false;
    const bool ok = result == BG95_AT_OK;
    const bool cme = result == BG95_AT_CME_ERROR;

    unsigned error = 0u;
    if (cme) (void)sscanf(line + 11u, " %3u", &error);

    switch (rec.phase) {
    case REC_SET_GNSS:
        recording_enter(ok ? REC_START_GNSS : REC_SET_LTE, 0u);
        break;

    case REC_START_GNSS:
        /* 504 means already running. A busy 503 gets another attempt in 200 ms. */
        if (ok || error == 504u) recording_enter(REC_FIX, 0u);
        else if (error == 503u) recording_enter(REC_START_GNSS, 200u);
        else recording_enter(REC_SET_LTE, 0u);
        break;

    case REC_FIX: {
        /* The first observed state is the baseline. Only an advancing UTC produces a point. */
        const bool has_fix = ok && rec.reply_utc != 0u;
        const bool newer = has_fix && rec.reply_utc > rec.last_utc;
        const bool fresh = newer && rec.observed_fix_state;
        if (newer) rec.last_utc = rec.reply_utc;
        if (has_fix || error == 516u) rec.observed_fix_state = true;

        if (fresh) {
            recording_enter(REC_SET_LTE, 0u);
        } else {
            rec.point.utc_seconds = 0u;
            const bool retry = ok || error == 516u || error == 503u;
            recording_enter(retry ? REC_FIX : REC_SET_LTE, retry ? REC_FIX_POLL_MS : 0u);
        }
        break;
    }

    case REC_SET_LTE:
        if (ok) recording_enter(REC_CHECK_LTE, 500u);
        else recording_at_fault();
        break;

    case REC_CHECK_LTE:
        recording_enter(ok && rec.lte_ready ? REC_DONE : REC_CHECK_LTE, 100u);
        break;

    default:
        return false;
    }
    return true;
}

/* Schedule the next recording AT command within the GNSS and WWAN time windows. */
static void recording_measure_step(void)
{
    /* The periodic sampler uses the two-argument priority commands from the original recording flow. */
    static const char *const command[] = {
        [REC_SET_GNSS]   = "AT+QGPSCFG=\"priority\",0,0\r",
        [REC_START_GNSS] = "AT+QGPS=1\r",
        [REC_FIX]        = "AT+QGPSLOC=2\r",
        [REC_SET_LTE]    = "AT+QGPSCFG=\"priority\",1,0\r",
        [REC_CHECK_LTE]  = "AT+QGPSCFG=\"priority\"\r"
    };
    const uint32_t now = HAL_GetTick();

    /* Await the current terminator before switching owners or transmitting a new command. */
    if (rec.waiting) {
        if (now - rec.since >= REC_AT_TIMEOUT_MS) recording_at_fault();
        return;
    }

    /* An app request preempts acquisition, except for one route-page continuation. */
    if (rec.phase < REC_SET_LTE &&
        (now - rec.gnss_since >= REC_GNSS_WINDOW_MS ||
         bg95_mqtt_phase() != RAW_ONLINE ||
         ((bg95_mqtt_ack_pending() || bg95_active_request()) && !bg95_only_route_continuation()))) {
        rec.point.utc_seconds = 0u;
        recording_enter(REC_SET_LTE, 0u);
        return;
    }

    if (rec.phase >= REC_SET_LTE && now - rec.lte_since >= REC_LTE_TIMEOUT_MS) {
        recording_at_fault();
        return;
    }
    if (now - rec.since < rec.delay || bg95_mqtt_reading_urc()) return;

    const char *cmd = command[rec.phase];
    const HAL_StatusTypeDef result =
        HAL_UART_Transmit_IT(bg95.uart, (const uint8_t *)cmd, (uint16_t)strlen(cmd));
    if (result == HAL_OK) {
        rec.waiting = true;
        rec.since = now;
    } else if (result != HAL_BUSY) {
        recording_at_fault();
    }
}

/* Run a due sample only when the foreground, the UART and the packet receiver can yield. */
bool bg95_recording_step(void)
{
    if (bg95.state == ST_RECOVER) {
        recording_enter(REC_IDLE, 0u);
        return false;
    }

    if (rec.phase == REC_IDLE) {
        if (!bg95.app || !bg95.uart || !bg95.app->recording || !recording_sample_due ||
            bg95.state != ST_COMMAND || (bg95_active_request() && !bg95_only_route_continuation()) ||
            !bg95_mqtt_can_sample())
            return false;

        recording_sample_due = false;
        if (!bg95_route_has_slot()) {
            (void)recording_stop_timer();
            return false;
        }
        rec.observed_fix_state = false;
        rec.point.utc_seconds = 0u;
        recording_enter(REC_SET_GNSS, 0u);
        rec.gnss_since = rec.since;
    }

    /* Each foreground call advances at most one transmit stage. */
    if (rec.phase != REC_DONE) recording_measure_step();
    if (rec.phase == REC_DONE) {
        /* Commit after LTE is ready, and stop if flash fills or a write fails. */
        if (rec.point.utc_seconds != 0u && bg95.app->recording) {
            if (!bg95_route_append(rec.point.lat_e6, rec.point.lon_e6, rec.point.utc_seconds) ||
                !bg95_route_has_slot())
                (void)recording_stop_timer();
        }
        recording_sample_due = false; /* Coalesce timer ticks that arrived during this sample. */
        recording_enter(REC_IDLE, 0u);
    }
    return rec.phase != REC_IDLE;
}

/* Called by the board's TIM2 callback. The ISR only sets the single pending sample flag. */
void BG95_RecordingTimerElapsed(void)
{
    recording_sample_due = true;
}
