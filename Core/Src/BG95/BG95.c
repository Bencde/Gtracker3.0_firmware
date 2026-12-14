/* Coordinates modem startup and one iteration of the tracker foreground loop.
 * Board power sequencing precedes BG95_StatusInit. main.c then starts UART DMA,
 * initializes route storage, calls BG95_MQTT_Init, and polls UART before MQTT_TaskStep. */
#include "BG95_internal.h"
#include "uart_log.h"
#include "BG95_mqtt.h"
#include "BG95_config.h"
#include "Gtracker_system.h"

Bg95Runtime bg95;

/* Timestamp transitions using unsigned ticks so callers can measure elapsed time across wrap. */
void bg95_enter(Bg95State state)
{
    bg95.state = state;
    bg95.started = HAL_GetTick();
}

/* Bind the main loop's mutable status and discard the previous connection's transport and queue. */
void BG95_StatusInit(UART_HandleTypeDef *uart, BG95_StatusApp *app)
{
    bg95_mqtt_reset();
    bg95_requests_reset();
    bg95 = (Bg95Runtime){ .uart = uart, .app = app, .state = ST_COMMAND };
}

/* Start the AT boot sequence once the board, flash and UART are initialized. */
void BG95_MQTT_Init(void)
{
    if (bg95.uart && bg95.state == ST_COMMAND && !bg95.mqtt_ready)
        bg95_boot_start();
}

/* Expose the subscription state only after its successful foreground transition. */
bool BG95_MQTT_IsReady(void)
{
    return bg95.mqtt_ready && bg95.state != ST_RECOVER;
}

/* A received line belongs to the socket, sampler, signal query or boot command, in that order. */
BG95_RxResult BG95_OnLine(const char *line)
{
    if (!bg95.uart || !line) return BG95_RX_OTHER;
    line = bg95_skip_spaces(line);
    if (bg95_mqtt_on_line(line)) return BG95_RX_HANDLED;
    if (bg95_recording_on_line(line)) return BG95_RX_HANDLED;
    if (bg95_status_on_line(line)) return BG95_RX_HANDLED;
    if (bg95.state == ST_BOOT_WAIT) return bg95_boot_on_line(line);
    return BG95_RX_OTHER;
}

/* Advance MQTT unless the CSQ reader owns the outstanding AT response. */
static void poll_transport(void)
{
    if (bg95.state == ST_RECOVER) return;
    if (bg95.state != ST_CSQ_WAIT) bg95_mqtt_step();

    RawPhase phase = bg95_mqtt_phase();
    if (phase == RAW_FAILED) {
        bg95.mqtt_ready = false;
        bg95_enter(ST_RECOVER);
    } else if (phase == RAW_ONLINE && !bg95.mqtt_ready) {
        bg95.mqtt_ready = true;
        uart_log_mqtt("READY", BG95_TRACKER_PREFIX "/cmd");
        StopFlashGreen();
    }
}

/* Service the current UART owner, then advance one boot, command or reply step. */
BG95_TaskResult MQTT_TaskStep(void)
{
    bg95_expire_pairing();

    /* An active sample finishes its radio handover before MQTT can drive UART4. */
    if (bg95_recording_step()) return BG95_NO_EVENT;
    poll_transport();

    const Bg95Request *req = bg95_active_request();
    switch (bg95.state) {
    case ST_BOOT_SEND:
    case ST_BOOT_WAIT:
        bg95_boot_step();
        break;
    case ST_COMMAND:
        if (bg95.mqtt_ready && req) bg95_dispatch(req);
        break;
    case ST_CSQ_SEND:
    case ST_CSQ_WAIT:
    case ST_CSQ_DONE:
        bg95_status_get(req);
        break;
    case ST_ROUTE_READ:
        bg95_route_page_step(req);
        break;
    case ST_PUBLISH:
        bg95_submit_reply();
        break;
    case ST_WAIT_PUB_RESULT:
        if (bg95_mqtt_take_puback()) bg95_enter(ST_SENT);
        break;
    case ST_SENT:
    case ST_FAILED:
        return bg95_finish_request();
    case ST_RECOVER:
        return BG95_NEEDS_RECOVERY;
    }
    return bg95.state == ST_RECOVER ? BG95_NEEDS_RECOVERY : BG95_NO_EVENT;
}
