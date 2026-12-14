/* UART1 diagnostics. Only foreground code modifies this queue. The HAL interrupt
 * uses the first entry until TX is ready again. No ISR or DMA changes are needed. */
#include "uart_log.h"
#include "UART_system.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

enum { LOG_SLOTS = 12u, LOG_BYTES = 256u };
typedef struct {
    char data[LOG_BYTES];
    uint16_t length;
} LogEntry;

static bool isLogOn = UART_LOG_DEFAULT_ON != 0;
static LogEntry entries[LOG_SLOTS];
static unsigned first, count;  /* count includes the in-flight entry */
static bool sending;

bool uart_log_is_enabled(void)
{
    return isLogOn && !isDebugOn;
}

/* The HAL may still be reading entries[first]. Never reuse that slot early. */
static void discard_pending(void)
{
    if (sending && huart1.gState == HAL_UART_STATE_READY) sending = false;
    count = sending ? 1u : 0u;
}

void uart_log_set_enabled(bool enabled)
{
    isLogOn = enabled;
    if (!enabled) discard_pending();
}

static void release_first(void)
{
    first = (first + 1u) % LOG_SLOTS;
    --count;
}

void uart_log_poll(void)
{
    if (count == 0u) return;
    if (!uart_log_is_enabled()) {
        discard_pending();
        return;
    }
    if (huart1.gState != HAL_UART_STATE_READY) return;

    if (sending) {
        release_first();
        sending = false;
        if (count == 0u) return;
    }

    const LogEntry *entry = &entries[first];
    HAL_StatusTypeDef result = HAL_UART_Transmit(
        &huart1, (const uint8_t *)entry->data, entry->length, 100);
    if (result == HAL_OK) sending = true;
    else if (result != HAL_BUSY) release_first();  /* Drop a failed record. */
}

/* A full queue drops the new diagnostic, never delaying UART4 or MQTT. */
static LogEntry *reserve_entry(void)
{
    if (!uart_log_is_enabled()) return NULL;
    if (count == LOG_SLOTS) uart_log_poll();
    if (count == LOG_SLOTS) return NULL;
    return &entries[(first + count) % LOG_SLOTS];
}

static void commit_entry(LogEntry *entry, size_t length)
{
    entry->length = (uint16_t)length;
    ++count;
    uart_log_poll();
}

void uart_log_printf(const char *format, ...)
{
    LogEntry *entry = reserve_entry();
    if (entry == NULL || format == NULL) return;

    va_list args;
    va_start(args, format);
    int n = vsnprintf(entry->data, sizeof entry->data, format, args);
    va_end(args);
    if (n <= 0) return;

    /* HAL uses an explicit byte count. Reserve two bytes for the terminator. */
    size_t len = (size_t)n;
    if (len > LOG_BYTES - 2u) len = LOG_BYTES - 2u;
    while (len && (entry->data[len - 1u] == '\r' || entry->data[len - 1u] == '\n'))
        --len;
    entry->data[len++] = '\r';
    entry->data[len++] = '\n';
    commit_entry(entry, len);
}

void uart_log_block(const char *title, const char *fmt, ...)
{
    static const char bar[] = "----------------------------";
    static const char end[] = "\r\n----------------------------\r\n";

    // Reserve one entry in the UART log queue
    LogEntry *e = reserve_entry();

    if (!e || !title || !fmt)
        return;

    // Calculate centered title position
    int n = (int)strlen(title);

    if (n > 26)
        n = 26;

    int left = (26 - n) / 2;

    // Generate header
    int h = snprintf(e->data, sizeof e->data,
                     "%.*s %.*s %.*s\r\n",
                     left, bar,
                     n, title,
                     26 - n - left, bar);

    if (h != 30)
        return;

    // Reserve space for the footer
    size_t cap = sizeof e->data - 30u - (sizeof end - 1u);
    char *body = e->data + 30;

    // Format message
    va_list args;
    va_start(args, fmt);

    int len = vsnprintf(body, cap + 1u, fmt, args);

    va_end(args);

    if (len < 0)
        return;

    size_t used = (size_t)len < cap ? (size_t)len : cap;

    // Remove unnecessary line endings
    while (used && (body[used - 1] == '\r' ||
                    body[used - 1] == '\n'))
    {
        --used;
    }

    // Append footer
    memcpy(body + used, end, sizeof end - 1u);

    // Start interrupt-driven transmission
    commit_entry(e, 30u + used + sizeof end - 1u);
}

void uart_log_mqtt(const char *tag, const char *text)
{
    if (!uart_log_is_enabled() || !tag || !text)
        return;

    uart_log_block("MQTT",
                   "Time:          %lu ms\r\n"
                   "Event:         %s\r\n"
                   "Data:          %.88s",
                   (unsigned long)HAL_GetTick(),
                   tag,
                   text);
}

void uart_log_write(const char *data, size_t length)
{
    if (data == NULL) return;
    while (length != 0u) {
        LogEntry *entry = reserve_entry();
        if (!entry) return;
        const size_t n = length < LOG_BYTES ? length : LOG_BYTES;
        memcpy(entry->data, data, n);
        commit_entry(entry, n);
        data += n;
        length -= n;
    }
}

void uart_log_flush(uint32_t timeout_ms)
{
    if (!uart_log_is_enabled() || count == 0u) return;
    const uint32_t started = HAL_GetTick();
    while (count != 0u && HAL_GetTick() - started < timeout_ms)
        uart_log_poll();
}
