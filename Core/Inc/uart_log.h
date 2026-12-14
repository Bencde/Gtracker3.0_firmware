#ifndef GTRACKER_UART_LOG_H
#define GTRACKER_UART_LOG_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Set to 1 to see diagnostics before the first UART1 command after reset. */
#ifndef UART_LOG_DEFAULT_ON
#define UART_LOG_DEFAULT_ON 1
#endif

/* Single foreground producer. The debug bridge always owns UART1 in debug mode. */
void uart_log_set_enabled(bool enabled);
bool uart_log_is_enabled(void);

/* Set 1 and the log will send detailed information*/
#define UART_LOG_RAW 0
/* send the formatted log packeges*/
void uart_log_block(const char *title, const char *fmt, ...)

/* One formatted line with a single trailing CRLF. Use "%s" for external text. */
#if defined(__GNUC__)
__attribute__((format(printf, 2, 3)));
#endif
void uart_log_printf(const char *format, ...);

/* Keep the existing timestamp and tag for modem startup diagnostics. */
void uart_log_mqtt(const char *tag, const char *text);

/* Exact bytes for the printf/_write adapter. No extra newline. */
void uart_log_write(const char *data, size_t length);

/* Called by UART_Poll. Only use the bounded flush before a fatal boot error. */
void uart_log_poll(void);
void uart_log_flush(uint32_t timeout_ms);

#endif
