/* Shared AT text helpers and the foreground UART4 read used during synchronous modem operations. */
#include "BG95_internal.h"
#include "BG95_mqtt.h"
#include "UART_system.h"
#include <string.h>

/* Skip the horizontal whitespace allowed before modem fields and JSON tokens. */
const char *bg95_skip_spaces(const char *p)
{
    return p + strspn(p, " \t");
}

/* Consume a literal and advance the caller only when the whole literal matches. */
bool bg95_take(const char **p, const char *literal)
{
    const char *s = bg95_skip_spaces(*p);
    size_t n = strlen(literal);
    if (strncmp(s, literal, n) != 0) return false;
    *p = s + n;
    return true;
}

/* Read an unsigned decimal modem field in the range 0 through 65535. */
bool bg95_read_number(const char **p, unsigned *out)
{
    const char *s = bg95_skip_spaces(*p);
    uint32_t n = 0;
    if (*s < '0' || *s > '9') return false;
    do {
        n = n * 10u + (unsigned)(*s++ - '0');
        if (n > 65535u) return false;
    } while (*s >= '0' && *s <= '9');
    *p = s;
    *out = (unsigned)n;
    return true;
}

/* Recognize terminal AT responses while allowing surrounding modem whitespace. */
Bg95AtResult bg95_at_result(const char *line)
{
    line += strspn(line, " \t\r\n");
    size_t length = strlen(line);
    while (length && strchr(" \t\r\n", line[length - 1u])) --length;
    if (length == 2u && memcmp(line, "OK", 2u) == 0) return BG95_AT_OK;
    if (length == 5u && memcmp(line, "ERROR", 5u) == 0) return BG95_AT_ERROR;
    if (strncmp(line, "+CME ERROR:", 11u) == 0) return BG95_AT_CME_ERROR;
    return BG95_AT_MORE;
}

/* Let raw socket URCs claim each line first. Yield 1 ms when UART4 has no complete line. */
const char *bg95_at_read_line(void)
{
    /* Accept LOGON/OFF during GNSS waits without routing this AT reply twice. */
    UART_PollConsole();
    const char *line = UART_ReadLine(&rx4);
    if (!line) {
        HAL_Delay(1u);
        return NULL;
    }
    return bg95_mqtt_on_line(line) ? NULL : line;
}
