/* Private contracts between the foreground scheduler and its boot, command and route modules. */
#ifndef BG95_INTERNAL_H
#define BG95_INTERNAL_H

#include "BG95.h"
#include <stddef.h>

enum { BG95_REPLY_BYTES = 192 };

/* Keep the state numbers printed by the existing UART diagnostics. */
typedef enum {
    ST_COMMAND = 0, ST_PUBLISH = 1, ST_WAIT_PUB_RESULT = 5,
    ST_SENT, ST_FAILED, ST_RECOVER, ST_BOOT_SEND, ST_BOOT_WAIT,
    ST_CSQ_SEND, ST_CSQ_WAIT, ST_CSQ_DONE, ST_ROUTE_READ
} Bg95State;

/* BG95.c binds the board objects. bg95_enter timestamps every task transition. */
typedef struct {
    UART_HandleTypeDef *uart;
    BG95_StatusApp *app;
    Bg95State state;
    uint32_t started;
    bool mqtt_ready;
} Bg95Runtime;
extern Bg95Runtime bg95;
void bg95_enter(Bg95State state);

/* Requests own their strings so the DMA and MQTT RX buffers can be reused immediately. */
typedef struct {
    const struct Bg95Command *command;
    char id[25];
    char app_id[23];
    char token[65];
    char pair_key[65];
    bool enabled;
    char route_cursor[18];
} Bg95Request;

/* Board and network startup, with nonblocking UART1 logging. */
void bg95_boot_start(void);
void bg95_boot_step(void);
BG95_RxResult bg95_boot_on_line(const char *line);
void bg95_log(const char *tag, const char *text);
void bg95_log_poll(void);

/* Text parsing shared by AT commands and the command envelope. */
const char *bg95_skip_spaces(const char *p);
bool bg95_take(const char **p, const char *literal);
bool bg95_read_number(const char **p, unsigned *out);
typedef enum { BG95_AT_MORE, BG95_AT_OK, BG95_AT_ERROR, BG95_AT_CME_ERROR } Bg95AtResult;
Bg95AtResult bg95_at_result(const char *line);
const char *bg95_at_read_line(void);

/* App command queue, session and staged QoS 1 reply. */
void bg95_requests_reset(void);
BG95_RxResult bg95_requests_receive(const char *json, size_t length);
const Bg95Request *bg95_active_request(void);
bool bg95_only_route_continuation(void);
void bg95_expire_pairing(void);
void bg95_clear_pairing(void);
void bg95_dispatch(const Bg95Request *req);
void bg95_publish_reply(const Bg95Request *req, const char *fields);
void bg95_submit_reply(void);
BG95_TaskResult bg95_finish_request(void);

/* Operations referenced by the command table, and their foreground continuations. */
void bg95_status_get(const Bg95Request *req);
bool bg95_status_on_line(const char *line);
void bg95_sensor_test(const Bg95Request *req);
void bg95_flash_test(const Bg95Request *req);
void bg95_adc_test(const Bg95Request *req);
void bg95_device_off(const Bg95Request *req);
void bg95_gps_set(const Bg95Request *req);
void bg95_position_get(const Bg95Request *req);
int bg95_refresh_fix(int *peak_cn0);
uint64_t bg95_fix_utc(const char *fields);
void bg95_gps_log(const char *tag, const char *value);

/* TIM2-triggered sampling and v1 route storage. */
void bg95_recording_set(const Bg95Request *req);
bool bg95_recording_step(void);
bool bg95_recording_on_line(const char *line);
HAL_StatusTypeDef bg95_route_begin(void);
bool bg95_route_has_slot(void);
bool bg95_route_append(int32_t lat_e6, int32_t lon_e6, uint32_t utc_seconds);
void bg95_route_get(const Bg95Request *req);
void bg95_route_page_step(const Bg95Request *req);

#endif
