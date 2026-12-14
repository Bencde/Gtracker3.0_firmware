/* Private interface to the MQTT 3.1.1 stream carried by BG95 TLS socket 7. */
#ifndef BG95_MQTT_H
#define BG95_MQTT_H

#include "BG95.h"

enum { RAW_SOCKET = 7, RAW_MAX_PACKET = 1460 };
typedef enum { RAW_OFF, RAW_CONNECT, RAW_SUBSCRIBE, RAW_ONLINE, RAW_FAILED } RawPhase;
typedef enum { RAW_QUEUED, RAW_BUSY, RAW_INVALID } RawPublishResult;

/* Reset only when the previous interrupt-driven modem TX has stopped. */
void bg95_mqtt_reset(void);
/* Start CONNECT on a TLS socket already opened by the boot state machine. */
void bg95_mqtt_opened(UART_HandleTypeDef *uart);
/* Advance one transmit, acknowledgment or keepalive stage. */
void bg95_mqtt_step(void);
/* Claim a socket URC or the terminal result of a QSSLSEND transaction. */
bool bg95_mqtt_on_line(const char *line);
/* Copy one reply into the QoS 1 transmit buffer or report that the sender is busy. */
RawPublishResult bg95_mqtt_publish(const char *topic, const char *json);
/* Consume the PUBACK event for the previously submitted reply. */
bool bg95_mqtt_take_puback(void);

/* Inspect connection progress and the first latched transport fault. */
RawPhase bg95_mqtt_phase(void);
int bg95_mqtt_error(void);
/* Test whether the modem's transmit command has released UART4. */
bool bg95_mqtt_tx_idle(void);
/* Test whether the MCU owes a PUBACK for a received PUBLISH. */
bool bg95_mqtt_ack_pending(void);
/* Test whether more binary bytes belong to the current receive notification. */
bool bg95_mqtt_reading_urc(void);
/* CSQ and blocking GNSS need idle TX, no queued/outstanding ACK and a complete URC. */
bool bg95_mqtt_at_available(void);
/* Recording additionally requires an online client at an MQTT frame boundary. */
bool bg95_mqtt_can_sample(void);

/* Send DISCONNECT once the device.off reply has been acknowledged. */
void bg95_mqtt_disconnect(void);
/* Stop the raw engine and indicate whether UART4 is ready for teardown commands. */
bool bg95_mqtt_release_socket(void);

#endif
