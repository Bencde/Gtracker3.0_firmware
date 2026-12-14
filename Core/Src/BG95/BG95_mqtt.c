/* MQTT packets, QoS 1 acknowledgments and binary receive framing on TLS socket 7.
 * The DMA callback only counts bytes. UART_ReadLine calls the byte and prompt hooks in foreground. */
#include "BG95_mqtt.h"
#include "BG95_internal.h"
#include "BG95_config.h"
#include <stdio.h>
#include <string.h>

enum { RAW_ACK_QUEUE = 8 };

/* Fixed headers include the low flag bits required by MQTT 3.1.1. */
enum {
    RAW_HDR_CONNECT = 0x10, RAW_HDR_CONNACK = 0x20, RAW_HDR_PUBLISH = 0x30,
    RAW_HDR_PUBLISH_QOS1 = 0x32, RAW_HDR_PUBACK = 0x40, RAW_HDR_SUBSCRIBE = 0x82,
    RAW_HDR_SUBACK = 0x90, RAW_HDR_PINGREQ = 0xC0, RAW_HDR_PINGRESP = 0xD0, RAW_HDR_DISCONNECT = 0xE0
};
typedef enum { RAW_TX_IDLE, RAW_TX_AT, RAW_TX_PROMPT, RAW_TX_DATA, RAW_TX_RESULT } RawTx;
typedef enum { RAW_NONE, RAW_CONNACK, RAW_SUBACK, RAW_PUBACK, RAW_PINGRESP } RawReply;
typedef enum { RAW_RX_HEADER, RAW_RX_LENGTH, RAW_RX_BODY } RawRx;
enum { RAW_ERR_UART = 1, RAW_ERR_SEND, RAW_ERR_LINK, RAW_ERR_PACKET,
       RAW_ERR_CONNECT, RAW_ERR_SUBSCRIBE, RAW_ERR_TIMEOUT, RAW_ERR_BUFFER };

static const char raw_cmd_topic[] = BG95_TRACKER_PREFIX "/cmd";

static struct {
    UART_HandleTypeDef *uart;
    RawPhase phase;
    RawTx tx_state;
    RawReply waiting;
    RawRx rx_state;
    int error;
    bool reply_received, reply_timer, tx_waits_reply, published;
    uint16_t next_id, expected_id;
    uint32_t tx_at_ms, reply_at_ms, last_send_ms, last_rx_ms;
    char cmd[32];
    uint8_t tx[RAW_MAX_PACKET];
    uint16_t tx_len;
    uint8_t rx[RAW_MAX_PACKET + 1];
    uint8_t header, length_bytes;
    uint32_t urc_left, rx_length, rx_used;
    bool urc_ours;
    uint16_t ack[RAW_ACK_QUEUE];
    unsigned ack_head, ack_count;
} raw;

/* Latch the first transport fault for recovery and diagnostics. */
static void raw_fail(int error)
{
    if (raw.phase != RAW_FAILED) {
        raw.error = error;
        raw.phase = RAW_FAILED;
    }
}

/* Reset socket state after the previous asynchronous UART transmission has stopped. */
void bg95_mqtt_reset(void)
{
    memset(&raw, 0, sizeof raw);
}

/* Bind the open TLS socket and schedule MQTT CONNECT. */
void bg95_mqtt_opened(UART_HandleTypeDef *uart)
{
    raw.uart = uart;
    if (raw.phase == RAW_OFF) raw.phase = RAW_CONNECT;
}

/* Decode an MQTT packet identifier or string length in network byte order. */
static uint16_t raw_be16(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
}

/* Append a two-byte integer and advance the output pointer. */
static void raw_put16(uint8_t **p, uint16_t value)
{
    *(*p)++ = (uint8_t)(value >> 8);
    *(*p)++ = (uint8_t)value;
}

/* Append a length-prefixed MQTT string to the packet being assembled. */
static void raw_put_string(uint8_t **p, const char *s, size_t n)
{
    raw_put16(p, (uint16_t)n);
    memcpy(*p, s, n);
    *p += n;
}

/* Reserve a transmit frame and encode the MQTT variable-byte remaining length. */
static uint8_t *raw_frame(uint8_t header, size_t body_length)
{
    if (body_length > sizeof raw.tx - 3u) return NULL;
    unsigned i = 0;
    size_t remaining = body_length;
    raw.tx[i++] = header;
    do {
        uint8_t b = (uint8_t)(remaining & 0x7Fu);
        remaining >>= 7;
        if (remaining != 0u) b |= 0x80u;
        raw.tx[i++] = b;
    } while (remaining != 0u);
    raw.tx_len = (uint16_t)(i + body_length);
    return raw.tx + i;
}

/* Arm the timeout for a QSSLSEND transmit stage. */
static void raw_tx_state(RawTx state)
{
    raw.tx_state = state;
    raw.tx_at_ms = HAL_GetTick();
}

/* Prepare QSSLSEND and associate the expected broker response with this packet. */
static void raw_send(RawReply reply, uint16_t id)
{
    int n = snprintf(raw.cmd, sizeof raw.cmd, "AT+QSSLSEND=%u,%u\r",
                     (unsigned)RAW_SOCKET, (unsigned)raw.tx_len);
    if (n <= 0 || (size_t)n >= sizeof raw.cmd) {
        raw_fail(RAW_ERR_BUFFER);
        return;
    }
    raw.tx_waits_reply = reply != RAW_NONE;
    if (raw.tx_waits_reply) {
        raw.waiting = reply;
        raw.expected_id = id;
        raw.reply_received = false;
        raw.reply_timer = false;
    }
    raw_tx_state(RAW_TX_AT);
}

/* Build MQTT 3.1.1 CONNECT with clean session, credentials and a 120-second keepalive. */
static void raw_connect(void)
{
    static const uint8_t hdr[] = { 0, 4, 'M', 'Q', 'T', 'T', 4, 0xC2, 0, 120 };
    size_t id = strlen(MQTT_CLIENT), user = strlen(MQTT_USER), pass = strlen(MQTT_PASSWORD);
    uint8_t *p = raw_frame(RAW_HDR_CONNECT, sizeof hdr + 6u + id + user + pass);
    if (!p || !id || !user || !pass) {
        raw_fail(RAW_ERR_CONNECT);
        return;
    }
    memcpy(p, hdr, sizeof hdr);
    p += sizeof hdr;
    raw_put_string(&p, MQTT_CLIENT, id);
    raw_put_string(&p, MQTT_USER, user);
    raw_put_string(&p, MQTT_PASSWORD, pass);
    raw_send(RAW_CONNACK, 0);
}

/* Subscribe to the tracker command topic with packet ID 1 and QoS 1. */
static void raw_subscribe(void)
{
    size_t topic_len = sizeof raw_cmd_topic - 1u;
    uint8_t *p = raw_frame(RAW_HDR_SUBSCRIBE, 5u + topic_len);
    if (!p) {
        raw_fail(RAW_ERR_BUFFER);
        return;
    }
    raw.next_id = 1;
    raw_put16(&p, raw.next_id);
    raw_put_string(&p, raw_cmd_topic, topic_len);
    *p = 1;
    raw_send(RAW_SUBACK, raw.next_id);
}

/* Queue one QoS 1 reply once previous sends and inbound PUBACK obligations are clear. */
RawPublishResult bg95_mqtt_publish(const char *topic, const char *json)
{
    if (raw.phase != RAW_ONLINE) return RAW_INVALID;
    if (raw.tx_state != RAW_TX_IDLE || raw.waiting != RAW_NONE || raw.ack_count)
        return RAW_BUSY;
    size_t topic_len = strlen(topic), json_len = strlen(json);
    uint8_t *p = raw_frame(RAW_HDR_PUBLISH_QOS1, 4u + topic_len + json_len);
    if (!p || !topic_len) return RAW_INVALID;
    if (++raw.next_id == 0u) raw.next_id = 1u;
    raw_put_string(&p, topic, topic_len);
    raw_put16(&p, raw.next_id);
    memcpy(p, json, json_len);
    raw.published = false;
    raw_send(RAW_PUBACK, raw.next_id);
    return RAW_QUEUED;
}

/* Consume the broker acknowledgment for the outstanding application reply once. */
bool bg95_mqtt_take_puback(void)
{
    bool result = raw.published;
    raw.published = false;
    return result;
}

/* Validate an inbound PUBLISH, queue its QoS 1 acknowledgment and deliver a live command. */
static void raw_receive_publish(const uint8_t *p, uint32_t n)
{
    unsigned qos = (raw.header >> 1) & 3u;
    if ((raw.phase != RAW_ONLINE && raw.phase != RAW_SUBSCRIBE) || qos > 1 || n < 2) {
        raw_fail(RAW_ERR_PACKET);
        return;
    }
    size_t topic_len = raw_be16(p);
    size_t offset = 2u + topic_len;
    if (!topic_len || offset > n || (qos == 1 && n - offset < 2)) {
        raw_fail(RAW_ERR_PACKET);
        return;
    }
    /* Reserve the inbound PUBACK even when the publication is retained or addressed elsewhere. */
    if (qos == 1) {
        uint16_t id = raw_be16(p + offset);
        if (id == 0 || raw.ack_count == RAW_ACK_QUEUE) {
            raw_fail(id == 0 ? RAW_ERR_PACKET : RAW_ERR_BUFFER);
            return;
        }
        raw.ack[(raw.ack_head + raw.ack_count) % RAW_ACK_QUEUE] = id;
        ++raw.ack_count;
        offset += 2;
    }
    /* Only a live command on this tracker topic reaches the JSON queue. */
    if (!(raw.header & 1u) && topic_len == sizeof raw_cmd_topic - 1u &&
        memcmp(p + 2, raw_cmd_topic, topic_len) == 0 &&
        !memchr(p + offset, 0, n - offset)) {
        raw.rx[n] = 0;
        (void)bg95_requests_receive((const char *)p + offset, n - offset);
    }
}

/* Match broker responses to the outstanding exchange or pass an incoming PUBLISH to the command decoder. */
static void raw_mqtt_frame(void)
{
    uint32_t n = raw.rx_length;
    const uint8_t *p = raw.rx;
    switch (raw.header) {
    case RAW_HDR_CONNACK:
        if (raw.waiting != RAW_CONNACK || n != 2 || p[0] != 0) {
            raw_fail(RAW_ERR_PACKET);
        } else {
            if (p[1] == 0) raw.reply_received = true;
            else raw_fail(RAW_ERR_CONNECT);
        }
        return;
    case RAW_HDR_SUBACK:
        if (raw.waiting != RAW_SUBACK || n != 3 || raw_be16(p) != raw.expected_id) {
            raw_fail(RAW_ERR_PACKET);
        } else if (p[2] == 0 || p[2] == 1) {
            raw.reply_received = true;
        } else {
            raw_fail(RAW_ERR_SUBSCRIBE);
        }
        return;
    case RAW_HDR_PUBACK:
        if (n != 2) {
            raw_fail(RAW_ERR_PACKET);
            return;
        }
        if (raw.waiting == RAW_PUBACK && raw_be16(p) == raw.expected_id)
            raw.reply_received = true;
        return;
    case RAW_HDR_PINGRESP:
        if (n != 0) {
            raw_fail(RAW_ERR_PACKET);
            return;
        }
        if (raw.waiting == RAW_PINGRESP) raw.reply_received = true;
        return;
    default:
        if ((raw.header & 0xF0u) != RAW_HDR_PUBLISH) {
            raw_fail(RAW_ERR_PACKET);
            return;
        }
        break;
    }
    raw_receive_publish(p, n);
}

/* Consume the exact byte count from a receive URC, including embedded CR, LF, NUL or prompt bytes. */
bool BG95_RawRxByte(uint8_t c)
{
    if (raw.urc_left == 0) return false;
    --raw.urc_left;
    if (!raw.urc_ours || raw.phase == RAW_OFF || raw.phase == RAW_FAILED) return true;
    raw.last_rx_ms = HAL_GetTick();

    /* One MQTT frame can span URCs, and one URC can contain several frames. */
    switch (raw.rx_state) {
    case RAW_RX_HEADER:
        raw.header = c;
        raw.rx_length = 0;
        raw.length_bytes = 0;
        raw.rx_state = RAW_RX_LENGTH;
        break;
    case RAW_RX_LENGTH:
        raw.rx_length |= (uint32_t)(c & 0x7Fu) << (7u * raw.length_bytes++);
        if (raw.rx_length > RAW_MAX_PACKET || (raw.length_bytes == 4 && (c & 0x80u))) {
            raw_fail(RAW_ERR_PACKET);
        } else if (!(c & 0x80u)) {
            if (raw.rx_length == 0) {
                raw.rx_state = RAW_RX_HEADER;
                raw_mqtt_frame();
            } else {
                raw.rx_used = 0;
                raw.rx_state = RAW_RX_BODY;
            }
        }
        break;
    case RAW_RX_BODY:
        raw.rx[raw.rx_used++] = c;
        if (raw.rx_used == raw.rx_length) {
            raw.rx_state = RAW_RX_HEADER;
            raw_mqtt_frame();
        }
        break;
    }
    return true;
}

/* Recognize TLS socket notices and complete the modem side of a QSSLSEND transaction. */
bool bg95_mqtt_on_line(const char *line)
{
    unsigned socket;
    unsigned long length;
    if (sscanf(line, " +QSSLURC: \"recv\" , %u , %lu", &socket, &length) == 2) {
        raw.urc_left = (uint32_t)length;
        raw.urc_ours = socket == RAW_SOCKET;
        raw.last_rx_ms = HAL_GetTick();
        return true;
    }
    if (sscanf(line, " +QSSLURC: \"closed\" , %u", &socket) == 1) {
        if (socket == RAW_SOCKET && raw.phase != RAW_OFF) raw_fail(RAW_ERR_LINK);
        return true;
    }
    /* SEND OK starts the broker response clock even when the response arrived first. */
    if (raw.phase == RAW_OFF || raw.phase == RAW_FAILED || raw.tx_state == RAW_TX_IDLE)
        return false;
    line += strspn(line, " \t\r\n");
    size_t length_text = strlen(line);
    while (length_text && strchr(" \t\r\n", line[length_text - 1u])) --length_text;
    if (raw.tx_state == RAW_TX_RESULT && length_text == 7 && memcmp(line, "SEND OK", 7) == 0) {
        raw.last_send_ms = HAL_GetTick();
        if (raw.tx_waits_reply) {
            raw.reply_timer = true;
            raw.reply_at_ms = raw.last_send_ms;
        }
        raw.tx_state = RAW_TX_IDLE;
        return true;
    }
    if ((length_text == 5 && memcmp(line, "ERROR", 5) == 0) ||
        (length_text == 9 && memcmp(line, "SEND FAIL", 9) == 0) ||
        strncmp(line, "+CME ERROR:", 11) == 0) {
        raw_fail(RAW_ERR_SEND);
        return true;
    }
    return false;
}

/* Claim a bare UART prompt only while the modem is asking for the MQTT frame. */
bool BG95_OnPrompt(void)
{
    if (raw.phase == RAW_FAILED || raw.tx_state != RAW_TX_PROMPT) return false;
    raw_tx_state(RAW_TX_DATA);
    return true;
}

/* Advance one socket send or broker exchange and enforce receive, prompt and reply deadlines. */
void bg95_mqtt_step(void)
{
    if (raw.phase == RAW_OFF || raw.phase == RAW_FAILED) return;
    uint32_t now = HAL_GetTick();
    if ((raw.urc_left || raw.rx_state != RAW_RX_HEADER) &&
        (uint32_t)(now - raw.last_rx_ms) >= 10000u) { raw_fail(RAW_ERR_TIMEOUT); return; }

    /* A broker reply may already be buffered when the modem confirms SEND OK. */
    if (raw.waiting != RAW_NONE && raw.reply_timer) {
        if (raw.reply_received) {
            switch (raw.waiting) {
            case RAW_CONNACK: raw.phase = RAW_SUBSCRIBE; break;
            case RAW_SUBACK: raw.phase = RAW_ONLINE; break;
            case RAW_PUBACK: raw.published = true; break;
            default: break;
            }
            raw.waiting = RAW_NONE;
            raw.reply_timer = false;
        } else if ((uint32_t)(now - raw.reply_at_ms) >= 25000u) {
            raw_fail(RAW_ERR_TIMEOUT);
            return;
        }
    }

    /* Service pending inbound acknowledgments before subscriptions, data or keepalive. */
    if (raw.tx_state == RAW_TX_IDLE) {
        if (raw.ack_count != 0) {
            uint8_t *p = raw_frame(RAW_HDR_PUBACK, 2);
            raw_put16(&p, raw.ack[raw.ack_head]);
            raw.ack_head = (raw.ack_head + 1u) % RAW_ACK_QUEUE;
            --raw.ack_count;
            raw_send(RAW_NONE, 0);
        } else if (raw.waiting == RAW_NONE) {
            if (raw.phase == RAW_CONNECT) raw_connect();
            else if (raw.phase == RAW_SUBSCRIBE) raw_subscribe();
            else if ((uint32_t)(now - raw.last_send_ms) >= 60000u) {
                (void)raw_frame(RAW_HDR_PINGREQ, 0);
                raw_send(RAW_PINGRESP, 0);
            }
        }
        return;
    }

    /* UART IT retains the command or payload buffer until the current stage completes. */
    uint32_t limit = raw.tx_state == RAW_TX_RESULT ? 20000u : 4000u;
    if ((uint32_t)(now - raw.tx_at_ms) >= limit) {
        raw_fail(RAW_ERR_TIMEOUT);
        return;
    }
    if (raw.tx_state == RAW_TX_AT || raw.tx_state == RAW_TX_DATA) {
        bool command = raw.tx_state == RAW_TX_AT;
        uint8_t *data = command ? (uint8_t *)raw.cmd : raw.tx;
        uint16_t n = command ? (uint16_t)strlen(raw.cmd) : raw.tx_len;
        HAL_StatusTypeDef result = HAL_UART_Transmit_IT(raw.uart, data, n);
        if (result == HAL_OK) raw_tx_state(command ? RAW_TX_PROMPT : RAW_TX_RESULT);
        else if (result != HAL_BUSY) raw_fail(RAW_ERR_UART);
    }
}

/* Read the connection phase without exposing the transport buffers or timers. */
RawPhase bg95_mqtt_phase(void)
{
    return raw.phase;
}

/* Return the first socket failure code for GNSS UART diagnostics. */
int bg95_mqtt_error(void)
{
    return raw.error;
}

/* Test whether the QSSLSEND transaction has released the transmit side of UART4. */
bool bg95_mqtt_tx_idle(void)
{
    return raw.tx_state == RAW_TX_IDLE;
}

/* Indicate whether an incoming QoS 1 message still needs a PUBACK. */
bool bg95_mqtt_ack_pending(void)
{
    return raw.ack_count != 0u;
}

/* Report that the modem has announced binary bytes which UART4 is still receiving. */
bool bg95_mqtt_reading_urc(void)
{
    return raw.urc_left != 0u;
}

/* Check the quiet interval required by the GNSS drain and CSQ request. */
bool bg95_mqtt_at_available(void)
{
    return raw.tx_state == RAW_TX_IDLE && raw.waiting == RAW_NONE &&
           raw.ack_count == 0u && raw.urc_left == 0u;
}

/* A recording window also requires an online connection and a complete MQTT frame boundary. */
bool bg95_mqtt_can_sample(void)
{
    return raw.phase == RAW_ONLINE && raw.rx_state == RAW_RX_HEADER && bg95_mqtt_at_available();
}

/* Queue MQTT DISCONNECT after the shutdown reply has been acknowledged. */
void bg95_mqtt_disconnect(void)
{
    (void)raw_frame(RAW_HDR_DISCONNECT, 0u);
    raw_send(RAW_NONE, 0);
}

/* Retire the raw engine and report whether it is safe to send the teardown AT commands. */
bool bg95_mqtt_release_socket(void)
{
    const bool ready = raw.tx_state == RAW_TX_IDLE ||
                       (raw.phase == RAW_FAILED && raw.error == RAW_ERR_SEND);
    raw.phase = RAW_OFF;
    return ready;
}
