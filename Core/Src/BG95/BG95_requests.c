/* Decode phone requests, authorize the pairing lease, queue commands and stage correlated QoS 1 replies. */
#include "BG95_internal.h"
#include "BG95_config.h"
#include "BG95_mqtt.h"
#include "rng.h"
#include <stdio.h>
#include <string.h>

enum {
    F_ID = 1u, F_OP = 2u, F_TOKEN = 4u, F_APP_ID = 8u, F_PAIR_KEY = 16u,
    F_ENABLED = 32u, F_ROUTE_CURSOR = 64u,
    PAIR_FIELDS = F_ID | F_OP | F_APP_ID | F_PAIR_KEY,
    SESSION_FIELDS = F_ID | F_OP | F_TOKEN,
    SWITCH_FIELDS = SESSION_FIELDS | F_ENABLED,
    PAIR_LEASE_S = 180
};

struct Bg95Command {
    const char *name;
    void (*run)(const Bg95Request *req);
    unsigned fields;
};

/* Slot zero is active. Slot one can be filled from MQTT while a handler is waiting for AT. */
static struct {
    Bg95Request queue[2];
    unsigned count;
    char topic[sizeof(BG95_TRACKER_PREFIX) + 80];
    char payload[BG95_REPLY_BYTES];
} requests;
static uint32_t pair_started_ms;

/* Check the fixed-width alphanumeric Flutter installation identifier. */
static bool valid_app_id(const char id[23])
{
    static const char letters[] = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz";
    return id[22] == '\0' && strspn(id, letters) == 22u;
}

/* Check that the application state holds a complete session and a valid reply address. */
static bool active_peer(void)
{
    return bg95.app && valid_app_id(bg95.app->app_id)
        && bg95.app->session_token[0] != '\0'
        && memchr(bg95.app->session_token, '\0', sizeof bg95.app->session_token) != NULL;
}

/* Validate the pair reply address or recheck the session that originally queued this request. */
static bool request_peer_valid(const Bg95Request *r)
{
    if (r->command->fields == PAIR_FIELDS) return valid_app_id(r->app_id);
    return active_peer() && strcmp(bg95.app->app_id, r->app_id) == 0
        && strcmp(bg95.app->session_token, r->token) == 0;
}

/* Drop queued requests and staged replies when the transport is reinitialized. */
void bg95_requests_reset(void)
{
    memset(&requests, 0, sizeof requests);
}

/* Give the scheduler the current request while the queue owns its storage. */
const Bg95Request *bg95_active_request(void)
{
    return requests.count ? &requests.queue[0] : NULL;
}

/* A single cursor continuation may wait for a scheduled recording window. */
bool bg95_only_route_continuation(void)
{
    return requests.count == 1u && requests.queue[0].route_cursor[0] != '\0';
}

/* End the active lease after unpair, shutdown acknowledgment or lease expiry. */
void bg95_clear_pairing(void)
{
    tracker.session_token[0] = '\0';
    tracker.app_id[0] = '\0';
    pair_started_ms = 0u;
}

/* Check expiry before each foreground task iteration, including during network startup. */
void bg95_expire_pairing(void)
{
    if (tracker.session_token[0] && (uint32_t)(HAL_GetTick() - pair_started_ms) >= PAIR_LEASE_S * 1000u)
        bg95_clear_pairing();
}

/* Add the request ID and reply topic to the handler's JSON fields. */
void bg95_publish_reply(const Bg95Request *req, const char *fields)
{
    if (!request_peer_valid(req)) {
        bg95_enter(ST_FAILED);
        return;
    }
    int length = snprintf(requests.payload, sizeof requests.payload,
                          "{\"id\":\"%s\",%s}", req->id, fields);
    if (length <= 0 || (size_t)length >= sizeof requests.payload) {
        bg95_enter(ST_FAILED);
        return;
    }
    length = snprintf(requests.topic, sizeof requests.topic,
                      BG95_TRACKER_PREFIX "/reply/%s", req->app_id);
    bg95_enter(length > 0 && (size_t)length < sizeof requests.topic ? ST_PUBLISH : ST_FAILED);
}

/* Retry a busy sender on the next step and wait for PUBACK once the reply is queued. */
void bg95_submit_reply(void)
{
    RawPublishResult result = bg95_mqtt_publish(requests.topic, requests.payload);
    if (result == RAW_QUEUED) bg95_enter(ST_WAIT_PUB_RESULT);
    else if (result == RAW_INVALID) bg95_enter(ST_FAILED);
}

/* Issue one token per installation and refresh the lease on a retry by the same phone. */
static void pair(const Bg95Request *req)
{
    static const char pair_key[] = BG95_PAIR_KEY;
    if (!pair_key[0] || strcmp(req->pair_key, pair_key) != 0) {
        bg95_publish_reply(req, "\"ok\":false,\"error\":\"invalid_pair_key\"");
        return;
    }
    if (tracker.session_token[0] && strcmp(tracker.app_id, req->app_id) != 0) {
        bg95_publish_reply(req, "\"ok\":false,\"error\":\"busy\"");
        return;
    }

    /* Commit the new session only after all four hardware RNG reads succeed. */
    if (!tracker.session_token[0]) {
        char token[33];
        for (unsigned i = 0; i < 4u; ++i) {
            uint32_t word;
            if (!hrng.Instance || HAL_RNG_GenerateRandomNumber(&hrng, &word) != HAL_OK) {
                bg95_publish_reply(req, "\"ok\":false,\"error\":\"rng_unavailable\"");
                return;
            }
            snprintf(token + 8u * i, 9u, "%08lx", (unsigned long)word);
        }
        strcpy(tracker.app_id, req->app_id);
        strcpy(tracker.session_token, token);
    }

    /* Pair replies use the installation ID provided by this request. */
    pair_started_ms = HAL_GetTick();
    char fields[128];
    snprintf(fields, sizeof fields, "\"ok\":true,\"session_token\":\"%s\",\"lease_s\":%u",
             tracker.session_token, (unsigned)PAIR_LEASE_S);
    bg95_publish_reply(req, fields);
}

/* Extend the lease only after staging a valid response for the active peer. */
static void session_renew(const Bg95Request *req)
{
    char fields[40];
    snprintf(fields, sizeof fields, "\"ok\":true,\"lease_s\":%u", (unsigned)PAIR_LEASE_S);
    bg95_publish_reply(req, fields);
    if (bg95.state == ST_PUBLISH) pair_started_ms = HAL_GetTick();
}

/* Keep the reply topic valid until the unpair confirmation receives its PUBACK. */
static void unpair(const Bg95Request *req)
{
    bg95_publish_reply(req, "\"ok\":true");
}

/* This table is the map from the Flutter wire protocol to the owning module. */
static const struct Bg95Command commands[] = {
    { "pair",          pair,               PAIR_FIELDS },
    { "session.renew", session_renew,      SESSION_FIELDS },
    { "status.get",    bg95_status_get,    SESSION_FIELDS },
    { "gps.set",       bg95_gps_set,       SWITCH_FIELDS },
    { "position.get",  bg95_position_get,  SESSION_FIELDS },
    { "recording.set", bg95_recording_set, SWITCH_FIELDS },
    { "route.get",     bg95_route_get,     SESSION_FIELDS },
    { "sensor.test",   bg95_sensor_test,   SESSION_FIELDS },
    { "flash.test",    bg95_flash_test,    SESSION_FIELDS },
    { "adc.test",      bg95_adc_test,      SESSION_FIELDS },
    { "device.off",    bg95_device_off,    SESSION_FIELDS },
    { "unpair",        unpair,             SESSION_FIELDS }
};

/* Look up a command by its complete, case-sensitive operation name. */
static const struct Bg95Command *find_command(const char *name)
{
    for (size_t i = 0; i < sizeof commands / sizeof commands[0]; ++i) {
        if (strcmp(name, commands[i].name) == 0) return &commands[i];
    }
    return NULL;
}

/* Revalidate the queued peer immediately before invoking its handler. */
void bg95_dispatch(const Bg95Request *req)
{
    if (!request_peer_valid(req)) {
        bg95_enter(ST_FAILED);
        return;
    }
    req->command->run(req);
    if (bg95.state == ST_COMMAND)
        bg95_publish_reply(req, "\"ok\":false,\"error\":\"not_implemented\"");
}

/* Retire the completed request and promote the one waiting behind it. */
BG95_TaskResult bg95_finish_request(void)
{
    bool sent = bg95.state == ST_SENT;
    if (requests.count) {
        if (sent && requests.queue[0].command->run == unpair) bg95_clear_pairing();
        if (--requests.count) requests.queue[0] = requests.queue[1];
    }
    bg95_enter(ST_COMMAND);
    return sent ? BG95_REPLY_SENT : BG95_REPLY_FAILED;
}

/* Read exactly four hexadecimal digits from a JSON Unicode escape. */
static bool hex4(const char **p, uint32_t *out)
{
    uint32_t n = 0;
    for (unsigned i = 0; i < 4u; ++i) {
        unsigned c = (unsigned char)**p;
        if      (c >= '0' && c <= '9') n = n * 16u + c - '0';
        else if (c >= 'a' && c <= 'f') n = n * 16u + c - 'a' + 10u;
        else if (c >= 'A' && c <= 'F') n = n * 16u + c - 'A' + 10u;
        else return false;
        ++*p;
    }
    *out = n;
    return true;
}

/* Decode an escaped pairing-key character into UTF-8 while reserving the string terminator. */
static size_t key_escape(const char **p, char *dst, size_t cap)
{
    static const char codes[] = "\"\\/bfnrt", chars[] = "\"\\/\b\f\n\r\t";
    if (!**p || cap <= 1u) return 0;
    char c = *(*p)++;
    const char *s = strchr(codes, c);
    if (s) { *dst = chars[s - codes]; return 1; }
    uint32_t u, low;
    if (c != 'u' || !hex4(p, &u) || u == 0u) return 0;
    /* Combine a UTF-16 surrogate pair before emitting the UTF-8 bytes. */
    if (u >= 0xd800u && u <= 0xdbffu) {
        if (strncmp(*p, "\\u", 2u) != 0) return 0;
        *p += 2;
        if (!hex4(p, &low) || low < 0xdc00u || low > 0xdfffu) return 0;
        u = 0x10000u + (u - 0xd800u) * 1024u + low - 0xdc00u;
    } else if (u >= 0xdc00u && u <= 0xdfffu) return 0;

    size_t n;
    uint8_t prefix;
    if (u < 0x80u) {
        n = 1u; prefix = 0;
    } else if (u < 0x800u) {
        n = 2u; prefix = 0xc0u;
    } else if (u < 0x10000u) {
        n = 3u; prefix = 0xe0u;
    } else {
        n = 4u; prefix = 0xf0u;
    }
    if (cap <= n) return 0;
    for (size_t i = n; i > 1u; --i) {
        dst[i - 1u] = (char)(0x80u | (u & 0x3fu));
        u >>= 6;
    }
    dst[0] = (char)(u | prefix);
    return n;
}

/* Copy one bounded JSON string, permitting escapes only for the configurable pairing key. */
static bool quoted_text(const char **p, char *dst, size_t cap, bool key_escapes)
{
    if (!bg95_take(p, "\"")) return false;
    while (**p != '"') {
        unsigned char c = (unsigned char)**p;
        if (c < 0x20u || cap <= 1u) return false;
        ++*p;
        if (c == '\\') {
            size_t n = key_escapes ? key_escape(p, dst, cap) : 0u;
            if (!n) return false;
            dst += n;
            cap -= n;
        } else {
            *dst++ = (char)c;
            --cap;
        }
    }
    *dst = '\0';
    ++*p;
    return true;
}

/* Read an identifier or field name using the protocol's plain-string form. */
static bool quoted(const char **p, char *dst, size_t cap)
{
    return quoted_text(p, dst, cap, false);
}

/* Decode one named field and return its presence bit. A zero bit rejects the request. */
static unsigned read_request_field(const char **p, const char *key, Bg95Request *req)
{
    if (strcmp(key, "id") == 0)
        return quoted(p, req->id, sizeof req->id) && req->id[0] ? F_ID : 0u;
    if (strcmp(key, "op") == 0) {
        char name[16];
        if (!quoted(p, name, sizeof name)) return 0u;
        req->command = find_command(name);
        return req->command ? F_OP : 0u;
    }
    if (strcmp(key, "session_token") == 0)
        return quoted(p, req->token, sizeof req->token) ? F_TOKEN : 0u;
    if (strcmp(key, "app_id") == 0)
        return quoted(p, req->app_id, sizeof req->app_id) ? F_APP_ID : 0u;
    if (strcmp(key, "pair_key") == 0)
        return quoted_text(p, req->pair_key, sizeof req->pair_key, true) ? F_PAIR_KEY : 0u;
    if (strcmp(key, "cursor") == 0)
        return quoted(p, req->route_cursor, sizeof req->route_cursor) && req->route_cursor[0]
                   ? F_ROUTE_CURSOR : 0u;
    if (strcmp(key, "enabled") == 0) {
        if (bg95_take(p, "true")) req->enabled = true;
        else if (bg95_take(p, "false")) req->enabled = false;
        else return 0u;
        return F_ENABLED;
    }
    return 0u;
}

/* Validate the entire JSON object before allocating either slot in the command queue. */
BG95_RxResult bg95_requests_receive(const char *json, size_t length)
{
    if (bg95.state == ST_RECOVER || !json || length == 0u || json[0] != '{')
        return BG95_RX_OTHER;

    const char *p = json + 1;
    Bg95Request r = {0};
    unsigned seen = 0u;

    /* Field order is free, but duplicate keys, unknown fields and extra bytes are rejected. */
    do {
        char key[16];
        if (!quoted(&p, key, sizeof key) || !bg95_take(&p, ":")) return BG95_RX_OTHER;
        unsigned bit = read_request_field(&p, key, &r);
        if (!bit || (seen & bit)) return BG95_RX_OTHER;
        seen |= bit;
    } while (bg95_take(&p, ","));
    if (!r.command || !bg95_take(&p, "}") || (size_t)(p - json) != length) return BG95_RX_OTHER;

    /* The optional cursor augments just the route.get schema. */
    if (r.command->run == bg95_route_get) seen &= ~(unsigned)F_ROUTE_CURSOR;
    if (seen != r.command->fields)
        return BG95_RX_OTHER;

    /* Pair supplies its destination explicitly. Other operations inherit the authenticated peer. */
    if (r.command->fields == PAIR_FIELDS) {
        if (!valid_app_id(r.app_id))
            return BG95_RX_OTHER;
    } else {
        if (!active_peer() || strcmp(bg95.app->session_token, r.token) != 0)
            return BG95_RX_OTHER;

        strcpy(r.app_id, bg95.app->app_id);
    }

    /* QoS 1 redelivery of an already queued request does not execute it twice. */
    for (unsigned i = 0u; i < requests.count; ++i) {
        if (r.command == requests.queue[i].command &&
            strcmp(r.id, requests.queue[i].id) == 0 &&
            strcmp(r.token, requests.queue[i].token) == 0 &&
            strcmp(r.app_id, requests.queue[i].app_id) == 0)
            return BG95_RX_HANDLED;
    }

    if (requests.count >= sizeof requests.queue / sizeof requests.queue[0])
        return BG95_RX_FULL;

    requests.queue[requests.count++] = r;
    return BG95_RX_HANDLED;
}
