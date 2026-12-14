/* Version 1 flash route format, CRC-protected appends and cursor-based downloads during recording. */
#include "BG95_internal.h"
#include "BG95_config.h"
#include "BG95_mqtt.h"
#include "tracker_flash_layout.h"
#include "gtracker_system_clock.h"
#include <stdio.h>
#include <string.h>

enum { ROUTE_FLASH_VERSION = 1u };
static const uint32_t route_flash_magic = UINT32_C(0x54554F52); /* "ROUT" on this little-endian MCU. */

typedef struct {
    uint32_t magic, version, point_bytes, crc32;
} RouteFlashHeader;

typedef struct {
    int32_t lat_e6, lon_e6;       /* Signed decimal degrees scaled by one million. */
    uint32_t utc_seconds, crc32;  /* UTC Unix seconds and CRC of the preceding 12 bytes. */
} RouteFlashPoint;

_Static_assert(sizeof(RouteFlashHeader) == 16 && offsetof(RouteFlashHeader, crc32) == 12,
               "Route v1 header layout changed");
_Static_assert(sizeof(RouteFlashPoint) == 16 && offsetof(RouteFlashPoint, crc32) == 12,
               "Route v1 point layout changed");
_Static_assert(sizeof(RouteFlashHeader) == FLASH_ECC_UNIT_SIZE_BYTES,
               "The route header must fit in one ECC unit");

_Static_assert(TRACKER_ROUTE_FLASH_BASE >= TRACKER_TEST_FLASH_END &&
               TRACKER_ROUTE_FLASH_BASE % FLASH_SECTOR_SIZE_BYTES == 0u &&
               TRACKER_ROUTE_FLASH_END == TRACKER_ROUTE_FLASH_BASE + FLASH_SECTOR_SIZE_BYTES,
               "Route storage must occupy one dedicated erase sector");

_Static_assert(sizeof(RouteFlashPoint) == FLASH_ECC_UNIT_SIZE_BYTES,
               "Route point must fit in one ECC unit");

static uint32_t route_flash_next_address = UINT32_MAX;
static const uint32_t route_first_point = TRACKER_ROUTE_FLASH_BASE + sizeof(RouteFlashHeader);

/* A first-page request freezes the exclusive end for all its cursor continuations. */
static struct {
    uint32_t end, serial;
    char request_id[sizeof(((Bg95Request *)0)->id)];
    char token[sizeof(((Bg95Request *)0)->token)];
} route_snapshot;

static const char route_prefix[] = "\"ok\":true,\"data\":{\"points\":[";

enum {
    ROUTE_RECORDS_PER_STEP = 4u,
    ROUTE_RECORDS_PER_PAGE = 64u,
    ROUTE_SUFFIX_BYTES = sizeof "],\"next_cursor\":\"FFFFFFFF:FFFFFFFF\"}" - 1u
};

static struct {
    uint32_t next, stop;
    size_t used, capacity;
    char fields[BG95_REPLY_BYTES];
} route_page;

/* Find the first erased ECC slot by binary search. A partially programmed slot stays occupied. */
HAL_StatusTypeDef route_flash_init(void)
{
    route_flash_next_address = UINT32_MAX;

    HAL_StatusTypeDef result = FLASH_Wake();
    if (result != HAL_OK) return result;

    uint32_t first = 0u;
    uint32_t end = (TRACKER_ROUTE_FLASH_END - TRACKER_ROUTE_FLASH_BASE) /
                   FLASH_ECC_UNIT_SIZE_BYTES;
    uint8_t slot[FLASH_ECC_UNIT_SIZE_BYTES];

    /* The existing format is an append-only prefix of used slots, including the header. */
    while (first < end) {
        const uint32_t index = first + (end - first) / 2u;
        const uint32_t address = TRACKER_ROUTE_FLASH_BASE + index * FLASH_ECC_UNIT_SIZE_BYTES;
        result = FLASH_Read(address, slot, (uint32_t)sizeof slot);
        if (result != HAL_OK) return result;

        uint32_t i = 0u;
        while (i < FLASH_ECC_UNIT_SIZE_BYTES && slot[i] == UINT8_MAX) ++i;

        if (i == FLASH_ECC_UNIT_SIZE_BYTES) end = index;
        else first = index + 1u;
    }

    route_flash_next_address = TRACKER_ROUTE_FLASH_BASE + first * FLASH_ECC_UNIT_SIZE_BYTES;
    return HAL_OK;
}

/* Compute the reflected IEEE CRC-32 used by existing route headers and points. */
static uint32_t route_flash_crc32(const void *data, size_t length)
{
    const uint8_t *bytes = data;
    uint32_t crc = UINT32_MAX;

    for (size_t i = 0u; i < length; ++i) {
        crc ^= bytes[i];
        for (unsigned bit = 0u; bit < 8u; ++bit) {
            if ((crc & 1u) != 0u) crc = (crc >> 1) ^ UINT32_C(0xEDB88320);
            else crc >>= 1;
        }
    }
    return ~crc;
}

/* Invalidate old cursors, erase the route sector and verify the new v1 header before allowing writes. */
HAL_StatusTypeDef bg95_route_begin(void)
{
    HAL_StatusTypeDef result = FLASH_Wake();
    if (result != HAL_OK) return result;

    /* A failed erase or header program leaves the append pointer disabled. */
    route_flash_next_address = UINT32_MAX;

    route_snapshot.end = 0u;
    result = FLASH_Erase256K(TRACKER_ROUTE_FLASH_BASE);
    if (result != HAL_OK) return result;

    RouteFlashHeader header = {
        .magic = route_flash_magic,
        .version = ROUTE_FLASH_VERSION,
        .point_bytes = FLASH_ECC_UNIT_SIZE_BYTES
    };
    header.crc32 = route_flash_crc32(&header, offsetof(RouteFlashHeader, crc32));

    result = FLASH_ProgramPage(TRACKER_ROUTE_FLASH_BASE,
                               (const uint8_t *)&header, sizeof header);
    if (result != HAL_OK) return result;

    /* Read back the full ECC unit before publishing the first append address. */
    uint8_t readback[sizeof header];
    result = FLASH_Read(TRACKER_ROUTE_FLASH_BASE, readback, sizeof readback);
    if (result != HAL_OK) return result;
    if (memcmp(&header, readback, sizeof header) != 0) return HAL_ERROR;

    route_flash_next_address = TRACKER_ROUTE_FLASH_BASE + FLASH_ECC_UNIT_SIZE_BYTES;
    return HAL_OK;
}

/* Check available space and ECC alignment without allowing an append beyond the route sector. */
bool bg95_route_has_slot(void)
{
    const uint32_t address = route_flash_next_address;
    return address >= TRACKER_ROUTE_FLASH_BASE + FLASH_ECC_UNIT_SIZE_BYTES &&
           address <= TRACKER_ROUTE_FLASH_END - FLASH_ECC_UNIT_SIZE_BYTES &&
           address % FLASH_ECC_UNIT_SIZE_BYTES == 0u;
}

/* Write one complete v1 ECC unit. A failed program invalidates the append pointer. */
bool bg95_route_append(int32_t lat_e6, int32_t lon_e6, uint32_t utc_seconds)
{
    if (!bg95_route_has_slot()) return false;
    RouteFlashPoint point = { .lat_e6 = lat_e6, .lon_e6 = lon_e6, .utc_seconds = utc_seconds };
    point.crc32 = route_flash_crc32(&point, offsetof(RouteFlashPoint, crc32));
    if (FLASH_Wake() != HAL_OK ||
        FLASH_ProgramPage(route_flash_next_address, (const uint8_t *)&point, sizeof point) != HAL_OK) {
        route_flash_next_address = UINT32_MAX;
        return false;
    }
    route_flash_next_address += sizeof point;
    return true;
}

/* Distinguish an erased route from a v1 header validated by identity, size and CRC. */
static HAL_StatusTypeDef route_flash_read_header(bool *empty)
{
    RouteFlashHeader header;
    HAL_StatusTypeDef result = FLASH_Read(TRACKER_ROUTE_FLASH_BASE,
                                         (uint8_t *)&header, sizeof header);
    if (result != HAL_OK) return result;

    *empty = header.magic == UINT32_MAX && header.version == UINT32_MAX &&
             header.point_bytes == UINT32_MAX && header.crc32 == UINT32_MAX;
    if (*empty) return HAL_OK;

    if (header.magic != route_flash_magic ||
        header.version != ROUTE_FLASH_VERSION ||
        header.point_bytes != sizeof(RouteFlashPoint) ||
        header.crc32 != route_flash_crc32(&header, offsetof(RouteFlashHeader, crc32)))
        return HAL_ERROR;

    return HAL_OK;
}

/* Read one slot and report corrupt or out-of-range points separately from flash I/O failures. */
static HAL_StatusTypeDef route_flash_read_point(uint32_t address,
                                               RouteFlashPoint *point, bool *valid)
{
    HAL_StatusTypeDef result = FLASH_Read(address, (uint8_t *)point, sizeof *point);
    if (result != HAL_OK) return result;

    *valid = point->lat_e6 >= -90000000 && point->lat_e6 <= 90000000 &&
             point->lon_e6 >= -180000000 && point->lon_e6 <= 180000000 &&
             point->crc32 == route_flash_crc32(point, offsetof(RouteFlashPoint, crc32));

    return HAL_OK;
}

/* Prepare one page for the current snapshot before returning to the cooperative flash reader. */
static void route_prepare_page(const Bg95Request *req)
{
    uint32_t address = route_first_point;
    if (req->route_cursor[0] == '\0') {
        /* Replays of the opening request reuse their original end even as samples append. */
        if (route_snapshot.end == 0u ||
            strcmp(route_snapshot.request_id, req->id) != 0 ||
            strcmp(route_snapshot.token, req->token) != 0) {
            bool empty;
            if (route_flash_read_header(&empty) != HAL_OK) {
                bg95_publish_reply(req, "\"ok\":false,\"error\":\"flash_error\"");
                return;
            }

            const uint32_t end = empty ? route_first_point : route_flash_next_address;
            if (end < route_first_point || end > TRACKER_ROUTE_FLASH_END ||
                (end - route_first_point) % sizeof(RouteFlashPoint) != 0u) {
                bg95_publish_reply(req, "\"ok\":false,\"error\":\"flash_error\"");
                return;
            }

            route_snapshot.end = end;
            ++route_snapshot.serial;
            strcpy(route_snapshot.request_id, req->id);
            strcpy(route_snapshot.token, req->token);
        }
    } else {
        /* Continuations must identify the active snapshot, session and a slot within its end. */
        unsigned long serial, slot;
        char extra;

        if (route_snapshot.end == 0u ||
            strcmp(route_snapshot.token, req->token) != 0 ||
            sscanf(req->route_cursor, "%8lx:%8lx%c", &serial, &slot, &extra) != 2 ||
            serial != route_snapshot.serial || slot == 0u ||
            slot >= (route_snapshot.end - route_first_point) / sizeof(RouteFlashPoint)) {
            bg95_publish_reply(req, "\"ok\":false,\"error\":\"route_changed\"");
            return;
        }

        address += (uint32_t)slot * sizeof(RouteFlashPoint);
    }

    /* Reserve the packet header, request ID and worst-case cursor before adding points. */
    const size_t mqtt_overhead = sizeof BG95_TRACKER_PREFIX "/reply/" - 1u +
                                 strlen(req->app_id) + 7u;
    const size_t envelope = sizeof "{\"id\":\"\",}" - 1u + strlen(req->id);
    size_t json_limit = BG95_REPLY_BYTES - 1u;

    if (mqtt_overhead >= RAW_MAX_PACKET) {
        bg95_publish_reply(req, "\"ok\":false,\"error\":\"route_reply_too_small\"");
        return;
    }
    if (json_limit > RAW_MAX_PACKET - mqtt_overhead)
        json_limit = RAW_MAX_PACKET - mqtt_overhead;

    if (json_limit < envelope + sizeof route_prefix - 1u + ROUTE_SUFFIX_BYTES) {
        bg95_publish_reply(req, "\"ok\":false,\"error\":\"route_reply_too_small\"");
        return;
    }

    /* Work through at most 64 candidate slots per page and four per foreground step. */
    route_page.next = address;
    route_page.stop = address + ROUTE_RECORDS_PER_PAGE * sizeof(RouteFlashPoint);
    if (route_page.stop > route_snapshot.end)
        route_page.stop = route_snapshot.end;

    route_page.capacity = json_limit - envelope;
    route_page.used = sizeof route_prefix - 1u;
    memcpy(route_page.fields, route_prefix, sizeof route_prefix);
    bg95_enter(ST_ROUTE_READ);
}

/* Borrow the 55 MHz profile for page preparation and release it on both success and error. */
void bg95_route_get(const Bg95Request *req)
{
    if (FLASH_Wake() != HAL_OK) {
        bg95_publish_reply(req, "\"ok\":false,\"error\":\"flash_error\"");
        return;
    }
    const bool raised_here = HAL_RCC_GetHCLKFreq() == 24000000U && TrackerClock_Run55MHz() == HAL_OK;
    route_prepare_page(req);
    if (raised_here) (void)TrackerClock_Run24MHz();
}

/* Read at most four slots per iteration and publish a bounded page with its continuation cursor. */
void bg95_route_page_step(const Bg95Request *req)
{
    bool full = false;

    for (unsigned i = 0u; i < ROUTE_RECORDS_PER_STEP && route_page.next < route_page.stop; ++i) {
        RouteFlashPoint point;
        bool valid;

        if (route_flash_read_point(route_page.next, &point, &valid) != HAL_OK) {
            bg95_publish_reply(req, "\"ok\":false,\"error\":\"flash_error\"");
            return;
        }

        if (valid) {
            /* Integer formatting preserves six decimal places and signed sub-degree coordinates. */
            char json[48];
            const unsigned long lat =
                (unsigned long)(point.lat_e6 < 0 ? -point.lat_e6 : point.lat_e6);
            const unsigned long lon =
                (unsigned long)(point.lon_e6 < 0 ? -point.lon_e6 : point.lon_e6);
            const bool first = route_page.used == sizeof route_prefix - 1u;

            const int n = snprintf(json, sizeof json,
                                   "%s{\"lat\":%s%lu.%06lu,\"lon\":%s%lu.%06lu}",
                                   first ? "" : ",",
                                   point.lat_e6 < 0 ? "-" : "", lat / 1000000ul, lat % 1000000ul,
                                   point.lon_e6 < 0 ? "-" : "", lon / 1000000ul, lon % 1000000ul);

            if (n < 0 || (size_t)n >= sizeof json ||
                route_page.used + (size_t)n + ROUTE_SUFFIX_BYTES > route_page.capacity) {
                if (first) {
                    bg95_publish_reply(req, "\"ok\":false,\"error\":\"route_reply_too_small\"");
                    return;
                }

                /* Leave this unconsumed slot for the next page. */
                full = true;
                break;
            }

            memcpy(route_page.fields + route_page.used, json, (size_t)n);
            route_page.used += (size_t)n;
        }

        /* Consume invalid records too, so continuation through a damaged slot makes progress. */
        route_page.next += sizeof point;
    }

    if (!full && route_page.next < route_page.stop) return;

    /* Keep a fixed snapshot end across repeated requests while later samples are appended. */
    char cursor[sizeof req->route_cursor + 2u] = "null";
    if (route_page.next < route_snapshot.end) {
        const unsigned long slot =
            (route_page.next - route_first_point) / sizeof(RouteFlashPoint);

        snprintf(cursor, sizeof cursor, "\"%08lx:%08lx\"",
                 (unsigned long)route_snapshot.serial, slot);
    }

    const size_t remaining = route_page.capacity - route_page.used + 1u;
    const int n = snprintf(route_page.fields + route_page.used, remaining,
                           "],\"next_cursor\":%s}", cursor);
    if (n < 0 || (size_t)n >= remaining) {
        bg95_publish_reply(req, "\"ok\":false,\"error\":\"route_reply_too_small\"");
        return;
    }

    bg95_publish_reply(req, route_page.fields);
}
