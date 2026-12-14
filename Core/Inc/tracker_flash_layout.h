#ifndef TRACKER_FLASH_LAYOUT_H
#define TRACKER_FLASH_LAYOUT_H

#include <stdint.h>
#include "Flash.h"

/* Flash offsets, with exclusive end addresses. */
#define TRACKER_TEST_FLASH_BASE  UINT32_C(0x00040000)
#define TRACKER_TEST_FLASH_END   UINT32_C(0x00080000)
#define TRACKER_ROUTE_FLASH_BASE TRACKER_TEST_FLASH_END
#define TRACKER_ROUTE_FLASH_BASE  TRACKER_TEST_FLASH_END
#define TRACKER_ROUTE_FLASH_END   (TRACKER_ROUTE_FLASH_BASE + FLASH_SECTOR_SIZE_BYTES)

_Static_assert(TRACKER_TEST_FLASH_BASE % FLASH_SECTOR_SIZE_BYTES == 0u &&
               TRACKER_TEST_FLASH_END - TRACKER_TEST_FLASH_BASE == FLASH_SECTOR_SIZE_BYTES,
               "The flash test region must be one complete erase sector");
_Static_assert(TRACKER_ROUTE_FLASH_BASE < TRACKER_ROUTE_FLASH_END,
               "The route region must fit in the configured flash");

#endif
