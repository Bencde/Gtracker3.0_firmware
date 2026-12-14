/*
 * retarget.c
 *
 *  Created on: Aug 19, 2026
 *      Author: bencd
 */

#include "retarget.h"
#include "uart_log.h"

int _write(int file, char *ptr, int len)
{
    (void)file;
    if (len > 0) uart_log_write(ptr, (size_t)len);
    return len;
}
