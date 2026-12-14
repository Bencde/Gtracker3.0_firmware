/*
 * UART_system.c
 *
 *  Created on: Nov 19, 2026
 *      Author: bencd
 */


#include "UART_system.h"
#include "uart_log.h"

static volatile uint32_t bridge_full_port;
static volatile uint32_t bridge_uart1_error;
static volatile uint32_t bridge_uart4_error;
static volatile HAL_StatusTypeDef bridge_tx_status = HAL_OK;

/* UART_ReadLine removes CR/LF. Accept exact, uppercase commands in normal mode. */
static void UART_CommandHandler(const char *line)
{
    if (strcmp(line, "LOGON") == 0) {
        uart_log_set_enabled(true);
    } else if (strcmp(line, "LOGOFF") == 0) {
        uart_log_set_enabled(false);
    } else if (strcmp(line, "DEBUGON") == 0) {
        isDebugOn = true;
    } else if (strcmp(line, "DEBUGOFF") == 0) {
        isDebugOn = false;
    }
}

static uint32_t DebugBridge_CheckOff(bool line_start)
{
    static const uint8_t command[] = "DEBUGOFF";
    static bool wait_started;
    static uint32_t last_rx_total;
    static uint32_t last_rx_tick;

    const uint32_t start = rx1.read_total;
    const uint32_t total = rx1.rx_total;
    const uint32_t available = total - start;

    if (available == 0u || available >= UART_DMA_LEN) {
        wait_started = false;
        return 0u;
    }

    const volatile uint8_t *dma = rx1.dma;
    const uint32_t pos = start % UART_DMA_LEN;
    const uint32_t limit =
        (available < UART_BRIDGE_CHUNK) ? available : UART_BRIDGE_CHUNK;

    // A lehetséges parancs kezdetéig továbbíthatók a bájtok.
    uint32_t forward = 0u;
    for (; forward < limit; ++forward) {
        const uint8_t byte = dma[(pos + forward) % UART_DMA_LEN];

        if (line_start && byte == command[0]) {
            break;
        }
        line_start = (byte == '\r' || byte == '\n');
    }

    if (forward != 0u) {
        return forward;
    }

    const uint32_t command_len = sizeof(command) - 1u;
    uint32_t matched = 1u;

    while (matched < command_len && matched < available &&
           dma[(pos + matched) % UART_DMA_LEN] == command[matched]) {
        ++matched;
    }

    const bool need_more = (matched == available);
    const uint8_t ending = need_more ? 0u : dma[(pos + matched) % UART_DMA_LEN];
    const uint32_t prefix_count = (matched < limit) ? matched : limit;

    if (!need_more && (matched < command_len || (ending != '\r' && ending != '\n'))) {
        return prefix_count;
    }

    // Legfeljebb 50 ms-ot várunk a folytatásra vagy a CR utáni LF-re.
    if (need_more || (ending == '\r' && available == command_len + 1u)) {
        const uint32_t now = HAL_GetTick();

        if (!wait_started || total != last_rx_total) {
            wait_started = true;
            last_rx_total = total;
            last_rx_tick = now;
        }
        if ((now - last_rx_tick) < 50u) {
            return 0u;
        }
        if (need_more) {
            return prefix_count;
        }
    }

    uint32_t consumed = command_len + 1u;
    if (ending == '\r' && available > consumed &&
        dma[(pos + consumed) % UART_DMA_LEN] == '\n') {
        ++consumed;
    }

    wait_started = false;
    if (rx1.rx_total - start >= UART_DMA_LEN) {
        return 0u;
    }

    rx1.read_total = start + consumed;
    isDebugOn = false;

    return 0u;
}

 void StartAllUart()
{
	if (	//HAL_HalfDuplex_EnableReceiver(&hlpuart1) != HAL_OK ||
	        HAL_UARTEx_ReceiveToIdle_DMA(&huart1, rx1.dma, UART_DMA_LEN) != HAL_OK ||
	        HAL_UARTEx_ReceiveToIdle_DMA(&huart4, rx4.dma, UART_DMA_LEN) != HAL_OK ||
	        HAL_UARTEx_ReceiveToIdle_DMA(&hlpuart1, rx_gnss.dma, UART_DMA_LEN) != HAL_OK) {
	        Error_Handler();
	    }
}


void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
	UartRx *rx;

	if (huart == &huart1) {
	        rx = &rx1;
	    } else if (huart == &huart4) {
	        rx = &rx4;
	    } else if (huart == &hlpuart1) {
	        rx = &rx_gnss;
	    } else {
	        return;
	    }

		uint32_t prev = rx->prev_pos;
		uint32_t pos = Size;

		if( pos >= prev){
			rx->rx_total += pos -prev;
		}else{
			rx->rx_total += UART_DMA_LEN - prev + pos;
		}
		rx->prev_pos = Size;
}



 const char *UART_ReadLine(UartRx *rx)
{
	const uint32_t end = rx->rx_total;
	const volatile uint8_t *dma = rx->dma;

	// if the DMA over written the next message, then reset at the next end of line
	const uint32_t available = end - rx->read_total;

	if (available > UART_DMA_LEN) {
	    rx->read_total = end;
	    rx->lin_len = 0;
	    rx->skip_line = true;
	    return NULL;
	}

	while(rx->read_total != end )
	{
		char c = (char)dma[rx->read_total % UART_DMA_LEN ];
		rx->read_total++;

		if (rx == &rx4 && BG95_RawRxByte((uint8_t)c)) continue;
		if (rx == &rx4 && c == '\r') continue;

		if (rx == &rx4 && c == '>' && rx->lin_len == 0 &&
		    !rx->skip_line && BG95_OnPrompt()) {
		    continue;
		}

		if(c=='\r' || c == '\n')
		{
			if(!rx->skip_line && rx->lin_len > 0)
			{
				rx->line[rx->lin_len] ='\0';
				rx->lin_len = 0;
				return rx->line;
			}

			rx->skip_line = false;

		}else if(!rx->skip_line)
		{
			/* Reject embedded NULs in console commands and reserve space for the terminator. */
			if (rx->lin_len < sizeof rx->line - 1u && (rx != &rx1 || c != '\0'))
			{
				rx->line[rx->lin_len++] = c;
			}else
			{
				/* Discard the rest of the invalid line. */
				rx->lin_len = 0;
				rx->skip_line = true;
			}
		}
	}
	return NULL;  // if there isn't full row.
}


/* UART4 may already belong to a synchronous GNSS command. Only service UART1 here. */
void UART_PollConsole(void)
{
    if (!isDebugOn && rx1.rx_total != rx1.read_total) {
        const char *line = UART_ReadLine(&rx1);
        if (line != NULL) UART_CommandHandler(line);
    }
    uart_log_poll();
}

void UART_Poll(void)
{
    /* Process LOGOFF before forwarding this pass's modem diagnostic. */
    UART_PollConsole();

    if (rx4.rx_total != rx4.read_total) {
        const char *line = UART_ReadLine(&rx4);
        if (line != NULL) {
            BG95_OnLine(line);
            if (UART_LOG_RAW)
            {
                uart_log_block("BG95 RX",
                               "Response:      %s", line);
            }
        }
    }

    if (rx_gnss.rx_total != rx_gnss.read_total)
        (void)UART_ReadLine(&rx_gnss);
}

 void UART_DebugBridge(void)
 {
     static uint8_t to_bg95[UART_BRIDGE_CHUNK];
     static uint8_t to_pc[UART_BRIDGE_CHUNK];
     static bool line_start = true;

     const uint32_t start = rx1.read_total;
     const uint32_t count = (huart4.gState == HAL_UART_STATE_READY)
                            ? DebugBridge_CheckOff(line_start)
                            : 0u;

     if (!isDebugOn) {
         line_start = true;
         return;
     }

     if (bridge_full_port || bridge_uart1_error || bridge_uart4_error ||
         bridge_tx_status != HAL_OK) {
         return;
     }

     if (rx1.rx_total - start >= UART_DMA_LEN) {
         bridge_full_port = 1u;
         return;
     }

     if (count != 0u) {
         // UART1 → BG95: csak az átnézett bájtokat küldjük.
         const volatile uint8_t *dma = rx1.dma;
         for (uint32_t i = 0u; i < count; ++i) {
             to_bg95[i] = dma[(start + i) % UART_DMA_LEN];
         }

         if (rx1.rx_total - start >= UART_DMA_LEN) {
             bridge_full_port = 1u;
             return;
         }

         HAL_StatusTypeDef status =
             HAL_UART_Transmit_IT(&huart4, to_bg95, (uint16_t)count);

         if (status == HAL_OK) {
             rx1.read_total = start + count;

             const uint8_t last = to_bg95[count - 1u];
             line_start = (last == '\r' || last == '\n');
         } else {
             bridge_tx_status = status;
         }
     }

     UART_BridgeForward(&rx4, &huart1, to_pc);
 }


 void UART_BridgeForward(UartRx *rx, UART_HandleTypeDef *tx,
                         uint8_t data[UART_BRIDGE_CHUNK])
 {
     if (bridge_full_port || bridge_uart1_error || bridge_uart4_error ||
         bridge_tx_status != HAL_OK) {
         return;
     }

     const uint32_t capacity = UART_DMA_LEN;
     const uint32_t start = rx->read_total;
     uint32_t count = rx->rx_total - start;

     if (count >= capacity) {
         bridge_full_port = (rx == &rx1) ? 1u : 4u;
         return;
     }

     if (count == 0u || tx->gState != HAL_UART_STATE_READY) {
         return;
     }
     if (count > UART_BRIDGE_CHUNK) {
         count = UART_BRIDGE_CHUNK;
     }

     const volatile uint8_t *dma = rx->dma;
     for (uint32_t i = 0; i < count; ++i) {
         data[i] = dma[(start + i) % capacity];
     }

     if (rx->rx_total - start >= capacity) {
         bridge_full_port = (rx == &rx1) ? 1u : 4u;
         return;
     }

     HAL_StatusTypeDef status = HAL_UART_Transmit_IT(tx, data, (uint16_t)count);
     if (status == HAL_OK) {
         rx->read_total = start + count;
     } else {
         bridge_tx_status = status;
     }
 }

 void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
 {
     if (huart == &huart1) {
         bridge_uart1_error |= HAL_UART_GetError(huart);
     } else if (huart == &huart4) {
         bridge_uart4_error |= HAL_UART_GetError(huart);
     }
 }






























