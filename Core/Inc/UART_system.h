/*
 * UART_system.h
 *
 *  Created on: Nov 19, 2026
 *      Author: bencd
 */

#ifndef INC_UART_SYSTEM_H_
#define INC_UART_SYSTEM_H_

#include <stdbool.h>
#include <stddef.h>
#include <string.h>
#include "main.h"
#include "usart.h"
#include "BG95.h"

#define RX_DMA_LEN 4096u
#define UART_DMA_LEN  512u

extern volatile bool isDebugOn;

typedef struct {
	uint8_t dma[RX_DMA_LEN];
	uint16_t prev_pos;
	volatile uint32_t rx_total;

	uint32_t read_total;
	char line[128];
	size_t lin_len;
	bool skip_line;
}UartRx;

//debug uart bridge chunk
enum { UART_BRIDGE_CHUNK = 256 };

 extern UartRx rx1, rx4, rx_gnss;

void StartAllUart();
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size);
const char *UART_ReadLine(UartRx *rx);
/* Service UART1 commands without consuming a pending UART4 reply. */
void UART_PollConsole(void);
void UART_Poll(void);
bool BG95_RawRxByte(uint8_t c);

//for debug functions
void UART_DebugBridge();
void UART_BridgeForward(UartRx *rx, UART_HandleTypeDef *tx,
                         uint8_t data[UART_BRIDGE_CHUNK]);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart);




#endif /* INC_UART_SYSTEM_H_ */
