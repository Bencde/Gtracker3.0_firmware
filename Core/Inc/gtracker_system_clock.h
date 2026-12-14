/*
 * gtracker_system_clock.h
 *
 *  Created on: Dec 8, 2026
 *      Author: bencd
 */

#ifndef INC_GTRACKER_SYSTEM_CLOCK_H_
#define INC_GTRACKER_SYSTEM_CLOCK_H_

#include "stm32u5xx_hal.h"
#include <stdio.h>
#include "usart.h"
#include "tim.h"


#define CLOCK_TIMEOUT_MS    5U
#define MSIK_VOS4_MAX_HZ    24000000U

HAL_StatusTypeDef TrackerClock_PrepareStartup(void);
HAL_StatusTypeDef TrackerClock_InitTim2(TIM_HandleTypeDef *timer);
HAL_StatusTypeDef TrackerClock_Run55MHz(void);
HAL_StatusTypeDef TrackerClock_Run24MHz(void);
void CLKInit(void);

/* A beállított flash SCK Hz-ben. Érvénytelen flashórajel esetén 0. */
uint32_t TrackerClock_GetFlashSckHz(void);


#endif /* INC_GTRACKER_SYSTEM_CLOCK_H_ */
