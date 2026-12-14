/*
 * BME280.h
 *
 *  Created on: Nov 5, 2026
 *      Author: bencd
 */

#ifndef INC_BME280_H_
#define INC_BME280_H_

#include "main.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include "stm32u5xx_hal.h"


/* UNshifted, 7-bit addresses. The adapter shifts them at the HAL boundary. */
#define BME280_ADDRESS_LOW   UINT8_C(0x76) /* SDO -> GND */
#define BME280_ADDRESS_HIGH  UINT8_C(0x77) /* SDO -> VDDIO */

#define BME280_MODE_SLEEP   UINT8_C(0)
#define BME280_MODE_FORCED  UINT8_C(1)    /* The hardware also accepts value 2. */
#define BME280_MODE_NORMAL  UINT8_C(3)

#ifndef BME280_I2C_TIMEOUT_MS
#define BME280_I2C_TIMEOUT_MS 50U
#endif
#ifndef BME280_MEASUREMENT_MARGIN_MS
#define BME280_MEASUREMENT_MARGIN_MS 20U
#endif

extern UART_HandleTypeDef huart1;
extern I2C_HandleTypeDef hi2c2;



typedef enum
{
    BME280_STATUS_OK = 0,
    BME280_STATUS_INVALID_ARGUMENT,
    BME280_STATUS_NOT_INITIALIZED,
    BME280_STATUS_I2C_ERROR,
    BME280_STATUS_WRONG_CHIP_ID,
    BME280_STATUS_TIMEOUT,
    BME280_STATUS_BUSY,
    BME280_STATUS_CONFIG_LOST,
    BME280_STATUS_DATA_ERROR,
    BME280_STATUS_DRIVER_ERROR
} BME280_Status_t;

typedef struct
{
    float temperature_c;
    float pressure_hpa;
    float humidity_percent;
} BME280_Data_t;

typedef struct
{
    int8_t bosch_result;            /* 0: success; Bosch code otherwise. */
    HAL_StatusTypeDef hal_status;   /* HAL_OK / HAL_ERROR / HAL_BUSY / HAL_TIMEOUT */
    uint32_t hal_error;             /* HAL_I2C_GetError() bit mask */
} BME280_Diagnostics_t;

/* All functions use ONE sensor and are blocking / not reentrant.
 * Call from main/task context with a running HAL tick and enabled interrupts.
 * Serialize access to this driver and its I2C bus if using multiple tasks.
 * Do not call from an ISR or while the HAL tick is suspended.
 * Keep hi2c valid for the full lifetime of the driver (Cube's hi2c2 is suitable).
 */

/* Call AFTER MX_I2C2_Init(). address_7bit must be 0x76 or 0x77, not shifted.
 * Loads factory calibration, selects x1 for T/P/H and filter OFF, stays asleep.
 * Call again after power loss, sensor reset or a sensor/communication failure.
 */
BME280_Status_t BME280_Init(I2C_HandleTypeDef *hi2c, uint8_t address_7bit);

/* Starts ONE fresh forced measurement, waits with a deadline, reads/compensates.
 * On success the sensor is back in sleep, and *data receives the fresh reading.
 * On failure *data is UNCHANGED: never use it as a fresh reading on error.
 * Sensor/communication failures invalidate initialization; retry with Init().
 */
BME280_Status_t BME280_ReadOnce(BME280_Data_t *data);

/* Optional diagnostics. Output is changed only on success. */
BME280_Status_t BME280_GetMode(uint8_t *mode);

/* Optional manual sleep request, preserving oversampling configuration.
 * Waits for any running conversion to finish; not required after ReadOnce().
 */
BME280_Status_t BME280_Sleep(void);

/* Inspect immediately after a failed operation, before another API call. */
BME280_Diagnostics_t BME280_GetDiagnostics(void);


/* Basic test, Init and ReadOnce, sends out the results through UART1 */
void TestBME280();



#endif /* INC_BME280_H_ */
