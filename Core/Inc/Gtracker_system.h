/*
 * Gtracker_system.h
 *
 *  Created on: Oct 19, 2026
 *      Author: bencd
 */

#ifndef INC_GTRACKER_SYSTEM_H_
#define INC_GTRACKER_SYSTEM_H_


#include "main.h"
#include "tim.h"
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "BG95.h"

#define ADC_VREF_V  1.8f

extern ADC_HandleTypeDef hadc1;
extern volatile uint16_t adc1_dma_raw;
extern volatile uint8_t adc1_data_ready;
extern UART_HandleTypeDef huart1;
extern volatile float VCCB_Voltage;
extern bool isRed;
extern bool isGreen;

extern volatile float VCCB_Voltage;
extern volatile uint16_t adc1_dma_raw;
extern volatile uint16_t ADC1_Raw;
extern volatile float ADC1_Voltage;
extern volatile uint8_t adc1_data_ready;
extern volatile uint32_t ADC1_RegisterRaw;

// for ADC filter
enum { ADC_SAMPLES = 16u };

typedef struct {
    uint32_t raw;
    float adc_v;
    float vccb_v;
} AdcReading;

void TurnOffDevice();
void DeviceReady();

//3V9 supply
void TurnOn3V9Supply(int delay);
void TurnOff3V9Supply(int delay);

//ADC
void CalibrateADC();
void StartADC();
void CalculateVoltage();
float VCCB_FromADC(uint16_t adc_raw, float vref_v);
void ReadAndFillAdc();
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc);
void TestADC();

//status LEDs
void FlashRedLed(int delay, int times);
void FlashGreenLed(int delay, int times);

void StartFlashGreen();
void StartFlashRed();
void StopFlashGreen();
void StopFlashRed();

void TurnOnRedLed();
void TurnOnGreenLed();
void TurnOffRedLed();
void TurnOffGreenLed();





#endif /* INC_GTRACKER_SYSTEM_H_ */
