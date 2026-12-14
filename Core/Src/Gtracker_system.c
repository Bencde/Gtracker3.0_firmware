/*
 * Gtracker_system.c
 *
 *  Created on: Oct 19, 2026
 *      Author: bencd
 */

#include "Gtracker_system.h"
#include "uart_log.h"

#define ADC_MEASURES_BAT_PLUS 1

void DeviceReady()
{
	uart_log_block("SYSTEM",
	               "State:         READY");
}

void TurnOffDevice()
{
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, RESET);
}

void TurnOn3V9Supply(int delay)
{
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, SET);
	HAL_Delay(delay);
}

void TurnOff3V9Supply(int delay)
{
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, RESET);
	HAL_Delay(delay);
}


void CalibrateADC()
{
	if (HAL_ADCEx_Calibration_Start(&hadc1,ADC_CALIB_OFFSET,ADC_SINGLE_ENDED) != HAL_OK)
	{
	    Error_Handler();
	}
}




void StartADC()
{
	if (HAL_ADC_Start_DMA(&hadc1,(uint32_t *)&adc1_dma_raw,1) != HAL_OK)
	    {
	        Error_Handler();
	    }
}


float VCCB_FromADC(uint16_t adc_raw, float vref_v)
{
    const float adc_max = 16383.0f;
    const float divider_gain = 3.0f;

    return ((float)adc_raw / adc_max) * vref_v * divider_gain;
}

uint32_t AdcDifference(uint32_t a, uint32_t b)
{
    return a >= b ? a - b : b - a;
}

/* A segédtömböt rendezi helyben. */
uint32_t AdcMedian(uint32_t values[], unsigned count)
{
    for (unsigned i = 1u; i < count; ++i) {
        const uint32_t value = values[i];
        unsigned j = i;

        while (j > 0u && values[j - 1u] > value) {
            values[j] = values[j - 1u];
            --j;
        }

        values[j] = value;
    }

    const uint32_t lo = values[(count - 1u) / 2u];
    const uint32_t hi = values[count / 2u];
    return lo + (hi - lo) / 2u;
}
/*
 * ADC-mintasorozat szűrése és átlagolása medián és MAD alapján.
 *
 * Egy AdcReading egyetlen mérés három összetartozó értékét tartalmazza:
 * a nyers ADC-kódot, az ADC-láb feszültségét V-ban és a feszültségosztó
 * bemenetére visszaszámolt VCCB+ feszültséget V-ban.
 *
 * 1. A nyers ADC-kódok mediánja adja a mintasorozat középértékét.
 *    Ez kevésbé érzékeny egy-egy kiugró mintára, mint a számtani átlag.
 * 2. Minden mintánál kiszámítjuk a mediántól való abszolút eltérést.
 *    Ezeknek az eltéréseknek a mediánja a MAD (median absolute deviation),
 *    amely megmutatja, mekkora eltérés jellemző a mintasorozatra.
 * 3. A megengedett eltérés max(8, 4 * MAD) nyers ADC-kódlépés.
 *    A 8 kódlépéses alsó határ akkor is hagy egy kis toleranciát,
 *    ha sok minta azonos, és emiatt a MAD értéke kicsi vagy nulla.
 *    Csak az ennél nagyobb eltérésű minták esnek ki.
 * 4. A megtartott mintákból átlagoljuk mindhárom mezőt. Ugyanazt a
 *    mintahalmazt használjuk a nyers értékhez és mindkét feszültséghez.
 *
 * Az AdcMedian() csak a neki átadott segédtömböt rendezi; az eredeti
 * readings tömb változatlan marad. Az eredményben a raw egész ADC-kódra,
 * az adc_mv és a battery_mv egész millivoltra kerekített átlag.
 * Érvényes eredménynél a valid jelző true.
 *
 * A szűrő az egyedi kiugrásokat kezeli. Ha a minták többségét ugyanaz
 * a tartós feszültségesés érinti, a medián is eltolódik.
 */
BG95_AdcSample AdcFilteredAverage(const AdcReading readings[],
                                        unsigned count)
{
    BG95_AdcSample result = {0};
    if (!readings || count == 0u || count > ADC_SAMPLES)
        return result;

    uint32_t work[ADC_SAMPLES];

    for (unsigned i = 0u; i < count; ++i)
        work[i] = readings[i].raw;

    const uint32_t median = AdcMedian(work, count);

    for (unsigned i = 0u; i < count; ++i)
        work[i] = AdcDifference(readings[i].raw, median);

    const uint32_t mad = AdcMedian(work, count);
    uint32_t limit = 4u * mad;
    if (limit < 8u) limit = 8u;  /* Kezdő tolerancia, ADC-kódlépésben. */

    uint32_t raw_sum = 0u;
    float adc_v_sum = 0.0f;
    float vccb_v_sum = 0.0f;
    unsigned kept = 0u;

    for (unsigned i = 0u; i < count; ++i) {
        if (AdcDifference(readings[i].raw, median) > limit)
            continue;

        raw_sum += readings[i].raw;
        adc_v_sum += readings[i].adc_v;
        vccb_v_sum += readings[i].vccb_v;
        ++kept;
    }

    if (kept == 0u)
        return result;

    const float mv_scale = 1000.0f / (float)kept;
    result.raw = (raw_sum + kept / 2u) / kept;
    result.adc_mv = (uint32_t)(adc_v_sum * mv_scale + 0.5f);
    result.battery_mv = (uint32_t)(vccb_v_sum * mv_scale + 0.5f);
    result.valid = true;
    return result;
}

void ReadAndFillAdc(void)
{
    enum { ADC_TIMEOUT_MS = 100u };

    AdcReading readings[ADC_SAMPLES];
    unsigned samples = 0u;

    tracker.adc.valid = false;
    tracker.battery_percent_valid = false;

    const uint32_t started = HAL_GetTick();

    for (; samples < ADC_SAMPLES; ++samples) {
        if ((uint32_t)(HAL_GetTick() - started) >= ADC_TIMEOUT_MS)
            break;

        adc1_data_ready = 0u;
        StartADC();

        while (adc1_data_ready == 0u &&
               (uint32_t)(HAL_GetTick() - started) < ADC_TIMEOUT_MS) {
            /* Várjuk ennek a mintának a DMA-befejezését. */
        }

        if (adc1_data_ready == 0u)
            break;

        readings[samples] = (AdcReading){
            .raw = ADC1_Raw,
            .adc_v = ADC1_Voltage,
            .vccb_v = VCCB_Voltage
        };
    }

    if (samples != ADC_SAMPLES) {
        uart_log_printf("ADC TEST: timeout");
        return;
    }

    tracker.adc = AdcFilteredAverage(readings, samples);
    if (!tracker.adc.valid)
        return;

    const uint32_t empty_mv = 3300u;
    const uint32_t full_mv  = 4200u;
    const uint32_t span_mv  = full_mv - empty_mv;

    uint32_t mv = tracker.adc.battery_mv;
    if (mv < empty_mv) mv = empty_mv;
    if (mv > full_mv)  mv = full_mv;

    const uint32_t steps =
        ((mv - empty_mv) * 50u + span_mv / 2u) / span_mv;

    tracker.battery_percent = (uint8_t)(2u * steps);
    tracker.battery_percent_valid = true;
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1)
    {
        ADC1_Raw = adc1_dma_raw;
        ADC1_RegisterRaw = HAL_ADC_GetValue(hadc);

        ADC1_Voltage =
            ((float)ADC1_Raw * ADC_VREF_V) / 16383.0f;

        VCCB_Voltage = VCCB_FromADC(ADC1_Raw, ADC_VREF_V);
        adc1_data_ready = 1;
    }
}

void TestADC()
{
	 CalibrateADC();
	 adc1_data_ready = 0;   // Indítás előtt töröljük a régi jelzést.
	 StartADC();

	 uint32_t started = HAL_GetTick();

	 while (adc1_data_ready == 0u)
	 {
	     if (HAL_GetTick() - started >= 100u) {
	         uart_log_printf("ADC TEST: timeout");
	         return;
	     }
	 }
	 if (adc1_data_ready)
	 {
	    adc1_data_ready = 0;

	    if (uart_log_is_enabled()) {
	        const uint32_t mv = (uint32_t)(VCCB_Voltage * 1000.0f + 0.5f);
	        uart_log_block("ADC",
	                       "VCCB+:         %lu.%03lu V",
	                       (unsigned long)(mv / 1000u),
	                       (unsigned long)(mv % 1000u));
	    }
	 }
}



void FlashRedLed(int delay, int times)
{
	for(int i= times ;i>0;i-- )
	{
		HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_12);
		HAL_Delay(delay);
	}
}

void FlashGreenLed(int delay, int times)
{
	for(int i=times;i>0;i-- )
		{
			HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_11);
			HAL_Delay(delay);
		}
}

void StartFlashGreen()
{
	isGreen = true;
	HAL_TIM_Base_Start_IT(&htim1);
}

void StartFlashRed()
{
	isRed = true;
	HAL_TIM_Base_Start_IT(&htim1);
}

void StopFlashGreen()
{
	isGreen = false;
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_11, GPIO_PIN_RESET);
	    if (!isRed)
	    {
	        HAL_TIM_Base_Stop_IT(&htim1);
	    }
}

void StopFlashRed()
{
	isRed = false;
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_12, GPIO_PIN_RESET);
	    if (!isGreen)
	    {
	        HAL_TIM_Base_Stop_IT(&htim1);
	    }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	//status led flashing handle
    if (htim->Instance == TIM1)
    {
    if(isRed)
    	HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_12);
    if(isGreen)
    	HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_11);
    }

    //racording route handle
    if (htim->Instance == TIM2) {
        BG95_RecordingTimerElapsed();
    }

}

void TurnOnRedLed()
{
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_12, SET);
}

void TurnOnGreenLed()
{
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_11, SET);
}

void TurnOffRedLed()
{
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_12, RESET);
}

void TurnOffGreenLed()
{
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_12, RESET);
}





































