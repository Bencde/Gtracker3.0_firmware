/*
 * Gtracker_System_clock.c
 *
 *  Created on: Dec 8, 2026
 *      Author: bencd
 */

#include "gtracker_system_clock.h"
#include "uart_log.h"

/* A két névleges CPU-órajel és a VOS4-ben használható legnagyobb MSIK. */
#define LOW_HCLK_HZ              24000000U
#define HIGH_HCLK_HZ             55000000U
#define MSIK_VOS4_MAX_HZ         24000000U

#define CLOCK_READY_TIMEOUT_MS   5U

/* Keep the board hook. Diagnostic output is restricted to the UART1 console. */
static bool clock_log_enabled = true;

void TrackerClock_SetLogUart(UART_HandleTypeDef *uart)
{
    clock_log_enabled = (uart == &huart1);
}

static void uart_log_clock(uint32_t before_hz, uint32_t target_hz, HAL_StatusTypeDef status)
{
    if (!clock_log_enabled || !uart_log_is_enabled()) return;
    const uint32_t after_hz = HAL_RCC_GetHCLKFreq();
    if (status == HAL_OK && before_hz == after_hz) return;

    uart_log_block("CLOCK",
                   "Before:        %lu Hz\r\n"
                   "After:         %lu Hz\r\n"
                   "Target:        %lu Hz\r\n"
                   "Flash SCK:     %lu Hz\r\n"
                   "HAL status:    %u",
                   (unsigned long)before_hz,
                   (unsigned long)after_hz,
                   (unsigned long)target_hz,
                   (unsigned long)TrackerClock_GetFlashSckHz(),
                   (unsigned)status);
}

static void Clock_SetRamWaitStates(uint32_t wait_states)
{
    /* Mindhárom SRAM-bank olvasási várakozási ciklusát beállítjuk. */
    __HAL_RCC_RAMCFG_CLK_ENABLE();

    uint32_t value = wait_states << RAMCFG_CR_WSC_Pos;
    MODIFY_REG(RAMCFG_SRAM1->CR, RAMCFG_CR_WSC, value);
    MODIFY_REG(RAMCFG_SRAM2->CR, RAMCFG_CR_WSC, value);
    MODIFY_REG(RAMCFG_SRAM4->CR, RAMCFG_CR_WSC, value);
}

static HAL_StatusTypeDef Clock_WaitBit(const volatile uint32_t *reg,
                                      uint32_t mask, uint32_t expected)
{
    /* A PLL és az EPOD készenléti jelére a HAL időalapjával várunk. */
    uint32_t start = HAL_GetTick();
    while (READ_BIT(*reg, mask) != expected)
    {
        if ((HAL_GetTick() - start) >= CLOCK_READY_TIMEOUT_MS)
        {
            return HAL_TIMEOUT;
        }
    }

    return HAL_OK;
}

static HAL_StatusTypeDef Clock_SelectSysclk(uint32_t source)
{
    /* A ClockType jelzi, hogy csak a SYSCLK forrása váltson. */
    RCC_ClkInitTypeDef config = {
        .ClockType = RCC_CLOCKTYPE_SYSCLK,
        .SYSCLKSource = source
    };

    /* A belső flash 1 wait state-et kap. A HAL frissíti a SysTick-et. */
    return HAL_RCC_ClockConfig(&config, FLASH_LATENCY_1);
}

HAL_StatusTypeDef TrackerClock_PrepareStartup(void)
{
    /* A 24 MHz / VOS4 profil memóriaidőzítése még a SYSCLK-váltás előtt. */
    Clock_SetRamWaitStates(1U);
    CLEAR_BIT(FLASH->ACR, FLASH_ACR_LPM);
    __HAL_FLASH_SET_LATENCY(FLASH_LATENCY_1);

    /* Visszaolvassuk a belső flash olvasási módját és várakozási idejét. */
    uint32_t flash_config = READ_BIT(FLASH->ACR, FLASH_ACR_LATENCY | FLASH_ACR_LPM);
    return (flash_config == FLASH_LATENCY_1) ? HAL_OK : HAL_ERROR;
}

uint32_t TrackerClock_GetFlashSckHz(void)
{
    /* A flash órajelét aktív OCTOSPI és független MSIK-forrás esetén számoljuk. */
    if (!__HAL_RCC_OSPI1_IS_CLK_ENABLED() ||
        __HAL_RCC_GET_OSPI_SOURCE() != RCC_OSPICLKSOURCE_MSIK)
    {
        return 0U;
    }

    /* Az MSIK legfeljebb 24 MHz lehet a 24 MHz-es, VOS4-es profilban. */
    uint32_t kernel_hz = HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_OSPI);
    if (kernel_hz == 0U || kernel_hz > MSIK_VOS4_MAX_HZ)
    {
        return 0U;
    }

    /* A DCR2-ben osztó mínusz egy van. A CubeMX 2-es osztójával SCK = 12 MHz. */
    uint32_t divider = 1U + (READ_BIT(OCTOSPI1->DCR2, OCTOSPI_DCR2_PRESCALER)
                             >> OCTOSPI_DCR2_PRESCALER_Pos);
    return kernel_hz / divider;
}

HAL_StatusTypeDef TrackerClock_InitTim2(TIM_HandleTypeDef *timer)
{
    /* Az ETR bemenetet a belső HSI16 hajtja. Az ETR osztó /4. */
    TIM_ClockConfigTypeDef config = {
        .ClockSource = TIM_CLOCKSOURCE_ETRMODE2,
        .ClockPolarity = TIM_CLOCKPOLARITY_NONINVERTED,
        .ClockPrescaler = TIM_CLOCKPRESCALER_DIV4,
        .ClockFilter = 0U
    };

    HAL_StatusTypeDef status = HAL_TIMEx_RemapConfig(timer, TIM_TIM2_ETR_HSI);
    if (status != HAL_OK)
    {
        return status;
    }

    /* A CubeMX-es PSC=399 és ARR=49999 mellett ez névlegesen 5 másodperc. */
    return HAL_TIM_ConfigClockSource(timer, &config);
}

static HAL_StatusTypeDef Clock_Enter24MHz(void)
{
    /* VOS4-hez a 24 MHz-es MSIS legyen kész, és a PLL2/PLL3 álljon. */
    uint32_t other_plls = RCC_CR_PLL2ON | RCC_CR_PLL2RDY | RCC_CR_PLL3ON | RCC_CR_PLL3RDY;
    if (__HAL_RCC_GET_MSI_RANGE() != RCC_MSIRANGE_1 ||
        READ_BIT(RCC->CR, RCC_CR_MSISRDY) == 0U ||
        READ_BIT(RCC->CR, other_plls) != 0U)
    {
        return HAL_ERROR;
    }

    /* A magfeszültség csökkentése előtt a CPU-t az MSIS-re kapcsoljuk. */
    if (__HAL_RCC_GET_SYSCLK_SOURCE() != RCC_SYSCLKSOURCE_STATUS_MSI)
    {
        HAL_StatusTypeDef status = Clock_SelectSysclk(RCC_SYSCLKSOURCE_MSI);
        if (status != HAL_OK)
        {
            return status;
        }
    }

    /* Beállítjuk a VOS4-hez szükséges SRAM wait state-et, majd leállítjuk
       az EPOD boostert és a PLL1-et. */
    Clock_SetRamWaitStates(1U);
    __HAL_RCC_PWR_CLK_ENABLE();
    CLEAR_BIT(PWR->VOSR, PWR_VOSR_BOOSTEN);

    RCC_OscInitTypeDef oscillator = { .PLL.PLLState = RCC_PLL_OFF };
    HAL_StatusTypeDef status = HAL_RCC_OscConfig(&oscillator);
    if (status != HAL_OK)
    {
        return status;
    }

    /* A CubeMX-ben kiválasztott SMPS ekkor VOS4 magfeszültségre áll át. */
    return HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE4);
}

static HAL_StatusTypeDef Clock_Enter55MHz(uint32_t hclk_hz)
{
    /* Csak ellenőrzött, SYSCLK-tól független flashórajel mellett gyorsítunk. */
    if (TrackerClock_GetFlashSckHz() == 0U)
    {
        return HAL_ERROR;
    }

    /* Az aktív 55 MHz-es profil újabb kérése már teljesült. */
    uint32_t source = __HAL_RCC_GET_SYSCLK_SOURCE();
    if (source == RCC_SYSCLKSOURCE_STATUS_PLLCLK && hclk_hz == HIGH_HCLK_HZ)
    {
        return HAL_OK;
    }

    /* A PLL1-et a 24 MHz-es profilból, stabil HSI16 mellett konfiguráljuk. */
    if (source != RCC_SYSCLKSOURCE_STATUS_MSI || hclk_hz != LOW_HCLK_HZ ||
        READ_BIT(RCC->CR, RCC_CR_HSIRDY) == 0U ||
        READ_BIT(RCC->CR, RCC_CR_PLL1ON | RCC_CR_PLL1RDY) != 0U)
    {
        return HAL_ERROR;
    }

    /* Az EPOD osztója kikapcsolt booster mellett írható. */
    __HAL_RCC_PWR_CLK_ENABLE();
    if (READ_BIT(PWR->VOSR, PWR_VOSR_BOOSTEN) != 0U)
    {
        return HAL_ERROR;
    }

    /* HSI16 / 3 × (41 + 2048 / 8192) / 4 = 55 MHz névlegesen.
       A booster bemenete külön osztón kap HSI16 / 2 = 8 MHz-et. */
    __HAL_RCC_PLL_CONFIG(RCC_PLLSOURCE_HSI, RCC_PLLMBOOST_DIV2,
                         3U, 41U, 1U, 1U, 4U);
    __HAL_RCC_PLL_VCIRANGE(RCC_PLLVCIRANGE_0);
    __HAL_RCC_PLL_FRACN_DISABLE();
    __HAL_RCC_PLL_FRACN_CONFIG(2048U);
    __HAL_RCC_PLL_FRACN_ENABLE();

    /* Előbb a magfeszültséget emeljük VOS2-re, majd megvárjuk az EPOD-ot. */
    HAL_StatusTypeDef status = HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE2);
    if (status == HAL_OK)
    {
        SET_BIT(PWR->VOSR, PWR_VOSR_BOOSTEN);
        status = Clock_WaitBit(&PWR->VOSR, PWR_VOSR_BOOSTRDY, PWR_VOSR_BOOSTRDY);
    }

    /* VOS2-ben lehet 0 SRAM wait state. A PLL1 R kimenete adja az 55 MHz-et. */
    if (status == HAL_OK)
    {
        Clock_SetRamWaitStates(0U);
        __HAL_RCC_PLLCLKOUT_ENABLE(RCC_PLL1_DIVR);
        __HAL_RCC_PLL_ENABLE();
        status = Clock_WaitBit(&RCC->CR, RCC_CR_PLL1RDY, RCC_CR_PLL1RDY);
    }

    /* Stabil PLL1 után válthat át a CPU erre az órajelre. */
    if (status == HAL_OK)
    {
        status = Clock_SelectSysclk(RCC_SYSCLKSOURCE_PLLCLK);
    }

    /* Félbemaradt váltáskor megpróbáljuk visszaállítani a 24 MHz-es profilt. */
    if (status != HAL_OK && Clock_Enter24MHz() != HAL_OK)
    {
        return HAL_ERROR;
    }

    return status;
}

HAL_StatusTypeDef TrackerClock_Run55MHz(void)
{
    /* A váltás előtt mentjük az órajelet, a logot utána küldjük. */
    uint32_t before_hz = HAL_RCC_GetHCLKFreq();
    HAL_StatusTypeDef status = Clock_Enter55MHz(before_hz);
    uart_log_clock(before_hz, HIGH_HCLK_HZ, status);
    return status;
}

HAL_StatusTypeDef TrackerClock_Run24MHz(void)
{
    /* A visszaváltást a PLL leállítása és a VOS4 beállítása után logoljuk. */
    uint32_t before_hz = HAL_RCC_GetHCLKFreq();
    HAL_StatusTypeDef status = Clock_Enter24MHz();
    uart_log_clock(before_hz, LOW_HCLK_HZ, status);
    return status;
}

void CLKInit(void)
{
    const unsigned tim2_en = __HAL_RCC_TIM2_IS_CLK_ENABLED();
    HAL_StatusTypeDef tim2_status = HAL_ERROR;
    if (tim2_en && htim2.Instance == TIM2)
        tim2_status = TrackerClock_InitTim2(&htim2);

    /* Startup checks always run, even with no diagnostics. */
    const uint32_t sck_hz = TrackerClock_GetFlashSckHz();
    if (uart_log_is_enabled()) {
        const unsigned ospi_en = __HAL_RCC_OSPI1_IS_CLK_ENABLED();
        const unsigned msik_sel = (__HAL_RCC_GET_OSPI_SOURCE() == RCC_OSPICLKSOURCE_MSIK);
        const unsigned msik_rdy = (READ_BIT(RCC->CR, RCC_CR_MSIKRDY) != 0U);
        const uint32_t ospi_kclk = HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_OSPI);
        uart_log_block("BOOT CLOCK",
                       "TIM2 status:   %u\r\n"
                       "TIM2 enabled:  %u\r\n"
                       "OSPI enabled:  %u\r\n"
                       "MSIK selected: %u\r\n"
                       "MSIK ready:    %u\r\n"
                       "Kernel:        %lu Hz\r\n"
                       "Flash SCK:     %lu Hz",
                       (unsigned)tim2_status,
                       tim2_en,
                       ospi_en,
                       msik_sel,
                       msik_rdy,
                       (unsigned long)ospi_kclk,
                       (unsigned long)sck_hz);
    }

    if (tim2_status != HAL_OK || sck_hz == 0U) {
        /* Error_Handler disables IRQs. Bound this final drain to the old timeout. */
        uart_log_flush(200u);
        Error_Handler();
    }
}
