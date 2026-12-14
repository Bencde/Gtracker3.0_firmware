/*
 * Flash.c
 *
 *  Created on: Oct 24, 2026
 *      Author: bencd
 */


#include "Flash.h"

#include <stddef.h>

#define FLASH_CMD_RDID              0x9FU
#define FLASH_CMD_RDSR1             0x05U
#define FLASH_CMD_RDCR1             0x35U
#define FLASH_CMD_WREN              0x06U
#define FLASH_CMD_WRDI              0x04U
#define FLASH_CMD_RELEASE_DPD       0xABU
#define FLASH_CMD_RDAR              0x65U
#define FLASH_CMD_READ_4B           0x13U
#define FLASH_CMD_PROGRAM_4B        0x12U
#define FLASH_CMD_ERASE_4B          0xDCU
#define FLASH_CMD_ENTER_DPD         0xB9U

#define FLASH_REG_CR2V              0x00800003UL
#define FLASH_REG_CR3V              0x00800004UL

#define FLASH_IO_TIMEOUT_MS         100U
#define FLASH_INIT_TIMEOUT_MS       5000U
#define FLASH_POWER_UP_DELAY_MS     1U
#define FLASH_WAKE_DELAY_MS         1U
#define FLASH_SLEEP_DELAY_MS        1U
#define FLASH_PROGRAM_TIMEOUT_MS    100U
#define FLASH_ERASE_TIMEOUT_MS      5000U
#define FLASH_DATA_IO_TIMEOUT_MS    1000U
#define FLASH_READ_CHUNK_BYTES      4096U
#define FLASH_ERROR_MASK           (FLASH_SR1_P_ERR | FLASH_SR1_E_ERR)

static uint32_t flash_page_size = 0U;
static uint8_t flash_is_initialized = 0U;
static uint8_t flash_is_asleep = 0U;
static uint8_t flash_uniform_sectors = 0U;
static uint8_t flash_parameters_at_top = 0U;



void TestFlash()
{
	if (FLASH_Init() != HAL_OK)
	  {
	      Error_Handler();
	  }

	  if (FLASH_ReadID(flash_id) != HAL_OK)
	  {
	      Error_Handler();
	  }

	  if (FLASH_ReadStatus(&flash_status) != HAL_OK)
	  {
	      Error_Handler();
	  }

	  char uart_msg[96];

	  	  int len = snprintf(uart_msg, sizeof(uart_msg),
	  	                     "FLASH ID: %02X %02X %02X\r\n"
	  	                     "FLASH STATUS: 0x%02X\r\n",
	  	                     (unsigned int)flash_id[0],
	  	                     (unsigned int)flash_id[1],
	  	                     (unsigned int)flash_id[2],
	  	                     (unsigned int)flash_status);

	  	  if ((len > 0) && (len < (int)sizeof(uart_msg)))
	  	  {
	  	      if (HAL_UART_Transmit(&huart1, (uint8_t *)uart_msg,
	  	                            (uint16_t)len, 100U) != HAL_OK)
	  	      {
	  	          Error_Handler();
	  	      }
	  	  }

	  const uint32_t address = 0x00040000UL;

	  uint8_t tx[32] = "Hello flash!";
	  uint8_t rx[32] = {0};

	  if (FLASH_Erase256K(address) != HAL_OK ||
	      FLASH_Write(address, tx, sizeof(tx)) != HAL_OK ||
	      FLASH_Read(address, rx, sizeof(rx)) != HAL_OK ||
	      FLASH_Sleep() != HAL_OK)
	  {
	      Error_Handler();
	  }

	  if (memcmp(tx, rx, sizeof(tx)) != 0)
	  {
	      Error_Handler();
	  }

	  char message[] = "FLASH TEST: OK\r\n";

	  if (HAL_UART_Transmit(&huart1, (uint8_t *)message,
	                        sizeof(message) - 1U, 100U) != HAL_OK)
	  {
	      Error_Handler();
	  }
}


/* A delay-ek milliszekundumos HAL_Delay hivassal konzervativak:
 * tPU <= 300 us; DPD ebredes tRES <= 30 us. Nincs DWT-fugges. */

static void Flash_MakeCommand(OSPI_RegularCmdTypeDef *cmd,
                              uint8_t opcode, uint32_t data_length)
{
    *cmd = (OSPI_RegularCmdTypeDef){0};
    cmd->OperationType = HAL_OSPI_OPTYPE_COMMON_CFG;
    cmd->FlashId = HAL_OSPI_FLASH_ID_1;

    cmd->Instruction = opcode;
    cmd->InstructionMode = HAL_OSPI_INSTRUCTION_1_LINE;
    cmd->InstructionSize = HAL_OSPI_INSTRUCTION_8_BITS;
    cmd->InstructionDtrMode = HAL_OSPI_INSTRUCTION_DTR_DISABLE;

    cmd->AddressMode = HAL_OSPI_ADDRESS_NONE;
    cmd->AddressDtrMode = HAL_OSPI_ADDRESS_DTR_DISABLE;
    cmd->AlternateBytesMode = HAL_OSPI_ALTERNATE_BYTES_NONE;
    cmd->AlternateBytesDtrMode = HAL_OSPI_ALTERNATE_BYTES_DTR_DISABLE;

    cmd->DataMode = (data_length != 0U) ?
                    HAL_OSPI_DATA_1_LINE : HAL_OSPI_DATA_NONE;
    cmd->NbData = data_length;
    cmd->DataDtrMode = HAL_OSPI_DATA_DTR_DISABLE;
    cmd->DummyCycles = 0U;
    cmd->DQSMode = HAL_OSPI_DQS_DISABLE;
    cmd->SIOOMode = HAL_OSPI_SIOO_INST_EVERY_CMD;
}

static HAL_StatusTypeDef Flash_CommandOnly(uint8_t opcode)
{
    OSPI_RegularCmdTypeDef cmd;
    Flash_MakeCommand(&cmd, opcode, 0U);
    return HAL_OSPI_Command(&FLASH_OSPI_HANDLE, &cmd, FLASH_IO_TIMEOUT_MS);
}

static HAL_StatusTypeDef Flash_ReadBytes(uint8_t opcode, uint8_t *data,
                                        uint32_t length, uint32_t timeout_ms)
{
    OSPI_RegularCmdTypeDef cmd;
    HAL_StatusTypeDef result;
    uint32_t start;
    uint32_t elapsed;

    if ((data == NULL) || (length == 0U))
    {
        return HAL_ERROR;
    }
    if (timeout_ms == 0U)
    {
        return HAL_TIMEOUT;
    }

    Flash_MakeCommand(&cmd, opcode, length);
    start = HAL_GetTick();
    result = HAL_OSPI_Command(&FLASH_OSPI_HANDLE, &cmd, timeout_ms);
    if (result != HAL_OK)
    {
        return result;
    }

    elapsed = HAL_GetTick() - start; /* uint32_t tulcsordulas eseten is helyes. */
    if (elapsed >= timeout_ms)
    {
        /* A read parancs mar elindult; ne hagyjunk fuggoben atvitelt/CS#-t. */
        (void)HAL_OSPI_Abort(&FLASH_OSPI_HANDLE);
        return HAL_TIMEOUT;
    }

    result = HAL_OSPI_Receive(&FLASH_OSPI_HANDLE, data, timeout_ms - elapsed);
    if (result != HAL_OK)
    {
        (void)HAL_OSPI_Abort(&FLASH_OSPI_HANDLE);
    }
    return result;
}

static HAL_StatusTypeDef Flash_ReceiveCommand(OSPI_RegularCmdTypeDef *cmd,
                                             uint8_t *data, uint32_t timeout_ms)
{
    HAL_StatusTypeDef result;
    uint32_t start = HAL_GetTick();
    uint32_t elapsed;

    result = HAL_OSPI_Command(&FLASH_OSPI_HANDLE, cmd, timeout_ms);
    if (result != HAL_OK) { return result; }

    elapsed = HAL_GetTick() - start;
    if (elapsed >= timeout_ms)
    {
        (void)HAL_OSPI_Abort(&FLASH_OSPI_HANDLE);
        return HAL_TIMEOUT;
    }
    result = HAL_OSPI_Receive(&FLASH_OSPI_HANDLE, data, timeout_ms - elapsed);
    if (result != HAL_OK) { (void)HAL_OSPI_Abort(&FLASH_OSPI_HANDLE); }
    return result;
}

static HAL_StatusTypeDef Flash_ReadRegister(uint32_t address, uint8_t *value)
{
    OSPI_RegularCmdTypeDef cmd;
    Flash_MakeCommand(&cmd, FLASH_CMD_RDAR, 1U);
    cmd.AddressMode = HAL_OSPI_ADDRESS_1_LINE;
    cmd.AddressSize = FLASH_REGISTER_ADDRESS_SIZE;
    cmd.Address = address;
    cmd.DummyCycles = FLASH_REGISTER_DUMMY_CYCLES;
    return Flash_ReceiveCommand(&cmd, value, FLASH_IO_TIMEOUT_MS);
}

static void Flash_MakeMemoryCommand(OSPI_RegularCmdTypeDef *cmd, uint8_t opcode,
                                    uint32_t address, uint32_t length)
{
    Flash_MakeCommand(cmd, opcode, length);
    cmd->AddressMode = HAL_OSPI_ADDRESS_1_LINE;
    cmd->AddressSize = HAL_OSPI_ADDRESS_32_BITS;
    cmd->Address = address;
}

static uint8_t Flash_ValidRange(uint32_t address, uint32_t length)
{
    if (address > FLASH_SIZE_BYTES) { return 0U; }
    return (length <= (FLASH_SIZE_BYTES - address)) ? 1U : 0U;
}

static HAL_StatusTypeDef Flash_MemoryReady(void)
{
    if ((flash_is_initialized == 0U) || (flash_is_asleep != 0U))
    {
        return HAL_ERROR;
    }
    return FLASH_WaitReady(FLASH_ERASE_TIMEOUT_MS);
}

static HAL_StatusTypeDef Flash_ReadMemoryChunk(uint32_t address, uint8_t *data,
                                               uint32_t length)
{
    OSPI_RegularCmdTypeDef cmd;
    Flash_MakeMemoryCommand(&cmd, FLASH_CMD_READ_4B, address, length);
    return Flash_ReceiveCommand(&cmd, data, FLASH_DATA_IO_TIMEOUT_MS);
}

/* A celterulet teljes 16-bajtos ECC egysegeit ellenorizzuk, beleertve az
 * elso/utolso reszlegesen irt egyseg szomszedos bajtjait is. Nem-FF adat
 * eseten elutasitjuk az ujraprogramozast. A rejtett ECC/paritas allapotat
 * az FF visszaolvasas onmagaban nem bizonyitja: a hivo csak torles ota
 * erintetlen ECC egysegre irjon. Teljesen FF adatdarabra nem inditunk PP-t. */
static HAL_StatusTypeDef Flash_CheckErasedECCUnits(uint32_t address,
                                                  uint32_t length)
{
    uint8_t check[256];
    uint32_t current = address & ~(FLASH_ECC_UNIT_SIZE_BYTES - 1U);
    uint32_t end = (address + length + FLASH_ECC_UNIT_SIZE_BYTES - 1U) &
                   ~(FLASH_ECC_UNIT_SIZE_BYTES - 1U);
    uint32_t count;
    uint32_t i;
    HAL_StatusTypeDef result;

    while (current < end)
    {
        count = end - current;
        if (count > sizeof check) { count = sizeof check; }
        result = Flash_ReadMemoryChunk(current, check, count);
        if (result != HAL_OK) { return result; }
        for (i = 0U; i < count; ++i)
        {
            if (check[i] != 0xFFU) { return HAL_ERROR; }
        }
        current += count;
    }
    return HAL_OK;
}

static HAL_StatusTypeDef Flash_WaitModification(uint32_t timeout_ms)
{
    uint8_t status;
    HAL_StatusTypeDef result = FLASH_WaitReady(timeout_ms);
    if (result != HAL_OK) { return result; }
    result = FLASH_ReadStatus(&status);
    if (result != HAL_OK) { return result; }
    /* A befejezett PP/SE torli a WEL-t. Ha meg 1, a parancsot
     * valoszinuleg nem hajtotta vegre az eszkoz. */
    return ((status & (FLASH_ERROR_MASK | FLASH_SR1_WIP | FLASH_SR1_WEL)) == 0U) ?
           HAL_OK : HAL_ERROR;
}

/* A hivo elozoleg ellenorizte a range-et, laphatart es az ECC egysegeket. */
static HAL_StatusTypeDef Flash_ProgramChunk(uint32_t address, const uint8_t *data,
                                           uint32_t length)
{
    OSPI_RegularCmdTypeDef cmd;
    HAL_StatusTypeDef result;
    uint32_t i;
    uint32_t start;
    uint32_t elapsed;

    for (i = 0U; i < length; ++i)
    {
        if (data[i] != 0xFFU) { break; }
    }
    if (i == length) { return HAL_OK; }

    result = FLASH_WriteEnable();
    if (result != HAL_OK) { return result; }
    Flash_MakeMemoryCommand(&cmd, FLASH_CMD_PROGRAM_4B, address, length);
    start = HAL_GetTick();
    result = HAL_OSPI_Command(&FLASH_OSPI_HANDLE, &cmd, FLASH_DATA_IO_TIMEOUT_MS);
    if (result != HAL_OK) { return result; }
    elapsed = HAL_GetTick() - start;
    if (elapsed >= FLASH_DATA_IO_TIMEOUT_MS)
    {
        (void)HAL_OSPI_Abort(&FLASH_OSPI_HANDLE);
        return HAL_TIMEOUT;
    }
    /* A HAL Transmit API-ja nem const, de az adatpuffert nem modositja. */
    result = HAL_OSPI_Transmit(&FLASH_OSPI_HANDLE, (uint8_t *)data,
                               FLASH_DATA_IO_TIMEOUT_MS - elapsed);
    if (result != HAL_OK)
    {
        /* A CS# felengedese reszleges page programot is elindithat.
         * Ezutan a hivo ne ismetelje meg vakon ugyanazt az irast. */
        (void)HAL_OSPI_Abort(&FLASH_OSPI_HANDLE);
        return result;
    }
    return Flash_WaitModification(FLASH_PROGRAM_TIMEOUT_MS);
}

HAL_StatusTypeDef FLASH_Wake(void)
{
    HAL_StatusTypeDef result = Flash_CommandOnly(FLASH_CMD_RELEASE_DPD);
    if (result == HAL_OK)
    {
        /* A HAL a nodata parancs vegen felengedi a hardveres CS#-t. */
        HAL_Delay(FLASH_WAKE_DELAY_MS);
        flash_is_asleep = 0U;
    }
    return result;
}

HAL_StatusTypeDef FLASH_ReadID(uint8_t id[3])
{
    if (flash_is_asleep != 0U) { return HAL_ERROR; }
    return Flash_ReadBytes(FLASH_CMD_RDID, id, 3U, FLASH_IO_TIMEOUT_MS);
}

HAL_StatusTypeDef FLASH_ReadStatus(uint8_t *status)
{
    if (flash_is_asleep != 0U) { return HAL_ERROR; }
    return Flash_ReadBytes(FLASH_CMD_RDSR1, status, 1U, FLASH_IO_TIMEOUT_MS);
}

HAL_StatusTypeDef FLASH_WaitReady(uint32_t timeout_ms)
{
    uint32_t start;
    uint32_t elapsed;
    uint32_t remaining;
    uint32_t io_budget;
    uint8_t status = 0U;
    HAL_StatusTypeDef result;

    if (flash_is_asleep != 0U) { return HAL_ERROR; }
    if (timeout_ms == 0U)
    {
        return HAL_TIMEOUT;
    }

    start = HAL_GetTick();
    for (;;)
    {
        elapsed = HAL_GetTick() - start;
        if (elapsed >= timeout_ms)
        {
            return HAL_TIMEOUT;
        }
        remaining = timeout_ms - elapsed;
        io_budget = (remaining < FLASH_IO_TIMEOUT_MS) ?
                     remaining : FLASH_IO_TIMEOUT_MS;

        result = Flash_ReadBytes(FLASH_CMD_RDSR1, &status, 1U, io_budget);
        if (result != HAL_OK)
        {
            return result;
        }

        /* Ezt a WIP vizsgalata ELOTT kell nezni: hiba eseten WIP=1 maradhat. */
        if ((status & FLASH_ERROR_MASK) != 0U)
        {
            return HAL_ERROR;
        }
        if ((status & FLASH_SR1_WIP) == 0U)
        {
            return HAL_OK;
        }

        /* A flash dolgozik. Ez a kezdeti driver blokkoltan varakozik. */
        HAL_Delay(1U);
    }
}

HAL_StatusTypeDef FLASH_WriteEnable(void)
{
    uint8_t status = 0U;
    HAL_StatusTypeDef result;

    result = FLASH_ReadStatus(&status);
    if (result != HAL_OK)
    {
        return result;
    }
    if ((status & FLASH_ERROR_MASK) != 0U)
    {
        return HAL_ERROR;
    }
    if ((status & FLASH_SR1_WIP) != 0U)
    {
        return HAL_BUSY;
    }

    result = Flash_CommandOnly(FLASH_CMD_WREN);
    if (result != HAL_OK)
    {
        return result;
    }

    result = FLASH_ReadStatus(&status);
    if (result != HAL_OK)
    {
        return result;
    }
    if ((status & FLASH_ERROR_MASK) != 0U)
    {
        return HAL_ERROR;
    }
    if ((status & FLASH_SR1_WIP) != 0U)
    {
        return HAL_BUSY;
    }
    return ((status & FLASH_SR1_WEL) != 0U) ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef FLASH_Init(void)
{
    uint8_t id[6] = {0U};
    uint8_t config1 = 0U;
    uint8_t config2 = 0U;
    uint8_t config3 = 0U;
    uint8_t status = 0U;
    HAL_StatusTypeDef result;

    flash_is_initialized = 0U;
    flash_page_size = 0U;

    /* A HAL_GetTick/HAL_Delay miatt mukodo SysTick es IRQ szukseges.
     * A tapnak a delay elejen mar a specifikalt tartomanyban kell lennie. */
    HAL_Delay(FLASH_POWER_UP_DELAY_MS);

    result = FLASH_Wake();
    if (result != HAL_OK)
    {
        return result;
    }

    /* Read Status meg busy kozben is kiadhato; RDID csak kesz flashen. */
    result = FLASH_WaitReady(FLASH_INIT_TIMEOUT_MS);
    if (result != HAL_OK)
    {
        return result;
    }

    /* A 6. bajt csaladazonositoja megkulonbozteti az FS-S csaladot a
     * hasonlo elso 3 JEDEC bajtot ado FL-S csaladtol. A publikus ReadID
     * tovabbra is csak a szokasos elso 3 bajtot adja vissza. */
    result = Flash_ReadBytes(FLASH_CMD_RDID, id, sizeof id, FLASH_IO_TIMEOUT_MS);
    if (result != HAL_OK)
    {
        return result;
    }
    if ((id[0] != 0x01U) || (id[1] != 0x02U) || (id[2] != 0x20U) ||
        (id[5] != 0x81U))
    {
        return HAL_ERROR;
    }

    /* CR1V olvasas: nincs cim es nincs dummy. Az 1-1-1 buszhoz nem kell
     * modositanunk a QUAD bitet: QUAD=1 mellett is mukodnek a legacy SPI
     * parancsok, amig QPI nincs bekapcsolva. A sikeres soros RDID ezt igazolja.
     * NV/OTP irast es resetet nem vegzunk. */
    result = Flash_ReadBytes(FLASH_CMD_RDCR1, &config1, 1U, FLASH_IO_TIMEOUT_MS);
    if (result != HAL_OK)
    {
        return result;
    }
    /* CR1V[7:6,4] RFU bitek az S25FS512S adatlapban 0-k. */
    if ((config1 & 0xD0U) != 0U)
    {
        return HAL_ERROR;
    }

    /* Regiszterolvasas a fejlacban megadott, ismert AL/RL beallitassal.
     * A memoria13h/12h/DCh mindig 4 bajtos, fuggetlenul ettol a beallitastol. */
    if (((FLASH_REGISTER_ADDRESS_SIZE != HAL_OSPI_ADDRESS_24_BITS) &&
         (FLASH_REGISTER_ADDRESS_SIZE != HAL_OSPI_ADDRESS_32_BITS)) ||
        (FLASH_REGISTER_DUMMY_CYCLES > 15U))
    {
        return HAL_ERROR;
    }
    result = Flash_ReadRegister(FLASH_REG_CR2V, &config2);
    if (result != HAL_OK) { return result; }
    if (((config2 & 0x0FU) != FLASH_REGISTER_DUMMY_CYCLES) ||
        ((config2 & 0x50U) != 0U) ||
        (((config2 & 0x80U) != 0U) !=
         (FLASH_REGISTER_ADDRESS_SIZE == HAL_OSPI_ADDRESS_32_BITS)))
    {
        return HAL_ERROR;
    }
    result = Flash_ReadRegister(FLASH_REG_CR3V, &config3);
    if (result != HAL_OK) { return result; }
    if ((config3 & 0xC0U) != 0U) { return HAL_ERROR; }
    flash_page_size = ((config3 & 0x10U) != 0U) ? 512U : 256U;
    flash_uniform_sectors = ((config3 & 0x08U) != 0U) ? 1U : 0U;
    flash_parameters_at_top = ((config1 & 0x04U) != 0U) ? 1U : 0U;

    /* Inicializalas utan ne maradjon veletlenul elesitve a write latch. */
    result = Flash_CommandOnly(FLASH_CMD_WRDI);
    if (result != HAL_OK)
    {
        return result;
    }
    result = FLASH_ReadStatus(&status);
    if (result != HAL_OK)
    {
        return result;
    }
    if ((status & (FLASH_ERROR_MASK | FLASH_SR1_WIP | FLASH_SR1_WEL)) != 0U)
    {
        return HAL_ERROR;
    }
    flash_is_initialized = 1U;
    return HAL_OK;
}

HAL_StatusTypeDef FLASH_Erase256K(uint32_t address)
{
    OSPI_RegularCmdTypeDef cmd;
    HAL_StatusTypeDef result;

    if (((address & (FLASH_SECTOR_SIZE_BYTES - 1U)) != 0U) ||
        (Flash_ValidRange(address, FLASH_SECTOR_SIZE_BYTES) == 0U))
    {
        return HAL_ERROR;
    }
    result = Flash_MemoryReady();
    if (result != HAL_OK) { return result; }
    if (flash_uniform_sectors == 0U)
    {
        if (((flash_parameters_at_top == 0U) && (address == 0U)) ||
            ((flash_parameters_at_top != 0U) &&
             (address == FLASH_SIZE_BYTES - FLASH_SECTOR_SIZE_BYTES)))
        {
            return HAL_ERROR;
        }
    }
    result = FLASH_WriteEnable();
    if (result != HAL_OK) { return result; }
    Flash_MakeMemoryCommand(&cmd, FLASH_CMD_ERASE_4B, address, 0U);
    result = HAL_OSPI_Command(&FLASH_OSPI_HANDLE, &cmd, FLASH_IO_TIMEOUT_MS);
    if (result != HAL_OK) { return result; }
    return Flash_WaitModification(FLASH_ERASE_TIMEOUT_MS);
}

HAL_StatusTypeDef FLASH_ProgramPage(uint32_t address, const uint8_t *data,
                                  uint32_t length)
{
    HAL_StatusTypeDef result;
    if ((data == NULL) || (length == 0U) ||
        (Flash_ValidRange(address, length) == 0U))
    {
        return HAL_ERROR;
    }
    result = Flash_MemoryReady();
    if (result != HAL_OK) { return result; }
    if (length > flash_page_size - (address % flash_page_size))
    {
        return HAL_ERROR;
    }
    result = Flash_CheckErasedECCUnits(address, length);
    if (result != HAL_OK) { return result; }
    return Flash_ProgramChunk(address, data, length);
}

HAL_StatusTypeDef FLASH_Write(uint32_t address, const uint8_t *data,
                            uint32_t length)
{
    HAL_StatusTypeDef result;
    uint32_t count;
    if ((Flash_ValidRange(address, length) == 0U) ||
        ((data == NULL) && (length != 0U)))
    {
        return HAL_ERROR;
    }
    if (length == 0U) { return HAL_OK; }
    result = Flash_MemoryReady();
    if (result != HAL_OK) { return result; }
    result = Flash_CheckErasedECCUnits(address, length);
    if (result != HAL_OK) { return result; }

    while (length != 0U)
    {
        count = flash_page_size - (address % flash_page_size);
        if (count > length) { count = length; }
        result = Flash_ProgramChunk(address, data, count);
        if (result != HAL_OK) { return result; }
        address += count;
        data += count;
        length -= count;
    }
    return HAL_OK;
}

HAL_StatusTypeDef FLASH_Read(uint32_t address, uint8_t *buffer, uint32_t length)
{
    HAL_StatusTypeDef result;
    uint32_t count;
    if ((Flash_ValidRange(address, length) == 0U) ||
        ((buffer == NULL) && (length != 0U)))
    {
        return HAL_ERROR;
    }
    if (length == 0U) { return HAL_OK; }
    result = Flash_MemoryReady();
    if (result != HAL_OK) { return result; }
    while (length != 0U)
    {
        count = (length > FLASH_READ_CHUNK_BYTES) ? FLASH_READ_CHUNK_BYTES : length;
        result = Flash_ReadMemoryChunk(address, buffer, count);
        if (result != HAL_OK) { return result; }
        address += count;
        buffer += count;
        length -= count;
    }
    return HAL_OK;
}

HAL_StatusTypeDef FLASH_Sleep(void)
{
    HAL_StatusTypeDef result;
    if (flash_is_initialized == 0U) { return HAL_ERROR; }
    if (flash_is_asleep != 0U) { return HAL_OK; }
    result = FLASH_WaitReady(FLASH_ERASE_TIMEOUT_MS);
    if (result != HAL_OK) { return result; }
    result = Flash_CommandOnly(FLASH_CMD_WRDI);
    if (result != HAL_OK) { return result; }
    result = Flash_CommandOnly(FLASH_CMD_ENTER_DPD);
    if (result != HAL_OK) { return result; }
    HAL_Delay(FLASH_SLEEP_DELAY_MS);
    flash_is_asleep = 1U;
    return HAL_OK;
}

