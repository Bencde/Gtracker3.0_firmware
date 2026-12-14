/*
 * Flash.h
 *
 *  Created on: Oct 24, 2026
 *      Author: bencd
 */

#ifndef INC_FLASH_H_
#define INC_FLASH_H_

#include "stm32u5xx_hal.h"
#include <stdint.h>


/* A CubeMX altal letrehozott OCTOSPI handle neve. */
#ifndef FLASH_OSPI_HANDLE
#define FLASH_OSPI_HANDLE hospi1
#endif
extern OSPI_HandleTypeDef FLASH_OSPI_HANDLE;
extern UART_HandleTypeDef huart1;
extern uint8_t flash_id[3];
extern uint8_t flash_status;

#define FLASH_SR1_WIP       0x01U  /* Belso muvelet folyamatban. */
#define FLASH_SR1_WEL       0x02U  /* Iras engedelyezve. */
#define FLASH_SR1_E_ERR     0x20U  /* Torlesi hiba. */
#define FLASH_SR1_P_ERR     0x40U  /* Programozasi hiba. */

#define FLASH_SIZE_BYTES          0x04000000UL /* 64 MiB */
#define FLASH_SECTOR_SIZE_BYTES   0x00040000UL /* 256 KiB */
#define FLASH_ECC_UNIT_SIZE_BYTES 16U

/* KIZAROLAG RDAR regiszterolvasas beallitasai; a memoriaparancsok
 * ettol fuggetlenul mindig 4 bajtos cimet hasznalnak.
 * A korabbi driver nem modositotta ezeket: gyari AL=0, RL=8.
 * Csak akkor valtoztasd, ha a flash CR2V beallitasat mashol modositottad. */
#ifndef FLASH_REGISTER_ADDRESS_SIZE
#define FLASH_REGISTER_ADDRESS_SIZE HAL_OSPI_ADDRESS_24_BITS
#endif
#ifndef FLASH_REGISTER_DUMMY_CYCLES
#define FLASH_REGISTER_DUMMY_CYCLES 8U
#endif



void TestFlash();

/* Vegeztesd a HAL_Init / ora / GPIO / MX_OCTOSPI1_Init hivasokat elotte.
 * A flash gyari legacy SPI allapotat, vagy korabban SPI-ban hagyott
 * konfiguraciojat varja. QPI-bol nem vegez automatikus helyreallitast.
 * A memoria tartalmat es a nem felejto/OTP regisztereket nem modositja.
 * Siker utan a flash ebren van, WEL=0. */
HAL_StatusTypeDef FLASH_Init(void);

/* DPD feloldas (ABh), ebredesi varakozassal. Ebren is meghivhato. */
HAL_StatusTypeDef FLASH_Wake(void);

/* Harom JEDEC bajt: S25FS512S eseten 01h, 02h, 20h.
 * A buffer legalabb 3 bajtos legyen. Nem ebreszt automatikusan. */
HAL_StatusTypeDef FLASH_ReadID(uint8_t id[3]);

/* SR1V kiolvasasa. Nem ebreszt es nem torol hibajelzoket. */
HAL_StatusTypeDef FLASH_ReadStatus(uint8_t *status);

/* Csak ebren es kesz flashre. Busy eseten HAL_BUSY, P/E hibanal HAL_ERROR.
 * Siker eseten a WEL visszaolvasassal ellenorzott. */
HAL_StatusTypeDef FLASH_WriteEnable(void);

/* Ebren levo flash WIP bitjet varja, P_ERR/E_ERR ellenorzessel.
 * timeout_ms=0: azonnali HAL_TIMEOUT. Veges, blokkolt varakozas;
 * a SysTick/idoalapnak es a megszakitasoknak mukodniuk kell.
 * Nem old fel suspend allapotot es nem torol statuszhibat. */
HAL_StatusTypeDef FLASH_WaitReady(uint32_t timeout_ms);

/* A kovetkezo ot fuggvenyhez sikeres FLASH_Init es ebren levo flash kell.
 * Torles/iras elott nincs automatikus ebresztes, torles vagy hibatorles.
 * Kivetel: a 0 hosszus Read/Write ervenyes cimmel I/O nelkuli HAL_OK. */

/* address a 256 KiB-os szektor KEZDOCIME legyen. Hibrid kiosztasban
 * a 4 KiB parameter-szektorokkal fedett 256 KiB-os tartomanyt elutasitja.
 * A teljes elfogadott szektor osszes adata elvesz! */
HAL_StatusTypeDef FLASH_Erase256K(uint32_t address);

/* Egy aktualis, 256 vagy 512 bajtos lapon belul programoz.
 * length=0 ervenytelen. A cimtartomanyt es a laphatart ellenorzi.
 * Az erintett TELJES 16-bajtos ECC egysegek torles ota erintetlenek legyenek;
 * a driver FF visszaolvasassal ellenorzi oket (a rejtett ECC-t ez nem igazolja).
 * Tetszoleges cim/hossz megengedett, de kovetkezo rekordnal 16-bajtos
 * hatarra kell tovabblepni. A muveletet teljesen megvarja. */
HAL_StatusTypeDef FLASH_ProgramPage(uint32_t address, const uint8_t *data,
                                  uint32_t length);

/* Hosszabb adat laphataroknal darabolva, automatikus WREN es varakozas.
 * A teljes celteruletet ELORE ellenorzi, hogy ne irjon mar hasznalt ECC
 * egysegre. Nem vegez automatikus torlest. I/O hiba eseten reszleges
 * programozas lehetseges; a fuggveny nem tranzakcios/atomikus. */
HAL_StatusTypeDef FLASH_Write(uint32_t address, const uint8_t *data,
                            uint32_t length);

/* 13h parancs, 4 bajtos cim, 0 dummy, SCK legfeljebb 50 MHz.
 * A tartomanyt ellenorzi, nagy olvasast 4096-bajtos atvitelekre bont. */
HAL_StatusTypeDef FLASH_Read(uint32_t address, uint8_t *buffer,
                           uint32_t length);

/* Megvarja a folyamatban levo muveletet, kikapcsolja a WEL-t,
 * majd B9h DPD parancsot kuld es kivarja a belepesi idot.
 * Mar alvo flash eseten HAL_OK. Az ebreszteshez FLASH_Wake(). */
HAL_StatusTypeDef FLASH_Sleep(void);



#endif /* INC_FLASH_H_ */
