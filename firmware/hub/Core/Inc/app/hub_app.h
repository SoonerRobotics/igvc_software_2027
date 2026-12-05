/**
 * hub_app.h - The Hub application: ties all modules together (D-019, D-030).
 *
 * main.c (USER CODE only) calls hub_app_init() once and hub_app_run() in its
 * endless loop; everything else happens in the modules:
 *   console (UART menu), hub_clock (crystal), hub_can (CAN bus),
 *   i2c_bus + ina220 (port power readings).
 *
 * hub_app adds:
 *  - the boot order (console -> crystal check -> CAN -> I2C -> INA220s),
 *  - a "last reset" report (power-on, reset pin, software, watchdog...),
 *  - the watchdog feed: once per main-loop pass, never in an interrupt,
 *  - loop timing (longest pass), shown by "status",
 *  - console commands "wdtest" and "reset".
 *
 * Watchdog (IWDG = independent watchdog): a counter on its own 32 kHz clock
 * that resets the chip if the firmware does not "feed" it within about 1 s.
 * CubeMX starts it (MX_IWDG_Init) before hub_app_init; once started it
 * cannot be stopped. So any hang (stuck loop, Error_Handler, HardFault) ends
 * in a reset, and the next boot prints "last reset: watchdog".
 */
#ifndef HUB_APP_H
#define HUB_APP_H

#include <stdint.h>
#include "main.h"   /* HAL handle types; HAL_IWDG_MODULE_ENABLED comes from the HAL config */

/* The hardware handles from main.c. main.c fills this in USER CODE 2:
 * the handles are global there, but MX_FDCAN1_Init() is "static" (only
 * main.c can call it by name), so main.c passes its address instead. */
typedef struct
{
  UART_HandleTypeDef  *huart;        /* &huart1: console */
  I2C_HandleTypeDef   *hi2c;         /* &hi2c1: INA220 bus */
  FDCAN_HandleTypeDef *hfdcan;       /* &hfdcan1: robot CAN bus */
  void               (*fdcan_init)(void);  /* MX_FDCAN1_Init: run only if the crystal starts */
#ifdef HAL_IWDG_MODULE_ENABLED
  IWDG_HandleTypeDef  *hiwdg;        /* &hiwdg: watchdog started by CubeMX (NULL = none) */
#endif
} hub_app_hw_t;

/* Values left in a backup register by Error_Handler / HardFault just before
 * they hang, so the next boot can say what happened (D-030). They are only
 * markers (ASCII "ERRH" / "HARD"), not CAN IDs. */
#define HUB_FATAL_ERROR_HANDLER  0x45525248u
#define HUB_FATAL_HARDFAULT      0x48415244u

/* Whole boot sequence, once, from main.c USER CODE 2 (after the generated
 * MX_..._Init calls). Never stops: a missing crystal, CAN or chip is
 * reported and the Hub keeps monitoring power. */
void hub_app_init(const hub_app_hw_t *hw);

/* One main-loop pass: console, INA220s, CAN, then feed the watchdog.
 * Call it forever from main.c USER CODE 3. Main loop only. */
void hub_app_run(void);

/* Leave a "why I died" marker (HUB_FATAL_...) for the next boot.
 * One register write: safe in Error_Handler and in the HardFault handler. */
void hub_app_note_fatal(uint32_t code);

#endif /* HUB_APP_H */
