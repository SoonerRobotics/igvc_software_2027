/**
 * hub_clock.c - Boot on the internal 48 MHz clock, then try the crystal.
 *
 * Why: the generated SystemClock_Config() starts the 8 MHz crystal (HSE)
 * before the UART exists. If the crystal is dead it calls Error_Handler()
 * and the board hangs silently. Here the CPU boots on HSI48 (internal,
 * cannot fail), the console starts, and only then is the crystal tried with
 * a timeout, so a dead crystal is reported as "crystal FAIL - CAN disabled"
 * and UART + I2C keep working. Only FDCAN needs the crystal (D-002, D-016).
 * Decisions: D-021 (option b1), D-023.
 *
 * RISKS (accepted, D-023) - read before changing clocks or regenerating:
 *  1. hub_clock_boot() COPIES the CubeMX clock settings (flash latency 1,
 *     HSI divider 1, SYSCLK source HSI, AHB/APB divider 1). If the clock
 *     tree is changed in CubeMX, update hub_clock_boot() to match by hand;
 *     CubeMX will not do it.
 *  2. The CubeMX ticks "Do Not Generate Function Call" on SystemClock_Config
 *     and MX_FDCAN1_Init (Project Manager > Advanced Settings) are REQUIRED.
 *     After every regenerate, check that main.c does not call them. If it
 *     does, the silent hang on a dead crystal returns, and MX_FDCAN1_Init
 *     would run twice.
 *  3. A crystal that fails AFTER boot is detected by the Clock Security
 *     System (CSS, D-025): hub_can.c turns it on once CAN is running, and its
 *     NMI callback calls hub_clock_mark_hse_lost().
 *  4. A dead crystal adds about 100 ms (HSE_STARTUP_TIMEOUT) to boot.
 */
#include "app/hub_clock.h"
#include "app/hub_config.h"
#include "main.h"

/* volatile: hub_clock_mark_hse_lost() changes these inside the NMI. */
static volatile int      s_hse_ok;       /* 1 = crystal running (boot result, then CSS) */
static volatile int      s_hse_lost;     /* 1 = crystal stopped after boot */
static volatile uint32_t s_hse_lost_ms;  /* HAL_GetTick() when it stopped */

void hub_clock_boot(void)
{
  /* Same values as the generated SystemClock_Config(), minus the crystal
   * (risk 1: keep in step with CubeMX by hand). */
  RCC_OscInitTypeDef osc = {0};
  RCC_ClkInitTypeDef clk = {0};

  __HAL_FLASH_SET_LATENCY(FLASH_LATENCY_1);   /* 1 wait state for 48 MHz */

  osc.OscillatorType      = RCC_OSCILLATORTYPE_HSI;
  osc.HSIState            = RCC_HSI_ON;
  osc.HSIDiv              = RCC_HSI_DIV1;      /* HSI48 / 1 = 48 MHz */
  osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  if (HAL_RCC_OscConfig(&osc) != HAL_OK)
  {
    Error_Handler();                     /* internal oscillator: should never fail */
  }

  clk.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1;
  clk.SYSCLKSource   = RCC_SYSCLKSOURCE_HSI;
  clk.SYSCLKDivider  = RCC_SYSCLK_DIV1;
  clk.AHBCLKDivider  = RCC_HCLK_DIV1;
  clk.APB1CLKDivider = RCC_APB1_DIV1;
  if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
}

int hub_clock_start_hse(void)
{
#if HUB_TEST_FORCE_HSE_FAIL
  /* Test switch in hub_config.h: act as if the crystal did not start. */
  s_hse_ok = 0;
  return s_hse_ok;
#else
  RCC_OscInitTypeDef osc = {0};

  /* Only the crystal; the running HSI48 is left alone. The HAL waits up to
   * HSE_STARTUP_TIMEOUT (100 ms, stm32c0xx_hal_conf.h) for it to be ready. */
  osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  osc.HSEState       = RCC_HSE_ON;
  if (HAL_RCC_OscConfig(&osc) == HAL_OK)
  {
    s_hse_ok = 1;
  }
  else
  {
    /* Not ready in time: switch it off so a half-working crystal is never
     * used by FDCAN later. */
    __HAL_RCC_HSE_CONFIG(RCC_HSE_OFF);
    s_hse_ok = 0;
  }
  return s_hse_ok;
#endif
}

int hub_clock_hse_ok(void)
{
  return s_hse_ok;
}

void hub_clock_mark_hse_lost(void)
{
  /* Runs inside the NMI: only plain variable writes, no HAL calls. */
  s_hse_lost_ms = HAL_GetTick();
  s_hse_lost    = 1;
  s_hse_ok      = 0;
}

int hub_clock_hse_lost(uint32_t *tick_ms)
{
  if (s_hse_lost && (tick_ms != NULL))
  {
    *tick_ms = s_hse_lost_ms;
  }
  return s_hse_lost;
}
