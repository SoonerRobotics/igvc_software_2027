/**
 * hub_app.c - The Hub application. See hub_app.h for the overview.
 * Decisions: D-019 (super loop), D-021/D-024 (crystal check, PB1 recessive),
 * D-025 (CSS), D-026 (INA220), D-029 (CAN), D-030 (this module + watchdog).
 *
 * Words used below:
 *  - reset cause: the chip keeps flags (RCC CSR2 register) saying what caused
 *    the last reset. We read them once at boot, then clear them, so the next
 *    boot only shows its own cause.
 *  - backup register (PWR BKP0R): a register that is not cleared by a normal
 *    reset (to be confirmed on the bench, test T6). Error_Handler / HardFault
 *    write a marker there just before hanging, so after the watchdog reset we
 *    can print "(after Error_Handler)".
 *  - feeding the watchdog: writing the reload key, which restarts its 1 s
 *    countdown. Done ONCE per main-loop pass, at the end. Never in an
 *    interrupt and never inside a command, or a stuck loop would not be caught.
 */
#include "app/hub_app.h"
#include "app/hub_config.h"
#include "app/console.h"
#include "app/hub_clock.h"
#include "app/hub_can.h"
#include "app/i2c_bus.h"
#include "app/ina220.h"

#include <stdio.h>
#include <string.h>

/* ---------------------------------------------------------------------------
 * State (main loop only; nothing here is touched by an interrupt)
 * ------------------------------------------------------------------------- */
static hub_app_hw_t s_hw;                       /* copy of main.c's handles */
static const char  *s_reset_cause = "unknown";  /* decoded at boot */
static uint32_t     s_fatal_code;               /* backup-register marker found at boot */
static uint32_t     s_boot_ms;                  /* how long hub_app_init took */
static uint32_t     s_wdg_ms;                   /* watchdog timeout, 0 = no watchdog */

/* Loop timing, in whole ms (HAL_GetTick steps): a normal pass shows 0. */
static uint32_t     s_max_pass_ms;              /* longest full pass since boot */
static uint32_t     s_max_console_ms;           /* longest console_poll (a command runs inside it) */
static uint32_t     s_max_ina_ms;               /* longest ina220_poll */
static uint32_t     s_max_can_ms;               /* longest hub_can_poll */
static uint32_t     s_passes;                   /* passes in the current 1 s window */
static uint32_t     s_passes_per_s;             /* passes in the last full window */
static uint32_t     s_rate_window_ms;           /* start of the current window */

static void cmd_wdtest(int argc, char *argv[]);
static void cmd_reset(int argc, char *argv[]);
static const console_cmd_t s_cmd_wdtest =
  { "wdtest", cmd_wdtest, "hang to prove the watchdog reset; wdtest error = via Error_Handler" };
static const console_cmd_t s_cmd_reset =
  { "reset",  cmd_reset,  "restart the Hub now (software reset)" };

/* ---------------------------------------------------------------------------
 * Watchdog helpers
 * ------------------------------------------------------------------------- */

/* Restart the watchdog countdown (if CubeMX started one). */
static void wdg_feed(void)
{
#ifdef HAL_IWDG_MODULE_ENABLED
  if (s_hw.hiwdg != NULL)
  {
    (void)HAL_IWDG_Refresh(s_hw.hiwdg);
  }
#endif
}

/* Watchdog timeout in ms, worked out from the CubeMX values:
 * (reload + 1) x divider / 32 kHz. The prescaler field is a code:
 * 0 -> /4, 1 -> /8, ... 6 and 7 -> /256. Returns 0 if there is no watchdog.
 * The 32 kHz LSI clock is not precise, so the real time is "about". */
static uint32_t wdg_timeout_ms(void)
{
#ifdef HAL_IWDG_MODULE_ENABLED
  if (s_hw.hiwdg != NULL)
  {
    uint32_t code    = s_hw.hiwdg->Init.Prescaler & 7u;
    uint32_t divider = 4u << ((code > 6u) ? 6u : code);
    return ((s_hw.hiwdg->Init.Reload + 1u) * divider * 1000u) / LSI_VALUE;
  }
#endif
  return 0u;
}

/* ---------------------------------------------------------------------------
 * Reset cause
 * ------------------------------------------------------------------------- */

/* Decode and clear the reset flags and the backup-register marker.
 * Order matters: the reset PIN flag is set on EVERY reset (the chip pulses
 * its own NRST pin), so it is checked last. */
static void reset_cause_read(void)
{
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST))
  {
    s_reset_cause = "watchdog (IWDG)";
  }
  else if (__HAL_RCC_GET_FLAG(RCC_FLAG_WWDGRST))
  {
    s_reset_cause = "window watchdog";
  }
  else if (__HAL_RCC_GET_FLAG(RCC_FLAG_SFTRST))
  {
    s_reset_cause = "software (reset command or debugger)";
  }
  else if (__HAL_RCC_GET_FLAG(RCC_FLAG_LPWRRST))
  {
    s_reset_cause = "low-power";
  }
  else if (__HAL_RCC_GET_FLAG(RCC_FLAG_OBLRST))
  {
    s_reset_cause = "option-byte load";
  }
  else if (__HAL_RCC_GET_FLAG(RCC_FLAG_PWRRST))
  {
    s_reset_cause = "power-on / brown-out";
  }
  else if (__HAL_RCC_GET_FLAG(RCC_FLAG_PINRST))
  {
    s_reset_cause = "reset pin (NRST button or ST-LINK)";
  }
  __HAL_RCC_CLEAR_RESET_FLAGS();

  /* PWR clock is already on (HAL_MspInit). Read the marker, then clear it
   * so it is only reported once. */
  s_fatal_code = PWR->BKP0R;
  PWR->BKP0R   = 0u;
}

/* " (after Error_Handler)" etc., or "" if no marker. */
static const char *fatal_text(void)
{
  switch (s_fatal_code)
  {
    case HUB_FATAL_ERROR_HANDLER: return " (after Error_Handler)";
    case HUB_FATAL_HARDFAULT:     return " (after HardFault)";
    default:                      return "";
  }
}

void hub_app_note_fatal(uint32_t code)
{
  PWR->BKP0R = code;                     /* one register write: safe anywhere */
}

/* ---------------------------------------------------------------------------
 * Extra lines for the "status" command (hooked into console.c)
 * ------------------------------------------------------------------------- */
static void status_extra(void)
{
  printf("last reset: %s%s\n", s_reset_cause, fatal_text());
  if (s_wdg_ms > 0u)
  {
    printf("watchdog: ON, about %lu ms (fed once per loop pass)\n", (unsigned long)s_wdg_ms);
  }
  else
  {
    printf("watchdog: OFF (not enabled in CubeMX)\n");
  }
  printf("loop: longest pass %lu ms (console %lu, INA220 %lu, CAN %lu), %lu passes/s\n",
         (unsigned long)s_max_pass_ms, (unsigned long)s_max_console_ms,
         (unsigned long)s_max_ina_ms, (unsigned long)s_max_can_ms,
         (unsigned long)s_passes_per_s);
  printf("CAN: %s; boot took %lu ms\n", hub_can_state_name(hub_can_state()),
         (unsigned long)s_boot_ms);
}

/* ---------------------------------------------------------------------------
 * Boot
 * ------------------------------------------------------------------------- */
void hub_app_init(const hub_app_hw_t *hw)
{
  uint32_t start = HAL_GetTick();

  if ((hw == NULL) || (hw->fdcan_init == NULL))
  {
    Error_Handler();                     /* programming error in main.c */
  }
  s_hw = *hw;

  /* 1) Read why we reset, before anything else can change the flags. */
  reset_cause_read();

  /* 2) Console first, so every later step can report (prints the banner). */
  console_init(s_hw.huart);

  /* 3) Pause the watchdog while the debugger has the CPU halted (at a
   *    breakpoint), so debugging does not cause resets. It has no effect
   *    without a debugger. Breakpoints inside the generated MX_..._Init
   *    functions run before this line and are not covered. */
  __HAL_RCC_DBGMCU_CLK_ENABLE();
  __HAL_DBGMCU_FREEZE_IWDG();

  printf("last reset: %s%s\n", s_reset_cause, fatal_text());

  /* 4) Try the 8 MHz crystal now that the UART can report it (D-021). A dead
   *    crystal adds about 100 ms. FDCAN runs from the crystal, so it is only
   *    set up if the crystal started; UART and I2C work either way. */
  if (hub_clock_start_hse())
  {
    printf("crystal OK\n");
    s_hw.fdcan_init();                   /* MX_FDCAN1_Init() from main.c */
  }
  else
  {
    printf("crystal FAIL - CAN disabled\n");
    /* FDCAN is never set up, so PB1 (FDCAN1_TX -> MAX3051 TXD) would float
     * and could jam the robot CAN bus. Drive it HIGH = recessive (D-024). */
    hub_can_hold_tx_recessive();
  }
  wdg_feed();                            /* the crystal wait can take 100 ms */

  /* 5) CAN (D-029): filters, start, Clock Security System. Without the
   *    crystal every CAN function is a safe no-op. */
  hub_can_init(s_hw.hfdcan);

  /* 6) I2C bus and the INA220 port sensors (D-026). A chip that does not
   *    answer is reported and retried later; it never stops the boot. */
  i2c_bus_init(s_hw.hi2c);
  ina220_init();

  /* 7) Our commands and the extra "status" lines. */
  (void)console_register(&s_cmd_wdtest);
  (void)console_register(&s_cmd_reset);
  console_set_status_hook(status_extra);

  /* 8) Boot summary. CAN faults (init failed, no crystal) are only reported:
   *    the Hub keeps monitoring power (reviewer Rec 7). */
  uint32_t enabled = 0u;
  uint32_t found   = 0u;
  for (uint8_t i = 0; i < HUB_NUM_PORTS; i++)
  {
    const ina_port_t *p = ina220_get_port(i);
    if ((p != NULL) && (p->state != INA_UNUSED))
    {
      enabled++;
      if (p->state == INA_OK)
      {
        found++;
      }
    }
  }
  s_wdg_ms  = wdg_timeout_ms();
  s_boot_ms = HAL_GetTick() - start;
  printf("boot done in %lu ms: crystal %s, CAN %s, INA220 %lu of %lu, ",
         (unsigned long)s_boot_ms, hub_clock_hse_ok() ? "OK" : "FAIL",
         hub_can_state_name(hub_can_state()), (unsigned long)found, (unsigned long)enabled);
  if (s_wdg_ms > 0u)
  {
    printf("watchdog about %lu ms\n", (unsigned long)s_wdg_ms);
    if (s_wdg_ms < HUB_WDG_MIN_MS)
    {
      printf("WARNING: watchdog under %u ms - long commands may reset the Hub; check CubeMX IWDG\n",
             (unsigned)HUB_WDG_MIN_MS);
    }
  }
  else
  {
    printf("watchdog OFF\n");
  }

  wdg_feed();
  s_rate_window_ms = HAL_GetTick();
}

/* ---------------------------------------------------------------------------
 * Main loop
 * ------------------------------------------------------------------------- */
void hub_app_run(void)
{
  uint32_t t0 = HAL_GetTick();
  console_poll();                        /* typed characters; at most one command */
  uint32_t t1 = HAL_GetTick();
  ina220_poll();                         /* at most one INA220 per pass (~1 ms) */
  uint32_t t2 = HAL_GetTick();
  hub_can_poll();                        /* received frames, bus health, Hub frames */
  uint32_t t3 = HAL_GetTick();

  /* Longest time per part and per pass: shows how close a pass ever came
   * to the watchdog timeout ("status"). */
  if ((t1 - t0) > s_max_console_ms) { s_max_console_ms = t1 - t0; }
  if ((t2 - t1) > s_max_ina_ms)     { s_max_ina_ms     = t2 - t1; }
  if ((t3 - t2) > s_max_can_ms)     { s_max_can_ms     = t3 - t2; }
  if ((t3 - t0) > s_max_pass_ms)    { s_max_pass_ms    = t3 - t0; }

  s_passes++;
  if ((t3 - s_rate_window_ms) >= 1000u)
  {
    s_passes_per_s   = s_passes;
    s_passes         = 0u;
    s_rate_window_ms = t3;
  }

  /* The ONLY place the watchdog is fed while running. If anything above
   * ever gets stuck, this line is not reached and the Hub resets in ~1 s. */
  wdg_feed();
}

/* ---------------------------------------------------------------------------
 * Console commands
 * ------------------------------------------------------------------------- */

/* "wdtest": stop the main loop on purpose; the watchdog must reset the Hub
 * and the next boot must print "last reset: watchdog (IWDG)".
 * "wdtest error": the same through Error_Handler() (interrupts off). */
static void cmd_wdtest(int argc, char *argv[])
{
  if (s_wdg_ms == 0u)
  {
    printf("watchdog is OFF: nothing would reset the Hub, so not hanging\n");
    return;
  }
  if ((argc >= 2) && (strcmp(argv[1], "error") == 0))
  {
    printf("calling Error_Handler(): expect a watchdog reset in about %lu ms\n",
           (unsigned long)s_wdg_ms);
    Error_Handler();                     /* never returns */
    return;
  }
  if (argc >= 2)
  {
    printf("usage: wdtest | wdtest error\n");
    return;
  }
  printf("main loop hanging now (interrupts on): expect a watchdog reset in about %lu ms\n",
         (unsigned long)s_wdg_ms);
  console_flush(50);                     /* send the line before we stop */
  while (1)
  {
    __NOP();                             /* nothing feeds the watchdog here */
  }
}

/* "reset": software reset (the next boot shows "last reset: software"). */
static void cmd_reset(int argc, char *argv[])
{
  (void)argc;
  (void)argv;
  printf("resetting...\n");
  console_flush(50);
  NVIC_SystemReset();
}
