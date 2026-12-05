/**
 * i2c_bus.c - Safe access to the shared I2C1 bus. See i2c_bus.h.
 *
 * Timing (100 kHz, 1 bit = 10 us):
 *  - one 16-bit register read = about 48 bit times = about 0.5 ms;
 *  - a missing chip NACKs right after the address byte: about 0.1 ms;
 *  - a stuck bus is caught by bus_is_free() in microseconds, so the HAL's own
 *    25 ms busy-wait is never reached. The worst case left is a transfer that
 *    starts and then hangs: our 10 ms timeout plus up to 25 ms inside the HAL's
 *    error handling, about 35 ms, once (the bus is then seen as stuck).
 * Decisions: D-007 (one bus, timeouts + recovery), D-026 (this module).
 */
#include "app/i2c_bus.h"
#include "app/hub_config.h"
#include "app/console.h"

#include <stdio.h>
#include <string.h>

/* Bus pins, fixed by the schematic (D-005): PB8 = SCL, PB9 = SDA. */
#define SCL_PORT  GPIOB
#define SCL_PIN   GPIO_PIN_8
#define SDA_PORT  GPIOB
#define SDA_PIN   GPIO_PIN_9

/* Clock pulses sent during recovery. 9 is enough: a chip in the middle of a
 * byte needs at most 8 more clocks plus 1 for the acknowledge. */
#define RECOVER_PULSES  9

/* ---------------------------------------------------------------------------
 * State (main loop only, never touched by an interrupt -> no volatile needed)
 * ------------------------------------------------------------------------- */
static I2C_HandleTypeDef *s_hi2c;          /* NULL until i2c_bus_init */

static uint32_t s_cnt_ok;                  /* transfers that worked */
static uint32_t s_cnt_nack;                /* no answer (chip missing) */
static uint32_t s_cnt_timeout;             /* started but did not finish */
static uint32_t s_cnt_stuck;               /* bus found not free before a transfer */
static uint32_t s_cnt_err;                 /* other HAL errors */
static uint32_t s_cnt_recover;             /* recoveries run */
static uint32_t s_cnt_recover_fail;        /* recoveries that left the bus stuck */
static uint32_t s_max_ms;                  /* longest single call, in ms (1 ms steps) */

static uint8_t  s_recovered_once;          /* 0 until the first recovery */
static uint32_t s_last_recover_ms;         /* HAL_GetTick() of the last recovery */

static void cmd_scan(int argc, char *argv[]);
static void cmd_i2c(int argc, char *argv[]);

static const console_cmd_t s_cmd_scan = { "scan", cmd_scan, "list I2C addresses that answer; bench only (blocks ~12 ms)" };
static const console_cmd_t s_cmd_i2c  = { "i2c",  cmd_i2c,  "I2C counters; 'i2c reset' frees a stuck bus" };

/* ---------------------------------------------------------------------------
 * Small helpers
 * ------------------------------------------------------------------------- */

/* Wait at least about 5 us (half of one 100 kHz clock period).
 * The Cortex-M0+ has no cycle counter, so this is a counted loop.
 * 5 us at 48 MHz = 240 CPU cycles. Each pass takes at least about 4 cycles
 * even with full optimisation, so 60 passes is >= 5 us; without optimisation
 * it is slower (about 15 us), which is fine: I2C only has MINIMUM times. */
static void delay_5us(void)
{
  for (volatile uint32_t i = 0; i < 60u; i++)
  {
    /* nothing: just burn time */
  }
}

/* The bus is free when the I2C peripheral is not busy and both lines are HIGH.
 * The pin input register can be read even while the pins belong to I2C. */
static int bus_is_free(void)
{
  if (__HAL_I2C_GET_FLAG(s_hi2c, I2C_FLAG_BUSY) == SET)
  {
    return 0;
  }
  return (HAL_GPIO_ReadPin(SCL_PORT, SCL_PIN) == GPIO_PIN_SET) &&
         (HAL_GPIO_ReadPin(SDA_PORT, SDA_PIN) == GPIO_PIN_SET);
}

/* Restart the I2C1 peripheral with the settings CubeMX gave it (kept in
 * s_hi2c->Init). DeInit hands the pins back as plain inputs; Init (through
 * HAL_I2C_MspInit) gives them to I2C again. Filters are set as in MX_I2C1_Init. */
static void reinit_peripheral(void)
{
  (void)HAL_I2C_DeInit(s_hi2c);
  (void)HAL_I2C_Init(s_hi2c);
  (void)HAL_I2CEx_ConfigAnalogFilter(s_hi2c, I2C_ANALOGFILTER_ENABLE);
  (void)HAL_I2CEx_ConfigDigitalFilter(s_hi2c, 0);
}

/* Turn a HAL result into our short list of results. */
static i2c_status_t from_hal(HAL_StatusTypeDef st)
{
  if (st == HAL_OK)
  {
    return I2C_OK;
  }
  if (st == HAL_TIMEOUT)
  {
    return I2C_TIMEOUT;
  }
  if (st == HAL_ERROR)
  {
    uint32_t code = HAL_I2C_GetError(s_hi2c);
    /* Timeout is checked FIRST: a NACK whose STOP then never came is a
     * timeout (the peripheral gets restarted), not a simple missing chip. */
    if (code & HAL_I2C_ERROR_TIMEOUT)
    {
      return I2C_TIMEOUT;
    }
    if (code & HAL_I2C_ERROR_AF)         /* "acknowledge failure" = NACK */
    {
      return I2C_NACK;
    }
  }
  return I2C_ERR;                        /* HAL_BUSY or another error */
}

/* Recovery, only if the once-per-HUB_I2C_RECOVER_MIN_MS limit allows it. */
static void recover_if_allowed(void)
{
  if (s_recovered_once &&
      ((HAL_GetTick() - s_last_recover_ms) < HUB_I2C_RECOVER_MIN_MS))
  {
    return;
  }
  (void)i2c_bus_recover();
}

/* Run before every transfer. Returns I2C_OK if the bus is free (after a
 * recovery if needed), I2C_BUS_STUCK otherwise. */
static i2c_status_t make_bus_ready(void)
{
  if (s_hi2c == NULL)
  {
    return I2C_ERR;
  }
  if (bus_is_free())
  {
    return I2C_OK;
  }
  s_cnt_stuck++;
  recover_if_allowed();
  return bus_is_free() ? I2C_OK : I2C_BUS_STUCK;
}

/* Count a result, remember the longest call, and restart the peripheral
 * after errors that may have left it in a bad state. */
static i2c_status_t finish(i2c_status_t st, uint32_t start_ms)
{
  uint32_t took = HAL_GetTick() - start_ms;
  if (took > s_max_ms)
  {
    s_max_ms = took;
  }

  switch (st)
  {
    case I2C_OK:      s_cnt_ok++;      break;
    case I2C_NACK:    s_cnt_nack++;    break;
    case I2C_TIMEOUT: s_cnt_timeout++; reinit_peripheral(); break;
    default:          s_cnt_err++;     reinit_peripheral(); break;
  }
  return st;
}

/* ---------------------------------------------------------------------------
 * Public functions
 * ------------------------------------------------------------------------- */
void i2c_bus_init(I2C_HandleTypeDef *hi2c)
{
  s_hi2c = hi2c;
  (void)console_register(&s_cmd_scan);
  (void)console_register(&s_cmd_i2c);

  /* A reset in the middle of a read can leave a chip holding SDA LOW. */
  if (HAL_GPIO_ReadPin(SDA_PORT, SDA_PIN) == GPIO_PIN_RESET)
  {
    printf("I2C: SDA low at boot, recovery %s\n", i2c_bus_recover() ? "OK" : "FAILED");
  }
}

i2c_status_t i2c_bus_read16(uint8_t addr7, uint8_t reg, uint16_t *value)
{
  uint8_t buf[2];
  i2c_status_t st = make_bus_ready();
  if (st != I2C_OK)
  {
    return st;                           /* stuck: return at once, no HAL wait */
  }

  uint32_t start = HAL_GetTick();
  /* Mem_Read = write the register number, then read 2 bytes (repeated start).
   * The HAL wants the address shifted left by 1. */
  st = from_hal(HAL_I2C_Mem_Read(s_hi2c, (uint16_t)(addr7 << 1), reg,
                                 I2C_MEMADD_SIZE_8BIT, buf, 2, HUB_I2C_TIMEOUT_MS));
  if (st == I2C_OK)
  {
    *value = (uint16_t)(((uint16_t)buf[0] << 8) | buf[1]);   /* high byte first */
  }
  return finish(st, start);
}

i2c_status_t i2c_bus_write16(uint8_t addr7, uint8_t reg, uint16_t value)
{
  uint8_t buf[2] = { (uint8_t)(value >> 8), (uint8_t)(value & 0xFFu) };
  i2c_status_t st = make_bus_ready();
  if (st != I2C_OK)
  {
    return st;
  }

  uint32_t start = HAL_GetTick();
  st = from_hal(HAL_I2C_Mem_Write(s_hi2c, (uint16_t)(addr7 << 1), reg,
                                  I2C_MEMADD_SIZE_8BIT, buf, 2, HUB_I2C_TIMEOUT_MS));
  return finish(st, start);
}

i2c_status_t i2c_bus_probe(uint8_t addr7)
{
  i2c_status_t st = make_bus_ready();
  if (st != I2C_OK)
  {
    return st;
  }

  uint32_t start = HAL_GetTick();
  HAL_StatusTypeDef hal = HAL_I2C_IsDeviceReady(s_hi2c, (uint16_t)(addr7 << 1), 1,
                                                HUB_I2C_TIMEOUT_MS);
  uint32_t took = HAL_GetTick() - start;
  if (took > s_max_ms)
  {
    s_max_ms = took;
  }
  if (hal == HAL_OK)
  {
    return I2C_OK;
  }

  /* HAL quirk: IsDeviceReady reports a plain "nobody answered" as
   * HAL_I2C_ERROR_TIMEOUT too, so the error code alone cannot tell a
   * missing chip from a hung transfer. Sort it out like this:
   *  - any error bit other than TIMEOUT/AF (bus error, arbitration lost,
   *    HAL_BUSY) -> ERROR;
   *  - the call really ran for the full timeout             -> TIMEOUT;
   *  - otherwise it ended quickly with no answer            -> NACK.
   * Plain NACKs are not counted: a scan gets ~100 of them on purpose. */
  uint32_t code = HAL_I2C_GetError(s_hi2c);
  if ((hal != HAL_ERROR) ||
      ((code & ~(uint32_t)(HAL_I2C_ERROR_TIMEOUT | HAL_I2C_ERROR_AF)) != 0u))
  {
    st = I2C_ERR;
  }
  else if (took >= HUB_I2C_TIMEOUT_MS)
  {
    st = I2C_TIMEOUT;
  }
  else
  {
    st = I2C_NACK;
  }

  if (st == I2C_TIMEOUT)
  {
    s_cnt_timeout++;
    reinit_peripheral();
  }
  else if (st == I2C_ERR)
  {
    s_cnt_err++;
    reinit_peripheral();
  }

  /* A NACK on a bus that is not free means the bus is stuck, not that the
   * chip is missing. */
  if ((st == I2C_NACK) && !bus_is_free())
  {
    st = I2C_BUS_STUCK;
  }
  return st;
}

int i2c_bus_recover(void)
{
  GPIO_InitTypeDef g = {0};

  if (s_hi2c == NULL)
  {
    return 0;
  }
  s_cnt_recover++;
  s_recovered_once = 1;
  s_last_recover_ms = HAL_GetTick();

  /* 1) Take the pins away from the I2C peripheral. */
  (void)HAL_I2C_DeInit(s_hi2c);

  /* 2) Drive them by hand as open-drain outputs: writing 0 pulls LOW,
   *    writing 1 lets the 4.7k pull-up make HIGH. Set HIGH before switching
   *    to output so the lines never glitch LOW. Input still reads the pin. */
  HAL_GPIO_WritePin(SCL_PORT, SCL_PIN, GPIO_PIN_SET);
  HAL_GPIO_WritePin(SDA_PORT, SDA_PIN, GPIO_PIN_SET);
  g.Mode  = GPIO_MODE_OUTPUT_OD;
  g.Pull  = GPIO_NOPULL;
  g.Speed = GPIO_SPEED_FREQ_LOW;
  g.Pin   = SCL_PIN;
  HAL_GPIO_Init(SCL_PORT, &g);
  g.Pin   = SDA_PIN;
  HAL_GPIO_Init(SDA_PORT, &g);
  delay_5us();

  /* 3) Clock SCL until the chip that holds SDA finishes its byte and lets go. */
  for (int i = 0; (i < RECOVER_PULSES) &&
                  (HAL_GPIO_ReadPin(SDA_PORT, SDA_PIN) == GPIO_PIN_RESET); i++)
  {
    HAL_GPIO_WritePin(SCL_PORT, SCL_PIN, GPIO_PIN_RESET);
    delay_5us();
    HAL_GPIO_WritePin(SCL_PORT, SCL_PIN, GPIO_PIN_SET);
    delay_5us();
  }

  /* 4) Send a STOP (SDA goes LOW -> HIGH while SCL is HIGH) so every chip
   *    resets its I2C logic to "idle". */
  HAL_GPIO_WritePin(SCL_PORT, SCL_PIN, GPIO_PIN_RESET);
  delay_5us();
  HAL_GPIO_WritePin(SDA_PORT, SDA_PIN, GPIO_PIN_RESET);
  delay_5us();
  HAL_GPIO_WritePin(SCL_PORT, SCL_PIN, GPIO_PIN_SET);
  delay_5us();
  HAL_GPIO_WritePin(SDA_PORT, SDA_PIN, GPIO_PIN_SET);
  delay_5us();

  /* 5) Give the pins back to I2C1 and restart it. The whole recovery takes
   *    about 0.4 ms (up to 9 slow clock pulses plus the re-init). */
  (void)HAL_I2C_Init(s_hi2c);
  (void)HAL_I2CEx_ConfigAnalogFilter(s_hi2c, I2C_ANALOGFILTER_ENABLE);
  (void)HAL_I2CEx_ConfigDigitalFilter(s_hi2c, 0);

  if (bus_is_free())
  {
    return 1;
  }
  s_cnt_recover_fail++;
  return 0;
}

const char *i2c_bus_status_name(i2c_status_t st)
{
  switch (st)
  {
    case I2C_OK:        return "OK";
    case I2C_NACK:      return "NACK";
    case I2C_TIMEOUT:   return "TIMEOUT";
    case I2C_BUS_STUCK: return "BUS STUCK";
    default:            return "ERROR";
  }
}

/* ---------------------------------------------------------------------------
 * Console commands
 * ------------------------------------------------------------------------- */

/* "scan": try every normal 7-bit address (0x08-0x77) and list who answers,
 * with the port it belongs to. About 112 x 0.1 ms = 12 ms. */
static void cmd_scan(int argc, char *argv[])
{
  static const uint8_t addr[HUB_NUM_PORTS] = HUB_INA220_ADDRS;
  static const char   *name[HUB_NUM_PORTS] = HUB_PORT_NAMES;
  uint32_t found = 0;

  (void)argc;
  (void)argv;

  for (uint8_t a = 0x08u; a <= 0x77u; a++)
  {
    i2c_status_t st = i2c_bus_probe(a);
    /* Stop on any bus problem: if every probe timed out, finishing the
     * scan would block the main loop for about 112 x 10 ms = 1.1 s. */
    if ((st == I2C_BUS_STUCK) || (st == I2C_TIMEOUT) || (st == I2C_ERR))
    {
      printf("%s at 0x%02X, scan stopped (see 'i2c')\n", i2c_bus_status_name(st), a);
      return;
    }
    if (st != I2C_OK)
    {
      continue;
    }
    found++;
    const char *label = "unexpected";
    for (uint32_t i = 0; i < HUB_NUM_PORTS; i++)
    {
      if (addr[i] == a)
      {
        label = name[i];
      }
    }
    printf("  0x%02X  %s\n", a, label);
  }
  printf("%lu device(s) found\n", (unsigned long)found);
}

/* "i2c": counters and pin levels. "i2c reset": run a recovery now. */
static void cmd_i2c(int argc, char *argv[])
{
  if ((argc >= 2) && (strcmp(argv[1], "reset") == 0))
  {
    printf("recovery %s\n", i2c_bus_recover() ? "OK, bus free" : "FAILED, bus still stuck");
  }
  else if (argc >= 2)
  {
    printf("usage: i2c [reset]\n");
    return;
  }

  printf("I2C ok %lu, nack %lu, timeout %lu, stuck %lu, error %lu\n",
         (unsigned long)s_cnt_ok, (unsigned long)s_cnt_nack,
         (unsigned long)s_cnt_timeout, (unsigned long)s_cnt_stuck,
         (unsigned long)s_cnt_err);
  printf("recoveries %lu (failed %lu), longest call %lu ms (0 = under 1 ms)\n",
         (unsigned long)s_cnt_recover, (unsigned long)s_cnt_recover_fail,
         (unsigned long)s_max_ms);
  printf("SCL %s, SDA %s\n",
         (HAL_GPIO_ReadPin(SCL_PORT, SCL_PIN) == GPIO_PIN_SET) ? "high" : "LOW",
         (HAL_GPIO_ReadPin(SDA_PORT, SDA_PIN) == GPIO_PIN_SET) ? "high" : "LOW");
}
