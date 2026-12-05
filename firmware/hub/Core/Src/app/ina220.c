/**
 * ina220.c - The 7 INA220 port sensors. See ina220.h.
 *
 * Chip settings (config register 0x00 = 0x3F77, D-026):
 *  - bus range 32 V (battery range not known yet; 16 V would clip 16.8 V),
 *  - PGA /8 = shunt range +-320 mV = +-16 A on 20 mOhm. Covers the 5 A J4 fuse
 *    with room for short overloads. It is also the chip's power-on default, so
 *    a chip that resets by itself still reads the right numbers.
 *  - 64-sample averaging for shunt AND bus: 34.05 ms each, 68.1 ms per full
 *    cycle, which is shorter than the 100 ms sweep, so every sweep sees a new
 *    averaged value,
 *  - continuous shunt + bus conversions (the chip measures on its own).
 * The calibration register is not used (stays 0): current is worked out here
 * from the shunt voltage, so no "Current_LSB" has to be chosen.
 *
 * Units (integers only, no float):
 *  - current mA = shunt_raw x 10 uV / HUB_SHUNT_MILLIOHM   (uV / mOhm = mA)
 *    = shunt_raw / 2 for 20 mOhm; the half mA is cut off (rounds toward 0).
 *  - port voltage mV = (bus register >> 3) x 4 mV  (low 3 bits are flags).
 * Small negative currents at no load are the chip's offset (up to about
 * +-6 mA at PGA /8) and are shown as they are.
 */
#include "app/ina220.h"
#include "app/i2c_bus.h"
#include "app/hub_config.h"
#include "app/console.h"

#include <stdio.h>
#include <string.h>

/* ---- INA220 registers (datasheet SBOS459E, section 8.6) ---- */
#define INA220_REG_CONFIG   0x00u
#define INA220_REG_SHUNT    0x01u
#define INA220_REG_BUS      0x02u

/* Config register fields. */
#define CFG_BRNG_32V        (1u << 13)     /* bus range 32 V */
#define CFG_PGA_DIV8        (3u << 11)     /* PG1:PG0 = 11 -> +-320 mV */
#define CFG_BADC_64         (0xEu << 7)    /* bus ADC: 64-sample average */
#define CFG_SADC_64         (0xEu << 3)    /* shunt ADC: 64-sample average */
#define CFG_MODE_CONT       (7u << 0)      /* shunt and bus, continuous */
#define INA220_CONFIG       (CFG_BRNG_32V | CFG_PGA_DIV8 | CFG_BADC_64 | \
                             CFG_SADC_64 | CFG_MODE_CONT)

/* Shunt register value at the end of the +-320 mV range (32000 x 10 uV). */
#define SHUNT_FULL_SCALE    32000

/* INA220 address straps can only give 0x40..0x4F. */
#define INA220_ADDR_MIN     0x40u
#define INA220_ADDR_MAX     0x4Fu

/* ---- Build-time checks (cost nothing in flash or RAM) ---- */
_Static_assert(INA220_CONFIG == 0x3F77u, "INA220 config bits do not add up to 0x3F77 (D-026)");
_Static_assert(HUB_NUM_PORTS <= 8, "HUB_PORT_ENABLED_MASK is 8 bits: at most 8 ports");
_Static_assert(HUB_SHUNT_MILLIOHM > 0, "HUB_SHUNT_MILLIOHM must be above 0");
_Static_assert(HUB_SWEEP_PERIOD_MS >= 69,
               "sweep faster than one averaged INA220 cycle (68.1 ms) would re-read old data");

static const uint8_t s_addr[] = HUB_INA220_ADDRS;
static const char   *s_name[] = HUB_PORT_NAMES;
_Static_assert(sizeof(s_addr) == HUB_NUM_PORTS, "HUB_INA220_ADDRS must have HUB_NUM_PORTS entries");
_Static_assert(sizeof(s_name) / sizeof(s_name[0]) == HUB_NUM_PORTS,
               "HUB_PORT_NAMES must have HUB_NUM_PORTS entries");

/* ---------------------------------------------------------------------------
 * State (main loop only, never touched by an interrupt -> no volatile needed)
 * ------------------------------------------------------------------------- */
static ina_port_t s_port[HUB_NUM_PORTS];   /* the port table, index 0..6 = J4..J10 */

static uint8_t  s_next = HUB_NUM_PORTS;    /* next port in this sweep; 7 = sweep done */
static uint32_t s_sweep_start_ms;          /* when the current sweep started */
static uint8_t  s_check_idx;               /* port whose config is re-checked this sweep */
static uint32_t s_config_fixes;            /* times a chip's config was found wrong and rewritten */

static void cmd_ports(int argc, char *argv[]);
static void cmd_ina(int argc, char *argv[]);

static const console_cmd_t s_cmd_ports = { "ports", cmd_ports, "mV / mA / state of every port" };
static const console_cmd_t s_cmd_ina   = { "ina",   cmd_ina,   "ina <0-6|J4-J10>: read one chip now, raw registers" };

/* ---------------------------------------------------------------------------
 * Helpers
 * ------------------------------------------------------------------------- */
static int32_t shunt_to_ma(int16_t raw)
{
  return ((int32_t)raw * 10) / HUB_SHUNT_MILLIOHM;
}

static uint32_t bus_to_mv(uint16_t reg)
{
  return ((uint32_t)reg >> 3) * 4u;
}

static const char *state_name(uint8_t st)
{
  switch (st)
  {
    case INA_UNUSED:    return "UNUSED";
    case INA_NOT_FOUND: return "NOT FOUND";
    case INA_OK:        return "OK";
    default:            return "FAULT";
  }
}

/* TIMEOUT / BUS STUCK / ERROR are bus problems: stop this sweep so the loop
 * does not pay for them 7 times. NACK is one chip's problem: keep going. */
static int is_bus_problem(i2c_status_t st)
{
  return (st == I2C_TIMEOUT) || (st == I2C_BUS_STUCK) || (st == I2C_ERR);
}

/* One failed read of a port: count it, and mark a working port FAULT after
 * HUB_INA_FAULT_AFTER failures in a row. Counters stop at their maximum. */
static void note_failure(uint8_t i)
{
  ina_port_t *p = &s_port[i];
  if (p->errors < 0xFFFFu)
  {
    p->errors++;
  }
  if (p->fail_streak < 0xFFFFu)
  {
    p->fail_streak++;
  }
  if ((p->state == INA_OK) && (p->fail_streak >= HUB_INA_FAULT_AFTER))
  {
    p->state = INA_FAULT;
  }
}

/* Write our config to one chip and read it back.
 * Success -> port state OK. A read-back that does not match (not an INA220,
 * or a bad chip) is returned as I2C_NACK: a chip problem, not a bus problem. */
static i2c_status_t configure_chip(uint8_t i)
{
  ina_port_t *p = &s_port[i];
  uint16_t    val = 0;

  p->last_try_ms = HAL_GetTick();
  i2c_status_t st = i2c_bus_write16(s_addr[i], INA220_REG_CONFIG, (uint16_t)INA220_CONFIG);
  if (st == I2C_OK)
  {
    st = i2c_bus_read16(s_addr[i], INA220_REG_CONFIG, &val);
  }
  if ((st == I2C_OK) && (val != INA220_CONFIG))
  {
    st = I2C_NACK;
  }

  if (st == I2C_OK)
  {
    p->state = INA_OK;
    p->fail_streak = 0;
  }
  else if (p->state != INA_NOT_FOUND)
  {
    note_failure(i);
  }
  return st;
}

/* Read shunt + bus of one chip (about 1 ms) and update its table row. */
static i2c_status_t read_chip(uint8_t i)
{
  ina_port_t *p = &s_port[i];
  uint16_t    shunt = 0;
  uint16_t    bus = 0;

  i2c_status_t st = i2c_bus_read16(s_addr[i], INA220_REG_SHUNT, &shunt);
  if (st == I2C_OK)
  {
    st = i2c_bus_read16(s_addr[i], INA220_REG_BUS, &bus);
  }
  if (st != I2C_OK)
  {
    note_failure(i);
    return st;
  }

  /* A FAULT chip that answers again may have reset (lost its settings):
   * write the config again before trusting it. */
  if (p->state == INA_FAULT)
  {
    st = configure_chip(i);
    if (st != I2C_OK)
    {
      return st;
    }
  }

  p->shunt_raw   = (int16_t)shunt;     /* two's complement: same bits, signed */
  p->current_ma  = shunt_to_ma(p->shunt_raw);
  p->over_range  = (p->shunt_raw >= SHUNT_FULL_SCALE) || (p->shunt_raw <= -SHUNT_FULL_SCALE);
  p->bus_mv      = bus_to_mv(bus);
  p->last_ok_ms  = HAL_GetTick();
  p->fail_streak = 0;
  p->state       = INA_OK;
  return I2C_OK;
}

/* Read back one chip's config; if it changed (chip reset), write it again. */
static i2c_status_t check_config(uint8_t i)
{
  uint16_t val = 0;
  i2c_status_t st = i2c_bus_read16(s_addr[i], INA220_REG_CONFIG, &val);
  if ((st == I2C_OK) && (val != INA220_CONFIG))
  {
    s_config_fixes++;
    st = i2c_bus_write16(s_addr[i], INA220_REG_CONFIG, (uint16_t)INA220_CONFIG);
  }
  return st;
}

/* Set up a chip, and if that worked read it at once, so a port never shows
 * OK with empty values (0 mV, 0 mA, age = uptime). The data registers hold
 * the chip's last conversion (it measures on its own from power-on), so this
 * first read is a real value. Costs about 1 ms more than configure alone. */
static i2c_status_t configure_and_read(uint8_t i)
{
  i2c_status_t st = configure_chip(i);
  if (st == I2C_OK)
  {
    st = read_chip(i);
  }
  return st;
}

/* "3" or "J7"/"j7" -> port index; -1 if not a port.
 * Port names are "J7 Sensor": only the connector part before the space
 * is compared, so the board name can change without breaking commands. */
static int parse_port(const char *s)
{
  if ((s[0] >= '0') && (s[0] <= '9') && (s[1] == '\0'))
  {
    int idx = s[0] - '0';
    return (idx < HUB_NUM_PORTS) ? idx : -1;
  }
  if ((s[0] == 'j') || (s[0] == 'J'))
  {
    for (int i = 0; i < HUB_NUM_PORTS; i++)
    {
      const char *n = &s_name[i][1];          /* digits after the 'J' */
      size_t      k = 0;
      while ((n[k] != '\0') && (n[k] != ' '))
      {
        k++;
      }
      if ((strlen(&s[1]) == k) && (strncmp(&s[1], n, k) == 0))
      {
        return i;
      }
    }
  }
  return -1;
}

/* ---------------------------------------------------------------------------
 * Public functions
 * ------------------------------------------------------------------------- */
void ina220_init(void)
{
  uint32_t enabled = 0;
  uint32_t found = 0;

  (void)console_register(&s_cmd_ports);
  (void)console_register(&s_cmd_ina);

  /* Address list sanity check (a list typo would read the wrong port). */
  for (uint32_t i = 0; i < HUB_NUM_PORTS; i++)
  {
    if ((s_addr[i] < INA220_ADDR_MIN) || (s_addr[i] > INA220_ADDR_MAX))
    {
      printf("INA220 ERROR: %s address 0x%02X is not 0x40-0x4F\n", s_name[i], s_addr[i]);
    }
    for (uint32_t k = i + 1u; k < HUB_NUM_PORTS; k++)
    {
      if (s_addr[i] == s_addr[k])
      {
        printf("INA220 ERROR: %s and %s share address 0x%02X\n", s_name[i], s_name[k], s_addr[i]);
      }
    }
  }

  /* Set up every enabled chip. */
  for (uint8_t i = 0; i < HUB_NUM_PORTS; i++)
  {
    memset(&s_port[i], 0, sizeof(s_port[i]));
    if (((HUB_PORT_ENABLED_MASK >> i) & 1u) == 0u)
    {
      s_port[i].state = INA_UNUSED;
      continue;
    }
    enabled++;
    s_port[i].state = INA_NOT_FOUND;
    if (configure_and_read(i) == I2C_OK)
    {
      found++;
    }
  }

  printf("INA220: %lu of %lu found", (unsigned long)found, (unsigned long)enabled);
  if (found < enabled)
  {
    const char *sep = " (missing: ";       /* names contain spaces: use commas */
    for (uint32_t i = 0; i < HUB_NUM_PORTS; i++)
    {
      if (s_port[i].state == INA_NOT_FOUND)
      {
        printf("%s%s", sep, s_name[i]);
        sep = ", ";
      }
    }
    printf(")");
  }
  printf("\n");

  /* First sweep one period from now: by then each chip has finished its
   * first 68 ms averaged conversion with the new settings. */
  s_sweep_start_ms = HAL_GetTick();
  s_next = HUB_NUM_PORTS;
}

void ina220_poll(void)
{
  uint32_t now = HAL_GetTick();

  /* Between sweeps: start a new one when the period is up. */
  if (s_next >= HUB_NUM_PORTS)
  {
    if ((now - s_sweep_start_ms) < HUB_SWEEP_PERIOD_MS)
    {
      return;
    }
    s_sweep_start_ms = now;
    s_next = 0;
    s_check_idx = (uint8_t)((s_check_idx + 1u) % HUB_NUM_PORTS);
  }

  /* Skip ports with nothing to do; do ONE chip's I2C work, then return. */
  while (s_next < HUB_NUM_PORTS)
  {
    uint8_t      i = s_next++;
    ina_port_t  *p = &s_port[i];
    i2c_status_t st;

    if (p->state == INA_UNUSED)
    {
      continue;
    }
    if (p->state == INA_NOT_FOUND)
    {
      if ((now - p->last_try_ms) < HUB_INA_RETRY_MS)
      {
        continue;                          /* not time to try again yet */
      }
      st = configure_and_read(i);          /* about 2 ms this pass */
    }
    else
    {
      st = read_chip(i);
      if ((st == I2C_OK) && (i == s_check_idx))
      {
        st = check_config(i);              /* one chip per sweep, taking turns */
      }
    }

    if (is_bus_problem(st))
    {
      /* Bus trouble: end this sweep now. The ports not read this time count
       * a failed read too, so after HUB_INA_FAULT_AFTER broken sweeps they
       * show FAULT instead of OK with old values. */
      for (uint8_t k = (uint8_t)(i + 1u); k < HUB_NUM_PORTS; k++)
      {
        if ((s_port[k].state == INA_OK) || (s_port[k].state == INA_FAULT))
        {
          note_failure(k);
        }
      }
      s_next = HUB_NUM_PORTS;
    }
    return;
  }
}

int ina220_read_port(uint8_t idx)
{
  if ((idx >= HUB_NUM_PORTS) || (s_port[idx].state == INA_UNUSED))
  {
    return -1;
  }
  if (s_port[idx].state == INA_NOT_FOUND)
  {
    if (configure_chip(idx) != I2C_OK)
    {
      return -1;
    }
  }
  return (read_chip(idx) == I2C_OK) ? 0 : -1;
}

const ina_port_t *ina220_get_port(uint8_t idx)
{
  return (idx < HUB_NUM_PORTS) ? &s_port[idx] : NULL;
}

/* ---------------------------------------------------------------------------
 * Console commands
 * ------------------------------------------------------------------------- */

/* "ports": one line per port. Each row is at most about 57 characters, so
 * header + 7 rows is about 460 characters, under the 512-byte console TX
 * buffer (about 490 even with "OVR" on every row). Names up to 11 characters. */
static void cmd_ports(int argc, char *argv[])
{
  uint32_t now = HAL_GetTick();

  (void)argc;
  (void)argv;

  printf("%-11s %-3s %-9s %5s %6s %6s %6s %3s\n",
         "port", "adr", "state", "mV", "mA", "mW", "age_ms", "err");
  for (uint32_t i = 0; i < HUB_NUM_PORTS; i++)
  {
    const ina_port_t *p = &s_port[i];
    /* %-11.11s: pad to 11 characters and cut a longer name at 11,
     * so the columns stay aligned and the table fits the TX buffer. */
    printf("%-11.11s %02Xh %-9s", s_name[i], s_addr[i], state_name(p->state));
    if ((p->state == INA_OK) || (p->state == INA_FAULT))
    {
      /* FAULT shows the last good values. mW fits int32: 32764 x 16000. */
      int32_t mw = ((int32_t)p->bus_mv * p->current_ma) / 1000;
      printf(" %5lu %6ld %6ld %6lu %3u%s\n",
             (unsigned long)p->bus_mv, (long)p->current_ma, (long)mw,
             (unsigned long)(now - p->last_ok_ms), (unsigned)p->errors,
             p->over_range ? " OVR" : "");
    }
    else
    {
      printf(" %5s %6s %6s %6s %3u\n", "-", "-", "-", "-", (unsigned)p->errors);
    }
  }
  if (s_config_fixes != 0u)                /* only shown when it happened */
  {
    printf("config rewrites %lu\n", (unsigned long)s_config_fixes);
  }
}

/* "ina <port>": read one chip now, show the result and its raw registers. */
static void cmd_ina(int argc, char *argv[])
{
  int idx = (argc >= 2) ? parse_port(argv[1]) : -1;
  if (idx < 0)
  {
    printf("usage: ina <0-6|J4-J10>\n");
    return;
  }

  const ina_port_t *p = &s_port[idx];
  if (p->state == INA_UNUSED)
  {
    printf("%s is off in HUB_PORT_ENABLED_MASK\n", s_name[idx]);
    return;
  }

  int ok = (ina220_read_port((uint8_t)idx) == 0);
  printf("%s 0x%02X read %s, state %s\n", s_name[idx], s_addr[idx],
         ok ? "OK" : "FAILED", state_name(p->state));
  if (!ok)
  {
    return;
  }
  printf("  %lu mV, %ld mA%s\n", (unsigned long)p->bus_mv, (long)p->current_ma,
         p->over_range ? " (over range)" : "");

  /* Raw registers, in hex, exactly as the chip sent them. */
  static const uint8_t reg[3] = { INA220_REG_CONFIG, INA220_REG_SHUNT, INA220_REG_BUS };
  static const char   *rname[3] = { "config", "shunt", "bus" };
  for (uint32_t r = 0; r < 3u; r++)
  {
    uint16_t     val = 0;
    i2c_status_t st  = i2c_bus_read16(s_addr[idx], reg[r], &val);
    if (st == I2C_OK)
    {
      printf("  %-6s 0x%04X\n", rname[r], val);
    }
    else
    {
      printf("  %-6s %s\n", rname[r], i2c_bus_status_name(st));
    }
  }
  printf("  (config should be 0x%04X)\n", (unsigned)INA220_CONFIG);
}
