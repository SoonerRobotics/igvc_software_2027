/**
 * ina220.h - The 7 INA220 port sensors: voltage and current of J4..J10.
 *
 * Each port has a 20 mOhm high-side shunt. The INA220 measures the voltage
 * across it (10 uV per count = 0.5 mA) and the port voltage (4 mV per count).
 * Readings are kept in a port table, index 0..6 = J4..J10 (hub_config.h).
 *
 * Schedule (D-026): a sweep starts every HUB_SWEEP_PERIOD_MS (100 ms) and
 * ina220_poll() reads ONE chip per main-loop pass (about 1 ms each), so the
 * loop is never blocked for a whole 7-chip sweep (about 7 ms).
 *
 * Console commands: "ports" (table of all ports) and "ina <port>" (read one
 * chip now and show its raw registers).
 * Main loop only: never call from an interrupt.
 */
#ifndef INA220_H
#define INA220_H

#include <stdint.h>

/* State of one port. */
typedef enum
{
  INA_UNUSED = 0,   /* switched off in HUB_PORT_ENABLED_MASK, never read */
  INA_NOT_FOUND,    /* never answered; tried again every HUB_INA_RETRY_MS */
  INA_OK,           /* last read worked */
  INA_FAULT         /* worked before, then HUB_INA_FAULT_AFTER reads in a row failed */
} ina_state_t;

/* One row of the port table. */
typedef struct
{
  uint8_t  state;        /* ina_state_t */
  uint8_t  over_range;   /* 1 = shunt reading at full scale (+-320 mV = +-16 A) */
  int16_t  shunt_raw;    /* raw shunt register (10 uV per count), for debugging */
  int32_t  current_ma;   /* + = current flowing out to the board */
  uint32_t bus_mv;       /* port voltage J*_VCC in mV */
  uint32_t last_ok_ms;   /* HAL_GetTick() at the last good read */
  uint32_t last_try_ms;  /* HAL_GetTick() at the last setup try (NOT_FOUND retry) */
  uint16_t fail_streak;  /* failed reads in a row */
  uint16_t errors;       /* failed reads in total */
} ina_port_t;

/* Set up every enabled chip (write the config, read it back), print
 * "INA220: n of m found", register the console commands.
 * Call once after i2c_bus_init(). Takes about 1 ms per chip. */
void ina220_init(void);

/* Call every main-loop pass. Does at most one chip's I2C work per call
 * (about 1 ms), then returns. Starts a new sweep every HUB_SWEEP_PERIOD_MS. */
void ina220_poll(void);

/* Read one port's chip now and update its table row.
 * Returns 0 if the read worked, -1 if not (or the port is UNUSED). */
int ina220_read_port(uint8_t idx);

/* Read-only view of one table row (for CAN later). NULL if idx >= 7. */
const ina_port_t *ina220_get_port(uint8_t idx);

#endif /* INA220_H */
