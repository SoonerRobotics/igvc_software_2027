/**
 * i2c_bus.h - Safe access to the shared I2C1 bus (PB8 = SCL, PB9 = SDA).
 *
 * Every function here returns within a bounded time, even if a chip is
 * missing or the bus is stuck (D-007, D-026):
 *  - before each transfer it checks that the bus is free itself, because the
 *    ST HAL would otherwise wait up to 25 ms (a fixed value inside the HAL,
 *    not our HUB_I2C_TIMEOUT_MS) for a busy bus;
 *  - if SDA is held LOW it frees the bus (9 clock pulses + STOP), at most once
 *    per HUB_I2C_RECOVER_MIN_MS.
 * Uses the blocking HAL calls (no interrupts). One 16-bit register read at
 * 100 kHz takes about 0.5 ms. Main loop only: never call from an interrupt.
 *
 * Console commands: "scan" (list every address that answers) and
 * "i2c" (counters, pin levels; "i2c reset" forces a bus recovery).
 */
#ifndef I2C_BUS_H
#define I2C_BUS_H

#include <stdint.h>
#include "main.h"   /* HAL and I2C_HandleTypeDef */

/* Result of one transfer. */
typedef enum
{
  I2C_OK = 0,      /* done */
  I2C_NACK,        /* nobody answered at that address (chip missing/unpowered) */
  I2C_TIMEOUT,     /* transfer started but did not finish in time */
  I2C_BUS_STUCK,   /* SCL or SDA held LOW, recovery did not help (yet) */
  I2C_ERR          /* any other HAL error (arbitration lost, bus error, ...) */
} i2c_status_t;

/* Remember the bus handle (pass &hi2c1, already set up by MX_I2C1_Init),
 * register the console commands, and free the bus if SDA is LOW at boot
 * (a reset in the middle of a read can leave a chip holding SDA). */
void i2c_bus_init(I2C_HandleTypeDef *hi2c);

/* Read a 16-bit register (chip sends the high byte first).
 * addr7 = 7-bit address as in the datasheet (0x40), not shifted. */
i2c_status_t i2c_bus_read16(uint8_t addr7, uint8_t reg, uint16_t *value);

/* Write a 16-bit register (high byte first). */
i2c_status_t i2c_bus_write16(uint8_t addr7, uint8_t reg, uint16_t value);

/* Ask "is anyone at this address?" (1 try). I2C_OK = it answered. */
i2c_status_t i2c_bus_probe(uint8_t addr7);

/* Free a stuck bus now (ignores the once-per-second limit).
 * Returns 1 if the bus is free afterwards, 0 if not. Takes about 0.4 ms. */
int i2c_bus_recover(void);

/* Short text for a result, for printing ("OK", "NACK", ...). */
const char *i2c_bus_status_name(i2c_status_t st);

#endif /* I2C_BUS_H */
