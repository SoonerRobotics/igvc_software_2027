# Hub firmware

Firmware for the Hub board. The Hub routes 12 V power and CAN to each board on the robot. It measures each port's voltage and current, and sends them on CAN.

- MCU: STM32C092KBT6 (48 MHz, HAL, no RTOS)
- Version: 0.3.0
- Status: builds with 0 warnings. Not yet tested on the Hub board.

**The firmware is not in the E-Stop path.** E-Stop is all hardware: the E-Stop Receiver drives the motor-power SSR directly. The Hub only listens to the stop/start frames and prints them.

## Build and flash

1. Open the folder in STM32CubeIDE (File > Import > Existing Projects into Workspace).
2. If `Drivers/` is missing, open `SCR_Hub_Firmware_CubeMX.ioc` and click Generate Code.
3. Project > Build, then Run to flash over ST-LINK (SWD).

When you regenerate in CubeMX, keep "Do Not Generate Function Call" ticked for `SystemClock_Config` and `MX_FDCAN1_Init`. The app calls both itself.

## Layout

All Hub code is in `Core/Src/app` and `Core/Inc/app`. Generated files are only changed inside `USER CODE` blocks. Code comments that cite D-0xx refer to decisions in the Hub design log.

| Module | Job |
|---|---|
| `hub_app` | Startup, main loop, reset-cause report, watchdog feed |
| `hub_clock` | 48 MHz clock, 8 MHz crystal check for CAN |
| `console` | USB serial commands (CH340C, 115200 8N1) |
| `i2c_bus` | I2C1 at 100 kHz, timeouts, stuck-bus recovery |
| `ina220` | 7 current/voltage monitors, one read per loop pass |
| `hub_can` | FDCAN1 at 125 kbps: sends telemetry, listens to stop/start |
| `hub_config.h` | Every pin-free setting: port names, CAN IDs, timing |

The watchdog (IWDG) resets the Hub if the loop stops for 1 s.

## Ports

| Port | Board (tentative) | INA220 address |
|---|---|---|
| J4 | Fan Controller (5 A port) | 0x40 |
| J5 | Motor Manager | 0x42 |
| J6 | Safety Lights | 0x43 |
| J7 | Sensor Board | 0x48 |
| J8 | E-Stop Receiver | 0x4A |
| J9 | NUC (CAN only, not powered) | 0x4B |
| J10 | Spare (not read) | 0x4C |

Shunts are 20 mOhm. The range is +/-16 A, with 0.5 mA and 4 mV steps.

## CAN

125 kbps, classic CAN, standard IDs. All values are little-endian.

**Sent (provisional IDs, not yet confirmed by the team):**

| ID | Rate | Data |
|---|---|---|
| 0x300 | 1 s | Status (see below) |
| 0x301 | 100 ms | J4, J5 |
| 0x302 | 100 ms | J6, J7 |
| 0x303 | 100 ms | J8, J9 |
| 0x304 | 100 ms | J10 (not sent while J10 is unused) |

Each port takes 4 bytes: uint16 mV, then int16 mA (positive = out to the board). A port with no valid reading sends 0xFFFF mV and 0x7FFF mA.

Status 0x300:

| Byte | Meaning |
|---|---|
| 0 | Port states J4-J7, 2 bits each (0 unused, 1 not found, 2 OK, 3 fault) |
| 1 | Port states J8-J10 |
| 2 | Over-range mask (bit i = port reads full scale) |
| 3 | Flags: bit0 crystal OK, bit1 bus-off since boot, bit2 RX frames lost, bit3 TX frames dropped |
| 4-5 | Firmware major, minor |
| 6-7 | Uptime in seconds (uint16) |

**Received (print only):** 0x000 E-Stop, 0x001 mobility stop, 0x009 mobility start. The Hub never sends these IDs.

## Console commands

Connect at 115200 baud and type `help`.

| Command | What it does |
|---|---|
| `status` | Uptime, version, reset cause, loop timing |
| `ports` | mV / mA / state of every port |
| `ina <J4-J10>` | Read one chip now, raw registers |
| `scan` | List I2C addresses that answer (bench only) |
| `i2c`, `i2c reset` | I2C counters; free a stuck bus |
| `can` | CAN status. Also: `can loop`, `can sniff on/off`, `can send <id> <hex>` (0x300-0x30F only), `can tx on/off`, `can csstest` |
| `wdtest`, `wdtest error` | Hang on purpose to prove the watchdog reset |
| `reset` | Software reset |
