/**
 * hub_config.h - Fixed settings for the SCR Hub firmware (constants only).
 *
 * Everything that describes THIS board (ports, chip addresses, shunt value,
 * timing) lives here, so the driver files never contain "magic numbers".
 * Decisions: D-019 (file structure), D-022 (this module).
 */
#ifndef HUB_CONFIG_H
#define HUB_CONFIG_H

#include <stdint.h>   /* uint8_t, used by the build-time checks below */

/* ---- Firmware version (printed at boot and by the "status" command) ----
 * Set the three numbers; the text "0.3.0" is built from them, so the console
 * and the CAN status frame (major + minor, D-029) can never disagree. */
#define HUB_FW_MAJOR          0
#define HUB_FW_MINOR          3
#define HUB_FW_PATCH          0
#define HUB_STR_(x)           #x
#define HUB_STR(x)            HUB_STR_(x)   /* turns a number into text */
#define HUB_FW_VERSION        HUB_STR(HUB_FW_MAJOR) "." HUB_STR(HUB_FW_MINOR) "." HUB_STR(HUB_FW_PATCH)

/* ---- Power ports ---------------------------------------------------------
 * 7 switched 12 V output ports, J4..J10. Index 0..6 is used everywhere:
 * index i in HUB_PORT_NAMES and index i in HUB_INA220_ADDRS are the same port.
 * Use them to fill arrays in a .c file, for example:
 *     static const uint8_t addr[HUB_NUM_PORTS] = HUB_INA220_ADDRS;
 */
#define HUB_NUM_PORTS         7

/* Port name = connector + the board plugged into it, so console output shows
 * both ("J4 FanCtrl"). Commands still take just the connector: "ina J4".
 * TENTATIVE board mapping (D-027): recheck when each board's current draw and
 * the F1-F7 fuse ratings are confirmed. J4 has the only 5 A fuse (F1), so it
 * feeds the Fan Controller (fan start-up surge). J9 NUC is a CAN link only
 * (not powered through the Hub), so it should read about 0 mA.
 * Keep each name at most 11 characters: the "ports" table is sized for that
 * so it fits the 512-byte console TX buffer. */
#define HUB_PORT_NAMES        { "J4 FanCtrl", "J5 MotorMgr", "J6 Lights", "J7 Sensor", \
                                "J8 EStopRx", "J9 NUC", "J10 spare" }

/* INA220 I2C addresses, 7-bit form (as in the datasheet).
 * Read from Current Sensor.SchDoc address straps (A1, A0) on 2026-11-19:
 *   J4  U6  GND,GND -> 0x40     J8  U10 SDA,SDA -> 0x4A
 *   J5  U7  GND,SDA -> 0x42     J9  U11 SDA,SCL -> 0x4B
 *   J6  U8  GND,SCL -> 0x43     J10 U12 SCL,GND -> 0x4C
 *   J7  U9  SDA,GND -> 0x48
 * Note: ST HAL I2C functions want the address shifted left by 1 (addr << 1). */
#define HUB_INA220_ADDRS      { 0x40, 0x42, 0x43, 0x48, 0x4A, 0x4B, 0x4C }

/* Which ports are in use: bit 0 = J4 ... bit 6 = J10.
 * 0x3F = J4..J9 in use, J10 spare (D-027). 0x7F would be all 7.
 * A disabled port is skipped (never read) and reported UNUSED, not FAULT.
 * The lists above always keep 7 entries; do NOT shrink HUB_NUM_PORTS,
 * or the index -> J4..J10 mapping would shift (D-023). */
#define HUB_PORT_ENABLED_MASK 0x3Fu

/* Build-time checks (D-023): the build stops with a clear message if a list
 * does not have exactly HUB_NUM_PORTS entries, or the mask names a port that
 * does not exist. They cost no flash or RAM. */
_Static_assert(sizeof((const uint8_t[])HUB_INA220_ADDRS) == HUB_NUM_PORTS,
               "HUB_INA220_ADDRS must have HUB_NUM_PORTS entries");
_Static_assert(sizeof((const char *[])HUB_PORT_NAMES) / sizeof(const char *) == HUB_NUM_PORTS,
               "HUB_PORT_NAMES must have HUB_NUM_PORTS entries");
_Static_assert((HUB_PORT_ENABLED_MASK >> HUB_NUM_PORTS) == 0u,
               "HUB_PORT_ENABLED_MASK has a bit above the last port");

/* Current-sense resistor on every port (R15..R21, 20 milliohm, high side). */
#define HUB_SHUNT_MILLIOHM    20

/* ---- Timing ---- */
/* Read all INA220s once every 100 ms (one sweep). About 1 ms per chip
 * (2 registers x 0.5 ms) at 100 kHz, so 7 chips keep the I2C bus busy
 * about 7% of the time (D-022, D-026). */
#define HUB_SWEEP_PERIOD_MS   100

/* Longest wait for any single I2C transfer before giving up (D-007). */
#define HUB_I2C_TIMEOUT_MS    10

/* INA220 port sensing (D-026). */
/* How often a chip that has never answered (NOT FOUND) is tried again. */
#define HUB_INA_RETRY_MS        1000
/* Failed reads in a row before a working port is marked FAULT. */
#define HUB_INA_FAULT_AFTER     3
/* Stuck-bus recovery runs at most once per this many ms (D-026). */
#define HUB_I2C_RECOVER_MIN_MS  1000

/* ---- Watchdog (IWDG, D-030) ----
 * The timeout itself is set in CubeMX (prescaler 32, reload 999 = 1000 ms on
 * the 32 kHz LSI clock). hub_app.c works it out from those values at boot and
 * prints a WARNING if it is below this, because a long console command
 * (e.g. "can loop", about 60 ms) must never trip the watchdog. */
#define HUB_WDG_MIN_MS          500

/* ---- Test switches (must be 0 in normal firmware) ---- */
/* 1 = pretend the 8 MHz crystal did not start, to test the
 * "crystal FAIL - CAN disabled" path on a board whose crystal works (D-023). */
#define HUB_TEST_FORCE_HSE_FAIL  0

/* ---- CAN IDs ------------------------------------------------------------
 * PROVISIONAL (D-028): Sao chose these until the team gives its message
 * list. Confirm with the team before hub_can.c ships; if they change, only
 * these lines change.
 * IDs already used in the 2026 code (never reuse them). From estop_relay.ino,
 * safety_lights and the NUC code igvc_csharp CanId.cs:
 *   0x000 E-Stop, 0x001 mobility stop, 0x009 mobility start,
 *   0x00A motor command, 0x00E motor odometry, 0x014 Safety Lights mode,
 *   0x015 "HubTelemetry" (reserved in the NUC code, no layout, never sent),
 *   0x3F1 / 0x3F3 / 0x3FA current-sensor product (current / voltage / command).
 * A lower ID wins the bus, so the Hub's non-urgent data uses high IDs.
 * Never use 0 as a placeholder: 0x000 is the E-Stop message ID. */
#define HUB_CAN_ID_STATUS       0x300u  /* Hub status: port states, flags, FW version, uptime (every 1 s) */
#define HUB_CAN_ID_PORTS_BASE   0x301u  /* port data, 2 ports per frame (every 100 ms):
                                         * 0x301 J4+J5, 0x302 J6+J7, 0x303 J8+J9, 0x304 J10 */
/* Test frames ("can send", "can loop") may only use the Hub's own block. */
#define HUB_CAN_ID_TEST_FIRST   0x300u
#define HUB_CAN_ID_TEST_LAST    0x30Fu
/* Build-time checks: the Hub's block stays clear of the known 2026 IDs
 * (above 0x015, below 0x3F1), every Hub ID is inside the block, and the
 * status ID is not one of the 4 port IDs. */
_Static_assert((HUB_CAN_ID_TEST_FIRST > 0x015u) && (HUB_CAN_ID_TEST_LAST < 0x3F1u) &&
               (HUB_CAN_ID_TEST_FIRST <= HUB_CAN_ID_TEST_LAST),
               "Hub CAN ID block must stay between 0x015 and 0x3F1 (known 2026 IDs)");
_Static_assert((HUB_CAN_ID_STATUS >= HUB_CAN_ID_TEST_FIRST) && (HUB_CAN_ID_STATUS <= HUB_CAN_ID_TEST_LAST),
               "HUB_CAN_ID_STATUS must be inside the Hub ID block");
_Static_assert((HUB_CAN_ID_PORTS_BASE >= HUB_CAN_ID_TEST_FIRST) &&
               (HUB_CAN_ID_PORTS_BASE + 3u <= HUB_CAN_ID_TEST_LAST),
               "port IDs (PORTS_BASE..PORTS_BASE+3) must be inside the Hub ID block");
_Static_assert((HUB_CAN_ID_STATUS < HUB_CAN_ID_PORTS_BASE) || (HUB_CAN_ID_STATUS > HUB_CAN_ID_PORTS_BASE + 3u),
               "HUB_CAN_ID_STATUS must not equal a port ID");

/* IDs the Hub LISTENS to (read-only: it prints them, it never acts on them).
 * From the 2026 code; TODO(team): confirm. The firmware is never in the
 * E-Stop path (the E-Stop is hardware-only), and hub_can_send() refuses
 * these three IDs, so the Hub can never send a stop/start message. */
#define HUB_CAN_ID_RX_ESTOP     0x000u  /* E-Stop event (sent by the E-Stop board) */
#define HUB_CAN_ID_RX_MOB_STOP  0x001u  /* mobility stop */
#define HUB_CAN_ID_RX_MOB_START 0x009u  /* mobility start */

/* ---- CAN behaviour (D-029) ---- */
#define HUB_CAN_PORT_PERIOD_MS    100   /* port frames 0x301.. */
#define HUB_CAN_STATUS_PERIOD_MS  1000  /* status frame 0x300 */
#define HUB_CAN_BUSOFF_RETRY_MS   1000  /* wait after bus-off before rejoining */
#define HUB_CAN_TX_STUCK_MS       500   /* TX FIFO full this long -> drop the old frames */
#define HUB_CAN_RX_RING           16    /* received frames buffered (power of 2) */
#define HUB_CAN_PRINT_MAX_PER_S   20    /* most sniffed-frame lines printed per second */
/* Most E-Stop / mobility stop / mobility start lines printed per second
 * (D-030). Every frame is still COUNTED; only the printing is limited, so a
 * node flooding 0x001 cannot fill the UART and stall the main loop. */
#define HUB_CAN_EVENT_PRINT_MAX_PER_S  50

/* Port values sent when a port has no valid reading (UNUSED, NOT FOUND,
 * FAULT). Both are impossible real readings (INA220 max 32 V, +-16 A),
 * so the receiver can tell "no data" from "port off" (0 mV, 0 mA). */
#define HUB_CAN_NO_MV             0xFFFFu
#define HUB_CAN_NO_MA             0x7FFF

#endif /* HUB_CONFIG_H */
