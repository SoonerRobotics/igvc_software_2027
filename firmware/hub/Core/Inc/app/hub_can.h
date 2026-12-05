/**
 * hub_can.h - The Hub on the robot CAN bus (FDCAN1, classic CAN, 125 kbps).
 *
 * What it does (D-028, D-029):
 *  - SENDS the port table: 0x301..0x304 (2 ports per frame, every 100 ms)
 *    and the Hub status frame 0x300 (every 1 s). Byte layouts in hub_can.c.
 *  - LISTENS (read-only) to 0x000 E-Stop, 0x001 mobility stop, 0x009
 *    mobility start, and prints them on the console. It never acts on them:
 *    the E-Stop is hardware-only and the firmware is never in its path.
 *  - Watches bus health (error counters, error passive, bus-off) and
 *    rejoins the bus by itself after a bus-off.
 *  - Crystal safety (D-025): if the 8 MHz crystal stops while running, the
 *    Clock Security System (CSS) raises an NMI; the callback here drives
 *    PB1 (CAN TX) HIGH = recessive = bus idle, so a frozen controller can
 *    never jam the shared bus. CAN then stays off until reset.
 *  - If the crystal failed at boot, every function here is a safe no-op.
 *
 * Console command: "can" (status), "can loop", "can sniff on|off",
 * "can send <id> <hex>", "can tx on|off", "can csstest".
 * Main loop only, except the HAL callbacks inside hub_can.c.
 */
#ifndef HUB_CAN_H
#define HUB_CAN_H

#include <stdint.h>
#include "main.h"   /* HAL and FDCAN_HandleTypeDef */

/* Overall CAN state, for "can" and later hub_app. */
typedef enum
{
  CAN_OFF_NO_CRYSTAL = 0,  /* crystal failed at boot: CAN never started */
  CAN_OFF_INIT_FAILED,     /* crystal OK but FDCAN setup/start failed */
  CAN_RUNNING,             /* on the bus, error active (normal) */
  CAN_ERROR_PASSIVE,       /* many errors (e.g. no other node ACKs): still trying */
  CAN_BUS_OFF,             /* too many errors: stopped, rejoins after HUB_CAN_BUSOFF_RETRY_MS */
  CAN_CRYSTAL_LOST         /* crystal stopped while running: CAN off until reset */
} hub_can_state_t;

/* Call once, after the crystal check and MX_FDCAN1_Init() (pass &hfdcan1).
 * Crystal OK: set the receive filters, start FDCAN, turn on the CSS.
 * Crystal not OK: hold PB1 recessive and stay off.
 * Registers the "can" console command either way. */
void hub_can_init(FDCAN_HandleTypeDef *hfdcan);

/* Call every main-loop pass. Never waits: prints received frames and state
 * changes, handles bus-off recovery, and sends the periodic Hub frames. */
void hub_can_poll(void);

/* Queue one standard (11-bit ID) data frame if the TX FIFO has room.
 * Returns 0 if queued, -1 if CAN is off, the FIFO is full, len > 8, or the
 * ID is refused (0x000, 0x001, 0x009 are never sent). Never waits. */
int hub_can_send(uint16_t id, const uint8_t *data, uint8_t len);

/* Make PB1 (CAN TX -> MAX3051 TXD) a plain output driven HIGH = recessive.
 * Direct register writes, so it is safe in the NMI and in the main loop.
 * Needs the GPIOB clock on (MX_GPIO_Init). */
void hub_can_hold_tx_recessive(void);

/* Current state (see hub_can_state_t). */
hub_can_state_t hub_can_state(void);

/* Short text for a state, e.g. "running (error active)" (for printing). */
const char *hub_can_state_name(hub_can_state_t st);

#endif /* HUB_CAN_H */
