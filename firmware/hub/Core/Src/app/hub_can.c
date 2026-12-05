/**
 * hub_can.c - The Hub on the robot CAN bus. See hub_can.h for the overview.
 * Decisions: D-016 (bit timing), D-024/D-025 (PB1 recessive, CSS),
 * D-028 (IDs), D-029 (this module's design).
 *
 * CAN words used below:
 *  - dominant / recessive: the two bus levels. Dominant (0) wins; recessive
 *    (1) is the idle level. A node that drives dominant forever jams the bus.
 *  - ACK: every receiver confirms a good frame. With no other node on the
 *    bus nobody ACKs, so the sender counts errors.
 *  - TEC / REC: transmit / receive error counters inside the controller.
 *    0..127 = error active (normal), 128..255 = error passive (still
 *    works, but quieter), TEC > 255 = bus-off (the node stops sending).
 *  - FIFO: a small hardware queue. This chip has 3 TX and 3 RX slots.
 *
 * ---------------------------------------------------------------------------
 * FRAME LAYOUTS (D-029). All multi-byte values are LITTLE-ENDIAN (low byte
 * first), like the 2026 code (0x3F3 int32, NUC BitConverter.ToInt32).
 *
 * Port frames 0x301 J4+J5, 0x302 J6+J7, 0x303 J8+J9 (8 bytes), 0x304 J10 (4):
 *   byte 0-1  first port voltage, mV, uint16
 *   byte 2-3  first port current, mA, int16 (+ = flowing out to the board)
 *   byte 4-5  second port voltage, mV, uint16
 *   byte 6-7  second port current, mA, int16
 *   A port without a valid reading (UNUSED / NOT FOUND / FAULT) sends
 *   mV = 0xFFFF and mA = 0x7FFF ("no data"). A frame whose ports are all
 *   UNUSED is not sent (today: 0x304, J10 spare).
 *
 * Status frame 0x300 (8 bytes, every 1 s):
 *   byte 0    port states J4 (bits 1:0), J5 (3:2), J6 (5:4), J7 (7:6)
 *   byte 1    port states J8 (1:0), J9 (3:2), J10 (5:4); bits 7:6 = 0
 *             state codes: 0 unused, 1 not found, 2 OK, 3 fault
 *   byte 2    over-range mask: bit i = port i reads full scale (+-16 A)
 *   byte 3    flags: bit0 crystal OK (always 1 today; kept for a possible
 *             HSI fallback), bit1 bus-off since boot, bit2 received frames
 *             lost since boot, bit3 sent frames skipped/aborted since boot
 *   byte 4    firmware major     byte 5  firmware minor
 *   byte 6-7  uptime in seconds, uint16 (wraps after 18.2 h; a drop = reset)
 * ---------------------------------------------------------------------------
 */
#include "app/hub_can.h"
#include "app/hub_config.h"
#include "app/hub_clock.h"
#include "app/console.h"
#include "app/ina220.h"

#include <stdio.h>
#include <string.h>

/* ---------------------------------------------------------------------------
 * Constants
 * ------------------------------------------------------------------------- */
#define NUM_PORT_FRAMES   ((HUB_NUM_PORTS + 1) / 2)    /* 7 ports -> 4 frames */
#define PENDING_STATUS    (1u << NUM_PORT_FRAMES)      /* bit after the port frames */
#define RX_RING_MASK      ((uint32_t)HUB_CAN_RX_RING - 1u)
#define NUM_STD_FILTERS   2u                           /* must match CubeMX "Std Filters Nbr" */
#define LAST_FRAMES       4u                           /* frames kept for the "can" printout */
#define LOOP_WAIT_MS      10u                          /* loopback: wait per frame */
#define FDCAN_STOP_WAIT_MS 10u                         /* longest wait for FDCAN to stop */
#define ALL_TX_BUFFERS    (FDCAN_TX_BUFFER0 | FDCAN_TX_BUFFER1 | FDCAN_TX_BUFFER2)

_Static_assert((HUB_CAN_RX_RING & (HUB_CAN_RX_RING - 1)) == 0, "HUB_CAN_RX_RING must be a power of 2");
_Static_assert(NUM_PORT_FRAMES == 4, "port frames are 0x301..0x304");
_Static_assert((HUB_CAN_ID_RX_ESTOP == 0x000u) && (HUB_CAN_ID_RX_MOB_STOP == 0x001u) &&
               (HUB_CAN_ID_RX_MOB_START == 0x009u),
               "listened IDs changed: also update the never-send check in hub_can_send()");
/* The status frame sends ina_state_t values directly as 2-bit codes. */
_Static_assert((INA_UNUSED == 0) && (INA_NOT_FOUND == 1) && (INA_OK == 2) && (INA_FAULT == 3),
               "status frame state codes changed");

/* One received frame, as kept in the ring buffer (16 bytes). */
typedef struct
{
  uint32_t tick;      /* HAL_GetTick() when it arrived */
  uint16_t id;        /* 11-bit standard ID */
  uint8_t  dlc;       /* data length, 0..8 */
  uint8_t  data[8];
} can_frame_t;

/* ---------------------------------------------------------------------------
 * Data shared with interrupts (volatile, one writer each side)
 * ------------------------------------------------------------------------- */
/* RX ring: head written only by the FDCAN interrupt, tail only by the main
 * loop (same scheme as the console RX buffer). */
static volatile can_frame_t s_rx_ring[HUB_CAN_RX_RING];
static volatile uint32_t    s_rx_head;
static volatile uint32_t    s_rx_tail;
static volatile uint32_t    s_rx_count;        /* frames received */
static volatile uint32_t    s_rx_ring_full;    /* lost: our ring was full */
static volatile uint32_t    s_rx_fifo_lost;    /* lost: hardware FIFO overflowed */

/* Set by the CSS callback (NMI) when the crystal stops. */
static volatile uint8_t     s_crystal_lost;

/* ---------------------------------------------------------------------------
 * Main-loop state
 * ------------------------------------------------------------------------- */
static FDCAN_HandleTypeDef *s_hfdcan;          /* NULL until hub_can_init */
static uint8_t  s_started;                     /* 1 = FDCAN running */
static uint8_t  s_init_failed;                 /* 1 = crystal OK but setup failed */
static uint8_t  s_sniff;                       /* 1 = accept and print every frame */
static uint8_t  s_tx_enabled = 1u;             /* 0 = periodic Hub frames paused */
static uint8_t  s_lost_reported;               /* crystal-lost warning printed */

/* Bus health */
static uint8_t  s_bus_off;                     /* last seen bus-off state */
static uint8_t  s_err_passive;                 /* last seen error-passive state */
static uint32_t s_busoff_since;                /* when bus-off was seen / last retry */
static uint32_t s_busoff_count;
static uint32_t s_last_lec = FDCAN_PROTOCOL_ERROR_NONE;  /* last real error type */

/* Sending */
static uint32_t s_pending;                     /* bit k = port frame k, PENDING_STATUS */
static uint32_t s_next_port_ms;
static uint32_t s_next_status_ms;
static uint8_t  s_tx_full;                     /* TX FIFO was full at the last check */
static uint32_t s_tx_full_since;
static uint32_t s_tx_queued;                   /* frames handed to the controller */
static uint32_t s_tx_skipped;                  /* periodic frames replaced before they went out */
static uint32_t s_tx_aborts;                   /* times the stuck TX FIFO was emptied */

/* Receiving (main side) */
static can_frame_t s_last[LAST_FRAMES];        /* most recent frames */
static uint32_t    s_last_n;                   /* frames stored in s_last so far */
static uint32_t    s_known_count[3];           /* E-Stop, mob stop, mob start */
static uint32_t    s_known_tick[3];

/* Console print limit: at most `max` lines per 1 s window (D-029, D-030). */
typedef struct
{
  uint32_t window;          /* HAL_GetTick() at the start of this 1 s window */
  uint32_t n;               /* lines printed in this window */
  uint32_t window_skipped;  /* lines not printed in this window */
  uint32_t skipped;         /* lines not printed since boot (shown by "can") */
  uint32_t max;             /* lines allowed per window */
} print_limit_t;
static print_limit_t s_sniff_limit = { 0u, 0u, 0u, 0u, HUB_CAN_PRINT_MAX_PER_S };        /* sniffed frames */
static print_limit_t s_event_limit = { 0u, 0u, 0u, 0u, HUB_CAN_EVENT_PRINT_MAX_PER_S };  /* 0x000/0x001/0x009 */

static const uint16_t s_known_id[3]   = { HUB_CAN_ID_RX_ESTOP, HUB_CAN_ID_RX_MOB_STOP, HUB_CAN_ID_RX_MOB_START };
static const char    *s_known_name[3] = { "E-Stop", "mobility stop", "mobility start" };

static void cmd_can(int argc, char *argv[]);
static const console_cmd_t s_cmd_can =
  { "can", cmd_can, "CAN status; can loop|sniff on/off|send <id> <hex>|tx on/off|csstest" };

/* ---------------------------------------------------------------------------
 * Crystal safety (D-025) - may run inside the NMI
 * ------------------------------------------------------------------------- */
void hub_can_hold_tx_recessive(void)
{
  /* Level first (BSRR sets PB1 HIGH in one write), then switch the pin from
   * "FDCAN alternate function" to "output" (MODER bits 3:2 = 01), so the pin
   * never glitches LOW. Push-pull (OTYPER bit 1 = 0). This is a pin-mux
   * change: it works even when the FDCAN clock has stopped. */
  GPIOB->BSRR   = GPIO_PIN_1;
  GPIOB->OTYPER &= ~GPIO_PIN_1;
  GPIOB->MODER  = (GPIOB->MODER & ~(3u << (1u * 2u))) | (1u << (1u * 2u));
}

/* What happens when the crystal stops. Used by the NMI callback below and by
 * "can csstest" (main loop). Only register writes and flags: no printf, no
 * HAL_FDCAN_Stop (it waits on the stopped clock). */
static void crystal_lost_actions(void)
{
  hub_can_hold_tx_recessive();          /* release the bus at once */
  NVIC_DisableIRQ(FDCAN1_IT0_IRQn);     /* no more FDCAN interrupts */
  hub_clock_mark_hse_lost();            /* "status" now shows crystal FAIL */
  s_crystal_lost = 1u;                  /* main loop prints the warning */
}

/* Called by HAL_RCC_NMI_IRQHandler() (from NMI_Handler in stm32c0xx_it.c)
 * when the Clock Security System sees the crystal stop. The HAL has already
 * cleared the CSS flag; the hardware has already switched the crystal off.
 * The CPU keeps running on HSI48. */
void HAL_RCC_CSSCallback(void)
{
  crystal_lost_actions();
}

/* ---------------------------------------------------------------------------
 * Receive interrupt: copy only
 * ------------------------------------------------------------------------- */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
  if ((s_hfdcan == NULL) || (hfdcan != s_hfdcan))
  {
    return;
  }
  if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_MESSAGE_LOST) != 0u)
  {
    s_rx_fifo_lost++;                   /* the 3-slot hardware FIFO overflowed */
  }

  /* Empty the whole hardware FIFO into our ring. The data buffer is 64 bytes
   * on purpose: for a classic frame with DLC 9..15 (legal, means 8 bytes)
   * the HAL copies up to 64 bytes, which would overflow an 8-byte buffer. */
  FDCAN_RxHeaderTypeDef hdr;
  uint8_t data[64];
  while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0u)
  {
    if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &hdr, data) != HAL_OK)
    {
      break;
    }
    s_rx_count++;
    uint32_t head = s_rx_head;
    if ((head - s_rx_tail) >= HUB_CAN_RX_RING)
    {
      s_rx_ring_full++;                 /* main loop too slow: drop, count */
      continue;
    }
    volatile can_frame_t *f = &s_rx_ring[head & RX_RING_MASK];
    uint8_t n = (hdr.DataLength > 8u) ? 8u : (uint8_t)hdr.DataLength;
    f->tick = HAL_GetTick();
    f->id   = (uint16_t)(hdr.Identifier & 0x7FFu);
    f->dlc  = n;
    for (uint8_t i = 0; i < 8u; i++)
    {
      f->data[i] = (i < n) ? data[i] : 0u;
    }
    s_rx_head = head + 1u;              /* publish AFTER the frame is stored */
  }
}

/* Take one frame out of the ring (main loop). Returns 1 if there was one. */
static int rx_pop(can_frame_t *out)
{
  uint32_t tail = s_rx_tail;
  if (s_rx_head == tail)
  {
    return 0;
  }
  const volatile can_frame_t *f = &s_rx_ring[tail & RX_RING_MASK];
  out->tick = f->tick;
  out->id   = f->id;
  out->dlc  = f->dlc;
  for (uint8_t i = 0; i < 8u; i++)
  {
    out->data[i] = f->data[i];
  }
  s_rx_tail = tail + 1u;                /* free the slot AFTER reading it */
  return 1;
}

/* ---------------------------------------------------------------------------
 * Setup helpers
 * ------------------------------------------------------------------------- */

/* Receive filters + interrupts. FDCAN must be set up but not started
 * (the global filter can only change then).
 * accept_all = 1: also accept every other standard ID ("sniff", loopback). */
static int configure(int accept_all)
{
  FDCAN_FilterTypeDef f = {0};

  if (s_hfdcan->Init.StdFiltersNbr < NUM_STD_FILTERS)
  {
    printf("CAN: CubeMX FDCAN1 'Std Filters Nbr' must be >= %u\n", (unsigned)NUM_STD_FILTERS);
    return -1;
  }

  /* Each "dual" filter accepts exactly two IDs. */
  f.IdType       = FDCAN_STANDARD_ID;
  f.FilterType   = FDCAN_FILTER_DUAL;
  f.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  f.FilterIndex  = 0;
  f.FilterID1    = HUB_CAN_ID_RX_ESTOP;
  f.FilterID2    = HUB_CAN_ID_RX_MOB_STOP;
  if (HAL_FDCAN_ConfigFilter(s_hfdcan, &f) != HAL_OK)
  {
    return -1;
  }
  f.FilterIndex  = 1;
  f.FilterID1    = HUB_CAN_ID_RX_MOB_START;
  f.FilterID2    = HUB_CAN_ID_RX_MOB_START;
  if (HAL_FDCAN_ConfigFilter(s_hfdcan, &f) != HAL_OK)
  {
    return -1;
  }

  /* Everything not in the list: rejected (or accepted when sniffing).
   * Extended (29-bit) IDs and remote frames are always rejected. */
  if (HAL_FDCAN_ConfigGlobalFilter(s_hfdcan,
                                   accept_all ? FDCAN_ACCEPT_IN_RX_FIFO0 : FDCAN_REJECT,
                                   FDCAN_REJECT, FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK)
  {
    return -1;
  }

  /* Interrupt on every new frame, and when the hardware FIFO overflows. */
  if (HAL_FDCAN_ActivateNotification(s_hfdcan,
                                     FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_MESSAGE_LOST,
                                     0) != HAL_OK)
  {
    return -1;
  }
  return 0;
}

/* Stop FDCAN with a real time limit. HAL_FDCAN_Stop() waits for the INIT
 * bit with a loop COUNT of 10 (not 10 ms), which can be too short because
 * INIT has to cross into the slower 8 MHz CAN clock. So we request INIT
 * ourselves and wait up to FDCAN_STOP_WAIT_MS by the clock; HAL_FDCAN_Stop
 * then finds INIT already set and only updates its own state.
 * Returns 0 if stopped, -1 if not. */
static int fdcan_stop(void)
{
  SET_BIT(s_hfdcan->Instance->CCCR, FDCAN_CCCR_INIT);
  uint32_t start = HAL_GetTick();
  while ((s_hfdcan->Instance->CCCR & FDCAN_CCCR_INIT) == 0u)
  {
    if ((HAL_GetTick() - start) >= FDCAN_STOP_WAIT_MS)
    {
      return -1;
    }
  }
  return (HAL_FDCAN_Stop(s_hfdcan) == HAL_OK) ? 0 : -1;
}

/* Stop FDCAN, set it up again in `mode`, and start it. Used by "can loop" and
 * "can sniff". Each HAL step has its own short timeout. Returns 0 if OK; on
 * failure CAN is switched off (PB1 held recessive) until reset. */
static int restart(uint32_t mode, int accept_all)
{
  int ok = 0;

  HAL_NVIC_DisableIRQ(FDCAN1_IT0_IRQn);  /* no RX interrupt while reconfiguring */
  if (fdcan_stop() == 0)
  {
    s_hfdcan->Init.Mode = mode;
    if ((HAL_FDCAN_Init(s_hfdcan) == HAL_OK) && (configure(accept_all) == 0) &&
        (HAL_FDCAN_Start(s_hfdcan) == HAL_OK))
    {
      ok = 1;
    }
  }
  if (!ok)
  {
    s_started     = 0u;
    s_init_failed = 1u;
    hub_can_hold_tx_recessive();
    printf("CAN: restart FAILED - CAN off until reset\n");
    return -1;
  }
  s_tx_full = 0u;
  s_rx_tail = s_rx_head;                 /* forget frames from before */
  HAL_NVIC_EnableIRQ(FDCAN1_IT0_IRQn);
  return 0;
}

/* ---------------------------------------------------------------------------
 * Public: init and send
 * ------------------------------------------------------------------------- */
void hub_can_init(FDCAN_HandleTypeDef *hfdcan)
{
  s_hfdcan = hfdcan;
  (void)console_register(&s_cmd_can);

  if (!hub_clock_hse_ok())
  {
    /* No crystal: FDCAN was never set up. Hold the bus idle (main.c already
     * did this; repeating it keeps CAN safe even if main.c changes). */
    hub_can_hold_tx_recessive();
    printf("CAN: off (no crystal)\n");
    return;
  }

  if ((configure(0) != 0) || (HAL_FDCAN_Start(hfdcan) != HAL_OK))
  {
    s_init_failed = 1u;
    hub_can_hold_tx_recessive();
    printf("CAN: start FAILED - CAN off\n");
    return;
  }

  /* Clock Security System on the crystal (D-025): from now on a crystal stop
   * raises an NMI -> HAL_RCC_CSSCallback() above. Only a reset turns it off. */
  HAL_RCC_EnableCSS();

  s_started        = 1u;
  s_next_port_ms   = HAL_GetTick();
  s_next_status_ms = HAL_GetTick();
  printf("CAN: running, 125 kbps, sends 0x%03X-0x%03X, listens 0x%03X 0x%03X 0x%03X\n",
         (unsigned)HUB_CAN_ID_STATUS, (unsigned)(HUB_CAN_ID_PORTS_BASE + NUM_PORT_FRAMES - 1u),
         (unsigned)HUB_CAN_ID_RX_ESTOP, (unsigned)HUB_CAN_ID_RX_MOB_STOP,
         (unsigned)HUB_CAN_ID_RX_MOB_START);
}

int hub_can_send(uint16_t id, const uint8_t *data, uint8_t len)
{
  if (!s_started || s_crystal_lost || (len > 8u) || (id > 0x7FFu) ||
      ((data == NULL) && (len > 0u)))
  {
    return -1;
  }
  /* Hard rule: the Hub never sends E-Stop or mobility stop/start. Literal
   * numbers on purpose, so editing the hub_config.h macros cannot remove
   * this protection (the build checks below also pin the macros). */
  if ((id == 0x000u) || (id == 0x001u) || (id == 0x009u))
  {
    return -1;
  }
  if (HAL_FDCAN_GetTxFifoFreeLevel(s_hfdcan) == 0u)
  {
    return -1;                           /* full: never wait */
  }

  FDCAN_TxHeaderTypeDef hdr = {0};
  uint8_t buf[8] = {0};
  hdr.Identifier          = id;
  hdr.IdType              = FDCAN_STANDARD_ID;
  hdr.TxFrameType         = FDCAN_DATA_FRAME;
  hdr.DataLength          = len;         /* classic CAN: FDCAN_DLC_BYTES_n == n */
  hdr.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  hdr.BitRateSwitch       = FDCAN_BRS_OFF;
  hdr.FDFormat            = FDCAN_CLASSIC_CAN;
  hdr.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
  hdr.MessageMarker       = 0;
  if (len > 0u)
  {
    memcpy(buf, data, len);
  }
  if (HAL_FDCAN_AddMessageToTxFifoQ(s_hfdcan, &hdr, buf) != HAL_OK)
  {
    return -1;
  }
  s_tx_queued++;
  return 0;
}

hub_can_state_t hub_can_state(void)
{
  if (s_crystal_lost)
  {
    return CAN_CRYSTAL_LOST;
  }
  if (!s_started)
  {
    return s_init_failed ? CAN_OFF_INIT_FAILED : CAN_OFF_NO_CRYSTAL;
  }
  if (s_bus_off)
  {
    return CAN_BUS_OFF;
  }
  return s_err_passive ? CAN_ERROR_PASSIVE : CAN_RUNNING;
}

/* ---------------------------------------------------------------------------
 * Building the Hub frames
 * ------------------------------------------------------------------------- */
static void put_u16_le(uint8_t *p, uint16_t v)
{
  p[0] = (uint8_t)(v & 0xFFu);
  p[1] = (uint8_t)(v >> 8);
}

/* One port as 4 bytes: mV (uint16) + mA (int16), or the "no data" values. */
static void encode_port(uint8_t idx, uint8_t *p)
{
  const ina_port_t *port = ina220_get_port(idx);
  uint16_t mv = HUB_CAN_NO_MV;
  int16_t  ma = HUB_CAN_NO_MA;

  if ((port != NULL) && (port->state == INA_OK))
  {
    /* Clamp so a real reading can never equal the "no data" values. */
    mv = (port->bus_mv > 65534u) ? 65534u : (uint16_t)port->bus_mv;
    if (port->current_ma > 32766)
    {
      ma = 32766;
    }
    else if (port->current_ma < -32767)
    {
      ma = -32767;
    }
    else
    {
      ma = (int16_t)port->current_ma;
    }
  }
  put_u16_le(&p[0], mv);
  put_u16_le(&p[2], (uint16_t)ma);       /* two's complement bytes */
}

/* Does port frame k carry at least one port that is in use? */
static int port_frame_used(uint8_t k)
{
  for (uint8_t i = (uint8_t)(2u * k); (i < 2u * k + 2u) && (i < HUB_NUM_PORTS); i++)
  {
    const ina_port_t *port = ina220_get_port(i);
    if ((port != NULL) && (port->state != INA_UNUSED))
    {
      return 1;
    }
  }
  return 0;
}

/* Port frame k (0..3): returns the data length (8, or 4 for J10 alone). */
static uint8_t build_port_frame(uint8_t k, uint8_t *d)
{
  uint8_t first = (uint8_t)(2u * k);
  encode_port(first, &d[0]);
  if ((first + 1u) < HUB_NUM_PORTS)
  {
    encode_port((uint8_t)(first + 1u), &d[4]);
    return 8u;
  }
  return 4u;
}

static void build_status_frame(uint8_t *d)
{
  memset(d, 0, 8);
  for (uint8_t i = 0; i < HUB_NUM_PORTS; i++)
  {
    const ina_port_t *port = ina220_get_port(i);
    if (port == NULL)
    {
      continue;
    }
    uint8_t code = (uint8_t)(port->state & 3u);
    d[i / 4u] |= (uint8_t)(code << ((i % 4u) * 2u));    /* 2 bits per port */
    if (port->over_range)
    {
      d[2] |= (uint8_t)(1u << i);
    }
  }
  if (hub_clock_hse_ok())                         d[3] |= 0x01u;
  if (s_busoff_count > 0u)                        d[3] |= 0x02u;
  if ((s_rx_ring_full + s_rx_fifo_lost) > 0u)     d[3] |= 0x04u;
  if ((s_tx_skipped + s_tx_aborts) > 0u)          d[3] |= 0x08u;
  d[4] = HUB_FW_MAJOR;
  d[5] = HUB_FW_MINOR;
  put_u16_le(&d[6], (uint16_t)(HAL_GetTick() / 1000u));
}

/* ---------------------------------------------------------------------------
 * Main-loop jobs
 * ------------------------------------------------------------------------- */

/* Mark frames as due, drop old stuck frames, and send what fits. Never waits. */
static void tx_schedule(void)
{
  uint32_t now = HAL_GetTick();

  if (!s_tx_enabled)
  {
    s_pending = 0u;
    return;
  }

  /* Every 100 ms: all used port frames become due. If one is still waiting
   * from last time, it is simply replaced by the newer data (counted). */
  if ((int32_t)(now - s_next_port_ms) >= 0)
  {
    s_next_port_ms += HUB_CAN_PORT_PERIOD_MS;
    if ((int32_t)(now - s_next_port_ms) >= 0)
    {
      s_next_port_ms = now + HUB_CAN_PORT_PERIOD_MS;  /* fell behind: restart */
    }
    for (uint8_t k = 0; k < NUM_PORT_FRAMES; k++)
    {
      if (port_frame_used(k))
      {
        if (s_pending & (1u << k))
        {
          s_tx_skipped++;
        }
        s_pending |= (1u << k);
      }
    }
  }
  if ((int32_t)(now - s_next_status_ms) >= 0)
  {
    s_next_status_ms += HUB_CAN_STATUS_PERIOD_MS;
    if ((int32_t)(now - s_next_status_ms) >= 0)
    {
      s_next_status_ms = now + HUB_CAN_STATUS_PERIOD_MS;
    }
    if (s_pending & PENDING_STATUS)
    {
      s_tx_skipped++;
    }
    s_pending |= PENDING_STATUS;
  }

  /* TX FIFO full for too long (no ACK, bus-off, jammed bus): cancel the old
   * frames so stale data never goes out late. New data follows. */
  uint32_t free_slots = HAL_FDCAN_GetTxFifoFreeLevel(s_hfdcan);
  if (free_slots == 0u)
  {
    if (!s_tx_full)
    {
      s_tx_full       = 1u;
      s_tx_full_since = now;
    }
    else if ((now - s_tx_full_since) >= HUB_CAN_TX_STUCK_MS)
    {
      (void)HAL_FDCAN_AbortTxRequest(s_hfdcan, ALL_TX_BUFFERS);
      s_tx_aborts++;
      s_tx_full = 0u;
    }
    return;
  }
  s_tx_full = 0u;

  /* Send due frames while there is a free slot: about 1 ms each on the bus,
   * so a burst of 4-5 frames trickles out over a few loop passes. */
  while ((s_pending != 0u) && (free_slots > 0u))
  {
    uint8_t  d[8];
    uint8_t  len;
    uint16_t id;
    uint32_t bit;

    if ((s_pending & 0x0Fu) != 0u)                 /* port frames first */
    {
      uint8_t k = 0;
      while ((s_pending & (1u << k)) == 0u)
      {
        k++;
      }
      bit = 1u << k;
      id  = (uint16_t)(HUB_CAN_ID_PORTS_BASE + k);
      len = build_port_frame(k, d);
    }
    else
    {
      bit = PENDING_STATUS;
      id  = HUB_CAN_ID_STATUS;
      len = 8u;
      build_status_frame(d);
    }
    if (hub_can_send(id, d, len) != 0)
    {
      break;                                       /* try again next pass */
    }
    s_pending &= ~bit;
    free_slots--;
  }
}

/* Short name of the last error type. */
static const char *lec_name(uint32_t lec)
{
  switch (lec)
  {
    case FDCAN_PROTOCOL_ERROR_NONE:  return "none";
    case FDCAN_PROTOCOL_ERROR_STUFF: return "stuff";
    case FDCAN_PROTOCOL_ERROR_FORM:  return "form";
    case FDCAN_PROTOCOL_ERROR_ACK:   return "ACK (no other node answered?)";
    case FDCAN_PROTOCOL_ERROR_BIT1:  return "bit1 (sent recessive, read dominant)";
    case FDCAN_PROTOCOL_ERROR_BIT0:  return "bit0 (sent dominant, read recessive)";
    case FDCAN_PROTOCOL_ERROR_CRC:   return "CRC";
    default:                         return "?";
  }
}

/* Read the error state, print changes, and rejoin after a bus-off. */
static void check_bus_health(void)
{
  FDCAN_ProtocolStatusTypeDef ps;
  uint32_t now = HAL_GetTick();

  if (HAL_FDCAN_GetProtocolStatus(s_hfdcan, &ps) != HAL_OK)
  {
    return;
  }
  /* Reading the status resets the error type to "no change", so remember
   * the last real one for the "can" printout. */
  if ((ps.LastErrorCode != FDCAN_PROTOCOL_ERROR_NONE) &&
      (ps.LastErrorCode != FDCAN_PROTOCOL_ERROR_NO_CHANGE))
  {
    s_last_lec = ps.LastErrorCode;
  }

  if (ps.BusOff)
  {
    if (!s_bus_off)
    {
      s_bus_off      = 1u;
      s_busoff_since = now;
      s_busoff_count++;
      printf("CAN: BUS-OFF (last error %s) - retry in %u ms\n",
             lec_name(s_last_lec), (unsigned)HUB_CAN_BUSOFF_RETRY_MS);
    }
    else if ((now - s_busoff_since) >= HUB_CAN_BUSOFF_RETRY_MS)
    {
      /* On bus-off the controller sets INIT by itself. Clearing INIT starts
       * the standard recovery: it waits for 128 x 11 recessive bits (about
       * 11 ms) and then rejoins. The HAL has no function for this. */
      CLEAR_BIT(s_hfdcan->Instance->CCCR, FDCAN_CCCR_INIT);
      s_busoff_since = now;              /* still off after 1 s? clear again */
    }
  }
  else if (s_bus_off)
  {
    s_bus_off = 0u;
    printf("CAN: back on the bus after bus-off\n");
  }

  if ((uint8_t)(ps.ErrorPassive != 0u) != s_err_passive)
  {
    s_err_passive = (uint8_t)(ps.ErrorPassive != 0u);
    if (s_err_passive)
    {
      printf("CAN: error passive (last error %s) - check other nodes / termination\n",
             lec_name(s_last_lec));
    }
    else
    {
      printf("CAN: error active again (normal)\n");
    }
  }
}

/* Start a new 1 s window if the old one is over. Returns how many lines were
 * NOT printed in the window that just ended (0 if the window is still open). */
static uint32_t limit_roll(print_limit_t *lim, uint32_t now)
{
  uint32_t ended_skipped = 0u;
  if ((now - lim->window) >= 1000u)
  {
    ended_skipped        = lim->window_skipped;
    lim->window          = now;
    lim->n               = 0u;
    lim->window_skipped  = 0u;
  }
  return ended_skipped;
}

/* Print at most lim->max lines per second, so a busy bus (or a node flooding
 * one ID) can never fill the console and stall the main loop.
 * Returns 1 = print this line, 0 = skip it (counted).
 * It never rolls the window itself: only rx_handle() does, once per pass,
 * so every skipped line lands in the window that the summary reports. */
static int print_allowed(print_limit_t *lim)
{
  if (lim->n >= lim->max)
  {
    lim->skipped++;
    lim->window_skipped++;
    return 0;
  }
  lim->n++;
  return 1;
}

static void print_frame(const char *prefix, const can_frame_t *f)
{
  printf("%s 0x%03X [%u]", prefix, (unsigned)f->id, (unsigned)f->dlc);
  for (uint8_t i = 0; i < f->dlc; i++)
  {
    printf(" %02X", (unsigned)f->data[i]);
  }
  printf("  t=%lu ms\n", (unsigned long)f->tick);
}

/* Handle everything in the ring: remember it, print known IDs (and every
 * frame when sniffing). Report only: nothing here acts on a stop message. */
static void rx_handle(uint32_t now)
{
  can_frame_t f;

  /* The ONLY place the 1 s print windows start/roll (once per pass, with
   * one `now`), so the "not printed" summary always matches its window.
   * Once a window with skipped stop/start lines is over, say so, so a
   * flood is never silent (D-030). The totals in "can" stay exact. */
  (void)limit_roll(&s_sniff_limit, now);
  uint32_t ended = limit_roll(&s_event_limit, now);
  if (ended > 0u)
  {
    printf("CAN: %lu stop/start lines not printed in the last 1 s (see 'can')\n",
           (unsigned long)ended);
  }

  while (rx_pop(&f))
  {
    s_last[s_last_n % LAST_FRAMES] = f;
    s_last_n++;

    int known = -1;
    for (int i = 0; i < 3; i++)
    {
      if (f.id == s_known_id[i])
      {
        known = i;
      }
    }
    if (known >= 0)
    {
      s_known_count[known]++;
      s_known_tick[known] = f.tick;
      /* Stop/start events are normally rare: printed with their own, higher
       * limit (HUB_CAN_EVENT_PRINT_MAX_PER_S), separate from sniffing, so
       * sniffed traffic can never hide them and a flood cannot stall us. */
      if (print_allowed(&s_event_limit))
      {
        printf("CAN rx 0x%03X %s (len %u) at %lu ms\n", (unsigned)f.id,
               s_known_name[known], (unsigned)f.dlc, (unsigned long)f.tick);
      }
    }
    else if (s_sniff && print_allowed(&s_sniff_limit))
    {
      print_frame("CAN rx", &f);
    }
  }
}

void hub_can_poll(void)
{
  if (s_crystal_lost)
  {
    /* Hold PB1 again every pass: if the NMI landed in the middle of an
     * I2C-recovery pin change (read-modify-write of GPIOB), the main loop
     * could have put PB1 back to CAN mode. A few register writes; cheap. */
    hub_can_hold_tx_recessive();
    if (!s_lost_reported)
    {
      uint32_t t = 0;
      (void)hub_clock_hse_lost(&t);
      s_lost_reported = 1u;
      s_started       = 0u;
      printf("WARNING: crystal lost at %lu ms - CAN off, PB1 held recessive (D-025)\n",
             (unsigned long)t);
    }
    return;
  }
  if (!s_started)
  {
    return;                              /* no crystal / setup failed: no-op */
  }
  rx_handle(HAL_GetTick());
  check_bus_health();
  tx_schedule();
}

/* ---------------------------------------------------------------------------
 * Console command "can"
 * ------------------------------------------------------------------------- */
const char *hub_can_state_name(hub_can_state_t st)
{
  switch (st)
  {
    case CAN_OFF_NO_CRYSTAL:  return "OFF (no crystal)";
    case CAN_OFF_INIT_FAILED: return "OFF (setup failed)";
    case CAN_RUNNING:         return "running (error active)";
    case CAN_ERROR_PASSIVE:   return "ERROR PASSIVE";
    case CAN_BUS_OFF:         return "BUS-OFF";
    case CAN_CRYSTAL_LOST:    return "OFF (crystal lost)";
    default:                  return "?";
  }
}

/* Hex digit -> value, or -1. */
static int hex_val(char c)
{
  if ((c >= '0') && (c <= '9')) return c - '0';
  if ((c >= 'a') && (c <= 'f')) return c - 'a' + 10;
  if ((c >= 'A') && (c <= 'F')) return c - 'A' + 10;
  return -1;
}

/* Parse "305" or "0x305". Returns 0 if OK. */
static int parse_hex_u32(const char *s, uint32_t *out)
{
  uint32_t v = 0;
  if ((s[0] == '0') && ((s[1] == 'x') || (s[1] == 'X')))
  {
    s += 2;
  }
  if (*s == '\0')
  {
    return -1;
  }
  for (; *s != '\0'; s++)
  {
    int d = hex_val(*s);
    if ((d < 0) || (v > 0x0FFFFFFFu))
    {
      return -1;
    }
    v = (v << 4) | (uint32_t)d;
  }
  *out = v;
  return 0;
}

static void cmd_status_print(void)
{
  hub_can_state_t st = hub_can_state();
  printf("CAN: %s, Hub frames %s, sniff %s\n", hub_can_state_name(st),
         s_tx_enabled ? "on" : "PAUSED", s_sniff ? "on" : "off");
  if (s_started && !s_crystal_lost)
  {
    FDCAN_ErrorCountersTypeDef ec;
    if (HAL_FDCAN_GetErrorCounters(s_hfdcan, &ec) == HAL_OK)
    {
      printf("  TEC %lu, REC %lu, last error %s\n", (unsigned long)ec.TxErrorCnt,
             (unsigned long)ec.RxErrorCnt, lec_name(s_last_lec));
    }
  }
  printf("  tx: queued %lu, skipped %lu, stuck-FIFO aborts %lu, bus-off %lu\n",
         (unsigned long)s_tx_queued, (unsigned long)s_tx_skipped,
         (unsigned long)s_tx_aborts, (unsigned long)s_busoff_count);
  printf("  rx: %lu, ring full %lu, FIFO lost %lu\n",
         (unsigned long)s_rx_count, (unsigned long)s_rx_ring_full,
         (unsigned long)s_rx_fifo_lost);
  printf("  lines not printed (limit): sniff %lu, stop/start %lu\n",
         (unsigned long)s_sniff_limit.skipped, (unsigned long)s_event_limit.skipped);
  for (int i = 0; i < 3; i++)
  {
    if (s_known_count[i] > 0u)
    {
      printf("  0x%03X %-14s seen %lu x, last at %lu ms\n", (unsigned)s_known_id[i],
             s_known_name[i], (unsigned long)s_known_count[i], (unsigned long)s_known_tick[i]);
    }
    else
    {
      printf("  0x%03X %-14s never seen\n", (unsigned)s_known_id[i], s_known_name[i]);
    }
  }
  uint32_t n = (s_last_n < LAST_FRAMES) ? s_last_n : LAST_FRAMES;
  for (uint32_t i = 0; i < n; i++)
  {
    print_frame("  last", &s_last[(s_last_n - n + i) % LAST_FRAMES]);
  }
}

/* "can loop": internal loopback self-test. The controller talks to itself;
 * in this mode the TX pin is held recessive, so it is safe even on the robot
 * bus and needs no other node. Hub frames pause for a few ms. */
static void cmd_loop(void)
{
  int pass = 0;

  s_pending = 0u;
  if (restart(FDCAN_MODE_INTERNAL_LOOPBACK, 1) != 0)
  {
    return;
  }
  for (uint8_t i = 0; i < 3u; i++)
  {
    uint8_t d[8] = { 0xA5u, i, 0x5Au, (uint8_t)~i, 0x01u, 0x02u, 0x04u, 0x08u };
    uint16_t id  = (uint16_t)(HUB_CAN_ID_TEST_LAST - i);
    can_frame_t f;
    int got = 0;

    if (hub_can_send(id, d, 8u) != 0)
    {
      printf("  frame %u: send failed\n", (unsigned)i);
      continue;
    }
    uint32_t start = HAL_GetTick();
    while (!got && ((HAL_GetTick() - start) < LOOP_WAIT_MS))
    {
      got = rx_pop(&f);
    }
    if (got && (f.id == id) && (f.dlc == 8u) && (memcmp(f.data, d, 8) == 0))
    {
      pass++;
    }
    else
    {
      printf("  frame %u (0x%03X): %s\n", (unsigned)i, (unsigned)id,
             got ? "came back different" : "did not come back");
    }
  }
  printf("CAN loopback %s %d/3\n", (pass == 3) ? "PASS" : "FAIL", pass);
  (void)restart(FDCAN_MODE_NORMAL, s_sniff);
}

static void cmd_send(int argc, char *argv[])
{
  uint32_t id;
  uint8_t  d[8];
  uint8_t  len = 0;

  if ((argc < 3) || (parse_hex_u32(argv[2], &id) != 0) ||
      (id < HUB_CAN_ID_TEST_FIRST) || (id > HUB_CAN_ID_TEST_LAST))
  {
    printf("usage: can send <id 300-30F> [hexbytes, e.g. 0102A0FF]\n");
    return;
  }
  if (argc >= 4)
  {
    const char *s = argv[3];
    size_t n = strlen(s);
    if (((n % 2u) != 0u) || (n > 16u))
    {
      printf("data: an even number of hex digits, at most 16 (8 bytes)\n");
      return;
    }
    for (size_t i = 0; i < n; i += 2u)
    {
      int hi = hex_val(s[i]);
      int lo = hex_val(s[i + 1u]);
      if ((hi < 0) || (lo < 0))
      {
        printf("data: not hex\n");
        return;
      }
      d[len++] = (uint8_t)((hi << 4) | lo);
    }
  }
  printf("%s\n", (hub_can_send((uint16_t)id, d, len) == 0) ? "queued" : "not sent (CAN off or TX FIFO full)");
}

static void cmd_can(int argc, char *argv[])
{
  if (argc < 2)
  {
    cmd_status_print();
    return;
  }

  /* Every sub-command below touches FDCAN registers, so it needs CAN
   * running AND the crystal still alive (the NMI may have fired since the
   * last hub_can_poll(), before s_started was cleared). */
  if (!s_started || s_crystal_lost)
  {
    printf("CAN: %s - command not available\n", hub_can_state_name(hub_can_state()));
    return;
  }

  if (strcmp(argv[1], "csstest") == 0)
  {
    /* Same actions as the real NMI. The crystal is really still running here,
     * so FDCAN can also be stopped cleanly (never done in the real NMI). */
    crystal_lost_actions();
    (void)fdcan_stop();
    printf("simulated crystal loss; reset the Hub to get CAN back\n");
    return;
  }

  if (strcmp(argv[1], "loop") == 0)
  {
    cmd_loop();
  }
  else if ((strcmp(argv[1], "sniff") == 0) && (argc >= 3))
  {
    uint8_t on = (uint8_t)(strcmp(argv[2], "on") == 0);
    if (restart(FDCAN_MODE_NORMAL, on) == 0)
    {
      s_sniff = on;
      printf("sniff %s\n", on ? "on (every standard ID, max 20 lines/s)" : "off");
    }
  }
  else if ((strcmp(argv[1], "tx") == 0) && (argc >= 3))
  {
    s_tx_enabled = (uint8_t)(strcmp(argv[2], "on") == 0);
    printf("Hub frames %s\n", s_tx_enabled ? "on" : "paused");
  }
  else if (strcmp(argv[1], "send") == 0)
  {
    cmd_send(argc, argv);
  }
  else
  {
    printf("usage: can | can loop | can sniff on|off | can send <id> <hex> | can tx on|off | can csstest\n");
  }
}
