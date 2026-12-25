/***************************************************************************//**
 * @file iohc_tx.c
 * @brief io-homecontrol 2.4 GHz TX engine for EFR32xG24 (RAIL): countdown
 *        beacon trains and command windows on an exact 1000 us grid, LPM and
 *        non-LPM sub-bursts, repeated across 2425 / 2450 / 2475 MHz.
 *
 * Every transmission on a channel is a countdown beacon train followed by
 * 4 command windows:
 *   LPM     (147 ms): beacons cnt=106..0, windows at tick 107/120/133/146
 *   non-LPM ( 47 ms): beacons cnt=7..0,   windows at tick 8/21/34/47
 * Between windows: 4 ms silence, then a short cnt=7..0 countdown.
 *
 * Two engines produce the identical frame sequence:
 *   iohc_tx_transmit()  blocking; spins on RAIL_GetTime() and starts each
 *                       packet with RAIL_StartTx() at the grid time.
 *   iohc_tx_start()     non-blocking; each packet is started by the radio
 *   + iohc_tx_pump()    timer via RAIL_StartScheduledTx() at an absolute
 *                       grid time, and the pump only has to queue the next
 *                       packet once the previous one has been sent.
 *
 * The scheduled engine detects completion through RAILtest's TX counters
 * (counters.userTx / failPackets), so it needs no hook in RAILtest's event
 * handler. A non-RAILtest build provides the same two counters from its own
 * RAIL event callback.
 *
 * SPDX-License-Identifier: Apache-2.0
 ******************************************************************************/
#include "iohc_tx.h"
#include "iohc_frame.h"
#include "iohc_regs.h"
#include <string.h>
#include "sl_gpio.h"
#include "rail.h"
#include "app_common.h"

// RAILtest globals
extern RAIL_DataConfig_t railDataConfig;
extern bool rxFifoManual;

// Channels: base 2425 MHz, 5 MHz spacing -> 2425 / 2450 / 2475 MHz
static const uint16_t IOHC_CHANNELS[3] = { 0, 5, 10 };

static IohcTxDiag_t g_tx_diag;
static const void *g_sched_info = NULL;   // RAIL_SchedulerInfo_t * (DMP only)

void iohc_tx_set_scheduler_info(const void *rail_scheduler_info)
{
  g_sched_info = rail_scheduler_info;
}
// TX overrides: on-air SFD 0x56, and FCD0..3 without CRC generation so the
// software CRC-16/KERMIT at the end of the PSDU is sent unmodified. Some RAIL
// calls rewrite these registers, so they are re-applied before each step.
static inline void apply_tx_overrides(void)
{
  REG_MODEM_SYNC0 = 0x56;
  REG_FRC_FCD0 = 0x000040FF;
  REG_FRC_FCD1 = 0x000040FF;
  REG_FRC_FCD2 = 0x000040FF;
  REG_FRC_FCD3 = 0x000040FF;
}

// Idle the radio only if it is doing something. In multiprotocol RAIL,
// RAIL_Idle() also ends the scheduler transaction (it acts as a yield), so the
// scheduled engine must not call it between packets while it holds the radio:
// after a TX the radio is already idle, and an unconditional RAIL_Idle() would
// hand the radio back to the other protocol before every packet.
static void idle_if_needed(void)
{
  if (RAIL_GetRadioState(railHandle) != RAIL_RF_STATE_IDLE) {
    RAIL_Idle(railHandle, RAIL_IDLE_ABORT, true);
  }
}

// Transmit one frame (PHR + PSDU) starting exactly at t_target_us
static void tx_at_grid(uint16_t ch, const uint8_t *pkt, uint16_t len, uint32_t t_target_us)
{
  RAIL_Idle(railHandle, RAIL_IDLE_ABORT, true);
  apply_tx_overrides();
  RAIL_SetFixedLength(railHandle, len);
  apply_tx_overrides();
  RAIL_ResetFifo(railHandle, true, false);
  RAIL_WriteTxFifo(railHandle, pkt, len, true);

  while ((int32_t)(t_target_us - RAIL_GetTime()) > 0) {
  }
  apply_tx_overrides();
  uint32_t t0 = RAIL_GetTime();
  RAIL_StartTx(railHandle, ch, RAIL_TX_OPTION_REMOVE_CRC, NULL);

  // Wait for TX to start (max 500 us), then to finish (max 3 ms)
  while (!(RAIL_GetRadioState(railHandle) & RAIL_RF_STATE_TX)
         && ((uint32_t)(RAIL_GetTime() - t0) < 500UL)) {
  }
  if (RAIL_GetRadioState(railHandle) & RAIL_RF_STATE_TX) {
    g_tx_diag.ok_count++;
  } else {
    g_tx_diag.err_count++;
  }
  while ((RAIL_GetRadioState(railHandle) & RAIL_RF_STATE_TX)
         && ((uint32_t)(RAIL_GetTime() - t0) < 3000UL)) {
  }
  uint32_t dur_us = RAIL_GetTime() - t0;
  if (len == 6) {
    g_tx_diag.beacon_dur_us = dur_us;
  } else {
    g_tx_diag.cmd_dur_us = dur_us;
  }
}

// 6-byte wake-up beacon: 05 00 cnt_hi cnt_lo crc_lo crc_hi (all zero at cnt=0)
static void build_beacon(uint8_t pkt[6], int cnt)
{
  pkt[0] = 0x05;
  pkt[1] = 0x00;
  pkt[2] = (uint8_t)((cnt >> 8) & 0xFF);
  pkt[3] = (uint8_t)(cnt & 0xFF);
  pkt[4] = 0x00;
  pkt[5] = 0x00;
  if (cnt != 0) {
    uint16_t crc = iohc_crc16_kermit(&pkt[1], 3);
    pkt[4] = (uint8_t)(crc & 0xFF);
    pkt[5] = (uint8_t)(crc >> 8);
  }
}

static void tx_beacon_tick(uint16_t ch, int cnt, uint32_t t_target_us)
{
  uint8_t pkt[6];
  build_beacon(pkt, cnt);
  tx_at_grid(ch, pkt, 6, t_target_us);
}

static void tx_short_countdown(uint16_t ch, uint32_t t_origin, uint32_t first_tick)
{
  for (int s = 0; s <= 7; s++) {
    tx_beacon_tick(ch, 7 - s, t_origin + (first_tick + (uint32_t)s) * 1000UL);
  }
}

// One sub-burst on one channel. w_first is used for window 0 in LPM mode
// (CB2=0x20); w_rest (CB2=0x00) for all other windows.
static void tx_subburst(uint16_t ch, const uint8_t *w_first, const uint8_t *w_rest,
                        uint16_t pkt_len, bool lpm)
{
  uint32_t t_origin = RAIL_GetTime() + 500UL;
  uint32_t first_window;

  if (lpm) {
    for (int tick = 0; tick <= 106; tick++) {
      tx_beacon_tick(ch, 106 - tick, t_origin + (uint32_t)tick * 1000UL);
    }
    first_window = 107;
  } else {
    tx_short_countdown(ch, t_origin, 0);
    first_window = 8;
  }

  for (uint32_t w = 0; w < 4; w++) {
    uint32_t w_tick = first_window + w * 13UL;
    const uint8_t *pkt = (lpm && w == 0) ? w_first : w_rest;
    tx_at_grid(ch, pkt, pkt_len, t_origin + w_tick * 1000UL);
    if (w < 3) {
      tx_short_countdown(ch, t_origin, w_tick + 5UL);
    }
  }
}

// Radio setup shared by both engines: RF switch, packet mode, TX sync word,
// overrides, power, return-to-idle transitions. Clears the diagnostics.
static void tx_radio_setup(void)
{
  // RF switch: PB05=1 (power), PB04=0 (onboard antenna)
  sl_gpio_t rf_sw_pw  = { .port = SL_GPIO_PORT_B, .pin = 5 };
  sl_gpio_t rf_sw_sel = { .port = SL_GPIO_PORT_B, .pin = 4 };
  sl_gpio_set_pin_mode(&rf_sw_pw, SL_GPIO_MODE_PUSH_PULL, 1);
  sl_gpio_set_pin_mode(&rf_sw_sel, SL_GPIO_MODE_PUSH_PULL, 0);

  idle_if_needed();
  railDataConfig.txMethod = PACKET_MODE;
  railDataConfig.rxMethod = PACKET_MODE;
  RAIL_ConfigData(railHandle, &railDataConfig);
  rxFifoManual = false;
  RAIL_ResetFifo(railHandle, true, true);

  RAIL_SyncWordConfig_t tx_sync = { .syncWordBits = 8U, .syncWord1 = 0x56UL, .syncWord2 = 0x6AUL };
  RAIL_ConfigSyncWords(railHandle, &tx_sync);

  memset(&g_tx_diag, 0, sizeof(g_tx_diag));
  REG_MODEM_CTRL1 = 0x0052C007;   // single sync word
  apply_tx_overrides();

  RAIL_SetTxPowerDbm(railHandle, IOHC_TX_POWER_DDBM);
  RAIL_StateTransitions_t tx_trans = { .success = RAIL_RF_STATE_IDLE, .error = RAIL_RF_STATE_IDLE };
  RAIL_SetTxTransitions(railHandle, &tx_trans);
}

void iohc_tx_build_window_pkt(uint8_t *pkt, const uint8_t *psdu, uint16_t psdu_len, uint8_t cb2)
{
  pkt[0] = (uint8_t)psdu_len;
  memcpy(&pkt[1], psdu, psdu_len);
  pkt[1 + 4] = cb2;
  uint16_t crc = iohc_crc16_kermit(&pkt[1], (uint16_t)(psdu_len - 2));
  pkt[1 + psdu_len - 2] = (uint8_t)(crc & 0xFF);
  pkt[1 + psdu_len - 1] = (uint8_t)(crc >> 8);
}

// Blocking transmit of one PSDU (10..36 bytes incl. CRC) across
// 2425/2450/2475 MHz, `bursts` times, as LPM or non-LPM sub-bursts.
// Leaves the radio idle in packet mode; the caller restores its RX setup.
uint32_t iohc_tx_transmit(const uint8_t *psdu, uint16_t psdu_len, bool lpm, uint32_t bursts)
{
  if (psdu_len < 10 || psdu_len > 36) {
    return 0;
  }
  if (bursts == 0) {
    bursts = 1;
  }

  tx_radio_setup();

  uint16_t pkt_len = (uint16_t)(1 + psdu_len);
  uint8_t w_first[37], w_rest[37];
  iohc_tx_build_window_pkt(w_first, psdu, psdu_len, 0x20);
  iohc_tx_build_window_pkt(w_rest, psdu, psdu_len, 0x00);

  uint32_t t_start = RAIL_GetTime();
  for (uint32_t b = 0; b < bursts; b++) {
    tx_subburst(IOHC_CHANNELS[b % 3], w_first, w_rest, pkt_len, lpm);
    if (b + 1 < bursts) {
      uint32_t t_pause = RAIL_GetTime();
      while ((uint32_t)(RAIL_GetTime() - t_pause) < 15000UL) {
      }
    }
  }
  return (RAIL_GetTime() - t_start) / 1000UL;
}

// =============================================================================
// Scheduled engine
// =============================================================================
// Packet i of one sub-burst, in transmit order:
//   LPM:     beacons cnt 106..0 at ticks 0..106, then windows from tick 107
//   non-LPM: beacons cnt 7..0   at ticks 0..7,   then windows from tick 8
// then for w = 0..3: window at first + 13w, and (w < 3) a cnt 7..0 countdown
// at ticks first + 13w + 5 .. + 12. 135 packets (LPM) or 36 (non-LPM).
#define SCHED_TIMEOUT_US   5000UL    // give up on a packet 5 ms after its slot
#define SCHED_LEAD_US      2000UL    // first packet of a transmission
#define SCHED_PAUSE_US     15000UL   // between channel repetitions (as blocking)

static uint16_t sched_count(bool lpm)
{
  return (uint16_t)((lpm ? 107U : 8U) + 28U);
}

// Returns true for a command window (cnt unused), false for a beacon
static bool sched_entry(bool lpm, uint16_t i, uint32_t *tick, int *cnt, uint32_t *window)
{
  uint32_t pre = lpm ? 107U : 8U;
  if (i < pre) {
    *tick = i;
    *cnt = (int)(pre - 1U - i);
    return false;
  }
  uint32_t j = i - pre;
  uint32_t w = j / 9U;
  uint32_t r = j % 9U;
  uint32_t w_tick = pre + w * 13U;
  if (r == 0U) {
    *tick = w_tick;
    *window = w;
    return true;
  }
  *tick = w_tick + 5U + (r - 1U);
  *cnt = (int)(7U - (r - 1U));
  return false;
}

static struct {
  bool     active;
  bool     waiting;
  bool     lpm;
  uint8_t  w_first[37];
  uint8_t  w_rest[37];
  uint16_t pkt_len;
  uint32_t bursts;
  uint32_t b;           // current channel repetition
  uint16_t ch;
  uint32_t origin;      // grid origin of the current sub-burst (RAIL time)
  uint16_t step;        // packet index within the sub-burst
  uint32_t when;        // slot of the packet in flight
  uint32_t sent_snap;
  uint32_t fail_snap;
  uint32_t t_start;
  uint32_t total_ms;
} g_sched;

static void sched_note_slack(int32_t slack)
{
  if (g_tx_diag.sched_packets == 0U || slack < g_tx_diag.min_slack_us) {
    g_tx_diag.min_slack_us = slack;
  }
  if (slack <= 0) {
    g_tx_diag.late_count++;
  }
  g_tx_diag.sched_packets++;
}

// Load packet g_sched.step into the TX FIFO and schedule it on the grid
static void sched_start_current(void)
{
  uint32_t tick = 0, window = 0;
  int cnt = 0;
  uint8_t bcn[6];
  const uint8_t *pkt;
  uint16_t len;

  if (sched_entry(g_sched.lpm, g_sched.step, &tick, &cnt, &window)) {
    pkt = (g_sched.lpm && window == 0U) ? g_sched.w_first : g_sched.w_rest;
    len = g_sched.pkt_len;
  } else {
    build_beacon(bcn, cnt);
    pkt = bcn;
    len = 6;
  }
  uint32_t when = g_sched.origin + tick * 1000UL;

  idle_if_needed();
  apply_tx_overrides();
  RAIL_SetFixedLength(railHandle, len);
  apply_tx_overrides();
  RAIL_ResetFifo(railHandle, true, false);
  RAIL_WriteTxFifo(railHandle, pkt, len, true);
  apply_tx_overrides();

  sched_note_slack((int32_t)(when - RAIL_GetTime()));

  RAIL_ScheduleTxConfig_t cfg = {
    .when = when,
    .mode = RAIL_TIME_ABSOLUTE,
    .txDuringRx = RAIL_SCHEDULED_TX_DURING_RX_POSTPONE_TX,
  };
  g_sched.sent_snap = counters.userTx;
  g_sched.fail_snap = failPackets;
  g_sched.when = when;
  RAIL_Status_t st = RAIL_StartScheduledTx(railHandle, g_sched.ch, RAIL_TX_OPTION_REMOVE_CRC, &cfg, g_sched_info);
  if (st == RAIL_STATUS_NO_ERROR) {
    g_sched.waiting = true;
  } else {
    g_tx_diag.err_count++;
    g_tx_diag.start_fail_count++;
    g_sched.waiting = false;   // the pump moves on to the next packet
  }
}

bool iohc_tx_start(const uint8_t *psdu, uint16_t psdu_len, bool lpm, uint32_t bursts)
{
  if (g_sched.active || psdu_len < 10 || psdu_len > 36) {
    return false;
  }
  if (bursts == 0) {
    bursts = 1;
  }

  tx_radio_setup();

  g_sched.lpm = lpm;
  g_sched.pkt_len = (uint16_t)(1 + psdu_len);
  iohc_tx_build_window_pkt(g_sched.w_first, psdu, psdu_len, 0x20);
  iohc_tx_build_window_pkt(g_sched.w_rest, psdu, psdu_len, 0x00);
  g_sched.bursts = bursts;
  g_sched.b = 0;
  g_sched.ch = IOHC_CHANNELS[0];
  g_sched.step = 0;
  g_sched.t_start = RAIL_GetTime();
  g_sched.origin = g_sched.t_start + SCHED_LEAD_US;
  g_sched.total_ms = 0;
  g_sched.active = true;
  sched_start_current();
  return true;
}

void iohc_tx_pump(void)
{
  if (!g_sched.active) {
    return;
  }
  if (g_sched.waiting) {
    if (counters.userTx != g_sched.sent_snap) {
      g_tx_diag.ok_count++;
    } else if (failPackets != g_sched.fail_snap) {
      g_tx_diag.err_count++;
    } else if ((int32_t)(RAIL_GetTime() - g_sched.when) > (int32_t)SCHED_TIMEOUT_US) {
      RAIL_Idle(railHandle, RAIL_IDLE_ABORT, true);
      g_tx_diag.err_count++;
      g_tx_diag.timeout_count++;
    } else {
      return;   // still waiting for the radio
    }
    g_sched.waiting = false;
  }

  g_sched.step++;
  if (g_sched.step >= sched_count(g_sched.lpm)) {
    g_sched.b++;
    if (g_sched.b >= g_sched.bursts) {
      g_sched.total_ms = (RAIL_GetTime() - g_sched.t_start) / 1000UL;
      g_sched.active = false;
      return;
    }
    g_sched.ch = IOHC_CHANNELS[g_sched.b % 3];
    g_sched.step = 0;
    g_sched.origin = RAIL_GetTime() + SCHED_PAUSE_US + 500UL;
  }
  sched_start_current();
}

bool iohc_tx_busy(void)
{
  return *(volatile bool *)&g_sched.active;
}

// ---- Interrupt-driven pumping -------------------------------------------------
// A RAIL multitimer fires every IOHC_PUMP_PERIOD_US while a scheduled
// transmission is active and calls iohc_tx_pump() from its interrupt, so
// queueing the next packet does not depend on the main loop at all.
static RAIL_MultiTimer_t g_pump_timer;

static void pump_timer_cb(RAIL_MultiTimer_t *tmr, RAIL_Time_t expected, void *arg)
{
  (void)tmr;
  (void)expected;
  (void)arg;
  g_tx_diag.isr_pumps++;
  iohc_tx_pump();
  if (g_sched.active) {
    RAIL_SetMultiTimer(&g_pump_timer, IOHC_PUMP_PERIOD_US, RAIL_TIME_DELAY, pump_timer_cb, NULL);
  }
}

bool iohc_tx_start_isr(const uint8_t *psdu, uint16_t psdu_len, bool lpm, uint32_t bursts)
{
  if (!RAIL_ConfigMultiTimer(true)) {
    return false;
  }
  if (!iohc_tx_start(psdu, psdu_len, lpm, bursts)) {
    return false;
  }
  if (RAIL_SetMultiTimer(&g_pump_timer, IOHC_PUMP_PERIOD_US, RAIL_TIME_DELAY,
                         pump_timer_cb, NULL) != RAIL_STATUS_NO_ERROR) {
    // Fall back to the caller pumping; report it as a start failure
    g_tx_diag.start_fail_count++;
  }
  return true;
}

uint32_t iohc_tx_last_total_ms(void)
{
  return g_sched.total_ms;
}

const IohcTxDiag_t *iohc_tx_diag(void)
{
  return &g_tx_diag;
}
