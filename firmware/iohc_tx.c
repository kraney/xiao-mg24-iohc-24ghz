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
 * This implementation is blocking (it spins on RAIL_GetTime()).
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
static void tx_beacon_tick(uint16_t ch, int cnt, uint32_t t_target_us)
{
  uint8_t pkt[6] = { 0x05, 0x00, (uint8_t)((cnt >> 8) & 0xFF), (uint8_t)(cnt & 0xFF), 0x00, 0x00 };
  if (cnt != 0) {
    uint16_t crc = iohc_crc16_kermit(&pkt[1], 3);
    pkt[4] = (uint8_t)(crc & 0xFF);
    pkt[5] = (uint8_t)(crc >> 8);
  }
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

  // RF switch: PB05=1 (power), PB04=0 (onboard antenna)
  sl_gpio_t rf_sw_pw  = { .port = SL_GPIO_PORT_B, .pin = 5 };
  sl_gpio_t rf_sw_sel = { .port = SL_GPIO_PORT_B, .pin = 4 };
  sl_gpio_set_pin_mode(&rf_sw_pw, SL_GPIO_MODE_PUSH_PULL, 1);
  sl_gpio_set_pin_mode(&rf_sw_sel, SL_GPIO_MODE_PUSH_PULL, 0);

  RAIL_Idle(railHandle, RAIL_IDLE_ABORT, true);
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

const IohcTxDiag_t *iohc_tx_diag(void)
{
  return &g_tx_diag;
}
