/***************************************************************************//**
 * @file iohc_tx.h
 * @brief io-homecontrol 2.4 GHz TX engine (RAIL).
 *
 * SPDX-License-Identifier: Apache-2.0
 ******************************************************************************/
#ifndef IOHC_TX_H
#define IOHC_TX_H

#include <stdbool.h>
#include <stdint.h>

#define IOHC_TX_POWER_DDBM   100   // +10 dBm

typedef struct {
  uint32_t ok_count;
  uint32_t err_count;
  uint32_t beacon_dur_us;     // blocking engine only
  uint32_t cmd_dur_us;        // blocking engine only
  // scheduled engine only
  uint32_t sched_packets;
  int32_t  min_slack_us;      // smallest (slot - now) when a packet was queued
  uint32_t late_count;        // packets queued at or after their slot
  uint32_t timeout_count;     // no sent/fail indication within 5 ms of the slot
  uint32_t start_fail_count;  // RAIL_StartScheduledTx() refused
} IohcTxDiag_t;

// PHR + PSDU with CB2 set and the CRC recomputed (pkt needs psdu_len + 1 bytes)
void     iohc_tx_build_window_pkt(uint8_t *pkt, const uint8_t *psdu, uint16_t psdu_len, uint8_t cb2);

// Blocking; returns elapsed ms (0 if psdu_len is out of range)
uint32_t iohc_tx_transmit(const uint8_t *psdu, uint16_t psdu_len, bool lpm, uint32_t bursts);

// Non-blocking scheduled engine: same frames and grid, each packet started by
// the radio timer (RAIL_StartScheduledTx). Call iohc_tx_pump() frequently
// (it must queue the next packet within ~0.4 ms of a beacon finishing) until
// iohc_tx_busy() is false. Returns false if busy or psdu_len is out of range.
bool     iohc_tx_start(const uint8_t *psdu, uint16_t psdu_len, bool lpm, uint32_t bursts);
void     iohc_tx_pump(void);
bool     iohc_tx_busy(void);
uint32_t iohc_tx_last_total_ms(void);

// Counters from the most recent transmission (either engine)
const IohcTxDiag_t *iohc_tx_diag(void);

#endif // IOHC_TX_H
