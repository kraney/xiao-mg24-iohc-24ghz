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
  uint32_t beacon_dur_us;
  uint32_t cmd_dur_us;
} IohcTxDiag_t;

// PHR + PSDU with CB2 set and the CRC recomputed (pkt needs psdu_len + 1 bytes)
void     iohc_tx_build_window_pkt(uint8_t *pkt, const uint8_t *psdu, uint16_t psdu_len, uint8_t cb2);

// Blocking; returns elapsed ms (0 if psdu_len is out of range)
uint32_t iohc_tx_transmit(const uint8_t *psdu, uint16_t psdu_len, bool lpm, uint32_t bursts);

// Counters from the most recent iohc_tx_transmit()
const IohcTxDiag_t *iohc_tx_diag(void);

#endif // IOHC_TX_H
