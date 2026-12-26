/***************************************************************************//**
 * @file iohc_dmp.h
 * @brief io-homecontrol TX on a second RAIL instance next to the Zigbee stack
 *        (RAIL dynamic multiprotocol).
 *
 * The io-homecontrol PHY (SFD 0x56, inverted chips, no hardware CRC) lives in
 * its own RAIL instance. A transmission (one PSDU, LPM or not, repeated on the
 * three channels) is one scheduler transaction:
 *
 *   1. claim the radio with a receive request at IOHC_DMP_PRIORITY, which
 *      preempts Zigbee's background RX (255) and outranks its TX (80..100);
 *   2. once the scheduler has switched to this instance, run the iohc_tx
 *      scheduled engine, pumped from a RAIL multitimer interrupt, with every
 *      packet at the same priority so Zigbee cannot preempt mid-burst;
 *   3. idle and yield, handing the radio back to Zigbee.
 *
 * The direct register overrides in iohc_tx only ever run while this instance
 * owns the radio (after step 1), so Zigbee's registers are never touched; the
 * scheduler reloads Zigbee's full PHY when it switches back.
 *
 * SPDX-License-Identifier: Apache-2.0
 ******************************************************************************/
#ifndef IOHC_DMP_H
#define IOHC_DMP_H

#include <stdbool.h>
#include <stdint.h>

#define IOHC_DMP_PRIORITY      60U       // lower number = higher priority
#define IOHC_DMP_GRANT_US      200000UL  // give up if the radio is not granted
#define IOHC_DMP_QUEUE_LEN     4U        // transmissions waiting to run

typedef enum {
  IOHC_DMP_OK = 0,
  IOHC_DMP_NOT_INIT,
  IOHC_DMP_QUEUE_FULL,
  IOHC_DMP_BAD_LEN,
} IohcDmpStatus_t;

typedef struct {
  uint32_t init_status;      // 0 = ok, else the failing step (see iohc_dmp.c)
  uint32_t tx_done;          // transmissions completed
  uint32_t tx_grant_fail;    // claim refused or not granted in time
  uint32_t tx_start_fail;    // iohc_tx_start_isr() refused
  uint32_t config_scheduled; // RAIL_EVENT_CONFIG_SCHEDULED (radio switched to us)
  uint32_t config_unscheduled;
  uint32_t sched_status;     // RAIL_EVENT_SCHEDULER_STATUS events
  uint32_t last_sched_status;// RAIL_GetSchedulerStatus() at the last one
  uint32_t last_grant_us;    // claim -> granted, most recent transmission
  uint32_t last_hold_ms;     // granted -> yielded, most recent transmission
  uint32_t last_ok;          // iohc_tx diag of the most recent transmission
  uint32_t last_err;
  int32_t  last_min_slack_us;
  uint32_t last_late;
  uint32_t last_timeouts;
  uint32_t last_start_fail;
} IohcDmpDiag_t;

// Create the second RAIL instance with the io-homecontrol PHY. Call once,
// after the Zigbee stack has initialized RAIL. Returns true on success.
bool iohc_dmp_init(void);
bool iohc_dmp_ready(void);

// Queue one transmission (PSDU 10..36 bytes, `bursts` channel repetitions).
// Transmissions run back to back in queue order, each as its own scheduler
// transaction, so Zigbee gets the radio between them.
IohcDmpStatus_t iohc_dmp_send(const uint8_t *psdu, uint16_t psdu_len, bool lpm, uint32_t bursts);

// Advance the state machine. Call every few ms (and more often while busy).
// Returns true when a transmission finished during this call.
bool iohc_dmp_poll(void);
bool iohc_dmp_busy(void);

// Wall-clock microseconds (RAIL time base)
uint32_t iohc_dmp_now_us(void);

const IohcDmpDiag_t *iohc_dmp_diag(void);

#endif // IOHC_DMP_H
