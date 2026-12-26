/***************************************************************************//**
 * @file iohc_dmp.c
 * @brief io-homecontrol TX on a second RAIL instance next to the Zigbee stack.
 *        See iohc_dmp.h for the transaction model.
 *
 * This file only uses the RAIL 2.x API (rail.h), like iohc_tx.c, and never
 * includes the Zigbee / sl_rail headers.
 *
 * SPDX-License-Identifier: Apache-2.0
 ******************************************************************************/
#include "iohc_dmp.h"
#include "iohc_tx.h"
#include "iohc_rail_config.h"
#include "app_common.h"
#include "sl_gpio.h"
#include <string.h>

// ---- Globals iohc_tx.c expects (RAILtest names, see app_common.h) ----------
RAIL_Handle_t     railHandle = NULL;
RAIL_DataConfig_t railDataConfig = {
  .txSource = TX_PACKET_DATA,
  .rxSource = RX_PACKET_DATA,
  .txMethod = PACKET_MODE,
  .rxMethod = PACKET_MODE,
};
bool              rxFifoManual = false;
volatile Counters_t counters;
volatile uint32_t failPackets;

// ---- Local state -------------------------------------------------------------
static void iohc_rail_events(RAIL_Handle_t h, RAIL_Events_t events);

static RAIL_Config_t s_rail_cfg = { .eventsCallback = &iohc_rail_events };

// RAIL TX FIFO: power of two, 64..4096 bytes, 32-bit aligned
static uint8_t s_tx_fifo[512] __attribute__((aligned(4)));

// Every packet of a transmission runs at this priority. The packets are
// scheduled on an absolute grid while we own the radio, so no slip is needed.
static const RAIL_SchedulerInfo_t s_pkt_sched = {
  .priority = IOHC_DMP_PRIORITY,
  .slipTime = 500,
  .transactionTime = 2000,
};
static RAIL_SchedulerInfo_t s_claim_sched;   // filled per transmission

static volatile bool s_rail_ready = false;
static volatile bool s_granted = false;
static volatile bool s_claim_rx_done = false;
static bool s_inited = false;

typedef struct {
  uint8_t  psdu[36];
  uint16_t len;
  bool     lpm;
  uint32_t bursts;
} IohcJob_t;

static IohcJob_t s_q[IOHC_DMP_QUEUE_LEN];
static uint8_t   s_q_head = 0, s_q_count = 0;

typedef enum { S_IDLE = 0, S_CLAIM, S_RUN } IohcDmpState_t;
static IohcDmpState_t s_state = S_IDLE;
static uint32_t s_t_claim = 0, s_t_run = 0;

static IohcDmpDiag_t s_diag;

// ---- RAIL callbacks (interrupt context) ------------------------------------
static void iohc_rail_ready(RAIL_Handle_t h)
{
  (void)h;
  s_rail_ready = true;
}

static void iohc_rail_events(RAIL_Handle_t h, RAIL_Events_t events)
{
  // Scheduler events arrive alone; keep these paths short (protocol switch time)
  if (events & RAIL_EVENT_CONFIG_SCHEDULED) {
    s_granted = true;
    s_diag.config_scheduled++;
  }
  if (events & RAIL_EVENT_CONFIG_UNSCHEDULED) {
    s_granted = false;
    s_diag.config_unscheduled++;
  }
  if (events & RAIL_EVENT_RX_SCHEDULED_RX_END) {
    s_claim_rx_done = true;
  }
  if (events & RAIL_EVENT_SCHEDULER_STATUS) {
    s_diag.sched_status++;
    s_diag.last_sched_status = (uint32_t)RAIL_GetSchedulerStatus(h);
  }
  if (events & RAIL_EVENT_TX_PACKET_SENT) {
    counters.userTx++;
  }
  if (events & (RAIL_EVENT_TX_ABORTED | RAIL_EVENT_TX_BLOCKED
                | RAIL_EVENT_TX_UNDERFLOW | RAIL_EVENT_TX_SCHEDULED_TX_MISSED)) {
    failPackets++;
  }
}

// ---- Init -------------------------------------------------------------------
static void rf_switch_onboard_antenna(void)
{
  // XIAO MG24 RF switch: PB05=1 powers it, PB04=0 selects the onboard antenna.
  // Zigbee uses the same path, so this is set once for both protocols.
  sl_gpio_t pw  = { .port = SL_GPIO_PORT_B, .pin = 5 };
  sl_gpio_t sel = { .port = SL_GPIO_PORT_B, .pin = 4 };
  sl_gpio_set_pin_mode(&pw, SL_GPIO_MODE_PUSH_PULL, 1);
  sl_gpio_set_pin_mode(&sel, SL_GPIO_MODE_PUSH_PULL, 0);
}

bool iohc_dmp_init(void)
{
  if (s_inited) {
    return true;
  }
  memset(&s_diag, 0, sizeof(s_diag));
  rf_switch_onboard_antenna();

  railHandle = RAIL_Init(&s_rail_cfg, &iohc_rail_ready);
  if (railHandle == NULL) {
    s_diag.init_status = 1;
    return false;
  }
  // The init-complete callback fires once the radio is ready for configuration
  uint32_t t0 = RAIL_GetTime();
  while (!s_rail_ready && (uint32_t)(RAIL_GetTime() - t0) < 100000UL) {
  }
  if (!s_rail_ready) {
    s_diag.init_status = 2;
    return false;
  }

  (void)RAIL_ConfigChannels(railHandle, iohc_channelConfigs[0], NULL);

  RAIL_TxPowerConfig_t pa = {
    .mode = RAIL_TX_POWER_MODE_2P4GIG_HIGHEST,
    .voltage = 3300,
    .rampTime = 10,
  };
  if (RAIL_ConfigTxPower(railHandle, &pa) != RAIL_STATUS_NO_ERROR) {
    s_diag.init_status = 3;
    return false;
  }
  (void)RAIL_SetTxPowerDbm(railHandle, IOHC_TX_POWER_DDBM);

  if (RAIL_SetTxFifo(railHandle, s_tx_fifo, 0, sizeof(s_tx_fifo)) != sizeof(s_tx_fifo)) {
    s_diag.init_status = 4;
    return false;
  }

  RAIL_Events_t ev = RAIL_EVENT_TX_PACKET_SENT
                     | RAIL_EVENT_TX_ABORTED
                     | RAIL_EVENT_TX_BLOCKED
                     | RAIL_EVENT_TX_UNDERFLOW
                     | RAIL_EVENT_TX_SCHEDULED_TX_MISSED
                     | RAIL_EVENT_CONFIG_SCHEDULED
                     | RAIL_EVENT_CONFIG_UNSCHEDULED
                     | RAIL_EVENT_SCHEDULER_STATUS
                     | RAIL_EVENT_RX_SCHEDULED_RX_END;
  if (RAIL_ConfigEvents(railHandle, RAIL_EVENTS_ALL, ev) != RAIL_STATUS_NO_ERROR) {
    s_diag.init_status = 5;
    return false;
  }

  // Cached for this instance; iohc_tx re-applies them once it owns the radio
  (void)RAIL_ConfigData(railHandle, &railDataConfig);
  RAIL_StateTransitions_t idle = { .success = RAIL_RF_STATE_IDLE, .error = RAIL_RF_STATE_IDLE };
  (void)RAIL_SetRxTransitions(railHandle, &idle);
  (void)RAIL_SetTxTransitions(railHandle, &idle);

  if (!RAIL_ConfigMultiTimer(true)) {
    s_diag.init_status = 6;
    return false;
  }

  iohc_tx_set_scheduler_info(&s_pkt_sched);
  s_inited = true;
  return true;
}

bool iohc_dmp_ready(void)
{
  return s_inited;
}

// ---- Queue ------------------------------------------------------------------
IohcDmpStatus_t iohc_dmp_send(const uint8_t *psdu, uint16_t psdu_len, bool lpm, uint32_t bursts)
{
  if (!s_inited) {
    return IOHC_DMP_NOT_INIT;
  }
  if (psdu_len < 10 || psdu_len > sizeof(s_q[0].psdu)) {
    return IOHC_DMP_BAD_LEN;
  }
  if (s_q_count >= IOHC_DMP_QUEUE_LEN) {
    return IOHC_DMP_QUEUE_FULL;
  }
  IohcJob_t *j = &s_q[(s_q_head + s_q_count) % IOHC_DMP_QUEUE_LEN];
  memcpy(j->psdu, psdu, psdu_len);
  j->len = psdu_len;
  j->lpm = lpm;
  j->bursts = bursts ? bursts : 1U;
  s_q_count++;
  return IOHC_DMP_OK;
}

static void pop_job(void)
{
  s_q_head = (uint8_t)((s_q_head + 1U) % IOHC_DMP_QUEUE_LEN);
  s_q_count--;
}

// How long one transmission holds the radio (sub-bursts + 15 ms pauses)
static uint32_t hold_estimate_us(const IohcJob_t *j)
{
  uint32_t per = j->lpm ? 148000UL : 48000UL;
  return j->bursts * per + (j->bursts - 1U) * 16000UL + 5000UL;
}

static void release_radio(void)
{
  RAIL_Idle(railHandle, RAIL_IDLE_ABORT, true);
  (void)RAIL_YieldRadio(railHandle);
}

bool iohc_dmp_poll(void)
{
  if (!s_inited) {
    return false;
  }
  uint32_t now = RAIL_GetTime();

  switch (s_state) {
    case S_IDLE: {
      if (s_q_count == 0U) {
        return false;
      }
      const IohcJob_t *j = &s_q[s_q_head];
      // Claim the radio with a short scheduled receive window at our priority.
      // It preempts Zigbee's background RX and waits out a Zigbee TX in
      // flight. When the window ends the radio is idle but still ours: the
      // scheduler keeps it until RAIL_YieldRadio() or RAIL_Idle(), so the
      // TX engine can start without ever idling (which would yield).
      s_claim_sched.priority = IOHC_DMP_PRIORITY;
      s_claim_sched.slipTime = IOHC_DMP_GRANT_US;
      s_claim_sched.transactionTime = hold_estimate_us(j);
      RAIL_ScheduleRxConfig_t win = {
        .start = 0,
        .startMode = RAIL_TIME_DELAY,
        .end = 200,
        .endMode = RAIL_TIME_DELAY,
        .rxTransitionEndSchedule = 0,
        .hardWindowEnd = 1,
      };
      s_granted = false;
      s_claim_rx_done = false;
      s_t_claim = now;
      if (RAIL_ScheduleRx(railHandle, 0, &win, &s_claim_sched) != RAIL_STATUS_NO_ERROR) {
        s_diag.tx_grant_fail++;
        release_radio();
        pop_job();
        return false;
      }
      s_state = S_CLAIM;
      return false;
    }

    case S_CLAIM: {
      // Ours once the scheduler switched to us and the claim window has ended
      bool granted = s_granted && s_claim_rx_done
                     && (RAIL_GetRadioState(railHandle) == RAIL_RF_STATE_IDLE);
      if (!granted) {
        if ((uint32_t)(now - s_t_claim) > IOHC_DMP_GRANT_US) {
          s_diag.tx_grant_fail++;
          release_radio();
          pop_job();
          s_state = S_IDLE;
        }
        return false;
      }
      s_diag.last_grant_us = now - s_t_claim;
      const IohcJob_t *j = &s_q[s_q_head];
      // From here on we own the radio: iohc_tx's register overrides are safe
      if (!iohc_tx_start_isr(j->psdu, j->len, j->lpm, j->bursts)) {
        s_diag.tx_start_fail++;
        release_radio();
        pop_job();
        s_state = S_IDLE;
        return false;
      }
      s_t_run = now;
      s_state = S_RUN;
      return false;
    }

    case S_RUN: {
      if (iohc_tx_busy()) {
        return false;
      }
      release_radio();
      const IohcTxDiag_t *d = iohc_tx_diag();
      s_diag.last_hold_ms = (now - s_t_run) / 1000UL;
      s_diag.last_ok = d->ok_count;
      s_diag.last_err = d->err_count;
      s_diag.last_min_slack_us = d->min_slack_us;
      s_diag.last_late = d->late_count;
      s_diag.last_timeouts = d->timeout_count;
      s_diag.last_start_fail = d->start_fail_count;
      s_diag.tx_done++;
      pop_job();
      s_state = S_IDLE;
      return true;
    }
  }
  return false;
}

bool iohc_dmp_busy(void)
{
  return s_state != S_IDLE || s_q_count != 0U;
}

uint32_t iohc_dmp_now_us(void)
{
  return RAIL_GetTime();
}

const IohcDmpDiag_t *iohc_dmp_diag(void)
{
  return &s_diag;
}
