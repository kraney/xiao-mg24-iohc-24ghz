/*
 * Fake platform for host tests: RAILtest globals, registers, NOR flash,
 * virtual clock, TX recorder, RX FIFO feed and packet queue.
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "fake_platform.h"

RAIL_Handle_t railHandle = (RAIL_Handle_t)1;
uint16_t channel;
bool rxHeld, rxProcessHeld, rxFifoManual;
volatile uint32_t packetsHeld;
uint32_t logLevel = 0xFFFFFFFFU;
int32_t rxFreqOffset;
RAIL_DataConfig_t railDataConfig;
Counters_t counters;
volatile uint32_t failPackets;
int fake_sched_fail_every;   // >0: every Nth scheduled TX reports failure
unsigned fake_sched_calls;
volatile uint32_t fake_reg_fcd[4];
volatile uint32_t fake_reg_modem_ctrl1, fake_reg_sync0, fake_reg_sync1, fake_reg_timing;

uint8_t fake_flash[FAKE_FLASH_PAGE_SIZE] __attribute__((aligned(64)));
unsigned fake_flash_erase_count;

uint32_t g_now;
TxRec g_tx[FAKE_TX_MAX];
int g_tx_n;
uint8_t g_feed[FAKE_FEED_MAX];
size_t g_feed_len, g_feed_pos;
uint8_t g_pkt[256];
uint16_t g_pkt_len;
bool g_pkt_pending;
bool g_rx_active;

static uint8_t g_txfifo[64];
static uint16_t g_txfifo_len;
static int g_tx_state_calls;
static uint32_t g_rng_state = 0x13579BDFU;
static RAIL_MultiTimer_t *g_mt;
static bool g_mt_in_cb;
unsigned fake_mt_fires;

void fake_reset(void)
{
  memset(fake_flash, 0xFF, sizeof(fake_flash));
  fake_flash_erase_count = 0;
  g_tx_n = 0;
  g_feed_len = g_feed_pos = 0;
  g_pkt_pending = false;
  g_rx_active = false;
  packetsHeld = 0;
  g_rng_state = 0x13579BDFU;
  railDataConfig.txMethod = PACKET_MODE;
  railDataConfig.rxMethod = PACKET_MODE;
  rxFifoManual = false;
  counters.userTx = 0;
  failPackets = 0;
  fake_sched_fail_every = 0;
  fake_sched_calls = 0;
  g_mt = NULL;
  fake_mt_fires = 0;
}

// ---- flash (NOR semantics: erase -> 0xFF, programming only clears bits)
void velux_flash_erase_page(uintptr_t page_addr)
{
  memset((void *)page_addr, 0xFF, FAKE_FLASH_PAGE_SIZE);
  fake_flash_erase_count++;
}

void velux_flash_write_64b(uintptr_t slot_addr, const void *slot64)
{
  uint8_t *dst = (uint8_t *)slot_addr;
  const uint8_t *src = (const uint8_t *)slot64;
  if (slot_addr < (uintptr_t)fake_flash
      || slot_addr + 64 > (uintptr_t)fake_flash + FAKE_FLASH_PAGE_SIZE) {
    fprintf(stderr, "flash write out of range\n");
    abort();
  }
  for (int i = 0; i < 64; i++) {
    dst[i] &= src[i];
  }
}

// ---- misc SDK
int sl_gpio_set_pin_mode(const sl_gpio_t *g, sl_gpio_mode_t m, bool o)
{
  (void)g; (void)m; (void)o;
  return 0;
}
int sl_cli_get_argument_count(sl_cli_command_arg_t *a) { return a->argc; }
const char *sl_cli_get_argument_string(sl_cli_command_arg_t *a, int i) { return a->argv[i]; }

// ---- multitimer: one timer at a time, fired from RAIL_GetTime() (the host's
// stand-in for the timer interrupt) once the virtual clock passes its expiry

bool RAIL_ConfigMultiTimer(bool enable) { (void)enable; return true; }

RAIL_Status_t RAIL_SetMultiTimer(RAIL_MultiTimer_t *tmr, RAIL_Time_t t, RAIL_TimeMode_t mode,
                                 RAIL_MultiTimerCallback_t cb, void *cbArg)
{
  tmr->expiry = (mode == RAIL_TIME_DELAY) ? g_now + t : t;
  tmr->cb = cb;
  tmr->cbArg = cbArg;
  tmr->armed = true;
  g_mt = tmr;
  return 0;
}

// ---- clock: each call advances 3 us
uint32_t RAIL_GetTime(void)
{
  g_now += 3;
  if (g_mt != NULL && g_mt->armed && !g_mt_in_cb && (int32_t)(g_now - g_mt->expiry) >= 0) {
    RAIL_MultiTimer_t *t = g_mt;
    t->armed = false;
    g_mt_in_cb = true;
    fake_mt_fires++;
    t->cb(t, t->expiry, t->cbArg);
    g_mt_in_cb = false;
  }
  return g_now;
}

// ---- radio control
RAIL_Status_t RAIL_Idle(RAIL_Handle_t h, RAIL_IdleMode_t m, bool w) { (void)h; (void)m; (void)w; g_rx_active = false; return 0; }
uint16_t RAIL_SetFixedLength(RAIL_Handle_t h, uint16_t l) { (void)h; return l; }
void RAIL_ResetFifo(RAIL_Handle_t h, bool t, bool r) { (void)h; (void)t; (void)r; }
RAIL_Status_t RAIL_ConfigData(RAIL_Handle_t h, const RAIL_DataConfig_t *c) { (void)h; (void)c; return 0; }
RAIL_Status_t RAIL_ConfigSyncWords(RAIL_Handle_t h, const RAIL_SyncWordConfig_t *c) { (void)h; (void)c; return 0; }
RAIL_Status_t RAIL_SetTxPowerDbm(RAIL_Handle_t h, int16_t p) { (void)h; (void)p; return 0; }
RAIL_Status_t RAIL_SetTxTransitions(RAIL_Handle_t h, const RAIL_StateTransitions_t *t) { (void)h; (void)t; return 0; }
uint16_t RAIL_GetRadioEntropy(RAIL_Handle_t h, uint8_t *buffer, uint16_t bytes)
{
  (void)h;
  for (uint16_t i = 0; i < bytes; i++) {
    uint32_t x = g_rng_state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    g_rng_state = x;
    buffer[i] = (uint8_t)(x >> 24);
  }
  return bytes;
}
RAIL_Status_t RAIL_StartRx(RAIL_Handle_t h, uint16_t c, const void *s) { (void)h; (void)c; (void)s; g_rx_active = true; return 0; }

// ---- TX recorder
uint16_t RAIL_WriteTxFifo(RAIL_Handle_t h, const uint8_t *d, uint16_t len, bool reset)
{
  (void)h; (void)reset;
  memcpy(g_txfifo, d, len);
  g_txfifo_len = len;
  return len;
}

RAIL_Status_t RAIL_StartTx(RAIL_Handle_t h, uint16_t ch, uint32_t opts, const void *s)
{
  (void)h; (void)s;
  g_rx_active = false;
  if (!(opts & RAIL_TX_OPTION_REMOVE_CRC) || g_tx_n >= FAKE_TX_MAX) {
    abort();
  }
  TxRec *r = &g_tx[g_tx_n++];
  r->ch = ch;
  r->t = g_now;
  r->len = g_txfifo_len;
  memcpy(r->data, g_txfifo, g_txfifo_len);
  r->sync0 = fake_reg_sync0;
  r->fcd0 = fake_reg_fcd[0];
  g_tx_state_calls = 2;   // report "TX" for the next two state queries
  return 0;
}

// Scheduled TX: the packet "goes out" at its slot (or now, if the slot has
// passed), the clock advances by a beacon-ish airtime, and RAILtest's
// counters are bumped the way its event handler would.
RAIL_Status_t RAIL_StartScheduledTx(RAIL_Handle_t h, uint16_t ch, uint32_t opts,
                                    const RAIL_ScheduleTxConfig_t *cfg, const void *s)
{
  (void)h; (void)s;
  g_rx_active = false;
  if (!(opts & RAIL_TX_OPTION_REMOVE_CRC) || cfg->mode != RAIL_TIME_ABSOLUTE || g_tx_n >= FAKE_TX_MAX) {
    abort();
  }
  fake_sched_calls++;
  if ((int32_t)(cfg->when - g_now) > 0) {
    g_now = cfg->when;
  }
  if (fake_sched_fail_every > 0 && (fake_sched_calls % (unsigned)fake_sched_fail_every) == 0U) {
    failPackets++;
    return 0;
  }
  TxRec *r = &g_tx[g_tx_n++];
  r->ch = ch;
  r->t = g_now;
  r->len = g_txfifo_len;
  memcpy(r->data, g_txfifo, g_txfifo_len);
  r->sync0 = fake_reg_sync0;
  r->fcd0 = fake_reg_fcd[0];
  g_now += 400;
  counters.userTx++;
  return 0;
}

RAIL_RadioState_t RAIL_GetRadioState(RAIL_Handle_t h)
{
  (void)h;
  if (g_tx_state_calls > 0) {
    g_tx_state_calls--;
    return RAIL_RF_STATE_TX;
  }
  return RAIL_RF_STATE_IDLE;
}

// ---- RX FIFO feed
uint16_t RAIL_GetRxFifoBytesAvailable(RAIL_Handle_t h)
{
  (void)h;
  size_t rem = g_feed_len - g_feed_pos;
  return (uint16_t)(rem > 256 ? 256 : rem);
}

uint16_t RAIL_ReadRxFifo(RAIL_Handle_t h, uint8_t *dst, uint16_t len)
{
  (void)h;
  memcpy(dst, &g_feed[g_feed_pos], len);
  g_feed_pos += len;
  return len;
}

// ---- packet-mode queue (single packet)
RAIL_RxPacketHandle_t RAIL_GetRxPacketInfo(RAIL_Handle_t h, RAIL_RxPacketHandle_t w, RAIL_RxPacketInfo_t *info)
{
  (void)h; (void)w;
  if (!g_pkt_pending) {
    return RAIL_RX_PACKET_HANDLE_INVALID;
  }
  info->packetBytes = g_pkt_len;
  info->packetStatus = 0;
  return (RAIL_RxPacketHandle_t)7;
}

RAIL_Status_t RAIL_GetRxPacketDetailsAlt(RAIL_Handle_t h, RAIL_RxPacketHandle_t p, RAIL_RxPacketDetails_t *d)
{
  (void)h; (void)p;
  d->timeReceived.packetTime = g_now;
  d->rssi = -60;
  d->lqi = 200;
  d->subPhyId = 0;
  return RAIL_STATUS_NO_ERROR;
}

void RAIL_CopyRxPacket(uint8_t *dst, const RAIL_RxPacketInfo_t *info)
{
  memcpy(dst, g_pkt, info->packetBytes);
}

RAIL_Status_t RAIL_ReleaseRxPacket(RAIL_Handle_t h, RAIL_RxPacketHandle_t p)
{
  (void)h; (void)p;
  g_pkt_pending = false;
  return 0;
}
