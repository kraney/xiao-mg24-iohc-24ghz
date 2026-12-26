/***************************************************************************//**
 * @file velux_zb.c
 * @brief `velux` CLI and persistent identity for the io-homecontrol blind,
 *        running next to the Zigbee stack (velux_zigbee experiment).
 *
 *   velux                          status
 *   velux init                     (re)create the second RAIL instance
 *   velux set_transfer_key <hex32> 1-Way transfer key (see the README)
 *   velux setid <addr6> <key32> <seq>   restore a known controller identity
 *   velux pair_tx [new] [dst=hhhh] register as a controller (learn window open)
 *   velux open | close | stop | pos <0..100>
 *   velux setseq <n>
 *   velux diag                     scheduler / TX counters
 *
 * Only one device (a KLI 312-class blind). State is kept in NVM3 under a key in
 * the user domain, next to the Zigbee tokens.
 *
 * SPDX-License-Identifier: Apache-2.0
 ******************************************************************************/
#include "app/framework/include/af.h"
#include "sl_cli.h"
#include "sl_cli_handles.h"
#include "nvm3_default.h"
#include "psa/crypto.h"
#include <stdlib.h>
#include <string.h>

#include "iohc_frame.h"
#include "iohc_dmp.h"
#include "velux_zb.h"
#include "velux_wc.h"

#define VELUX_NVM3_KEY      0x0A510U     // NVM3KEY_DOMAIN_USER
#define VELUX_NVM_MAGIC     0x56585A31UL // "VXZ1"
#define VELUX_BURSTS        3U           // channel repetitions per stage
#define VELUX_POLL_BUSY_MS  1U
#define VELUX_POLL_IDLE_MS  50U
#define VELUX_REPEAT_DEFAULT 2U          // the motor sometimes ignores a clean press
#define VELUX_REPEAT_MAX     3U
#define VELUX_REPEAT_GAP_MS  1500U       // between the end of one press and the next

typedef struct {
  uint32_t magic;
  uint8_t  transfer_key[16];
  uint8_t  tk_valid;
  uint8_t  valid;
  uint8_t  pos;           // last commanded, HA convention (0 closed .. 100 open)
  uint8_t  repeat;        // presses per command (0 = default VELUX_REPEAT_DEFAULT)
  uint8_t  addr[3];
  uint8_t  pad2;
  uint8_t  key[16];
  uint16_t seq;
  uint16_t pad3;
} VeluxZbNvm_t;

static VeluxZbNvm_t s_nvm;
static sl_zigbee_af_event_t s_poll_event;
static uint16_t s_pair_dst_override = 0;
static const char *s_pending_action = NULL;   // printed when the queue drains

// Repeat presses still to send for the current command (same target, new counter)
static uint8_t s_rep_left = 0;
static uint8_t s_rep_main0 = 0;
static bool    s_rep_waiting = false;

static uint8_t repeat_setting(void)
{
  return s_nvm.repeat ? s_nvm.repeat : VELUX_REPEAT_DEFAULT;
}

// ---- Persistence ------------------------------------------------------------
static void nvm_save(void)
{
  sl_status_t st = nvm3_writeData(nvm3_defaultHandle, VELUX_NVM3_KEY, &s_nvm, sizeof(s_nvm));
  if (st != SL_STATUS_OK) {
    sl_zigbee_af_core_println("[VELUX] NVM3 write failed 0x%lx", (unsigned long)st);
  }
}

static void nvm_load(void)
{
  if (nvm3_readData(nvm3_defaultHandle, VELUX_NVM3_KEY, &s_nvm, sizeof(s_nvm)) != SL_STATUS_OK
      || s_nvm.magic != VELUX_NVM_MAGIC) {
    memset(&s_nvm, 0, sizeof(s_nvm));
    s_nvm.magic = VELUX_NVM_MAGIC;
  }
}

// ---- Helpers ------------------------------------------------------------------
static int parse_hex(const char *s, uint8_t *out, int n)
{
  if (s == NULL || (int)strlen(s) != 2 * n) {
    return -1;
  }
  for (int i = 0; i < n; i++) {
    char b[3] = { s[2 * i], s[2 * i + 1], 0 };
    char *end = NULL;
    unsigned long v = strtoul(b, &end, 16);
    if (end == NULL || *end != '\0') {
      return -1;
    }
    out[i] = (uint8_t)v;
  }
  return n;
}

static void print_status(const char *event)
{
  // The controller key is not printed; addr and seq are enough to follow along
  sl_zigbee_af_core_println("{\"event\":\"%s\",\"rail2\":%s,\"tk\":%s,\"paired\":%s,"
                            "\"addr\":\"%02x%02x%02x\",\"seq\":%u,\"pos\":%u,\"repeat\":%u,\"busy\":%s}",
                            event,
                            iohc_dmp_ready() ? "true" : "false",
                            s_nvm.tk_valid ? "true" : "false",
                            s_nvm.valid ? "true" : "false",
                            s_nvm.addr[0], s_nvm.addr[1], s_nvm.addr[2],
                            (unsigned)s_nvm.seq, (unsigned)s_nvm.pos,
                            (unsigned)repeat_setting(),
                            iohc_dmp_busy() ? "true" : "false");
}

static void print_diag(void)
{
  const IohcDmpDiag_t *d = iohc_dmp_diag();
  sl_zigbee_af_core_println("[VELUX] init=%lu done=%lu grant_fail=%lu start_fail=%lu "
                            "cfg_sched=%lu cfg_unsched=%lu sched_status=%lu (last 0x%02lx)",
                            (unsigned long)d->init_status, (unsigned long)d->tx_done,
                            (unsigned long)d->tx_grant_fail, (unsigned long)d->tx_start_fail,
                            (unsigned long)d->config_scheduled, (unsigned long)d->config_unscheduled,
                            (unsigned long)d->sched_status, (unsigned long)d->last_sched_status);
  sl_zigbee_af_core_println("[VELUX] last: grant_us=%lu hold_ms=%lu ok=%lu err=%lu "
                            "min_slack_us=%ld late=%lu timeouts=%lu start_fail=%lu",
                            (unsigned long)d->last_grant_us, (unsigned long)d->last_hold_ms,
                            (unsigned long)d->last_ok, (unsigned long)d->last_err,
                            (long)d->last_min_slack_us, (unsigned long)d->last_late,
                            (unsigned long)d->last_timeouts, (unsigned long)d->last_start_fail);
}

static bool queue(const uint8_t *psdu, uint16_t len, bool lpm)
{
  IohcDmpStatus_t st = iohc_dmp_send(psdu, len, lpm, VELUX_BURSTS);
  if (st != IOHC_DMP_OK) {
    sl_zigbee_af_core_println("[VELUX] queue failed (%d)", (int)st);
    return false;
  }
  sl_zigbee_af_event_set_delay_ms(&s_poll_event, 0);
  return true;
}

// ---- Commands -----------------------------------------------------------------
// One button press = Stage 1 (seq N, non-LPM) + Stage 2 (seq N+1, LPM)
static bool send_press(uint8_t main0)
{
  uint16_t seq_n = s_nvm.seq;
  s_nvm.seq = (uint16_t)(seq_n + 2U);
  nvm_save();

  uint8_t f30[30], f28[28];
  iohc_build_stage1(f30, IOHC_DST_BLIND, s_nvm.addr, s_nvm.key, seq_n);
  iohc_build_stage2(f28, s_nvm.addr, s_nvm.key, (uint16_t)(seq_n + 1U), main0);
  return queue(f30, sizeof(f30), false) && queue(f28, sizeof(f28), true);
}

// A command is `repeat` presses of the same target, VELUX_REPEAT_GAP_MS apart,
// each with its own counter. The motor occasionally ignores a press it received
// cleanly; a second press for the same target is harmless if the first worked.
static bool exec_command(uint8_t main0, const char *action)
{
  if (!s_nvm.valid) {
    sl_zigbee_af_core_println("[VELUX] not paired: run 'velux pair_tx' (or 'velux setid')");
    return false;
  }
  if (iohc_dmp_busy()) {
    sl_zigbee_af_core_println("[VELUX] busy");
    return false;
  }
  // A new command replaces any repeat still pending from the previous one
  s_rep_left = 0;
  s_rep_waiting = false;

  if (main0 <= 0xC8) {
    s_nvm.pos = (uint8_t)(100U - ((uint32_t)main0 * 100U) / 200U);
  }
  if (!send_press(main0)) {
    return false;
  }
  s_rep_main0 = main0;
  s_rep_left = (uint8_t)(repeat_setting() - 1U);
  if (main0 <= 0xC8) {
    velux_wc_move_to((uint8_t)(main0 / 2U));    // ZCL: 0 % open .. 100 % closed
  } else if (main0 == 0xD2) {
    velux_wc_stop();
  }
  s_pending_action = action;
  return true;
}

static bool generate_identity(void)
{
  uint8_t r[19];
  if (psa_generate_random(r, sizeof(r)) != PSA_SUCCESS) {
    return false;
  }
  memcpy(s_nvm.key, r, 16);
  memcpy(s_nvm.addr, &r[16], 3);
  if ((s_nvm.addr[0] | s_nvm.addr[1] | s_nvm.addr[2]) == 0
      || (s_nvm.addr[0] & s_nvm.addr[1] & s_nvm.addr[2]) == 0xFF) {
    s_nvm.addr[2] ^= 0x01;
  }
  return true;
}

static void exec_pair_tx(bool force_new)
{
  if (!s_nvm.tk_valid) {
    sl_zigbee_af_core_println("[VELUX] transfer key not set: velux set_transfer_key <32-hex>");
    return;
  }
  if (iohc_dmp_busy()) {
    sl_zigbee_af_core_println("[VELUX] busy");
    return;
  }
  if (force_new || !s_nvm.valid) {
    if (!generate_identity()) {
      sl_zigbee_af_core_println("[VELUX] random number generator failed");
      return;
    }
    s_nvm.seq = 1;
    s_nvm.pos = 0;
    s_nvm.valid = 1;
  }
  uint16_t seq_n = s_nvm.seq;
  s_nvm.seq = (uint16_t)(seq_n + 1U);
  nvm_save();

  // Pair-pinhole "register me" destination for a KLI 312-class blind
  uint16_t dst = s_pair_dst_override ? s_pair_dst_override : IOHC_DST_REGISTER_BLIND;
  uint8_t f34[34];
  iohc_build_key_transfer(f34, dst, s_nvm.addr, s_nvm.key, s_nvm.transfer_key, seq_n);
  if (queue(f34, sizeof(f34), false) && queue(f34, sizeof(f34), true)) {
    s_pending_action = "pair_tx";
  }
}

// ---- Event: pump the DMP state machine ---------------------------------------
static void poll_event_handler(sl_zigbee_af_event_t *event)
{
  (void)event;
  if (iohc_dmp_poll()) {
    const IohcDmpDiag_t *d = iohc_dmp_diag();
    sl_zigbee_af_core_println("[VELUX-TX] done grant_us=%lu hold_ms=%lu ok=%lu err=%lu "
                              "min_slack_us=%ld late=%lu",
                              (unsigned long)d->last_grant_us, (unsigned long)d->last_hold_ms,
                              (unsigned long)d->last_ok, (unsigned long)d->last_err,
                              (long)d->last_min_slack_us, (unsigned long)d->last_late);
  }
  if (iohc_dmp_busy()) {
    sl_zigbee_af_event_set_delay_ms(&s_poll_event, VELUX_POLL_BUSY_MS);
  } else if (s_rep_left > 0U) {
    if (!s_rep_waiting) {
      s_rep_waiting = true;                       // gap, then the next press
      sl_zigbee_af_event_set_delay_ms(&s_poll_event, VELUX_REPEAT_GAP_MS);
    } else {
      s_rep_waiting = false;
      s_rep_left--;
      if (!send_press(s_rep_main0)) {
        s_rep_left = 0;
      }
      sl_zigbee_af_event_set_delay_ms(&s_poll_event, VELUX_POLL_BUSY_MS);
    }
  } else if (s_pending_action != NULL) {
    print_status(s_pending_action);
    s_pending_action = NULL;
  }
}

// ---- CLI registration ---------------------------------------------------------
// Registered at runtime so the command survives Studio regenerating the project
// (a template_contribution in the .slcp is not picked up for project files).
static const sl_cli_command_info_t s_cmd_velux =
  SL_CLI_COMMAND(velux_zb_cli,
                 "io-homecontrol blind: status|diag|init|open|close|stop|pos <pct>|"
                 "pair_tx [new] [dst=hhhh]|set_transfer_key|setid|setseq",
                 "subcommand and arguments",
                 { SL_CLI_ARG_STRINGOPT, SL_CLI_ARG_END, });

static const sl_cli_command_entry_t s_velux_table[] = {
  { "velux", &s_cmd_velux, false },
  { NULL, NULL, false },
};

static sl_cli_command_group_t s_velux_group = {
  { NULL },
  false,
  s_velux_table,
};

// ---- Public -------------------------------------------------------------------
bool velux_zb_command(uint8_t main0, const char *action)
{
  return exec_command(main0, action);
}

bool velux_zb_ready(void)
{
  return s_nvm.valid && iohc_dmp_ready();
}

uint8_t velux_zb_last_pos(void)
{
  return s_nvm.pos;
}

void velux_zb_save_pos(uint8_t ha_pct)
{
  if (s_nvm.pos != ha_pct) {
    s_nvm.pos = ha_pct;
    nvm_save();
  }
}

extern bool sl_zigbee_af_print_received_messages;   // app/framework/util/af-common.c

void velux_zb_init(void)
{
  // Quiet console: no line per incoming ZCL message (the coordinator's
  // acknowledgement of every position report). `option print-rx-msgs enable`
  // turns it back on until the next reboot.
  sl_zigbee_af_print_received_messages = false;

  if (!sl_cli_command_add_command_group(sl_cli_example_handle, &s_velux_group)) {
    sl_zigbee_af_core_println("[VELUX] CLI registration failed");
  }
  nvm_load();
  sl_zigbee_af_event_init(&s_poll_event, poll_event_handler);
  if (!iohc_dmp_init()) {
    sl_zigbee_af_core_println("[VELUX] second RAIL instance failed (step %lu)",
                              (unsigned long)iohc_dmp_diag()->init_status);
  }
  print_status("velux_boot");
}

void velux_zb_cli(sl_cli_command_arg_t *args)
{
  int argc = sl_cli_get_argument_count(args);
  const char *a0 = argc > 0 ? sl_cli_get_argument_string(args, 0) : NULL;
  const char *a1 = argc > 1 ? sl_cli_get_argument_string(args, 1) : NULL;
  const char *a2 = argc > 2 ? sl_cli_get_argument_string(args, 2) : NULL;
  const char *a3 = argc > 3 ? sl_cli_get_argument_string(args, 3) : NULL;

  if (a0 != NULL && strcmp(a0, "repeat") == 0) {
    unsigned long n = a1 ? strtoul(a1, NULL, 10) : 0UL;
    if (n < 1UL || n > VELUX_REPEAT_MAX) {
      sl_zigbee_af_core_println("[VELUX] repeat is %u; usage: velux repeat <1..%u>",
                                (unsigned)repeat_setting(), (unsigned)VELUX_REPEAT_MAX);
      return;
    }
    s_nvm.repeat = (uint8_t)n;
    nvm_save();
    sl_zigbee_af_core_println("[VELUX] repeat %u", (unsigned)n);
    return;
  }
  if (a0 == NULL || strcmp(a0, "status") == 0) {
    print_status("velux_status");
  } else if (strcmp(a0, "diag") == 0) {
    print_diag();
  } else if (strcmp(a0, "init") == 0) {
    bool ok = iohc_dmp_init();
    sl_zigbee_af_core_println("[VELUX] init %s (step %lu)", ok ? "ok" : "FAILED",
                              (unsigned long)iohc_dmp_diag()->init_status);
  } else if (strcmp(a0, "open") == 0) {
    exec_command(0x00, "open");
  } else if (strcmp(a0, "close") == 0) {
    exec_command(0xC8, "close");
  } else if (strcmp(a0, "stop") == 0) {
    exec_command(0xD2, "stop");
  } else if (strcmp(a0, "pos") == 0) {
    unsigned long pct = a1 ? strtoul(a1, NULL, 10) : 50UL;
    if (pct > 100UL) {
      pct = 100UL;
    }
    exec_command((uint8_t)(200U - pct * 2U), "pos");
  } else if (strcmp(a0, "set_transfer_key") == 0) {
    if (parse_hex(a1, s_nvm.transfer_key, 16) != 16) {
      sl_zigbee_af_core_println("[VELUX] usage: velux set_transfer_key <32 hex chars>");
      return;
    }
    s_nvm.tk_valid = 1;
    nvm_save();
    print_status("velux_status");
  } else if (strcmp(a0, "setid") == 0) {
    uint8_t addr[3], key[16];
    if (parse_hex(a1, addr, 3) != 3 || parse_hex(a2, key, 16) != 16 || a3 == NULL) {
      sl_zigbee_af_core_println("[VELUX] usage: velux setid <addr 6 hex> <key 32 hex> <seq>");
      return;
    }
    memcpy(s_nvm.addr, addr, 3);
    memcpy(s_nvm.key, key, 16);
    s_nvm.seq = (uint16_t)strtoul(a3, NULL, 0);
    s_nvm.valid = 1;
    nvm_save();
    print_status("velux_status");
  } else if (strcmp(a0, "setseq") == 0) {
    if (a1 == NULL) {
      sl_zigbee_af_core_println("[VELUX] usage: velux setseq <n>");
      return;
    }
    s_nvm.seq = (uint16_t)strtoul(a1, NULL, 0);
    nvm_save();
    print_status("velux_status");
  } else if (strcmp(a0, "pair_tx") == 0) {
    bool force_new = false;
    s_pair_dst_override = 0;
    const char *opts[3] = { a1, a2, a3 };
    for (int i = 0; i < 3; i++) {
      if (opts[i] == NULL) {
        continue;
      }
      if (strcmp(opts[i], "new") == 0) {
        force_new = true;
      } else if (strncmp(opts[i], "dst=", 4) == 0) {
        uint8_t d[2];
        if (parse_hex(opts[i] + 4, d, 2) != 2) {
          sl_zigbee_af_core_println("[VELUX] dst= expects 4 hex digits, e.g. dst=02bf");
          return;
        }
        s_pair_dst_override = (uint16_t)((d[0] << 8) | d[1]);
      } else {
        sl_zigbee_af_core_println("[VELUX] usage: velux pair_tx [new] [dst=hhhh]");
        return;
      }
    }
    exec_pair_tx(force_new);
  } else {
    sl_zigbee_af_core_println("[VELUX] commands: status diag init open close stop pos <pct> "
                              "pair_tx [new] [dst=hhhh] set_transfer_key setid setseq repeat <n>");
  }
}
