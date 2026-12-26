/***************************************************************************//**
 * @file velux_wc.c
 * @brief ZCL Window Covering server (cluster 0x0102) for the io-homecontrol
 *        blind: UpOpen / DownClose / Stop / GoToLiftPercentage.
 *
 * The Silicon Labs Zigbee SDK has no Window Covering server plugin, so the
 * commands are handled here through a runtime ZCL command subscription. The
 * cluster and its attributes still have to be present on the endpoint in the
 * ZAP configuration (config/zcl/zcl_config.zap) for discovery and reads.
 *
 * io-homecontrol is one-way: the motor never reports. CurrentPositionLift-
 * Percentage is the last commanded position, set when a command is accepted.
 * ZCL convention: 0 % = fully open, 100 % = fully closed, which maps directly
 * onto the io-homecontrol main parameter (main0 = 2 x lift %).
 *
 * SPDX-License-Identifier: Apache-2.0
 ******************************************************************************/
#include "app/framework/include/af.h"
#include "velux_zb.h"
#include "velux_wc.h"

#define WC_CLUSTER_ID                 0x0102U
#define WC_CMD_UP_OPEN                0x00U
#define WC_CMD_DOWN_CLOSE             0x01U
#define WC_CMD_STOP                   0x02U
#define WC_CMD_GO_TO_LIFT_PERCENTAGE  0x05U
#define WC_ATTR_LIFT_PERCENTAGE       0x0008U   // CurrentPositionLiftPercentage
#define ZCL_TYPE_INT8U                0x20U

static uint8_t s_endpoint = 1;

// Position estimate (ZCL lift %, 0 = open .. 100 = closed)
static uint8_t  s_lift = 0;
static uint8_t  s_from = 0;
static uint8_t  s_target = 0;
static uint32_t s_t0_ms = 0;
static bool     s_moving = false;
static sl_zigbee_af_event_t s_move_event;

#define MS_PER_PERCENT  (VELUX_WC_TRAVEL_MS / 100UL)

static uint32_t now_ms(void)
{
  return halCommonGetInt32uMillisecondTick();
}

// Estimated position now; finishes the move when the target is reached
static uint8_t estimate(void)
{
  if (!s_moving) {
    return s_lift;
  }
  uint32_t dist = (s_target > s_from) ? (uint32_t)(s_target - s_from)
                                      : (uint32_t)(s_from - s_target);
  uint32_t done = (now_ms() - s_t0_ms) / MS_PER_PERCENT;
  if (done >= dist) {
    s_moving = false;
    return s_target;
  }
  return (s_target > s_from) ? (uint8_t)(s_from + done) : (uint8_t)(s_from - done);
}

void velux_wc_set_lift(uint8_t lift_pct)
{
  s_lift = lift_pct;
  (void)sl_zigbee_af_write_server_attribute(s_endpoint, WC_CLUSTER_ID,
                                            WC_ATTR_LIFT_PERCENTAGE,
                                            &lift_pct, ZCL_TYPE_INT8U);
}

static void move_event_handler(sl_zigbee_af_event_t *event)
{
  (void)event;
  uint8_t pos = estimate();
  if (pos != s_lift) {
    velux_wc_set_lift(pos);          // each change of >= 1 % is reported
  }
  if (s_moving) {
    sl_zigbee_af_event_set_delay_ms(&s_move_event, VELUX_WC_TICK_MS);
  } else {
    velux_zb_save_pos((uint8_t)(100U - s_lift));
  }
}

void velux_wc_move_to(uint8_t lift_pct)
{
  s_from = estimate();               // a new command starts from where we are
  s_target = lift_pct;
  s_t0_ms = now_ms();
  s_moving = (s_from != s_target);
  sl_zigbee_af_event_set_delay_ms(&s_move_event, VELUX_WC_TICK_MS);
}

void velux_wc_stop(void)
{
  uint8_t pos = estimate();
  s_moving = false;
  sl_zigbee_af_event_set_inactive(&s_move_event);
  velux_wc_set_lift(pos);
  velux_zb_save_pos((uint8_t)(100U - pos));
}

static sl_zigbee_af_zcl_request_status_t do_move(uint8_t lift_pct, const char *action)
{
  if (lift_pct > 100U) {
    return SL_ZIGBEE_ZCL_STATUS_INVALID_VALUE;
  }
  // velux_zb_command() starts the position estimate when it accepts the command
  if (!velux_zb_command((uint8_t)(lift_pct * 2U), action)) {
    // Not paired, radio not ready, or a command still on the air
    return SL_ZIGBEE_ZCL_STATUS_FAILURE;
  }
  return SL_ZIGBEE_ZCL_STATUS_SUCCESS;
}

static uint32_t wc_command_handler(sl_service_opcode_t opcode,
                                   sl_service_function_context_t *context)
{
  (void)opcode;
  sl_zigbee_af_cluster_command_t *cmd = (sl_zigbee_af_cluster_command_t *)context->data;
  if (cmd->mfgSpecific || cmd->apsFrame->destinationEndpoint != s_endpoint) {
    return SL_ZIGBEE_ZCL_STATUS_UNSUP_COMMAND;
  }

  switch (cmd->commandId) {
    case WC_CMD_UP_OPEN:
      return do_move(0, "open");
    case WC_CMD_DOWN_CLOSE:
      return do_move(100, "close");
    case WC_CMD_STOP:
      // velux_zb_command() freezes the estimate where the shade stopped
      return velux_zb_command(0xD2, "stop") ? SL_ZIGBEE_ZCL_STATUS_SUCCESS
                                           : SL_ZIGBEE_ZCL_STATUS_FAILURE;
    case WC_CMD_GO_TO_LIFT_PERCENTAGE:
      if (cmd->bufLen < (uint16_t)(cmd->payloadStartIndex + 1U)) {
        return SL_ZIGBEE_ZCL_STATUS_MALFORMED_COMMAND;
      }
      return do_move(cmd->buffer[cmd->payloadStartIndex], "pos");
    default:
      return SL_ZIGBEE_ZCL_STATUS_UNSUP_COMMAND;
  }
}

void velux_wc_init(uint8_t endpoint)
{
  s_endpoint = endpoint;
  sl_zigbee_af_event_init(&s_move_event, move_event_handler);
  sl_status_t st = sl_zigbee_subscribe_to_zcl_commands(WC_CLUSTER_ID, 0xFFFF,
                                                       ZCL_DIRECTION_CLIENT_TO_SERVER,
                                                       wc_command_handler);
  if (st != SL_STATUS_OK) {
    sl_zigbee_af_core_println("[VELUX] window covering subscription failed 0x%lx",
                              (unsigned long)st);
  }
  // Restore the last commanded position (stored as HA percent, 100 = open)
  velux_wc_set_lift((uint8_t)(100U - velux_zb_last_pos()));
}
