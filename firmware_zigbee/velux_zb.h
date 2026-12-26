/***************************************************************************//**
 * @file velux_zb.h
 * @brief `velux` CLI and identity storage (velux_zigbee experiment).
 *
 * SPDX-License-Identifier: Apache-2.0
 ******************************************************************************/
#ifndef VELUX_ZB_H
#define VELUX_ZB_H

#include <stdbool.h>
#include <stdint.h>
#include "sl_cli.h"

// Call from sl_zigbee_af_main_init_cb(), after the stack has initialized RAIL
void velux_zb_init(void);

// `velux` CLI handler (registered at runtime by velux_zb_init)
void velux_zb_cli(sl_cli_command_arg_t *args);

// Send one button press. main0: 0x00 open .. 0xC8 closed, 0xD2 stop.
// Returns false if not paired, busy, or the radio is not ready.
bool velux_zb_command(uint8_t main0, const char *action);
bool velux_zb_ready(void);

// Last commanded position, 0 = closed .. 100 = open (Home Assistant convention)
uint8_t velux_zb_last_pos(void);

// Persist an estimated position (e.g. where a stop left the shade)
void velux_zb_save_pos(uint8_t ha_pct);

#endif // VELUX_ZB_H
