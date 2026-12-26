/***************************************************************************//**
 * @file velux_wc.h
 * @brief ZCL Window Covering server for the io-homecontrol blind.
 *
 * SPDX-License-Identifier: Apache-2.0
 ******************************************************************************/
#ifndef VELUX_WC_H
#define VELUX_WC_H

#include <stdint.h>

// Subscribe to Window Covering commands on `endpoint` and restore the last
// commanded position. Call from sl_zigbee_af_main_init_cb() after velux_zb_init().
void velux_wc_init(uint8_t endpoint);

// Full open <-> closed travel time; the motor never reports, so the position
// is estimated from elapsed time and reported along the way.
#define VELUX_WC_TRAVEL_MS   30000UL
#define VELUX_WC_TICK_MS     1000UL

// Set CurrentPositionLiftPercentage (0 = open .. 100 = closed) immediately
void velux_wc_set_lift(uint8_t lift_pct);

// A move command went out: walk the reported position toward lift_pct
void velux_wc_move_to(uint8_t lift_pct);

// A stop went out: freeze at the current estimate and keep it
void velux_wc_stop(void);

#endif // VELUX_WC_H
