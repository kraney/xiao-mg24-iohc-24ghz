/***************************************************************************//**
 * @file iohc_rail_config.h
 * @brief io-homecontrol 2.4 GHz PHY for the second RAIL instance (velux_zigbee).
 ******************************************************************************/
#ifndef IOHC_RAIL_CONFIG_H
#define IOHC_RAIL_CONFIG_H

#include <stdint.h>
#include "rail_types.h"

#define RADIO_CONFIG_XTAL_FREQUENCY 39000000UL

// Channel 0 = 2425 MHz, 5 = 2450 MHz, 10 = 2475 MHz
extern const RAIL_ChannelConfig_t *iohc_channelConfigs[];

#endif // IOHC_RAIL_CONFIG_H
