/***************************************************************************//**
 * @file app_common.h
 * @brief velux_zigbee stand-in for RAILtest's app_common.h.
 *
 * iohc_tx.c was written against RAILtest and reads a handful of RAILtest
 * globals. In the Zigbee build they belong to the second RAIL instance and are
 * defined in iohc_dmp.c.
 *
 * SPDX-License-Identifier: Apache-2.0
 ******************************************************************************/
#ifndef APP_COMMON_H
#define APP_COMMON_H

#include <stdbool.h>
#include <stdint.h>
#include "rail.h"

typedef struct {
  uint32_t userTx;       // RAIL_EVENT_TX_PACKET_SENT count
} Counters_t;

extern RAIL_Handle_t     railHandle;      // the io-homecontrol RAIL instance
extern RAIL_DataConfig_t railDataConfig;
extern bool              rxFifoManual;
extern volatile Counters_t counters;
extern volatile uint32_t failPackets;     // aborted / blocked / underflow / missed

#endif // APP_COMMON_H
