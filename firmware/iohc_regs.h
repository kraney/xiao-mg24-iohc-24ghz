/***************************************************************************//**
 * @file iohc_regs.h
 * @brief Direct EFR32xG24 modem / frame-controller registers used to send and
 *        receive io-homecontrol frames (SFD 0x56, no hardware CRC).
 *
 * SPDX-License-Identifier: Apache-2.0
 ******************************************************************************/
#ifndef IOHC_REGS_H
#define IOHC_REGS_H

#include <stdint.h>

// Non-secure aliases. Host tests provide fakes for these (velux_host_stubs.h).
#ifndef VELUX_HOST_TEST
#define REG_FRC_FCD0      (*(volatile uint32_t *)0xB8004108UL)
#define REG_FRC_FCD1      (*(volatile uint32_t *)0xB800410CUL)
#define REG_FRC_FCD2      (*(volatile uint32_t *)0xB8004110UL)
#define REG_FRC_FCD3      (*(volatile uint32_t *)0xB8004114UL)
#define REG_MODEM_CTRL1   (*(volatile uint32_t *)0xB8014050UL)
#define REG_MODEM_SYNC0   (*(volatile uint32_t *)0xB8014078UL)
#define REG_MODEM_SYNC1   (*(volatile uint32_t *)0xB801407CUL)
#define REG_MODEM_TIMING  (*(volatile uint32_t *)0xB8014080UL)
#endif

#endif // IOHC_REGS_H
