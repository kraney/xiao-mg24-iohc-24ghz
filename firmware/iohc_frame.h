/***************************************************************************//**
 * @file iohc_frame.h
 * @brief io-homecontrol 1-Way frame construction and crypto (2.4 GHz Velux).
 *
 * SPDX-License-Identifier: Apache-2.0
 ******************************************************************************/
#ifndef IOHC_FRAME_H
#define IOHC_FRAME_H

#include <stdint.h>

// Destinations (frame bytes 6..7)
#define IOHC_DST_ALL             0x003FU  // Stage 2 commands
#define IOHC_DST_BLIND           0x007FU  // KLI 312 class (Stage 1; gear-pinhole key transfer)
#define IOHC_DST_SKYLIGHT        0x013FU  // KLI 311 window-opener class
#define IOHC_DST_REGISTER_BLIND  0x02BFU  // KLI 312 Pair-pinhole key transfer ("register me")

uint16_t iohc_crc16_kermit(const uint8_t *data, uint16_t len);
void     iohc_aes128_ecb_encrypt(const uint8_t key[16], const uint8_t in[16], uint8_t out[16]);

// 6-byte 1-Way MAC over the application payload
void     iohc_create_1w_hmac(uint8_t hmac[6], uint16_t seq_num, const uint8_t key[16],
                             const uint8_t *frame_data, uint8_t frame_len);

// Symmetric key wrap/unwrap for 0x30 frames: XOR with AES-128-ECB(transfer_key, addr IV)
void     iohc_crypt_1w_key(const uint8_t transfer_key[16], const uint8_t node_addr[3],
                           const uint8_t in_key[16], uint8_t out_key[16]);

void     iohc_build_header(uint8_t *out, uint8_t ctrl1, uint16_t dst, const uint8_t addr[3]);
uint16_t iohc_finish_frame(uint8_t *out, const uint8_t *appli, uint8_t appli_len,
                           uint16_t seq, const uint8_t key[16]);

void     iohc_build_key_transfer(uint8_t out[34], uint16_t dst, const uint8_t addr[3],
                                 const uint8_t key[16], const uint8_t transfer_key[16],
                                 uint16_t seq);
void     iohc_build_stage1(uint8_t out[30], uint16_t dst, const uint8_t addr[3],
                           const uint8_t key[16], uint16_t seq);
void     iohc_build_stage2(uint8_t out[28], const uint8_t addr[3], const uint8_t key[16],
                           uint16_t seq, uint8_t main0);

#endif // IOHC_FRAME_H
