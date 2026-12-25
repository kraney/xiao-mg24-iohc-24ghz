/***************************************************************************//**
 * @file iohc_frame.c
 * @brief io-homecontrol 1-Way frame construction and crypto (2.4 GHz Velux):
 *        CRC-16/KERMIT, AES-128, 1-Way MAC, key-transfer wrap/unwrap, and the
 *        key-transfer / Stage 1 / Stage 2 frame builders. Pure C: no radio,
 *        no globals, no I/O, so it can be reused by other firmware (e.g. a
 *        Zigbee multiprotocol build) and tested on a host.
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * 1-Way MAC transformation (iohc_checksum_step / iohc_create_1w_hmac)
 * adapted from rspaargaren/iohomecontrol (Apache-2.0).
 ******************************************************************************/
#include "iohc_frame.h"
#include <string.h>

// CRC-16/KERMIT (poly 0x8408 reflected, init 0x0000)
uint16_t iohc_crc16_kermit(const uint8_t *data, uint16_t len)
{
  uint16_t crc = 0x0000;
  for (uint16_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (int b = 0; b < 8; b++) {
      crc = (uint16_t)((crc >> 1) ^ ((crc & 1) ? 0x8408 : 0));
    }
  }
  return crc;
}

static const uint8_t aes_sbox[256] = {
  0x63,0x7c,0x77,0x7b,0xf2,0x6b,0x6f,0xc5,0x30,0x01,0x67,0x2b,0xfe,0xd7,0xab,0x76,
  0xca,0x82,0xc9,0x7d,0xfa,0x59,0x47,0xf0,0xad,0xd4,0xa2,0xaf,0x9c,0xa4,0x72,0xc0,
  0xb7,0xfd,0x93,0x26,0x36,0x3f,0xf7,0xcc,0x34,0xa5,0xe5,0xf1,0x71,0xd8,0x31,0x15,
  0x04,0xc7,0x23,0xc3,0x18,0x96,0x05,0x9a,0x07,0x12,0x80,0xe2,0xeb,0x27,0xb2,0x75,
  0x09,0x83,0x2c,0x1a,0x1b,0x6e,0x5a,0xa0,0x52,0x3b,0xd6,0xb3,0x29,0xe3,0x2f,0x84,
  0x53,0xd1,0x00,0xed,0x20,0xfc,0xb1,0x5b,0x6a,0xcb,0xbe,0x39,0x4a,0x4c,0x58,0xcf,
  0xd0,0xef,0xaa,0xfb,0x43,0x4d,0x33,0x85,0x45,0xf9,0x02,0x7f,0x50,0x3c,0x9f,0xa8,
  0x51,0xa3,0x40,0x8f,0x92,0x9d,0x38,0xf5,0xbc,0xb6,0xda,0x21,0x10,0xff,0xf3,0xd2,
  0xcd,0x0c,0x13,0xec,0x5f,0x97,0x44,0x17,0xc4,0xa7,0x7e,0x3d,0x64,0x5d,0x19,0x73,
  0x60,0x81,0x4f,0xdc,0x22,0x2a,0x90,0x88,0x46,0xee,0xb8,0x14,0xde,0x5e,0x0b,0xdb,
  0xe0,0x32,0x3a,0x0a,0x49,0x06,0x24,0x5c,0xc2,0xd3,0xac,0x62,0x91,0x95,0xe4,0x79,
  0xe7,0xc8,0x37,0x6d,0x8d,0xd5,0x4e,0xa9,0x6c,0x56,0xf4,0xea,0x65,0x7a,0xae,0x08,
  0xba,0x78,0x25,0x2e,0x1c,0xa6,0xb4,0xc6,0xe8,0xdd,0x74,0x1f,0x4b,0xbd,0x8b,0x8a,
  0x70,0x3e,0xb5,0x66,0x48,0x03,0xf6,0x0e,0x61,0x35,0x57,0xb9,0x86,0xc1,0x1d,0x9e,
  0xe1,0xf8,0x98,0x11,0x69,0xd9,0x8e,0x94,0x9b,0x1e,0x87,0xe9,0xce,0x55,0x28,0xdf,
  0x8c,0xa1,0x89,0x0d,0xbf,0xe6,0x42,0x68,0x41,0x99,0x2d,0x0f,0xb0,0x54,0xbb,0x16
};

static inline uint8_t aes_xtime(uint8_t x)
{
  return (uint8_t)((x << 1) ^ ((x >> 7) * 0x1b));
}

void iohc_aes128_ecb_encrypt(const uint8_t key[16], const uint8_t in[16], uint8_t out[16])
{
  static const uint8_t rcon[11] = {0x00,0x01,0x02,0x04,0x08,0x10,0x20,0x40,0x80,0x1b,0x36};
  uint8_t rk[176];
  memcpy(rk, key, 16);
  for (int i = 4; i < 44; i++) {
    uint8_t t0 = rk[(i - 1) * 4 + 0];
    uint8_t t1 = rk[(i - 1) * 4 + 1];
    uint8_t t2 = rk[(i - 1) * 4 + 2];
    uint8_t t3 = rk[(i - 1) * 4 + 3];
    if ((i & 3) == 0) {
      uint8_t a = aes_sbox[t1], b = aes_sbox[t2], c = aes_sbox[t3], d = aes_sbox[t0];
      t0 = (uint8_t)(a ^ rcon[i >> 2]);
      t1 = b;
      t2 = c;
      t3 = d;
    }
    rk[i * 4 + 0] = rk[(i - 4) * 4 + 0] ^ t0;
    rk[i * 4 + 1] = rk[(i - 4) * 4 + 1] ^ t1;
    rk[i * 4 + 2] = rk[(i - 4) * 4 + 2] ^ t2;
    rk[i * 4 + 3] = rk[(i - 4) * 4 + 3] ^ t3;
  }

  uint8_t s[16];
  memcpy(s, in, 16);
  for (int i = 0; i < 16; i++) s[i] ^= rk[i];
  for (int round = 1; round <= 10; round++) {
    for (int i = 0; i < 16; i++) s[i] = aes_sbox[s[i]];
    uint8_t t[16];
    for (int r = 0; r < 4; r++) {
      for (int c = 0; c < 4; c++) {
        t[r + 4 * c] = s[r + 4 * ((c + r) & 3)];
      }
    }
    memcpy(s, t, 16);
    if (round != 10) {
      for (int c = 0; c < 4; c++) {
        uint8_t *col = &s[4 * c];
        uint8_t a0 = col[0], a1 = col[1], a2 = col[2], a3 = col[3];
        col[0] = (uint8_t)(aes_xtime(a0) ^ (aes_xtime(a1) ^ a1) ^ a2 ^ a3);
        col[1] = (uint8_t)(a0 ^ aes_xtime(a1) ^ (aes_xtime(a2) ^ a2) ^ a3);
        col[2] = (uint8_t)(a0 ^ a1 ^ aes_xtime(a2) ^ (aes_xtime(a3) ^ a3));
        col[3] = (uint8_t)((aes_xtime(a0) ^ a0) ^ a1 ^ a2 ^ aes_xtime(a3));
      }
    }
    for (int i = 0; i < 16; i++) s[i] ^= rk[round * 16 + i];
  }
  memcpy(out, s, 16);
}

static void iohc_checksum_step(uint8_t frame_byte, uint8_t *chk1, uint8_t *chk2)
{
  uint8_t tmp = (uint8_t)(frame_byte ^ *chk2);
  uint8_t loc = (uint8_t)(((*chk1 & 0x7f) << 1) & 0xff);
  if (tmp >= 0x80) loc |= 1;
  if ((*chk1 & 0x80) == 0) {
    *chk1 = loc;
    *chk2 = (uint8_t)((tmp << 1) & 0xff);
  } else {
    *chk1 = (uint8_t)(loc ^ 0x55);
    *chk2 = (uint8_t)(((tmp << 1) ^ 0x5b) & 0xff);
  }
}

void iohc_create_1w_hmac(uint8_t hmac[6], uint16_t seq_num, const uint8_t key[16],
                         const uint8_t *frame_data, uint8_t frame_len)
{
  uint8_t iv[16], out[16];
  memset(iv, 0, 16);
  uint8_t c1 = 0, c2 = 0;
  for (uint8_t i = 0; i < frame_len; i++) {
    iohc_checksum_step(frame_data[i], &c1, &c2);
    if (i < 8) iv[i] = frame_data[i];
  }
  for (uint8_t j = frame_len; j < 8; j++) {
    iv[j] = 0x55;
  }
  iv[8]  = c1;
  iv[9]  = c2;
  iv[10] = (uint8_t)((seq_num >> 8) & 0xFF);
  iv[11] = (uint8_t)(seq_num & 0xFF);
  iv[12] = iv[13] = iv[14] = iv[15] = 0x55;
  iohc_aes128_ecb_encrypt(key, iv, out);
  memcpy(hmac, out, 6);
}

// Symmetric 1-Way key wrap/unwrap: XORs in_key with AES-128-ECB(transfer_key, addr_iv)
// to encrypt a device key for TX 0x30 frames or decrypt an incoming RX 0x30 frame.
void iohc_crypt_1w_key(const uint8_t transfer_key[16], const uint8_t node_addr[3],
                       const uint8_t in_key[16], uint8_t out_key[16])
{
  uint8_t iv[16], ks[16];
  for (int i = 0; i < 15; i += 3) {
    iv[i + 0] = node_addr[0];
    iv[i + 1] = node_addr[1];
    iv[i + 2] = node_addr[2];
  }
  iv[15] = node_addr[0];
  iohc_aes128_ecb_encrypt(transfer_key, iv, ks);
  for (int i = 0; i < 16; i++) {
    out_key[i] = (uint8_t)(in_key[i] ^ ks[i]);
  }
}

// Common 1-Way frame header: 01 69 6f <ctrl1> 20 00 <dst 2B> <src 3B>
void iohc_build_header(uint8_t *out, uint8_t ctrl1, uint16_t dst, const uint8_t addr[3])
{
  out[0] = 0x01;
  out[1] = 0x69;
  out[2] = 0x6f;
  out[3] = ctrl1;
  out[4] = 0x20;
  out[5] = 0x00;
  out[6] = (uint8_t)(dst >> 8);
  out[7] = (uint8_t)(dst & 0xFF);
  memcpy(&out[8], addr, 3);
}

// Append appli payload, sequence, 6-byte MAC and CRC; returns total length
uint16_t iohc_finish_frame(uint8_t *out, const uint8_t *appli, uint8_t appli_len,
                           uint16_t seq, const uint8_t key[16])
{
  uint16_t i = 11;
  memcpy(&out[i], appli, appli_len);
  i += appli_len;
  out[i++] = (uint8_t)(seq >> 8);
  out[i++] = (uint8_t)(seq & 0xFF);
  iohc_create_1w_hmac(&out[i], seq, key, appli, appli_len);
  i += 6;
  uint16_t crc = iohc_crc16_kermit(out, i);
  out[i++] = (uint8_t)(crc & 0xFF);
  out[i++] = (uint8_t)(crc >> 8);
  return i;
}

// 34-byte 1-Way key transfer (cmd 0x30). dst selects its meaning: the
// actuator class from an already-paired remote opens the learn window;
// IOHC_DST_REGISTER_BLIND from a new controller registers it.
void iohc_build_key_transfer(uint8_t out[34], uint16_t dst, const uint8_t addr[3],
                             const uint8_t key[16], const uint8_t transfer_key[16],
                             uint16_t seq)
{
  iohc_build_header(out, 0xfc, dst, addr);
  out[11] = 0x30;
  iohc_crypt_1w_key(transfer_key, addr, key, &out[12]);
  out[28] = 0x01;   // Manufacturer ID: 0x01 (VELUX)
  out[29] = 0x01;
  out[30] = (uint8_t)(seq >> 8);
  out[31] = (uint8_t)(seq & 0xFF);
  uint16_t crc = iohc_crc16_kermit(out, 32);
  out[32] = (uint8_t)(crc & 0xFF);
  out[33] = (uint8_t)(crc >> 8);
}

// Stage 1: 30-byte non-LPM pre-command (byte 17 is always 0xC8), sent to the
// actuator class (IOHC_DST_BLIND / IOHC_DST_SKYLIGHT)
void iohc_build_stage1(uint8_t out[30], uint16_t dst, const uint8_t addr[3],
                       const uint8_t key[16], uint16_t seq)
{
  static const uint8_t appli[9] = { 0x00, 0x01, 0x61, 0xd4, 0x00, 0x80, 0xc8, 0x00, 0x00 };
  iohc_build_header(out, 0xf8, dst, addr);
  iohc_finish_frame(out, appli, sizeof(appli), seq, key);
}

// Stage 2: 28-byte LPM command carrying the target position / action
// (open 0x00, close 0xC8, stop 0xD2, position 0x01..0xC7)
void iohc_build_stage2(uint8_t out[28], const uint8_t addr[3], const uint8_t key[16],
                       uint16_t seq, uint8_t main0)
{
  const uint8_t appli[7] = { 0x00, 0x01, 0x61, main0, 0x00, 0x00, 0x00 };
  iohc_build_header(out, 0xf6, IOHC_DST_ALL, addr);
  iohc_finish_frame(out, appli, sizeof(appli), seq, key);
}
