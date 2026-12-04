/* HTFP link framing and sample-block compression (docs/link-protocol.md).
 * Pure C, no HAL: the same file builds on the board and in host tests. */
#ifndef HTFP_CODEC_H
#define HTFP_CODEC_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define HTFP_PROTOCOL_VERSION 2u
#define HTFP_SYNC0 0xA5u
#define HTFP_SYNC1 0x5Au
#define HTFP_FRAME_OVERHEAD 7u /* sync 2, type 1, len 2, crc 2 */
#define HTFP_MAX_PAYLOAD 512u

enum {
  HTFP_T_DATA_BLOCK = 0x01,
  HTFP_T_STATUS = 0x02,
  HTFP_T_ACK = 0x03,
  HTFP_T_HELLO = 0x04,
  HTFP_T_COMMAND = 0x81,
  HTFP_T_TIME_SYNC = 0x82,
  HTFP_T_CONFIG = 0x83,
};

#define HTFP_BLOCK_MAX_CONV 48u
#define HTFP_AD_CHANNELS 4u
#define HTFP_AD_WIDTH 24u
#define HTFP_IADC_WIDTH 12u
#define HTFP_RICE_ESCAPE_Q 16u

#define HTFP_BLOCK_FLAG_AD_ERROR 0x01u
#define HTFP_BLOCK_FLAG_DROPPED 0x02u
#define HTFP_BLOCK_FLAG_TIME_SYNC 0x04u
#define HTFP_BLOCK_FLAG_NO_PRESSURE 0x08u /* the pressure stream is left out */
/* Which channel's conversions had the AD7193 ERR bit (fw 2.1+); AD_ERROR is
 * still set whenever either is. */
#define HTFP_BLOCK_FLAG_AD_ERROR_CH0 0x10u
#define HTFP_BLOCK_FLAG_AD_ERROR_CH1 0x20u

uint16_t htfp_crc16(const uint8_t *data, size_t len, uint16_t crc);

/* Wrap a payload: writes HTFP_FRAME_OVERHEAD + len bytes to out (which must
 * have room). Returns the frame length, or 0 if len is too large. */
size_t htfp_frame(uint8_t type, const uint8_t *payload, size_t len, uint8_t *out);

/* Incremental frame reader. Feed bytes; when htfp_reader_push returns 1 a
 * complete, CRC-checked frame is in r->type / r->payload / r->len. */
typedef struct {
  uint8_t buf[HTFP_MAX_PAYLOAD + 5u];
  size_t have;
  uint8_t type;
  uint16_t len;
  const uint8_t *payload;
  uint32_t rejected;
} htfp_reader_t;
void htfp_reader_init(htfp_reader_t *r);
int htfp_reader_push(htfp_reader_t *r, uint8_t byte);

/* One block of AD7193 conversions, filled as they arrive. */
typedef struct {
  uint64_t t_first_us;
  uint64_t t_last_us;
  uint16_t seq;
  uint16_t ad_fs;
  uint8_t n;
  uint8_t flags;
  uint8_t channel[HTFP_BLOCK_MAX_CONV];
  uint32_t code[HTFP_BLOCK_MAX_CONV];  /* AD7193 raw 24-bit */
  uint16_t iadc[HTFP_BLOCK_MAX_CONV];  /* STM32 ADC 12-bit at the same time */
} htfp_block_t;

/* Encode a DATA_BLOCK payload into out (HTFP_MAX_PAYLOAD bytes). Returns the
 * payload length, or 0 on an empty or invalid block. */
size_t htfp_encode_block(const htfp_block_t *b, uint8_t *out);

/* Little-endian helpers shared by the firmware's other payloads. */
static inline void htfp_put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static inline void htfp_put32(uint8_t *p, uint32_t v) {
  htfp_put16(p, (uint16_t)v);
  htfp_put16(p + 2, (uint16_t)(v >> 16));
}
static inline void htfp_put64(uint8_t *p, uint64_t v) {
  htfp_put32(p, (uint32_t)v);
  htfp_put32(p + 4, (uint32_t)(v >> 32));
}
static inline uint16_t htfp_get16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static inline uint32_t htfp_get32(const uint8_t *p) {
  return (uint32_t)htfp_get16(p) | ((uint32_t)htfp_get16(p + 2) << 16);
}
static inline uint64_t htfp_get64(const uint8_t *p) {
  return (uint64_t)htfp_get32(p) | ((uint64_t)htfp_get32(p + 4) << 32);
}

#ifdef __cplusplus
}
#endif
#endif
