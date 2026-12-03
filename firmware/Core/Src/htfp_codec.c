#include "htfp_codec.h"

#include <string.h>

uint16_t htfp_crc16(const uint8_t *data, size_t len, uint16_t crc)
{
  for (size_t i = 0; i < len; ++i) {
    crc ^= (uint16_t)((uint16_t)data[i] << 8);
    for (unsigned b = 0; b < 8u; ++b) crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1);
  }
  return crc;
}

size_t htfp_frame(uint8_t type, const uint8_t *payload, size_t len, uint8_t *out)
{
  if (len > HTFP_MAX_PAYLOAD) return 0;
  out[0] = HTFP_SYNC0;
  out[1] = HTFP_SYNC1;
  out[2] = type;
  htfp_put16(out + 3, (uint16_t)len);
  if (len) memcpy(out + 5, payload, len);
  htfp_put16(out + 5 + len, htfp_crc16(out + 2, 3u + len, 0xFFFFu));
  return len + HTFP_FRAME_OVERHEAD;
}

void htfp_reader_init(htfp_reader_t *r)
{
  memset(r, 0, sizeof(*r));
}

/* Drop the first byte of what we have and rescan for a sync pair. */
static void reader_resync(htfp_reader_t *r)
{
  size_t i = 1;
  while (i < r->have && r->buf[i] != HTFP_SYNC0) ++i;
  memmove(r->buf, r->buf + i, r->have - i);
  r->have -= i;
}

int htfp_reader_push(htfp_reader_t *r, uint8_t byte)
{
  if (r->have == 0 && byte != HTFP_SYNC0) return 0;
  if (r->have >= sizeof(r->buf)) { r->rejected++; reader_resync(r); }
  r->buf[r->have++] = byte;
  for (;;) {
    if (r->have >= 2 && r->buf[1] != HTFP_SYNC1) { reader_resync(r); continue; }
    if (r->have < 5) return 0;
    uint16_t len = htfp_get16(r->buf + 3);
    if (len > HTFP_MAX_PAYLOAD) { r->rejected++; reader_resync(r); continue; }
    if (r->have < (size_t)len + HTFP_FRAME_OVERHEAD) return 0;
    uint16_t crc = htfp_get16(r->buf + 5 + len);
    if (crc != htfp_crc16(r->buf + 2, 3u + len, 0xFFFFu)) { r->rejected++; reader_resync(r); continue; }
    r->type = r->buf[2];
    r->len = len;
    r->payload = r->buf + 5;
    r->have = 0; /* The caller reads the frame before pushing the next byte. */
    return 1;
  }
}

/* ---- bit writer (MSB first) ---- */
typedef struct {
  uint8_t *out;
  size_t cap_bits;
  size_t bits;
  int overflow;
} bitw_t;

static void bw_put(bitw_t *w, uint32_t value, unsigned nbits)
{
  while (nbits) {
    if (w->bits >= w->cap_bits) { w->overflow = 1; return; }
    --nbits;
    size_t byte = w->bits >> 3;
    unsigned shift = 7u - (unsigned)(w->bits & 7u);
    if (shift == 7u) w->out[byte] = 0;
    if ((value >> nbits) & 1u) w->out[byte] |= (uint8_t)(1u << shift);
    w->bits++;
  }
}

static void bw_ones(bitw_t *w, unsigned n)
{
  while (n >= 16u) { bw_put(w, 0xFFFFu, 16u); n -= 16u; }
  if (n) bw_put(w, (1u << n) - 1u, n);
}

static inline uint32_t zigzag(int32_t d) { return ((uint32_t)d << 1) ^ (uint32_t)(d >> 31); }

static uint32_t rice_cost(const uint32_t *z, size_t m, unsigned k, unsigned width)
{
  uint32_t bits = 0;
  for (size_t i = 0; i < m; ++i) {
    uint32_t q = z[i] >> k;
    bits += (q < HTFP_RICE_ESCAPE_Q) ? q + 1u + k : HTFP_RICE_ESCAPE_Q + width + 1u;
  }
  return bits;
}

/* values[] at stride: a stream of m values of the given width. */
static void put_stream(bitw_t *w, const uint32_t *values, size_t m, unsigned width)
{
  static uint32_t z[HTFP_BLOCK_MAX_CONV];
  const uint32_t mask = (width >= 32u) ? 0xFFFFFFFFu : ((1u << width) - 1u);
  bw_put(w, values[0] & mask, width);
  if (m < 2) return;
  uint64_t sum = 0;
  for (size_t i = 1; i < m; ++i) {
    z[i - 1] = zigzag((int32_t)((values[i] & mask) - (values[i - 1] & mask)));
    sum += z[i - 1];
  }
  /* Start near log2(mean) and walk to the cheapest k. */
  unsigned k = 0;
  uint64_t mean = sum / (m - 1);
  while (k < width && (1ull << (k + 1)) <= mean) ++k;
  uint32_t best = rice_cost(z, m - 1, k, width);
  for (;;) {
    if (k > 0) {
      uint32_t c = rice_cost(z, m - 1, k - 1, width);
      if (c < best) { best = c; --k; continue; }
    }
    if (k < width) {
      uint32_t c = rice_cost(z, m - 1, k + 1, width);
      if (c < best) { best = c; ++k; continue; }
    }
    break;
  }
  bw_put(w, k, 5u);
  for (size_t i = 0; i < m - 1; ++i) {
    uint32_t q = z[i] >> k;
    if (q < HTFP_RICE_ESCAPE_Q) {
      bw_ones(w, q);
      bw_put(w, 0, 1u);
      if (k) bw_put(w, z[i] & ((1u << k) - 1u), k);
    } else {
      bw_ones(w, HTFP_RICE_ESCAPE_Q);
      bw_put(w, z[i], width + 1u);
    }
  }
}

size_t htfp_encode_block(const htfp_block_t *b, uint8_t *out)
{
  static uint32_t tmp[HTFP_BLOCK_MAX_CONV];
  if (b->n == 0 || b->n > HTFP_BLOCK_MAX_CONV) return 0;
  htfp_put16(out, b->seq);
  htfp_put64(out + 2, b->t_first_us);
  uint64_t span = b->t_last_us - b->t_first_us;
  htfp_put32(out + 10, span > 0xFFFFFFFFull ? 0xFFFFFFFFu : (uint32_t)span);
  out[14] = b->n;
  out[15] = b->flags;
  htfp_put16(out + 16, b->ad_fs);

  bitw_t w = {out + 18, (HTFP_MAX_PAYLOAD - 18u) * 8u, 0, 0};
  for (unsigned i = 0; i < b->n; ++i) bw_put(&w, b->channel[i] & 3u, 2u);
  for (unsigned c = 0; c < HTFP_AD_CHANNELS; ++c) {
    size_t m = 0;
    for (unsigned i = 0; i < b->n; ++i)
      if ((b->channel[i] & 3u) == c) tmp[m++] = b->code[i];
    if (m) put_stream(&w, tmp, m, HTFP_AD_WIDTH);
  }
  if (!(b->flags & HTFP_BLOCK_FLAG_NO_PRESSURE)) {
    for (unsigned i = 0; i < b->n; ++i) tmp[i] = b->iadc[i];
    put_stream(&w, tmp, b->n, HTFP_IADC_WIDTH);
  }
  if (w.overflow) return 0;
  /* Zero the pad bits of the last byte (bw_put zeroes each byte it starts). */
  return 18u + ((w.bits + 7u) >> 3);
}
