/* Host program: encodes blocks with the firmware's htfp_codec.c and prints
 * JSON vectors (input samples + encoded frame) for tests/test_htfp_protocol.py.
 * It also round-trips the frames through the C frame reader. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "htfp_codec.h"

static uint32_t rng = 12345u;
static uint32_t rnd(void) { rng = rng * 1103515245u + 12345u; return rng >> 8; }
static int32_t noise(int32_t amp) { return amp ? (int32_t)(rnd() % (2u * (uint32_t)amp + 1u)) - amp : 0; }

static int reader_ok = 1;

static void emit(const htfp_block_t *b, const char *name, int first)
{
  static uint8_t payload[HTFP_MAX_PAYLOAD], fr[HTFP_MAX_PAYLOAD + HTFP_FRAME_OVERHEAD];
  size_t len = htfp_encode_block(b, payload);
  if (!len) { fprintf(stderr, "encode failed: %s\n", name); exit(1); }
  size_t flen = htfp_frame(HTFP_T_DATA_BLOCK, payload, len, fr);
  /* The C reader must find this frame after garbage bytes. */
  htfp_reader_t r;
  htfp_reader_init(&r);
  const uint8_t junk[] = {0x00, 0xA5, 0xA5, 0x5A, 0xFF, 0xFF, 0x13};
  int got = 0;
  for (size_t i = 0; i < sizeof junk; ++i) got += htfp_reader_push(&r, junk[i]);
  for (size_t i = 0; i < flen; ++i) {
    if (htfp_reader_push(&r, fr[i])) {
      got++;
      if (r.type != HTFP_T_DATA_BLOCK || r.len != len || memcmp(r.payload, payload, len)) reader_ok = 0;
    }
  }
  if (got != 1) reader_ok = 0;

  printf("%s{\"name\":\"%s\",\"seq\":%u,\"t_first_us\":%llu,\"t_last_us\":%llu,\"flags\":%u,\"ad_fs\":%u,",
         first ? "" : ",\n", name, b->seq, (unsigned long long)b->t_first_us,
         (unsigned long long)b->t_last_us, b->flags, b->ad_fs);
  printf("\"channel\":[");
  for (unsigned i = 0; i < b->n; ++i) printf("%s%u", i ? "," : "", b->channel[i]);
  printf("],\"code\":[");
  for (unsigned i = 0; i < b->n; ++i) printf("%s%u", i ? "," : "", b->code[i]);
  printf("],\"iadc\":[");
  for (unsigned i = 0; i < b->n; ++i) printf("%s%u", i ? "," : "", b->iadc[i]);
  printf("],\"frame\":\"");
  for (size_t i = 0; i < flen; ++i) printf("%02x", fr[i]);
  printf("\"}");
}

static void fill(htfp_block_t *b, unsigned n, uint32_t base0, uint32_t base1, int32_t amp, int32_t slope,
                 uint16_t p0, int32_t pamp)
{
  memset(b, 0, sizeof(*b));
  b->n = (uint8_t)n;
  b->t_first_us = 1000000ull + rnd() % 1000u;
  b->t_last_us = b->t_first_us + (uint64_t)(n - 1) * 1667u;
  b->ad_fs = 2;
  for (unsigned i = 0; i < n; ++i) {
    b->channel[i] = (uint8_t)(i & 1u);
    int32_t base = (int32_t)(i & 1u ? base1 : base0) + slope * (int32_t)i;
    int32_t v = base + noise(amp);
    if (v < 0) v = 0;
    if (v > 0xFFFFFF) v = 0xFFFFFF;
    b->code[i] = (uint32_t)v;
    int32_t p = (int32_t)p0 + noise(pamp);
    b->iadc[i] = (uint16_t)(p < 0 ? 0 : (p > 4095 ? 4095 : p));
  }
}

int main(void)
{
  htfp_block_t b;
  printf("[\n");
  fill(&b, 48, 0x800000u + 1200u, 0x800000u - 4000u, 150, 0, 2048, 3);
  b.seq = 1; emit(&b, "quiet", 1);
  fill(&b, 48, 0x800000u, 0x800000u, 2000, 900, 1000, 40);
  b.seq = 2; b.flags = HTFP_BLOCK_FLAG_TIME_SYNC; emit(&b, "ramp", 0);
  fill(&b, 40, 0x100000u, 0xF00000u, 100, 0, 3000, 2);
  b.code[10] = 0x000000u; b.code[11] = 0xFFFFFFu; b.code[20] = 0xFFFFFFu; b.code[21] = 0x000000u;
  b.iadc[5] = 0; b.iadc[6] = 4095;
  b.seq = 3; b.flags = HTFP_BLOCK_FLAG_AD_ERROR | HTFP_BLOCK_FLAG_DROPPED; emit(&b, "rails_and_steps", 0);
  fill(&b, 1, 0x812345u, 0, 0, 0, 77, 0);
  b.seq = 0xFFFF; emit(&b, "single", 0);
  fill(&b, 2, 0x7FFFFFu, 0x800001u, 0, 0, 4095, 0);
  b.seq = 4; emit(&b, "pair", 0);
  fill(&b, 30, 0x800000u, 0x800000u, 0, 0, 1234, 0);
  for (unsigned i = 0; i < 30; ++i) b.channel[i] = (uint8_t)(i % 3u == 0 ? 2 : (i % 3u == 1 ? 0 : 3));
  b.seq = 5; emit(&b, "mixed_channels_constant", 0);
  fill(&b, 48, 0x800000u + 1200u, 0x800000u - 4000u, 150, 0, 2048, 3);
  b.seq = 6; b.flags = HTFP_BLOCK_FLAG_NO_PRESSURE; emit(&b, "no_pressure", 0);
  for (int k = 0; k < 20; ++k) {
    char name[24];
    fill(&b, 1u + rnd() % 48u, rnd() & 0xFFFFFFu, rnd() & 0xFFFFFFu, (int32_t)(rnd() % 200000u),
         (int32_t)(rnd() % 2001u) - 1000, (uint16_t)(rnd() % 4096u), (int32_t)(rnd() % 600u));
    for (unsigned i = 0; i < b.n; ++i) b.channel[i] = (uint8_t)(rnd() & 3u);
    b.seq = (uint16_t)(100 + k);
    snprintf(name, sizeof name, "random_%d", k);
    emit(&b, name, 0);
  }
  printf("\n]\n");
  if (!reader_ok) { fprintf(stderr, "C frame reader mismatch\n"); return 2; }
  return 0;
}
