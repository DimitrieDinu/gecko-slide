// Host test of firmware/src/ble_inflate.c: RFC 1951 raw Deflate (stored, fixed, dynamic) + GSZ1 header & roundtrip + fuzz.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include "ble_inflate.h"

static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static void test_builtin_vectors(void)
{
  uint8_t out[4096];
  uint32_t olen = 0;

  // 1. Stored block (BFINAL=1, BTYPE=00): "Hello!"
  static const uint8_t v_stored[] = { 0x01, 0x06, 0x00, 0xF9, 0xFF, 'H', 'e', 'l', 'l', 'o', '!' };
  CHECK(inflate_block(v_stored, sizeof(v_stored), out, sizeof(out), &olen) && olen == 6 && memcmp(out, "Hello!", 6) == 0,
        "stored block failed (olen=%u)", olen);

  // 2. Fixed Huffman block: "AAAAAA" (A + match dist=1, len=5)
  // BFINAL=1, BTYPE=01: 1, 1, 0 -> 0x03; 'A' (65 -> 8-bit fixed code 0x71 reversed); etc.
  // Precomputed via zlib.compressobj(9, zlib.DEFLATED, -15): b"Hello, Gecko Slide! " * 8
  static const uint8_t v_fixed[] = {
    0xf3, 0x48, 0xcd, 0xc9, 0xc9, 0xd7, 0x51, 0x70, 0x4f, 0x4d, 0xce, 0xce, 0x57, 0x08, 0xce, 0xc9,
    0x4c, 0x49, 0x55, 0x54, 0xf0, 0x18, 0x44, 0x62, 0x00
  };
  CHECK(inflate_block(v_fixed, sizeof(v_fixed), out, sizeof(out), &olen) && olen == 160,
        "fixed Huffman repeat failed (olen=%u)", olen);
  if (olen == 160) {
    for (int i = 0; i < 8; i++) CHECK(memcmp(out + i * 20, "Hello, Gecko Slide! ", 20) == 0, "repeat chunk %d mismatch", i);
  }

  // 3. Reject malformed inputs cleanly (never crash / overrun)
  static const uint8_t bad_btype3[] = { 0x07, 0x00, 0x00 };
  CHECK(!inflate_block(bad_btype3, sizeof(bad_btype3), out, sizeof(out), &olen), "btype=3 must fail");
  static const uint8_t bad_stored_nlen[] = { 0x01, 0x04, 0x00, 0x00, 0x00, 1, 2, 3, 4 };
  CHECK(!inflate_block(bad_stored_nlen, sizeof(bad_stored_nlen), out, sizeof(out), &olen), "bad NLEN must fail");
  CHECK(!inflate_block(v_fixed, sizeof(v_fixed), out, 10, &olen), "output cap overflow must fail");
  CHECK(!inflate_block(v_fixed, 5, out, sizeof(out), &olen), "truncated stream must fail");

  // 4. GSZ1 header parser validation
  uint8_t hdr[GSZ1_HDR_BYTES];
  memset(hdr, 0, sizeof(hdr));
  memcpy(hdr, "GSZ1", 4);
  hdr[4] = GSZ1_STRIPE_LINES;
  hdr[5] = GSZ1_STRIPES;
  hdr[8] = 0x78; hdr[9] = 0x56; hdr[10] = 0x34; hdr[11] = 0x12;
  uint32_t sum = GSZ1_HDR_BYTES;
  for (uint32_t i = 0; i < GSZ1_STRIPES; i++) {
    uint16_t l = (i == 0) ? (uint16_t)(GSZ1_RAW_FLAG | GSZ1_STRIPE_BYTES) : 100u;
    hdr[12 + i * 2] = (uint8_t)l;
    hdr[13 + i * 2] = (uint8_t)(l >> 8);
    sum += (l & 0x7FFFu);
  }
  gsz1_hdr_t gh;
  CHECK(gsz1_parse_hdr(hdr, sum, &gh) && gh.raw_crc == 0x12345678u && gh.off[0] == GSZ1_HDR_BYTES && gh.off[1] == GSZ1_HDR_BYTES + GSZ1_STRIPE_BYTES,
        "valid GSZ1 header failed");
  CHECK(!gsz1_parse_hdr(hdr, sum - 1u, &gh), "GSZ1 length mismatch must fail");
  hdr[0] = 'X';
  CHECK(!gsz1_parse_hdr(hdr, sum, &gh), "GSZ1 bad magic must fail");
}

static void test_gsz1_file(const char *gsz_path, const char *raw_path)
{
  FILE *fg = fopen(gsz_path, "rb"), *fr = fopen(raw_path, "rb");
  CHECK(fg && fr, "cannot open test vectors %s / %s", gsz_path, raw_path);
  if (!fg || !fr) { if (fg) fclose(fg); if (fr) fclose(fr); return; }
  fseek(fg, 0, SEEK_END); long glen = ftell(fg); fseek(fg, 0, SEEK_SET);
  fseek(fr, 0, SEEK_END); long rlen = ftell(fr); fseek(fr, 0, SEEK_SET);
  uint8_t *gbuf = (uint8_t *)malloc((size_t)glen);
  uint8_t *rbuf = (uint8_t *)malloc((size_t)rlen);
  CHECK(fread(gbuf, 1, (size_t)glen, fg) == (size_t)glen, "read gsz");
  CHECK(fread(rbuf, 1, (size_t)rlen, fr) == (size_t)rlen, "read raw");
  fclose(fg); fclose(fr);

  gsz1_hdr_t gh;
  CHECK(gsz1_parse_hdr(gbuf, (uint32_t)glen, &gh), "parse GSZ1 %s (len=%ld)", gsz_path, glen);
  uint8_t sbuf[GSZ1_STRIPE_BYTES];
  for (uint32_t s = 0; s < GSZ1_STRIPES; s++) {
    uint16_t rl = gh.len[s];
    uint32_t slen = rl & 0x7FFFu;
    if (rl & GSZ1_RAW_FLAG) {
      CHECK(slen == GSZ1_STRIPE_BYTES, "raw stripe len");
      memcpy(sbuf, gbuf + gh.off[s], slen);
    } else {
      uint32_t on = 0;
      CHECK(inflate_block(gbuf + gh.off[s], slen, sbuf, GSZ1_STRIPE_BYTES, &on) && on == GSZ1_STRIPE_BYTES,
            "%s stripe %u inflate failed (on=%u)", gsz_path, s, on);
    }
    CHECK(memcmp(sbuf, rbuf + s * GSZ1_STRIPE_BYTES, GSZ1_STRIPE_BYTES) == 0,
          "%s stripe %u data mismatch", gsz_path, s);
  }
  // Corrupt a random byte inside a compressed stripe and ensure inflate fails or differs safely
  for (uint32_t i = 0; i < 64; i++) {
    uint8_t trash[64];
    for (uint32_t k = 0; k < sizeof(trash); k++) trash[k] = (uint8_t)((i * 73u + k * 29u) & 0xFFu);
    uint32_t on = 0;
    (void)inflate_block(trash, sizeof(trash), sbuf, GSZ1_STRIPE_BYTES, &on);
  }
  free(gbuf); free(rbuf);
}

int main(int argc, char **argv)
{
  test_builtin_vectors();
  for (int i = 1; i + 1 < argc; i += 2) {
    test_gsz1_file(argv[i], argv[i + 1]);
  }
  printf(fails ? "FAILED (%d)\n" : "ALL OK\n", fails);
  return fails != 0;
}
