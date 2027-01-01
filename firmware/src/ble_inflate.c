// SES V300 (Gecko Slide): RFC 1951 raw Deflate decoder & GSZ1 header parser.
#include <string.h>
#include "ble_inflate.h"

#define HUFF_MAXBITS 15
#define MAX_LIT      288
#define MAX_DIST     32

typedef struct {
  const uint8_t *p;
  uint32_t len;
  uint32_t pos;
  uint32_t buf;
  uint8_t  bits;
  bool     err;
} bitr_t;

typedef struct {
  uint16_t count[HUFF_MAXBITS + 1];
  uint16_t symbol[MAX_LIT];
} huff_lit_t;

typedef struct {
  uint16_t count[HUFF_MAXBITS + 1];
  uint16_t symbol[MAX_DIST];
} huff_dist_t;

static uint32_t get_bits(bitr_t *r, uint8_t n)
{
  while (r->bits < n) {
    if (r->pos >= r->len) { r->err = true; return 0u; }
    r->buf |= ((uint32_t)r->p[r->pos++]) << r->bits;
    r->bits = (uint8_t)(r->bits + 8u);
  }
  uint32_t v = r->buf & ((1u << n) - 1u);
  r->buf >>= n;
  r->bits = (uint8_t)(r->bits - n);
  return v;
}

static void align_byte(bitr_t *r)
{
  uint8_t drop = r->bits & 7u;
  r->buf >>= drop;
  r->bits = (uint8_t)(r->bits - drop);
  uint32_t whole = (uint32_t)(r->bits >> 3);
  if (whole <= r->pos) r->pos -= whole;
  r->buf = 0u;
  r->bits = 0u;
}

static bool huff_build(uint16_t *count, uint16_t *symbol, const uint8_t *lengths, int n, int max_sym)
{
  if (n > max_sym) return false;
  memset(count, 0, (HUFF_MAXBITS + 1) * sizeof(uint16_t));
  for (int i = 0; i < n; i++) {
    if (lengths[i] > HUFF_MAXBITS) return false;
    count[lengths[i]]++;
  }
  if (count[0] == (uint16_t)n) return true;   // all-zero table (allowed for distance table)

  int left = 1;
  for (int len = 1; len <= HUFF_MAXBITS; len++) {
    left <<= 1;
    left -= (int)count[len];
    if (left < 0) return false;               // over-subscribed tree
  }

  uint16_t offs[HUFF_MAXBITS + 1];
  offs[1] = 0u;
  for (int len = 1; len < HUFF_MAXBITS; len++) {
    offs[len + 1] = (uint16_t)(offs[len] + count[len]);
  }
  for (int i = 0; i < n; i++) {
    if (lengths[i] != 0u) symbol[offs[lengths[i]]++] = (uint16_t)i;
  }
  return true;
}

static int huff_decode(bitr_t *r, const uint16_t *count, const uint16_t *symbol)
{
  int code = 0, first = 0, index = 0;
  for (int len = 1; len <= HUFF_MAXBITS; len++) {
    code |= (int)get_bits(r, 1u);
    if (r->err) return -1;
    int c = (int)count[len];
    if (code - c < first) return (int)symbol[index + (code - first)];
    index += c;
    first = (first + c) << 1;
    code <<= 1;
  }
  r->err = true;
  return -1;
}

static bool decode_codes(bitr_t *r, const huff_lit_t *lt, const huff_dist_t *dt,
                         uint8_t *out, uint32_t out_cap, uint32_t *opos)
{
  static const uint16_t lbase[29] = {
    3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31,
    35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258
  };
  static const uint8_t lext[29] = {
    0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2,
    3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0
  };
  static const uint16_t dbase[30] = {
    1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193,
    257, 385, 513, 769, 1025, 1537, 2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577
  };
  static const uint8_t dext[30] = {
    0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6,
    7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13
  };

  for (;;) {
    int sym = huff_decode(r, lt->count, lt->symbol);
    if (sym < 0 || r->err) return false;
    if (sym < 256) {
      if (*opos >= out_cap) return false;
      out[(*opos)++] = (uint8_t)sym;
    } else if (sym == 256) {
      return true;
    } else {
      sym -= 257;
      if (sym >= 29) return false;
      uint32_t mlen = (uint32_t)lbase[sym] + (lext[sym] ? get_bits(r, lext[sym]) : 0u);
      int dsym = huff_decode(r, dt->count, dt->symbol);
      if (dsym < 0 || dsym >= 30 || r->err) return false;
      uint32_t dist = (uint32_t)dbase[dsym] + (dext[dsym] ? get_bits(r, dext[dsym]) : 0u);
      if (r->err || dist == 0u || dist > *opos || *opos + mlen > out_cap) return false;
      uint32_t op = *opos;
      for (uint32_t k = 0; k < mlen; k++) out[op + k] = out[op - dist + k];
      *opos = op + mlen;
    }
  }
}

bool inflate_block(const uint8_t *in, uint32_t in_len, uint8_t *out, uint32_t out_cap, uint32_t *out_len)
{
  if (!in || !out) return false;
  bitr_t r;
  r.p = in; r.len = in_len; r.pos = 0u; r.buf = 0u; r.bits = 0u; r.err = false;
  uint32_t opos = 0u;
  uint32_t bfinal = 0u;

  huff_lit_t lt;
  huff_dist_t dt;
  uint8_t lengths[286 + 30];

  do {
    bfinal = get_bits(&r, 1u);
    uint32_t btype = get_bits(&r, 2u);
    if (r.err) return false;

    if (btype == 0u) {
      // Stored (uncompressed) block
      align_byte(&r);
      if (r.pos + 4u > r.len) return false;
      uint16_t blen = (uint16_t)(r.p[r.pos] | ((uint16_t)r.p[r.pos + 1u] << 8));
      uint16_t nlen = (uint16_t)(r.p[r.pos + 2u] | ((uint16_t)r.p[r.pos + 3u] << 8));
      r.pos += 4u;
      if ((uint16_t)(blen ^ 0xFFFFu) != nlen) return false;
      if (r.pos + blen > r.len || opos + blen > out_cap) return false;
      memcpy(out + opos, r.p + r.pos, blen);
      r.pos += blen;
      opos += blen;
    } else if (btype == 1u) {
      // Fixed Huffman block
      for (int i = 0; i < 144; i++) lengths[i] = 8u;
      for (int i = 144; i < 256; i++) lengths[i] = 9u;
      for (int i = 256; i < 280; i++) lengths[i] = 7u;
      for (int i = 280; i < 288; i++) lengths[i] = 8u;
      if (!huff_build(lt.count, lt.symbol, lengths, 288, MAX_LIT)) return false;
      for (int i = 0; i < 30; i++) lengths[i] = 5u;
      if (!huff_build(dt.count, dt.symbol, lengths, 30, MAX_DIST)) return false;
      if (!decode_codes(&r, &lt, &dt, out, out_cap, &opos)) return false;
    } else if (btype == 2u) {
      // Dynamic Huffman block
      static const uint8_t order[19] = {
        16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15
      };
      uint32_t hlit = get_bits(&r, 5u) + 257u;
      uint32_t hdist = get_bits(&r, 5u) + 1u;
      uint32_t hclen = get_bits(&r, 4u) + 4u;
      if (r.err || hlit > 286u || hdist > 30u || hclen > 19u) return false;

      uint8_t cl_lens[19];
      memset(cl_lens, 0, sizeof(cl_lens));
      for (uint32_t i = 0; i < hclen; i++) cl_lens[order[i]] = (uint8_t)get_bits(&r, 3u);
      if (r.err) return false;
      if (!huff_build(dt.count, dt.symbol, cl_lens, 19, MAX_DIST)) return false;

      uint32_t ntot = hlit + hdist;
      uint32_t idx = 0u;
      while (idx < ntot) {
        int sym = huff_decode(&r, dt.count, dt.symbol);
        if (sym < 0 || r.err) return false;
        if (sym < 16) {
          lengths[idx++] = (uint8_t)sym;
        } else {
          uint8_t val = 0u;
          uint32_t rep = 0u;
          if (sym == 16) {
            if (idx == 0u) return false;
            val = lengths[idx - 1u];
            rep = 3u + get_bits(&r, 2u);
          } else if (sym == 17) {
            rep = 3u + get_bits(&r, 3u);
          } else if (sym == 18) {
            rep = 11u + get_bits(&r, 7u);
          } else {
            return false;
          }
          if (r.err || idx + rep > ntot) return false;
          while (rep--) lengths[idx++] = val;
        }
      }
      if (lengths[256] == 0u) return false;
      if (!huff_build(lt.count, lt.symbol, lengths, (int)hlit, MAX_LIT)) return false;
      if (!huff_build(dt.count, dt.symbol, lengths + hlit, (int)hdist, MAX_DIST)) return false;
      if (!decode_codes(&r, &lt, &dt, out, out_cap, &opos)) return false;
    } else {
      return false;
    }
  } while (!bfinal);

  if (out_len) *out_len = opos;
  return true;
}

bool gsz1_parse_hdr(const uint8_t hdr[GSZ1_HDR_BYTES], uint32_t total_bytes, gsz1_hdr_t *out)
{
  if (!hdr || !out || total_bytes < GSZ1_HDR_BYTES) return false;
  if (memcmp(hdr, "GSZ1", 4) != 0) return false;
  if (hdr[4] != GSZ1_STRIPE_LINES || hdr[5] != GSZ1_STRIPES) return false;
  if (hdr[6] != 0u || hdr[7] != 0u) return false;

  out->raw_crc = (uint32_t)hdr[8] | ((uint32_t)hdr[9] << 8) | ((uint32_t)hdr[10] << 16) | ((uint32_t)hdr[11] << 24);
  uint32_t off = GSZ1_HDR_BYTES;
  for (uint32_t i = 0; i < GSZ1_STRIPES; i++) {
    uint16_t raw_len = (uint16_t)(hdr[12u + i * 2u] | ((uint16_t)hdr[13u + i * 2u] << 8));
    uint16_t n = (uint16_t)(raw_len & 0x7FFFu);
    if (n == 0u || n > GSZ1_STRIPE_BYTES) return false;
    if ((raw_len & GSZ1_RAW_FLAG) && n != GSZ1_STRIPE_BYTES) return false;
    if (off > 0xFFFFu || off + n > total_bytes) return false;
    out->off[i] = (uint16_t)off;
    out->len[i] = raw_len;
    off += n;
  }
  return off == total_bytes;
}
