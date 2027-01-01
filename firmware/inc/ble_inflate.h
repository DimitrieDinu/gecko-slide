// SES V300 (Gecko Slide): RFC 1951 raw Deflate decoder & GSZ1 32-line striped frame container.
// Zero dynamic allocation, strict bounds checks, fits in ~1 KiB stack scratch and ~2.2 KiB Thumb-2 code.
#ifndef BLE_INFLATE_H
#define BLE_INFLATE_H

#include <stdint.h>
#include <stdbool.h>

#define GSZ1_STRIPE_LINES  32u
#define GSZ1_STRIPES       15u                                    // 15 * 32 = 480 panel lines
#define GSZ1_STRIPE_BYTES  (GSZ1_STRIPE_LINES * 58u)              // 1,856 B uncompressed per stripe
#define GSZ1_HDR_BYTES     (12u + GSZ1_STRIPES * 2u)              // 42 B header
#define GSZ1_RAW_FLAG      0x8000u                                // bit 15 of stripe_len: stored raw (1,856 B)

typedef struct {
  uint32_t raw_crc;
  uint16_t len[GSZ1_STRIPES];      // bit 15 = raw copy, bits 0..14 = stored byte length
  uint16_t off[GSZ1_STRIPES];      // byte offset from start of GSZ1 payload
} gsz1_hdr_t;

// Inflate a raw RFC 1951 Deflate block (stored, fixed Huffman, or dynamic Huffman) into out[0..out_cap-1].
// Returns true iff the stream terminates cleanly on a BFINAL block without out-of-bounds access.
bool inflate_block(const uint8_t *in, uint32_t in_len, uint8_t *out, uint32_t out_cap, uint32_t *out_len);

// Validate and parse a 42-byte GSZ1 container header against total stored payload length.
bool gsz1_parse_hdr(const uint8_t hdr[GSZ1_HDR_BYTES], uint32_t total_bytes, gsz1_hdr_t *out);

#endif
