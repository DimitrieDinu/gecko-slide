#!/bin/sh
# Host test of firmware/src/ble_inflate.c (RFC 1951 raw Deflate + GSZ1 roundtrip against real zlib streams).
set -e
cd "$(dirname "$0")"
${CC:-gcc} -O1 -Wall -Wextra -I../../firmware/inc -o inflate_host_test inflate_host_test.c ../../firmware/src/ble_inflate.c

python3 - <<'PY'
import os, struct, zlib, random

FRAME = 27840
STRIPE = 32 * 58

def make_gsz1(raw):
    assert len(raw) == FRAME
    raw_crc = zlib.crc32(raw) & 0xFFFFFFFF
    stripes = []
    lens = []
    for s in range(15):
        blk = raw[s * STRIPE : (s + 1) * STRIPE]
        c = zlib.compressobj(9, zlib.DEFLATED, -15)
        comp = c.compress(blk) + c.flush()
        if len(comp) < STRIPE:
            stripes.append(comp)
            lens.append(len(comp))
        else:
            stripes.append(blk)
            lens.append(0x8000 | STRIPE)
    hdr = b'GSZ1' + bytes([32, 15, 0, 0]) + struct.pack('<I', raw_crc) + struct.pack('<15H', *lens)
    return hdr + b''.join(stripes)

rng = random.Random(42)
# 1. Flat / highly compressible (fixed & dynamic Huffman + long LZ77 runs)
v1 = bytes([0x55] * 8000 + [0x00, 0xFF, 0xAA, 0x55] * 2000 + [0xAA] * 11840)
# 2. Mixed dither-like pattern (dynamic Huffman)
v2 = bytes([(i * 17 ^ (i >> 3)) & 0xFF if (i // 58) % 3 else (0x55 if (i & 1) else 0x00) for i in range(FRAME)])
# 3. High-entropy random noise (triggers GSZ1 raw fallback on incompressible stripes + stored blocks)
v3 = bytes(rng.getrandbits(8) for _ in range(FRAME))

for idx, raw in enumerate([v1, v2, v3], 1):
    open(f"_tmp_raw_{idx}.bin", "wb").write(raw)
    open(f"_tmp_gsz_{idx}.bin", "wb").write(make_gsz1(raw))
PY

./inflate_host_test _tmp_gsz_1.bin _tmp_raw_1.bin _tmp_gsz_2.bin _tmp_raw_2.bin _tmp_gsz_3.bin _tmp_raw_3.bin
rm -f _tmp_gsz_*.bin _tmp_raw_*.bin
