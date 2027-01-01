// Host test of ble_up.c (SLD2 dynamic sector pool + GSZ1 compressed uploads + 0x26 single-slot delete).
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include "ble_up.h"
#include "ble_diag.h"
#include "ble_flash.h"
#include "ble_inflate.h"
#include "ble_slide.h"
#include "ble_panel.h"
#include "ble_ota.h"

bool ota_erase_meta(void) { return true; }
bool ota_erase_page(uint32_t p) { (void)p; return true; }
bool ota_write_page(uint32_t o, const uint8_t *d) { (void)o; (void)d; return true; }
bool ota_commit(uint32_t t, uint32_t c) { (void)t; (void)c; return true; }
void slide_rescan(void) {}
bool slide_scanning(void) { return false; }
bool panel_busy(void) { return false; }
bool slide_flash_busy(void) { return false; }
bool panel_flash_busy(void) { return false; }

volatile ble_diag_t g_diag;
volatile fl_result_t fl_res;
volatile bool fl_done;
static uint8_t mem[FL_MAX_SIZE];
static uint32_t lo, hi;
static int deny_pct;
static unsigned rnd(void);
static uint32_t g_fl_size = 0x40000u;

uint32_t fl_size(void)         { return g_fl_size; }
uint8_t  fl_data_sectors(void) { return (uint8_t)(g_fl_size / FL_SECTOR - 2u); }
uint8_t  fl_slots(void)        { return FL_MAX_SLOTS; }
uint32_t fl_test_lo(void)      { return g_fl_size - 2u * FL_SECTOR; }
uint32_t fl_test_end(void)     { return g_fl_size - 2u * FL_SECTOR; }
uint32_t fl_cfg_a(void)        { return g_fl_size - 2u * FL_SECTOR; }
uint32_t fl_cfg_b(void)        { return g_fl_size - FL_SECTOR; }

// Minimal SLD2 pool model matching ble_slide.c
static slot_info_t g_slots[FL_MAX_SLOTS + 1];
static uint8_t g_used[FL_MAX_DATA_SECS];
static uint32_t g_gen;

static void rebuild_used(void)
{
  memset(g_used, 0, sizeof(g_used));
  for (uint8_t s = 1; s <= FL_MAX_SLOTS; s++) {
    if (!g_slots[s].valid) continue;
    for (uint8_t k = 0; k < g_slots[s].num_sectors; k++) g_used[g_slots[s].sectors[k]] = 1;
  }
}
static void reset_pool(void)
{
  memset(g_slots, 0, sizeof(g_slots));
  memset(g_used, 0, sizeof(g_used));
  g_gen = 0;
}
const slot_info_t *slide_slot(uint8_t s) { return &g_slots[s <= FL_MAX_SLOTS ? s : 0]; }
uint32_t slide_next_gen(void) { return ++g_gen; }
uint8_t slide_free_sectors(void)
{
  uint8_t n = fl_data_sectors(), u = 0;
  for (uint8_t i = 0; i < n; i++) if (g_used[i]) u++;
  return (uint8_t)(n - u);
}
bool slide_plan_alloc(uint8_t slot, uint8_t need, uint8_t out_secs[FL_SLD_MAX_SECS], bool *atomic)
{
  uint8_t n = fl_data_sectors(), got = 0;
  memset(out_secs, 0xFF, FL_SLD_MAX_SECS);
  for (uint8_t i = 0; i < n && got < need; i++) if (!g_used[i]) out_secs[got++] = i;
  if (got == need) { if (atomic) *atomic = true; return true; }
  if (g_slots[slot].valid && (uint32_t)got + g_slots[slot].num_sectors >= need) {
    for (uint8_t k = 0; k < g_slots[slot].num_sectors && got < need; k++) out_secs[got++] = g_slots[slot].sectors[k];
    if (atomic) *atomic = false;
    return true;
  }
  return false;
}
void slide_commit_slot(uint8_t slot, const slot_info_t *info) { g_slots[slot] = *info; rebuild_used(); }
void slide_remove_slot(uint8_t slot) { memset(&g_slots[slot], 0, sizeof(g_slots[slot])); rebuild_used(); }

void fl_init(void) { memset(mem, 0xFF, sizeof(mem)); lo = FL_TEST_LO; hi = FL_TEST_END; }
bool fl_busy(void) { return false; }
void fl_poll(void) {}
void fl_set_range(uint32_t l, uint32_t h) { lo = l; hi = h; }
bool fl_start_info(void) { return true; }
bool fl_start_erase(uint32_t a)
{
  if ((int)(rnd() % 100) < deny_pct) return false;
  if (a < lo || a >= hi || (a & 4095)) { printf("ERASE OUT OF RANGE %x\n", a); exit(9); }
  memset(mem + a, 0xFF, 4096); fl_res.result = 0; fl_done = true; return true;
}
bool fl_start_program(uint32_t a, const uint8_t *d)
{
  if ((int)(rnd() % 100) < deny_pct) return false;
  if (a < lo || a >= hi) { printf("PROG OUT OF RANGE %x\n", a); exit(9); }
  for (int i = 0; i < 256; i++) { if (mem[a + i] != 0xFF) { printf("PROG ON NON-BLANK %x\n", a + i); exit(9); } }
  memcpy(mem + a, d, 256); fl_res.result = 0; fl_done = true; return true;
}
bool fl_start_scan(uint32_t a) { (void)a; return true; }
bool fl_read_page(uint32_t a, uint8_t *b, uint32_t n)
{
  if ((int)(rnd() % 100) < deny_pct) return false;
  memcpy(b, mem + a, n); return true;
}
uint32_t ll_free_us(void) { return 100000; }

static uint8_t nq[64][20]; static uint8_t nl[64]; static int nh, nt;
bool att_notify(const uint8_t *d, uint8_t len) { memcpy(nq[nt % 64], d, len); nl[nt % 64] = len; nt++; return true; }
static unsigned rnd(void) { return (unsigned)rand(); }

static int send_upload(uint8_t slot, uint8_t codec, const uint8_t *img, uint32_t total, int p_loss_chunk, bool keep_flash)
{
  uint32_t want = up_crc32(0, img, total);
  if (!keep_flash) { reset_pool(); up_reset(); }
  nh = nt = 0;
  deny_pct = 25;
  uint8_t b[8] = { 0x10, 1, (uint8_t)total, (uint8_t)(total >> 8), (uint8_t)(total >> 16), (uint8_t)(total >> 24), slot, codec };
  up_write(b, codec ? 8 : 7);
  for (int i = 0; i < 100000 && nt == 0; i++) up_poll();
  if (nt == 0 || nq[0][0] != 0x90 || nq[0][1] != 0) return 10 + (nt ? nq[0][1] : 99);
  nh = nt;
  uint32_t pages = (total + 255) / 256, base = 0, sent = 0;
  int guard = 0, ends = 0;
  while (guard++ < 300000) {
    while (sent < pages && sent < base + 4) {
      uint32_t n = total - sent * 256; if (n > 256) n = 256; uint32_t ch = (n + 15) / 16;
      for (uint32_t k = 0; k < ch; k++) {
        if ((int)(rnd() % 100) < p_loss_chunk) continue;
        uint8_t m[19]; uint32_t idx = sent * 16 + k; m[0] = 0x11; m[1] = (uint8_t)idx; m[2] = (uint8_t)(idx >> 8);
        memset(m + 3, 0, 16); uint32_t cn = total - idx * 16; if (cn > 16) cn = 16; memcpy(m + 3, img + idx * 16, cn);
        up_write(m, 19);
      }
      uint8_t pg[3] = { 0x12, (uint8_t)sent, (uint8_t)(sent >> 8) }; up_write(pg, 3); sent++;
    }
    up_poll();
    bool progressed = false;
    while (nh < nt) {
      uint8_t *r = nq[nh % 64]; nh++;
      if (r[0] == 0x92 && r[3] == 0) { uint32_t p = r[1] | (r[2] << 8); if (p == base) { base++; progressed = true; } }
      else if (r[0] == 0x92 && r[3] == 1) { uint32_t e = r[4] | (r[5] << 8); base = e; sent = e; progressed = true; }
      else if (r[0] == 0x92 && r[3] == 2) { return 4; }
      else if (r[0] == 0x93) {
        uint32_t p = r[1] | (r[2] << 8); uint16_t mask = (uint16_t)(r[3] | (r[4] << 8));
        uint32_t n = total - p * 256; if (n > 256) n = 256; uint32_t ch = (n + 15) / 16;
        for (uint32_t k = 0; k < ch; k++) if (!(mask >> k & 1)) {
          uint8_t m[19]; uint32_t idx = p * 16 + k; m[0] = 0x11; m[1] = (uint8_t)idx; m[2] = (uint8_t)(idx >> 8);
          memset(m + 3, 0, 16); uint32_t cn = total - idx * 16; if (cn > 16) cn = 16; memcpy(m + 3, img + idx * 16, cn);
          up_write(m, 19);
        }
        uint8_t pg[3] = { 0x12, (uint8_t)p, (uint8_t)(p >> 8) }; up_write(pg, 3);
      } else if (r[0] == 0x94) {
        uint32_t crc = r[2] | (r[3] << 8) | (r[4] << 16) | ((uint32_t)r[5] << 24);
        if (r[1] != 0 || crc != want) return 3;
        const slot_info_t *si = slide_slot(slot);
        if (!si->valid || si->total != total || si->crc != want || si->codec != codec) return 5;
        if (memcmp(mem + (uint32_t)si->sectors[0] * FL_SECTOR, "SLD2", 4) != 0) return 8;
        // Verify every payload byte via non-contiguous sector_list
        for (uint32_t o = 0; o < total; o++) {
          if (mem[sld2_payload_addr(si->sectors, o)] != img[o]) return 6;
        }
        // Verify via 0x24 command
        nh = nt; uint8_t vv[2] = { 0x24, slot }; up_write(vv, 2);
        for (int i = 0; i < 100000 && nh == nt; i++) up_poll();
        if (nh == nt || nq[nh % 64][0] != 0xA4 || nq[nh % 64][2] != 0) return 7;
        return 0;
      }
    }
    if (base >= pages) { if (!ends++ || guard % 50 == 0) { uint8_t e = 0x13; up_write(&e, 1); } continue; }
    if (!progressed && sent >= base + 4) { uint8_t pg[3] = { 0x12, (uint8_t)base, (uint8_t)(base >> 8) }; up_write(pg, 3); }
  }
  return 2;
}

int main(void)
{
  int bad = 0;
  static uint8_t img[FL_SLD_MAX_BYTES + 64];

  // 1. Raw upload across various sizes, losses, and slots (including slot 31)
  uint32_t sizes[] = { 1, 17, 255, 256, 3840, 3841, 4096, 12000, 27840, FL_SLD_MAX_BYTES };
  for (unsigned s = 0; s < sizeof(sizes) / sizeof(*sizes); s++) {
    for (int loss = 0; loss <= 20; loss += 10) {
      srand((unsigned)(s * 13 + loss + 1));
      for (uint32_t i = 0; i < sizes[s]; i++) img[i] = (uint8_t)(rnd() >> 8);
      uint8_t slot = (s & 1) ? FL_MAX_SLOTS : 3;
      int r = send_upload(slot, SLD_CODEC_RAW, img, sizes[s], loss, false);
      if (r) { printf("FAIL raw size %u loss %d code %d\n", sizes[s], loss, r); bad++; }
      else {
        // Flip one byte and verify 0x24 catches CRC mismatch
        const slot_info_t *si = slide_slot(slot);
        mem[sld2_payload_addr(si->sectors, sizes[s] / 2)] ^= 1;
        nh = nt; uint8_t vv[2] = { 0x24, slot }; up_write(vv, 2);
        for (int i = 0; i < 100000 && nh == nt; i++) up_poll();
        if (nh == nt || nq[nh % 64][2] != 2) { printf("FAIL verify corrupt size %u\n", sizes[s]); bad++; }
      }
    }
  }

  // 2. GSZ1 upload (valid header accepted & raw_crc preserved; bad header rejected)
  {
    uint32_t total = GSZ1_HDR_BYTES + 15u * 80u;
    memset(img, 0xAB, total);
    memcpy(img, "GSZ1", 4);
    img[4] = GSZ1_STRIPE_LINES; img[5] = GSZ1_STRIPES; img[6] = 0; img[7] = 0;
    img[8] = 0xEF; img[9] = 0xBE; img[10] = 0xAD; img[11] = 0xDE;
    for (uint32_t i = 0; i < 15u; i++) { img[12 + i * 2] = 80; img[13 + i * 2] = 0; }
    int r = send_upload(5, SLD_CODEC_GSZ1, img, total, 10, false);
    if (r || slide_slot(5)->raw_crc != 0xDEADBEEFu || slide_slot(5)->num_sectors != 1u) {
      printf("FAIL GSZ1 valid upload r=%d raw_crc=%08X nsec=%u\n", r, slide_slot(5)->raw_crc, slide_slot(5)->num_sectors);
      bad++;
    }
    // Corrupt magic -> must fail on page 0
    img[0] = 'X';
    r = send_upload(6, SLD_CODEC_GSZ1, img, total, 0, true);
    if (r != 4) { printf("FAIL GSZ1 bad magic expected code 4 got %d\n", r); bad++; }
  }

  // 3. Atomic replace, non-contiguous allocation, single-slot delete (0x26), NO_SPACE, and in-place replace
  {
    reset_pool(); up_reset();
    memset(img, 0x33, 12000);
    // Fill 15 x 4-sector (15 KiB) slides = 60 of 62 sectors -> 2 sectors free!
    for (uint8_t s = 1; s <= 15; s++) {
      img[0] = s;
      if (send_upload(s, SLD_CODEC_RAW, img, 15000, 0, true) != 0) { printf("FAIL fill slot %u\n", s); bad++; break; }
    }
    if (slide_free_sectors() != 2u) { printf("FAIL free_sectors expected 2 got %u\n", slide_free_sectors()); bad++; }

    // Upload a 4-sector slide to NEW slot 16 -> must return NO_SPACE (status 3)
    int r = send_upload(16, SLD_CODEC_RAW, img, 15000, 0, true);
    if (r != 13) { printf("FAIL expected NO_SPACE (13) got %d\n", r); bad++; }

    // In-place replace slot 5 (4 sectors, only 2 free -> reuses slot 5's own sectors!)
    img[0] = 0x99;
    r = send_upload(5, SLD_CODEC_RAW, img, 15000, 0, true);
    if (r != 0 || slide_free_sectors() != 2u) { printf("FAIL in-place replace r=%d free=%u\n", r, slide_free_sectors()); bad++; }

    // Delete slots 2 (4 sec) and 9 (4 sec) -> 10 non-contiguous sectors free!
    for (uint8_t ds = 2; ds <= 9; ds += 7) {
      nh = nt = 0; uint8_t dcmd[2] = { 0x26, ds }; up_write(dcmd, 2);
      for (int i = 0; i < 100000 && nt == 0; i++) up_poll();
      if (nt != 1 || nq[0][0] != 0xA6 || nq[0][1] != ds || nq[0][2] != 0 || nq[0][3] != 4) {
        printf("FAIL delete slot %u\n", ds); bad++;
      }
    }
    if (slide_free_sectors() != 10u) { printf("FAIL free after delete expected 10 got %u\n", slide_free_sectors()); bad++; }

    // Now upload a full 7-sector (27,840 B) slide across non-contiguous freed sectors!
    for (uint32_t i = 0; i < 27840; i++) img[i] = (uint8_t)(i * 7 + 3);
    r = send_upload(20, SLD_CODEC_RAW, img, 27840, 0, true);
    if (r != 0 || slide_free_sectors() != 3u) { printf("FAIL non-contiguous 7-sec upload r=%d free=%u\n", r, slide_free_sectors()); bad++; }
  }

  // 4. Reject oversize / slot 0 / slot 32 / bad codec
  {
    reset_pool(); up_reset(); nh = nt = 0;
    uint32_t over = FL_SLD_MAX_BYTES + 1u;
    uint8_t b1[7] = { 0x10, 1, (uint8_t)over, (uint8_t)(over >> 8), 0, 0, 3 };
    up_write(b1, 7); if (nt != 1 || nq[0][1] != 1) { printf("FAIL oversize accepted\n"); bad++; }
    up_reset(); nh = nt = 0;
    uint8_t b2[7] = { 0x10, 1, 0x00, 0x10, 0, 0, (uint8_t)(FL_MAX_SLOTS + 1u) };
    up_write(b2, 7); if (nt != 1 || nq[0][1] != 1) { printf("FAIL slot 32 accepted\n"); bad++; }
    up_reset(); nh = nt = 0;
    uint8_t b3[8] = { 0x10, 1, 0x00, 0x10, 0, 0, 1, 2 };
    up_write(b3, 8); if (nt != 1 || nq[0][1] != 1) { printf("FAIL bad codec accepted\n"); bad++; }
  }

  // 5. Erase all slides (0x25 0xA5)
  {
    reset_pool(); up_reset(); nh = nt = 0;
    memset(img, 0x55, 5000);
    if (send_upload(1, SLD_CODEC_RAW, img, 5000, 0, true) != 0) { printf("FAIL pre-erase upload\n"); bad++; }
    nh = nt = 0; uint8_t ea[2] = { 0x25, 0xA5 }; up_write(ea, 2);
    for (int i = 0; i < 500000 && nt == 0; i++) up_poll();
    if (nt != 1 || nq[0][0] != 0xA5 || nq[0][1] != 0 || nq[0][2] != fl_data_sectors()) {
      printf("FAIL erase-all answer nt=%d st=%u cnt=%u\n", nt, nq[0][1], nq[0][2]); bad++;
    }
    if (slide_free_sectors() != fl_data_sectors() || !up_idle()) { printf("FAIL erase-all pool state\n"); bad++; }
  }

  // 6. 512 KiB runtime geometry (126 data sectors)
  {
    g_fl_size = 0x80000u;
    int r = send_upload(31, SLD_CODEC_RAW, img, 27840, 10, false);
    if (r || slide_free_sectors() != 119u) { printf("FAIL 512 KiB slot 31 r=%d free=%u\n", r, slide_free_sectors()); bad++; }
  }

  printf(bad ? "%d FAILED\n" : "ALL OK\n", bad);
  return bad != 0;
}
