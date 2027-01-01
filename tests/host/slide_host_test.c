// Host test of ble_slide.c (SLD2 dynamic sector pool, generation recovery, v4->v5 settings migration, 31-slot mask).
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ble_slide.h"
#include "ble_batt.h"
#include "ble_panel.h"
#include "ble_flash.h"
#include "ble_inflate.h"
#include "ble_up.h"
#include "ble_ll.h"
#include "ble_diag.h"
#include "ble_sys.h"
#include "ble_led.h"

volatile ble_diag_t g_diag;
volatile fl_result_t fl_res; volatile bool fl_done;
static uint8_t mem[FL_MAX_SIZE];
static uint32_t g_fl_size = 0x40000u;
static uint32_t lo, hi;
static int fl_state;            // 0 idle, 1 erasing, 2 programming
static uint32_t fl_addr; static uint8_t fl_page[256];
static int erase_count, prog_count, range_violations;
static uint32_t now_us;
static bool g_up_idle = true, g_connected;
static int8_t last_tx;
static int led_en_set = -1, led_bri_set = -1;

uint32_t fl_size(void)         { return g_fl_size; }
uint8_t  fl_data_sectors(void) { return (uint8_t)(g_fl_size / FL_SECTOR - 2u); }
uint8_t  fl_slots(void)        { return FL_MAX_SLOTS; }
uint32_t fl_test_lo(void)      { return g_fl_size - 2u * FL_SECTOR; }
uint32_t fl_test_end(void)     { return g_fl_size - 2u * FL_SECTOR; }
uint32_t fl_cfg_a(void)        { return g_fl_size - 2u * FL_SECTOR; }
uint32_t fl_cfg_b(void)        { return g_fl_size - FL_SECTOR; }
void led_set_config(bool enabled, uint8_t brightness) { led_en_set = enabled ? 1 : 0; led_bri_set = brightness; }

uint32_t RAIL_GetTime(void) { return now_us; }
static uint8_t ent_byte = 0x40;
uint16_t RAIL_GetRadioEntropy(void *h, uint8_t *b, uint16_t n) { (void)h; for (uint16_t i = 0; i < n; i++) b[i] = (uint8_t)(ent_byte + i); ent_byte += 0x11; return n; }
int RAIL_SetTxPowerDbm(void *h, int16_t p) { (void)h; last_tx = (int8_t)(p / 10); return 0; }
int16_t RAIL_GetTxPowerDbm(void *h) { (void)h; return (int16_t)(last_tx * 10 > 60 ? 60 : last_tx * 10); }
void *sl_rail_util_get_handle(int h) { (void)h; return 0; }
bool ll_connected(void) { return g_connected; }
uint32_t ll_free_us(void) { return 100000; }
bool up_idle(void) { return g_up_idle; }
uint32_t up_crc32(uint32_t crc, const uint8_t *p, uint32_t n)
{
  static const uint32_t t[16] = { 0x00000000, 0x1DB71064, 0x3B6E20C8, 0x26D930AC, 0x76DC4190, 0x6B6B51F4, 0x4DB26158, 0x5005713C,
                                  0xEDB88320, 0xF00F9344, 0xD6D6A3E8, 0xCB61B38C, 0x9B64C2B0, 0x86D3D2D4, 0xA00AE278, 0xBDBDF21C };
  crc = ~crc; while (n--) { crc ^= *p++; crc = (crc >> 4) ^ t[crc & 15u]; crc = (crc >> 4) ^ t[crc & 15u]; } return ~crc;
}

void fl_init(void) { fl_state = 0; fl_done = false; lo = FL_TEST_LO; hi = FL_TEST_END; }
void fl_set_range(uint32_t l, uint32_t h) { lo = l; hi = h; }
bool fl_busy(void) { return fl_state != 0; }
bool fl_start_erase(uint32_t a)
{
  if (fl_state || (a & 4095) || a < lo || a >= hi) { if (!fl_state) range_violations++; return false; }
  fl_addr = a; fl_state = 1; fl_res.result = FLR_RUNNING; fl_done = false; return true;
}
bool fl_start_program(uint32_t a, const uint8_t *d)
{
  if (fl_state || (a & 255) || a < lo || a >= hi) { if (!fl_state) range_violations++; return false; }
  memcpy(fl_page, d, 256); fl_addr = a; fl_state = 2; fl_res.result = FLR_RUNNING; fl_done = false; return true;
}
void fl_poll(void)
{
  static int delay; if (!fl_state) return; if (++delay < 3) return; delay = 0;
  if (fl_state == 1) { memset(mem + fl_addr, 0xFF, 4096); erase_count++; }
  else { for (int i = 0; i < 256; i++) mem[fl_addr + i] &= fl_page[i]; prog_count++; }
  fl_res.result = FLR_OK; fl_state = 0; fl_done = true;
}
bool fl_read_page(uint32_t a, uint8_t *b, uint32_t n) { if (fl_state) return false; memcpy(b, mem + a, n); return true; }
bool fl_start_info(void) { return true; }
bool fl_start_scan(uint32_t a) { (void)a; return true; }

static uint32_t panel_end_us; static bool pbusy; static panel_src_t psrc; static uint8_t pshown, perr;
static int shows; static uint8_t last_shown_slot, last_shown_codec; static uint32_t n_done;
static void pmodel(void) { if (pbusy && (int32_t)(now_us - panel_end_us) >= 0) { pbusy = false; n_done++; } }
bool panel_busy(void) { pmodel(); return pbusy; }
bool panel_show_slot_ex(uint8_t s, const uint8_t secs[FL_SLD_MAX_SECS], uint8_t codec, uint32_t stored, uint32_t raw_crc)
{
  (void)secs; (void)stored; (void)raw_crc;
  pmodel(); if (pbusy) return false;
  pbusy = true; panel_end_us = now_us + 30000000u; psrc = PSRC_SLOT; pshown = s;
  last_shown_slot = s; last_shown_codec = codec; shows++; return true;
}
static int fills; static uint8_t last_fill;
bool panel_show_fill(uint8_t code) { pmodel(); if (pbusy) return false; pbusy = true; panel_end_us = now_us + 30000000u; psrc = PSRC_FILL; pshown = code; last_fill = code; fills++; return true; }
bool panel_temp_sensor(int8_t *t) { *t = 24; return true; }
uint32_t panel_count(void) { return n_done; }
int16_t sys_temp_dc(void) { return 251; }
bool panel_show_splash(void) { pmodel(); if (pbusy) return false; pbusy = true; panel_end_us = now_us + 30000000u; psrc = PSRC_SPLASH; return true; }
void panel_set_temp(int8_t c) { (void)c; }
void panel_set_auto_temp(bool on) { (void)on; }
static int rot_set = -1;
void panel_set_rotate(bool on) { rot_set = on ? 1 : 0; }
panel_status_t panel_status(void) { return pbusy ? PST_RUNNING : PST_DONE_OK; }
uint8_t panel_error(void) { return perr; }
panel_src_t panel_source(void) { return psrc; }
uint8_t panel_shown(void) { return pshown; }
bool panel_flash_busy(void) { return false; }

static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static void tick(uint32_t ms) { for (uint32_t i = 0; i < ms; i += 10) { now_us += 10000; slide_poll(); fl_poll(); } }
static void wr32(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24); }

static void make_sld2(uint8_t slot, uint8_t codec, uint8_t nsec, const uint8_t *secs,
                      uint32_t gen, uint32_t total, uint32_t crc, uint32_t raw_crc)
{
  uint8_t r[256]; memset(r, 0xFF, sizeof(r));
  memcpy(r, "SLD2", 4);
  r[4] = slot; r[5] = codec; r[6] = nsec; r[7] = 0;
  wr32(r + 8, gen); wr32(r + 12, total); wr32(r + 16, crc); wr32(r + 20, raw_crc);
  for (uint8_t i = 0; i < nsec; i++) r[24 + i] = secs[i];
  r[31] = 0;
  wr32(r + 32, up_crc32(0, r, 32));
  memcpy(mem + (uint32_t)secs[0] * FL_SECTOR, r, 256);
}

int main(void)
{
  memset(mem, 0xFF, sizeof mem);
  now_us = 1000;

  // 1. Blank flash defaults
  slide_init();
  const slide_cfg_t *c = slide_cfg();
  CHECK(c->enabled == 1 && c->mode == 0 && c->interval_min == 60 && c->mask == SLIDE_MASK_ALL && c->temp_c == 25 && c->tx_dbm == 6 && c->clean_n == 10 && c->flags == 0, "defaults wrong");
  CHECK(led_en_set == 1 && led_bri_set == 0, "default LED config wrong");
  CHECK(slide_free_sectors() == 62u, "all 62 sectors should be free (%u)", slide_free_sectors());
  CHECK(slide_next_in_s() == 3600u, "countdown starts on cold boot when boot splash off (%u)", slide_next_in_s());

  // 2. SLD2 records: raw slot 2, GSZ1 slot 4, superseded older gen of slot 4 (power-loss recovery!), GSZ1 slot 31, non-showable raw slot 6
  uint8_t s2[] = { 0, 1, 2, 3, 4, 5, 6 };
  uint8_t s4_old[] = { 10, 11, 12, 13 };
  uint8_t s4_new[] = { 20, 21, 22 };
  uint8_t s31[] = { 40, 41 };
  uint8_t s6[] = { 50, 51, 52 };
  make_sld2(2, SLD_CODEC_RAW, 7, s2, 1, SLIDE_FRAME_BYTES, 0x11111111, 0x11111111);
  make_sld2(4, SLD_CODEC_GSZ1, 4, s4_old, 2, 15000, 0x22220000, 0x22220001);
  make_sld2(4, SLD_CODEC_GSZ1, 3, s4_new, 5, 10000, 0x22222222, 0xAAAA2222);
  make_sld2(31, SLD_CODEC_GSZ1, 2, s31, 6, 7000, 0x31313131, 0xBBBB3131);
  make_sld2(6, SLD_CODEC_RAW, 3, s6, 7, 10240, 0x66666666, 0x66666666);

  slide_rescan(); tick(1200);
  CHECK(!slide_scanning(), "scan did not finish");
  CHECK(slide_slot(2)->show && slide_slot(4)->show && slide_slot(31)->show, "valid showable slots");
  CHECK(slide_slot(4)->generation == 5u && slide_slot(4)->num_sectors == 3u && slide_slot(4)->raw_crc == 0xAAAA2222u,
        "newer generation must win (gen=%u nsec=%u)", slide_slot(4)->generation, slide_slot(4)->num_sectors);
  CHECK(slide_slot(6)->valid && !slide_slot(6)->show, "10 KB raw slot valid but not showable");
  // Used sectors: 7 (s2) + 3 (s4_new) + 2 (s31) + 3 (s6) = 15 (s4_old's 4 sectors reclaimed!) -> 62 - 15 = 47 free
  CHECK(slide_free_sectors() == 47u, "free sectors after gen recovery: expected 47 got %u", slide_free_sectors());
  CHECK(g_diag.sl_valid == ((1u << 2) | (1u << 4) | (1u << 31)), "diag valid mask %x", g_diag.sl_valid);

  // 3. Playlist order & GSZ1 codec passed to panel_show_slot_ex
  CHECK(slide_show(4) == SLR_OK && last_shown_slot == 4 && last_shown_codec == SLD_CODEC_GSZ1, "show GSZ1 slot 4");
  tick(31000);
  CHECK(slide_show(31) == SLR_OK && last_shown_slot == 31 && last_shown_codec == SLD_CODEC_GSZ1, "show slot 31");
  tick(31000);

  // 4. Settings persistence (v5 32-bit mask) & v4 backward-compatible migration
  slide_cfg_t n2 = *slide_cfg();
  n2.interval_min = 5; n2.mask = (1u << 4) | (1u << 31); n2.mode = 0; n2.temp_c = -3; n2.tx_dbm = -8; n2.nfc = 1;
  slide_set_cfg(&n2); tick(300);
  uint8_t sec0[8]; memcpy(sec0, slide_secret(), 8);
  slide_init();
  CHECK(!memcmp(sec0, slide_secret(), 8), "secret survives reboot");
  CHECK(slide_cfg()->mask == ((1u << 4) | (1u << 31)) && slide_cfg()->interval_min == 5, "32-bit mask persisted (0x%08x)", slide_cfg()->mask);

  // Verify v4 legacy settings entry is read cleanly on upgrade
  memset(mem + FL_CFG_A, 0xFF, 2 * FL_SECTOR);
  {
    uint8_t v4[256]; memset(v4, 0xFF, sizeof(v4));
    wr32(v4, 0x31534553u); v4[4] = 4; v4[5] = 1; v4[6] = 1; v4[7] = 0x54; v4[8] = 15; v4[9] = 0;
    v4[10] = 22; v4[11] = 3; v4[12] = 1; v4[13] = 0x05; v4[14] = 5; v4[15] = 1; v4[16] = 65; v4[17] = 45; v4[18] = SLIDE_FLAG_BOOT_SPLASH;
    wr32(v4 + 20, 9); memcpy(v4 + 24, sec0, 8); wr32(v4 + 32, up_crc32(0, v4, 32));
    memcpy(mem + FL_CFG_B, v4, sizeof(v4));
  }
  slide_init();
  CHECK(slide_cfg()->mask == 0x0554u && slide_cfg()->interval_min == 15 && slide_cfg()->flags == SLIDE_FLAG_BOOT_SPLASH,
        "v4 settings migration failed (mask=0x%x int=%u flags=0x%x)", slide_cfg()->mask, slide_cfg()->interval_min, slide_cfg()->flags);
  CHECK(!memcmp(sec0, slide_secret(), 8), "v4 secret preserved");

  // 5. Sector allocator plan (atomic vs in-place vs NO_SPACE)
  {
    uint8_t out[FL_SLD_MAX_SECS]; bool at = false;
    CHECK(slide_plan_alloc(10, 5, out, &at) && at, "atomic alloc with 47 free");
    CHECK(range_violations == 0, "range violations: %d", range_violations);
  }

  // 6. 512 KiB runtime geometry (126 data sectors)
  {
    g_fl_size = 0x80000u;
    memset(mem, 0xFF, sizeof mem);
    slide_init();
    CHECK(slide_free_sectors() == 126u, "512 KiB should have 126 free sectors (%u)", slide_free_sectors());
    uint8_t hi_s[] = { 120, 125 };
    make_sld2(31, SLD_CODEC_GSZ1, 2, hi_s, 1, 6000, 0xABCDEF01, 0x12345678);
    slide_rescan(); tick(1600);
    CHECK(slide_slot(31)->show && slide_free_sectors() == 124u && slide_show(31) == SLR_OK, "512 KiB high-sector slot 31");
  }

  printf(fails ? "FAILED (%d)\n" : "ALL OK\n", fails);
  return fails != 0;
}
