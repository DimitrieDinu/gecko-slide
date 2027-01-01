// SES V300 (Gecko Slide): slide & OTA upload protocol (SLD2 sector pool + GSZ1), see ble_up.h
#include <string.h>
#include "ble_up.h"
#include "ble_att.h"
#include "ble_flash.h"
#include "ble_inflate.h"
#include "ble_diag.h"
#include "ble_slide.h"
#include "ble_panel.h"
#include "ble_ota.h"
#include "ble_ll.h"

void fl_diag(uint32_t addr, uint8_t out[12]);

#define PAGE   256u
#define CHUNK  16u
#define WIN    8u                 // pages buffered at once (2 KiB of RAM; shared via up_scratch_buf when idle)

typedef enum { F_NONE, F_ERASING, F_READY, F_PROG, F_REC, F_CLEAN_OLD, F_DONE, F_ERR } fstate_t;

typedef struct {
  bool     active;
  uint8_t  mode;                  // 1 = external flash slide slot 1..31, 2 = internal flash OTA Slot B
  uint8_t  slot;                  // mode 1: slot 1..31
  uint8_t  codec;                 // mode 1: SLD_CODEC_RAW or SLD_CODEC_GSZ1
  uint8_t  nsec;                  // mode 1: sectors allocated for new slide (1..7)
  uint8_t  secs[FL_SLD_MAX_SECS]; // mode 1: physical sector indices for new slide
  bool     atomic;                // mode 1: true if old_secs are disjoint from secs and cleaned after commit
  uint8_t  old_nsec;              // mode 1: old sectors to erase after atomic commit
  uint8_t  old_secs[FL_SLD_MAX_SECS];
  uint8_t  era_list[FL_SLD_MAX_SECS * 2u]; // mode 1: sectors to erase during F_ERASING
  uint8_t  era_cnt;               // mode 1: total entries in era_list
  uint32_t gen;                   // mode 1: generation number for SLD2 commit
  uint32_t raw_crc;               // mode 1: uncompressed frame CRC32 (parsed from GSZ1 page 0 or == crc for raw)
  fstate_t fs;
  uint32_t es, ota_nsec;          // erase progress (mode 1: index into era_list / old_secs; mode 2: OTA pages)
  bool     er_run;                // mode 1: an erase started by this upload is running
  uint8_t  req;                   // bit n: phone asked to commit ring slot n
  uint32_t pend_page;             // page being programmed
  uint32_t total;                 // payload length in bytes
  uint32_t next_page;             // next page to commit
  uint32_t crc;                   // running CRC32 of committed payload pages
  uint16_t mask[WIN];             // chunks received per ring slot
  uint8_t  buf[WIN][PAGE];
} up_t;

static up_t u;
static bool begin_ack_due;
static bool end_wanted;
static bool vfy_active;            // slot verify (0x24)
static bool era_active;            // erase all slides (0x25 0xA5)
static uint8_t era_n;
static bool era_run;
static bool del_active;            // delete single slot (0x26 slot)
static uint8_t del_slot;
static uint8_t del_secs[FL_SLD_MAX_SECS];
static uint8_t del_cnt, del_idx;
static bool del_run;
static uint32_t vfy_off, vfy_crc, vfy_total, vfy_rec_crc;
static uint8_t vfy_slot;
static uint8_t vfy_secs[FL_SLD_MAX_SECS];
static uint16_t ota_wait_polls;

uint8_t *up_scratch_buf(void) { return u.buf[0]; }

uint32_t up_crc32(uint32_t crc, const uint8_t *p, uint32_t n)
{
  static const uint32_t t[16] = { 0x00000000, 0x1DB71064, 0x3B6E20C8, 0x26D930AC, 0x76DC4190, 0x6B6B51F4, 0x4DB26158, 0x5005713C,
                                  0xEDB88320, 0xF00F9344, 0xD6D6A3E8, 0xCB61B38C, 0x9B64C2B0, 0x86D3D2D4, 0xA00AE278, 0xBDBDF21C };
  crc = ~crc;
  while (n--) {
    crc ^= *p++;
    crc = (crc >> 4) ^ t[crc & 15u];
    crc = (crc >> 4) ^ t[crc & 15u];
  }
  return ~crc;
}

static bool up_busy(void)
{
  return u.active && u.fs != F_DONE && u.fs != F_ERR;
}

static void sync_diag(void)
{
  g_diag.up_state = u.active ? 1u : 0u;
  g_diag.up_mode = u.mode;
  g_diag.up_total = u.total;
  g_diag.up_pages = u.next_page;
  g_diag.up_crc = u.crc;
}

void up_reset(void)
{
  memset(&u, 0, sizeof(u));
  ota_wait_polls = 0;
  begin_ack_due = end_wanted = vfy_active = era_active = era_run = del_active = del_run = false;
  if (!slide_flash_busy() && !panel_flash_busy() && !fl_busy()) fl_init();
  sync_diag();
}

bool up_idle(void)
{
  return !up_busy() && !vfy_active && !era_active && !del_active;
}

static bool flash_taken(void) { return slide_flash_busy() || panel_flash_busy() || slide_scanning(); }

static uint32_t rd32(const uint8_t *p) { return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24); }
static uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static void wr16(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void wr32(uint8_t *p, uint32_t v) { wr16(p, v); wr16(p + 2, v >> 16); }

static uint16_t need_mask(uint32_t page)
{
  uint32_t start = page * PAGE;
  if (start >= u.total) return 0;
  uint32_t n = u.total - start;
  if (n >= PAGE) return 0xFFFFu;
  uint32_t chunks = (n + CHUNK - 1u) / CHUNK;
  return (uint16_t)((1u << chunks) - 1u);
}

static void page_done(uint32_t page)
{
  uint32_t s = page % WIN, n = u.total - page * PAGE;
  uint8_t r[4];
  if (n > PAGE) n = PAGE;
  u.crc = up_crc32(u.crc, u.buf[s], n);
  u.mask[s] = 0;
  u.req &= (uint8_t)~(1u << s);
  u.next_page++;
  g_diag.up_bytes += n;
  r[0] = 0x92; wr16(r + 1, page); r[3] = 0;
  att_notify(r, 4);
  sync_diag();
}

static void page_fail(uint32_t page)
{
#ifdef __arm__
  uint8_t res = fl_res.result, wel = fl_res.sr1_wel, fir = fl_res.sr1_first, lst = fl_res.sr1_last;
  uint8_t r[20];
  memset(r, 0, sizeof(r));
  r[0] = 0x92; r[1] = (uint8_t)page; r[2] = (uint8_t)(page >> 8); r[3] = 2;
  if (u.mode == 1) {
    r[4] = res; r[5] = wel; r[6] = fir; r[7] = lst;
    uint32_t lp = page + 1u;
    uint32_t addr = (uint32_t)u.secs[lp >> 4] * FL_SECTOR + (lp & 15u) * FL_PAGE;
    if (!fl_busy()) fl_diag(addr, r + 8);
  }
  u.fs = F_ERR;
  if (u.mode == 1) fl_set_range(FL_TEST_LO, FL_TEST_END);
  att_notify(r, 20);
#else
  uint8_t r[4] = { 0x92, (uint8_t)page, (uint8_t)(page >> 8), 2 };
  u.fs = F_ERR;
  if (u.mode == 1) fl_set_range(FL_TEST_LO, FL_TEST_END);
  att_notify(r, 4);
#endif
}

static void commit_poll(void)
{
  while (u.active && u.fs != F_ERR && u.fs != F_PROG && u.fs != F_REC && u.fs != F_ERASING && u.fs != F_CLEAN_OLD) {
    uint32_t page = u.next_page, s = page % WIN;
    if (!(u.req & (1u << s)) || page * PAGE >= u.total) return;
    uint16_t need = need_mask(page);
    if ((u.mask[s] & need) != need) {
      uint8_t r[5] = { 0x93, (uint8_t)page, (uint8_t)(page >> 8), (uint8_t)u.mask[s], (uint8_t)(u.mask[s] >> 8) };
      u.req &= (uint8_t)~(1u << s);
      att_notify(r, 5);
      DIAG_INC(up_incomplete);
      return;
    }
    uint32_t n = u.total - page * PAGE;
    if (n < PAGE) memset(&u.buf[s][n], 0xFF, PAGE - n);
    if (u.mode == 2) {
      uint32_t f = ll_free_us();
      if (f < 3000u && (f == 0u || ++ota_wait_polls < 200u)) return;
      ota_wait_polls = 0;
      if (!ota_write_page(page * PAGE, u.buf[s])) { page_fail(page); return; }
      page_done(page);
      continue;
    }
    // Validate GSZ1 header on page 0 before programming flash
    if (page == 0u && u.codec == SLD_CODEC_GSZ1) {
      gsz1_hdr_t gh;
      if (n < GSZ1_HDR_BYTES || !gsz1_parse_hdr(u.buf[s], u.total, &gh)) {
        page_fail(0u);
        return;
      }
      u.raw_crc = gh.raw_crc;
    }
    uint32_t lp = page + 1u;
    uint32_t addr = (uint32_t)u.secs[lp >> 4] * FL_SECTOR + (lp & 15u) * FL_PAGE;
    if (fl_start_program(addr, u.buf[s])) { u.fs = F_PROG; u.pend_page = page; }
    return;
  }
}

static void on_page(uint32_t page)
{
  uint8_t r[6];
  r[0] = 0x92; wr16(r + 1, page);
  if (page < u.next_page) { r[3] = 0; att_notify(r, 4); return; }
  if (page >= WIN + u.next_page || page * PAGE >= u.total) { r[3] = 1; wr16(r + 4, u.next_page); att_notify(r, 6); DIAG_INC(up_ooo); return; }
  u.req |= (uint8_t)(1u << (page % WIN));
  commit_poll();
}

static void end_answer(void)
{
  uint8_t e[10];
  e[0] = 0x94; e[1] = (u.active && u.next_page * PAGE >= u.total && u.fs == F_DONE) ? 0 : 1;
  if (u.fs == F_ERR) e[1] = 2;
  wr32(e + 2, u.crc); wr32(e + 6, u.total);
  att_notify(e, 10);
}

static void send_slot_answer(uint8_t slot, uint8_t status, uint32_t total, uint32_t crc)
{
  uint8_t r[11] = { 0xA4, slot, status };
  wr32(r + 3, total); wr32(r + 7, crc);
  att_notify(r, 11);
}

static void add_era_unique(uint8_t sec)
{
  for (uint8_t i = 0; i < u.era_cnt; i++) if (u.era_list[i] == sec) return;
  if (u.era_cnt < sizeof(u.era_list)) u.era_list[u.era_cnt++] = sec;
}

bool up_write(const uint8_t *v, uint8_t len)
{
  if (len == 0 || v[0] < 0x10 || v[0] > 0x2F) return false;
  if (u.active && u.fs == F_ERR && (v[0] == 0x12 || v[0] == 0x13)) { end_answer(); return true; }
  uint8_t r[8];
  switch (v[0]) {
    case 0x10:
      r[0] = 0x90; r[2] = len > 1 ? v[1] : 0;
      if (len >= 2 && v[1] == 2) {
        if (fl_busy() || vfy_active || era_active || del_active || flash_taken() || len != 6 ||
            rd32(v + 2) < 256u || rd32(v + 2) > OTA_SLOT_SIZE) {
          r[1] = 1; att_notify(r, 3); return true;
        }
        memset(&u, 0, sizeof(u));
        u.active = true; u.mode = 2; u.total = rd32(v + 2); g_diag.up_bytes = 0; end_wanted = false;
        u.ota_nsec = 1u + (u.total + OTA_PAGE_SIZE - 1u) / OTA_PAGE_SIZE;
        u.es = 0; u.fs = F_ERASING; begin_ack_due = true; ota_wait_polls = 0;
        sync_diag();
        return true;
      }
      if (fl_busy() || vfy_active || era_active || del_active || flash_taken()) { r[1] = 1; att_notify(r, 3); return true; }
      if ((len != 7 && len != 8) || v[1] != 1) { r[1] = 1; att_notify(r, 3); return true; }
      {
        uint32_t total = rd32(v + 2);
        uint8_t slot = v[6];
        uint8_t codec = (len == 8) ? v[7] : SLD_CODEC_RAW;
        if (total == 0u || total > FL_SLD_MAX_BYTES || slot < 1u || slot > FL_MAX_SLOTS || codec > SLD_CODEC_GSZ1) {
          r[1] = 1; att_notify(r, 3); return true;
        }
        if (codec == SLD_CODEC_GSZ1 && total < GSZ1_HDR_BYTES) {
          r[1] = 1; att_notify(r, 3); return true;
        }
        uint8_t need = (uint8_t)((total + FL_PAGE + FL_SECTOR - 1u) / FL_SECTOR);
        uint8_t plan_secs[FL_SLD_MAX_SECS];
        bool is_atomic = false;
        if (!slide_plan_alloc(slot, need, plan_secs, &is_atomic)) {
          r[1] = 3; r[3] = slot; att_notify(r, 4); return true;   // 3 = NO_SPACE
        }
        const slot_info_t *old = slide_slot(slot);
        memset(&u, 0, sizeof(u));
        u.active = true; u.mode = 1; u.slot = slot; u.codec = codec; u.total = total;
        u.nsec = need; memcpy(u.secs, plan_secs, sizeof(u.secs));
        u.atomic = is_atomic;
        u.gen = slide_next_gen();
        g_diag.up_bytes = 0; end_wanted = false;
        if (is_atomic) {
          for (uint8_t i = 0; i < need; i++) add_era_unique(u.secs[i]);
          if (old && old->valid) {
            u.old_nsec = old->num_sectors;
            memcpy(u.old_secs, old->sectors, sizeof(u.old_secs));
          }
        } else {
          // Erase old header sector first so partial write cannot leave stale SLD2 header
          if (old && old->valid) {
            for (uint8_t i = 0; i < old->num_sectors; i++) add_era_unique(old->sectors[i]);
            slide_remove_slot(slot);
          }
          for (uint8_t i = 0; i < need; i++) add_era_unique(u.secs[i]);
          u.old_nsec = 0u;
        }
        u.es = 0; u.fs = F_ERASING;
        fl_set_range(0u, FL_CFG_A);
        begin_ack_due = true;
        sync_diag();
      }
      return true;
    case 0x11:   // CHUNK
      if (!u.active || len != 19) return true;
      {
        uint32_t idx = rd16(v + 1), page = idx / 16u, k = idx % 16u;
        DIAG_INC(up_chunks);
        if (page < u.next_page) { DIAG_INC(up_dup); return true; }
        if (page >= u.next_page + WIN) { DIAG_INC(up_ahead); return true; }
        memcpy(&u.buf[page % WIN][k * CHUNK], v + 3, CHUNK);
        u.mask[page % WIN] |= (uint16_t)(1u << k);
      }
      return true;
    case 0x12:   // PAGE
      if (u.active && len == 3) on_page(rd16(v + 1));
      return true;
    case 0x13:   // END
      if (u.active && u.mode == 1 && (u.fs == F_REC || u.fs == F_CLEAN_OLD)) return true;
      if (u.active && u.mode == 1 && u.fs == F_READY && u.next_page * PAGE >= u.total) { end_wanted = true; return true; }
      if (u.active && u.mode == 2 && u.fs == F_READY && u.next_page * PAGE >= u.total) {
        u.fs = ota_commit(u.total, u.crc) ? F_DONE : F_ERR;
      }
      end_answer();
      return true;
    case 0x14:   // ABORT
      memset(&u, 0, sizeof(u));
      begin_ack_due = end_wanted = false;
      fl_set_range(FL_TEST_LO, FL_TEST_END);
      sync_diag();
      return true;
    case 0x24:   // SLOT VERIFY
      if (up_busy() || fl_busy() || vfy_active || era_active || del_active || flash_taken() || len != 2 || v[1] < 1u || v[1] > FL_MAX_SLOTS) {
        send_slot_answer(len > 1 ? v[1] : 0, 9, 0, 0);
        return true;
      }
      {
        const slot_info_t *si = slide_slot(v[1]);
        if (!si || !si->valid) { send_slot_answer(v[1], 1, 0, 0); return true; }
        memcpy(vfy_secs, si->sectors, sizeof(vfy_secs));
        vfy_active = true; vfy_slot = v[1]; vfy_off = 0xFFFFFFFFu; vfy_crc = 0;
      }
      return true;
    case 0x25:   // ERASE ALL SLIDES
      if (len != 2 || v[1] != 0xA5 || up_busy() || fl_busy() || vfy_active || era_active || del_active || flash_taken() || panel_busy()) {
        uint8_t e[3] = { 0xA5, 1, 0 }; att_notify(e, 3); return true;
      }
      memset(&u, 0, sizeof(u));
      era_active = true; era_n = 0; era_run = false;
      fl_set_range(0u, FL_CFG_A);
      return true;
    case 0x26:   // DELETE SINGLE SLOT
      if (len != 2 || v[1] < 1u || v[1] > FL_MAX_SLOTS) {
        uint8_t e[4] = { 0xA6, len > 1 ? v[1] : 0u, 1u, 0u }; att_notify(e, 4); return true;
      }
      if (up_busy() || fl_busy() || vfy_active || era_active || del_active || flash_taken() || panel_busy()) {
        uint8_t e[4] = { 0xA6, v[1], 2u, 0u }; att_notify(e, 4); return true;
      }
      {
        const slot_info_t *si = slide_slot(v[1]);
        if (!si || !si->valid || si->num_sectors == 0u) {
          uint8_t e[4] = { 0xA6, v[1], 1u, 0u }; att_notify(e, 4); return true;
        }
        del_slot = v[1];
        del_cnt = si->num_sectors;
        memcpy(del_secs, si->sectors, sizeof(del_secs));
        del_idx = 0u;
        del_run = false;
        del_active = true;
        fl_set_range(0u, FL_CFG_A);
      }
      return true;
    default:
      return true;
  }
}

static void record_page(uint8_t *pg)
{
  memset(pg, 0xFF, PAGE);
  memcpy(pg, "SLD2", 4);
  pg[4] = u.slot;
  pg[5] = u.codec;
  pg[6] = u.nsec;
  pg[7] = 0u;
  wr32(pg + 8, u.gen);
  wr32(pg + 12, u.total);
  wr32(pg + 16, u.crc);
  wr32(pg + 20, u.codec == SLD_CODEC_RAW ? u.crc : u.raw_crc);
  memset(pg + 24, 0xFF, FL_SLD_MAX_SECS);
  for (uint8_t k = 0; k < u.nsec; k++) pg[24u + k] = u.secs[k];
  pg[31] = 0u;
  wr32(pg + 32, up_crc32(0, pg, 32));
}

static void slot_verify_poll(void)
{
  static uint8_t pg[PAGE];
  if (vfy_off == 0xFFFFFFFFu) {
    if (!fl_read_page((uint32_t)vfy_secs[0] * FL_SECTOR, pg, SLD2_HDR_BYTES)) return;
    if (memcmp(pg, "SLD2", 4) != 0 || rd32(pg + 32) != up_crc32(0, pg, 32) || pg[4] != vfy_slot) {
      send_slot_answer(vfy_slot, 1, 0, 0); vfy_active = false; return;
    }
    uint8_t nsec = pg[6];
    vfy_total = rd32(pg + 12); vfy_rec_crc = rd32(pg + 16);
    if (nsec < 1u || nsec > FL_SLD_MAX_SECS || vfy_total == 0u || vfy_total > (uint32_t)nsec * FL_SECTOR - FL_PAGE) {
      send_slot_answer(vfy_slot, 1, 0, 0); vfy_active = false; return;
    }
    memcpy(vfy_secs, pg + 24, FL_SLD_MAX_SECS);
    vfy_off = 0; vfy_crc = 0;
    return;
  }
  uint32_t n = vfy_total - vfy_off;
  if (n > PAGE) n = PAGE;
  uint32_t addr = sld2_payload_addr(vfy_secs, vfy_off);
  if (!fl_read_page(addr, pg, n)) return;
  vfy_crc = up_crc32(vfy_crc, pg, n);
  vfy_off += n;
  if (vfy_off >= vfy_total) {
    send_slot_answer(vfy_slot, vfy_crc == vfy_rec_crc ? 0 : 2, vfy_total, vfy_crc);
    vfy_active = false;
  }
}

static void finish_slide_commit(void)
{
  slot_info_t info;
  memset(&info, 0, sizeof(info));
  info.valid = true;
  info.codec = u.codec;
  info.num_sectors = u.nsec;
  info.generation = u.gen;
  info.total = u.total;
  info.crc = u.crc;
  info.raw_crc = (u.codec == SLD_CODEC_RAW) ? u.crc : u.raw_crc;
  memcpy(info.sectors, u.secs, sizeof(info.sectors));
  info.show = (u.codec == SLD_CODEC_RAW) ? (u.total == SLIDE_FRAME_BYTES)
                                         : (u.total >= GSZ1_HDR_BYTES && u.total <= FL_SLD_MAX_BYTES);
  slide_commit_slot(u.slot, &info);
}

void up_poll(void)
{
  if (vfy_active) slot_verify_poll();
  fl_poll();

  // Delete single slot (0x26)
  if (del_active && !fl_busy()) {
    if (del_run && fl_done) {
      fl_done = false; del_run = false;
      if (fl_res.result != FLR_OK) {
        del_active = false; fl_set_range(FL_TEST_LO, FL_TEST_END);
        if (del_idx > 0u) slide_remove_slot(del_slot);
        uint8_t e[4] = { 0xA6, del_slot, 4u, del_idx }; att_notify(e, 4);
      } else {
        if (del_idx == 0u) slide_remove_slot(del_slot);   // header sector erased -> slot logically gone
        del_idx++;
      }
    }
    if (del_active && !del_run) {
      if (del_idx >= del_cnt) {
        del_active = false; fl_set_range(FL_TEST_LO, FL_TEST_END);
        uint8_t e[4] = { 0xA6, del_slot, 0u, del_cnt }; att_notify(e, 4);
      } else if (fl_start_erase((uint32_t)del_secs[del_idx] * FL_SECTOR)) {
        del_run = true;
      }
    }
  }

  // Erase all slide sectors (0x25 0xA5)
  if (era_active && !fl_busy()) {
    uint8_t total_secs = fl_data_sectors();
    if (era_run && fl_done) {
      fl_done = false; era_run = false;
      if (fl_res.result != FLR_OK) {
        era_active = false; fl_set_range(FL_TEST_LO, FL_TEST_END);
        uint8_t e[3] = { 0xA5, 4, era_n }; att_notify(e, 3); slide_rescan();
      } else {
        era_n++;
      }
    }
    if (era_active && !era_run) {
      if (era_n >= total_secs) {
        era_active = false; fl_set_range(FL_TEST_LO, FL_TEST_END);
        for (uint8_t s = 1u; s <= FL_MAX_SLOTS; s++) slide_remove_slot(s);
        uint8_t e[3] = { 0xA5, 0, era_n }; att_notify(e, 3);
      } else if (fl_start_erase((uint32_t)era_n * FL_SECTOR)) {
        era_run = true;
      }
    }
  }

  // Mode 2: Internal flash OTA
  if (u.active && u.mode == 2) {
    if (u.fs == F_ERASING) {
      uint32_t f = ll_free_us();
      if (f > 0u) ota_wait_polls++;
      if (f >= 10000u || (f >= 2000u && ota_wait_polls >= 200u) || (f > 0u && ota_wait_polls >= 2000u)) {
        ota_wait_polls = 0;
        bool ok = (u.es == 0u) ? ota_erase_meta() : ota_erase_page(u.es - 1u);
        if (!ok) { u.fs = F_ERR; uint8_t r[3] = { 0x90, 4, 2 }; att_notify(r, 3); begin_ack_due = false; return; }
        u.es++;
        if (u.es >= u.ota_nsec) {
          u.fs = F_READY;
          if (begin_ack_due) { uint8_t r[3] = { 0x90, 0, 2 }; att_notify(r, 3); begin_ack_due = false; }
        }
      }
    } else if (u.fs == F_READY) {
      commit_poll();
    }
  }

  // Mode 1: External flash SLD2 slide upload
  if (u.active && u.mode == 1) {
    switch (u.fs) {
      case F_ERASING:
        if (!fl_busy()) {
          if (fl_done && !u.er_run) fl_done = false;
          if (fl_done) {
            fl_done = false; u.er_run = false;
            if (fl_res.result != FLR_OK) {
#ifdef __arm__
              uint8_t res = fl_res.result, wel = fl_res.sr1_wel, fir = fl_res.sr1_first, lst = fl_res.sr1_last;
              uint8_t r[19];
              memset(r, 0, sizeof(r));
              r[0] = 0x90; r[1] = 4; r[2] = 1;
              r[3] = res; r[4] = wel; r[5] = fir; r[6] = lst;
              fl_diag((uint32_t)u.secs[0] * FL_SECTOR, r + 7);
              u.fs = F_ERR;
              fl_set_range(FL_TEST_LO, FL_TEST_END);
              att_notify(r, 19); begin_ack_due = false; break;
#else
              u.fs = F_ERR;
              fl_set_range(FL_TEST_LO, FL_TEST_END);
              uint8_t r[3] = { 0x90, 4, 1 }; att_notify(r, 3); begin_ack_due = false; break;
#endif
            }
            u.es++;
          }
          if (u.es >= u.era_cnt) {
            u.fs = F_READY;
            if (begin_ack_due) { uint8_t r[4] = { 0x90, 0, 1, u.slot }; att_notify(r, 4); begin_ack_due = false; }
          } else {
            if (fl_start_erase((uint32_t)u.era_list[u.es] * FL_SECTOR)) u.er_run = true;
          }
        }
        break;
      case F_PROG:
        if (fl_done && !fl_busy()) {
          fl_done = false;
          g_diag.fl_pages_ok += (fl_res.result == FLR_OK);
          g_diag.fl_pages_bad += (fl_res.result != FLR_OK);
          if (fl_res.result == FLR_OK) { u.fs = F_READY; page_done(u.pend_page); commit_poll(); }
          else page_fail(u.pend_page);
        }
        break;
      case F_REC:
        if (fl_done && !fl_busy()) {
          fl_done = false;
          if (fl_res.result == FLR_OK) {
            finish_slide_commit();
            if (u.atomic && u.old_nsec > 0u) {
              u.es = 0u; u.er_run = false; u.fs = F_CLEAN_OLD;
            } else {
              fl_set_range(FL_TEST_LO, FL_TEST_END);
              u.fs = F_DONE; end_answer();
            }
          } else {
            fl_set_range(FL_TEST_LO, FL_TEST_END);
            u.fs = F_ERR; end_answer();
          }
        }
        break;
      case F_CLEAN_OLD:
        if (!fl_busy()) {
          if (fl_done && u.er_run) {
            fl_done = false; u.er_run = false;
            u.es++;
          }
          if (u.es >= u.old_nsec) {
            fl_set_range(FL_TEST_LO, FL_TEST_END);
            u.fs = F_DONE; end_answer();
          } else {
            if (fl_start_erase((uint32_t)u.old_secs[u.es] * FL_SECTOR)) u.er_run = true;
          }
        }
        break;
      case F_READY:
        commit_poll();
        if (end_wanted && u.fs == F_READY && u.next_page * PAGE >= u.total) {
          uint8_t pg[PAGE];
          record_page(pg);
          if (fl_start_program((uint32_t)u.secs[0] * FL_SECTOR, pg)) { u.fs = F_REC; end_wanted = false; }
        }
        break;
      default:
        break;
    }
  }
}
