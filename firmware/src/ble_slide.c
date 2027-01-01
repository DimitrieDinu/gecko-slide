// SES V300 (Gecko Slide): slideshow logic & SLD2 dynamic 4 KiB sector pool, see ble_slide.h
#include <string.h>
#include "ble_slide.h"
#include "ble_batt.h"
#include "ble_panel.h"
#include "ble_flash.h"
#include "ble_inflate.h"
#include "ble_led.h"
#include "ble_up.h"
#include "ble_ll.h"
#include "ble_diag.h"
#include "rail.h"
#include "sl_rail_util_init.h"

#define LOG_ENTRIES 16u
#define ENTRY_SIZE  256u
#define ENTRY_MAGIC 0x31534553u            // "SES1"

static slide_cfg_t cfg;
static slot_info_t slots[FL_MAX_SLOTS + 1];      // index 1..FL_MAX_SLOTS
static slot_info_t scan_slots[FL_MAX_SLOTS + 1]; // staging table during scan_poll
static uint8_t sec_used[FL_MAX_DATA_SECS];       // 1 = claimed by a winning valid slot
static uint8_t free_secs;
static uint32_t max_gen;
static uint8_t cur_slot;
static uint8_t clean_seq[5];
static uint8_t clean_len, clean_pos;
static uint8_t clean_slot;
static uint8_t changes;
static uint32_t cfg_sec;
static uint32_t prog_sec;
static uint32_t cfg_seq;
static uint32_t log_next;
static bool persist_pending;
static uint8_t persist_err;

typedef enum { P_IDLE, P_ERASE, P_PROG } pstate_t;
static pstate_t ps;
static uint8_t entry[ENTRY_SIZE];
static uint8_t secret[8];
static bool have_secret;

static bool scan_wanted;
static bool scan_active;
static uint8_t scan_sec;                         // 0..fl_data_sectors()-1 while scanning
static uint32_t scan_max_gen;

static uint32_t last_us, acc_us, uptime_s;
static uint32_t due_s;
static bool was_busy;
static bool event_pending;
static uint8_t ev_status, ev_err, ev_src, ev_shown;
static uint32_t rng = 0x2545F491u;
static bool tx_apply_due;
static int16_t tx_actual;

static uint32_t rd32(const uint8_t *p) { return p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }
static void wr32(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24); }

static void rebuild_pool_bitmap(void)
{
  uint8_t nsec = fl_data_sectors();
  if (nsec > FL_MAX_DATA_SECS) nsec = FL_MAX_DATA_SECS;
  memset(sec_used, 0, sizeof(sec_used));
  uint32_t vm = 0;
  uint8_t used = 0;
  for (uint8_t s = 1u; s <= FL_MAX_SLOTS; s++) {
    if (!slots[s].valid) continue;
    if (slots[s].show) vm |= (1u << s);
    for (uint8_t k = 0; k < slots[s].num_sectors && k < FL_SLD_MAX_SECS; k++) {
      uint8_t ps_idx = slots[s].sectors[k];
      if (ps_idx < nsec && !sec_used[ps_idx]) {
        sec_used[ps_idx] = 1u;
        used++;
      }
    }
  }
  free_secs = (used <= nsec) ? (uint8_t)(nsec - used) : 0u;
  g_diag.sl_valid = vm;
}

static void set_defaults(slide_cfg_t *c)
{
  c->enabled = 1;
  c->mode = 0;
  c->interval_min = 60;
  c->mask = SLIDE_MASK_ALL;
  c->clean_n = 10;
  c->clean_mode = 0;
  c->batt_low = 70;
  c->batt_crit = 50;
  c->flags = 0;                            // upright V300 3.5", status LEDs ON (low brightness), boot splash OFF
  c->temp_c = 25;
  c->tx_dbm = 6;
  c->nfc = 0;
}

static void sanitize(slide_cfg_t *c)
{
  c->enabled = c->enabled ? 1u : 0u;
  c->mode = c->mode ? 1u : 0u;
  c->nfc = c->nfc ? 1u : 0u;
  if (c->interval_min < 1u) c->interval_min = 1u;
  if (c->interval_min > 1440u) c->interval_min = 1440u;
  c->mask &= SLIDE_MASK_ALL;
  if (c->clean_mode > 2u) c->clean_mode = 0u;
  if (c->batt_low < 10u || c->batt_low > 200u) c->batt_low = 70u;
  if (c->batt_crit < 5u || c->batt_crit > c->batt_low) c->batt_crit = c->batt_low < 50u ? c->batt_low : 50u;
  c->flags &= SLIDE_FLAGS_MASK;
  if (c->clean_n > 250u) c->clean_n = 250u;
  if (c->temp_c < -20) c->temp_c = -20;
  if (c->temp_c > 60) c->temp_c = 60;
  if (c->tx_dbm < -30) c->tx_dbm = -30;
  if (c->tx_dbm > 20) c->tx_dbm = 20;
}

static void apply_led_cfg(const slide_cfg_t *c)
{
  led_set_config((c->flags & SLIDE_FLAG_LED_OFF) == 0u,
                 (uint8_t)((c->flags & SLIDE_FLAG_LED_BRI_MSK) >> SLIDE_FLAG_LED_BRI_SH));
}

// ---- settings log (v5 supports 32-bit mask; v4 entries are read seamlessly on upgrade) -------------------------------
static void pack_entry(uint8_t *e, const slide_cfg_t *c, uint32_t seq)
{
  memset(e, 0xFF, ENTRY_SIZE);
  wr32(e, ENTRY_MAGIC);
  e[4] = 5;                                // layout version 5 (32-bit slideshow mask)
  e[5] = c->enabled; e[6] = c->mode; e[7] = (uint8_t)c->mask;
  e[8] = (uint8_t)c->interval_min; e[9] = (uint8_t)(c->interval_min >> 8);
  e[10] = (uint8_t)c->temp_c; e[11] = (uint8_t)c->tx_dbm;
  e[12] = c->nfc;
  e[13] = (uint8_t)(c->mask >> 8); e[14] = c->clean_n; e[15] = c->clean_mode;
  e[16] = c->batt_low; e[17] = c->batt_crit; e[18] = c->flags;
  wr32(e + 20, seq);
  memcpy(e + 24, secret, 8);
  e[32] = (uint8_t)(c->mask >> 16);
  e[33] = (uint8_t)(c->mask >> 24);
  e[34] = 0u; e[35] = 0u;
  wr32(e + 36, up_crc32(0, e, 36));
}

static bool unpack_entry(const uint8_t *e, slide_cfg_t *c, uint32_t *seq, uint8_t sec_out[8])
{
  if (rd32(e) != ENTRY_MAGIC) return false;
  uint32_t mask_hi = 0u;
  if (e[4] == 4u) {
    if (rd32(e + 32) != up_crc32(0, e, 32)) return false;
  } else if (e[4] == 5u) {
    if (rd32(e + 36) != up_crc32(0, e, 36)) return false;
    mask_hi = ((uint32_t)e[32] << 16) | ((uint32_t)e[33] << 24);
  } else {
    return false;
  }
  uint32_t q = rd32(e + 20);
  *seq = (q == 0xFFFFFFFFu) ? 0u : q;
  memcpy(sec_out, e + 24, 8);
  c->enabled = e[5]; c->mode = e[6];
  c->mask = (uint32_t)e[7] | ((uint32_t)e[13] << 8) | mask_hi;
  c->clean_n = e[14]; c->clean_mode = e[15];
  c->batt_low = e[16]; c->batt_crit = e[17]; c->flags = e[18] == 0xFFu ? 0u : e[18];
  c->interval_min = (uint16_t)(e[8] | (e[9] << 8));
  c->temp_c = (int8_t)e[10]; c->tx_dbm = (int8_t)e[11]; c->nfc = e[12];
  sanitize(c);
  return true;
}

static void load_settings(void)
{
  uint8_t e[40];
  set_defaults(&cfg);
  have_secret = false;
  uint32_t best_seq = 0;
  bool best_valid = false;
  uint32_t best_sec = FL_CFG_B;
  uint32_t best_free = LOG_ENTRIES;
  slide_cfg_t best_cfg = cfg;
  uint8_t best_sec_bytes[8];
  uint32_t b_free = LOG_ENTRIES;

  const uint32_t cfg_secs[2] = { FL_CFG_A, FL_CFG_B };
  for (int s = 0; s < 2; s++) {
    uint32_t sec = cfg_secs[s];
    uint32_t free_i = LOG_ENTRIES;
    bool free_found = false;
    slide_cfg_t sec_cfg;
    uint32_t sec_seq = 0;
    uint8_t sec_bytes[8];
    bool sec_valid = false;
    for (uint32_t i = 0; i < LOG_ENTRIES; i++) {
      int guard = 0;
      bool ok = false;
      memset(e, 0xFF, sizeof(e));
      while (guard++ < 1000) {
        if (fl_read_page(sec + i * ENTRY_SIZE, e, sizeof(e))) { ok = true; break; }
      }
      if (!ok) continue;
      if (e[0] == 0xFF && e[1] == 0xFF && e[2] == 0xFF && e[3] == 0xFF) {
        if (!free_found) { free_i = i; free_found = true; }
        continue;
      }
      slide_cfg_t c;
      uint32_t q;
      uint8_t tmp_sec[8];
      if (unpack_entry(e, &c, &q, tmp_sec)) {
        if (!sec_valid || q >= sec_seq) {
          sec_cfg = c; sec_seq = q; memcpy(sec_bytes, tmp_sec, 8); sec_valid = true;
        }
      }
    }
    if (sec == FL_CFG_B) b_free = free_i;
    if (sec_valid && (!best_valid || sec_seq >= best_seq)) {
      best_cfg = sec_cfg; best_seq = sec_seq; memcpy(best_sec_bytes, sec_bytes, 8);
      best_sec = sec; best_free = free_i; best_valid = true;
    }
  }

  if (best_valid) {
    cfg = best_cfg;
    memcpy(secret, best_sec_bytes, 8);
    have_secret = true;
    cfg_sec = best_sec;
    cfg_seq = best_seq;
    log_next = best_free;
  } else {
    RAIL_Handle_t rh = sl_rail_util_get_handle(SL_RAIL_UTIL_HANDLE_INST0);
    uint16_t got = RAIL_GetRadioEntropy(rh, secret, sizeof(secret));
    uint32_t t = RAIL_GetTime();
    for (uint16_t i = got; i < sizeof(secret); i++) { t = t * 1664525u + 1013904223u; secret[i] = (uint8_t)(t >> 24); }
    have_secret = true;
    cfg_sec = FL_CFG_B;
    cfg_seq = 0;
    log_next = b_free;
    persist_pending = true;
  }
  persist_err = 0;
  g_diag.sl_log_next = log_next;
}

const uint8_t *slide_secret(void) { return secret; }

static void persist_poll(void)
{
  if (ps == P_IDLE) {
    if (!persist_pending || !up_idle() || fl_busy() || panel_flash_busy()) return;
    if (log_next >= LOG_ENTRIES) {
      prog_sec = (cfg_sec == FL_CFG_A) ? FL_CFG_B : FL_CFG_A;
      fl_set_range(prog_sec, prog_sec + FL_SECTOR);
      if (!fl_start_erase(prog_sec)) { fl_set_range(FL_TEST_LO, FL_TEST_END); return; }
      ps = P_ERASE;
    } else {
      prog_sec = cfg_sec;
      fl_set_range(prog_sec, prog_sec + FL_SECTOR);
      pack_entry(entry, &cfg, cfg_seq + 1u);
      if (!fl_start_program(prog_sec + log_next * ENTRY_SIZE, entry)) { fl_set_range(FL_TEST_LO, FL_TEST_END); return; }
      ps = P_PROG;
    }
    return;
  }
  fl_poll();
  if (fl_busy() || !fl_done) return;
  fl_done = false;
  if (ps == P_ERASE) {
    if (fl_res.result == FLR_OK) { cfg_sec = prog_sec; log_next = 0; persist_err = 0; }
    else if (++persist_err >= 3u) { persist_pending = false; persist_err = 0; }
    ps = P_IDLE;
  } else {
    if (fl_res.result == FLR_OK) { cfg_seq++; log_next++; g_diag.sl_saves++; persist_pending = false; persist_err = 0; }
    else {
      if (fl_res.result == FLR_VERIFY) log_next++;
      if (++persist_err >= 3u) { persist_pending = false; persist_err = 0; }
    }
    ps = P_IDLE;
  }
  g_diag.sl_log_next = log_next;
  fl_set_range(FL_TEST_LO, FL_TEST_END);
}

bool slide_deep_ok(void) { return (cfg.flags & 1u) && !clean_len && ps == P_IDLE && !scan_wanted && !scan_active && !persist_pending; }
bool slide_flash_busy(void) { return ps != P_IDLE; }

// ---- SLD2 sector-pool scan & allocation ------------------------------------------------------------------------------
static bool parse_sld2_hdr(const uint8_t r[SLD2_HDR_BYTES], uint8_t phys_sec, uint8_t nsec_total,
                           uint8_t *slot_out, slot_info_t *info)
{
  if (memcmp(r, "SLD2", 4) != 0) return false;
  if (rd32(r + 32) != up_crc32(0, r, 32)) return false;
  uint8_t slot_id = r[4], codec = r[5], nsec = r[6];
  if (slot_id < 1u || slot_id > FL_MAX_SLOTS) return false;
  if (codec > SLD_CODEC_GSZ1) return false;
  if (nsec < 1u || nsec > FL_SLD_MAX_SECS) return false;
  if (r[24] != phys_sec) return false;
  for (uint8_t k = 0; k < nsec; k++) {
    uint8_t s = r[24u + k];
    if (s >= nsec_total) return false;
    for (uint8_t j = 0; j < k; j++) if (r[24u + j] == s) return false;
  }
  uint32_t gen = rd32(r + 8);
  uint32_t total = rd32(r + 12);
  uint32_t cap = (uint32_t)nsec * FL_SECTOR - FL_PAGE;
  if (gen == 0u || total == 0u || total > cap) return false;

  memset(info, 0, sizeof(*info));
  info->valid = true;
  info->codec = codec;
  info->num_sectors = nsec;
  info->generation = gen;
  info->total = total;
  info->crc = rd32(r + 16);
  info->raw_crc = rd32(r + 20);
  memset(info->sectors, 0xFF, sizeof(info->sectors));
  for (uint8_t k = 0; k < nsec; k++) info->sectors[k] = r[24u + k];
  info->show = (codec == SLD_CODEC_RAW) ? (total == SLIDE_FRAME_BYTES)
                                        : (total >= GSZ1_HDR_BYTES && total <= FL_SLD_MAX_BYTES);
  *slot_out = slot_id;
  return true;
}

static void scan_poll(void)
{
  uint8_t nsec = fl_data_sectors();
  if (nsec > FL_MAX_DATA_SECS) nsec = FL_MAX_DATA_SECS;
  if (!scan_active) {
    if (!scan_wanted || !up_idle() || ps != P_IDLE || fl_busy() || panel_flash_busy()) return;
    scan_wanted = false;
    scan_active = true;
    scan_sec = 0u;
    scan_max_gen = 0u;
    memset(scan_slots, 0, sizeof(scan_slots));
  }
  uint8_t r[SLD2_HDR_BYTES];
  if (!fl_read_page((uint32_t)scan_sec * FL_SECTOR, r, sizeof(r))) return;
  uint8_t sid = 0u;
  slot_info_t info;
  if (parse_sld2_hdr(r, scan_sec, nsec, &sid, &info)) {
    if (info.generation > scan_max_gen) scan_max_gen = info.generation;
    if (!scan_slots[sid].valid || info.generation > scan_slots[sid].generation) {
      scan_slots[sid] = info;
    }
  }
  if (++scan_sec >= nsec) {
    memcpy(slots, scan_slots, sizeof(slots));
    if (scan_max_gen > max_gen) max_gen = scan_max_gen;
    scan_active = false;
    rebuild_pool_bitmap();
  }
}

void slide_rescan(void) { scan_wanted = true; }
bool slide_scanning(void) { return scan_wanted || scan_active; }
const slot_info_t *slide_slot(uint8_t slot) { return &slots[slot < 1u || slot > FL_MAX_SLOTS ? 0u : slot]; }
uint8_t slide_current(void) { return cur_slot; }
uint32_t slide_uptime_s(void) { return uptime_s; }
const slide_cfg_t *slide_cfg(void) { return &cfg; }
uint8_t slide_free_sectors(void) { return free_secs; }
uint32_t slide_next_gen(void) { return ++max_gen; }

bool slide_plan_alloc(uint8_t slot, uint8_t need, uint8_t out_secs[FL_SLD_MAX_SECS], bool *atomic)
{
  if (slot < 1u || slot > FL_MAX_SLOTS || need < 1u || need > FL_SLD_MAX_SECS) return false;
  uint8_t nsec = fl_data_sectors();
  if (nsec > FL_MAX_DATA_SECS) nsec = FL_MAX_DATA_SECS;
  memset(out_secs, 0xFF, FL_SLD_MAX_SECS);

  // Pass 1: try to satisfy completely from purely free sectors (power-loss atomic replace!)
  uint8_t got = 0u;
  for (uint8_t s = 0u; s < nsec && got < need; s++) {
    if (!sec_used[s]) out_secs[got++] = s;
  }
  if (got == need) {
    if (atomic) *atomic = true;
    return true;
  }

  // Pass 2: reuse target slot's existing sectors if free + old >= need (in-place replace)
  const slot_info_t *old = &slots[slot];
  if (old->valid && (uint32_t)got + old->num_sectors >= need) {
    for (uint8_t k = 0u; k < old->num_sectors && got < need; k++) {
      out_secs[got++] = old->sectors[k];
    }
    if (atomic) *atomic = false;
    return true;
  }
  return false;
}

void slide_commit_slot(uint8_t slot, const slot_info_t *info)
{
  if (slot < 1u || slot > FL_MAX_SLOTS || !info) return;
  slots[slot] = *info;
  if (info->generation > max_gen) max_gen = info->generation;
  rebuild_pool_bitmap();
}

void slide_remove_slot(uint8_t slot)
{
  if (slot < 1u || slot > FL_MAX_SLOTS) return;
  memset(&slots[slot], 0, sizeof(slots[slot]));
  if (cur_slot == slot) cur_slot = 0u;
  rebuild_pool_bitmap();
}

// ---- TX power ---------------------------------------------------------------------------------------------------------
void slide_apply_tx(void)
{
  RAIL_Handle_t h = sl_rail_util_get_handle(SL_RAIL_UTIL_HANDLE_INST0);
  RAIL_Status_t st = RAIL_SetTxPowerDbm(h, (RAIL_TxPower_t)((int)cfg.tx_dbm * 10));
  tx_actual = (int16_t)RAIL_GetTxPowerDbm(h);
  g_diag.sl_tx_ddbm = (uint32_t)(int32_t)tx_actual;
  g_diag.sl_tx_status = (uint32_t)st;
  tx_apply_due = false;
}
int16_t slide_tx_actual_ddbm(void) { return tx_actual; }

void slide_set_cfg(const slide_cfg_t *c)
{
  slide_cfg_t n = *c;
  sanitize(&n);
  bool tx_changed = n.tx_dbm != cfg.tx_dbm;
  bool changed = memcmp(&n, &cfg, sizeof(n)) != 0;
  cfg = n;
  panel_set_temp(cfg.temp_c);
  panel_set_auto_temp((cfg.flags & SLIDE_FLAG_AUTO_TEMP) != 0);
  panel_set_rotate((cfg.flags & SLIDE_FLAG_ROTATE_180) != 0);
  apply_led_cfg(&cfg);
  batt_set_thresholds((uint16_t)(2000u + 10u * cfg.batt_low), (uint16_t)(2000u + 10u * cfg.batt_crit));
  if (tx_changed) tx_apply_due = true;
  if (changed) { persist_pending = true; persist_err = 0; }
  due_s = cfg.enabled ? uptime_s + (uint32_t)cfg.interval_min * 60u : 0xFFFFFFFFu;
  g_diag.sl_cfgmask = cfg.mask;
}

// ---- playlist ----------------------------------------------------------------------------------------------------------
static uint32_t rnd(void)
{
  rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
  return rng;
}

static uint8_t pick_next(void)
{
  uint8_t cand[FL_MAX_SLOTS], n = 0;
  for (uint8_t s = 1; s <= FL_MAX_SLOTS; s++) if (slots[s].show && (cfg.mask & (1u << s))) cand[n++] = s;
  if (n == 0) return 0;
  if (cfg.mode) {
    if (n == 1) return cand[0];
    uint8_t k;
    do { k = cand[rnd() % n]; } while (k == cur_slot);
    return k;
  }
  for (uint8_t s = (uint8_t)(cur_slot + 1u); s <= FL_MAX_SLOTS; s++) if (slots[s].show && (cfg.mask & (1u << s))) return s;
  return cand[0];
}

static uint8_t start_show(uint8_t slot)
{
  if (slot < 1u || slot > FL_MAX_SLOTS || !slots[slot].show) return SLR_BAD_SLOT;
  if (panel_busy()) return SLR_PANEL_BUSY;
  if (!up_idle() || ps != P_IDLE || fl_busy() || slide_scanning()) return SLR_FLASH_BUSY;
  const slot_info_t *si = &slots[slot];
  if (!panel_show_slot_ex(slot, si->sectors, si->codec, si->total, si->raw_crc)) return SLR_PANEL_BUSY;
  cur_slot = slot;
  g_diag.sl_cur = slot;
  return SLR_OK;
}

uint8_t slide_show(uint8_t slot) { return start_show(slot); }

uint8_t slide_clean(uint8_t mode)
{
  if (mode > 2u) mode = 0u;
  if (panel_busy()) return SLR_PANEL_BUSY;
  if (!up_idle() || ps != P_IDLE || fl_busy() || slide_scanning() || clean_len) return SLR_FLASH_BUSY;
  static const uint8_t seq[3][5] = { {1, 0, 0, 0, 0}, {0, 1, 0, 0, 0}, {0, 1, 3, 2, 1} };
  static const uint8_t len[3] = { 1, 2, 5 };
  for (uint8_t i = 0; i < 5; i++) clean_seq[i] = seq[mode][i];
  if (!panel_show_fill(clean_seq[0])) return SLR_PANEL_BUSY;
  clean_len = len[mode]; clean_pos = 1;
  changes = 0;
  return SLR_OK;
}

uint8_t slide_next(void)
{
  uint8_t s = pick_next();
  if (!s) {
    for (uint8_t i = 1; i <= FL_MAX_SLOTS && !s; i++) if (slots[i].show) s = i;
  }
  if (!s) return SLR_BAD_SLOT;
  if (cfg.clean_n && batt_level() != BATT_CRIT && (uint8_t)(changes + 1u) >= cfg.clean_n) {
    uint8_t r = slide_clean(cfg.clean_mode);
    if (r != SLR_OK) return r;
    clean_slot = s;
    return SLR_OK;
  }
  uint8_t r = start_show(s);
  if (r == SLR_OK && changes < 255u) changes++;
  return r;
}

uint32_t slide_next_in_s(void)
{
  if (!cfg.enabled || due_s == 0xFFFFFFFFu) return 0xFFFFFFFFu;
  return (int32_t)(due_s - uptime_s) > 0 ? due_s - uptime_s : 0u;
}

bool slide_panel_event(uint8_t *status, uint8_t *err, uint8_t *src, uint8_t *shown)
{
  if (!event_pending) return false;
  event_pending = false;
  *status = ev_status; *err = ev_err; *src = ev_src; *shown = ev_shown;
  return true;
}

// ---- init / poll -------------------------------------------------------------------------------------------------------
void slide_init(void)
{
  fl_init();
  (void)fl_start_info();
  cfg_sec = FL_CFG_B;
  prog_sec = FL_CFG_B;
  max_gen = 0u;
  memset(slots, 0, sizeof(slots));
  rebuild_pool_bitmap();
  load_settings();
  panel_set_temp(cfg.temp_c);
  panel_set_auto_temp((cfg.flags & SLIDE_FLAG_AUTO_TEMP) != 0);
  panel_set_rotate((cfg.flags & SLIDE_FLAG_ROTATE_180) != 0);
  apply_led_cfg(&cfg);
  batt_set_thresholds((uint16_t)(2000u + 10u * cfg.batt_low), (uint16_t)(2000u + 10u * cfg.batt_crit));
  slide_apply_tx();
  last_us = RAIL_GetTime();
  rng ^= last_us;
  scan_wanted = true;
  scan_active = false;
  for (int guard = 0; guard < 400 && slide_scanning(); guard++) scan_poll();
  due_s = 0xFFFFFFFFu;
  if ((!PANEL_SPLASH_ENABLE || !(cfg.flags & SLIDE_FLAG_BOOT_SPLASH)) && cfg.enabled) {
    due_s = (uint32_t)cfg.interval_min * 60u;
  }
  g_diag.sl_cfgmask = cfg.mask;
}

void slide_poll(void)
{
  uint32_t now = RAIL_GetTime();
  acc_us += (uint32_t)(now - last_us);
  last_us = now;
  while (acc_us >= 1000000u) { acc_us -= 1000000u; uptime_s++; }

  bool busy = panel_busy();
  if (was_busy && !busy) {
    ev_status = (uint8_t)panel_status(); ev_err = panel_error(); ev_src = (uint8_t)panel_source(); ev_shown = panel_shown();
    event_pending = true;
    due_s = cfg.enabled ? uptime_s + (uint32_t)cfg.interval_min * 60u : 0xFFFFFFFFu;
  }
  was_busy = busy;
  if (clean_len && !busy) {
    if (clean_pos < clean_len) {
      if (panel_show_fill(clean_seq[clean_pos])) clean_pos++;
    } else {
      clean_len = 0; clean_pos = 0;
    }
  }
  if (clean_slot && !busy && !clean_len) {
    if (start_show(clean_slot) == SLR_OK) clean_slot = 0;
    else if (!panel_busy() && up_idle() && ps == P_IDLE && !fl_busy() && !slide_scanning() && !slots[clean_slot].show) clean_slot = 0;
  }

  if (tx_apply_due && (!ll_connected() || ll_free_us() > 2000u)) slide_apply_tx();
  persist_poll();
  scan_poll();

  batt_poll(uptime_s, !busy && ps == P_IDLE && up_idle() && !fl_busy() && !clean_len && (!ll_connected() || ll_free_us() > 2000u));
  if (cfg.enabled && due_s != 0xFFFFFFFFu && (int32_t)(uptime_s - due_s) >= 0 && !busy && batt_level() != BATT_CRIT) {
    if (slide_next() != SLR_OK) due_s = uptime_s + 30u;
  }
  g_diag.sl_due_s = slide_next_in_s();
}
