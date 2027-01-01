// SES V300: external SPI flash, see ble_flash.h
#include <string.h>
#include "ble_flash.h"
#include "ble_diag.h"
#include "ble_ll.h"
#include "rail.h"
#include "em_device.h"

// ---- pins: port (0 = A, 1 = B), pin number
#define CS_PORT   0
#define CS_PIN    5
#define CLK_PORT  0
#define CLK_PIN   0
#define MOSI_PORT 1
#define MOSI_PIN  0
#define MISO_PORT 0
#define MISO_PIN  4
#define PWR_PORT  0
#define PWR_PIN   6 // PA6: Q2 P-MOSFET high-side flash power switch (active LOW) on RFRTx066A

#define SLICE_PAGE_US  3200u
#define SLICE_READ_US  3200u
#define BUSY_TMO_US    3000000u

#define DEMCR      (*(volatile uint32_t *)0xE000EDFCu)
#define DWT_CTRL   (*(volatile uint32_t *)0xE0001000u)
#define DWT_CYCCNT (*(volatile uint32_t *)0xE0001004u)

volatile fl_result_t fl_res;
volatile bool fl_done;

typedef enum { S_IDLE, S_ERASE_WAIT, S_ERASE_VERIFY, S_PROG_WAIT, S_PROG_VERIFY, S_SCAN } fl_state_t;
static fl_state_t st;
static uint32_t geom_size = 0x40000u;                // default 256 KiB (W25X20CL); updated from JEDEC capacity byte
static uint8_t  geom_slots = 8u;                     // 8 slots (256 KiB) or 10 slots (512 KiB+)
static uint32_t wr_lo = 0x38000u, wr_hi = 0x3E000u;
static uint32_t cur_addr, off, t0, last_sr_us;
static uint8_t page_buf[FL_PAGE];
static uint32_t half_cycles = 19u;
static bool use_dwt;
static bool fl_powered, fl_pwrup;
static uint32_t fl_pwrup_us;

uint32_t fl_size(void)     { return geom_size; }
uint8_t  fl_slots(void)    { return geom_slots; }
uint32_t fl_test_lo(void)  { return FL_SLOT_BASE((uint32_t)geom_slots + 1u); }
uint32_t fl_test_end(void) { return geom_size - 2u * FL_SECTOR; }
uint32_t fl_cfg_a(void)    { return geom_size - 2u * FL_SECTOR; }
uint32_t fl_cfg_b(void)    { return geom_size - FL_SECTOR; }

static void fl_update_geom(uint32_t jedec)
{
  uint8_t mfr = (uint8_t)(jedec >> 16);
  uint8_t cap = (uint8_t)jedec;
  if (mfr != 0x00u && mfr != 0xFFu && cap >= 0x13u && cap <= 0x18u) {
    geom_size = 0x80000u;   // 512 KiB+ flash (e.g. W25Q40/W25X40/W25Q80) -> use 512 KiB layout, 10 slots
    geom_slots = FL_MAX_SLOTS;
  } else {
    geom_size = 0x40000u;   // 256 KiB flash (e.g. W25X20CL EF 30 12) or fallback -> 8 slots
    geom_slots = 8u;
  }
}

static inline uint32_t irq_off(void) { uint32_t p = __get_PRIMASK(); __disable_irq(); return p; }
static inline void irq_rest(uint32_t p) { if (!p) __enable_irq(); }

static inline void pin_set(int port, int pin) { GPIO->P_SET[port].DOUT = 1u << pin; }
static inline void pin_clr(int port, int pin) { GPIO->P_CLR[port].DOUT = 1u << pin; }
static inline uint32_t miso(void) { return (GPIO->P[MISO_PORT].DIN >> MISO_PIN) & 1u; }

static void setmode(int port, int pin, uint32_t mode)
{
  if (pin < 8) {
    GPIO->P[port].MODEL = (GPIO->P[port].MODEL & ~(0xFu << (pin * 4))) | (mode << (pin * 4));
  } else {
    GPIO->P[port].MODEH = (GPIO->P[port].MODEH & ~(0xFu << ((pin - 8) * 4))) | (mode << ((pin - 8) * 4));
  }
}

static void dwt_init(void)
{
  DEMCR |= (1u << 24);
  DWT_CTRL |= 1u;
  uint32_t a = DWT_CYCCNT;
  for (volatile int i = 0; i < 50; i++) { }
  use_dwt = (DWT_CYCCNT != a);
  uint32_t mhz = SystemCoreClock / 1000000u;
  if (mhz == 0) mhz = 38u;
  half_cycles = mhz / 2u;
  if (half_cycles < 12u) half_cycles = 12u;
}

static inline void dly(void)
{
  if (use_dwt) {
    uint32_t t0_c = DWT_CYCCNT;
    while ((uint32_t)(DWT_CYCCNT - t0_c) < half_cycles) { }
  } else {
    for (volatile uint32_t i = 0; i < 4u; i++) { }
  }
}

static void wbyte(uint32_t b)
{
  for (int k = 7; k >= 0; k--) {
    if ((b >> k) & 1u) pin_set(MOSI_PORT, MOSI_PIN); else pin_clr(MOSI_PORT, MOSI_PIN);
    dly();
    pin_set(CLK_PORT, CLK_PIN);
    dly();
    pin_clr(CLK_PORT, CLK_PIN);
  }
}

static uint32_t rbyte(void)
{
  uint32_t v = 0;
  for (int k = 0; k < 8; k++) {
    pin_set(CLK_PORT, CLK_PIN);
    dly();
    v = (v << 1) | miso();
    pin_clr(CLK_PORT, CLK_PIN);
    dly();
  }
  return v;
}

static inline void cs_low(void) { pin_clr(CS_PORT, CS_PIN); }
static inline void cs_high(void) { pin_set(CS_PORT, CS_PIN); dly(); dly(); }

static void cmd0(uint32_t c) { uint32_t p = irq_off(); cs_low(); wbyte(c); cs_high(); irq_rest(p); }
static uint32_t rd_reg(uint32_t c) { uint32_t p = irq_off(); cs_low(); wbyte(c); uint32_t v = rbyte(); cs_high(); irq_rest(p); return v; }
static void addr3(uint32_t a) { wbyte(a >> 16); wbyte(a >> 8); wbyte(a); }

void fl_set_range(uint32_t lo, uint32_t hi) { wr_lo = lo; wr_hi = hi; }

static void wait_us(uint32_t us) { uint32_t t = RAIL_GetTime(); while ((uint32_t)(RAIL_GetTime() - t) < us) { } }

// Non-blocking power-on of external SPI flash (PA6 active LOW -> Q2 P-MOSFET).
// Returns true once VCC has settled for 5 ms and 0xAB release-power-down has run.
static bool fl_ensure_power(void)
{
  if (fl_powered) return true;
  if (!fl_pwrup) {
    CMU->CLKEN0 |= CMU_CLKEN0_GPIO;
    pin_clr(PWR_PORT, PWR_PIN);
    setmode(PWR_PORT, PWR_PIN, 4);
    pin_set(CS_PORT, CS_PIN);
    pin_clr(CLK_PORT, CLK_PIN);
    pin_clr(MOSI_PORT, MOSI_PIN);
    setmode(CS_PORT, CS_PIN, 4);
    setmode(CLK_PORT, CLK_PIN, 4);
    setmode(MOSI_PORT, MOSI_PIN, 4);
    setmode(MISO_PORT, MISO_PIN, 1);
    fl_pwrup_us = RAIL_GetTime();
    fl_pwrup = true;
    return false;
  }
  if ((uint32_t)(RAIL_GetTime() - fl_pwrup_us) < 5000u) return false;
  if (ll_connected() && ll_free_us() < 1500u) return false;
  cmd0(0xAB);
  wait_us(60);
  fl_pwrup = false;
  fl_powered = true;
  return true;
}

static void fl_power_off(void)
{
  if (st != S_IDLE) return;
  CMU->CLKEN0 |= CMU_CLKEN0_GPIO;
  // Drive SPI outputs LOW and disable MISO input so zero current leaks into unpowered chip ESD diodes
  pin_clr(CS_PORT, CS_PIN);
  pin_clr(CLK_PORT, CLK_PIN);
  pin_clr(MOSI_PORT, MOSI_PIN);
  setmode(CS_PORT, CS_PIN, 4);
  setmode(CLK_PORT, CLK_PIN, 4);
  setmode(MOSI_PORT, MOSI_PIN, 4);
  setmode(MISO_PORT, MISO_PIN, 0);
  pin_set(PWR_PORT, PWR_PIN);            // PA6 HIGH -> Q2 OFF (0 uA external flash draw)
  setmode(PWR_PORT, PWR_PIN, 4);
  fl_powered = false;
  fl_pwrup = false;
}

void fl_deep_prep(bool enter)
{
  if (enter) fl_power_off();
  // On wake: remain powered OFF lazily until a flash operation actually runs.
}

void fl_init(void)
{
  CMU->CLKEN0 |= CMU_CLKEN0_GPIO;
  dwt_init();
  st = S_IDLE;
  fl_done = false;
  if (!ll_connected()) {
    while (!fl_ensure_power()) { }
    (void)fl_start_info();
    fl_done = false;
  }
  wr_lo = fl_test_lo();
  wr_hi = fl_test_end();
}

bool fl_busy(void) { return st != S_IDLE; }

static void finish(uint8_t result)
{
  fl_res.result = result;
  g_diag.fl_result = result;
  g_diag.fl_busy_us = fl_res.busy_us;
  st = S_IDLE;
  fl_done = true;
}

static void begin_op(uint8_t op)
{
  memset((void *)&fl_res, 0, sizeof(fl_res));
  fl_res.op = op;
  fl_res.result = FLR_RUNNING;
  g_diag.fl_op = op;
  g_diag.fl_result = FLR_RUNNING;
  fl_done = false;
}

bool fl_start_info(void)
{
  if (st != S_IDLE) return false;
  if (!fl_ensure_power()) return false;
  begin_op(1);
  uint32_t p = irq_off();
  cs_low(); wbyte(0x9F);
  uint32_t a = rbyte(), b = rbyte(), c = rbyte();
  cs_high();
  irq_rest(p);
  fl_res.jedec = (a << 16) | (b << 8) | c;
  fl_update_geom(fl_res.jedec);
  fl_res.sr1_last = (uint8_t)rd_reg(0x05);
  fl_res.sr2 = (uint8_t)rd_reg(0x35);
  fl_res.sr3 = (uint8_t)rd_reg(0x15);
  g_diag.fl_jedec = fl_res.jedec;
  g_diag.fl_sr = fl_res.sr1_last | ((uint32_t)fl_res.sr2 << 8) | ((uint32_t)fl_res.sr3 << 16);
  finish(FLR_OK);
  return true;
}

bool fl_start_erase(uint32_t addr)
{
  if (st != S_IDLE || (addr & (FL_SECTOR - 1u)) || addr < wr_lo || addr >= wr_hi) return false;
  if (!fl_ensure_power()) return false;
  if (ll_free_us() < 1500u) return false;
  begin_op(2);
  cur_addr = addr;
  uint32_t p = irq_off();
  cmd0(0x06);
  fl_res.sr1_wel = (uint8_t)rd_reg(0x05);
  if (!(fl_res.sr1_wel & 2u)) { irq_rest(p); finish(FLR_NO_WEL); return true; }
  cs_low(); wbyte(0x20); addr3(addr); cs_high();
  t0 = RAIL_GetTime();
  last_sr_us = t0;
  fl_res.sr1_first = (uint8_t)rd_reg(0x05);
  irq_rest(p);
  st = S_ERASE_WAIT;
  return true;
}

bool fl_start_program(uint32_t addr, const uint8_t *data)
{
  if (st != S_IDLE || (addr & (FL_PAGE - 1u)) || addr < wr_lo || addr >= wr_hi) return false;
  if (!fl_ensure_power()) return false;
  if (ll_free_us() < SLICE_PAGE_US) return false;
  begin_op(3);
  memcpy(page_buf, data, FL_PAGE);
  cur_addr = addr;
  uint32_t p = irq_off();
  cmd0(0x06);
  fl_res.sr1_wel = (uint8_t)rd_reg(0x05);
  if (!(fl_res.sr1_wel & 2u)) { irq_rest(p); finish(FLR_NO_WEL); return true; }
  cs_low(); wbyte(0x02); addr3(addr);
  for (uint32_t i = 0; i < FL_PAGE; i++) wbyte(page_buf[i]);
  cs_high();
  t0 = RAIL_GetTime();
  last_sr_us = t0;
  fl_res.sr1_first = (uint8_t)rd_reg(0x05);
  irq_rest(p);
  st = S_PROG_WAIT;
  return true;
}

bool fl_start_scan(uint32_t addr)
{
  if (st != S_IDLE || (addr & (FL_SECTOR - 1u)) || addr >= fl_size()) return false;
  if (!fl_ensure_power()) return false;
  begin_op(4);
  cur_addr = addr;
  off = 0;
  st = S_SCAN;
  return true;
}

static uint32_t read_slice(uint32_t a, const uint8_t *cmp)
{
  uint32_t bad = 0;
  uint32_t p = irq_off();
  cs_low(); wbyte(0x03); addr3(a);
  for (uint32_t i = 0; i < FL_PAGE; i++) {
    uint32_t v = rbyte();
    if (cmp ? (v != cmp[i]) : (v != 0xFFu)) bad++;
  }
  cs_high();
  irq_rest(p);
  return bad;
}

void fl_poll(void)
{
  if (fl_pwrup) (void)fl_ensure_power();
  if (st == S_IDLE) return;
  uint32_t now = RAIL_GetTime();
  switch (st) {
    case S_ERASE_WAIT:
    case S_PROG_WAIT:
      if ((uint32_t)(now - last_sr_us) < 1000u) return;
      last_sr_us = now;
      fl_res.sr1_last = (uint8_t)rd_reg(0x05);
      if (!(fl_res.sr1_last & 1u)) {
        fl_res.busy_us = now - t0;
        off = 0;
        st = (st == S_ERASE_WAIT) ? S_ERASE_VERIFY : S_PROG_VERIFY;
      } else if ((uint32_t)(now - t0) > BUSY_TMO_US) {
        fl_res.busy_us = now - t0;
        finish(FLR_BUSY_TMO);
      }
      return;
    case S_ERASE_VERIFY:
      if (ll_free_us() < SLICE_READ_US) { DIAG_INC(fl_blocked); return; }
      fl_res.nonff += read_slice(cur_addr + off, NULL);
      off += FL_PAGE;
      if (off >= FL_SECTOR) finish(fl_res.nonff ? FLR_NOT_BLANK : FLR_OK);
      return;
    case S_PROG_VERIFY:
      if (ll_free_us() < SLICE_READ_US) { DIAG_INC(fl_blocked); return; }
      fl_res.nonff = read_slice(cur_addr, page_buf);
      finish(fl_res.nonff ? FLR_VERIFY : FLR_OK);
      return;
    case S_SCAN:
      if (ll_free_us() < SLICE_READ_US) { DIAG_INC(fl_blocked); return; }
      fl_res.nonff += read_slice(cur_addr + off, NULL);
      off += FL_PAGE;
      if (off >= FL_SECTOR) finish(FLR_OK);
      return;
    default:
      return;
  }
}

bool fl_read_page(uint32_t addr, uint8_t *buf, uint32_t n)
{
  if (st != S_IDLE || n > FL_PAGE || addr + n > fl_size()) return false;
  if (!fl_ensure_power()) return false;
  if (ll_free_us() < (n > 32u ? SLICE_READ_US : 800u)) { DIAG_INC(fl_blocked); return false; }
  uint32_t p = irq_off();
  cs_low(); wbyte(0x03); addr3(addr);
  for (uint32_t i = 0; i < n; i++) buf[i] = (uint8_t)rbyte();
  cs_high();
  irq_rest(p);
  return true;
}

void fl_diag(uint32_t addr, uint8_t out[12]);
void fl_diag(uint32_t addr, uint8_t out[12])
{
  while (!fl_ensure_power()) { }
  uint32_t sv = half_cycles;
  cmd0(0xAB);
  wait_us(60);
  uint32_t p = irq_off();
  cs_low(); wbyte(0x9F);
  out[0] = (uint8_t)rbyte();
  out[1] = (uint8_t)rbyte();
  out[2] = (uint8_t)rbyte();
  cs_high();
  irq_rest(p);
  out[3] = (uint8_t)((use_dwt ? 0x80u : 0u) | (sv & 0x7Fu));

  p = irq_off();
  cmd0(0x06);
  out[4] = (uint8_t)rd_reg(0x05);
  cs_low(); wbyte(0x02); addr3(addr); wbyte(0x55); cs_high();
  out[5] = (uint8_t)rd_reg(0x05);
  irq_rest(p);
  wait_us(5000);
  out[6] = (uint8_t)rd_reg(0x05);
  p = irq_off();
  cs_low(); wbyte(0x03); addr3(addr); out[7] = (uint8_t)rbyte(); cs_high();
  irq_rest(p);

  half_cycles = 76u;
  p = irq_off();
  cmd0(0x06);
  out[8] = (uint8_t)rd_reg(0x05);
  cs_low(); wbyte(0x02); addr3(addr + 1u); wbyte(0xAA); cs_high();
  out[9] = (uint8_t)rd_reg(0x05);
  irq_rest(p);
  wait_us(5000);
  p = irq_off();
  cs_low(); wbyte(0x03); addr3(addr + 1u); out[10] = (uint8_t)rbyte(); cs_high();
  irq_rest(p);
  out[11] = (uint8_t)rd_reg(0x05);
  half_cycles = sv;
}
