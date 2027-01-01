// SES V300 (RFRTx066A): non-blocking multi-profile Hanshow 420Q-N (JD79668, 400x300 BWRY) panel test runner.
#include <string.h>
#include "ble_panel_test.h"
#include "ble_panel.h"
#include "ble_ll.h"
#include "rail.h"
#include "em_device.h"

#define HALF_US       3u          // ~166 kHz bit-banged SPI clock (safe & fast for JD79668)
#define STEP_FREE_US  5000u
#define PT_W          400u
#define PT_H          300u
#define PT_ROW_BYTES  (PT_W / 4u) // 100 bytes/row (400 x 300 x 2 bpp = 30 000 B)

// Same 24-pin ZIF pins as ble_panel.c (RFRTx066A)
#define PORT_C        2
#define SDA_PIN       0
#define SCLK_PIN      1
#define CS_PIN        2
#define DC_PIN        3
#define RST_PIN       4
#define ONOFF_PIN     6
#define BUSY_PORT     0
#define BUSY_PIN      7

#define DEMCR      (*(volatile uint32_t *)0xE000EDFCu)
#define DWT_CTRL   (*(volatile uint32_t *)0xE0001000u)
#define DWT_CYCCNT (*(volatile uint32_t *)0xE0001004u)

typedef enum {
  PT_IDLE = 0,
  PT_PWR_A, PT_PWR_B, PT_PWR_C,
  PT_RST_1L, PT_RST_2H, PT_RST_2L, PT_RST_3H, PT_RST_WAIT,
  PT_READBACK,
  PT_INIT,
  PT_FAST_A5,
  PT_IMG,
  PT_DRF,
  PT_POF,
  PT_DSLP,
  PT_OFF_A, PT_OFF_B,
  PT_DONE
} pt_state_t;

typedef enum { PW_NONE = 0, PW_TIME, PW_BUSY } pt_wait_t;

static pt_state_t st = PT_IDLE;
static pt_wait_t wk = PW_NONE;
static uint32_t t_end, t_start, t_mark;
static uint8_t busy_err;
static bool busy_soft;
static uint8_t busy_bit;
static bool dcdc_on;
static uint32_t img_row;
static bool img_open;
static ptest_res_t res;
static bool res_ready;
static bool inited;
static uint32_t half_cycles = 114u;
static bool use_dwt;

static void dwt_init(void)
{
  DEMCR |= (1u << 24);
  DWT_CTRL |= 1u;
  uint32_t a = DWT_CYCCNT;
  for (volatile int i = 0; i < 50; i++) { }
  use_dwt = (DWT_CYCCNT != a);
  uint32_t mhz = SystemCoreClock / 1000000u;
  if (mhz == 0u) mhz = 38u;
  half_cycles = HALF_US * mhz;
}

static inline void delay_cycles(uint32_t n)
{
  if (use_dwt) {
    uint32_t t0 = DWT_CYCCNT;
    while ((uint32_t)(DWT_CYCCNT - t0) < n) { }
  } else {
    for (volatile uint32_t i = 0; i < n / 6u; i++) { }
  }
}

static inline void pc_set(int pin) { GPIO->P_SET[PORT_C].DOUT = 1u << pin; }
static inline void pc_clr(int pin) { GPIO->P_CLR[PORT_C].DOUT = 1u << pin; }
static inline void pc_put(int pin, uint32_t v) { if (v) pc_set(pin); else pc_clr(pin); }
static inline uint32_t sda_in(void) { return (GPIO->P[PORT_C].DIN >> SDA_PIN) & 1u; }
static inline bool busy_high(void) { return ((GPIO->P[BUSY_PORT].DIN >> BUSY_PIN) & 1u) != 0; }

static void set_mode(int port, int pin, uint32_t mode)
{
  if (pin < 8) {
    GPIO->P[port].MODEL = (GPIO->P[port].MODEL & ~(0xFu << (pin * 4))) | (mode << (pin * 4));
  } else {
    GPIO->P[port].MODEH = (GPIO->P[port].MODEH & ~(0xFu << ((pin - 8) * 4))) | (mode << ((pin - 8) * 4));
  }
}

static void sda_input(void)  { set_mode(PORT_C, SDA_PIN, 1); }
static void sda_output(void) { pc_clr(SDA_PIN); set_mode(PORT_C, SDA_PIN, 4); }

static void wbyte(uint32_t b)
{
  for (int k = 7; k >= 0; k--) {
    pc_clr(SCLK_PIN);
    pc_put(SDA_PIN, (b >> k) & 1u);
    delay_cycles(half_cycles);
    pc_set(SCLK_PIN);
    delay_cycles(half_cycles);
  }
  pc_clr(SCLK_PIN);
}

static uint32_t rbyte(void)
{
  uint32_t v = 0;
  for (int k = 0; k < 8; k++) {
    pc_clr(SCLK_PIN);
    delay_cycles(half_cycles);
    pc_set(SCLK_PIN);
    delay_cycles(half_cycles);
    v = (v << 1) | sda_in();
  }
  pc_clr(SCLK_PIN);
  return v;
}

// Per-byte CS framing (matches both Good Display GDEM042F52 and Hanshow factory 0x3AE60/0x3AF6C)
static void send_cmd(uint8_t c)
{
  pc_clr(DC_PIN);
  pc_clr(CS_PIN);
  wbyte(c);
  pc_set(CS_PIN);
  pc_set(DC_PIN);
}

static void send_data(uint8_t d)
{
  pc_set(DC_PIN);
  pc_clr(CS_PIN);
  wbyte(d);
  pc_set(CS_PIN);
}

static void cmd_list(const uint8_t *tbl)
{
  // Format: [cmd, len, data0..dataN-1], terminated by len == 0xFF
  while (tbl[1] != 0xFFu) {
    uint8_t c = tbl[0];
    uint8_t n = tbl[1];
    tbl += 2;
    send_cmd(c);
    for (uint8_t i = 0; i < n; i++) send_data(tbl[i]);
    tbl += n;
  }
}

static uint16_t read_cmd16(uint8_t c)
{
  pc_clr(CS_PIN);
  pc_clr(DC_PIN);
  wbyte(c);
  pc_set(DC_PIN);
  sda_input();
  uint32_t v = (rbyte() << 8) | rbyte();
  sda_output();
  pc_set(CS_PIN);
  pc_set(DC_PIN);
  return (uint16_t)v;
}

static void wait_ms(uint32_t ms, pt_state_t next)
{
  wk = PW_TIME;
  t_end = RAIL_GetTime() + ms * 1000u;
  st = next;
}

static void wait_busy(uint32_t ms, pt_state_t next, uint8_t e, bool soft, uint8_t bit)
{
  wk = PW_BUSY;
  t_mark = RAIL_GetTime();
  t_end = t_mark + ms * 1000u;
  busy_err = e;
  busy_soft = soft;
  busy_bit = bit;
  st = next;
}

// Profile init tables: [cmd, len, data...], sentinel [0, 0xFF]
static const uint8_t init_p1_hanshow[] = {
  0x4D, 1, 0x78,
  0xAE, 1, 0x8F,
  0xBD, 1, 0x80,
  0xB6, 1, 0x0F,
  0x00, 2, 0x07, 0x29,
  0x01, 2, 0x07, 0x00,
  0x03, 3, 0x10, 0x54, 0x44,
  0x06, 7, 0x0F, 0x00, 0x3F, 0x0A, 0x25, 0x2D, 0x18,
  0x30, 1, 0x08,
  0x50, 1, 0x37,
  0xF0, 1, 0x7D,
  0x61, 4, 0x01, 0x90, 0x01, 0x2C,
  0x00, 0xFF
};

static const uint8_t init_p2_gdem_norm[] = {
  0x4D, 1, 0x78,
  0x00, 2, 0x0F, 0x29,
  0x06, 7, 0x0D, 0x12, 0x24, 0x25, 0x12, 0x29, 0x10,
  0x30, 1, 0x08,
  0x50, 1, 0x37,
  0x61, 4, 0x01, 0x90, 0x01, 0x2C,
  0xAE, 1, 0xCF,
  0xB0, 1, 0x13,
  0xBD, 1, 0x07,
  0xBE, 1, 0xFE,
  0xE9, 1, 0x01,
  0x00, 0xFF
};

static const uint8_t init_p3_gdem_fast[] = {
  0x4D, 1, 0x78,
  0x00, 2, 0x0F, 0x29,
  0x01, 2, 0x07, 0x00,
  0x03, 3, 0x10, 0x54, 0x44,
  0x06, 7, 0x0F, 0x0A, 0x2F, 0x25, 0x22, 0x2E, 0x21,
  0x50, 1, 0x37,
  0x61, 4, 0x01, 0x90, 0x01, 0x2C,
  0xE3, 1, 0x22,
  0xB6, 1, 0x6F,
  0xB4, 1, 0xD0,
  0xE9, 1, 0x01,
  0x30, 1, 0x08,
  0x00, 0xFF
};

static const uint8_t init_p4_minimal[] = {
  0x00, 2, 0x0F, 0x29,
  0x50, 1, 0x37,
  0x61, 4, 0x01, 0x90, 0x01, 0x2C,
  0x00, 0xFF
};

static uint8_t pattern_byte(uint32_t row, uint32_t col_byte)
{
  static const uint8_t solid[4] = { 0x00u, 0x55u, 0xAAu, 0xFFu };
  if (res.pattern >= 1u && res.pattern <= 4u) return solid[res.pattern - 1u];
  if (res.pattern == 5u) {
    // 25x25 px 4-color checkerboard
    uint32_t tx = (col_byte * 4u) / 25u;
    uint32_t ty = row / 25u;
    return solid[(tx + ty) & 3u];
  }
  // Pattern 0: 4-color BWRY vertical bars (100 px = 25 bytes each) with 4 px contrasting top/bottom border
  if (row < 4u || row >= PT_H - 4u) return 0x00u;
  return solid[(col_byte / 25u) & 3u];
}

static void run(void)
{
  switch (st) {
    case PT_PWR_A:
      pc_set(ONOFF_PIN);
      pc_clr(SCLK_PIN); pc_clr(CS_PIN); pc_clr(DC_PIN); pc_clr(RST_PIN); pc_clr(SDA_PIN);
      set_mode(PORT_C, SCLK_PIN, 4); set_mode(PORT_C, CS_PIN, 4); set_mode(PORT_C, DC_PIN, 4);
      set_mode(PORT_C, RST_PIN, 4); set_mode(PORT_C, ONOFF_PIN, 4); set_mode(PORT_C, SDA_PIN, 4);
      set_mode(BUSY_PORT, BUSY_PIN, 1);
      wait_ms(100, PT_PWR_B);
      break;
    case PT_PWR_B:
      pc_clr(ONOFF_PIN);                 // PA/PC6 LOW = panel rail ON
      wait_ms(20, PT_PWR_C);
      break;
    case PT_PWR_C:
      pc_set(DC_PIN); pc_set(CS_PIN);
      if (busy_high()) res.busy_flags |= (1u << 0);
      pc_set(RST_PIN);
      wait_ms(20, PT_RST_1L);
      break;

    case PT_RST_1L:
      pc_clr(RST_PIN);
      wait_ms(res.profile == 1u ? 200u : 50u, PT_RST_2H);
      break;
    case PT_RST_2H:
      if (!busy_high()) res.busy_flags |= (1u << 1);
      pc_set(RST_PIN);
      if (res.profile == 1u) {
        wait_ms(20, PT_RST_2L);          // Hanshow factory dual 200 ms reset
      } else {
        wait_ms(50, PT_RST_WAIT);
      }
      break;
    case PT_RST_2L:
      pc_clr(RST_PIN);
      wait_ms(200, PT_RST_3H);
      break;
    case PT_RST_3H:
      if (!busy_high()) res.busy_flags |= (1u << 1);
      pc_set(RST_PIN);
      wait_ms(20, PT_RST_WAIT);
      break;

    case PT_RST_WAIT:
      // Wait up to 3 s for BUSY=1 after reset (soft so we still try readback/PON and report full telemetry)
      wait_busy(3000, PT_READBACK, 1u, true, 2u);
      break;

    case PT_READBACK:
      // Always capture SPI readback of 0x70, 0x71 (FLG), 0x40 (temp), 0x2F before init
      res.reg70 = read_cmd16(0x70u);
      res.reg71 = read_cmd16(0x71u);
      res.reg40 = read_cmd16(0x40u);
      res.reg2f = read_cmd16(0x2Fu);
      if (res.profile == 0u) {
        res.final_busy = busy_high() ? 1u : 0u;
        st = PT_OFF_A;                   // Profile 0: safe probe only, no DC/DC
      } else {
        st = PT_INIT;
      }
      break;

    case PT_INIT:
      if      (res.profile == 1u) cmd_list(init_p1_hanshow);
      else if (res.profile == 2u) cmd_list(init_p2_gdem_norm);
      else if (res.profile == 3u) cmd_list(init_p3_gdem_fast);
      else                        cmd_list(init_p4_minimal);
      send_cmd(0x04u);                   // PON: Power ON DC/DC
      dcdc_on = true;
      wait_busy(5000, (res.profile == 3u) ? PT_FAST_A5 : PT_IMG, 2u, false, 3u);
      break;

    case PT_FAST_A5:
      send_cmd(0xE0u); send_data(0x02u);
      send_cmd(0xE6u); send_data(0x5Au);
      send_cmd(0xA5u); send_data(0x00u);
      wait_busy(5000, PT_IMG, 3u, false, 3u);
      break;

    case PT_IMG: {
      if (!img_open) {
        send_cmd(0x10u);                 // DTM
        img_row = 0;
        img_open = true;
      }
      uint32_t rows_this = ll_connected() ? 2u : 8u;
      pc_set(DC_PIN);
      while (rows_this-- > 0u && img_row < PT_H) {
        pc_clr(CS_PIN);
        for (uint32_t c = 0; c < PT_ROW_BYTES; c++) wbyte(pattern_byte(img_row, c));
        pc_set(CS_PIN);
        img_row++;
      }
      if (img_row >= PT_H) {
        img_open = false;
        st = PT_DRF;
      }
      break;
    }

    case PT_DRF:
      send_cmd(0x12u);                   // DRF: Display Refresh
      send_data(0x00u);
      wait_busy(45000, PT_POF, 4u, false, 4u);
      break;

    case PT_POF:
      send_cmd(0x02u);                   // POF: Power OFF DC/DC
      send_data(0x00u);
      wait_busy(5000, PT_DSLP, 5u, true, 5u);
      break;

    case PT_DSLP:
      dcdc_on = false;
      send_cmd(0x07u);                   // DSLP: Deep Sleep
      send_data(0xA5u);
      res.final_busy = busy_high() ? 1u : 0u;
      wait_ms(20, PT_OFF_A);
      break;

    case PT_OFF_A:
      pc_clr(DC_PIN); pc_clr(RST_PIN); pc_clr(CS_PIN); pc_clr(SCLK_PIN); pc_clr(SDA_PIN);
      wait_ms(100, PT_OFF_B);
      break;

    case PT_OFF_B:
      pc_set(ONOFF_PIN);                 // PC6 HIGH = panel power OFF
      wait_ms(50, PT_DONE);
      break;

    case PT_DONE:
    case PT_IDLE:
    default:
      break;
  }
}

bool ptest_start(uint8_t profile, uint8_t pattern)
{
  if (st != PT_IDLE && st != PT_DONE) return false;
  if (panel_busy()) return false;
  if (profile >= PTEST_PROFILES || pattern >= PTEST_PATTERNS) return false;
  if (!inited) {
    CMU->CLKEN0 |= CMU_CLKEN0_GPIO;
    dwt_init();
    inited = true;
  }
  memset(&res, 0, sizeof(res));
  res.profile = profile;
  res.pattern = pattern;
  res_ready = false;
  dcdc_on = false;
  img_open = false;
  wk = PW_NONE;
  t_start = RAIL_GetTime();
  st = PT_PWR_A;
  return true;
}

void ptest_poll(void)
{
  if (st == PT_IDLE || st == PT_DONE) return;
  uint32_t now = RAIL_GetTime();
  if (wk == PW_TIME) {
    if ((int32_t)(now - t_end) < 0) return;
    wk = PW_NONE;
  } else if (wk == PW_BUSY) {
    if (busy_high()) {
      uint32_t dt_ms = (uint32_t)(now - t_mark) / 1000u;
      if (dt_ms > 0xFFFFu) dt_ms = 0xFFFFu;
      res.busy_flags |= (uint8_t)(1u << busy_bit);
      if (busy_bit == 2u && res.profile == 0u) res.pon_ms = (uint16_t)dt_ms;
      else if (busy_bit == 3u) res.pon_ms = (uint16_t)dt_ms;
      else if (busy_bit == 4u) res.drf_ms = (uint16_t)dt_ms;
      wk = PW_NONE;
    } else if ((int32_t)(now - t_end) >= 0) {
      wk = PW_NONE;
      if (!res.err) res.err = busy_err;
      if (!busy_soft) {
        res.final_busy = busy_high() ? 1u : 0u;
        st = dcdc_on ? PT_POF : PT_OFF_A;
        return;
      }
    } else {
      return;
    }
  }
  if (ll_connected() && ll_free_us() < STEP_FREE_US) return;
  run();
  if (st == PT_DONE) {
    uint32_t tot = (uint32_t)(RAIL_GetTime() - t_start) / 1000u;
    res.total_ms = (uint16_t)(tot > 0xFFFFu ? 0xFFFFu : tot);
    res_ready = true;
  }
}

bool ptest_busy(void) { return st != PT_IDLE && st != PT_DONE; }

bool ptest_take_result(ptest_res_t *out)
{
  if (!res_ready) return false;
  res_ready = false;
  *out = res;
  return true;
}
