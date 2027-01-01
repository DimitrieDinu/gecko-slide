// SES V300 (RFRTx066A): non-blocking multi-profile EPD test runner for Hanshow 420Q-N (JD79668, 400x300 BWRY).
// Shares the 24-pin ZIF GPIOs with ble_panel.c (mutually exclusive). Triggered on demand via BLE command 0x3B.
#ifndef BLE_PANEL_TEST_H
#define BLE_PANEL_TEST_H

#include <stdint.h>
#include <stdbool.h>

#define PTEST_PROFILES 5u   // 0=probe, 1=Hanshow-P11, 2=GDEM-Normal, 3=GDEM-Fast, 4=Minimal-MTP
#define PTEST_PATTERNS 6u   // 0=BWRY bars, 1=Black, 2=White, 3=Yellow, 4=Red, 5=Checkerboard

typedef struct {
  uint8_t  profile;
  uint8_t  pattern;
  uint8_t  err;             // 0=OK, 1=RST BUSY tmo, 2=PON tmo, 3=A5 tmo, 4=DRF tmo, 5=POF tmo
  uint8_t  busy_flags;      // bit0=pre-RST, bit1=during-RST-low, bit2=post-RST, bit3=post-PON, bit4=post-DRF, bit5=post-POF
  uint16_t pon_ms;          // PON busy duration (ms), or RST busy duration in profile 0
  uint16_t drf_ms;          // DRF refresh busy duration (ms)
  uint16_t reg70;           // SPI readback 0x70 (2 bytes BE)
  uint16_t reg71;           // SPI readback 0x71 (FLG status, 2 bytes BE)
  uint16_t reg40;           // SPI readback 0x40 (temp sensor, 2 bytes BE)
  uint16_t reg2f;           // SPI readback 0x2F (status/rev, 2 bytes BE)
  uint16_t total_ms;        // total elapsed ms
  uint8_t  final_busy;      // PA7 level before power-off
} ptest_res_t;

bool ptest_start(uint8_t profile, uint8_t pattern);
void ptest_poll(void);
bool ptest_busy(void);
bool ptest_take_result(ptest_res_t *out);

#endif
