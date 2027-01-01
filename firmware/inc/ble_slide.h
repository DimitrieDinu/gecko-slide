// SES V300 (Gecko Slide): slideshow logic & SLD2 dynamic 4 KiB sector-pool slot table.
// Slide slots 1..31 occupy 1..7 non-contiguous 4 KiB sectors each (raw 27,840 B or GSZ1 compressed).
// Settings are persisted in the top 2 sectors (FL_CFG_A / FL_CFG_B) as a 16-entry append-only ping-pong log.
#ifndef BLE_SLIDE_H
#define BLE_SLIDE_H

#include <stdint.h>
#include <stdbool.h>
#include "ble_flash.h"

#define SLIDE_FRAME_BYTES 27840u    // 480 x 232 x 2 bpp (V300 3.5" BWRY)
#define SLIDE_MASK_ALL    0xFFFFFFFEu // bits 1..31 (logical slots 1..31)

// slide_cfg_t.flags bits (persisted in settings log; old v2.4 saves have bits 4..7 = 0)
#define SLIDE_FLAG_DEEP_SLEEP  (1u << 0)  // EM2 deep sleep when BLE access window is closed
#define SLIDE_FLAG_AUTO_TEMP   (1u << 2)  // read temperature from panel's built-in sensor
#define SLIDE_FLAG_ROTATE_180  (1u << 3)  // rotate display 180 degrees
#define SLIDE_FLAG_LED_OFF     (1u << 4)  // stealth mode: disable runtime status LEDs (0 = ON)
#define SLIDE_FLAG_BOOT_SPLASH (1u << 5)  // draw boot splash on power-up (0 = OFF)
#define SLIDE_FLAG_LED_BRI_MSK 0xC0u      // bits 6..7: status LED brightness (0=low, 1=med, 2=high, 3=max)
#define SLIDE_FLAG_LED_BRI_SH  6u
#define SLIDE_FLAGS_MASK       0xFDu      // all defined bits (bit 1 reserved)

typedef struct {
  uint8_t  enabled;        // 1 = change the slide automatically
  uint8_t  mode;           // 0 = in order, 1 = random
  uint16_t interval_min;   // 1..1440 minutes between slide changes
  uint32_t mask;           // bit n (1..FL_MAX_SLOTS) = slot n takes part in the slideshow
  int8_t   temp_c;         // temperature handed to the panel (waveform choice)
  int8_t   tx_dbm;         // Bluetooth transmit power request, dBm
  uint8_t  nfc;            // 1 = a tap of a phone on the NFC chip also shows the next slide
  uint8_t  clean_mode;     // 0 white, 1 black then white, 2 full cycle (~2 min)
  uint8_t  batt_low;       // 2000 + 10 * value mV (default 70 = 2.70 V)
  uint8_t  batt_crit;      // 2000 + 10 * value mV (default 50 = 2.50 V)
  uint8_t  flags;          // SLIDE_FLAG_* bitfield
  uint8_t  clean_n;        // 0 = never; otherwise clean after every N slide changes
} slide_cfg_t;

typedef struct {
  bool     valid;                       // valid SLD2 record present
  bool     show;                        // valid and showable (raw 27,840 B or valid GSZ1)
  uint8_t  codec;                       // SLD_CODEC_RAW (0) or SLD_CODEC_GSZ1 (1)
  uint8_t  num_sectors;                 // 1..FL_SLD_MAX_SECS
  uint32_t generation;                  // monotonically increasing commit generation
  uint32_t total;                       // stored payload length in bytes
  uint32_t crc;                         // CRC32 of stored payload
  uint32_t raw_crc;                     // CRC32 of uncompressed 27,840 B frame
  uint8_t  sectors[FL_SLD_MAX_SECS];    // physical 4 KiB sector indices (0..fl_data_sectors()-1)
} slot_info_t;

// answers of slide_show() / slide_next()
#define SLR_OK         0
#define SLR_PANEL_BUSY 1
#define SLR_BAD_SLOT   2
#define SLR_FLASH_BUSY 3
#define SLR_LOCKED     4

const uint8_t *slide_secret(void);
void slide_init(void);
void slide_poll(void);
const slide_cfg_t *slide_cfg(void);
void slide_set_cfg(const slide_cfg_t *c);
uint8_t slide_show(uint8_t slot);
uint8_t slide_clean(uint8_t mode);
uint8_t slide_next(void);
void slide_rescan(void);
bool slide_scanning(void);
const slot_info_t *slide_slot(uint8_t slot);     // slot 1..31
uint8_t slide_current(void);
uint32_t slide_next_in_s(void);
uint32_t slide_uptime_s(void);
bool slide_deep_ok(void);
bool slide_flash_busy(void);
int16_t slide_tx_actual_ddbm(void);
void slide_apply_tx(void);
bool slide_panel_event(uint8_t *status, uint8_t *err, uint8_t *src, uint8_t *shown);

// SLD2 dynamic sector-pool helpers (used by ble_up.c & ble_ctl.c)
uint8_t  slide_free_sectors(void);
uint32_t slide_next_gen(void);
bool     slide_plan_alloc(uint8_t slot, uint8_t need, uint8_t out_secs[FL_SLD_MAX_SECS], bool *atomic);
void     slide_commit_slot(uint8_t slot, const slot_info_t *info);
void     slide_remove_slot(uint8_t slot);

#endif
