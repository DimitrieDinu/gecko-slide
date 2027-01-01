// SES V300 (Gecko Slide): e-paper panel update (PDi 3.5" BWRY, chip 0x0B04 / 0x0D04) as a NON-blocking state machine.
// Streams raw or GSZ1-compressed frames from SLD2 non-contiguous external flash sectors, supporting software 180° rotation.
#ifndef BLE_PANEL_H
#define BLE_PANEL_H

#include <stdint.h>
#include <stdbool.h>
#include "ble_flash.h"

#define PANEL_SPLASH_ENABLE 1   // 0 = no boot splash

// panel pins (EFR32FG22 port C): SDA PC0, SCLK PC1, CS PC2, DC PC3, RST PC4, ON/OFF PC6; BUSY PA7 (input)

#define PANEL_FRAME_BYTES 27840u    // 480 x 232 x 2 bpp (V300 3.5" BWRY, chip 0x0B04)

typedef enum { PSRC_NONE = 0, PSRC_SPLASH = 1, PSRC_SLOT = 2, PSRC_FILL = 3 } panel_src_t;
typedef enum { PST_IDLE = 0, PST_RUNNING = 1, PST_DONE_OK = 2, PST_DONE_ERR = 3 } panel_status_t;

void panel_start(void);
void panel_poll(void);
bool panel_show_splash(void);
bool panel_show_slot_ex(uint8_t slot, const uint8_t sectors[FL_SLD_MAX_SECS],
                        uint8_t codec, uint32_t stored_bytes, uint32_t raw_crc);
bool panel_show_fill(uint8_t code);                  // 0 black, 1 white, 2 yellow, 3 red
void panel_set_rotate(bool on);
void panel_set_auto_temp(bool on);
bool panel_temp_sensor(int8_t *celsius);
int8_t panel_temp_used(void);
void panel_set_temp(int8_t celsius);

bool panel_busy(void);
bool panel_done(void);
panel_status_t panel_status(void);
uint8_t panel_error(void);
panel_src_t panel_source(void);
uint8_t panel_shown(void);
uint32_t panel_count(void);
uint32_t panel_last_ms(void);
bool panel_flash_busy(void);

#endif
