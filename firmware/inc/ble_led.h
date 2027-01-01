// SES-imagotag V300 3.5" (RFRTx066A): onboard boost LED driver (PC7 EN + PB1..PB4 G/R/B/W)
#ifndef BLE_LED_H
#define BLE_LED_H

#include <stdint.h>
#include <stdbool.h>

typedef enum {
  LED_MODE_OFF = 0,         // Access window closed / idle sleep (boost OFF)
  LED_MODE_ADVERTISING,     // Waiting for BLE connection (Blue heartbeat)
  LED_MODE_CONNECTED,       // BLE connected, idle (Green pulse)
  LED_MODE_REFRESH,         // E-paper panel update in progress (White pulse)
  LED_MODE_TRANSFER,        // Active BLE upload / OTA transfer (fast White/Blue toggle)
  LED_MODE_OTA_REBOOT       // OTA committed, rebooting shortly (rapid Green+White flash)
} led_mode_t;

void led_init(void);
void led_set_config(bool enabled, uint8_t brightness);   // enabled: status blinks on/off; brightness: 0=low, 1=med, 2=high, 3=max
void led_find_start(uint8_t seconds);                    // non-blocking max-power R->G->B->W->ALL strobe sequence (1..30 s)
bool led_find_active(void);
void led_boot_sequence(void);
void led_poll(led_mode_t mode);

#endif
