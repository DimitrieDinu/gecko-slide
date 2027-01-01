// SES-imagotag V300 3.5" (RFRTx066A): onboard LED boost (U6 EN = PC7) + 4 low-side switches:
//   PB1 = Green (Q7), PB2 = Red (Q6), PB3 = Blue (Q5), PB4 = White (Q4)
#include "ble_led.h"
#include "ble_sys.h"
#include "rail.h"
#include "em_device.h"

#define LED_EN_PORT   2u  // Port C
#define LED_EN_PIN    7u  // PC7 (U6 boost EN, active HIGH)

#define LED_PORT      1u  // Port B
#define LED_GREEN_BIT (1u << 1) // PB1
#define LED_RED_BIT   (1u << 2) // PB2
#define LED_BLUE_BIT  (1u << 3) // PB3
#define LED_WHITE_BIT (1u << 4) // PB4
#define LED_ALL_MASK  (LED_GREEN_BIT | LED_RED_BIT | LED_BLUE_BIT | LED_WHITE_BIT)

static void set_pushpull(uint32_t port, uint32_t pin)
{
  if (pin < 8u) {
    GPIO->P[port].MODEL = (GPIO->P[port].MODEL & ~(0xFu << (pin * 4u))) | (4u << (pin * 4u));
  } else {
    GPIO->P[port].MODEH = (GPIO->P[port].MODEH & ~(0xFu << ((pin - 8u) * 4u))) | (4u << ((pin - 8u) * 4u));
  }
}

static void led_set_mask(uint32_t mask)
{
  mask &= LED_ALL_MASK;
  if (mask == 0u) {
    GPIO->P_CLR[LED_PORT].DOUT = LED_ALL_MASK;
    GPIO->P_CLR[LED_EN_PORT].DOUT = (1u << LED_EN_PIN);
  } else {
    GPIO->P_SET[LED_EN_PORT].DOUT = (1u << LED_EN_PIN);
    GPIO->P_CLR[LED_PORT].DOUT = LED_ALL_MASK & ~mask;
    GPIO->P_SET[LED_PORT].DOUT = mask;
  }
}

static void wait_ms(uint32_t ms)
{
  uint32_t t0 = RAIL_GetTime();
  uint32_t us = ms * 1000u;
  while ((uint32_t)(RAIL_GetTime() - t0) < us) { }
}

void led_init(void)
{
  CMU->CLKEN0 |= CMU_CLKEN0_GPIO;
  GPIO->P_CLR[LED_EN_PORT].DOUT = (1u << LED_EN_PIN);
  GPIO->P_CLR[LED_PORT].DOUT = LED_ALL_MASK;
  set_pushpull(LED_EN_PORT, LED_EN_PIN);
  set_pushpull(LED_PORT, 1u);
  set_pushpull(LED_PORT, 2u);
  set_pushpull(LED_PORT, 3u);
  set_pushpull(LED_PORT, 4u);
}

void led_boot_sequence(void)
{
  // Quick R -> G -> B -> W chase, then 3-blink version signature derived from FW_VERSION
  static const uint32_t seq[] = {
    LED_RED_BIT, LED_GREEN_BIT, LED_BLUE_BIT, LED_WHITE_BIT
  };
  static const uint32_t palette[4] = {
    LED_RED_BIT, LED_GREEN_BIT, LED_BLUE_BIT, LED_WHITE_BIT
  };
  for (uint32_t i = 0; i < 4u; i++) {
    sys_feed();
    led_set_mask(seq[i]);
    wait_ms(40u);
    led_set_mask(0u);
    wait_ms(25u);
  }
  wait_ms(100u);
  // Version signature: 3 distinct color flashes based on (MAJOR, MINOR, PATCH)
  uint32_t sig = ((uint32_t)FW_VERSION_MAJOR * 13u) ^ ((uint32_t)FW_VERSION_MINOR * 7u) ^ ((uint32_t)FW_VERSION_PATCH * 3u);
  for (uint32_t i = 0; i < 3u; i++) {
    sys_feed();
    led_set_mask(palette[(sig >> (i * 2u)) & 3u]);
    wait_ms(180u);
    led_set_mask(0u);
    wait_ms(120u);
  }
}

void led_poll(led_mode_t mode)
{
  static led_mode_t last_mode = LED_MODE_OFF;
  static uint32_t t_origin = 0u;
  uint32_t now = RAIL_GetTime();

  if (mode != last_mode) {
    last_mode = mode;
    t_origin = now;
  }

  uint32_t dt_ms = (uint32_t)(now - t_origin) / 1000u;
  uint32_t mask = 0u;

  switch (mode) {
    case LED_MODE_OFF:
      mask = 0u;
      break;

    case LED_MODE_ADVERTISING:
      // Gentle Blue heartbeat: 15 ms ON every 1500 ms
      if ((dt_ms % 1500u) < 15u) {
        mask = LED_BLUE_BIT;
      }
      break;

    case LED_MODE_CONNECTED:
      // Gentle Green pulse: 20 ms ON every 2500 ms
      if ((dt_ms % 2500u) < 20u) {
        mask = LED_GREEN_BIT;
      }
      break;

    case LED_MODE_TRANSFER:
      // Fast alternating Blue / White (100 ms each) during OTA or upload
      mask = ((dt_ms / 100u) & 1u) ? LED_WHITE_BIT : LED_BLUE_BIT;
      break;

    case LED_MODE_OTA_REBOOT:
      // Rapid Green + White flash (60 ms ON / 60 ms OFF) right before OTA reboot
      if ((dt_ms % 120u) < 60u) {
        mask = LED_GREEN_BIT | LED_WHITE_BIT;
      }
      break;
  }

  led_set_mask(mask);
}
