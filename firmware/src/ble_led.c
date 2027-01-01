// SES-imagotag V300 3.5" (RFRTx066A): onboard LED boost (U6 EN = PC7) + 4 low-side switches:
//   PB1 = Green (Q7), PB2 = Red (Q6), PB3 = Blue (Q5), PB4 = White (Q4)
// Brightness dimming: keep U6 boost (PC7) steady during an active blink window and PWM the
// low-side cathode switches (PB1..PB4) at ~3-5% duty so LEDs are eye-friendly without fighting U6.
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

// Low-side PWM pulse width (us) per ~2 ms main-loop tick (~2.5% duty = ~40x dimmer)
#define LED_PWM_PULSE_US 45u

static void set_pushpull(uint32_t port, uint32_t pin)
{
  if (pin < 8u) {
    GPIO->P[port].MODEL = (GPIO->P[port].MODEL & ~(0xFu << (pin * 4u))) | (4u << (pin * 4u));
  } else {
    GPIO->P[port].MODEH = (GPIO->P[port].MODEH & ~(0xFu << ((pin - 8u) * 4u))) | (4u << ((pin - 8u) * 4u));
  }
}

static inline void wait_us(uint32_t us)
{
  uint32_t t0 = RAIL_GetTime();
  while ((uint32_t)(RAIL_GetTime() - t0) < us) { }
}

static void boost_set(bool on)
{
  if (on) {
    GPIO->P_SET[LED_EN_PORT].DOUT = (1u << LED_EN_PIN);
  } else {
    GPIO->P_CLR[LED_PORT].DOUT = LED_ALL_MASK;
    GPIO->P_CLR[LED_EN_PORT].DOUT = (1u << LED_EN_PIN);
  }
}

// Drive dimmed low-side PWM for duration_ms (blocking, used only during boot sequence)
static void led_pwm_blocking(uint32_t mask, uint32_t duration_ms)
{
  mask &= LED_ALL_MASK;
  if (mask == 0u) {
    boost_set(false);
    for (uint32_t ms = 0; ms < duration_ms; ms++) {
      sys_feed();
      wait_us(1000u);
    }
    return;
  }
  boost_set(true);
  // 1 kHz PWM at 4.5% duty (45 us ON, 955 us OFF) on low-side switches PB1..PB4
  for (uint32_t ms = 0; ms < duration_ms; ms++) {
    sys_feed();
    GPIO->P_CLR[LED_PORT].DOUT = LED_ALL_MASK & ~mask;
    GPIO->P_SET[LED_PORT].DOUT = mask;
    wait_us(LED_PWM_PULSE_US);
    GPIO->P_CLR[LED_PORT].DOUT = LED_ALL_MASK;
    wait_us(1000u - LED_PWM_PULSE_US);
  }
  boost_set(false);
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
  // Dimmed R -> G -> B -> W chase, then 3-blink version signature derived from FW_VERSION
  static const uint32_t seq[4] = {
    LED_RED_BIT, LED_GREEN_BIT, LED_BLUE_BIT, LED_WHITE_BIT
  };
  static const uint32_t palette[4] = {
    LED_RED_BIT, LED_GREEN_BIT, LED_BLUE_BIT, LED_WHITE_BIT
  };
  for (uint32_t i = 0; i < 4u; i++) {
    led_pwm_blocking(seq[i], 55u);
    led_pwm_blocking(0u, 30u);
  }
  led_pwm_blocking(0u, 120u);
  uint32_t sig = ((uint32_t)FW_VERSION_MAJOR * 13u) ^ ((uint32_t)FW_VERSION_MINOR * 7u) ^ ((uint32_t)FW_VERSION_PATCH * 3u);
  for (uint32_t i = 0; i < 3u; i++) {
    led_pwm_blocking(palette[(sig >> (i * 2u)) & 3u], 200u);
    led_pwm_blocking(0u, 120u);
  }
}

void led_poll(led_mode_t mode)
{
  static led_mode_t last_mode = LED_MODE_OFF;
  static uint32_t t_origin = 0u;
  static uint32_t t_last_pwm = 0u;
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
      // Dim Blue heartbeat: 60 ms blink every 1500 ms
      if ((dt_ms % 1500u) < 60u) {
        mask = LED_BLUE_BIT;
      }
      break;

    case LED_MODE_CONNECTED:
      // Dim Green pulse: 80 ms blink every 2500 ms
      if ((dt_ms % 2500u) < 80u) {
        mask = LED_GREEN_BIT;
      }
      break;

    case LED_MODE_TRANSFER:
      // Dim alternating Blue / White (120 ms each) during OTA or upload
      mask = ((dt_ms / 120u) & 1u) ? LED_WHITE_BIT : LED_BLUE_BIT;
      break;

    case LED_MODE_OTA_REBOOT:
      // Dim rapid Green + White flash right before OTA reboot
      if ((dt_ms % 120u) < 60u) {
        mask = LED_GREEN_BIT | LED_WHITE_BIT;
      }
      break;
  }

  if (mask == 0u) {
    boost_set(false);
    return;
  }

  // Keep U6 boost steady ON during the blink window, emit a 45 us low-side PWM pulse every 1.5 ms (~3% duty)
  boost_set(true);
  if ((uint32_t)(now - t_last_pwm) >= 1500u) {
    t_last_pwm = now;
    GPIO->P_CLR[LED_PORT].DOUT = LED_ALL_MASK & ~mask;
    GPIO->P_SET[LED_PORT].DOUT = mask;
    wait_us(LED_PWM_PULSE_US);
    GPIO->P_CLR[LED_PORT].DOUT = LED_ALL_MASK;
  }
}
