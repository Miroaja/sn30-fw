#include "fw.h"

#if SN30_HAVE_PAIRING_MODULE

enum button_mask {
  BUTTON_IGNORED_BITS = 0x180000,
  BUTTON_PAIR = 0x40000,
  BUTTON_MODE_SWITCH = 0x20,
  BUTTON_MODE_DINPUT = 0x1000,
  BUTTON_MODE_DS4 = 0x2000,
  BUTTON_MODE_XINPUT = 0x10
};

enum mode_id {
  MODE_SWITCH = 0,
  MODE_DINPUT = 1,
  MODE_DS4 = 2,
  MODE_XINPUT = 3,
  MODE_NONE = 0xff
};

enum tuning {
  LINK_CONNECTED = 2,
  CLICK_MAXIMUM_MS = 500,
  MODE_HOLD_MS = 1500,
  USB_SWITCH_HOLD_MS = 1000,
  EVENT_LIVE_MODE_SWITCH = 0x20000000,
  SETTINGS_TAG_VALID = 0xa5,
  SETTINGS_TAG_PAIR_NEXT = 0xa6,
  SETTINGS_TAG_POWER_OFF = 0xff,
  POWER_LATCH_BIT = 0x2000,
  POWER_OFF_SPIN = 0x1000,
  POWER_OFF_DELAY_UNITS = 0x14,
  HCI_DISCOVERABLE_OFFSET = 0x278
};

#define GPIO_PORT_C 0x40011000u
#define HCI_STACK_HOLDER (*(volatile uint32_t *)0x2000038cu)
#define DISCOVERABLE_FLAG (*(volatile uint8_t *)0x20000095u)
#define EVENT_FLAGS (*(volatile uint32_t *)0x200000acu)
#define SETTINGS_MODE_HALFWORD (*(volatile uint16_t *)0x20000810u)

struct pairing_state {
  uint8_t pair_down;
  uint8_t click_allowed;
  uint8_t held_mode;
  uint8_t usb_fired;
  uint8_t usb_mode;
  uint16_t pair_polls;
  uint16_t mode_polls;
  uint16_t usb_polls;
};

static struct pairing_state pairing __attribute__((section(".pairing_state")));

static uint32_t is_pairing(void)
{
  if (g_state.usb_state != 0 || g_state.link == LINK_CONNECTED) {
    return 0;
  }
  const uint32_t stack = HCI_STACK_HOLDER;
  if (stack == 0) {
    return 0;
  }
  return *(volatile uint8_t *)(stack + HCI_DISCOVERABLE_OFFSET) != 0;
}

static uint32_t mode_for_buttons(uint32_t buttons)
{
  switch (buttons) {
  case BUTTON_MODE_SWITCH:
    return MODE_SWITCH;
  case BUTTON_MODE_DINPUT:
    return MODE_DINPUT;
  case BUTTON_MODE_DS4:
    return MODE_DS4;
  case BUTTON_MODE_XINPUT:
    return MODE_XINPUT;
  default:
    return MODE_NONE;
  }
}

static void power_off(void)
{
  fw_save_mode(SETTINGS_TAG_POWER_OFF, g_state.mode);
  fw_save_settings();
  for (volatile uint32_t spin = POWER_OFF_SPIN; spin != 0; spin--) {
  }
  fw_gpio_reset_bits(GPIO_PORT_C, POWER_LATCH_BIT);
  fw_delay_10ms(POWER_OFF_DELAY_UNITS);
}

static void restart_in_mode(uint32_t mode)
{
  fw_save_mode(SETTINGS_TAG_PAIR_NEXT, mode);
  fw_save_settings();
  fw_system_reset();
  for (;;) {
  }
}

static void pair_button_step(uint32_t buttons, uint32_t pairing_now)
{
  if (buttons == BUTTON_PAIR) {
    if (pairing.pair_down == 0) {
      pairing.pair_down = 1;
      pairing.pair_polls = 0;
      pairing.click_allowed = pairing_now != 0;
    } else if (pairing.pair_polls < UINT16_MAX) {
      pairing.pair_polls++;
    }
    return;
  }
  if (pairing.pair_down != 0) {
    pairing.pair_down = 0;
    if (pairing.click_allowed != 0 && pairing.pair_polls <= fw_ticks_for_ms(CLICK_MAXIMUM_MS)) {
      power_off();
    }
  }
}

static void mode_hold_step(uint32_t buttons, uint32_t pairing_now)
{
  const uint32_t mode = pairing_now != 0 ? mode_for_buttons(buttons) : MODE_NONE;
  if (mode == MODE_NONE || mode != pairing.held_mode) {
    pairing.held_mode = (uint8_t)mode;
    pairing.mode_polls = 0;
    return;
  }
  if (pairing.mode_polls < UINT16_MAX) {
    pairing.mode_polls++;
  }
  if (pairing.mode_polls >= fw_ticks_for_ms(MODE_HOLD_MS)) {
    restart_in_mode(mode);
  }
}

static void usb_switch_step(uint32_t buttons)
{
  const uint32_t mode = (g_state.usb_state != 0 && (buttons & BUTTON_PAIR) != 0) ? mode_for_buttons(buttons & ~(uint32_t)BUTTON_PAIR) : MODE_NONE;
  if (mode == MODE_NONE) {
    pairing.usb_mode = MODE_NONE;
    pairing.usb_polls = 0;
    pairing.usb_fired = 0;
    return;
  }
  if (mode != pairing.usb_mode) {
    pairing.usb_mode = (uint8_t)mode;
    pairing.usb_polls = 0;
    pairing.usb_fired = 0;
    return;
  }
  if (pairing.usb_polls < UINT16_MAX) {
    pairing.usb_polls++;
  }
  if (pairing.usb_fired == 0 && pairing.usb_polls >= fw_ticks_for_ms(USB_SWITCH_HOLD_MS)) {
    pairing.usb_fired = 1;
    if (mode != g_state.mode) {
      g_state.pending_mode = (uint8_t)mode;
      EVENT_FLAGS |= EVENT_LIVE_MODE_SWITCH;
    }
  }
}

uint32_t pairing_scan_buttons(void)
{
  const uint32_t raw = fw_scan_buttons();
  const uint32_t buttons = raw & ~(uint32_t)BUTTON_IGNORED_BITS;
  const uint32_t pairing_now = is_pairing();
  pair_button_step(buttons, pairing_now);
  mode_hold_step(buttons, pairing_now);
  usb_switch_step(buttons);
  return raw;
}

void pairing_settings_load(uint32_t reload)
{
  fw_settings_load(reload);
  pairing.pair_down = 0;
  pairing.click_allowed = 0;
  pairing.held_mode = MODE_NONE;
  pairing.pair_polls = 0;
  pairing.mode_polls = 0;
  pairing.usb_fired = 0;
  pairing.usb_mode = MODE_NONE;
  pairing.usb_polls = 0;
  const uint16_t saved = SETTINGS_MODE_HALFWORD;
  if ((saved >> 8) == SETTINGS_TAG_PAIR_NEXT) {
    DISCOVERABLE_FLAG = 1;
    fw_save_mode(SETTINGS_TAG_VALID, saved & 0xffu);
    fw_save_settings();
  }
}

#endif
