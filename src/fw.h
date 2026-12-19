#ifndef SN30_FW_H
#define SN30_FW_H

#include <stddef.h>
#include <stdint.h>

#include "target.h"

#define FW_FUNCTION(name, address, return_type, arguments) \
  static return_type(*const name) arguments = (return_type(*) arguments)((address) | 1u)

struct controller_state {
  uint8_t pad_00[2];
  uint8_t motion_requested; /* +0x02: set by vendor command 0x1f, which also runs the BMI160 init */
  uint8_t pad_03[5];
  uint8_t usb_state; /* +0x08: 1 or 2 while the USB cable is in use, 0 on battery */
  uint8_t link; /* +0x09: 2 selects the report-send path that uses the Bluetooth stack */
  uint8_t pad_0a[2];
  uint8_t ds4_full_report; /* +0x0c: 1 selects the full 0x4f byte Bluetooth DS4 report */
  uint8_t pad_0d[5];
  uint8_t mode; /* +0x12: 0 Switch, 1 D-input, 2 DS4 (macOS), 3 XInput */
  uint8_t pending_mode; /* +0x13: mode that the live switch (event bit 29) applies */
  uint8_t pad_14[4];
  uint8_t settings_dirty; /* +0x18: set when the settings shadow changed; FUN_08010f80 then writes flash */
  uint8_t pad_19[5];
  uint8_t switch_imu_history; /* +0x1e: V2.07 Switch report keeps the last samples instead of reading three times */
  uint8_t pad_1f[4];
  uint8_t dinput_extended; /* +0x23: V2.07 D-input sends report 4 with motion data */
};

_Static_assert(offsetof(struct controller_state, motion_requested) == 0x02, "state layout");
_Static_assert(offsetof(struct controller_state, usb_state) == 0x08, "state layout");
_Static_assert(offsetof(struct controller_state, link) == 0x09, "state layout");
_Static_assert(offsetof(struct controller_state, ds4_full_report) == 0x0c, "state layout");
_Static_assert(offsetof(struct controller_state, mode) == 0x12, "state layout");
_Static_assert(offsetof(struct controller_state, pending_mode) == 0x13, "state layout");
_Static_assert(offsetof(struct controller_state, settings_dirty) == 0x18, "state layout");
_Static_assert(offsetof(struct controller_state, switch_imu_history) == 0x1e, "state layout");
_Static_assert(offsetof(struct controller_state, dinput_extended) == 0x23, "state layout");

#define g_state (*(volatile struct controller_state *)0x20000000u)

struct bmi160_sample {
  int16_t gyro_x;
  int16_t gyro_y;
  int16_t gyro_z;
  int16_t accel_x;
  int16_t accel_y;
  int16_t accel_z;
};

_Static_assert(sizeof(struct bmi160_sample) == 12, "bmi160 sample size");

enum bmi160 {
  BMI160_I2C_ADDRESS_WRITE = 0xd0,
  BMI160_REG_DATA_GYRO_X_LOW = 0x0c
};

FW_FUNCTION(sample_motion, SN30_SAMPLE_MOTION, uint32_t, (uint32_t i2c_address, uint32_t reg, uint8_t *out, uint32_t length));
#if SN30_DS4_BUILDER_ARGUMENTS == 4
FW_FUNCTION(ds4_build_report, SN30_DS4_BUILDER, void, (uint32_t buttons, uint32_t sticks, uint32_t extra, uint8_t *body));
#else
FW_FUNCTION(ds4_build_report, SN30_DS4_BUILDER, void, (uint32_t buttons, uint32_t sticks, uint8_t *body));
#endif

#if SN30_HAVE_MOTION_MODULE
FW_FUNCTION(fw_write_register, SN30_WRITE_REGISTER, uint32_t, (uint32_t reg, uint32_t value));
FW_FUNCTION(fw_read_register, SN30_READ_REGISTER, uint32_t, (uint32_t reg));
FW_FUNCTION(fw_delay, SN30_DELAY, void, (uint32_t units));
FW_FUNCTION(fw_original_motion_getter, SN30_MOTION_GETTER, uint32_t, (int16_t *out));
FW_FUNCTION(fw_original_switch_fill, SN30_SWITCH_FILL, void, (uint8_t *report));
FW_FUNCTION(fw_switch_tail, SN30_SWITCH_TAIL, void, (uint8_t *report_plus_3));
FW_FUNCTION(fw_zero_fill, SN30_ZERO_FILL, void, (void *destination, uint32_t length));
#endif

#if SN30_HAVE_PAIRING_MODULE
FW_FUNCTION(fw_scan_buttons, SN30_SCAN_BUTTONS, uint32_t, (void));
FW_FUNCTION(fw_settings_load, SN30_SETTINGS_LOAD, void, (uint32_t reload));
FW_FUNCTION(fw_save_mode, SN30_SAVE_MODE, void, (uint32_t tag, uint32_t mode));
FW_FUNCTION(fw_save_settings, SN30_SAVE_SETTINGS, void, (void));
FW_FUNCTION(fw_system_reset, SN30_SYSTEM_RESET, void, (void));
FW_FUNCTION(fw_gpio_reset_bits, SN30_GPIO_RESET_BITS, void, (uint32_t port, uint32_t bits));
FW_FUNCTION(fw_delay_10ms, SN30_DELAY_10MS, void, (uint32_t units));
FW_FUNCTION(fw_ticks_for_ms, SN30_TICKS_FOR_MS, uint32_t, (uint32_t milliseconds));
#endif

#define SYSTICK_LOAD (*(volatile uint32_t *)0xe000e014u)
#define SYSTICK_VAL (*(volatile uint32_t *)0xe000e018u)
#define SYSTICK_MS_COUNT (*(volatile uint32_t *)SN30_SYSTICK_MS)

/* The SysTick interrupt (reload 359999) comes every 5 ms and the vendor counter at SN30_SYSTICK_MS counts these
 * interrupts, not milliseconds. Measured on a unit: the timestamp of a report ran exactly 5 times too slow with
 * 1000 us per count. */
enum { SYSTICK_PERIOD_US = 5000 };

/* Microseconds since power on, modulo 2^32 (it wraps after 71.6 minutes, and hosts subtract it as unsigned).
 * The counter gives the whole periods, the SysTick value gives the part of the current period. */
static inline uint32_t uptime_microseconds(void)
{
  uint32_t periods;
  uint32_t value;
  uint32_t reload;
  do {
    periods = SYSTICK_MS_COUNT;
    value = SYSTICK_VAL;
    reload = SYSTICK_LOAD;
  } while (periods != SYSTICK_MS_COUNT);
  const uint32_t into_period = (reload - value) * (uint32_t)SYSTICK_PERIOD_US / (reload + 1u);
  return periods * (uint32_t)SYSTICK_PERIOD_US + into_period;
}

#endif
