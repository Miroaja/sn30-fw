#include "fw.h"

#if SN30_HAVE_MOTION_MODULE

/* V2.07 has an extended D-input report (accelerometer, gyroscope, timestamp after the buttons) that a host
 * had to request with feature report 6, and that replaced the normal report. A byte patch gives it the id of
 * the normal report (3) and the HID descriptors declare its tail as vendor data, so any host still sees a
 * normal gamepad. This wrapper turns the extended form on at all times in D-input mode. */

enum { D_INPUT_MODE = 1 };

FW_FUNCTION(fw_send_input_report, SN30_DISPATCHER, void, (uint32_t buttons, uint32_t sticks, uint32_t extra));

void dinput_force_extended(uint32_t buttons, uint32_t sticks, uint32_t extra)
{
  if (g_state.mode == D_INPUT_MODE) {
    g_state.dinput_extended = 1u;
  }
  fw_send_input_report(buttons, sticks, extra);
}

/* The vendor clock for the timestamp of the report (FUN_080067cc) never goes back: it returns the larger of
 * the new value and the last one. The new value is a 32 bit count of microseconds, so after 71.6 minutes it
 * wraps, is smaller than the stored maximum for ever, and the timestamp stays fixed until the next power
 * off. Hosts that integrate the gyroscope then have no time base. This clock wraps like the host expects. */
uint32_t dinput_timestamp(void)
{
  return uptime_microseconds();
}

#endif
