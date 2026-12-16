#include "fw.h"
#include "motion.h"

enum ds4_body {
  DS4_TIMESTAMP = 10,
  DS4_GYRO = 13,
  DS4_ACCEL = 19
};

static int16_t clamp_int16(int32_t value)
{
  if (value > INT16_MAX) {
    return INT16_MAX;
  }
  if (value < INT16_MIN) {
    return INT16_MIN;
  }
  return (int16_t)value;
}

/* BMI160 at +-2000 dps gives 16.384 counts per dps. DS4 uses 16. */
static int16_t gyro_to_ds4(int32_t raw)
{
  return clamp_int16((raw * 125) >> 7);
}

/* BMI160 at +-8 g gives 4096 counts per g. DS4 uses 8192. */
static int16_t accel_to_ds4(int32_t raw)
{
  return clamp_int16(raw * 2);
}

static void put_int16(uint8_t *out, int16_t value)
{
  out[0] = (uint8_t)((uint16_t)value & 0xffu);
  out[1] = (uint8_t)((uint16_t)value >> 8);
}

/* Unit: 5.333 microseconds. The SysTick interrupt counts milliseconds. */
static uint16_t sensor_timestamp(void)
{
  uint32_t milliseconds;
  uint32_t value;
  uint32_t reload;
  do {
    milliseconds = SYSTICK_MS_COUNT;
    value = SYSTICK_VAL;
    reload = SYSTICK_LOAD;
  } while (milliseconds != SYSTICK_MS_COUNT);
  const uint32_t into_tick = (reload - value) * 1000u / (reload + 1u);
  const uint32_t microseconds = milliseconds * 1000u + into_tick;
  return (uint16_t)((microseconds * 3u) >> 4);
}

static void fill_motion(uint8_t *body)
{
  int16_t sample[6];
  if (motion_read_latest(sample) == 0) {
    return;
  }
  put_int16(body + DS4_GYRO + 0, gyro_to_ds4(-(int32_t)sample[4]));
  put_int16(body + DS4_GYRO + 2, gyro_to_ds4(sample[5]));
  put_int16(body + DS4_GYRO + 4, gyro_to_ds4(-(int32_t)sample[3]));
  put_int16(body + DS4_ACCEL + 0, accel_to_ds4(-(int32_t)sample[1]));
  put_int16(body + DS4_ACCEL + 2, accel_to_ds4(sample[2]));
  put_int16(body + DS4_ACCEL + 4, accel_to_ds4(-(int32_t)sample[0]));
  put_int16(body + DS4_TIMESTAMP, (int16_t)sensor_timestamp());
}

#if SN30_DS4_BUILDER_ARGUMENTS == 4
void ds4_report_with_motion(uint32_t buttons, uint32_t sticks, uint32_t extra, uint8_t *body)
{
  ds4_build_report(buttons, sticks, extra, body);
  fill_motion(body);
}
#else
void ds4_report_with_motion(uint32_t buttons, uint32_t sticks, uint8_t *body)
{
  ds4_build_report(buttons, sticks, body);
  fill_motion(body);
}
#endif
