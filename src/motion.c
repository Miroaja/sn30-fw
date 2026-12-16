#include "fw.h"
#include "motion.h"

#if SN30_HAVE_MOTION_MODULE

enum bmi160_register {
  REG_CHIP_ID = 0x00,
  REG_PMU_STATUS = 0x03,
  REG_FIFO_LENGTH = 0x22,
  REG_FIFO_DATA = 0x24,
  REG_ACC_CONF = 0x40,
  REG_ACC_RANGE = 0x41,
  REG_GYR_CONF = 0x42,
  REG_GYR_RANGE = 0x43,
  REG_FIFO_DOWNS = 0x45,
  REG_FIFO_CONFIG_0 = 0x46,
  REG_FIFO_CONFIG_1 = 0x47,
  REG_DUMMY_READ = 0x7f,
  REG_CMD = 0x7e
};

enum bmi160_value {
  CHIP_ID = 0xd1,
  CMD_SOFT_RESET = 0xb6,
  CMD_ACC_NORMAL = 0x11,
  CMD_GYR_NORMAL = 0x15,
  CMD_FIFO_FLUSH = 0xb0,
  CONF_200_HZ_NORMAL = 0x29,
  RANGE_ACCEL_8G = 0x08,
  RANGE_GYRO_2000_DPS = 0x00,
  FIFO_DOWNS_FILTERED = 0x88,
  FIFO_GYRO_ACCEL_NO_HEADER = 0xc0
};

enum tuning {
  MOTION_MAGIC = 0x4d4f5432,
  FRAME_BYTES = 12,
  FRAMES_PER_DRAIN = 8,
  FIFO_STALE_FRAMES = 24,
  HISTORY_SIZE = 3,
  WAIT_POLLS = 600,
  FAILURE_LIMIT = 40,
  MEASUREMENT_VARIANCE_Q4 = 48,
  BASE_PROCESS_VARIANCE_Q4 = 2,
  DEADBAND_COUNTS = 6,
  ADAPT_GAIN_Q4 = 32,
  EXCESS_LIMIT = 700,
  VARIANCE_LIMIT_Q4 = 524288,
  WINDOW_SAMPLES = 200,
  STILL_GYRO_RANGE = 24,
  STILL_ACCEL_RANGE = 512,
  BIAS_LIMIT_COUNTS = 2000
};

struct axis_filter {
  int32_t estimate_q8;
  int32_t variance_q4;
};

struct still_window {
  int32_t gyro_sum[3];
  int16_t gyro_min[3];
  int16_t gyro_max[3];
  int16_t accel_min[3];
  int16_t accel_max[3];
  uint16_t count;
};

struct motion_state {
  uint32_t magic;
  uint8_t ready;
  uint8_t primed;
  uint8_t history_count;
  uint8_t have_bias;
  uint8_t failures;
  int32_t bias_q8[3];
  struct axis_filter gyro[3];
  struct still_window window;
  int16_t history[HISTORY_SIZE][6];
};

static struct motion_state motion __attribute__((section(".motion_state")));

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

static int16_t make_int16(uint8_t low, uint8_t high)
{
  return (int16_t)(uint16_t)((uint32_t)low | ((uint32_t)high << 8));
}

static int32_t kalman_step(struct axis_filter *filter, int32_t measurement)
{
  const int32_t measurement_q8 = measurement * 256;
  const int32_t innovation_q8 = measurement_q8 - filter->estimate_q8;
  int32_t magnitude = innovation_q8 / 256;
  if (magnitude < 0) {
    magnitude = -magnitude;
  }
  int32_t excess = magnitude > DEADBAND_COUNTS ? magnitude - DEADBAND_COUNTS : 0;
  if (excess > EXCESS_LIMIT) {
    excess = EXCESS_LIMIT;
  }
  int32_t process = BASE_PROCESS_VARIANCE_Q4 + excess * excess * ADAPT_GAIN_Q4;
  if (process > VARIANCE_LIMIT_Q4) {
    process = VARIANCE_LIMIT_Q4;
  }
  int32_t predicted = filter->variance_q4 + process;
  if (predicted > VARIANCE_LIMIT_Q4) {
    predicted = VARIANCE_LIMIT_Q4;
  }
  const uint32_t gain_q12 = ((uint32_t)predicted << 12) / (uint32_t)(predicted + MEASUREMENT_VARIANCE_Q4);
  filter->estimate_q8 += (int32_t)(((int64_t)gain_q12 * innovation_q8) >> 12);
  int32_t variance = (int32_t)(((4096u - gain_q12) * (uint32_t)predicted) >> 12);
  if (variance < 1) {
    variance = 1;
  }
  filter->variance_q4 = variance;
  return filter->estimate_q8;
}

static void reset_window(void)
{
  struct still_window *window = &motion.window;
  for (uint32_t axis = 0; axis < 3; axis++) {
    window->gyro_sum[axis] = 0;
    window->gyro_min[axis] = INT16_MAX;
    window->gyro_max[axis] = INT16_MIN;
    window->accel_min[axis] = INT16_MAX;
    window->accel_max[axis] = INT16_MIN;
  }
  window->count = 0;
}

static void learn_bias(void)
{
  struct still_window *window = &motion.window;
  for (uint32_t axis = 0; axis < 3; axis++) {
    if (window->gyro_max[axis] - window->gyro_min[axis] > STILL_GYRO_RANGE ||
        window->accel_max[axis] - window->accel_min[axis] > STILL_ACCEL_RANGE) {
      return;
    }
  }
  int32_t mean_q8[3];
  for (uint32_t axis = 0; axis < 3; axis++) {
    mean_q8[axis] = (window->gyro_sum[axis] * 256) / WINDOW_SAMPLES;
    if (mean_q8[axis] > BIAS_LIMIT_COUNTS * 256 || mean_q8[axis] < -BIAS_LIMIT_COUNTS * 256) {
      return;
    }
  }
  for (uint32_t axis = 0; axis < 3; axis++) {
    if (motion.have_bias == 0) {
      motion.bias_q8[axis] = mean_q8[axis];
    } else {
      motion.bias_q8[axis] += (mean_q8[axis] - motion.bias_q8[axis]) / 4;
    }
  }
  motion.have_bias = 1;
}

static void track_window(const int16_t gyro[3], const int16_t accel[3])
{
  struct still_window *window = &motion.window;
  for (uint32_t axis = 0; axis < 3; axis++) {
    window->gyro_sum[axis] += gyro[axis];
    if (gyro[axis] < window->gyro_min[axis]) {
      window->gyro_min[axis] = gyro[axis];
    }
    if (gyro[axis] > window->gyro_max[axis]) {
      window->gyro_max[axis] = gyro[axis];
    }
    if (accel[axis] < window->accel_min[axis]) {
      window->accel_min[axis] = accel[axis];
    }
    if (accel[axis] > window->accel_max[axis]) {
      window->accel_max[axis] = accel[axis];
    }
  }
  window->count++;
  if (window->count >= WINDOW_SAMPLES) {
    learn_bias();
    reset_window();
  }
}

static void process_frame(const uint8_t *frame)
{
  int16_t gyro[3];
  int16_t accel[3];
  for (uint32_t axis = 0; axis < 3; axis++) {
    gyro[axis] = make_int16(frame[axis * 2], frame[axis * 2 + 1]);
    accel[axis] = make_int16(frame[6 + axis * 2], frame[6 + axis * 2 + 1]);
  }
  if (motion.primed == 0) {
    for (uint32_t axis = 0; axis < 3; axis++) {
      motion.gyro[axis].estimate_q8 = gyro[axis] * 256;
      motion.gyro[axis].variance_q4 = MEASUREMENT_VARIANCE_Q4;
    }
    motion.primed = 1;
  }
  int16_t output[6];
  for (uint32_t axis = 0; axis < 3; axis++) {
    const int32_t filtered_q8 = kalman_step(&motion.gyro[axis], gyro[axis]);
    output[axis] = accel[axis];
    output[3 + axis] = clamp_int16((filtered_q8 - motion.bias_q8[axis] + 128) >> 8);
  }
  track_window(gyro, accel);
  for (uint32_t slot = HISTORY_SIZE - 1; slot > 0; slot--) {
    for (uint32_t index = 0; index < 6; index++) {
      motion.history[slot][index] = motion.history[slot - 1][index];
    }
  }
  for (uint32_t index = 0; index < 6; index++) {
    motion.history[0][index] = output[index];
  }
  if (motion.history_count < HISTORY_SIZE) {
    motion.history_count++;
  }
}

static uint32_t read_block(uint32_t reg, uint8_t *out, uint32_t length)
{
  return sample_motion(BMI160_I2C_ADDRESS_WRITE, reg, out, length);
}

static void note_failure(void)
{
  if (motion.failures < 255) {
    motion.failures++;
  }
  if (motion.failures >= FAILURE_LIMIT) {
    motion.ready = 0;
  }
}

static uint32_t usable(void)
{
  return motion.magic == MOTION_MAGIC && motion.ready != 0;
}

static uint32_t poll(void)
{
  uint8_t length_registers[2];
  if (read_block(REG_FIFO_LENGTH, length_registers, 2) == 0) {
    note_failure();
    return motion.history_count > 0;
  }
  uint32_t frames = ((uint32_t)length_registers[0] | ((uint32_t)(length_registers[1] & 7u) << 8)) / FRAME_BYTES;
  if (frames > FIFO_STALE_FRAMES) {
    fw_write_register(REG_CMD, CMD_FIFO_FLUSH);
    frames = 0;
  }
  if (frames > FRAMES_PER_DRAIN) {
    frames = FRAMES_PER_DRAIN;
  }
  if (frames > 0) {
    uint8_t buffer[FRAMES_PER_DRAIN * FRAME_BYTES];
    if (read_block(REG_FIFO_DATA, buffer, frames * FRAME_BYTES) == 0) {
      note_failure();
    } else {
      motion.failures = 0;
      for (uint32_t frame = 0; frame < frames; frame++) {
        process_frame(buffer + frame * FRAME_BYTES);
      }
    }
  }
  if (motion.history_count == 0) {
    uint8_t direct[FRAME_BYTES];
    if (read_block(BMI160_REG_DATA_GYRO_X_LOW, direct, FRAME_BYTES) != 0) {
      process_frame(direct);
    } else {
      note_failure();
    }
  }
  return motion.history_count > 0;
}

static uint32_t wait_for(uint32_t reg, uint32_t shift, uint32_t mask, uint32_t wanted)
{
  for (uint32_t attempt = 0; attempt < WAIT_POLLS; attempt++) {
    fw_delay(1);
    if (((fw_read_register(reg) >> shift) & mask) == wanted) {
      return 1;
    }
  }
  return 0;
}

void motion_init(void)
{
  const uint32_t keep_bias = motion.magic == MOTION_MAGIC && motion.have_bias != 0;
  int32_t saved_bias[3] = {motion.bias_q8[0], motion.bias_q8[1], motion.bias_q8[2]};
  fw_zero_fill(&motion, sizeof(motion));
  motion.magic = MOTION_MAGIC;
  reset_window();
  if (keep_bias) {
    motion.have_bias = 1;
    for (uint32_t axis = 0; axis < 3; axis++) {
      motion.bias_q8[axis] = saved_bias[axis];
    }
  }
  if (fw_read_register(REG_CHIP_ID) != CHIP_ID) {
    return;
  }
  fw_write_register(REG_CMD, CMD_SOFT_RESET);
  fw_delay(10);
  fw_read_register(REG_DUMMY_READ);
  fw_delay(1);
  fw_write_register(REG_CMD, CMD_ACC_NORMAL);
  if (wait_for(REG_PMU_STATUS, 4, 3, 1) == 0) {
    return;
  }
  fw_write_register(REG_CMD, CMD_GYR_NORMAL);
  if (wait_for(REG_PMU_STATUS, 2, 3, 1) == 0) {
    return;
  }
  fw_write_register(REG_ACC_CONF, CONF_200_HZ_NORMAL);
  fw_write_register(REG_ACC_RANGE, RANGE_ACCEL_8G);
  fw_write_register(REG_GYR_CONF, CONF_200_HZ_NORMAL);
  fw_write_register(REG_GYR_RANGE, RANGE_GYRO_2000_DPS);
  fw_write_register(REG_FIFO_DOWNS, FIFO_DOWNS_FILTERED);
  fw_write_register(REG_FIFO_CONFIG_0, 0);
  fw_write_register(REG_FIFO_CONFIG_1, FIFO_GYRO_ACCEL_NO_HEADER);
  fw_write_register(REG_CMD, CMD_FIFO_FLUSH);
  motion.ready = 1;
}

uint32_t motion_read_latest(int16_t *out)
{
  if (usable() != 0 && poll() != 0) {
    for (uint32_t index = 0; index < 6; index++) {
      out[index] = motion.history[0][index];
    }
    return 1;
  }
  return fw_original_motion_getter(out);
}

void motion_switch_fill(uint8_t *report)
{
  if (usable() == 0 || (g_state.switch_imu_history == 0 && g_state.motion_requested == 0) || poll() == 0) {
    fw_original_switch_fill(report);
    return;
  }
  for (uint32_t slot = 0; slot < 3; slot++) {
    const uint32_t source = slot < motion.history_count ? slot : (uint32_t)motion.history_count - 1u;
    uint8_t *destination = report + 0x0e + slot * FRAME_BYTES;
    for (uint32_t index = 0; index < 6; index++) {
      const uint16_t value = (uint16_t)motion.history[source][index];
      destination[index * 2] = (uint8_t)(value & 0xffu);
      destination[index * 2 + 1] = (uint8_t)(value >> 8);
    }
  }
  fw_switch_tail(report + 3);
}

#endif
