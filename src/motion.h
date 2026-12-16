#ifndef SN30_MOTION_H
#define SN30_MOTION_H

#include <stdint.h>

/* out: accel x, y, z, then gyro x, y, z, in the chip frame. Returns 1 on success. */
uint32_t motion_read_latest(int16_t *out);

#endif
