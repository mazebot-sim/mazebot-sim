/*
 * Heading from the gyro's Z rate (KR-SEN-005): bias removal and integer
 * integration. Tenths of a degree, counter-clockwise positive, modulo 2^16:
 * the difference of two readings is right for turns under 3276 degrees.
 */
#ifndef ANGLE_H
#define ANGLE_H

#include <stdbool.h>
#include <stdint.h>

/* +-500 deg/s range: 15.625 mdeg/s per LSB. At 50 Hz one LSB for one step
 * is 15.625e-3 * 0.02 * 10 = 1/320 of a tenth of a degree. */
#ifndef ANGLE_RAW_PER_DDEG_STEP
#define ANGLE_RAW_PER_DDEG_STEP 320
#endif
#ifndef ANGLE_BIAS_SAMPLES
#define ANGLE_BIAS_SAMPLES      100   /* 2 s at 50 Hz, robot standing still */
#endif

/* -1 if turning left makes the heading fall (board mounted upside down). */
#ifndef ANGLE_SIGN
#define ANGLE_SIGN 1
#endif

typedef struct {
    int32_t  bias_sum;
    uint8_t  bias_count;
    int16_t  bias;          /* raw zero-rate offset */
    bool     calibrated;
    int32_t  remainder;     /* raw units not yet a whole tenth of a degree */
    uint16_t angle_ddeg;    /* modulo 2^16; read through angle_get() */
} angle_t;

void angle_init(angle_t *a);

/* One 20 ms step with the raw Z rate. The first ANGLE_BIAS_SAMPLES steps
 * measure the zero-rate bias and leave the angle at 0. */
void angle_update(angle_t *a, int16_t raw_rate);

int16_t angle_get(const angle_t *a);

#endif
