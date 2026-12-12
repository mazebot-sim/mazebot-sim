/*
 * Moving average over the last 4 samples (KR-SEN-002). Until 4 have arrived
 * it averages those it has.
 */
#ifndef FILTER_H
#define FILTER_H

#include <stdint.h>

#ifndef FILTER_WINDOW
#define FILTER_WINDOW 4u
#endif

typedef struct {
    uint16_t samples[FILTER_WINDOW];
    uint16_t sum;     /* 4 x 1023 fits */
    uint8_t  count;   /* samples so far, up to FILTER_WINDOW */
    uint8_t  next;    /* slot the next sample goes into */
} moving_avg4_t;

void moving_avg4_init(moving_avg4_t *f);

/* Adds a 10-bit sample and returns the average, rounded to nearest. */
uint16_t moving_avg4_update(moving_avg4_t *f, uint16_t sample);

#endif
