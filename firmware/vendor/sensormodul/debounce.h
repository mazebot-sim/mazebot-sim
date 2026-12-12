/*
 * Button debounce: the output changes after the input has held its new level
 * for DEBOUNCE_TICKS calls in a row (60 ms at 50 Hz).
 */
#ifndef DEBOUNCE_H
#define DEBOUNCE_H

#include <stdbool.h>
#include <stdint.h>

#ifndef DEBOUNCE_TICKS
#define DEBOUNCE_TICKS 3u
#endif

typedef struct {
    bool    state;   /* debounced level */
    uint8_t count;   /* ticks in a row the input has differed from state */
} debounce_t;

/* Starts at the given level, so the first reading after power-on does not
 * look like a change. */
void debounce_init(debounce_t *d, bool initial);

/* Adds one raw reading and returns the debounced level. */
bool debounce_update(debounce_t *d, bool raw);

#endif
