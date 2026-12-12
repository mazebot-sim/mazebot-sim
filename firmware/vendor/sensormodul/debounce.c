#include "debounce.h"

void debounce_init(debounce_t *d, bool initial)
{
    d->state = initial;
    d->count = 0;
}

bool debounce_update(debounce_t *d, bool raw)
{
    if (raw == d->state) {
        d->count = 0;              /* a bounce back resets the wait */
    } else if (++d->count >= DEBOUNCE_TICKS) {
        d->state = raw;
        d->count = 0;
    }
    return d->state;
}
