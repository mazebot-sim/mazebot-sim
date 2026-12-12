#include "filter.h"

void moving_avg4_init(moving_avg4_t *f)
{
    for (uint8_t i = 0; i < FILTER_WINDOW; i++) {
        f->samples[i] = 0;
    }
    f->sum = 0;
    f->count = 0;
    f->next = 0;
}

uint16_t moving_avg4_update(moving_avg4_t *f, uint16_t sample)
{
    f->sum = (uint16_t)(f->sum - f->samples[f->next] + sample);  /* unfilled slots hold 0 */
    f->samples[f->next] = sample;
    f->next = (uint8_t)((f->next + 1u) % FILTER_WINDOW);
    if (f->count < FILTER_WINDOW) {
        f->count++;
    }
    return (uint16_t)((f->sum + f->count / 2u) / f->count);
}
