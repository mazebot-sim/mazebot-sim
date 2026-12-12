#include "angle.h"

void angle_init(angle_t *a)
{
    a->bias_sum = 0;
    a->bias_count = 0;
    a->bias = 0;
    a->calibrated = false;
    a->remainder = 0;
    a->angle_ddeg = 0;
}

void angle_update(angle_t *a, int16_t raw_rate)
{
    if (!a->calibrated) {
        a->bias_sum += raw_rate;
        if (++a->bias_count >= ANGLE_BIAS_SAMPLES) {
            a->bias = (int16_t)(a->bias_sum / ANGLE_BIAS_SAMPLES);
            a->calibrated = true;
        }
        return;
    }
    a->remainder += ANGLE_SIGN * ((int32_t)raw_rate - a->bias);
    int32_t whole = a->remainder / ANGLE_RAW_PER_DDEG_STEP;  /* rounds towards zero */
    a->remainder -= whole * ANGLE_RAW_PER_DDEG_STEP;
    a->angle_ddeg = (uint16_t)(a->angle_ddeg + (uint16_t)whole);  /* wraps, no UB */
}

int16_t angle_get(const angle_t *a)
{
    return (int16_t)a->angle_ddeg;
}
