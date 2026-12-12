#include "tape.h"

/*
 * A detector reads low over the white floor and high over black tape
 * (hardware/datasheets/reflexsensormodul.pdf). A fixed threshold, rather than
 * comparing detectors, also sees a line that covers all eleven.
 */
tape_result_t tape_calculate(const uint16_t raw[TAPE_SENSOR_COUNT], uint16_t threshold)
{
    tape_result_t res = {
        .offset        = 0,
        .tape_visible  = false,
        .goal_detected = false,
        .count         = 0,
    };

    uint16_t max_raw = 0;      /* the darkest spot */
    uint8_t  max_ch  = 0;
    uint8_t  on_tape = 0;
    for (uint8_t i = 0; i < TAPE_SENSOR_COUNT; i++) {
        if (raw[i] >= threshold) {
            on_tape++;
        }
        if (raw[i] > max_raw) {
            max_raw = raw[i];
            max_ch  = i;
        }
    }

    if (on_tape == 0) {
        return res;
    }
    res.tape_visible = true;

    /* Many detectors at once: a cross line, not the stem. */
    if (on_tape >= TAPE_GOAL_DETECTORS_MIN) {
        res.goal_detected = true;
        res.count = on_tape;
        return res;
    }

    /* Centroid of the darkest detector and its neighbours on tape, each
     * weighted by its reading above the threshold (+1, so one at the
     * threshold counts). Positions -50..50, 10 per detector. */
    uint8_t start_ch = (max_ch > 0) ? (uint8_t)(max_ch - 1u) : 0;
    uint8_t end_ch   = (max_ch < (TAPE_SENSOR_COUNT - 1u)) ? (uint8_t)(max_ch + 1u) : (TAPE_SENSOR_COUNT - 1u);

    uint32_t sum_weights = 0;
    int32_t  sum_pos     = 0;
    for (uint8_t i = start_ch; i <= end_ch; i++) {
        if (raw[i] >= threshold) {
            uint16_t weight = (uint16_t)(raw[i] - threshold + 1u);
            sum_weights += weight;
            int16_t pos = (int16_t)(((int16_t)i - 5) * 10);
            sum_pos += (int32_t)pos * (int32_t)weight;
            res.count++;
        }
    }

    /* sum_weights > 0, since max_ch is on tape. Round half away from 0. */
    int32_t offset;
    if (sum_pos >= 0) {
        offset = (sum_pos + (int32_t)(sum_weights / 2u)) / (int32_t)sum_weights;
    } else {
        offset = (sum_pos - (int32_t)(sum_weights / 2u)) / (int32_t)sum_weights;
    }
    if (offset < -50) offset = -50;
    if (offset > 50) offset = 50;

    res.offset = (int8_t)offset;
    return res;
}

void tape_goal_filter_init(tape_goal_filter_t *f)
{
    f->run = 0;
}

bool tape_goal_filter_update(tape_goal_filter_t *f, bool goal_detected)
{
    if (!goal_detected) {
        f->run = 0;
        return false;
    }
    if (f->run < TAPE_GOAL_SWEEPS) {
        f->run++;
    }
    return f->run >= TAPE_GOAL_SWEEPS;
}
