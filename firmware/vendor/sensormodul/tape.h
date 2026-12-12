/*
 * Tape sensor array: tape position (centroid) and goal marking, from the 11
 * raw readings. No hardware access.
 */
#ifndef TAPE_H
#define TAPE_H

#include <stdbool.h>
#include <stdint.h>

#ifndef TAPE_SENSOR_COUNT
#define TAPE_SENSOR_COUNT 11u
#endif

/* A detector sees tape when its raw reading is at least this (black tape
 * reads high, the white floor low). Set half-way between the highest floor
 * and the lowest tape reading; override with `make TAPE_THRESHOLD=<n>`.
 * 450 gave no false tape on the floor (2026-11-23). */
#ifndef TAPE_THRESHOLD
#ifndef TAPE_THRESHOLD
#define TAPE_THRESHOLD 450u
#endif
#endif

/* Detectors on tape at once that count as a cross line (the T's cross bar
 * or the finish line). The stem covers only one to three. */
#ifndef TAPE_GOAL_DETECTORS_MIN
#define TAPE_GOAL_DETECTORS_MIN 5u
#endif

/* Sweeps in a row (20 ms each) before a cross line counts. 1: at 2 the
 * robot crossed the finish line unseen at PWM 170 and 255 (2026-11-26). */
#ifndef TAPE_GOAL_SWEEPS
#define TAPE_GOAL_SWEEPS 1u
#endif

typedef struct {
    int8_t  offset;          /* -50 (left) to +50 (right), 0 centred or no tape */
    bool    tape_visible;    /* at least one detector on tape */
    bool    goal_detected;   /* a cross line */
    uint8_t count;           /* detectors on tape (near the darkest, unless a goal) */
} tape_result_t;

/* raw[0] is the leftmost detector; a reading >= threshold is tape. */
tape_result_t tape_calculate(const uint16_t raw[TAPE_SENSOR_COUNT], uint16_t threshold);

/* Debounce of goal_detected over TAPE_GOAL_SWEEPS sweeps. */
typedef struct {
    uint8_t run;   /* sweeps in a row with goal_detected */
} tape_goal_filter_t;

void tape_goal_filter_init(tape_goal_filter_t *f);
/* True once goal_detected has held for TAPE_GOAL_SWEEPS sweeps in a row. */
bool tape_goal_filter_update(tape_goal_filter_t *f, bool goal_detected);

#endif
