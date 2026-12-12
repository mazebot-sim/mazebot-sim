/*
 * Gripper position and travel time (KR-PRE-005). The servo gets no position
 * feedback, so "ready" means the travel time has passed since the last change.
 */
#ifndef GRIPPER_H
#define GRIPPER_H

#include <stdbool.h>
#include <stdint.h>

/* Servo pulse at position 0 (fork lowered) and 100 (fork raised); positions
 * in between are linear. */
#ifndef GRIPPER_PULSE_OPEN_US
#define GRIPPER_PULSE_OPEN_US    1000u
#endif
#ifndef GRIPPER_PULSE_CLOSED_US
#define GRIPPER_PULSE_CLOSED_US  2000u
#endif
#ifndef GRIPPER_TRAVEL_TICKS
#define GRIPPER_TRAVEL_TICKS       40u   /* 1 s at 40 Hz */
#endif
/* After a slow move (gripper_ramp_to) reaches its target, the servo is
 * given this long to catch up before the gripper counts as ready. */
#ifndef GRIPPER_RAMP_SETTLE_TICKS
#define GRIPPER_RAMP_SETTLE_TICKS   4u   /* 0.1 s */
#endif

typedef struct {
    uint8_t  target;      /* position 0..GRIPPER_MAX */
    uint8_t  ticks_left;  /* travel time remaining */
    uint16_t pos_q8;      /* commanded position now, times 256 */
    uint16_t rate_q8;     /* slow move: pos_q8 change per tick; 0 = none */
} gripper_t;

/* Open and at rest. */
void gripper_init(gripper_t *g);

/* Manual fork control: the servo goes to target at full speed. The same
 * target again does not restart the travel time. Clamped to GRIPPER_MAX. */
void gripper_set_target(gripper_t *g, uint8_t target);

/* Slow move for the lift (full speed tipped the table): a full travel takes
 * full_travel_ticks. Ready GRIPPER_RAMP_SETTLE_TICKS after arriving. */
void gripper_ramp_to(gripper_t *g, uint8_t target, uint16_t full_travel_ticks);

/* One 25 ms tick. */
void gripper_step(gripper_t *g);

bool gripper_is_ready(const gripper_t *g);
uint16_t gripper_pulse_us(const gripper_t *g);

#endif
