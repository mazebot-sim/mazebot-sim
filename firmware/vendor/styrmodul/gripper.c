#include "gripper.h"

#include "protocol.h"

void gripper_init(gripper_t *g)
{
    g->target = GRIPPER_OPEN;
    g->ticks_left = 0;
    g->pos_q8 = (uint16_t)GRIPPER_OPEN << 8;
    g->rate_q8 = 0;
}

void gripper_set_target(gripper_t *g, uint8_t target)
{
    if (target > GRIPPER_MAX) {
        target = GRIPPER_MAX;
    }
    if (target != g->target || g->rate_q8 != 0) {
        g->target = target;
        g->ticks_left = GRIPPER_TRAVEL_TICKS;
    }
    g->pos_q8 = (uint16_t)target << 8;   /* at once: the servo's full speed */
    g->rate_q8 = 0;
}

void gripper_ramp_to(gripper_t *g, uint8_t target, uint16_t full_travel_ticks)
{
    if (target > GRIPPER_MAX) {
        target = GRIPPER_MAX;
    }
    if (full_travel_ticks == 0) {
        full_travel_ticks = 1;
    }
    g->target = target;
    g->ticks_left = 0;
    /* Rounded up, so a full travel takes at most full_travel_ticks. */
    g->rate_q8 = (uint16_t)(((uint32_t)GRIPPER_MAX * 256u + full_travel_ticks - 1u) / full_travel_ticks);
    if (g->pos_q8 == ((uint16_t)target << 8)) {
        g->rate_q8 = 0;                  /* already there */
    }
}

void gripper_step(gripper_t *g)
{
    if (g->rate_q8 != 0) {
        uint16_t goal = (uint16_t)g->target << 8;
        if (g->pos_q8 < goal) {
            g->pos_q8 = (goal - g->pos_q8 > g->rate_q8) ? (uint16_t)(g->pos_q8 + g->rate_q8) : goal;
        } else {
            g->pos_q8 = (g->pos_q8 - goal > g->rate_q8) ? (uint16_t)(g->pos_q8 - g->rate_q8) : goal;
        }
        if (g->pos_q8 == goal) {
            g->rate_q8 = 0;
            g->ticks_left = GRIPPER_RAMP_SETTLE_TICKS;
        }
        return;
    }
    if (g->ticks_left > 0) {
        g->ticks_left--;
    }
}

bool gripper_is_ready(const gripper_t *g)
{
    return g->rate_q8 == 0 && g->ticks_left == 0;
}

uint16_t gripper_pulse_us(const gripper_t *g)
{
    uint16_t span = GRIPPER_PULSE_CLOSED_US - GRIPPER_PULSE_OPEN_US;
    return (uint16_t)(GRIPPER_PULSE_OPEN_US + (uint32_t)span * g->pos_q8 / ((uint32_t)GRIPPER_MAX << 8));
}
