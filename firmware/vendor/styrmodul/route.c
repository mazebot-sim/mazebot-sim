#include "route.h"

void route_init(route_t *r)
{
    r->n = 0;
    r->lost = false;
}

void route_push(route_t *r, route_move_t move)
{
    if (r->lost) {
        return;
    }
    if (r->n >= ROUTE_MAX) {
        r->lost = true;
        return;
    }
    r->moves[r->n++] = (uint8_t)move;
    while (r->n >= 3 && r->moves[r->n - 2] == ROUTE_BACK) {
        uint8_t sum = (uint8_t)((r->moves[r->n - 3] + ROUTE_BACK + r->moves[r->n - 1]) % 4u);
        r->n -= 3;
        r->moves[r->n++] = sum;
    }
}

bool route_peek_return(const route_t *r, route_move_t *move)
{
    if (r->lost || r->n == 0) {
        return false;
    }
    *move = (route_move_t)((4u - r->moves[r->n - 1]) % 4u);
    return true;
}

bool route_pop_return(route_t *r, route_move_t *move)
{
    if (r->lost || r->n == 0) {
        return false;
    }
    uint8_t m = r->moves[--r->n];
    /* Mirror: quarter turns clockwise become counter-clockwise. */
    *move = (route_move_t)((4u - m) % 4u);
    return true;
}
