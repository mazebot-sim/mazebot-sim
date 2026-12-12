/*
 * The route from the entrance to the goal: a stack of the move made at each
 * node, with dead ends removed as they are found. The maze has no loops, so
 * the route is unique.
 *
 * Moves are quarter turns clockwise. A dead end shows as BACK between two
 * moves, and the three equal their sum:
 *
 *   a, BACK, b  ->  (a + BACK + b) mod 4     e.g. STRAIGHT, BACK, RIGHT -> LEFT
 *
 * The way back takes the moves from the top, mirrored (left and right swap).
 */
#ifndef ROUTE_H
#define ROUTE_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    ROUTE_STRAIGHT = 0,
    ROUTE_RIGHT    = 1,
    ROUTE_BACK     = 2,
    ROUTE_LEFT     = 3
} route_move_t;

/* Moves on the stack at most, after reduction; beyond it the route is lost. */
#ifndef ROUTE_MAX
#define ROUTE_MAX 64u
#endif

typedef struct {
    uint8_t moves[ROUTE_MAX];
    uint8_t n;
    bool    lost;       /* overflowed: the way back cannot be trusted */
} route_t;

void route_init(route_t *r);

/* Records a move made while searching, then removes dead ends: while the
 * second move from the top is BACK, the top three become their sum. */
void route_push(route_t *r, route_move_t move);

/* The next move on the way back: the top of the stack, mirrored (left and
 * right swap). Returns false when the route is empty or lost. */
bool route_pop_return(route_t *r, route_move_t *move);

/* The move route_pop_return() would give next, without taking it. */
bool route_peek_return(const route_t *r, route_move_t *move);

#endif
