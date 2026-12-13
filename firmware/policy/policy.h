/*
 * A learned policy for the corridors, to run on Styrmodul in place of the
 * corridor PID (docs/PLAN.md milestone 4, docs/decisions.md 2026-12-12).
 *
 * Integers only: the ATmega1284P has no floating point. Every number is Q12,
 * a 16-bit integer counting 1/4096 (POLICY_ONE is 1.0). The network is a
 * plain multilayer perceptron, POLICY_OBS -> POLICY_H1 -> POLICY_H2 ->
 * POLICY_ACT with tanh between the layers, as Stable-Baselines3 trains it;
 * rl/export.py turns a trained model into a policy_net_t.
 *
 * The same code runs in the simulator (firmware/sim_api.c) and in training
 * (the observation), so what the policy learns is what the robot computes.
 * Our own code, not the course repository's: it goes into Styrmodul when
 * the team decides to try it on the robot.
 *
 * The policy builds on the corridor PID rather than replacing it: its
 * action is a correction added to the PID's own PWM, so an action of 0
 * drives exactly as the firmware does (docs/decisions.md 2026-12-12).
 *
 * One step, every 25 ms while the firmware drives a corridor, after the
 * PID has computed its PWM:
 *     policy_observe(&input, &memory, obs);
 *     policy_act(&POLICY_NET, obs, action);
 *     policy_pwm(action, pid_left, pid_right, &left_pwm, &right_pwm);
 * and, while a policy drives, sm->policy_drives (firmware/patches/0003):
 * the policy sets the speed, so demon's active wall brake stays off.
 */
#ifndef POLICY_H
#define POLICY_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __AVR__
#include <avr/pgmspace.h>
#define POLICY_ROM PROGMEM                              /* the weights stay in flash */
#define POLICY_READ(x) ((int16_t)pgm_read_word(&(x)))
#else
#define POLICY_ROM
#define POLICY_READ(x) (x)
#endif

#define POLICY_ONE      4096    /* 1.0 in Q12 */
#define POLICY_OBS      17
#define POLICY_H1       32
#define POLICY_H2       32
#define POLICY_ACT      2       /* speed, steer corrections, each -POLICY_ONE..POLICY_ONE */

#define POLICY_NO_WALL  (2 * POLICY_ONE)    /* the observation for "nothing in range": 2 m */
#define POLICY_PWM_FLOOR 30u    /* guess: well above pwm_start (9), the tracks surely move */
#define POLICY_PWM_MAX   255u
#define POLICY_SPEED_MAX 128u   /* speed 1.0 adds this to both sides' PWM: about half the range */
#define POLICY_STEER_MAX 127u   /* PID_OUTPUT_LIMIT: steer 1.0 adds as much as the PID's largest */

/* The weights, Q12, row by row: out[i] = sum_j w[i][j] * in[j] + b[i]. */
typedef struct {
    int16_t w1[POLICY_H1][POLICY_OBS];
    int16_t b1[POLICY_H1];
    int16_t w2[POLICY_H2][POLICY_H1];
    int16_t b2[POLICY_H2];
    int16_t w3[POLICY_ACT][POLICY_H2];
    int16_t b3[POLICY_ACT];
} policy_net_t;

/* What the policy is shown, all of it known on Styrmodul. */
typedef struct {
    uint8_t dist_left_cm;       /* the latest forwarded telemetry; 0xFF: nothing */
    uint8_t dist_right_cm;
    uint8_t dist_front_cm;
    uint8_t dist_rear_cm;
    int16_t heading_err_ddeg;   /* the corridor's heading minus the gyro's, 1/10 degree */
    int16_t left_pwm;           /* the latest motor commands, negative backwards */
    int16_t right_pwm;
    bool    returning;          /* on the way back */
    int8_t  next_move;          /* the next move on the route back (route_move_t), -1: none */
    bool    demon;              /* run profile demon, else safe */
} policy_input_t;

/* The distances at the policy step before. */
typedef struct {
    bool    valid;
    uint8_t left_cm, right_cm, front_cm;
} policy_memory_t;

void policy_memory_init(policy_memory_t *m);

/* The observation, Q12 (rl/env.py lists it), and the memory moved on. */
void policy_observe(const policy_input_t *in, policy_memory_t *m, int16_t obs[POLICY_OBS]);

/* The network: speed and steer corrections, each clipped to -POLICY_ONE..POLICY_ONE. */
void policy_act(const policy_net_t *net, const int16_t obs[POLICY_OBS], int16_t action[POLICY_ACT]);

/* The PID's PWM (both forward) corrected by the action: speed * SPEED_MAX
 * added to both sides, steer * STEER_MAX taken from the left and added to
 * the right (positive steer turns left, as the PID's u). Each side within
 * POLICY_PWM_FLOOR (or the PID's own, if lower) and POLICY_PWM_MAX, so an
 * action of 0 gives the PID's PWM unchanged. */
void policy_pwm(const int16_t action[POLICY_ACT], uint8_t pid_left, uint8_t pid_right,
                uint8_t *left, uint8_t *right);

#endif
