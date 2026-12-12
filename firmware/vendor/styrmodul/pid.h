/*
 * PID controller for corridor centring (KR-PRE-002, KR-SYS-008).
 *
 * Integer arithmetic only: it runs every 25 ms on an AVR without an FPU.
 * Gains are unsigned Q8.8, the same raw values as MSG_PID_PARAMS.
 */
#ifndef PID_H
#define PID_H

#include <stdbool.h>
#include <stdint.h>

#include "protocol.h"

#ifndef PID_RATE_HZ
#define PID_RATE_HZ           40    /* one step per 25 ms tick */
#endif
/* Side distance when centred, used when only one wall is seen. */
#ifndef PID_TARGET_WALL_CM
#define PID_TARGET_WALL_CM     7
#endif
#ifndef PID_INTEGRAL_LIMIT
#define PID_INTEGRAL_LIMIT  2000    /* anti-windup clamp on the error sum */
#endif
#ifndef PID_OUTPUT_LIMIT
#define PID_OUTPUT_LIMIT     127    /* |u| never exceeds this many PWM steps */
#endif

/* The D term uses the error change over this many steps (125 ms): over one
 * step the motion is no larger than the sensor noise. */
#ifndef PID_D_WINDOW
#define PID_D_WINDOW           5
#endif

typedef struct {
    uint16_t kp;          /* Q8.8 */
    uint16_t ki;          /* Q8.8 */
    uint16_t kd;          /* Q8.8 */
    int32_t  integral;    /* sum of errors, one per step */
    int16_t  history[PID_D_WINDOW];  /* the last PID_D_WINDOW errors */
    uint8_t  oldest;      /* index of the oldest entry in history */
    bool     first_step;  /* no derivative on the first step after a reset */
} pid_ctrl_t;

void pid_init(pid_ctrl_t *pid, uint16_t kp, uint16_t ki, uint16_t kd);
void pid_set_params(pid_ctrl_t *pid, const proto_pid_params_t *params);

/* Clears the integral and derivative history; the gains are kept. */
void pid_reset(pid_ctrl_t *pid);

/*
 * Lateral error in cm from the side distances. Positive means the robot is
 * right of the centre line and must steer left.
 *
 *   both walls:  left - right             (0 when centred)
 *   left only:   2 * (left - PID_TARGET_WALL_CM)   same scale as two walls
 *   right only:  2 * (PID_TARGET_WALL_CM - right)
 *   no walls:    0                        drive straight through
 */
int16_t pid_error(uint8_t dist_left_cm, uint8_t dist_right_cm);

/*
 * One step at PID_RATE_HZ:
 *
 *   u = Kp*e + Ki*sum(e)*dt + Kd*(e - e_{k-N})/(N*dt),   N = PID_D_WINDOW
 *
 * clamped to +-PID_OUTPUT_LIMIT. Positive u steers left.
 */
int16_t pid_step(pid_ctrl_t *pid, int16_t error);

/*
 * Dead-band compensation: a skid-steered chassis does not turn at all on a
 * small side difference. So
 *
 *   |u| < PID_STEER_DEADBAND   0
 *   otherwise                  u + sign(u) * (PID_STEER_MIN - PID_STEER_DEADBAND)
 *
 * clamped to +-PID_OUTPUT_LIMIT.
 */
#ifndef PID_STEER_DEADBAND
#define PID_STEER_DEADBAND     3    /* PWM steps; Kp 2 reaches it at about 1 cm off centre */
#endif
#ifndef PID_STEER_MIN
#define PID_STEER_MIN         30    /* PWM steps */
#endif
int16_t pid_steer(int16_t u);

#endif
