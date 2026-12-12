#include "pid.h"

void pid_init(pid_ctrl_t *pid, uint16_t kp, uint16_t ki, uint16_t kd)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid_reset(pid);
}

void pid_set_params(pid_ctrl_t *pid, const proto_pid_params_t *params)
{
    pid->kp = params->kp_q8;
    pid->ki = params->ki_q8;
    pid->kd = params->kd_q8;
}

void pid_reset(pid_ctrl_t *pid)
{
    pid->integral = 0;
    pid->oldest = 0;
    pid->first_step = true;
}

int16_t pid_error(uint8_t dist_left_cm, uint8_t dist_right_cm)
{
    bool left = dist_left_cm != PROTO_DIST_NONE;
    bool right = dist_right_cm != PROTO_DIST_NONE;

    if (left && right) {
        return (int16_t)dist_left_cm - (int16_t)dist_right_cm;
    }
    if (left) {
        return (int16_t)(2 * ((int16_t)dist_left_cm - PID_TARGET_WALL_CM));
    }
    if (right) {
        return (int16_t)(2 * (PID_TARGET_WALL_CM - (int16_t)dist_right_cm));
    }
    return 0;
}

static int32_t clamp32(int32_t v, int32_t limit)
{
    if (v > limit) {
        return limit;
    }
    if (v < -limit) {
        return -limit;
    }
    return v;
}

/*
 * Ranges, which keep every product inside int32: |error| <= 468 (one wall at
 * 254 cm), |delta error| <= 936, gains <= 65535. Division instead of a right
 * shift rounds towards zero, so the output has no bias towards one side.
 */
int16_t pid_step(pid_ctrl_t *pid, int16_t error)
{
    if (pid->first_step) {
        /* No D until there is a history: as if the error had been constant. */
        for (uint8_t k = 0; k < PID_D_WINDOW; k++) {
            pid->history[k] = error;
        }
        pid->first_step = false;
    }

    /* P = Kp * e */
    int32_t p = (int32_t)pid->kp * error / 256;

    /* I = Ki * sum(e) * dt = Ki * sum(e) / 40 */
    pid->integral = clamp32(pid->integral + error, PID_INTEGRAL_LIMIT);
    int32_t i = (int32_t)pid->ki * pid->integral / (256L * PID_RATE_HZ);

    /* D = Kd * (e - e_{k-5}) / (5 * dt) = Kd * de * 40 / 5 = Kd * de * 8,
     * and with Q8.8: Kd * de * 8 / 256 = Kd * de / 32. Largest product
     * 65535 * 936, below 2^31. */
    int32_t de = (int32_t)error - pid->history[pid->oldest];
    int32_t d = (int32_t)pid->kd * de / 32;
    pid->history[pid->oldest] = error;
    pid->oldest = (uint8_t)((pid->oldest + 1u) % PID_D_WINDOW);

    return (int16_t)clamp32(p + i + d, PID_OUTPUT_LIMIT);
}

int16_t pid_steer(int16_t u)
{
    if (u > -PID_STEER_DEADBAND && u < PID_STEER_DEADBAND) {
        return 0;
    }
    int32_t lift = PID_STEER_MIN - PID_STEER_DEADBAND;
    int32_t out = u > 0 ? (int32_t)u + lift : (int32_t)u - lift;
    return (int16_t)clamp32(out, PID_OUTPUT_LIMIT);
}
