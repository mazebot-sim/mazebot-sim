/*
 * The robot's firmware without its hardware, for the simulator.
 *
 * Does what the three main loops do around the logic in vendor/, and
 * nothing more (compare them when updating the vendored copy):
 *
 *   sensormodul/main.c         sens_step(): every 20 ms, filter and linearise
 *                              the IR ADC values, read the tape, integrate
 *                              the gyro, publish the telemetry
 *   kommunikationsmodul        pi_forward(): every 20 ms, hand the latest
 *     (bus_thread.c, router.c) telemetry to Styrmodul; sim_start(): what
 *                              the Pi sends on Start in autonomous mode
 *   styrmodul/main.c           ctrl_step(): every 25 ms, one
 *                              state_machine_step() and its outputs
 *
 * Plain integers and arrays in and out, so Python (ctypes) never needs the
 * layout of the C structs. All state is in one sim_t: many robots can run in
 * one process.
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>

#include "angle.h"
#include "filter.h"
#include "linearise.h"
#include "protocol.h"
#include "state_machine.h"
#include "tape.h"

typedef struct {
    /* Sensormodul */
    moving_avg4_t      filters[IR_SENSOR_COUNT];
    angle_t            heading;
    tape_goal_filter_t goal_filter;
    proto_telemetry_t  telemetry;       /* the latest published frame */
    bool               published;       /* one frame since sim_new() */

    /* Styrmodul */
    state_machine_t    sm;
    uint8_t            dist_left;       /* newest forwarded distances */
    uint8_t            dist_right;
    uint8_t            dist_front;
    int16_t            gyro_angle;
} sim_t;

sim_t *sim_new(void)
{
    sim_t *s = calloc(1, sizeof *s);
    if (s == NULL) {
        return NULL;
    }
    for (uint8_t ch = 0; ch < IR_SENSOR_COUNT; ch++) {
        moving_avg4_init(&s->filters[ch]);
    }
    angle_init(&s->heading);
    tape_goal_filter_init(&s->goal_filter);
    state_machine_init(&s->sm);
    /* "No wall" until the first frame, as in styrmodul/main.c. */
    s->dist_left = s->dist_right = s->dist_front = PROTO_DIST_NONE;
    return s;
}

void sim_free(sim_t *s)
{
    free(s);
}

/* Sensormodul, one 20 ms tick: ir_adc in the order of ir_sensor_t (right,
 * left, front-left, front-right, rear), the gyro's raw Z rate, the eleven
 * tape detectors' raw readings (high over tape). */
void sens_step(sim_t *s, const uint16_t ir_adc[IR_SENSOR_COUNT], int16_t gyro_raw,
               const uint16_t tape_raw[TAPE_SENSOR_COUNT])
{
    uint8_t  dist[IR_SENSOR_COUNT];
    uint16_t filtered[IR_SENSOR_COUNT];
    for (uint8_t ch = 0; ch < IR_SENSOR_COUNT; ch++) {
        filtered[ch] = moving_avg4_update(&s->filters[ch], ir_adc[ch]);
        dist[ch] = linearise_channel((ir_sensor_t)ch, filtered[ch]);
    }
    uint8_t front = linearise_front(filtered[IR_SENSOR_FRONT_LEFT],
                                    filtered[IR_SENSOR_FRONT_RIGHT]);

    tape_result_t tape = tape_calculate(tape_raw, TAPE_THRESHOLD);
    bool goal = tape_goal_filter_update(&s->goal_filter, tape.goal_detected);

    angle_update(&s->heading, gyro_raw);

    s->telemetry = (proto_telemetry_t){
        .dist_left_cm    = dist[IR_SENSOR_LEFT],
        .dist_right_cm   = dist[IR_SENSOR_RIGHT],
        .dist_front_cm   = front,
        .tape_offset     = goal ? PROTO_TAPE_GOAL : tape.offset,
        .gyro_angle_ddeg = angle_get(&s->heading),
        .dist_rear_cm    = dist[IR_SENSOR_REAR],
        .reserved        = 0,
        .flags           = 0,
    };
    s->published = true;
}

/* The latest telemetry: left, right, front, tape offset, gyro angle (tenths
 * of a degree), rear. */
void sens_telemetry(const sim_t *s, int32_t out[6])
{
    out[0] = s->telemetry.dist_left_cm;
    out[1] = s->telemetry.dist_right_cm;
    out[2] = s->telemetry.dist_front_cm;
    out[3] = s->telemetry.tape_offset;
    out[4] = s->telemetry.gyro_angle_ddeg;
    out[5] = s->telemetry.dist_rear_cm;
}

/* The Pi, one 20 ms period: the latest telemetry on to Styrmodul, as
 * on_frame(MSG_TELEMETRY) in styrmodul/main.c receives it. */
void pi_forward(sim_t *s)
{
    if (!s->published) {
        return;
    }
    const proto_telemetry_t *t = &s->telemetry;
    s->dist_left  = t->dist_left_cm;
    s->dist_right = t->dist_right_cm;
    s->dist_front = t->dist_front_cm;
    s->gyro_angle = t->gyro_angle_ddeg;
    state_machine_sensors_updated(&s->sm);
    state_machine_tape_updated(&s->sm, t->tape_offset);
}

/* Start in autonomous mode: the driving speed and run profile the GUI set,
 * then MOTION_CORRIDOR with the fork as the GUI left it (lowered). */
void sim_start(sim_t *s, uint8_t speed, uint8_t profile)
{
    state_machine_apply_speed(&s->sm, speed);
    state_machine_apply_run_profile(&s->sm, profile);
    proto_drive_cmd_t cmd = { .motion = MOTION_CORRIDOR, .gripper = GRIPPER_OPEN };
    state_machine_apply_drive_cmd(&s->sm, &cmd);
}

/* Styrmodul, one 25 ms tick. out: left PWM, left direction, right PWM,
 * right direction, fork servo pulse (us), RUN_PHASE_*, lifted (the
 * competition's timing), motion_state_t. */
void ctrl_step(sim_t *s, int32_t out[8])
{
    state_machine_step(&s->sm, s->dist_left, s->dist_right, s->dist_front, s->gyro_angle);
    out[0] = s->sm.motors.left_pwm;
    out[1] = s->sm.motors.left_dir;
    out[2] = s->sm.motors.right_pwm;
    out[3] = s->sm.motors.right_dir;
    out[4] = gripper_pulse_us(&s->sm.gripper);
    out[5] = state_machine_phase(&s->sm);
    out[6] = state_machine_lifted(&s->sm);
    out[7] = s->sm.state;
}

/* Sensormodul's linearisation of one channel (ir_sensor_t), for building
 * the inverse curve: distance -> ADC value. */
int32_t sim_linearise(int32_t channel, int32_t adc)
{
    return linearise_channel((ir_sensor_t)channel, (uint16_t)adc);
}

/* Styrmodul's route (route.h), for traces: the moves from the entrance,
 * oldest first, into out (ROUTE_MAX at most). Returns how many. */
int32_t sim_route(const sim_t *s, uint8_t out[ROUTE_MAX])
{
    for (uint8_t i = 0; i < s->sm.route.n; i++) {
        out[i] = s->sm.route.moves[i];
    }
    return s->sm.route.n;
}
