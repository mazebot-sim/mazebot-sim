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
#include "policy.h"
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
    uint8_t            dist_rear;       /* in the same frame; main.c drops it today */
    int16_t            gyro_angle;

    /* A learned policy (policy/policy.c), as Styrmodul would run it */
    policy_memory_t    policy_memory;
    const policy_net_t *net;            /* NULL: the PID drives */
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
    s->dist_left = s->dist_right = s->dist_front = s->dist_rear = PROTO_DIST_NONE;
    policy_memory_init(&s->policy_memory);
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
    s->dist_rear  = t->dist_rear_cm;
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
static void run_step(sim_t *s, int32_t out[8], bool policy_drives)
{
    s->sm.policy_drives = policy_drives;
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

void ctrl_step(sim_t *s, int32_t out[8])
{
    run_step(s, out, false);
}

/*
 * A learned policy on top of the corridor PID (rl/, docs/PLAN.md
 * milestone 4): its action corrects the PID's PWM (policy_pwm()). It drives
 * only in STATE_CORRIDOR_PID, forward, and not while the firmware brakes for
 * an opening, a wall or the finish, nor on the goal's tape: between two walls,
 * where it corrects the PID, and with a side open, where it corrects the
 * firmware's heading hold (an opening being confirmed, or one passed after a
 * turn).
 * While it drives, demon's active wall brake is off (sm->policy_drives,
 * firmware/patches/0003): the speed up to the firmware's stop is the
 * policy's. Stopping and turning at nodes stay the firmware's own.
 */
static bool corridor_driving(const sim_t *s)
{
    const state_machine_t *sm = &s->sm;
    return sm->autonomous && sm->state == STATE_CORRIDOR_PID && !sm->run_done &&
           sm->brake_ticks == 0 && sm->finish_brake_ticks == 0 &&
           !sm->tape_follow &&
           sm->motors.left_dir == DIR_FORWARD && sm->motors.right_dir == DIR_FORWARD &&
           sm->motors.left_pwm > 0 && sm->motors.right_pwm > 0;
}

static uint32_t step_um(motor_output_t m)
{
    return (uint32_t)drive_speed_mm_s((uint8_t)(((uint16_t)m.left_pwm + m.right_pwm) / 2u)) * 25u;
}

static uint32_t adjust(uint32_t v, uint32_t added, uint32_t instead)
{
    return v >= added ? v - added + instead : instead;
}

/* Styrmodul, one 25 ms tick, with the policy's action (speed and steer
 * corrections, Q12) applied to the PID's PWM when the step ends in corridor
 * driving. The firmware counts its distances from its own motor commands at
 * the end of the step; those counts are redone with the corrected ones, as
 * on a robot that runs the policy. out as ctrl_step(), then out[8]: 1 if the
 * policy's PWM was used. */
void ctrl_step_policy(sim_t *s, int32_t out[9], int16_t speed, int16_t steer)
{
    state_machine_t *sm = &s->sm;
    uint32_t start_before = sm->start_travel;
    uint32_t return_before = sm->return_travel;
    run_step(s, out, true);
    out[8] = 0;
    if (!corridor_driving(s)) {
        return;
    }
    int16_t action[POLICY_ACT] = { speed, steer };
    uint8_t left_pwm, right_pwm;
    policy_pwm(action, sm->motors.left_pwm, sm->motors.right_pwm, &left_pwm, &right_pwm);
    motor_output_t policy = { .left_pwm = left_pwm, .right_pwm = right_pwm,
                              .left_dir = DIR_FORWARD, .right_dir = DIR_FORWARD };
    uint32_t added = step_um(sm->motors), instead = step_um(policy);
    if (sm->start_travel != start_before) {
        sm->start_travel = adjust(sm->start_travel, added, instead);
    }
    if (sm->autonomous && sm->returning) {
        if (return_before < (uint32_t)SM_LINE_ARM_MM * 1000u) {
            sm->return_travel = adjust(sm->return_travel, added, instead);
        }
        if (sm->line_seen) {
            sm->line_travel = adjust(sm->line_travel, added, instead);
        }
    }
    sm->motors = policy;
    out[0] = left_pwm;
    out[1] = DIR_FORWARD;
    out[2] = right_pwm;
    out[3] = DIR_FORWARD;
    out[8] = 1;
}

/* What the policy sees besides the telemetry: out[0] 1 if the latest step
 * was corridor driving (the policy is asked only then), out[1] the heading
 * error against the corridor's heading in tenths of a degree (positive: the
 * corridor lies to the left), out[2] 1 on the way back, out[3] the next move
 * on the route back (route_move_t) or -1, out[4] and out[5] the latest left
 * and right PWM (negative backwards). */
void sim_policy_obs(const sim_t *s, int32_t out[6])
{
    const state_machine_t *sm = &s->sm;
    route_move_t next;
    out[0] = corridor_driving(s);
    out[1] = sm->heading_valid ? (int16_t)(sm->heading_ref - s->gyro_angle) : 0;
    out[2] = sm->returning;
    out[3] = sm->returning && !sm->lost_back && route_peek_return(&sm->route, &next) ? (int32_t)next : -1;
    out[4] = sm->motors.left_dir == DIR_FORWARD ? sm->motors.left_pwm : -sm->motors.left_pwm;
    out[5] = sm->motors.right_dir == DIR_FORWARD ? sm->motors.right_pwm : -sm->motors.right_pwm;
}

/* What the policy is shown, from Styrmodul's own state only. */
static policy_input_t policy_input(const sim_t *s)
{
    const state_machine_t *sm = &s->sm;
    int32_t obs[6];
    sim_policy_obs(s, obs);
    return (policy_input_t){
        .dist_left_cm = s->dist_left, .dist_right_cm = s->dist_right,
        .dist_front_cm = s->dist_front, .dist_rear_cm = s->dist_rear,
        .heading_err_ddeg = (int16_t)obs[1],
        .left_pwm = (int16_t)obs[4], .right_pwm = (int16_t)obs[5],
        .returning = sm->returning, .next_move = (int8_t)obs[3],
        .demon = sm->profile == RUN_PROFILE_DEMON,
    };
}

/* The policy's observation now (Q12, POLICY_OBS values), moving its memory
 * of the step before on: call it once per policy step, as training does. */
void sim_policy_features(sim_t *s, int16_t out[POLICY_OBS])
{
    policy_input_t in = policy_input(s);
    policy_observe(&in, &s->policy_memory, out);
}

/* The size of policy_net_t in int16_t: the flat weights rl/export.py writes. */
int32_t sim_policy_net_size(void)
{
    return (int32_t)(sizeof(policy_net_t) / sizeof(int16_t));
}

/* Let the integer network drive the corridors (NULL: the PID). net points to
 * sim_policy_net_size() int16_t, kept alive by the caller. */
void sim_set_net(sim_t *s, const int16_t *net)
{
    s->net = (const policy_net_t *)(const void *)net;
}

/* The network alone, for tests: Q12 observation in, speed and steer out. */
void sim_policy_act(const int16_t *net, const int16_t obs[POLICY_OBS], int16_t action[POLICY_ACT])
{
    policy_act((const policy_net_t *)(const void *)net, obs, action);
}

/* policy_pwm(), for tests: out left and right PWM. */
void sim_policy_pwm(int16_t speed, int16_t steer, uint8_t pid_left, uint8_t pid_right, int32_t out[2])
{
    int16_t action[POLICY_ACT] = { speed, steer };
    uint8_t l, r;
    policy_pwm(action, pid_left, pid_right, &l, &r);
    out[0] = l;
    out[1] = r;
}

/* Styrmodul, one 25 ms tick, with the integer network in place of the PID
 * wherever ctrl_step_policy() would ask a policy: as the robot would run
 * it. out as ctrl_step_policy(). */
void ctrl_step_net(sim_t *s, int32_t out[9])
{
    if (s->net == NULL || !corridor_driving(s)) {
        ctrl_step(s, out);
        out[8] = 0;
        return;
    }
    int16_t obs[POLICY_OBS], action[POLICY_ACT];
    sim_policy_features(s, obs);
    policy_act(s->net, obs, action);
    ctrl_step_policy(s, out, action[0], action[1]);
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
