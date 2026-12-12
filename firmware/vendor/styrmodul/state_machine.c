#include "state_machine.h"

/* Openings count again only on a side that has seen a wall since: after
 * Start, a turn, or a node driven through (its own openings, and the
 * corridor the robot came out of, are not new nodes). */
static void disarm_openings(state_machine_t *sm)
{
    sm->left_armed = false;
    sm->right_armed = false;
}

void state_machine_init(state_machine_t *sm)
{
    sm->state = STATE_STOPPED;
    sm->estop_by_button = false;
    pid_init(&sm->pid, SM_DEFAULT_KP, SM_DEFAULT_KI, SM_DEFAULT_KD);
    gripper_init(&sm->gripper);
    sm->motors = drive_stop();
    sm->manual_motion = MOTION_STOP;
    sm->maneuver_ticks = 0;
    sm->maneuver_limit = 0;
    sm->start_angle = 0;
    sm->maneuver_done = false;
    sm->sensor_age = SM_SENSOR_TIMEOUT_TICKS;  /* no values yet */
    sm->speed = SM_DEFAULT_SPEED;
    sm->autonomous = false;
    sm->goal_seen = false;
    sm->goal_pulse = false;
    sm->left_extra_done = false;
    sm->wall_brake = false;
    sm->reversed = false;
    sm->lost_back = false;
    sm->side_blank_um = 0;
    sm->side_blank_left = false;
    sm->in_maze = false;
    sm->back_node_found = false;
    sm->back_ticks = 0;
    sm->tape_offset = 0;
    sm->tape_follow = false;
    sm->tape_ticks = 0;
    sm->tape_travel = 0;
    sm->start_travel = 0;
    sm->heading_ref = 0;
    sm->heading_acc = 0;
    sm->heading_valid = false;
    sm->heading_hold = false;
    disarm_openings(sm);
    sm->right_open_ticks = 0;
    sm->opening_lag_speed = 0;
    sm->brake_ticks = 0;
    sm->left_open_ticks = 0;
    sm->node_seen_left = false;
    sm->node_seen_right = false;
    route_init(&sm->route);
    sm->returning = false;
    sm->carrying = false;
    sm->profile = RUN_PROFILE_SAFE;
    sm->run_started = false;
    sm->run_done = false;
    sm->return_travel = 0;
    sm->line_seen = false;
    sm->line_travel = 0;
    sm->line_stop_mm = SM_LINE_TO_REAR_MM;
    sm->finish_brake_ticks = 0;
}

/* Forget any node in progress: counters and what the sides showed. */
static void clear_node(state_machine_t *sm)
{
    sm->right_open_ticks = 0;
    sm->left_open_ticks = 0;
    sm->node_seen_left = false;
    sm->node_seen_right = false;
}

void state_machine_emergency_stop(state_machine_t *sm)
{
    sm->state = STATE_EMERGENCY_STOP;
    sm->motors = drive_stop();
    sm->autonomous = false;
    sm->brake_ticks = 0;
    sm->finish_brake_ticks = 0;
}

void state_machine_button_stop(state_machine_t *sm)
{
    state_machine_emergency_stop(sm);
    sm->estop_by_button = true;
}

void state_machine_apply_drive_cmd(state_machine_t *sm, const proto_drive_cmd_t *cmd)
{
    sm->finish_brake_ticks = 0;      /* any command ends braking (KR-SAK-001) */
    if (cmd->motion != MOTION_CORRIDOR) {
        sm->brake_ticks = 0;
    }
    if (sm->state == STATE_EMERGENCY_STOP) {
        if (sm->estop_by_button) {
            return;
        }
        pid_reset(&sm->pid);
    }
    if (sm->carrying && (cmd->motion == MOTION_STOP || cmd->motion == MOTION_CORRIDOR)) {
        /* Carrying: keep the fork up whatever the GUI's slider says. */
    } else {
        gripper_set_target(&sm->gripper, cmd->gripper);
        if (cmd->motion != MOTION_STOP && cmd->motion != MOTION_CORRIDOR) {
            sm->carrying = false;        /* the operator drives: the fork is theirs */
        }
    }
    if (cmd->motion == MOTION_CORRIDOR) {
        if (sm->state != STATE_CORRIDOR_PID) {
            pid_reset(&sm->pid);
        }
        sm->manual_motion = MOTION_STOP;
        sm->maneuver_done = false;
        if (!sm->autonomous) {
            /* Start after a stop: carrying, the way back goes on;
             * otherwise a new search from the entrance. */
            sm->heading_valid = false;
            sm->heading_hold = false;
            disarm_openings(sm);   /* the entrance is not an opening */
            sm->side_blank_um = 0;
            sm->in_maze = sm->carrying;   /* a new search: not in the maze yet */
            clear_node(sm);
            if (!sm->carrying) {
                route_init(&sm->route);
                sm->returning = false;
                sm->lost_back = false;
                sm->start_travel = 0;    /* behind the start line again */
                sm->return_travel = 0;
                sm->line_seen = false;
            }
            sm->run_started = true;
            sm->run_done = false;
        }
        sm->autonomous = true;
        /* Start pressed again while under way: carry on. */
        if (sm->state != STATE_AT_WALL && sm->state != STATE_TO_OPENING &&
            sm->state != STATE_TO_EXIT && sm->state != STATE_GRIP_OBJECT &&
            sm->state != STATE_BACK_OFF_GOAL && sm->state != STATE_BACK_TO_NODE &&
            sm->state != STATE_TURN_LEFT_90 &&
            sm->state != STATE_TURN_RIGHT_90 && sm->state != STATE_ROTATE_180) {
            sm->state = STATE_CORRIDOR_PID;
        }
        return;
    }
    if (cmd->motion != MOTION_STOP) {
        sm->run_started = false;     /* driven by hand: no run to report */
        sm->run_done = false;
    }
    sm->autonomous = false;
    sm->manual_motion = cmd->motion;
    sm->state = STATE_MANUAL;
}

void state_machine_apply_run_profile(state_machine_t *sm, uint8_t profile)
{
    sm->profile = profile;
}

bool state_machine_profile_lamp(const state_machine_t *sm, uint16_t tick)
{
    if (sm->profile == RUN_PROFILE_SUPER_DEMON) {
        return (tick / SM_LAMP_BLINK_TICKS) % 2u == 0u;
    }
    return sm->profile == RUN_PROFILE_DEMON;
}

uint8_t state_machine_phase(const state_machine_t *sm)
{
    /* The Pi's MSG_EMERGENCY_STOP is also its plain stop (mode change, link
     * lost, the GUI's stop): only the button shows as an emergency. */
    if (sm->state == STATE_EMERGENCY_STOP && sm->estop_by_button) {
        return RUN_PHASE_EMERGENCY;
    }
    if (sm->state == STATE_MANUAL && sm->manual_motion != MOTION_STOP) {
        return RUN_PHASE_MANUAL;
    }
    if (sm->autonomous && sm->state != STATE_EMERGENCY_STOP) {
        if (sm->state == STATE_GRIP_OBJECT || sm->state == STATE_BACK_OFF_GOAL) {
            return RUN_PHASE_GOAL;
        }
        return sm->returning ? RUN_PHASE_RETURN : RUN_PHASE_SEARCH;
    }
    if (sm->run_done) {
        return RUN_PHASE_DONE;
    }
    return sm->run_started ? RUN_PHASE_STOPPED : RUN_PHASE_IDLE;
}

bool state_machine_lifted(const state_machine_t *sm)
{
    if (sm->run_done) {
        return true;
    }
    return sm->autonomous && sm->state != STATE_EMERGENCY_STOP &&
           (sm->state == STATE_BACK_OFF_GOAL || sm->returning);
}

void state_machine_apply_speed(state_machine_t *sm, uint8_t speed)
{
    sm->speed = speed;
}

void state_machine_sensors_updated(state_machine_t *sm)
{
    sm->sensor_age = 0;
}

void state_machine_tape_updated(state_machine_t *sm, int8_t tape_offset)
{
    sm->goal_seen = tape_offset == PROTO_TAPE_GOAL;
    if (sm->goal_seen) {
        sm->goal_pulse = true;       /* kept until a step has seen it */
    }
    sm->tape_offset = tape_offset;
}

void state_machine_apply_pid_params(state_machine_t *sm, const proto_pid_params_t *params)
{
    pid_set_params(&sm->pid, params);
}

void state_machine_set_state(state_machine_t *sm, motion_state_t state, int16_t gyro_angle)
{
    if (sm->state == STATE_EMERGENCY_STOP) {
        return;
    }

    sm->state = state;
    sm->maneuver_ticks = 0;
    sm->start_angle = gyro_angle;
    sm->maneuver_done = false;

    switch (state) {
    case STATE_CORRIDOR_PID:
        pid_reset(&sm->pid);
        break;
    case STATE_TURN_LEFT_90:
    case STATE_TURN_RIGHT_90:
        sm->maneuver_limit = SM_TURN_90_MAX_TICKS;
        break;
    case STATE_ROTATE_180:
        sm->maneuver_limit = SM_ROTATE_180_MAX_TICKS;
        break;
    case STATE_GRIP_OBJECT: {
        sm->maneuver_limit = SM_GRIP_MAX_TICKS;   /* the lift starts after SM_GRIP_WAIT_TICKS */
        uint16_t v = drive_speed_mm_s(SM_TAPE_SPEED);
        sm->grip_creep = v ? (uint8_t)(((uint32_t)SM_GOAL_CREEP_MM * 1000u / v + 12u) / 25u) : 0u;
        break;
    }
    default:
        break;
    }
}

static void finish_maneuver(state_machine_t *sm)
{
    sm->state = STATE_STOPPED;
    sm->motors = drive_stop();
    sm->maneuver_done = true;
}

static bool side_open(uint8_t dist_cm)
{
    return dist_cm > SM_SIDE_OPEN_CM;  /* includes PROTO_DIST_NONE (255) */
}

/* A turn of turned_ddeg (counter-clockwise positive) has finished: in
 * autonomous driving, drive on down the new corridor, whose heading is the
 * old one turned by exactly that much; otherwise stay stopped. */
static void after_turn(state_machine_t *sm, int16_t gyro_angle, int16_t turned_ddeg)
{
    if (sm->autonomous) {
        state_machine_set_state(sm, STATE_CORRIDOR_PID, gyro_angle);
        sm->maneuver_done = true;
        if (sm->heading_valid) {
            sm->heading_ref = (int16_t)(sm->heading_ref + turned_ddeg);  /* wraps like the gyro */
        } else {
            sm->heading_ref = gyro_angle;
            sm->heading_valid = true;
        }
        sm->heading_acc = 0;
        sm->heading_hold = false;
        /* The corner just turned round is still beside the robot. */
        disarm_openings(sm);
        clear_node(sm);
        bool quarter = turned_ddeg == 900 || turned_ddeg == -900;
        sm->side_blank_um = quarter ? (uint32_t)SM_TURN_SIDE_BLANK_MM * 1000u : 0u;
        sm->side_blank_left = turned_ddeg > 0;
    }
}

/* Whether this side can not open here: the side just turned towards,
 * within SM_TURN_SIDE_BLANK_MM of the turn. */
static bool side_blanked(const state_machine_t *sm, bool left)
{
    return sm->side_blank_um > 0u && sm->side_blank_left == left;
}

/* Moves heading_ref 1/SM_HEADING_FOLLOW_DIV of the way to the gyro, keeping
 * the remainder so small differences still add up. */
static void follow_heading(state_machine_t *sm, int16_t gyro_angle)
{
    sm->heading_acc = (int16_t)(sm->heading_acc + (int16_t)(gyro_angle - sm->heading_ref));
    int16_t step = sm->heading_acc / SM_HEADING_FOLLOW_DIV;
    sm->heading_acc = (int16_t)(sm->heading_acc - step * SM_HEADING_FOLLOW_DIV);
    sm->heading_ref = (int16_t)(sm->heading_ref + step);
}

uint8_t sm_turn_pwm(uint8_t speed)
{
#if SM_TURN_FOLLOWS_SPEED
    if (speed > SM_TURN_MAX_SPEED) {
        return SM_TURN_MAX_SPEED;
    }
    return speed > SM_TURN_SPEED ? speed : SM_TURN_SPEED;
#else
    (void)speed;
    return SM_TURN_SPEED;
#endif
}

uint8_t sm_active_brake_ticks(uint8_t meet_speed)
{
    if (meet_speed < SM_ACTIVE_BRAKE_MIN_SPEED) {
        return 0;
    }
    return (uint8_t)((meet_speed - SM_OPENING_SPEED + SM_ACTIVE_BRAKE_PWM_PER_TICK - 1u) /
                     SM_ACTIVE_BRAKE_PWM_PER_TICK);
}

uint16_t sm_opening_drive_ticks(uint8_t lag_speed, uint8_t drive_speed, uint16_t target_mm)
{
    uint32_t v_drive = drive_speed_mm_s(drive_speed);
    if (v_drive == 0) {
        return SM_OPENING_MAX_TICKS;
    }
    /* Distances from the near corner, in mm: driven in the sensor lag at the
     * speed the opening was met at, and rolled after the motors stop. */
    uint32_t v_meet = drive_speed_mm_s(lag_speed);
    uint32_t lag_mm = v_meet * SM_OPENING_LAG_MS / 1000u;
    uint32_t roll_mm = v_drive * SM_OPENING_ROLLOUT_MS / 1000u;
    /* Slowing from v_meet to v_drive is not instant: extra distance grows
     * with the speed shed; less with active braking (met fast). */
    uint32_t brake_ms = sm_active_brake_ticks(lag_speed) ? SM_OPENING_ACTIVE_BRAKE_MS : SM_OPENING_BRAKE_MS;
    uint32_t brake_mm = v_meet > v_drive ? (v_meet - v_drive) * brake_ms / 1000u : 0u;
    uint32_t used_mm = lag_mm + roll_mm + brake_mm;
    if (used_mm >= target_mm) {
        return 0;                    /* already there: stop on the next tick */
    }
    uint32_t left_mm = target_mm - used_mm;
    uint32_t ticks = (left_mm * 1000u / v_drive + 24u) / 25u;       /* round up */
    return ticks > SM_OPENING_MAX_TICKS ? SM_OPENING_MAX_TICKS : (uint16_t)ticks;
}

uint16_t sm_speed_kp(uint16_t kp, uint8_t speed)
{
    if (SM_KP_REF_SPEED == 0u || speed <= SM_KP_REF_SPEED) {
        return kp;
    }
    uint32_t scaled = (uint32_t)kp * speed / SM_KP_REF_SPEED;
    return scaled > 0xFFFFu ? 0xFFFFu : (uint16_t)scaled;
}

/* Autonomous driving PWM before slow-downs: the GUI's speed when searching
 * or lost, the profile's on the way back. */
static uint8_t run_speed(const state_machine_t *sm)
{
    if (!sm->returning || sm->lost_back || SM_RETURN_SPEED == 0u) {
        return sm->speed;            /* searching, or lost on the way back */
    }
    return sm->profile >= RUN_PROFILE_DEMON ? (uint8_t)SM_RETURN_SPEED : (uint8_t)SM_SAFE_RETURN_SPEED;
}

/* The mean forward PWM of the latest step, 0 unless both drive forward. */
static uint8_t forward_pwm(const state_machine_t *sm)
{
    if (sm->motors.left_dir != DIR_FORWARD || sm->motors.right_dir != DIR_FORWARD) {
        return 0;
    }
    return (uint8_t)(((uint16_t)sm->motors.left_pwm + sm->motors.right_pwm) / 2u);
}

/* Forward distance of the latest step, um. */
static uint32_t forward_step_um(const state_machine_t *sm)
{
    return (uint32_t)drive_speed_mm_s(forward_pwm(sm)) * 25u;   /* mm/s * 25 ms */
}

uint8_t sm_finish_brake_ticks(uint8_t speed)
{
    return (uint8_t)((speed + SM_FINISH_BRAKE_PWM_PER_TICK - 1u) / SM_FINISH_BRAKE_PWM_PER_TICK);
}

/* The finish line (SM_LINE_TO_REAR_MM): true when the run ends here. */
static bool over_finish_line(state_machine_t *sm)
{
    if (!sm->autonomous || !sm->returning ||
        (!sm->lost_back && (sm->route.n != 0 || sm->route.lost))) {
        return false;                /* lost: any line ends it (SM_LOST_BACK) */
    }
    if (!sm->line_seen && (sm->goal_seen || sm->goal_pulse) && sm->return_travel >= (uint32_t)SM_LINE_ARM_MM * 1000u) {
        sm->line_seen = true;
        sm->line_travel = 0;
        sm->line_stop_mm = SM_LINE_TO_REAR_MM;   /* a variable: no always-true compare at 0 */
    }
    if (sm->line_seen && sm->line_travel >= (uint32_t)sm->line_stop_mm * 1000u) {
        /* The speed is the last step's, taken before the motors stop. */
        uint8_t ticks = sm_finish_brake_ticks(forward_pwm(sm));
        finish_maneuver(sm);         /* over the line: done, fork up */
        sm->autonomous = false;
        sm->returning = false;
        sm->run_done = true;
        sm->finish_brake_ticks = ticks;
        return true;
    }
    return false;
}

/* The way back as demon or super demon. */
static bool demon_back(const state_machine_t *sm)
{
    return sm->returning && sm->profile >= RUN_PROFILE_DEMON;
}

/* The way back as super demon (the SM_SUPER_* settings). */
static bool super_back(const state_machine_t *sm)
{
    return sm->returning && sm->profile == RUN_PROFILE_SUPER_DEMON;
}

static uint8_t wall_brake_cm(const state_machine_t *sm)
{
    return super_back(sm) ? (uint8_t)SM_SUPER_WALL_BRAKE_CM : (uint8_t)SM_DEMON_WALL_BRAKE_CM;
}

/* Backing out of the goal's dead end (STATE_BACK_TO_NODE). */
static uint8_t reverse_speed(const state_machine_t *sm)
{
    return demon_back(sm) ? (uint8_t)SM_DEMON_REVERSE_SPEED : (uint8_t)SM_REVERSE_SPEED;
}

static uint8_t goal_backup_speed(const state_machine_t *sm)
{
    return super_back(sm) ? (uint8_t)SM_SUPER_GOAL_BACKUP_SPEED : (uint8_t)SM_GOAL_BACKUP_SPEED;
}

/* Driving PWM into an opening. */
static uint8_t opening_speed(const state_machine_t *sm)
{
    uint8_t speed = run_speed(sm);
    uint8_t cap = super_back(sm) ? (uint8_t)SM_SUPER_OPENING_SPEED : (uint8_t)SM_OPENING_SPEED;
    return speed > cap ? cap : speed;
}

/* Autonomous driving PWM with the slow-down for a wall ahead. */
static uint8_t approach_speed(const state_machine_t *sm, uint8_t dist_front_cm)
{
    uint8_t speed = run_speed(sm);
    if (sm->returning && sm->route.n == 0 && !sm->route.lost && !sm->lost_back) {
        /* The last stretch: only the finish line stops it. */
        return speed;
    }
    if (demon_back(sm)) {
        /* Full speed until wall_brake_cm(); the corridor step brakes. */
        return dist_front_cm <= wall_brake_cm(sm) && speed > SM_APPROACH_SPEED
               ? (uint8_t)SM_APPROACH_SPEED : speed;
    }
    if (dist_front_cm <= SM_APPROACH_CM && speed > SM_APPROACH_SPEED) {
        return SM_APPROACH_SPEED;   /* PROTO_DIST_NONE (255) is never this close */
    }
    return speed;
}

/* Steering against pointing askew of heading_ref, added to the PID's (see
 * SM_HEADING_DAMP_DDEG_PER_STEP). Positive steers left, as u. */
static int16_t heading_damping(const state_machine_t *sm, int16_t gyro_angle)
{
#if SM_HEADING_DAMP_DDEG_PER_STEP > 0
    int16_t err = (int16_t)(sm->heading_ref - gyro_angle);
    return (int16_t)(err / SM_HEADING_DAMP_DDEG_PER_STEP);
#else
    (void)sm;
    (void)gyro_angle;
    return 0;
#endif
}

/* Drives forward holding heading_ref (a side open). */
static void hold_heading(state_machine_t *sm, int16_t gyro_angle, uint8_t speed)
{
    sm->heading_hold = true;
    sm->tape_follow = false;         /* a side open: not in the goal's dead end */
    sm->tape_ticks = 0;
    int16_t err = (int16_t)(sm->heading_ref - gyro_angle);
    int16_t u = (int16_t)(err / SM_HEADING_DDEG_PER_STEP);
    sm->motors = drive_pid_forward(pid_steer(u), speed);
}

/* Autonomous: stop and stand still before choosing a turn. */
static void enter_at_wall(state_machine_t *sm)
{
    sm->state = STATE_AT_WALL;
    sm->maneuver_ticks = 0;
    sm->motors = drive_stop();
}

int16_t sm_corridor_error(uint8_t dist_left_cm, uint8_t dist_right_cm, int8_t left_cm)
{
    int16_t e = pid_error(dist_left_cm, dist_right_cm);
    if (dist_left_cm != PROTO_DIST_NONE && dist_right_cm != PROTO_DIST_NONE) {
        e = (int16_t)(e + 2 * left_cm);
    }
    return e;
}

/* Past the start line: the goal marking and the T's stem count. */
static bool past_start_line(const state_machine_t *sm)
{
    return sm->start_travel >= (uint32_t)SM_START_LINE_MM * 1000u;
}

/* Counts the distance driven since Start, until past the start line. */
static void count_start_travel(state_machine_t *sm)
{
    if (!sm->autonomous || past_start_line(sm) ||
        sm->motors.left_dir != DIR_FORWARD || sm->motors.right_dir != DIR_FORWARD) {
        return;
    }
    uint16_t pwm = (uint16_t)(((uint16_t)sm->motors.left_pwm + sm->motors.right_pwm) / 2u);
    sm->start_travel += (uint32_t)drive_speed_mm_s((uint8_t)pwm) * 25u;   /* mm/s * 25 ms */
}

static bool tape_seen(const state_machine_t *sm)
{
    return sm->tape_offset != 0 && sm->tape_offset != PROTO_TAPE_GOAL;
}

/* Searching past the start line: the goal T's stem counts. */
static bool may_follow_tape(const state_machine_t *sm)
{
    return sm->autonomous && !sm->returning && !sm->carrying && past_start_line(sm);
}

/* Whether the robot is on the T's stem: from the first tape offset until
 * SM_TAPE_LOST_TICKS without one (0 is both centred and no tape). */
static bool on_goal_stem(state_machine_t *sm)
{
    if (!may_follow_tape(sm)) {
        sm->tape_follow = false;
        sm->tape_ticks = 0;
        return false;
    }
    if (tape_seen(sm)) {
        if (!sm->tape_follow) {
            sm->tape_follow = true;
            sm->tape_travel = 0;
            pid_reset(&sm->pid);
        }
        sm->tape_ticks = 0;
        return true;
    }
    if (sm->tape_follow && ++sm->tape_ticks >= SM_TAPE_LOST_TICKS) {
        sm->tape_follow = false;     /* off the tape: the walls again */
        sm->tape_ticks = 0;
        pid_reset(&sm->pid);
    }
    return sm->tape_follow;
}

/* On the stem: slow, steered on the tape offset alone, no wall stop. */
static void drive_on_stem(state_machine_t *sm)
{
    /* Tape right of centre: steer right (negative). */
    int16_t off = tape_seen(sm) ? sm->tape_offset : 0;
    int16_t err = (int16_t)(-(SM_TAPE_SIGN) * off / SM_TAPE_ERR_DIV);
    int16_t u = pid_step(&sm->pid, err);
    if (u > PID_OUTPUT_LIMIT) {
        u = PID_OUTPUT_LIMIT;
    } else if (u < -PID_OUTPUT_LIMIT) {
        u = -PID_OUTPUT_LIMIT;
    }
    sm->motors = drive_pid_forward(pid_steer(u), SM_TAPE_SPEED);
    sm->tape_travel += (uint32_t)drive_speed_mm_s(SM_TAPE_SPEED) * 25u;   /* mm/s * 25 ms */
}

/* The goal and the wall ahead end forward driving. Returns true if the
 * robot stopped. */
static bool stop_for_goal_or_wall_at(state_machine_t *sm, uint8_t dist_front_cm, int16_t gyro_angle,
                                     uint8_t stop_cm);

static bool stop_for_goal_or_wall(state_machine_t *sm, uint8_t dist_front_cm, int16_t gyro_angle)
{
    return stop_for_goal_or_wall_at(sm, dist_front_cm, gyro_angle, SM_FRONT_STOP_CM);
}

static bool stop_for_goal_or_wall_at(state_machine_t *sm, uint8_t dist_front_cm, int16_t gyro_angle,
                                     uint8_t stop_cm)
{
    if (sm->goal_seen && !sm->returning && !sm->carrying && past_start_line(sm)) {
        /* Searching, on the T's cross bar: on to the table and lift. */
        state_machine_set_state(sm, STATE_GRIP_OBJECT, gyro_angle);
        sm->motors = sm->grip_creep ? drive_pid_forward(pid_steer(0), SM_TAPE_SPEED) : drive_stop();
        return true;
    }
    if (dist_front_cm <= stop_cm) {  /* PROTO_DIST_NONE is 255: no wall */
        if (sm->autonomous) {
            enter_at_wall(sm);
        } else {
            finish_maneuver(sm);
        }
        return true;
    }
    return false;
}

/* Counts a turn from heading_ref instead of where the robot points, if
 * within SM_TURN_ALIGN_MAX_DDEG, so a robot stopped askew ends straight. */
static void align_turn_to_corridor(state_machine_t *sm, int16_t gyro_angle)
{
    if (!sm->heading_valid) {
        return;
    }
    int16_t off = (int16_t)(gyro_angle - sm->heading_ref);
    if (off > SM_TURN_ALIGN_MAX_DDEG || off < -SM_TURN_ALIGN_MAX_DDEG) {
        return;
    }
    sm->start_angle = sm->heading_ref;
}

/* A side open SM_OPENING_CONFIRM_TICKS in a row is an opening of this node. */
static void count_open_sides(state_machine_t *sm, bool left_open, bool right_open)
{
    if (left_open) {
        if (sm->left_open_ticks < SM_OPENING_CONFIRM_TICKS) {
            sm->left_open_ticks++;
        }
    } else {
        sm->left_open_ticks = 0;
    }
    if (right_open) {
        if (sm->right_open_ticks < SM_OPENING_CONFIRM_TICKS) {
            sm->right_open_ticks++;
        }
    } else {
        sm->right_open_ticks = 0;
    }
    if (sm->left_open_ticks >= SM_OPENING_CONFIRM_TICKS) {
        sm->node_seen_left = true;
    }
    if (sm->right_open_ticks >= SM_OPENING_CONFIRM_TICKS) {
        sm->node_seen_right = true;
    }
}

static void stop_lost(state_machine_t *sm)
{
    /* Stand still rather than guess; the fork stays up. */
    finish_maneuver(sm);
    sm->maneuver_done = false;
    sm->autonomous = false;
}

static void turn_or_go(state_machine_t *sm, route_move_t move, int16_t gyro_angle);
static void start_exit(state_machine_t *sm);

/* The way back does not fit this node (SM_LOST_BACK). */
static void lose_way_back(state_machine_t *sm, route_move_t right_hand, int16_t gyro_angle)
{
#if SM_LOST_BACK
    sm->lost_back = true;
    turn_or_go(sm, right_hand, gyro_angle);
#else
    (void)right_hand;
    (void)gyro_angle;
    stop_lost(sm);
#endif
}

static void node_decide(state_machine_t *sm, uint8_t dist_left_cm, uint8_t dist_right_cm,
                        uint8_t dist_front_cm, int16_t gyro_angle);

/* Rotates until the gyro has turned target_ddeg. On the tick limit the turn
 * failed and the run ends. */
static void turn(state_machine_t *sm, bool left, int16_t target_ddeg, int16_t gyro_angle)
{
    uint8_t pwm = sm_turn_pwm(run_speed(sm));
    if (super_back(sm)) {
        uint8_t s = run_speed(sm);
        pwm = s > SM_SUPER_TURN_MAX_SPEED ? (uint8_t)SM_SUPER_TURN_MAX_SPEED
                                          : (s < SM_TURN_SPEED ? (uint8_t)SM_TURN_SPEED : s);
    }
    sm->motors = drive_rotate(left, pwm);
    int16_t turned = (int16_t)(gyro_angle - sm->start_angle);
    if (!left) {
        turned = (int16_t)-turned;
    }

    /* Lag lead (SM_TURN_LAG_TICKS). history[slot] holds `turned` from
     * SM_TURN_RATE_WINDOW ticks ago. */
    int16_t lead = 0;
    uint8_t slot = (uint8_t)(sm->maneuver_ticks % SM_TURN_RATE_WINDOW);
    if (pwm > SM_TURN_SPEED && sm->maneuver_ticks >= SM_TURN_RATE_WINDOW) {
        int16_t rate = (int16_t)((turned - sm->turn_history[slot]) / (int16_t)SM_TURN_RATE_WINDOW);
        if (rate > 0) {
            lead = (int16_t)(rate * (int16_t)SM_TURN_LAG_TICKS);
        }
    }
    sm->turn_history[slot] = turned;

    if (turned + lead >= target_ddeg) {
        finish_maneuver(sm);
        after_turn(sm, gyro_angle, left ? target_ddeg : (int16_t)-target_ddeg);
    } else if (++sm->maneuver_ticks >= sm->maneuver_limit) {
        finish_maneuver(sm);
        sm->maneuver_done = false;
        sm->autonomous = false;
    }
}

/* The route is used up: on to the finish line (at most SM_EXIT_MAX_MM). */
static void start_exit(state_machine_t *sm)
{
    sm->state = STATE_TO_EXIT;
    sm->maneuver_ticks = 0;
    uint16_t v = drive_speed_mm_s(run_speed(sm));
    sm->maneuver_limit = v ? (uint16_t)(((uint32_t)SM_EXIT_MAX_MM * 1000u / v + 24u) / 25u)
                           : SM_OPENING_MAX_TICKS;
    pid_reset(&sm->pid);
}

/* Carries out a node's move. */
static void turn_or_go(state_machine_t *sm, route_move_t move, int16_t gyro_angle)
{
    switch (move) {
    case ROUTE_RIGHT:
        state_machine_set_state(sm, STATE_TURN_RIGHT_90, gyro_angle);
        break;
    case ROUTE_LEFT:
        state_machine_set_state(sm, STATE_TURN_LEFT_90, gyro_angle);
        break;
    case ROUTE_BACK:
        state_machine_set_state(sm, STATE_ROTATE_180, gyro_angle);
        break;
    default:                         /* straight on through the node */
        sm->state = STATE_CORRIDOR_PID;
        pid_reset(&sm->pid);
        disarm_openings(sm);   /* not this opening again */
        return;
    }
    align_turn_to_corridor(sm, gyro_angle);
}

/* Whether node_decide() will turn left here (SM_LEFT_TURN_LATER_MM). */
static bool will_turn_left(const state_machine_t *sm, uint8_t dist_left_cm, uint8_t dist_right_cm,
                           uint8_t dist_front_cm)
{
    if (sm->returning && !sm->lost_back) {
        route_move_t next;
        return route_peek_return(&sm->route, &next) && next == ROUTE_LEFT;
    }
    bool right = sm->node_seen_right || side_open(dist_right_cm);
    bool left = sm->node_seen_left || side_open(dist_left_cm);
    bool ahead = dist_front_cm > SM_NODE_FRONT_OPEN_CM;
    return left && !right && !ahead;
}

/* Standing still at a node: which ways are open, and which way to go. */
static void node_decide(state_machine_t *sm, uint8_t dist_left_cm, uint8_t dist_right_cm,
                        uint8_t dist_front_cm, int16_t gyro_angle)
{
    bool right = (sm->node_seen_right || side_open(dist_right_cm)) && !side_blanked(sm, false);
    bool left = (sm->node_seen_left || side_open(dist_left_cm)) && !side_blanked(sm, true);
    bool ahead = dist_front_cm > SM_NODE_FRONT_OPEN_CM;
    clear_node(sm);
    sm->side_blank_um = 0;

    route_move_t move;
    route_move_t right_hand = right ? ROUTE_RIGHT : ahead ? ROUTE_STRAIGHT : left ? ROUTE_LEFT : ROUTE_BACK;
    if (!sm->returning) {
        /* Searching: the right-hand rule, and remember the move. */
        route_push(&sm->route, right_hand);
        turn_or_go(sm, right_hand, gyro_angle);
        return;
    }
    if (sm->lost_back) {
        turn_or_go(sm, right_hand, gyro_angle);   /* lost: the right-hand rule */
        return;
    }
    if (!route_pop_return(&sm->route, &move)) {
        if (sm->route.lost || !ahead) {
            lose_way_back(sm, right_hand, gyro_angle);
            return;
        }
        start_exit(sm);              /* route used up: this is the entrance */
        return;
    }
    if (sm->reversed) {
        /* Backed out facing the goal: the way back's right is the robot's
         * left, and straight on is behind it. */
        sm->reversed = false;
        motion_state_t turn_to;
        bool ok;
        if (move == ROUTE_RIGHT) {
            turn_to = STATE_TURN_LEFT_90;
            ok = left;
        } else if (move == ROUTE_LEFT) {
            turn_to = STATE_TURN_RIGHT_90;
            ok = right;
        } else if (move == ROUTE_STRAIGHT) {
            turn_to = STATE_ROTATE_180;
            ok = true;
        } else {
            turn_to = STATE_STOPPED;
            ok = false;
        }
        if (!ok) {
#if SM_LOST_BACK
            /* Lost: the right-hand rule's right is the robot's left; else
             * round, and on from there. */
            sm->lost_back = true;
            turn_to = left ? STATE_TURN_LEFT_90 : STATE_ROTATE_180;
#else
            stop_lost(sm);
            return;
#endif
        }
        state_machine_set_state(sm, turn_to, gyro_angle);
        align_turn_to_corridor(sm, gyro_angle);
        return;
    }
    bool possible = (move == ROUTE_RIGHT && right) || (move == ROUTE_LEFT && left) ||
                    (move == ROUTE_STRAIGHT && ahead);
    if (!possible) {
        lose_way_back(sm, right_hand, gyro_angle);
        return;
    }
    turn_or_go(sm, move, gyro_angle);
}

void state_machine_step(state_machine_t *sm, uint8_t dist_left_cm, uint8_t dist_right_cm,
                        uint8_t dist_front_cm, int16_t gyro_angle)
{
    gripper_step(&sm->gripper);
    if (sm->sensor_age < SM_SENSOR_TIMEOUT_TICKS) {
        sm->sensor_age++;
    }

    /* No autonomous driving on old sensor values; manual is the operator's. */
    if (sm->sensor_age >= SM_SENSOR_TIMEOUT_TICKS &&
        (sm->state == STATE_CORRIDOR_PID || sm->state == STATE_TO_OPENING ||
         sm->state == STATE_AT_WALL || sm->state == STATE_TO_EXIT ||
         sm->state == STATE_BACK_OFF_GOAL || sm->state == STATE_BACK_TO_NODE ||
         sm->state == STATE_TURN_LEFT_90 || sm->state == STATE_TURN_RIGHT_90 ||
         sm->state == STATE_ROTATE_180)) {
        sm->state = STATE_STOPPED;
        sm->autonomous = false;
    }

    switch (sm->state) {
    case STATE_MANUAL: {
        /* Manual rotation at least as fast as an autonomous turn. */
        uint8_t speed = sm->speed;
        if ((sm->manual_motion == MOTION_ROTATE_LEFT || sm->manual_motion == MOTION_ROTATE_RIGHT)
            && speed < SM_TURN_SPEED) {
            speed = SM_TURN_SPEED;
        }
        sm->motors = drive_manual(sm->manual_motion, speed);
        break;
    }

    case STATE_CORRIDOR_PID: {
        if (over_finish_line(sm)) {
            break;
        }
        if (on_goal_stem(sm) && !sm->goal_seen) {
            /* On the stem: only the tape steers; no cross bar within
             * SM_TAPE_MAX_MM: stop. */
            if (sm->tape_travel >= (uint32_t)SM_TAPE_MAX_MM * 1000u) {
                stop_lost(sm);
                break;
            }
            drive_on_stem(sm);
            break;
        }
        if (stop_for_goal_or_wall(sm, dist_front_cm, gyro_angle)) {
            break;
        }
        if (!sm->heading_valid) {
            sm->heading_ref = gyro_angle;
            sm->heading_acc = 0;
            sm->heading_valid = true;
        }
        uint8_t speed = approach_speed(sm, dist_front_cm);
        bool left_open = side_open(dist_left_cm);
        bool right_open = side_open(dist_right_cm);
        if (!left_open && !right_open) {
            sm->in_maze = true;      /* both walls: inside the maze */
        }
        bool left_counts = left_open && sm->left_armed && sm->in_maze && !side_blanked(sm, true);
        bool right_counts = right_open && sm->right_armed && sm->in_maze && !side_blanked(sm, false);
        if (sm->autonomous && (left_counts || right_counts)) {
            /* On the way back, no stop at the entrance or at a node the
             * route goes straight through with the way ahead clearly open.
             * Lost, the finish line marks the entrance. */
            route_move_t next;
            bool exit_here = sm->returning && (sm->lost_back ? sm->line_seen
                                                             : !sm->route.lost && sm->route.n == 0);
            bool straight_through = sm->returning && !sm->lost_back && route_peek_return(&sm->route, &next)
                                    && next == ROUTE_STRAIGHT && dist_front_cm > SM_APPROACH_CM;
            if (!exit_here && !straight_through) {
                if (sm->left_open_ticks == 0 && sm->right_open_ticks == 0) {
                    sm->opening_lag_speed = speed;   /* the speed the opening was met at */
                    /* Met fast: brake; super demon only down to its
                     * opening speed. */
                    uint8_t node_brake = sm_active_brake_ticks(speed);
                    if (super_back(sm) && node_brake > 0u) {
                        node_brake = (uint8_t)((speed - SM_SUPER_OPENING_SPEED +
                                                SM_ACTIVE_BRAKE_PWM_PER_TICK - 1u) /
                                               SM_ACTIVE_BRAKE_PWM_PER_TICK);
                    }
                    if (node_brake > sm->brake_ticks) {
                        sm->brake_ticks = node_brake;   /* not shortening a wall's braking */
                        sm->wall_brake = false;
                    }
                }
                /* Slow down from the first open reading. */
                speed = opening_speed(sm);
            }
            count_open_sides(sm, left_counts, right_counts);
            if (exit_here && left_open && right_open) {
                /* Both walls end: the entrance. */
                clear_node(sm);
                start_exit(sm);
                hold_heading(sm, gyro_angle, speed);
                break;
            }
            if (exit_here) {
                /* One side open: not the entrance. Straight on. */
                clear_node(sm);
                disarm_openings(sm);
                hold_heading(sm, gyro_angle, speed);
                break;
            }
            if ((sm->node_seen_left || sm->node_seen_right) && straight_through) {
                /* Through the crossing at speed, on the heading. */
                route_pop_return(&sm->route, &next);
                clear_node(sm);
                disarm_openings(sm);
                hold_heading(sm, gyro_angle, speed);
                break;
            }
            if (sm->node_seen_left || sm->node_seen_right) {
                /* A node: on to the middle of the opening. AT_WALL then
                 * decides with what the sides showed on the way, since the
                 * far corner may read closed in the middle. */
                sm->state = STATE_TO_OPENING;
                sm->left_extra_done = false;
                sm->maneuver_ticks = 0;
                uint16_t target = dist_front_cm <= SM_APPROACH_CM ? SM_OPENING_TARGET_WALL_MM
                                                                  : SM_OPENING_TARGET_MM;
                sm->maneuver_limit = sm_opening_drive_ticks(sm->opening_lag_speed, speed, target);
                disarm_openings(sm);
                hold_heading(sm, gyro_angle, speed);
                break;
            }
        } else {
            sm->right_open_ticks = 0;
            sm->left_open_ticks = 0;
            if (!sm->wall_brake) {
                sm->brake_ticks = 0; /* walls again: it was noise */
            }
        }
        if (sm->autonomous && demon_back(sm) &&
            sm->brake_ticks == 0 && dist_front_cm <= wall_brake_cm(sm) &&
            forward_pwm(sm) >= SM_ACTIVE_BRAKE_MIN_SPEED && speed == SM_APPROACH_SPEED) {
            /* Demon at speed near a wall: brake actively. */
            sm->brake_ticks = sm_active_brake_ticks(forward_pwm(sm));
            sm->wall_brake = true;
        }
        if (sm->side_blank_um > 0u) {
            uint32_t step = forward_step_um(sm);
            sm->side_blank_um = step >= sm->side_blank_um ? 0u : sm->side_blank_um - step;
        }
        if (!left_open) {
            sm->left_armed = true;   /* a wall on this side: its openings count from here */
        }
        if (!right_open) {
            sm->right_armed = true;
        }
        if (left_open || right_open) {
            /* An opening being confirmed, or not armed: straight on. */
            hold_heading(sm, gyro_angle, speed);
            break;
        }
        if (sm->heading_hold) {
            /* Walls again: no D kick from errors before the opening. */
            pid_reset(&sm->pid);
            sm->heading_hold = false;
        }
        follow_heading(sm, gyro_angle);
        uint16_t kp_set = sm->pid.kp;
        sm->pid.kp = sm_speed_kp(kp_set, speed);
        int16_t u = pid_step(&sm->pid, sm_corridor_error(dist_left_cm, dist_right_cm, SM_CENTRE_LEFT_CM));
        sm->pid.kp = kp_set;
        u = (int16_t)(u + heading_damping(sm, gyro_angle));
        if (u > PID_OUTPUT_LIMIT) {
            u = PID_OUTPUT_LIMIT;
        } else if (u < -PID_OUTPUT_LIMIT) {
            u = -PID_OUTPUT_LIMIT;
        }
        sm->motors = drive_pid_forward(pid_steer(u), speed);
        break;
    }

    case STATE_TO_OPENING: {
        if (sm->lost_back && over_finish_line(sm)) {
            break;                   /* lost: the line may come before the node */
        }
        count_open_sides(sm, side_open(dist_left_cm) && !side_blanked(sm, true),
                         side_open(dist_right_cm) && !side_blanked(sm, false));
        bool left_turn = will_turn_left(sm, dist_left_cm, dist_right_cm, dist_front_cm);
        uint8_t stop_cm = sm->returning ? SM_RETURN_FRONT_STOP_CM
                        : left_turn     ? SM_LEFT_TURN_FRONT_STOP_CM
                                        : SM_FRONT_STOP_CM;
        if (stop_for_goal_or_wall_at(sm, dist_front_cm, gyro_angle, stop_cm)) {
            break;
        }
        if (++sm->maneuver_ticks >= sm->maneuver_limit) {
            if (left_turn && !sm->left_extra_done) {
                /* A left turn: SM_LEFT_TURN_LATER_MM further first. */
                sm->left_extra_done = true;
                uint16_t v = drive_speed_mm_s(opening_speed(sm));
                sm->maneuver_limit = (uint16_t)(sm->maneuver_limit +
                    (v ? ((uint32_t)SM_LEFT_TURN_LATER_MM * 1000u / v + 24u) / 25u : 0u));
            } else {
                enter_at_wall(sm);   /* in the middle of the opening: stop, choose */
                break;
            }
        }
        hold_heading(sm, gyro_angle, opening_speed(sm));
        break;
    }

    case STATE_AT_WALL:
        sm->motors = drive_stop();
        if (++sm->maneuver_ticks < (super_back(sm) ? SM_SUPER_SETTLE_TICKS : SM_SETTLE_TICKS)) {
            break;                   /* let it come to rest, fresh distances */
        }
        node_decide(sm, dist_left_cm, dist_right_cm, dist_front_cm, gyro_angle);
        break;

    case STATE_BACK_OFF_GOAL:
        if (sm->maneuver_ticks < sm->maneuver_limit) {
            sm->maneuver_ticks++;
            sm->motors = drive_manual(MOTION_BACK, goal_backup_speed(sm));
        } else if (sm->maneuver_ticks < sm->maneuver_limit +
                   (super_back(sm) ? SM_SUPER_GOAL_SETTLE_TICKS : SM_SETTLE_TICKS)) {
            sm->maneuver_ticks++;
            sm->motors = drive_stop();   /* let the object settle before turning */
        } else {
            sm->motors = drive_stop();
            state_machine_set_state(sm, STATE_ROTATE_180, gyro_angle);
            align_turn_to_corridor(sm, gyro_angle);
        }
        break;

    case STATE_BACK_TO_NODE: {
        /* Backing out of the goal's dead end (SM_REVERSE_*). */
        bool l_open = side_open(dist_left_cm);
        bool r_open = side_open(dist_right_cm);
        if (!l_open) {
            sm->left_armed = true;
        }
        if (!r_open) {
            sm->right_armed = true;
        }
        count_open_sides(sm, l_open && sm->left_armed, r_open && sm->right_armed);
        if (!sm->back_node_found) {
            if (sm->node_seen_left || sm->node_seen_right) {
                sm->back_node_found = true;  /* on to the node's middle */
                sm->maneuver_ticks = 0;
                sm->maneuver_limit = sm_opening_drive_ticks(reverse_speed(sm), reverse_speed(sm),
                                                            SM_REVERSE_TARGET_MM);
            } else {
                uint16_t v = drive_speed_mm_s(reverse_speed(sm));
                uint32_t max_ticks = v ? (uint32_t)SM_REVERSE_MAX_MM * 1000u / v / 25u : 0u;
                if (++sm->back_ticks > max_ticks) {
                    stop_lost(sm);           /* no node where one must be */
                    break;
                }
            }
        }
        if (sm->back_node_found && ++sm->maneuver_ticks > sm->maneuver_limit) {
            sm->reversed = true;             /* facing the goal: node_decide turns the other way */
            enter_at_wall(sm);
            break;
        }
        /* On the corridor heading (towards the goal), backwards. */
        int16_t err = (int16_t)(sm->heading_ref - gyro_angle);
        sm->motors = drive_pid_backward(pid_steer((int16_t)(err / SM_HEADING_DDEG_PER_STEP)),
                                        reverse_speed(sm));
        break;
    }

    case STATE_TO_EXIT:
        if (over_finish_line(sm)) {
            break;
        }
        /* A wall ahead, or no line within SM_EXIT_MAX_MM: stopped early. */
        if (dist_front_cm <= SM_FRONT_STOP_CM ||
            (++sm->maneuver_ticks >= sm->maneuver_limit && !sm->line_seen)) {
            finish_maneuver(sm);
            sm->autonomous = false;
            break;
        }
        hold_heading(sm, gyro_angle, approach_speed(sm, dist_front_cm));
        break;

    case STATE_TURN_LEFT_90:
        turn(sm, true, 900, gyro_angle);
        break;

    case STATE_TURN_RIGHT_90:
        turn(sm, false, 900, gyro_angle);
        break;

    case STATE_ROTATE_180:
        turn(sm, SM_ROTATE_180_LEFT, 1800, gyro_angle);
        break;

    case STATE_GRIP_OBJECT:
        if (sm->grip_creep > 0u) {
            /* On to the table first (SM_GOAL_CREEP_MM). */
            sm->grip_creep--;
            sm->motors = drive_pid_forward(pid_steer(0), SM_TAPE_SPEED);
            break;
        }
        sm->motors = drive_stop();
        ++sm->maneuver_ticks;
        if (sm->maneuver_ticks == SM_GRIP_WAIT_TICKS) {
            /* At rest on the T: lift slowly. */
            gripper_ramp_to(&sm->gripper, GRIPPER_CLOSED, SM_GRIP_LIFT_TICKS);
        }
        if ((sm->maneuver_ticks > SM_GRIP_WAIT_TICKS && gripper_is_ready(&sm->gripper))
            || sm->maneuver_ticks >= sm->maneuver_limit) {
            if (sm->autonomous) {
                /* Lifted: the way back begins. */
                sm->carrying = true;
                sm->returning = true;
                /* Backing out meets the node from the other side: no blank. */
                sm->side_blank_um = 0;
                sm->lost_back = false;
                sm->return_travel = 0;
                sm->line_seen = false;
                sm->maneuver_ticks = 0;
                sm->motors = drive_stop();
                if ((SM_BACK_OUT_ALL || sm->profile == RUN_PROFILE_DEMON) &&
                    sm->route.n > 0 && !sm->route.lost) {
                    /* Back out to the first node (SM_REVERSE_*). */
                    sm->state = STATE_BACK_TO_NODE;
                    clear_node(sm);
                    disarm_openings(sm);
                    sm->back_node_found = false;
                    sm->back_ticks = 0;
                    sm->reversed = false;
                } else {
                    sm->state = STATE_BACK_OFF_GOAL;
                    uint16_t v = drive_speed_mm_s(goal_backup_speed(sm));
                    sm->maneuver_limit = v ? (uint16_t)(((uint32_t)SM_GOAL_BACKUP_MM * 1000u / v + 12u) / 25u)
                                           : 0u;
                }
            } else {
                finish_maneuver(sm);
            }
        }
        break;

    default:  /* STATE_STOPPED, STATE_EMERGENCY_STOP */
        sm->motors = drive_stop();
        break;
    }
    /* Active braking (SM_ACTIVE_BRAKE_*), only while driving forward or, for
     * super demon, stopped at the node. */
    if (sm->brake_ticks > 0) {
        if (sm->state == STATE_CORRIDOR_PID || sm->state == STATE_TO_OPENING ||
            (sm->state == STATE_AT_WALL && super_back(sm))) {
            sm->motors = drive_manual(MOTION_BACK, SM_ACTIVE_BRAKE_PWM);
            sm->brake_ticks--;
        } else {
            sm->brake_ticks = 0;
        }
        if (sm->brake_ticks == 0) {
            sm->wall_brake = false;
        }
    }
    /* Hard braking after the finish line; any stop or command ends it. */
    if (sm->finish_brake_ticks > 0) {
        if (sm->state == STATE_STOPPED && sm->run_done) {
            sm->motors = drive_manual(MOTION_BACK, SM_FINISH_BRAKE_PWM);
            sm->finish_brake_ticks--;
        } else {
            sm->finish_brake_ticks = 0;
        }
    }
    sm->goal_pulse = false;          /* this step has seen it */
    count_start_travel(sm);
    if (sm->autonomous && sm->returning) {
        uint32_t um = forward_step_um(sm);
        if (sm->return_travel < (uint32_t)SM_LINE_ARM_MM * 1000u) {
            sm->return_travel += um;
        }
        if (sm->line_seen) {
            sm->line_travel += um;
        }
    }
}
