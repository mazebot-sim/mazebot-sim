/*
 * Motion state machine: manual driving, the autonomous run, and the latched
 * emergency stop. state_machine_step() runs every 25 ms and leaves the result
 * in sm->motors.
 *
 * The autonomous run (MOTION_CORRIDOR from the Pi on Start):
 *
 *   search   right-hand rule; each node's move goes on the route (route.h)
 *   goal     follow the T's stem, drive SM_GOAL_CREEP_MM past the cross bar,
 *            lift slowly (KR-PRE-005)
 *   return   back out to the first node, then the route reversed and
 *            mirrored, at the profile's speed
 *   exit     with the route used up, on until the whole robot is past the
 *            finish line, then brake hard; done with the fork up
 *
 * States of a corridor:
 *
 *   CORRIDOR_PID  forward, centred by the PID; with a side open it holds the
 *       |         gyro heading instead
 *       | a side open SM_OPENING_CONFIRM_TICKS in a row (armed by a wall on
 *       | that side since the last turn or node)
 *   TO_OPENING    on to the middle of the opening (sm_opening_drive_ticks())
 *       | (from either) wall at the stop distance ahead
 *   AT_WALL       still, then the node's move: searching right, straight,
 *       |         left or round; returning the route's next move
 *   TURN_*_90, ROTATE_180   on the gyro, then CORRIDOR_PID
 *
 * Any stop, a manual command, SM_SENSOR_TIMEOUT_TICKS without telemetry or a
 * turn past its tick limit ends the run. While carrying the object, the fork
 * position in a stop or corridor command is ignored, so a stop never drops
 * it (track rules 5.5).
 *
 * The goal T: its stem points at the robot coming in. From the first tape
 * offset past SM_START_LINE_MM, the robot steers on the tape alone at
 * SM_TAPE_SPEED; walls, openings and the wall stop do not count there.
 *
 * Heading hold: with a side open, the side distances say nothing about the
 * corridor's centre, so the robot steers to heading_ref instead. heading_ref
 * slowly follows the gyro between two walls and moves by exactly 90 or 180
 * degrees in a turn. Autonomous turns count from it, so they end straight.
 *
 * Gyro angles are tenths of a degree, counter-clockwise positive. Distances
 * are cm, PROTO_DIST_NONE when nothing is in range.
 */
#ifndef STATE_MACHINE_H
#define STATE_MACHINE_H

#include <stdbool.h>
#include <stdint.h>

#include "drive.h"
#include "gripper.h"
#include "pid.h"
#include "protocol.h"
#include "route.h"

typedef enum {
    STATE_STOPPED = 0,
    STATE_MANUAL,          /* following MSG_DRIVE_CMD */
    STATE_CORRIDOR_PID,    /* forward, centred by the PID */
    STATE_TURN_LEFT_90,
    STATE_TURN_RIGHT_90,
    STATE_ROTATE_180,
    STATE_GRIP_OBJECT,     /* on to the table, still, lifting */
    STATE_AT_WALL,         /* still at a node, about to choose */
    STATE_TO_OPENING,      /* on to the middle of an opening */
    STATE_TO_EXIT,         /* route used up: on over the finish line */
    STATE_BACK_OFF_GOAL,   /* lifted: backing clear of the table, then round */
    STATE_BACK_TO_NODE,    /* lifted: backing out to the first node */
    STATE_EMERGENCY_STOP   /* latched, motors off (safety invariant 2) */
} motion_state_t;

/* Driving PWM until MSG_SPEED_CMD sets it: ~0.3 m/s (KR-PRE-001: 0.2). */
#ifndef SM_DEFAULT_SPEED
#define SM_DEFAULT_SPEED        90u   /* driving, manual and corridor */
#endif
#ifndef SM_TURN_SPEED
#define SM_TURN_SPEED          100u   /* rotating on the spot, at least */
#endif
/* 1: autonomous turns rotate at the driving speed, within SM_TURN_SPEED ..
 * SM_TURN_MAX_SPEED. 0: always SM_TURN_SPEED. */
#ifndef SM_TURN_FOLLOWS_SPEED
#define SM_TURN_FOLLOWS_SPEED    1
#endif
#ifndef SM_TURN_MAX_SPEED
#define SM_TURN_MAX_SPEED      145u   /* 255 turned too far */
#endif
/* Fast turns end early by the angle turned in SM_TURN_LAG_TICKS at the rate
 * of the last SM_TURN_RATE_WINDOW ticks: the heading arrives ~0.1 s late and
 * the robot turns on after the motors stop. */
#ifndef SM_TURN_LAG_TICKS
#define SM_TURN_LAG_TICKS        4    /* 100 ms */
#endif
/* Autonomous turns count from heading_ref when the robot points within this
 * of it, so a robot stopped askew ends the turn straight. */
#ifndef SM_TURN_ALIGN_MAX_DDEG
#define SM_TURN_ALIGN_MAX_DDEG 300    /* 30 degrees */
#endif
/* Direction of the 180 at a dead end: 1 left, 0 right. The robot slides
 * ~5 cm right in any half turn; rotating left, the rear hit the right wall. */
#ifndef SM_ROTATE_180_LEFT
#define SM_ROTATE_180_LEFT       0
#endif
#ifndef SM_ROTATE_180_SIGN
#define SM_ROTATE_180_SIGN       (SM_ROTATE_180_LEFT ? 1 : -1)  /* gyro change */
#endif
#ifndef SM_TURN_RATE_WINDOW
#define SM_TURN_RATE_WINDOW      4u   /* 100 ms */
#endif

/* Rotation PWM of an autonomous turn at this driving speed. */
uint8_t sm_turn_pwm(uint8_t speed);
/* Safety limits: the gyro ends every normal turn. A turn reaching its limit
 * has gone wrong (gyro silent, robot stuck), and the run ends. */
#ifndef SM_TURN_90_MAX_TICKS
#define SM_TURN_90_MAX_TICKS    200u  /* 5 s */
#endif
#ifndef SM_ROTATE_180_MAX_TICKS
#define SM_ROTATE_180_MAX_TICKS 400u  /* 10 s */
#endif
#ifndef SM_SETTLE_TICKS
#define SM_SETTLE_TICKS         10u   /* 0.25 s still at a wall before choosing */
#endif
/* A side farther than this is open. The two sides add up to ~22 cm in a
 * corridor; an opening reads 30 cm or nothing. 20 gave false nodes. */
#ifndef SM_SIDE_OPEN_CM
#define SM_SIDE_OPEN_CM         25u
#endif
/* At the goal: on SM_GOAL_CREEP_MM past the cross bar (where the table
 * stands), still SM_GRIP_WAIT_TICKS, then a slow lift over
 * SM_GRIP_LIFT_TICKS (full servo speed tipped the table). ~3 s in all,
 * inside KR-PRE-005's 5 s. */
#ifndef SM_GOAL_CREEP_MM
#define SM_GOAL_CREEP_MM        50u
#endif
#ifndef SM_GRIP_WAIT_TICKS
#define SM_GRIP_WAIT_TICKS      40u   /* 1 s still before lifting */
#endif
#ifndef SM_GRIP_LIFT_TICKS
#define SM_GRIP_LIFT_TICKS      80u   /* 2 s for the full lift */
#endif
#ifndef SM_GRIP_MAX_TICKS
#define SM_GRIP_MAX_TICKS      (SM_GRIP_WAIT_TICKS + SM_GRIP_LIFT_TICKS + GRIPPER_RAMP_SETTLE_TICKS + 10u)
#endif
#ifndef SM_FRONT_STOP_CM
#define SM_FRONT_STOP_CM        16u   /* corridor driving stops this close to a wall */
#endif
/* With a wall this close ahead, autonomous driving slows to at most
 * SM_APPROACH_SPEED: at 255 the sensor lag alone is ~13 cm. */
#ifndef SM_APPROACH_CM
#define SM_APPROACH_CM          60u
#endif
#ifndef SM_APPROACH_SPEED
#define SM_APPROACH_SPEED       90u
#endif
/* Demon's way back: full speed until a wall is this close ahead, then
 * active braking (SM_ACTIVE_BRAKE_*) and SM_APPROACH_SPEED to the stop.
 * Super demon brakes at SM_SUPER_WALL_BRAKE_CM. */
#ifndef SM_DEMON_WALL_BRAKE_CM
#define SM_DEMON_WALL_BRAKE_CM  45u
#endif
/* After the lift (BACK_TO_NODE): back out on the gyro heading until a side
 * opens, on SM_REVERSE_TARGET_MM to the node's middle, then turn straight
 * into the way back (the route's right is the robot's left there). No node
 * within SM_REVERSE_MAX_MM: stop. With the route empty, BACK_OFF_GOAL. */
#ifndef SM_REVERSE_SPEED
#define SM_REVERSE_SPEED       110u
#endif
#ifndef SM_DEMON_REVERSE_SPEED
#define SM_DEMON_REVERSE_SPEED 150u   /* demon and super demon */
#endif
#ifndef SM_REVERSE_TARGET_MM
#define SM_REVERSE_TARGET_MM   180u
#endif
#ifndef SM_REVERSE_MAX_MM
#define SM_REVERSE_MAX_MM     2000u
#endif
/* 1: every profile backs out to the first node. 0: only demon; the others
 * back off SM_GOAL_BACKUP_MM and turn round at the goal (the laptop tests). */
#ifndef SM_BACK_OUT_ALL
#ifndef SM_BACK_OUT_ALL
#define SM_BACK_OUT_ALL          1
#endif
#endif
#ifndef SM_SUPER_WALL_BRAKE_CM
#define SM_SUPER_WALL_BRAKE_CM  30u
#endif
/* Super demon's way back, compared with demon: shorter stops at nodes and
 * after backing off the goal, faster turns and openings, active braking
 * through the stop at a node, and later wall braking. */
#ifndef SM_SUPER_SETTLE_TICKS
#define SM_SUPER_SETTLE_TICKS        2u   /* 50 ms */
#endif
#ifndef SM_SUPER_GOAL_BACKUP_SPEED
#define SM_SUPER_GOAL_BACKUP_SPEED 130u
#endif
#ifndef SM_SUPER_GOAL_SETTLE_TICKS
#define SM_SUPER_GOAL_SETTLE_TICKS   4u   /* 0.1 s */
#endif
#ifndef SM_SUPER_TURN_MAX_SPEED
#define SM_SUPER_TURN_MAX_SPEED    190u
#endif
#ifndef SM_SUPER_OPENING_SPEED
#define SM_SUPER_OPENING_SPEED     120u
#endif
#ifndef SM_SENSOR_TIMEOUT_TICKS
#define SM_SENSOR_TIMEOUT_TICKS  8u   /* 200 ms without telemetry: stop */
#endif
/* The goal T's stem. */
#ifndef SM_TAPE_SPEED
#define SM_TAPE_SPEED           35u   /* PWM, ~96 mm/s */
#endif
#ifndef SM_TAPE_LOST_TICKS
#define SM_TAPE_LOST_TICKS      20u   /* 0.5 s without offset: back to the walls */
#endif
#ifndef SM_TAPE_MAX_MM
#define SM_TAPE_MAX_MM         500u   /* no cross bar this far on the stem: stop */
#endif
#ifndef SM_TAPE_ERR_DIV
#define SM_TAPE_ERR_DIV          5    /* offset 10 (one detector) -> PID error 2 */
#endif
#ifndef SM_TAPE_SIGN
#define SM_TAPE_SIGN             1    /* 1: positive offset is tape right of centre */
#endif
/* Driven after Start before tape counts: the start line reads as a cross
 * line. Start with the front at most ~15 cm behind the line. */
#ifndef SM_START_LINE_MM
#define SM_START_LINE_MM       300u
#endif
/* Corridor driving keeps the robot this many cm left of the middle, as
 * margin for the slide right in a 180. 0: the middle. */
#ifndef SM_CENTRE_LEFT_CM
#ifndef SM_CENTRE_LEFT_CM
#define SM_CENTRE_LEFT_CM        2
#endif
#endif

/* pid_error() plus 2 * left_cm with both walls seen: the robot settles
 * left_cm left of the middle. */
int16_t sm_corridor_error(uint8_t dist_left_cm, uint8_t dist_right_cm, int8_t left_cm);
/* Heading hold: u = heading error (ddeg) / this, 1 PWM step per degree. */
#ifndef SM_HEADING_DDEG_PER_STEP
#define SM_HEADING_DDEG_PER_STEP 10
#endif
/* Between two walls, steering against pointing askew of heading_ref is
 * added to the PID's: 1 PWM step per this many ddeg. It brakes the swing
 * towards the middle before an overshoot. 0: off. */
#ifndef SM_HEADING_DAMP_DDEG_PER_STEP
#define SM_HEADING_DAMP_DDEG_PER_STEP 3
#endif
/* Between two walls heading_ref moves 1/this of the way to the gyro each
 * tick: 6.4 s, slow enough to ignore a short askew stretch, fast enough
 * for the gyro's drift. */
#ifndef SM_HEADING_FOLLOW_DIV
#define SM_HEADING_FOLLOW_DIV    256
#endif
/* A side must read open this many ticks in a row to be an opening. */
#ifndef SM_OPENING_CONFIRM_TICKS
#define SM_OPENING_CONFIRM_TICKS  3u
#endif
/* After a 90 degree turn the side turned towards counts as a wall for
 * this far: corridors never share a wall on this track, so it cannot open
 * in the next cell. */
#ifndef SM_TURN_SIDE_BLANK_MM
#define SM_TURN_SIDE_BLANK_MM   500u
#endif
/* After Start, no opening counts until both walls have been seen at once
 * (in_maze): the entrance corridor leads straight in. */
/* Stopping in the middle of an opening. The side sensors sit at the robot's
 * middle, so a side reads open with the middle at the near corner. From the
 * first open reading the robot slows to SM_OPENING_SPEED; the drive left is
 * the target less what it covers anyway (sm_opening_drive_ticks()):
 *   SM_OPENING_LAG_MS at the meeting speed (sensor lag),
 *   SM_OPENING_ROLLOUT_MS after the motors stop,
 *   (meeting - drive speed) * SM_OPENING_BRAKE_MS while slowing down
 *     (SM_OPENING_ACTIVE_BRAKE_MS with active braking).
 * Target from the near corner: open ahead SM_OPENING_TARGET_MM, a wall
 * ahead SM_OPENING_TARGET_WALL_MM (the wall stop usually ends that first). */
#ifndef SM_OPENING_TARGET_MM
#define SM_OPENING_TARGET_MM      170u
#endif
#ifndef SM_OPENING_TARGET_WALL_MM
#define SM_OPENING_TARGET_WALL_MM 200u
#endif
#ifndef SM_OPENING_LAG_MS
#define SM_OPENING_LAG_MS       150u
#endif
#ifndef SM_OPENING_ROLLOUT_MS
#define SM_OPENING_ROLLOUT_MS    70u  /* ~20 mm at PWM 90 */
#endif
#ifndef SM_OPENING_BRAKE_MS
#define SM_OPENING_BRAKE_MS     160u  /* measured from 255, 2026-11-18 */
#endif
/* Active braking at a node met at SM_ACTIVE_BRAKE_MIN_SPEED or more: from
 * the first open reading, backwards at SM_ACTIVE_BRAKE_PWM for one tick per
 * SM_ACTIVE_BRAKE_PWM_PER_TICK above SM_OPENING_SPEED (255: 5 ticks). Not at
 * nodes driven straight through or the entrance. */
#ifndef SM_ACTIVE_BRAKE_MIN_SPEED
#define SM_ACTIVE_BRAKE_MIN_SPEED     130u
#endif
#ifndef SM_ACTIVE_BRAKE_PWM
#define SM_ACTIVE_BRAKE_PWM           150u
#endif
#ifndef SM_ACTIVE_BRAKE_PWM_PER_TICK
#define SM_ACTIVE_BRAKE_PWM_PER_TICK   40u
#endif
#ifndef SM_OPENING_ACTIVE_BRAKE_MS
#define SM_OPENING_ACTIVE_BRAKE_MS     50u
#endif
/* Brake ticks for a node met at this PWM (0 below SM_ACTIVE_BRAKE_MIN_SPEED). */
uint8_t sm_active_brake_ticks(uint8_t meet_speed);
#ifndef SM_OPENING_SPEED
#define SM_OPENING_SPEED         90u  /* PWM into an opening, at most */
#endif
#ifndef SM_OPENING_MAX_TICKS
#define SM_OPENING_MAX_TICKS     80u  /* 2 s: cap if the speed estimate is 0 */
#endif
/* At a node, straight on is open when the front reads more than this. */
#ifndef SM_NODE_FRONT_OPEN_CM
#define SM_NODE_FRONT_OPEN_CM    30u
#endif
/* Left turns go a little later: SM_LEFT_TURN_LATER_MM further into an
 * opening, or a stop at SM_LEFT_TURN_FRONT_STOP_CM with a wall ahead. */
#ifndef SM_LEFT_TURN_LATER_MM
#define SM_LEFT_TURN_LATER_MM       30u
#endif
#ifndef SM_LEFT_TURN_FRONT_STOP_CM
#define SM_LEFT_TURN_FRONT_STOP_CM  16u
#endif
#ifndef SM_RETURN_FRONT_STOP_CM
#define SM_RETURN_FRONT_STOP_CM     18u   /* way back: stop for a turn at a wall */
#endif
/* No finish line this far after the entrance's walls end: stop, the run
 * counts as stopped early. */
#ifndef SM_EXIT_MAX_MM
#define SM_EXIT_MAX_MM         1000u
#endif
/* The finish line (a cross line on the way back with the route used up)
 * ends the run SM_LINE_TO_REAR_MM later, when the whole robot is past it
 * (track rules 4.4). It counts only after SM_LINE_ARM_MM of the way back. A
 * single goal reading is kept for the next step (goal_pulse). The last
 * stretch is driven at the profile's speed without slowing down. */
#ifndef SM_LINE_TO_REAR_MM
#define SM_LINE_TO_REAR_MM      200u
#endif
#ifndef SM_LINE_ARM_MM
#define SM_LINE_ARM_MM          400u
#endif
/* Lost on the way back (the route's move is not open, a wall where the
 * entrance should be, or an overflowed route). 1: follow the right-hand rule
 * at the search speed until the finish line; without loops it reaches the
 * entrance. 0: stand still with the fork up. */
#ifndef SM_LOST_BACK
#define SM_LOST_BACK             1
#endif
/* After the line: backwards at SM_FINISH_BRAKE_PWM, one tick per
 * SM_FINISH_BRAKE_PWM_PER_TICK of the speed (255: 4 ticks). */
#ifndef SM_FINISH_BRAKE_PWM
#define SM_FINISH_BRAKE_PWM          255u
#endif
#ifndef SM_FINISH_BRAKE_PWM_PER_TICK
#define SM_FINISH_BRAKE_PWM_PER_TICK  64u
#endif
uint8_t sm_finish_brake_ticks(uint8_t speed);
/* BACK_OFF_GOAL: back this far, still, then round (turning where it lifted
 * hit the table). */
#ifndef SM_GOAL_BACKUP_MM
#define SM_GOAL_BACKUP_MM       130u
#endif
/* Driving PWM on the way back (the timed part): demon and super demon
 * SM_RETURN_SPEED, safe SM_SAFE_RETURN_SPEED. 0: the GUI's speed. */
#ifndef SM_RETURN_SPEED
#define SM_RETURN_SPEED         255u
#endif
#ifndef SM_SAFE_RETURN_SPEED
#define SM_SAFE_RETURN_SPEED    170u
#endif
#ifndef SM_GOAL_BACKUP_SPEED
#define SM_GOAL_BACKUP_SPEED     90u
#endif

/* Ticks to drive into an opening after it is confirmed: met at lag_speed,
 * driven at drive_speed, stopping target_mm past the near corner. Rounded
 * up, at most SM_OPENING_MAX_TICKS. */
uint16_t sm_opening_drive_ticks(uint8_t lag_speed, uint8_t drive_speed, uint16_t target_mm);
/* The corridor PID's Kp at this driving speed: Kp * speed / SM_KP_REF_SPEED
 * above SM_KP_REF_SPEED, so the robot corrects over about the same distance
 * at any speed (0: off). */
uint16_t sm_speed_kp(uint16_t kp, uint8_t speed);
#ifndef SM_KP_REF_SPEED
#define SM_KP_REF_SPEED  130u
#endif
/* Start-up gains, Q8.8: Kp 2, Ki 0, Kd 0.8 (the GUI's "Standard"). */
#ifndef SM_DEFAULT_KP
#define SM_DEFAULT_KP  512u
#endif
#ifndef SM_DEFAULT_KI
#define SM_DEFAULT_KI    0u
#endif
#ifndef SM_DEFAULT_KD
#define SM_DEFAULT_KD  205u
#endif

typedef struct {
    motion_state_t state;
    bool           estop_by_button;  /* only a reset releases a button stop */
    pid_ctrl_t     pid;
    gripper_t      gripper;
    motor_output_t motors;           /* output of the latest step */
    uint8_t        manual_motion;    /* MOTION_* from the latest drive command */
    uint16_t       maneuver_ticks;
    uint8_t        grip_creep;       /* GRIP_OBJECT: ticks left of SM_GOAL_CREEP_MM */
    uint16_t       maneuver_limit;
    int16_t        start_angle;      /* gyro angle when the manoeuvre began */
    bool           maneuver_done;    /* a turn or grip finished (not on a tick limit) */
    uint8_t        sensor_age;       /* ticks since the last telemetry, saturating */
    uint8_t        speed;            /* driving PWM, MSG_SPEED_CMD */
    bool           autonomous;       /* an autonomous run is under way */
    bool           goal_seen;        /* latest telemetry had PROTO_TAPE_GOAL */
    int8_t         tape_offset;      /* latest telemetry's tape offset */
    bool           tape_follow;      /* steering on the goal T's stem */
    uint8_t        tape_ticks;       /* ticks on the stem without an offset */
    uint32_t       tape_travel;      /* driven on the stem, um */
    uint32_t       start_travel;     /* driven since Start, um, up to SM_START_LINE_MM */
    int16_t        heading_ref;      /* corridor heading, tenths of a degree */
    int16_t        heading_acc;      /* follow remainder, below SM_HEADING_FOLLOW_DIV */
    bool           heading_valid;    /* heading_ref set since Start */
    bool           heading_hold;     /* the latest corridor step held the heading */
    bool           left_armed;       /* a wall on the left since Start, the last turn or node */
    bool           right_armed;      /* ... on the right: an opening on that side counts */
    uint32_t       side_blank_um;    /* left of SM_TURN_SIDE_BLANK_MM, um */
    bool           side_blank_left;  /* ... the side it blanks: left (else right) */
    bool           in_maze;          /* both walls seen at once since Start */
    uint8_t        right_open_ticks; /* consecutive ticks with the right side open */
    int16_t        turn_history[SM_TURN_RATE_WINDOW]; /* angle turned, last ticks */
    uint8_t        opening_lag_speed; /* PWM when a side first read open */
    uint8_t        brake_ticks;      /* active braking ticks left (SM_ACTIVE_BRAKE_*) */
    uint8_t        left_open_ticks;  /* consecutive ticks with the left side open */
    bool           node_seen_left;   /* the node being approached opened on the left */
    bool           node_seen_right;  /* ... on the right */
    route_t        route;            /* moves from the entrance (route.h) */
    bool           returning;        /* object lifted: driving the route back */
    bool           carrying;         /* fork up with the object: keep it up */
    uint8_t        profile;          /* RUN_PROFILE_* */
    bool           run_started;      /* Start given since reset or the last manual drive */
    bool           run_done;         /* that run got past the finish line */
    uint32_t       return_travel;    /* driven on the way back, um, up to SM_LINE_ARM_MM */
    bool           line_seen;        /* the finish line has been under the tape sensor */
    uint32_t       line_travel;      /* driven since, um */
    uint16_t       line_stop_mm;     /* the run ends this far past the line: SM_LINE_TO_REAR_MM */
    uint8_t        finish_brake_ticks; /* hard braking ticks left after the line */
    bool           wall_brake;       /* brake_ticks are for a wall ahead, not a node */
    bool           reversed;         /* backed out: at the node facing the goal */
    bool           lost_back;        /* way back lost at a node: right-hand rule to the line */
    bool           back_node_found;  /* backing out: the node's opening is confirmed */
    uint16_t       back_ticks;       /* backing out: ticks since the lift, for SM_REVERSE_MAX_MM */
    bool           left_extra_done;  /* TO_OPENING: SM_LEFT_TURN_LATER_MM already added */
    bool           goal_pulse;       /* a goal reading since the last step (telemetry
                                      * is 50 Hz, the step 40 Hz) */
} state_machine_t;

/* Stopped, gripper open, motors off (KR-SAK-003). */
void state_machine_init(state_machine_t *sm);

/* MSG_EMERGENCY_STOP: latches until the next valid drive command. */
void state_machine_emergency_stop(state_machine_t *sm);

/* The stop button: latches until the board is reset. */
void state_machine_button_stop(state_machine_t *sm);

/* MSG_DRIVE_CMD, range-checked. MOTION_CORRIDOR starts or continues the
 * autonomous run, every other code is manual driving. Releases a
 * MSG_EMERGENCY_STOP latch, not a button latch. */
void state_machine_apply_drive_cmd(state_machine_t *sm, const proto_drive_cmd_t *cmd);

/* Fresh telemetry arrived. */
void state_machine_sensors_updated(state_machine_t *sm);

/* The tape offset of that telemetry; PROTO_TAPE_GOAL is the goal marking. */
void state_machine_tape_updated(state_machine_t *sm, int8_t tape_offset);

/* MSG_SPEED_CMD: driving PWM for manual and corridor driving, from the next
 * step. Does not start or stop anything. */
void state_machine_apply_speed(state_machine_t *sm, uint8_t speed);

/* MSG_RUN_PROFILE, range-checked, from the next step. */
void state_machine_apply_run_profile(state_machine_t *sm, uint8_t profile);
/* The profile lamp at 40 Hz step `tick`: off safe, lit demon, blinking
 * super demon (2 Hz). */
#ifndef SM_LAMP_BLINK_TICKS
#define SM_LAMP_BLINK_TICKS 10u
#endif
bool state_machine_profile_lamp(const state_machine_t *sm, uint16_t tick);

/* What the robot is doing, for MSG_STATUS (RUN_PHASE_*, KR-OPR-001). */
uint8_t state_machine_phase(const state_machine_t *sm);

/* True while the fork holds the object up after the lift, and once the run
 * is done (STATUS_FLAG_LIFTED: the competition's timing). */
bool state_machine_lifted(const state_machine_t *sm);

/* MSG_PID_PARAMS: takes effect on the next step (KR-KOM-004). */
void state_machine_apply_pid_params(state_machine_t *sm, const proto_pid_params_t *params);

/* Enters an autonomous state. Ignored while an emergency stop is latched. */
void state_machine_set_state(state_machine_t *sm, motion_state_t state, int16_t gyro_angle);

/* One 25 ms tick. */
void state_machine_step(state_machine_t *sm, uint8_t dist_left_cm, uint8_t dist_right_cm,
                        uint8_t dist_front_cm, int16_t gyro_angle);

#endif
