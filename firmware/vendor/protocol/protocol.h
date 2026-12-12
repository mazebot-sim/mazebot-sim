/*
 * Shared frame protocol for Sensormodul, Styrmodul and Kommunikationsmodul.
 *
 * Plain C99 without hardware or OS dependencies, so it builds for the
 * ATmega1284P, the Pi and a laptop. No malloc or floating point, and every
 * function runs in bounded time.
 *
 * Frame (design spec §3.3, Bilaga B):
 *
 *   START_BYTE | MSG_ID | LENGTH | PAYLOAD (LENGTH bytes) | CHECKSUM
 *
 *   CHECKSUM = MSG_ID ^ LENGTH ^ payload[0] ^ ... ^ payload[LENGTH-1]
 *
 * The checksum also covers the header, unlike Bilaga B, so empty
 * messages are protected and a bit error in MSG_ID or LENGTH is caught.
 *
 * Multi-byte fields are little-endian.
 */
#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>

/* Raised with every change to a frame or message.
 *   2  fork position 0..100 (2026-11-09)
 *   3  MSG_MODE_CMD (2026-11-12)
 *   4  MOTION_CORRIDOR, code 7 (2026-11-12)
 *   5  MSG_SPEED_CMD (2026-11-12)
 *   6  tape offset +127 means goal marking detected (2026-11-12)
 *   7  MSG_TELEMETRY [8] flags: robot buttons and mode (2026-11-16)
 *   8  MSG_RUN_PROFILE, MSG_STATUS, run phase and profile in the
 *      telemetry flags to the GUI (2026-11-23)
 *   9  MSG_STATUS with motor output, travel, route depth and the lifted
 *      flag, forwarded to the GUI; MSG_TAPE_RAW (2026-11-25)
 *  10  MSG_TELEMETRY [6] rear distance, [7] reserved, instead of the unused
 *      motor output; MSG_RUN_PROFILE 2, super demon (2026-11-26/27) */
#define PROTO_VERSION      10

#define PROTO_START_BYTE   0xAA
#define PROTO_HEADER_SIZE  3u   /* START_BYTE, MSG_ID, LENGTH */
#define PROTO_MAX_PAYLOAD  11u  /* largest payload: MSG_TAPE_RAW */
#define PROTO_MAX_FRAME    (PROTO_HEADER_SIZE + PROTO_MAX_PAYLOAD + 1u)

/* Message IDs */
#define MSG_TELEMETRY       0x01  /* Sensormodul -> Pi -> GUI */
#define MSG_DRIVE_CMD       0x02  /* GUI -> Pi -> Styrmodul */
#define MSG_PID_PARAMS      0x03  /* GUI -> Pi -> Styrmodul */
#define MSG_HEARTBEAT       0x04  /* GUI -> Pi, every 200 ms */
#define MSG_MODE_CMD        0x05  /* GUI -> Pi: the robot's mode switch and start button */
#define MSG_SPEED_CMD       0x06  /* GUI -> Pi -> Styrmodul: driving speed */
#define MSG_RUN_PROFILE     0x07  /* GUI -> Pi -> Styrmodul: how hard the way back is driven */
#define MSG_STATUS          0x08  /* Styrmodul -> Pi -> GUI, on each I2C read of 0x22 */
#define MSG_TAPE_RAW        0x09  /* Sensormodul -> Pi -> GUI: the tape detectors' raw readings */
#define MSG_EMERGENCY_STOP  0xFF  /* Pi -> Styrmodul */

/* Fixed payload length of each message (any other LENGTH is rejected) */
#define LEN_TELEMETRY       9u
#define LEN_DRIVE_CMD       2u
#define LEN_PID_PARAMS      6u
#define LEN_HEARTBEAT       0u
#define LEN_MODE_CMD        2u
#define LEN_SPEED_CMD       1u
#define LEN_RUN_PROFILE     1u
#define LEN_STATUS          10u
#define LEN_TAPE_RAW        11u
#define LEN_EMERGENCY_STOP  0u

/* Motion codes in MSG_DRIVE_CMD */
#define MOTION_STOP          0u
#define MOTION_FORWARD       1u
#define MOTION_BACK          2u
#define MOTION_LEFT          3u  /* steer left while driving */
#define MOTION_RIGHT         4u  /* steer right while driving */
#define MOTION_ROTATE_LEFT   5u  /* rotate left on the spot */
#define MOTION_ROTATE_RIGHT  6u  /* rotate right on the spot */
#define MOTION_CORRIDOR      7u  /* autonomous run. Pi -> Styrmodul only; the
                                    Pi rejects it from the laptop */
#define MOTION_MAX           MOTION_CORRIDOR

/* Gripper (fork) position in MSG_DRIVE_CMD, percent of full travel:
 * 0 fully lowered (open), 100 fully raised (closed). */
#define GRIPPER_OPEN    0u
#define GRIPPER_CLOSED  100u
#define GRIPPER_MAX     GRIPPER_CLOSED

/* MSG_MODE_CMD: [0] mode, [1] start. The GUI's copy of the robot's mode
 * and start buttons. */
#define MODE_MANUAL      0u
#define MODE_AUTONOMOUS  1u
#define MODE_MAX         MODE_AUTONOMOUS
#define MODE_START_NONE  0u   /* mode change only */
#define MODE_START_PRESS 1u   /* the start button was pressed */

/* MSG_TELEMETRY [8] flags. Sensormodul sets the debounced button bits
 * (1 while held; the Pi acts on 0 -> 1). The Pi sets the other bits in the
 * copy it sends to the GUI. Unused bits are 0. */
#define TELEM_FLAG_START       0x01u  /* start button (Sensormodul PB0) held */
#define TELEM_FLAG_MODE        0x02u  /* mode button (PB1) held: each press steps mode and profile */
#define TELEM_FLAG_AUTONOMOUS  0x04u  /* the Pi is in autonomous mode (Pi -> GUI only) */
/* Pi -> GUI only, from Styrmodul's MSG_STATUS: run phase in bits 3..5. */
#define TELEM_PHASE_SHIFT      3u
#define TELEM_PHASE_MASK       0x38u
#define TELEM_FLAG_DEMON       0x40u  /* Styrmodul drives the way back as RUN_PROFILE_DEMON or SUPER_DEMON */

/* MSG_RUN_PROFILE [0] and MSG_STATUS [1]: how hard the way back is driven.
 * SAFE PWM 170; DEMON 255; SUPER_DEMON 255 with shorter stops, faster turns
 * and later braking. Styrmodul starts in SAFE; the Pi sends SAFE on link loss. */
#define RUN_PROFILE_SAFE         0u
#define RUN_PROFILE_DEMON        1u
#define RUN_PROFILE_SUPER_DEMON  2u
#define RUN_PROFILE_MAX          RUN_PROFILE_SUPER_DEMON

/* MSG_STATUS [0]: what Styrmodul is doing (KR-OPR-001). */
#define RUN_PHASE_IDLE      0u  /* nothing run since reset: waiting for Start */
#define RUN_PHASE_SEARCH    1u  /* autonomous, looking for the goal */
#define RUN_PHASE_GOAL      2u  /* on the goal T: lifting, backing off the table */
#define RUN_PHASE_RETURN    3u  /* carrying the object back to the entrance */
#define RUN_PHASE_DONE      4u  /* past the finish line with the object */
#define RUN_PHASE_STOPPED   5u  /* an autonomous run ended early: stop, lost, a turn or sensor timeout */
#define RUN_PHASE_MANUAL    6u  /* manual driving */
#define RUN_PHASE_EMERGENCY 7u  /* emergency stop latched */
#define RUN_PHASE_MAX       RUN_PHASE_EMERGENCY

/* MSG_TELEMETRY [3] tape offset: -50 (left) .. +50 (right), 10 per detector,
 * 0 centred or no tape. PROTO_TAPE_GOAL: a cross line under the sensor. */
#define PROTO_TAPE_GOAL 127

/* No wall within range. Valid distances are 0 to 254 cm. */
#define PROTO_DIST_NONE 0xFF

/* ---- Decoded payloads ----------------------------------------------------
 * These structs are never sent as raw memory: padding and byte order differ
 * between the AVR, the Pi and the laptop. The encode and decode functions
 * below move each field byte by byte.
 */
typedef struct {
    uint8_t dist_left_cm;
    uint8_t dist_right_cm;
    uint8_t dist_front_cm;
    int8_t  tape_offset;      /* -50..50, or PROTO_TAPE_GOAL */
    int16_t gyro_angle_ddeg;  /* tenths of a degree */
    uint8_t dist_rear_cm;
    uint8_t reserved;         /* [7], always 0 */
    uint8_t flags;            /* TELEM_FLAG_* */
} proto_telemetry_t;

typedef struct {
    uint8_t motion;   /* MOTION_* */
    uint8_t gripper;  /* position 0..GRIPPER_MAX */
} proto_drive_cmd_t;

typedef struct {
    uint8_t mode;     /* MODE_MANUAL or MODE_AUTONOMOUS */
    uint8_t start;    /* MODE_START_NONE or MODE_START_PRESS */
} proto_mode_cmd_t;

/* MSG_STATUS [9] flags */
#define STATUS_FLAG_LIFTED  0x01u  /* the fork holds the object up; the
                                      competition's timing runs (rules 4.2) */

typedef struct {
    uint8_t  phase;       /* RUN_PHASE_* */
    uint8_t  profile;     /* RUN_PROFILE_* */
    int16_t  motor_left;  /* PWM -255..255, positive forward */
    int16_t  motor_right;
    int16_t  travel_mm;   /* estimated, forward positive, wraps: use differences */
    uint8_t  route_depth; /* moves on the route stack (nodes on the way back) */
    uint8_t  flags;       /* STATUS_FLAG_* */
} proto_status_t;

/* MSG_TAPE_RAW: the tape detectors' raw ADC readings divided by 4 (0..255),
 * [0] leftmost to [10] rightmost. */
typedef struct {
    uint8_t raw[LEN_TAPE_RAW];
} proto_tape_raw_t;

typedef struct {
    uint16_t kp_q8;   /* unsigned Q8.8: real gain = raw / 256 */
    uint16_t ki_q8;
    uint16_t kd_q8;
} proto_pid_params_t;

/* ---- Frame level ---------------------------------------------------------- */

/* XOR of msg_id, len and the len payload bytes. */
uint8_t proto_checksum(uint8_t msg_id, uint8_t len, const uint8_t *payload);

/* Fixed payload length of msg_id, or -1 if the ID is unknown. */
int16_t proto_payload_length(uint8_t msg_id);

/*
 * Writes a whole frame to out (at least PROTO_MAX_FRAME bytes).
 * Returns the frame size, or 0 if msg_id is unknown or len is not that
 * message's fixed length; nothing is written then.
 */
uint8_t proto_build_frame(uint8_t *out, uint8_t msg_id,
                          const uint8_t *payload, uint8_t len);

/* ---- Receiving ------------------------------------------------------------
 * One parser for every receive path (AVR TWI, Pi I2C reads, the TCP link),
 * fed one byte at a time. When proto_parser_feed() returns true, msg_id and
 * payload hold one validated frame until the next call. A frame failing any
 * check is dropped whole (KR-KOM-005).
 */
typedef struct {
    uint8_t state;
    uint8_t msg_id;
    uint8_t len;
    uint8_t idx;
    uint8_t payload[PROTO_MAX_PAYLOAD];
} proto_parser_t;

void proto_parser_reset(proto_parser_t *p);
bool proto_parser_feed(proto_parser_t *p, uint8_t byte);

/* ---- Messages -------------------------------------------------------------
 * encode: writes a whole frame to out (PROTO_MAX_FRAME bytes), returns its size.
 * decode: reads a payload that the parser has already validated.
 */
uint8_t proto_encode_telemetry(uint8_t *out, const proto_telemetry_t *t);
void    proto_decode_telemetry(const uint8_t *payload, proto_telemetry_t *t);

uint8_t proto_encode_drive_cmd(uint8_t *out, const proto_drive_cmd_t *cmd);
/* Returns false, and leaves *cmd untouched, if the motion code or gripper
 * value is out of range. Such a command must not be acted on. */
bool    proto_decode_drive_cmd(const uint8_t *payload, proto_drive_cmd_t *cmd);

uint8_t proto_encode_pid_params(uint8_t *out, const proto_pid_params_t *pid);
void    proto_decode_pid_params(const uint8_t *payload, proto_pid_params_t *pid);

uint8_t proto_encode_mode_cmd(uint8_t *out, const proto_mode_cmd_t *cmd);
/* Returns false, and leaves *cmd untouched, if a value is out of range. */
bool    proto_decode_mode_cmd(const uint8_t *payload, proto_mode_cmd_t *cmd);

/* MSG_SPEED_CMD: [0] driving PWM 0..255, for manual and corridor driving.
 * Every value is valid. */
uint8_t proto_encode_speed_cmd(uint8_t *out, uint8_t speed);

/* MSG_RUN_PROFILE: [0] RUN_PROFILE_*. decode returns false, and leaves
 * *profile untouched, for a value above RUN_PROFILE_MAX. */
uint8_t proto_encode_run_profile(uint8_t *out, uint8_t profile);
bool    proto_decode_run_profile(const uint8_t *payload, uint8_t *profile);

/* MSG_STATUS: [0] RUN_PHASE_*, [1] RUN_PROFILE_*, [2..3] left motor and
 * [4..5] right motor, PWM -255..255, [6..7] travel in mm (wrapping), [8]
 * route depth, [9] STATUS_FLAG_*. decode returns false, and leaves *st
 * untouched, if phase, profile or a motor value is out of range. */
uint8_t proto_encode_status(uint8_t *out, const proto_status_t *st);
bool    proto_decode_status(const uint8_t *payload, proto_status_t *st);

/* MSG_TAPE_RAW: every value is valid. */
uint8_t proto_encode_tape_raw(uint8_t *out, const proto_tape_raw_t *t);
void    proto_decode_tape_raw(const uint8_t *payload, proto_tape_raw_t *t);

uint8_t proto_encode_heartbeat(uint8_t *out);
uint8_t proto_encode_emergency_stop(uint8_t *out);

#endif /* PROTOCOL_H */
