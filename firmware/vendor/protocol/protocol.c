/*
 * Shared frame protocol. See protocol.h for the frame layout and the reasons
 * behind the design.
 */
#include "protocol.h"

/* Parser states, in the order the frame's fields arrive. */
enum {
    ST_WAIT_START = 0,
    ST_WAIT_ID,
    ST_WAIT_LEN,
    ST_PAYLOAD,
    ST_CHECKSUM
};

uint8_t proto_checksum(uint8_t msg_id, uint8_t len, const uint8_t *payload)
{
    uint8_t sum = msg_id ^ len;
    for (uint8_t i = 0; i < len; i++) {
        sum ^= payload[i];
    }
    return sum;
}

int16_t proto_payload_length(uint8_t msg_id)
{
    switch (msg_id) {
    case MSG_TELEMETRY:      return LEN_TELEMETRY;
    case MSG_DRIVE_CMD:      return LEN_DRIVE_CMD;
    case MSG_PID_PARAMS:     return LEN_PID_PARAMS;
    case MSG_HEARTBEAT:      return LEN_HEARTBEAT;
    case MSG_MODE_CMD:       return LEN_MODE_CMD;
    case MSG_SPEED_CMD:      return LEN_SPEED_CMD;
    case MSG_RUN_PROFILE:    return LEN_RUN_PROFILE;
    case MSG_STATUS:         return LEN_STATUS;
    case MSG_TAPE_RAW:       return LEN_TAPE_RAW;
    case MSG_EMERGENCY_STOP: return LEN_EMERGENCY_STOP;
    default:                 return -1;
    }
}

uint8_t proto_build_frame(uint8_t *out, uint8_t msg_id,
                          const uint8_t *payload, uint8_t len)
{
    /* Refuse to build a frame the receiver would drop anyway. */
    if (proto_payload_length(msg_id) != (int16_t)len) {
        return 0;
    }

    out[0] = PROTO_START_BYTE;
    out[1] = msg_id;
    out[2] = len;
    for (uint8_t i = 0; i < len; i++) {
        out[PROTO_HEADER_SIZE + i] = payload[i];
    }
    out[PROTO_HEADER_SIZE + len] = proto_checksum(msg_id, len, payload);
    return (uint8_t)(PROTO_HEADER_SIZE + len + 1u);
}

/* ---- Receiving ------------------------------------------------------------ */

void proto_parser_reset(proto_parser_t *p)
{
    p->state = ST_WAIT_START;
    p->msg_id = 0;
    p->len = 0;
    p->idx = 0;
}

/*
 * Drops the frame in progress. If the rejected byte is itself a start byte,
 * it may be the start of the next frame, so begin there instead of waiting
 * for the next 0xAA. Bytes already taken as payload are not rescanned; that
 * keeps the parser O(1) per byte, at the cost of sometimes losing one extra
 * frame after corruption.
 */
static void drop_frame(proto_parser_t *p, uint8_t byte)
{
    p->state = (byte == PROTO_START_BYTE) ? ST_WAIT_ID : ST_WAIT_START;
}

bool proto_parser_feed(proto_parser_t *p, uint8_t byte)
{
    switch (p->state) {
    case ST_WAIT_START:
        if (byte == PROTO_START_BYTE) {
            p->state = ST_WAIT_ID;
        }
        return false;

    case ST_WAIT_ID:
        if (proto_payload_length(byte) < 0) {  /* unknown ID */
            drop_frame(p, byte);
            return false;
        }
        p->msg_id = byte;
        p->state = ST_WAIT_LEN;
        return false;

    case ST_WAIT_LEN:
        if ((int16_t)byte != proto_payload_length(p->msg_id)) {
            drop_frame(p, byte);
            return false;
        }
        p->len = byte;
        p->idx = 0;
        p->state = (byte == 0) ? ST_CHECKSUM : ST_PAYLOAD;
        return false;

    case ST_PAYLOAD:
        p->payload[p->idx++] = byte;
        if (p->idx == p->len) {
            p->state = ST_CHECKSUM;
        }
        return false;

    case ST_CHECKSUM:
        if (byte != proto_checksum(p->msg_id, p->len, p->payload)) {
            drop_frame(p, byte);
            return false;
        }
        p->state = ST_WAIT_START;
        return true;

    default:  /* corrupted state: start over */
        proto_parser_reset(p);
        return false;
    }
}

/* ---- Little-endian helpers ------------------------------------------- */

static void put_u16(uint8_t *dst, uint16_t v)
{
    dst[0] = (uint8_t)(v & 0xFFu);
    dst[1] = (uint8_t)(v >> 8);
}

static uint16_t get_u16(const uint8_t *src)
{
    return (uint16_t)((uint16_t)src[0] | ((uint16_t)src[1] << 8));
}

/* ---- Messages -------------------------------------------------------------- */

uint8_t proto_encode_telemetry(uint8_t *out, const proto_telemetry_t *t)
{
    uint8_t pl[LEN_TELEMETRY];
    pl[0] = t->dist_left_cm;
    pl[1] = t->dist_right_cm;
    pl[2] = t->dist_front_cm;
    pl[3] = (uint8_t)t->tape_offset;
    put_u16(&pl[4], (uint16_t)t->gyro_angle_ddeg);
    pl[6] = t->dist_rear_cm;
    pl[7] = t->reserved;
    pl[8] = t->flags;
    return proto_build_frame(out, MSG_TELEMETRY, pl, LEN_TELEMETRY);
}

void proto_decode_telemetry(const uint8_t *payload, proto_telemetry_t *t)
{
    t->dist_left_cm    = payload[0];
    t->dist_right_cm   = payload[1];
    t->dist_front_cm   = payload[2];
    t->tape_offset     = (int8_t)payload[3];
    /* uint16 -> int16 wraps two's-complement on avr-gcc and gcc/clang */
    t->gyro_angle_ddeg = (int16_t)get_u16(&payload[4]);
    t->dist_rear_cm    = payload[6];
    t->reserved        = payload[7];
    t->flags           = payload[8];
}

uint8_t proto_encode_drive_cmd(uint8_t *out, const proto_drive_cmd_t *cmd)
{
    uint8_t pl[LEN_DRIVE_CMD] = { cmd->motion, cmd->gripper };
    return proto_build_frame(out, MSG_DRIVE_CMD, pl, LEN_DRIVE_CMD);
}

bool proto_decode_drive_cmd(const uint8_t *payload, proto_drive_cmd_t *cmd)
{
    /* A frame can pass the checksum and still carry a code we do not know.
     * Safety invariant 5: such a frame must never cause motion. */
    if (payload[0] > MOTION_MAX || payload[1] > GRIPPER_MAX) {
        return false;
    }
    cmd->motion  = payload[0];
    cmd->gripper = payload[1];
    return true;
}

uint8_t proto_encode_mode_cmd(uint8_t *out, const proto_mode_cmd_t *cmd)
{
    uint8_t pl[LEN_MODE_CMD] = { cmd->mode, cmd->start };
    return proto_build_frame(out, MSG_MODE_CMD, pl, LEN_MODE_CMD);
}

bool proto_decode_mode_cmd(const uint8_t *payload, proto_mode_cmd_t *cmd)
{
    if (payload[0] > MODE_MAX || payload[1] > MODE_START_PRESS) {
        return false;
    }
    cmd->mode  = payload[0];
    cmd->start = payload[1];
    return true;
}

uint8_t proto_encode_pid_params(uint8_t *out, const proto_pid_params_t *pid)
{
    uint8_t pl[LEN_PID_PARAMS];
    put_u16(&pl[0], pid->kp_q8);
    put_u16(&pl[2], pid->ki_q8);
    put_u16(&pl[4], pid->kd_q8);
    return proto_build_frame(out, MSG_PID_PARAMS, pl, LEN_PID_PARAMS);
}

void proto_decode_pid_params(const uint8_t *payload, proto_pid_params_t *pid)
{
    pid->kp_q8 = get_u16(&payload[0]);
    pid->ki_q8 = get_u16(&payload[2]);
    pid->kd_q8 = get_u16(&payload[4]);
}

uint8_t proto_encode_speed_cmd(uint8_t *out, uint8_t speed)
{
    return proto_build_frame(out, MSG_SPEED_CMD, &speed, LEN_SPEED_CMD);
}

uint8_t proto_encode_run_profile(uint8_t *out, uint8_t profile)
{
    return proto_build_frame(out, MSG_RUN_PROFILE, &profile, LEN_RUN_PROFILE);
}

bool proto_decode_run_profile(const uint8_t *payload, uint8_t *profile)
{
    if (payload[0] > RUN_PROFILE_MAX) {
        return false;
    }
    *profile = payload[0];
    return true;
}

uint8_t proto_encode_status(uint8_t *out, const proto_status_t *st)
{
    uint16_t l = (uint16_t)st->motor_left;
    uint16_t r = (uint16_t)st->motor_right;
    uint16_t d = (uint16_t)st->travel_mm;
    uint8_t pl[LEN_STATUS] = {
        st->phase, st->profile,
        (uint8_t)(l & 0xFFu), (uint8_t)(l >> 8),
        (uint8_t)(r & 0xFFu), (uint8_t)(r >> 8),
        (uint8_t)(d & 0xFFu), (uint8_t)(d >> 8),
        st->route_depth, st->flags,
    };
    return proto_build_frame(out, MSG_STATUS, pl, LEN_STATUS);
}

static int16_t get_i16(const uint8_t *p)
{
    return (int16_t)(uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

bool proto_decode_status(const uint8_t *payload, proto_status_t *st)
{
    int16_t l = get_i16(&payload[2]);
    int16_t r = get_i16(&payload[4]);
    if (payload[0] > RUN_PHASE_MAX || payload[1] > RUN_PROFILE_MAX ||
        l < -255 || l > 255 || r < -255 || r > 255) {
        return false;
    }
    st->phase       = payload[0];
    st->profile     = payload[1];
    st->motor_left  = l;
    st->motor_right = r;
    st->travel_mm   = get_i16(&payload[6]);
    st->route_depth = payload[8];
    st->flags       = payload[9];
    return true;
}

uint8_t proto_encode_tape_raw(uint8_t *out, const proto_tape_raw_t *t)
{
    return proto_build_frame(out, MSG_TAPE_RAW, t->raw, LEN_TAPE_RAW);
}

void proto_decode_tape_raw(const uint8_t *payload, proto_tape_raw_t *t)
{
    for (uint8_t i = 0; i < LEN_TAPE_RAW; i++) {
        t->raw[i] = payload[i];
    }
}

uint8_t proto_encode_heartbeat(uint8_t *out)
{
    return proto_build_frame(out, MSG_HEARTBEAT, 0, 0);
}

uint8_t proto_encode_emergency_stop(uint8_t *out)
{
    return proto_build_frame(out, MSG_EMERGENCY_STOP, 0, 0);
}
