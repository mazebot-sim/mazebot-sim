#include "drive.h"

#include "protocol.h"

static motor_output_t make(uint8_t left_pwm, uint8_t left_dir,
                           uint8_t right_pwm, uint8_t right_dir)
{
    motor_output_t out = { left_pwm, right_pwm, left_dir, right_dir };
    return out;
}

static uint8_t clamp_pwm(int16_t v)
{
    if (v < 0) {
        return 0;
    }
    if (v > 255) {
        return 255;
    }
    return (uint8_t)v;
}

uint16_t drive_speed_mm_s(uint8_t pwm)
{
    if (pwm <= DRIVE_PWM_START) {
        return 0;
    }
    /* At most 246 * 368 = 90528: needs 32 bits on the AVR. */
    return (uint16_t)((uint32_t)(pwm - DRIVE_PWM_START) * DRIVE_MM_S_PER_PWM_X100 / 100u);
}

int16_t drive_signed_pwm(uint8_t pwm, uint8_t dir)
{
    return dir == DIR_FORWARD ? (int16_t)pwm : (int16_t)-(int16_t)pwm;
}

static int32_t side_mm_s(uint8_t pwm, uint8_t dir)
{
    int32_t v = (int32_t)drive_speed_mm_s(pwm);
    return dir == DIR_FORWARD ? v : -v;
}

void odometer_init(odometer_t *o)
{
    o->mm = 0;
    o->um = 0;
}

void odometer_step(odometer_t *o, const motor_output_t *m)
{
    /* Mean of the sides in mm/s, times 25 ms gives um: at most 905 * 25. */
    int32_t v = (side_mm_s(m->left_pwm, m->left_dir) + side_mm_s(m->right_pwm, m->right_dir)) / 2;
    o->um += v * 25;
    int32_t whole = o->um / 1000;       /* truncates towards zero */
    o->um -= whole * 1000;
    o->mm = (int16_t)(uint16_t)((uint16_t)o->mm + (uint16_t)whole);   /* wraps */
}

motor_output_t drive_stop(void)
{
    return make(0, DIR_FORWARD, 0, DIR_FORWARD);
}

motor_output_t drive_pid_forward(int16_t u, uint8_t base_speed)
{
    return make(clamp_pwm((int16_t)(base_speed - u)), DIR_FORWARD,
                clamp_pwm((int16_t)(base_speed + u)), DIR_FORWARD);
}

motor_output_t drive_pid_backward(int16_t u, uint8_t base_speed)
{
    return make(clamp_pwm((int16_t)(base_speed + u)), DIR_BACKWARD,
                clamp_pwm((int16_t)(base_speed - u)), DIR_BACKWARD);
}

uint8_t drive_trim(uint8_t pwm, int8_t pct)
{
    if (pct <= 0) {
        return pwm;
    }
    return (uint8_t)((uint16_t)pwm * (uint16_t)(100 - pct) / 100u);
}

motor_output_t drive_rotate(bool left, uint8_t speed)
{
    /* Trim: positive slows the left side, negative the right. */
    uint8_t l = drive_trim(speed, DRIVE_ROTATE_TRIM_PCT);
    uint8_t r = drive_trim(speed, (int8_t)-DRIVE_ROTATE_TRIM_PCT);
    return left ? make(l, DIR_BACKWARD, r, DIR_FORWARD)
                : make(l, DIR_FORWARD, r, DIR_BACKWARD);
}

motor_output_t drive_manual(uint8_t motion, uint8_t speed)
{
    switch (motion) {
    case MOTION_FORWARD:      return make(speed, DIR_FORWARD, speed, DIR_FORWARD);
    case MOTION_BACK:         return make(speed, DIR_BACKWARD, speed, DIR_BACKWARD);
    case MOTION_LEFT:         return make(speed / 3u, DIR_FORWARD, speed, DIR_FORWARD);
    case MOTION_RIGHT:        return make(speed, DIR_FORWARD, speed / 3u, DIR_FORWARD);
    case MOTION_ROTATE_LEFT:  return drive_rotate(true, speed);
    case MOTION_ROTATE_RIGHT: return drive_rotate(false, speed);
    default:                  return drive_stop();
    }
}
