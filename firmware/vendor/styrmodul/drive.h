/*
 * Speed and direction for the two wheel pairs, from a manual motion code
 * or from the PID output.
 */
#ifndef DRIVE_H
#define DRIVE_H

#include <stdbool.h>
#include <stdint.h>

#ifndef DIR_BACKWARD
#define DIR_BACKWARD 0u
#endif
#ifndef DIR_FORWARD
#define DIR_FORWARD  1u
#endif

typedef struct {
    uint8_t left_pwm;    /* 0..255, OC1B */
    uint8_t right_pwm;   /* 0..255, OC1A */
    uint8_t left_dir;    /* DIR_*, PB0 */
    uint8_t right_dir;   /* DIR_*, PB1 */
} motor_output_t;

/* Speed estimate, no encoders: speed = 3.68 mm/s * (PWM - 9), the line
 * through 298 mm/s at PWM 90 and 905 mm/s at 255 (measured 2026-11-17). A low
 * battery makes the robot slower. */
#ifndef DRIVE_MM_S_PER_PWM_X100
#define DRIVE_MM_S_PER_PWM_X100  368   /* slope, mm/s per PWM step, times 100 */
#endif
#ifndef DRIVE_PWM_START
#define DRIVE_PWM_START            9   /* the line meets zero speed here */
#endif

/* Estimated speed in mm/s at this driving PWM; 0 at or below DRIVE_PWM_START. */
uint16_t drive_speed_mm_s(uint8_t pwm);

motor_output_t drive_stop(void);

/* Signed PWM of one side for MSG_STATUS: -255..255, positive forward. */
int16_t drive_signed_pwm(uint8_t pwm, uint8_t dir);

/* Estimated travel for MSG_STATUS: the mean of the two sides' speeds, so a
 * rotation on the spot adds nothing. mm wraps; um keeps the fraction. */
typedef struct {
    int16_t mm;
    int32_t um;
} odometer_t;

void odometer_init(odometer_t *o);
/* Adds one 25 ms tick at these motor outputs. */
void odometer_step(odometer_t *o, const motor_output_t *m);

/* Forward at base_speed, steering with the PID output u: positive u speeds
 * up the right side and slows the left, which turns the robot left. */
motor_output_t drive_pid_forward(int16_t u, uint8_t base_speed);
/* Backwards; positive u still turns the robot counter-clockwise. */
motor_output_t drive_pid_backward(int16_t u, uint8_t base_speed);

/* Rotation trim, percent of the PWM: positive slows the left side, negative
 * the right. Untrimmed, the robot slid ~5 cm right per half turn. */
#ifndef DRIVE_ROTATE_TRIM_PCT
#define DRIVE_ROTATE_TRIM_PCT  10
#endif

/* pwm less pct percent; pct 0 or negative: pwm unchanged. */
uint8_t drive_trim(uint8_t pwm, int8_t pct);

/* On the spot, both sides at speed (one forward, one back), with the
 * rotation trim. Also manual rotation (motion codes 5, 6). */
motor_output_t drive_rotate(bool left, uint8_t speed);

/* A MOTION_* code; unknown gives drive_stop(). Steering runs the inner side
 * at a third of the speed. */
motor_output_t drive_manual(uint8_t motion, uint8_t speed);

#endif
