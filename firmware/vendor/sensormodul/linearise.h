/*
 * IR sensor readings (10-bit ADC) to whole centimetres, through calibration
 * tables with linear interpolation between the points. Beyond a sensor's
 * range the result is PROTO_DIST_NONE; closer than its first point it
 * clamps to that point. The short-range sensor reports at most about 27 cm,
 * where its signal is still clear of the noise (see linearise.c).
 */
#ifndef LINEARISE_H
#define LINEARISE_H

#include <stdint.h>

#include "protocol.h"

/* IR sensors; ir_sensor_adc() gives each one's ADC channel. */
typedef enum {
    IR_SENSOR_RIGHT = 0,      /* ADC0, GP2Y0A41SK0F,  4..30 cm */
    IR_SENSOR_LEFT,           /* ADC1, GP2Y0A41SK0F,  4..30 cm */
    IR_SENSOR_FRONT_LEFT,     /* ADC2, GP2Y0A41SK0F,  4..30 cm */
    IR_SENSOR_FRONT_RIGHT,    /* ADC3, GP2Y0A02YK0F, 20..150 cm */
    IR_SENSOR_REAR,           /* ADC7, GP2Y0A41SK0F,  4..30 cm */
    IR_SENSOR_COUNT
} ir_sensor_t;

/* The ADC channel a sensor is wired to. */
uint8_t ir_sensor_adc(ir_sensor_t sensor);

uint8_t linearise_gp2y0a41sk(uint16_t adc);   /* 4..27 cm */
uint8_t linearise_gp2y0a02yk(uint16_t adc);   /* 20..150 cm */

/* Uses the table of the sensor fitted on that channel. */
uint8_t linearise_channel(ir_sensor_t sensor, uint16_t adc);

/*
 * One front distance from the two front sensors:
 *   short-range (front left) below FRONT_NEAR_TRUST_CM;
 *   short-range below FRONT_NEAR_RANGE_CM if the long-range one confirms a
 *     wall within FRONT_FAR_CONFIRM_CM;
 *   otherwise long-range (front right), also when it sees nothing.
 * Not simply the closer one: the long-range sensor folds back below ~15 cm,
 * and the short-range one sometimes reads 18-19 cm with the wall far away.
 */
#ifndef FRONT_NEAR_TRUST_CM
#define FRONT_NEAR_TRUST_CM  15u
#endif
#ifndef FRONT_NEAR_RANGE_CM
#define FRONT_NEAR_RANGE_CM  25u
#endif
#ifndef FRONT_FAR_CONFIRM_CM
#define FRONT_FAR_CONFIRM_CM 30u
#endif

uint8_t linearise_front(uint16_t adc_front_left, uint16_t adc_front_right);

#endif
