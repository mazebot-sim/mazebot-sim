/*
 * Calibration tables: (ADC, cm) pairs for a 5 V reference, in strictly
 * falling ADC order.
 */
#include "linearise.h"

typedef struct {
    uint16_t adc;
    uint8_t  cm;
} cal_point_t;

/* GP2Y0A41SK0F, 4..30 cm */
static const cal_point_t CAL_GP2Y0A41SK[] = {
    { 624u,  4u }, /* ~3.05 V */
    { 475u,  5u }, /* ~2.32 V */
    { 399u,  6u }, /* ~1.95 V */
    { 344u,  7u }, /* ~1.68 V */
    { 299u,  8u }, /* ~1.46 V */
    { 266u,  9u }, /* ~1.30 V */
    { 240u, 10u }, /* ~1.17 V */
    { 201u, 12u }, /* ~0.98 V */
    { 172u, 14u }, /* ~0.84 V */
    { 152u, 16u }, /* ~0.74 V */
    { 135u, 18u }, /* ~0.66 V */
    { 121u, 20u }, /* ~0.59 V */
    {  98u, 25u }, /* ~0.48 V */
    {  82u, 30u }  /* ~0.40 V */
};
/* Below this (0.45 V, ~27 cm): nothing in range. Beyond it the signal is
 * too close to the no-target noise; a far wall then read as 30 cm. */
#ifndef CAL_GP2Y0A41SK_MIN_ADC
#define CAL_GP2Y0A41SK_MIN_ADC 92u
#endif

/* GP2Y0A02YK0F, 20..150 cm: the data sheet's typical curve, not measured
 * on this sensor. Folds back below ~15 cm (see linearise_front()). */
static const cal_point_t CAL_GP2Y0A02YK[] = {
    { 512u,  20u }, /* ~2.50 V */
    { 460u,  25u }, /* ~2.25 V */
    { 409u,  30u }, /* ~2.00 V */
    { 358u,  35u }, /* ~1.75 V */
    { 317u,  40u }, /* ~1.55 V */
    { 256u,  50u }, /* ~1.25 V */
    { 215u,  60u }, /* ~1.05 V */
    { 188u,  70u }, /* ~0.92 V */
    { 168u,  80u }, /* ~0.82 V */
    { 149u,  90u }, /* ~0.73 V */
    { 133u, 100u }, /* ~0.65 V */
    { 113u, 120u }, /* ~0.55 V */
    {  88u, 150u }  /* ~0.43 V */
};
#ifndef CAL_GP2Y0A02YK_MIN_ADC
#define CAL_GP2Y0A02YK_MIN_ADC 84u  /* below this (0.41 V): nothing in range */
#endif

#define COUNT(table) ((uint8_t)(sizeof(table) / sizeof((table)[0])))

static uint8_t interpolate(const cal_point_t *table, uint8_t size,
                           uint16_t adc, uint16_t min_adc)
{
    if (adc < min_adc) {
        return PROTO_DIST_NONE;
    }
    if (adc >= table[0].adc) {
        return table[0].cm;
    }
    for (uint8_t i = 0; i + 1u < size; i++) {
        const cal_point_t *near = &table[i];
        const cal_point_t *far = &table[i + 1u];
        if (adc >= far->adc) {
            /* Linear between the two points, rounded to nearest. */
            uint16_t span_adc = near->adc - far->adc;
            uint16_t step_adc = near->adc - adc;
            uint16_t span_cm = (uint16_t)(far->cm - near->cm);
            uint32_t num = (uint32_t)step_adc * span_cm + span_adc / 2u;
            return (uint8_t)(near->cm + num / span_adc);
        }
    }
    return table[size - 1u].cm;  /* between the last point and min_adc */
}

uint8_t linearise_gp2y0a41sk(uint16_t adc)
{
    return interpolate(CAL_GP2Y0A41SK, COUNT(CAL_GP2Y0A41SK), adc, CAL_GP2Y0A41SK_MIN_ADC);
}

uint8_t linearise_gp2y0a02yk(uint16_t adc)
{
    return interpolate(CAL_GP2Y0A02YK, COUNT(CAL_GP2Y0A02YK), adc, CAL_GP2Y0A02YK_MIN_ADC);
}

uint8_t ir_sensor_adc(ir_sensor_t sensor)
{
    return sensor == IR_SENSOR_REAR ? 7u : (uint8_t)sensor;
}

uint8_t linearise_channel(ir_sensor_t sensor, uint16_t adc)
{
    switch (sensor) {
    case IR_SENSOR_RIGHT:
    case IR_SENSOR_LEFT:
    case IR_SENSOR_FRONT_LEFT:
    case IR_SENSOR_REAR:
        return linearise_gp2y0a41sk(adc);
    case IR_SENSOR_FRONT_RIGHT:
        return linearise_gp2y0a02yk(adc);
    default:
        return PROTO_DIST_NONE;
    }
}

uint8_t linearise_front(uint16_t adc_front_left, uint16_t adc_front_right)
{
    uint8_t near = linearise_gp2y0a41sk(adc_front_left);
    if (near < FRONT_NEAR_TRUST_CM) {
        /* Inside the long-range sensor's fold-back. */
        return near;
    }
    uint8_t far = linearise_gp2y0a02yk(adc_front_right);
    if (near < FRONT_NEAR_RANGE_CM && far <= FRONT_FAR_CONFIRM_CM) {
        /* Close, and confirmed by the long-range sensor. */
        return near;
    }
    /* Far, or nothing seen: the long-range sensor decides. */
    return far;
}
