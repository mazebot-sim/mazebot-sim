/* A learned policy for the corridors, integers only (policy.h). */
#include "policy.h"

/* tanh(i / 64) in Q12, i = 0..256 (0 to 4.0); linear between the points,
 * which is within one Q12 step of tanh everywhere. Past 4.0, the last. */
#define TANH_STEP_SHIFT 6       /* 1/64 in Q12 is 64 = 1 << 6 */
#define TANH_POINTS     257
static const int16_t TANH[TANH_POINTS] POLICY_ROM = {
       0,   64,  128,  192,  256,  319,  383,  446,  509,  572,  635,  697,
     759,  821,  882,  943, 1003, 1063, 1123, 1181, 1240, 1298, 1355, 1412,
    1468, 1523, 1578, 1632, 1686, 1739, 1791, 1842, 1893, 1943, 1992, 2041,
    2088, 2135, 2181, 2227, 2272, 2316, 2359, 2401, 2443, 2484, 2524, 2563,
    2602, 2639, 2676, 2713, 2748, 2783, 2817, 2851, 2883, 2915, 2946, 2977,
    3007, 3036, 3064, 3092, 3119, 3146, 3172, 3197, 3222, 3246, 3270, 3293,
    3315, 3337, 3358, 3379, 3399, 3419, 3438, 3456, 3475, 3492, 3510, 3526,
    3543, 3559, 3574, 3589, 3604, 3618, 3632, 3645, 3659, 3671, 3684, 3696,
    3707, 3719, 3730, 3741, 3751, 3761, 3771, 3781, 3790, 3799, 3808, 3817,
    3825, 3833, 3841, 3848, 3856, 3863, 3870, 3877, 3883, 3890, 3896, 3902,
    3908, 3913, 3919, 3924, 3929, 3934, 3939, 3944, 3949, 3953, 3957, 3962,
    3966, 3970, 3973, 3977, 3981, 3984, 3988, 3991, 3994, 3997, 4000, 4003,
    4006, 4009, 4011, 4014, 4016, 4019, 4021, 4024, 4026, 4028, 4030, 4032,
    4034, 4036, 4038, 4039, 4041, 4043, 4044, 4046, 4048, 4049, 4050, 4052,
    4053, 4055, 4056, 4057, 4058, 4059, 4061, 4062, 4063, 4064, 4065, 4066,
    4067, 4067, 4068, 4069, 4070, 4071, 4072, 4072, 4073, 4074, 4074, 4075,
    4076, 4076, 4077, 4078, 4078, 4079, 4079, 4080, 4080, 4081, 4081, 4082,
    4082, 4082, 4083, 4083, 4084, 4084, 4084, 4085, 4085, 4085, 4086, 4086,
    4086, 4087, 4087, 4087, 4088, 4088, 4088, 4088, 4089, 4089, 4089, 4089,
    4089, 4090, 4090, 4090, 4090, 4090, 4091, 4091, 4091, 4091, 4091, 4091,
    4091, 4092, 4092, 4092, 4092, 4092, 4092, 4092, 4092, 4093, 4093, 4093,
    4093, 4093, 4093, 4093, 4093
};

static int16_t q12_tanh(int32_t x)
{
    bool negative = x < 0;
    uint32_t a = (uint32_t)(negative ? -x : x);
    int16_t y;
    if (a >= ((uint32_t)(TANH_POINTS - 1) << TANH_STEP_SHIFT)) {
        y = POLICY_READ(TANH[TANH_POINTS - 1]);
    } else {
        uint16_t i = (uint16_t)(a >> TANH_STEP_SHIFT);
        int16_t frac = (int16_t)(a & ((1u << TANH_STEP_SHIFT) - 1u));
        int16_t y0 = POLICY_READ(TANH[i]), y1 = POLICY_READ(TANH[i + 1]);
        y = (int16_t)(y0 + (((y1 - y0) * frac + (1 << (TANH_STEP_SHIFT - 1))) >> TANH_STEP_SHIFT));
    }
    return negative ? (int16_t)-y : y;
}

/* num / den rounded to the nearest, halves away from zero; den > 0. */
static int32_t div_round(int32_t num, int32_t den)
{
    return num >= 0 ? (num + den / 2) / den : -((-num + den / 2) / den);
}

static int16_t clip(int32_t v, int32_t limit)
{
    return (int16_t)(v > limit ? limit : v < -limit ? -limit : v);
}

static int16_t metres(uint8_t cm)
{
    return cm == 0xFFu ? POLICY_NO_WALL : (int16_t)div_round((int32_t)cm * POLICY_ONE, 100);
}

void policy_memory_init(policy_memory_t *m)
{
    m->valid = false;
    m->left_cm = m->right_cm = m->front_cm = 0xFFu;
}

void policy_observe(const policy_input_t *in, policy_memory_t *m, int16_t obs[POLICY_OBS])
{
    if (!m->valid) {                                /* the first step: before is now */
        m->left_cm = in->dist_left_cm;
        m->right_cm = in->dist_right_cm;
        m->front_cm = in->dist_front_cm;
        m->valid = true;
    }
    obs[0] = metres(in->dist_left_cm);
    obs[1] = metres(in->dist_right_cm);
    obs[2] = metres(in->dist_front_cm);
    obs[3] = metres(in->dist_rear_cm);
    obs[4] = metres(m->left_cm);
    obs[5] = metres(m->right_cm);
    obs[6] = metres(m->front_cm);
    obs[7] = clip(div_round((int32_t)in->heading_err_ddeg * POLICY_ONE, 900), 2 * POLICY_ONE);  /* 90 deg = 1 */
    obs[8] = (int16_t)div_round((int32_t)in->left_pwm * POLICY_ONE, POLICY_PWM_MAX);
    obs[9] = (int16_t)div_round((int32_t)in->right_pwm * POLICY_ONE, POLICY_PWM_MAX);
    obs[10] = in->returning ? POLICY_ONE : 0;
    for (uint8_t k = 0; k < 5; k++) {               /* straight, right, back, left, none */
        obs[11 + k] = 0;
    }
    obs[11 + (in->next_move >= 0 && in->next_move < 4 ? in->next_move : 4)] = POLICY_ONE;
    obs[16] = in->demon ? POLICY_ONE : 0;

    m->left_cm = in->dist_left_cm;
    m->right_cm = in->dist_right_cm;
    m->front_cm = in->dist_front_cm;
}

/* One neuron: w . in + b, in Q12. Products are summed in Q24 and rounded
 * once; rl/export.py refuses weights whose sum could leave int32. w and b
 * point into the network, which is in flash on the robot: read through
 * POLICY_READ, never copied into a parameter first. */
#ifdef __AVR__
/* acc + the sum of w[j] * in[j] for j < n (n > 0), w in flash: the loop
 * below in AVR assembly, the signed 16 x 16 -> 32 multiply of Atmel's
 * application note AVR201. The same integers as the C loop, about three
 * times faster: in C, avr-gcc spends some 100 cycles on each product, and
 * one network step took 23 of Styrmodul's 25 ms at 8 MHz. */
static int32_t dot_flash(const int16_t *w, const int16_t *in, uint8_t n, int32_t acc)
{
    uint8_t wl, wh, xl, xh, zero;
    uint32_t p;
    __asm__ volatile(
        "clr %[zero]"               "\n\t"
        "1:"                        "\n\t"
        "lpm %[wl], Z+"             "\n\t"
        "lpm %[wh], Z+"             "\n\t"
        "ld %[xl], X+"              "\n\t"
        "ld %[xh], X+"              "\n\t"
        "muls %[wh], %[xh]"         "\n\t"    /* high * high, signed */
        "movw %C[p], r0"            "\n\t"
        "mul %[wl], %[xl]"          "\n\t"    /* low * low */
        "movw %A[p], r0"            "\n\t"
        "mulsu %[wh], %[xl]"        "\n\t"    /* high (signed) * low */
        "sbc %D[p], %[zero]"        "\n\t"
        "add %B[p], r0"             "\n\t"
        "adc %C[p], r1"             "\n\t"
        "adc %D[p], %[zero]"        "\n\t"
        "mulsu %[xh], %[wl]"        "\n\t"    /* low * high (signed) */
        "sbc %D[p], %[zero]"        "\n\t"
        "add %B[p], r0"             "\n\t"
        "adc %C[p], r1"             "\n\t"
        "adc %D[p], %[zero]"        "\n\t"
        "add %A[acc], %A[p]"        "\n\t"
        "adc %B[acc], %B[p]"        "\n\t"
        "adc %C[acc], %C[p]"        "\n\t"
        "adc %D[acc], %D[p]"        "\n\t"
        "dec %[n]"                  "\n\t"
        "brne 1b"                   "\n\t"
        "clr r1"                    "\n\t"    /* avr-gcc's zero register */
        : [acc] "+r"(acc), [n] "+r"(n), [w] "+z"(w), [x] "+x"(in),
          [wl] "=&a"(wl), [wh] "=&a"(wh), [xl] "=&a"(xl), [xh] "=&a"(xh),
          [p] "=&r"(p), [zero] "=&r"(zero)
        :
        : "r0", "memory");
    return acc;
}
#endif

static int32_t neuron(const int16_t *w, const int16_t *b, const int16_t *in, uint8_t n)
{
    int32_t acc = (int32_t)POLICY_READ(*b) << 12;
#ifdef __AVR__
    acc = dot_flash(w, in, n, acc);
#else
    for (uint8_t j = 0; j < n; j++) {
        acc += (int32_t)POLICY_READ(w[j]) * in[j];
    }
#endif
    return (acc + (1L << 11)) >> 12;
}

void policy_act(const policy_net_t *net, const int16_t obs[POLICY_OBS], int16_t action[POLICY_ACT])
{
    int16_t h1[POLICY_H1], h2[POLICY_H2];
    for (uint8_t i = 0; i < POLICY_H1; i++) {
        h1[i] = q12_tanh(neuron(net->w1[i], &net->b1[i], obs, POLICY_OBS));
    }
    for (uint8_t i = 0; i < POLICY_H2; i++) {
        h2[i] = q12_tanh(neuron(net->w2[i], &net->b2[i], h1, POLICY_H1));
    }
    for (uint8_t i = 0; i < POLICY_ACT; i++) {
        action[i] = clip(neuron(net->w3[i], &net->b3[i], h2, POLICY_H2), POLICY_ONE);
    }
}

static uint8_t pwm_clamp(int32_t v, uint8_t pid)
{
    const int32_t lo = pid < POLICY_PWM_FLOOR ? pid : (int32_t)POLICY_PWM_FLOOR;
    const int32_t hi = (int32_t)POLICY_PWM_MAX;
    return (uint8_t)(v < lo ? lo : v > hi ? hi : v);
}

void policy_pwm(const int16_t action[POLICY_ACT], uint8_t pid_left, uint8_t pid_right,
                uint8_t *left, uint8_t *right)
{
    /* In units of 1 / POLICY_ONE: d = speed * SPEED_MAX, u = steer * STEER_MAX. */
    int32_t d = (int32_t)action[0] * (int32_t)POLICY_SPEED_MAX;
    int32_t u = (int32_t)action[1] * (int32_t)POLICY_STEER_MAX;
    *left = pwm_clamp((int32_t)pid_left + div_round(d - u, POLICY_ONE), pid_left);
    *right = pwm_clamp((int32_t)pid_right + div_round(d + u, POLICY_ONE), pid_right);
}
