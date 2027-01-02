/* tests/test_pid.c - unit tests for the discrete PID controller. */
#include "pid.h"

#include <math.h>
#include <stdio.h>

static int s_tests_run = 0;
static int s_failures  = 0;

#define CHECK(cond)                                                               \
    do {                                                                          \
        if (!(cond)) {                                                            \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);       \
            s_failures++;                                                         \
            return;                                                               \
        }                                                                         \
    } while (0)

#define RUN_TEST(fn)                                                              \
    do {                                                                          \
        s_tests_run++;                                                            \
        fn();                                                                     \
    } while (0)

static int approx_eq(float a, float b) {
    return fabsf(a - b) < 1e-5f;
}

static PID_Config_t gains(float kp, float ki, float kd) {
    PID_Config_t c = PID_ConfigDefault();
    c.kp = kp; c.ki = ki; c.kd = kd;
    return c;
}

static void test_dt_safety(void) {
    PID_Config_t c = gains(0.02f, 0.0f, 0.0f);
    PID_State_t  s;
    PID_Reset(&s);

    float out = PID_Update(&c, &s, 10.0f, 0.0f, 0.01f);   /* 0.02 * 10 = 0.2 */
    CHECK(approx_eq(out, 0.2f));

    /* bad dt / NaN: ignored, previous output returned, state unchanged */
    PID_State_t before = s;
    CHECK(approx_eq(PID_Update(&c, &s, 50.0f, 0.0f, 0.0f), 0.2f));
    CHECK(approx_eq(PID_Update(&c, &s, 50.0f, 0.0f, -0.01f), 0.2f));
    CHECK(approx_eq(PID_Update(&c, &s, 50.0f, 0.0f, NAN), 0.2f));
    CHECK(approx_eq(PID_Update(&c, &s, 50.0f, 0.0f, INFINITY), 0.2f));
    CHECK(approx_eq(PID_Update(&c, &s, NAN, 0.0f, 0.01f), 0.2f));
    CHECK(approx_eq(PID_Update(&c, &s, 50.0f, NAN, 0.01f), 0.2f));
    CHECK(approx_eq(s.integral, before.integral));
    CHECK(approx_eq(s.prev_meas, before.prev_meas));
    CHECK(s.has_prev == before.has_prev);

    /* NULL safety */
    CHECK(approx_eq(PID_Update(NULL, &s, 1.0f, 0.0f, 0.01f), 0.0f));
    CHECK(approx_eq(PID_Update(&c, NULL, 1.0f, 0.0f, 0.01f), 0.0f));
    PID_Reset(NULL);
}

static void test_sign_direction(void) {
    PID_Config_t c = gains(0.05f, 0.5f, 0.0f);
    PID_State_t  s;

    PID_Reset(&s);
    CHECK(PID_Update(&c, &s, 45.0f, 0.0f, 0.01f) > 0.0f);   /* below target -> push up */
    PID_Reset(&s);
    CHECK(PID_Update(&c, &s, -45.0f, 0.0f, 0.01f) < 0.0f);  /* above target -> push down */
    PID_Reset(&s);
    CHECK(approx_eq(PID_Update(&c, &s, 10.0f, 10.0f, 0.01f), 0.0f));  /* on target -> 0 */
}

static void test_zero_derivative_kick_on_setpoint_step(void) {
    PID_Config_t c = gains(0.0f, 0.0f, 0.01f);    /* D only */
    PID_State_t  s;
    PID_Reset(&s);

    (void)PID_Update(&c, &s, 0.0f, 0.0f, 0.01f);
    (void)PID_Update(&c, &s, 0.0f, 0.0f, 0.01f);
    float out = PID_Update(&c, &s, 45.0f, 0.0f, 0.01f);      /* setpoint steps 0 -> 45 */
    CHECK(approx_eq(s.d_term, 0.0f));
    CHECK(approx_eq(out, 0.0f));

    /* D does react to the MEASUREMENT moving, and opposes the motion */
    out = PID_Update(&c, &s, 45.0f, 1.0f, 0.01f);            /* +1 deg in 10 ms = +100 deg/s */
    CHECK(approx_eq(s.d_term, -1.0f));                        /* -0.01 * 100 */
    CHECK(out < 0.0f);
}

static void test_first_call_has_no_derivative(void) {
    PID_Config_t c = gains(0.0f, 0.0f, 1.0f);
    PID_State_t  s;
    PID_Reset(&s);
    CHECK(approx_eq(PID_Update(&c, &s, 0.0f, 30.0f, 0.01f), 0.0f));  /* no history yet */
}

static void test_output_clamping(void) {
    PID_Config_t c = gains(1.0f, 0.0f, 0.0f);
    PID_State_t  s;
    PID_Reset(&s);
    CHECK(approx_eq(PID_Update(&c, &s, 100.0f, 0.0f, 0.01f), 1.0f));
    CHECK(approx_eq(PID_Update(&c, &s, -100.0f, 0.0f, 0.01f), -1.0f));

    c.out_min = -0.3f; c.out_max = 0.5f;                     /* configurable range */
    CHECK(approx_eq(PID_Update(&c, &s, 100.0f, 0.0f, 0.01f), 0.5f));
    CHECK(approx_eq(PID_Update(&c, &s, -100.0f, 0.0f, 0.01f), -0.3f));
}

static void test_integral_removes_steady_error(void) {
    /* I alone: constant 2 deg error, ki 0.5 -> I grows by 0.01 per 10 ms step */
    PID_Config_t c = gains(0.0f, 0.5f, 0.0f);
    PID_State_t  s;
    PID_Reset(&s);
    for (int k = 0; k < 10; ++k) {
        (void)PID_Update(&c, &s, 2.0f, 0.0f, 0.01f);
    }
    CHECK(approx_eq(s.integral, 0.1f));
    CHECK(approx_eq(s.output, 0.1f));

    /* live ki change does not make the output jump */
    c.ki = 5.0f;
    float out = PID_Update(&c, &s, 0.0f, 0.0f, 0.01f);       /* zero error this step */
    CHECK(approx_eq(out, 0.1f));
}

static void test_anti_windup_recovery(void) {
    /* Arm held back far from target for 5 s with the output saturated. */
    PID_Config_t c = gains(0.05f, 1.0f, 0.0f);
    PID_State_t  s;
    PID_Reset(&s);
    for (int k = 0; k < 500; ++k) {
        float out = PID_Update(&c, &s, 45.0f, 0.0f, 0.01f);  /* P alone = 2.25 -> saturated */
        CHECK(approx_eq(out, 1.0f));
    }
    /* Integral must NOT have wound up (a naive PID would have I = 1*45*5 = 225) */
    CHECK(s.integral <= 1.0f + 1e-6f);
    CHECK(s.integral < 0.05f);                 /* it never integrated while saturated */

    /* Released: arm overshoots to 50 deg (error -5). Output must reverse immediately. */
    float out = PID_Update(&c, &s, 45.0f, 50.0f, 0.01f);
    CHECK(out < 0.0f);

    /* Integral is also bounded even with huge ki in the unsaturated region */
    PID_Config_t big = gains(0.0f, 1000.0f, 0.0f);
    PID_Reset(&s);
    for (int k = 0; k < 100; ++k) {
        (void)PID_Update(&big, &s, 10.0f, 0.0f, 0.01f);
    }
    CHECK(s.integral <= big.out_max + 1e-6f);
}

static void test_derivative_filter(void) {
    /* d_alpha = 0.5: a single noisy jump only partly reaches D */
    PID_Config_t c = gains(0.0f, 0.0f, 0.01f);
    c.d_alpha = 0.5f;
    PID_State_t s;
    PID_Reset(&s);
    (void)PID_Update(&c, &s, 0.0f, 0.0f, 0.01f);
    (void)PID_Update(&c, &s, 0.0f, 0.1f, 0.01f);             /* rate 10 deg/s, filtered 5 */
    CHECK(approx_eq(s.d_term, -0.05f));
    (void)PID_Update(&c, &s, 0.0f, 0.1f, 0.01f);             /* rate 0, filtered 2.5 */
    CHECK(approx_eq(s.d_term, -0.025f));
}

static void test_config_validation_and_reset(void) {
    PID_Config_t c = PID_ConfigDefault();
    CHECK(PID_ConfigIsValid(&c));
    CHECK(!PID_ConfigIsValid(NULL));

    PID_Config_t bad = c; bad.kp = -1.0f;          CHECK(!PID_ConfigIsValid(&bad));
    bad = c; bad.ki = NAN;                          CHECK(!PID_ConfigIsValid(&bad));
    bad = c; bad.kd = INFINITY;                     CHECK(!PID_ConfigIsValid(&bad));
    bad = c; bad.out_min = 1.0f; bad.out_max = 1.0f; CHECK(!PID_ConfigIsValid(&bad));
    bad = c; bad.d_alpha = 0.0f;                    CHECK(!PID_ConfigIsValid(&bad));
    bad = c; bad.d_alpha = 1.5f;                    CHECK(!PID_ConfigIsValid(&bad));

    /* invalid config -> output 0 (motor off) */
    PID_State_t s;
    PID_Reset(&s);
    bad = c; bad.kp = -1.0f;
    CHECK(approx_eq(PID_Update(&bad, &s, 45.0f, 0.0f, 0.01f), 0.0f));

    /* reset clears everything */
    PID_Config_t g = gains(0.05f, 1.0f, 0.01f);
    (void)PID_Update(&g, &s, 10.0f, 0.0f, 0.01f);
    (void)PID_Update(&g, &s, 10.0f, 1.0f, 0.01f);
    PID_Reset(&s);
    CHECK(approx_eq(s.integral, 0.0f));
    CHECK(!s.has_prev);
    CHECK(approx_eq(s.output, 0.0f));
}

int main(void) {
    RUN_TEST(test_dt_safety);
    RUN_TEST(test_sign_direction);
    RUN_TEST(test_zero_derivative_kick_on_setpoint_step);
    RUN_TEST(test_first_call_has_no_derivative);
    RUN_TEST(test_output_clamping);
    RUN_TEST(test_integral_removes_steady_error);
    RUN_TEST(test_anti_windup_recovery);
    RUN_TEST(test_derivative_filter);
    RUN_TEST(test_config_validation_and_reset);

    if (s_failures != 0) {
        fprintf(stderr, "%d failure(s) across %d test(s)\n", s_failures, s_tests_run);
        return 1;
    }
    printf("OK (%d test groups passed)\n", s_tests_run);
    return 0;
}
