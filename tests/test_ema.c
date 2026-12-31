/* tests/test_ema.c - unit tests for the EMA filter. */
#include "ema.h"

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
    return fabsf(a - b) < 1e-4f;
}

static void test_first_sample_seeds_output(void) {
    Ema_t f;
    CHECK(Ema_Init(&f, 0.2f) == EMA_OK);
    CHECK(approx_eq(Ema_Get(&f), 0.0f));
    CHECK(approx_eq(Ema_Update(&f, 50.0f), 50.0f));   /* no start-up lag */
}

static void test_convergence_to_constant_input(void) {
    Ema_t f;
    CHECK(Ema_Init(&f, 0.1f) == EMA_OK);
    (void)Ema_Update(&f, 0.0f);

    /* Feed 60 deg/s for 200 samples: output must settle at 60 */
    float y = 0.0f;
    for (int i = 0; i < 200; ++i) {
        y = Ema_Update(&f, 60.0f);
    }
    CHECK(fabsf(y - 60.0f) < 0.01f);

    /* Output must rise monotonically and never overshoot */
    Ema_t g;
    CHECK(Ema_Init(&g, 0.3f) == EMA_OK);
    (void)Ema_Update(&g, 0.0f);
    float prev = 0.0f;
    for (int i = 0; i < 50; ++i) {
        float now = Ema_Update(&g, 100.0f);
        CHECK(now >= prev);
        CHECK(now <= 100.0f);
        prev = now;
    }
}

static void test_step_response_matches_formula(void) {
    /* After seeding at 0, a step to 100 gives y_n = 100 * (1 - (1-a)^n) */
    const float alpha = 0.2f;
    Ema_t f;
    CHECK(Ema_Init(&f, alpha) == EMA_OK);
    (void)Ema_Update(&f, 0.0f);

    CHECK(approx_eq(Ema_Update(&f, 100.0f), 20.0f));    /* n = 1 */
    CHECK(approx_eq(Ema_Update(&f, 100.0f), 36.0f));    /* n = 2 */
    CHECK(approx_eq(Ema_Update(&f, 100.0f), 48.8f));    /* n = 3 */

    /* alpha = 1 means "no filtering": output equals input */
    Ema_t raw;
    CHECK(Ema_Init(&raw, 1.0f) == EMA_OK);
    (void)Ema_Update(&raw, 5.0f);
    CHECK(approx_eq(Ema_Update(&raw, -7.0f), -7.0f));
}

static void test_smooths_plus_minus_one_tick_jitter(void) {
    /* Encoder jitter: +/-1 tick at 100 Hz = +/-8.79 deg/s around 60 deg/s */
    const float tick_deg_s = 8.7890625f;
    const float pattern[4] = { 0.0f, 1.0f, 0.0f, -1.0f };
    Ema_t f;
    CHECK(Ema_Init(&f, 0.1f) == EMA_OK);

    float worst = 0.0f;
    for (int i = 0; i < 400; ++i) {
        float raw = 60.0f + pattern[i % 4] * tick_deg_s;
        float y   = Ema_Update(&f, raw);
        if (i > 100 && fabsf(y - 60.0f) > worst) {
            worst = fabsf(y - 60.0f);
        }
    }
    CHECK(worst < 1.5f);   /* raw jitter is 8.79, filtered well below that */
}

static void test_reset(void) {
    Ema_t f;
    CHECK(Ema_Init(&f, 0.5f) == EMA_OK);
    (void)Ema_Update(&f, 10.0f);
    (void)Ema_Update(&f, 20.0f);
    CHECK(approx_eq(Ema_Get(&f), 15.0f));

    Ema_Reset(&f);
    CHECK(approx_eq(Ema_Get(&f), 0.0f));
    CHECK(approx_eq(Ema_Update(&f, -30.0f), -30.0f));   /* re-seeded */
    CHECK(approx_eq(f.alpha, 0.5f));                     /* alpha kept */

    Ema_Reset(NULL);   /* must not crash */
}

static void test_invalid_alpha(void) {
    Ema_t f;
    CHECK(Ema_Init(&f, 0.0f)      == EMA_ERR_BAD_ALPHA);
    CHECK(!f.valid);
    CHECK(approx_eq(Ema_Update(&f, 10.0f), 0.0f));      /* unusable filter */
    CHECK(Ema_Init(&f, -0.5f)     == EMA_ERR_BAD_ALPHA);
    CHECK(Ema_Init(&f, 1.5f)      == EMA_ERR_BAD_ALPHA);
    CHECK(Ema_Init(&f, NAN)       == EMA_ERR_BAD_ALPHA);
    CHECK(Ema_Init(&f, INFINITY)  == EMA_ERR_BAD_ALPHA);
    CHECK(Ema_Init(NULL, 0.5f)    == EMA_ERR_NULL);

    /* SetAlpha rejects bad values and keeps the old one */
    CHECK(Ema_Init(&f, 0.25f) == EMA_OK);
    CHECK(Ema_SetAlpha(&f, 2.0f) == EMA_ERR_BAD_ALPHA);
    CHECK(Ema_SetAlpha(&f, NAN)  == EMA_ERR_BAD_ALPHA);
    CHECK(approx_eq(f.alpha, 0.25f));
    CHECK(Ema_SetAlpha(&f, 0.75f) == EMA_OK);
    CHECK(approx_eq(f.alpha, 0.75f));
    CHECK(Ema_SetAlpha(NULL, 0.5f) == EMA_ERR_NULL);
}

static void test_nan_and_inf_samples_ignored(void) {
    Ema_t f;
    CHECK(Ema_Init(&f, 0.5f) == EMA_OK);
    (void)Ema_Update(&f, 40.0f);

    CHECK(approx_eq(Ema_Update(&f, NAN), 40.0f));
    CHECK(approx_eq(Ema_Update(&f, INFINITY), 40.0f));
    CHECK(approx_eq(Ema_Update(&f, -INFINITY), 40.0f));
    CHECK(isfinite(Ema_Get(&f)));

    /* A NaN as the very first sample must not seed the filter */
    Ema_t g;
    CHECK(Ema_Init(&g, 0.5f) == EMA_OK);
    CHECK(approx_eq(Ema_Update(&g, NAN), 0.0f));
    CHECK(approx_eq(Ema_Update(&g, 12.0f), 12.0f));

    /* NULL safety */
    CHECK(approx_eq(Ema_Update(NULL, 1.0f), 0.0f));
    CHECK(approx_eq(Ema_Get(NULL), 0.0f));
}

int main(void) {
    RUN_TEST(test_first_sample_seeds_output);
    RUN_TEST(test_convergence_to_constant_input);
    RUN_TEST(test_step_response_matches_formula);
    RUN_TEST(test_smooths_plus_minus_one_tick_jitter);
    RUN_TEST(test_reset);
    RUN_TEST(test_invalid_alpha);
    RUN_TEST(test_nan_and_inf_samples_ignored);

    if (s_failures != 0) {
        fprintf(stderr, "%d failure(s) across %d test(s)\n", s_failures, s_tests_run);
        return 1;
    }
    printf("OK (%d test groups passed)\n", s_tests_run);
    return 0;
}
