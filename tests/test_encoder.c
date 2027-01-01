/* tests/test_encoder.c - unit tests for the encoder driver (wraparound + velocity). */
#include "encoder.h"
#include "mock_qei_sync.h"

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
    return fabsf(a - b) < 1e-3f;
}

/* Fresh encoder on TIM3 with the mock counter at 0. */
static TIM_HandleTypeDef s_htim3;

static void setup(Encoder_t* enc) {
    TestQEI_Reset();
    s_htim3.Instance = TIM3;
    (void)Encoder_Init(enc, &s_htim3);
}

static void test_init_zeroes_angle(void) {
    Encoder_t enc;
    setup(&enc);
    CHECK(enc.initialized);
    CHECK(approx_eq(Encoder_GetAngleDeg(&enc), 0.0f));
    CHECK(approx_eq(Encoder_GetVelocityDegS(&enc), 0.0f));
    CHECK(Encoder_GetPositionCounts(&enc) == 0);
}

static void test_quarter_turn_angle(void) {
    Encoder_t enc;
    setup(&enc);

    /* 1024 counts = 1/4 of 4096 = +90 deg */
    TestQEI_SetCount(TIM3, 1024U);
    CHECK(Encoder_Update(&enc, 0.01f) == ENCODER_OK);
    CHECK(approx_eq(Encoder_GetAngleDeg(&enc), 90.0f));
}

static void test_wraparound_backward_gives_negative_angle(void) {
    Encoder_t enc;
    setup(&enc);

    /* Turning backwards from 0: counter wraps 0 -> 65535 ... 65024 (= -512) */
    TestQEI_SetCount(TIM3, 65024U);
    CHECK(Encoder_Update(&enc, 0.01f) == ENCODER_OK);
    CHECK(Encoder_GetPositionCounts(&enc) == -512);
    CHECK(approx_eq(Encoder_GetAngleDeg(&enc), -45.0f));
}

static void test_wraparound_forward_through_65535(void) {
    Encoder_t enc;
    setup(&enc);

    /* Walk forward in 1000-count steps across the 65535 -> 0 boundary.
     * Angle must keep growing smoothly, never jump. */
    uint16_t count = 0U;
    int32_t  expected = 0;
    for (int i = 0; i < 70; ++i) {          /* 70 000 counts > 65 536 */
        count    = (uint16_t)(count + 1000U);
        expected += 1000;
        TestQEI_SetCount(TIM3, count);
        CHECK(Encoder_Update(&enc, 0.01f) == ENCODER_OK);
        CHECK(Encoder_GetPositionCounts(&enc) == expected);
    }
    CHECK(approx_eq(Encoder_GetAngleDeg(&enc), (float)expected * ENCODER_DEG_PER_COUNT));
}

static void test_wraparound_backward_through_zero_repeatedly(void) {
    Encoder_t enc;
    setup(&enc);

    uint16_t count = 0U;
    int32_t  expected = 0;
    for (int i = 0; i < 70; ++i) {
        count    = (uint16_t)(count - 1000U);
        expected -= 1000;
        TestQEI_SetCount(TIM3, count);
        CHECK(Encoder_Update(&enc, 0.01f) == ENCODER_OK);
        CHECK(Encoder_GetPositionCounts(&enc) == expected);
    }
}

static void test_velocity_math(void) {
    Encoder_t enc;
    setup(&enc);

    /* +10 counts in 10 ms: 10 * 0.087890625 deg / 0.01 s = 87.890625 deg/s */
    TestQEI_SetCount(TIM3, 10U);
    CHECK(Encoder_Update(&enc, 0.01f) == ENCODER_OK);
    CHECK(approx_eq(Encoder_GetVelocityDegS(&enc), 87.890625f));

    /* No movement: 0 deg/s */
    CHECK(Encoder_Update(&enc, 0.01f) == ENCODER_OK);
    CHECK(approx_eq(Encoder_GetVelocityDegS(&enc), 0.0f));

    /* Backwards: 10 -> 0 is -10 counts in 20 ms = -43.9453125 deg/s */
    TestQEI_SetCount(TIM3, 0U);
    CHECK(Encoder_Update(&enc, 0.02f) == ENCODER_OK);
    CHECK(approx_eq(Encoder_GetVelocityDegS(&enc), -43.9453125f));

    /* Velocity is correct across the wrap boundary too: 0 -> 65531 = -5 counts */
    TestQEI_SetCount(TIM3, 65531U);
    CHECK(Encoder_Update(&enc, 0.01f) == ENCODER_OK);
    CHECK(approx_eq(Encoder_GetVelocityDegS(&enc), -43.9453125f));
}

static void test_invalid_inputs_leave_state_unchanged(void) {
    Encoder_t enc;
    setup(&enc);

    TestQEI_SetCount(TIM3, 100U);
    CHECK(Encoder_Update(&enc, 0.0f)      == ENCODER_ERR_BAD_DT);
    CHECK(Encoder_Update(&enc, -0.01f)    == ENCODER_ERR_BAD_DT);
    CHECK(Encoder_Update(&enc, NAN)       == ENCODER_ERR_BAD_DT);
    CHECK(Encoder_Update(&enc, INFINITY)  == ENCODER_ERR_BAD_DT);
    CHECK(Encoder_GetPositionCounts(&enc) == 0);   /* nothing consumed */

    /* The next valid call still sees the full 100-count move */
    CHECK(Encoder_Update(&enc, 0.01f) == ENCODER_OK);
    CHECK(Encoder_GetPositionCounts(&enc) == 100);

    /* NULL and uninitialised handling */
    CHECK(Encoder_Update(NULL, 0.01f) == ENCODER_ERR_NULL);
    CHECK(Encoder_Init(NULL, &s_htim3) == ENCODER_ERR_NULL);
    CHECK(approx_eq(Encoder_GetAngleDeg(NULL), 0.0f));
    CHECK(approx_eq(Encoder_GetVelocityDegS(NULL), 0.0f));
    CHECK(Encoder_GetPositionCounts(NULL) == 0);

    Encoder_t bad;
    CHECK(Encoder_Init(&bad, NULL) == ENCODER_ERR_NULL);
    CHECK(!bad.initialized);
    CHECK(Encoder_Update(&bad, 0.01f) == ENCODER_ERR_NOT_INIT);

    TIM_HandleTypeDef no_instance = { .Instance = NULL };
    CHECK(Encoder_Init(&bad, &no_instance) == ENCODER_ERR_NULL);
}

int main(void) {
    RUN_TEST(test_init_zeroes_angle);
    RUN_TEST(test_quarter_turn_angle);
    RUN_TEST(test_wraparound_backward_gives_negative_angle);
    RUN_TEST(test_wraparound_forward_through_65535);
    RUN_TEST(test_wraparound_backward_through_zero_repeatedly);
    RUN_TEST(test_velocity_math);
    RUN_TEST(test_invalid_inputs_leave_state_unchanged);

    if (s_failures != 0) {
        fprintf(stderr, "%d failure(s) across %d test(s)\n", s_failures, s_tests_run);
        return 1;
    }
    printf("OK (%d test groups passed)\n", s_tests_run);
    return 0;
}
