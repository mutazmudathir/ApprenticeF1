#include "encoder.h"
#include "mock_qei_sync.h"

#include <math.h>
#include <stdio.h>

#define DT_S         0.01f
#define DEG_PER_TICK (360.0f / 4096.0f)
#define NEAR(a, b)   (fabsf((a) - (b)) < 1e-2f)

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

static TIM_HandleTypeDef s_htim = { .Instance = TIM3 };

/* Moves the counter to `count` and runs one update. */
static bool step_to(Encoder_t* enc, uint16_t count) {
    TestQEI_SetCount(TIM3, count);
    return Encoder_Update(enc, DT_S);
}

static void test_init_starts_at_zero(void) {
    Encoder_t enc;
    TestQEI_SetCount(TIM3, 1234U);
    CHECK(Encoder_Init(&enc, &s_htim));
    CHECK(Encoder_Update(&enc, DT_S));
    CHECK(enc.total_ticks == 0);
    CHECK(NEAR(enc.angle_deg, 0.0f));
    CHECK(NEAR(enc.omega_deg_s, 0.0f));
}

static void test_one_revolution(void) {
    Encoder_t enc;
    CHECK(Encoder_Init(&enc, &s_htim));
    CHECK(step_to(&enc, 4096U));
    CHECK(NEAR(enc.angle_deg, 360.0f));
}

static void test_backward_wraparound(void) {
    Encoder_t enc;
    CHECK(Encoder_Init(&enc, &s_htim));
    CHECK(step_to(&enc, 5U));
    CHECK(step_to(&enc, 65530U));   /* 5 -> 0 -> 65535 -> 65530 is -11 ticks */
    CHECK(enc.total_ticks == -6);
    CHECK(NEAR(enc.angle_deg, -6.0f * DEG_PER_TICK));
    CHECK(NEAR(enc.omega_deg_s, -11.0f * DEG_PER_TICK / DT_S));
}

static void test_forward_wraparound(void) {
    Encoder_t enc;
    CHECK(Encoder_Init(&enc, &s_htim));
    CHECK(step_to(&enc, 65530U));
    CHECK(step_to(&enc, 5U));       /* 65530 -> 65535 -> 0 -> 5 is +11 ticks */
    CHECK(enc.total_ticks == 5);
    CHECK(NEAR(enc.omega_deg_s, 11.0f * DEG_PER_TICK / DT_S));
}

static void test_many_wraps_stay_continuous(void) {
    Encoder_t enc;
    uint16_t  count = 0U;
    CHECK(Encoder_Init(&enc, &s_htim));

    for (int i = 0; i < 100; ++i) {
        count = (uint16_t)(count + 4096U);
        CHECK(step_to(&enc, count));
    }
    CHECK(NEAR(enc.angle_deg, 36000.0f));

    for (int i = 0; i < 200; ++i) {
        count = (uint16_t)(count - 4096U);
        CHECK(step_to(&enc, count));
    }
    CHECK(NEAR(enc.angle_deg, -36000.0f));
}

static void test_velocity_uses_dt(void) {
    Encoder_t enc;
    CHECK(Encoder_Init(&enc, &s_htim));
    TestQEI_SetCount(TIM3, 1024U);              /* 90 deg */
    CHECK(Encoder_Update(&enc, 0.5f));
    CHECK(NEAR(enc.omega_deg_s, 180.0f));
    CHECK(Encoder_Update(&enc, 0.5f));          /* no movement */
    CHECK(NEAR(enc.omega_deg_s, 0.0f));
}

static void test_invalid_input(void) {
    Encoder_t enc;
    CHECK(!Encoder_Init(NULL, &s_htim));
    CHECK(!Encoder_Init(&enc, NULL));
    CHECK(!Encoder_Update(NULL, DT_S));

    CHECK(Encoder_Init(&enc, &s_htim));
    TestQEI_SetCount(TIM3, 100U);
    CHECK(!Encoder_Update(&enc, 0.0f));
    CHECK(!Encoder_Update(&enc, -DT_S));
    CHECK(!Encoder_Update(&enc, NAN));
    CHECK(!Encoder_Update(&enc, INFINITY));
    CHECK(enc.total_ticks == 0);

    CHECK(Encoder_Update(&enc, DT_S));          /* movement is not lost */
    CHECK(enc.total_ticks == 100);
}

int main(void) {
    RUN_TEST(test_init_starts_at_zero);
    RUN_TEST(test_one_revolution);
    RUN_TEST(test_backward_wraparound);
    RUN_TEST(test_forward_wraparound);
    RUN_TEST(test_many_wraps_stay_continuous);
    RUN_TEST(test_velocity_uses_dt);
    RUN_TEST(test_invalid_input);

    if (s_failures != 0) {
        fprintf(stderr, "%d failure(s) across %d test(s)\n", s_failures, s_tests_run);
        return 1;
    }
    printf("OK (%d test groups passed)\n", s_tests_run);
    return 0;
}
