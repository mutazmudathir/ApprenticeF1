#include "ema.h"

#include <math.h>
#include <stdio.h>

#define NEAR(a, b) (fabsf((a) - (b)) < 1e-3f)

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

static void test_first_sample_sets_output(void) {
    Ema_t ema;
    CHECK(Ema_Init(&ema, 0.1f));
    CHECK(NEAR(ema.value, 0.0f));
    CHECK(Ema_Update(&ema, 50.0f));
    CHECK(NEAR(ema.value, 50.0f));
}

static void test_step_response(void) {
    Ema_t ema;
    CHECK(Ema_Init(&ema, 0.5f));
    CHECK(Ema_Update(&ema, 0.0f));
    CHECK(Ema_Update(&ema, 100.0f));
    CHECK(NEAR(ema.value, 50.0f));
    CHECK(Ema_Update(&ema, 100.0f));
    CHECK(NEAR(ema.value, 75.0f));
    CHECK(Ema_Update(&ema, 100.0f));
    CHECK(NEAR(ema.value, 87.5f));
}

static void test_converges_without_overshoot(void) {
    Ema_t ema;
    CHECK(Ema_Init(&ema, 0.1f));
    CHECK(Ema_Update(&ema, 0.0f));
    for (int i = 0; i < 200; ++i) {
        float before = ema.value;
        CHECK(Ema_Update(&ema, 60.0f));
        CHECK(ema.value >= before && ema.value <= 60.001f);
    }
    CHECK(NEAR(ema.value, 60.0f));
}

static void test_smooths_jitter(void) {
    Ema_t ema;
    CHECK(Ema_Init(&ema, 0.1f));
    CHECK(Ema_Update(&ema, 60.0f));
    for (int i = 0; i < 200; ++i) {
        CHECK(Ema_Update(&ema, (i % 2 == 0) ? 80.0f : 40.0f));
        CHECK(fabsf(ema.value - 60.0f) < 3.0f);
    }
}

static void test_reset(void) {
    Ema_t ema;
    CHECK(Ema_Init(&ema, 0.25f));
    CHECK(Ema_Update(&ema, 100.0f));
    Ema_Reset(&ema);
    CHECK(NEAR(ema.value, 0.0f));
    CHECK(NEAR(ema.alpha, 0.25f));
    CHECK(Ema_Update(&ema, -20.0f));
    CHECK(NEAR(ema.value, -20.0f));
}

static void test_invalid_alpha(void) {
    Ema_t ema;
    CHECK(Ema_Init(&ema, 0.5f));
    CHECK(!Ema_Init(NULL, 0.5f));
    CHECK(!Ema_Init(&ema, 0.0f));
    CHECK(!Ema_Init(&ema, -0.1f));
    CHECK(!Ema_Init(&ema, 1.1f));
    CHECK(!Ema_Init(&ema, NAN));
    CHECK(!Ema_Init(&ema, INFINITY));
    CHECK(NEAR(ema.alpha, 0.5f));   /* rejected values change nothing */
    CHECK(Ema_Init(&ema, 1.0f));    /* upper limit is allowed */
}

static void test_invalid_sample(void) {
    Ema_t ema;
    CHECK(Ema_Init(&ema, 0.5f));
    CHECK(Ema_Update(&ema, 10.0f));
    CHECK(!Ema_Update(&ema, NAN));
    CHECK(!Ema_Update(&ema, INFINITY));
    CHECK(!Ema_Update(&ema, -INFINITY));
    CHECK(!Ema_Update(NULL, 1.0f));
    CHECK(NEAR(ema.value, 10.0f));
    CHECK(Ema_Update(&ema, 20.0f)); /* still works afterwards */
    CHECK(NEAR(ema.value, 15.0f));
}

int main(void) {
    RUN_TEST(test_first_sample_sets_output);
    RUN_TEST(test_step_response);
    RUN_TEST(test_converges_without_overshoot);
    RUN_TEST(test_smooths_jitter);
    RUN_TEST(test_reset);
    RUN_TEST(test_invalid_alpha);
    RUN_TEST(test_invalid_sample);

    if (s_failures != 0) {
        fprintf(stderr, "%d failure(s) across %d test(s)\n", s_failures, s_tests_run);
        return 1;
    }
    printf("OK (%d test groups passed)\n", s_tests_run);
    return 0;
}
