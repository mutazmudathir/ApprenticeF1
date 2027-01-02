#include "pid.h"

#include <math.h>
#include <stdio.h>

#define DT_S       0.01f
#define NEAR(a, b) (fabsf((a) - (b)) < 1e-4f)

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

static PID_Config_t make_config(float kp, float ki, float kd) {
    return (PID_Config_t){ .kp = kp, .ki = ki, .kd = kd, .out_min = -1.0f, .out_max = 1.0f };
}

static void test_sign_direction(void) {
    PID_Config_t cfg = make_config(0.01f, 0.0f, 0.002f);
    PID_State_t  st;
    PID_Reset(&st);
    CHECK(PID_Update(&cfg, &st, 45.0f, 0.0f, 0.0f, DT_S));
    CHECK(NEAR(st.output, 0.45f));    /* below the target: push up */
    CHECK(PID_Update(&cfg, &st, -45.0f, 0.0f, 0.0f, DT_S));
    CHECK(NEAR(st.output, -0.45f));   /* above the target: push down */
    CHECK(PID_Update(&cfg, &st, 0.0f, 0.0f, 100.0f, DT_S));
    CHECK(NEAR(st.output, -0.2f));    /* moving up: d brakes */
}

static void test_integral_removes_error(void) {
    PID_Config_t cfg = make_config(0.0f, 0.1f, 0.0f);
    PID_State_t  st;
    PID_Reset(&st);
    for (int k = 0; k < 100; ++k) {
        CHECK(PID_Update(&cfg, &st, 2.0f, 0.0f, 0.0f, DT_S));
    }
    CHECK(NEAR(st.i, 0.2f));          /* 0.1 * 2 deg * 1 s */
    CHECK(PID_Update(&cfg, &st, 0.0f, 0.0f, 0.0f, DT_S));
    CHECK(NEAR(st.output, 0.2f));     /* no error: i holds its value */
}

static void test_no_derivative_kick(void) {
    PID_Config_t cfg = make_config(0.001f, 0.0f, 0.01f);
    PID_State_t  st;
    PID_Reset(&st);
    CHECK(PID_Update(&cfg, &st, 0.0f, 0.0f, 0.0f, DT_S));
    CHECK(PID_Update(&cfg, &st, 45.0f, 0.0f, 0.0f, DT_S));
    CHECK(NEAR(st.d, 0.0f));
    CHECK(NEAR(st.output, 0.045f));   /* only p reacts to the step */
}

static void test_output_clamping(void) {
    PID_Config_t cfg = make_config(1.0f, 0.0f, 0.0f);
    PID_State_t  st;
    PID_Reset(&st);
    CHECK(PID_Update(&cfg, &st, 45.0f, 0.0f, 0.0f, DT_S));
    CHECK(NEAR(st.output, 1.0f));
    CHECK(PID_Update(&cfg, &st, -45.0f, 0.0f, 0.0f, DT_S));
    CHECK(NEAR(st.output, -1.0f));
    cfg.out_min = -0.3f;
    cfg.out_max = 0.5f;
    CHECK(PID_Update(&cfg, &st, 45.0f, 0.0f, 0.0f, DT_S));
    CHECK(NEAR(st.output, 0.5f));
    CHECK(PID_Update(&cfg, &st, -45.0f, 0.0f, 0.0f, DT_S));
    CHECK(NEAR(st.output, -0.3f));
}

static void test_anti_windup(void) {
    PID_Config_t cfg = make_config(0.05f, 0.5f, 0.0f);
    PID_State_t  st;

    for (int sign = -1; sign <= 1; sign += 2) {
        float target = 45.0f * (float)sign;
        PID_Reset(&st);
        for (int k = 0; k < 500; ++k) {   /* held back for 5 s while saturated */
            CHECK(PID_Update(&cfg, &st, target, 0.0f, 0.0f, DT_S));
            CHECK(NEAR(st.output, (float)sign));
        }
        CHECK(NEAR(st.i, 0.0f));          /* p alone saturates, so i never grew */

        /* 1 deg past the target: the output must reverse at once */
        CHECK(PID_Update(&cfg, &st, target, target + (float)sign, 0.0f, DT_S));
        CHECK(st.output * (float)sign < 0.0f);
    }
}

static void test_integral_can_unwind(void) {
    PID_Config_t cfg = make_config(0.0f, 1.0f, 0.0f);
    PID_State_t  st;
    PID_Reset(&st);
    for (int k = 0; k < 500; ++k) {
        CHECK(PID_Update(&cfg, &st, 1.0f, 0.0f, 0.0f, DT_S));
        CHECK(st.i <= 1.0f);
    }
    CHECK(st.output > 0.98f);
    CHECK(PID_Update(&cfg, &st, -1.0f, 0.0f, 0.0f, DT_S));
    CHECK(st.output < 0.995f);        /* leaves saturation on the next step */

    /* Saturated by d while past the target: i must still shrink */
    float i_before = st.i;
    cfg.kd         = 0.01f;
    CHECK(PID_Update(&cfg, &st, -1.0f, 0.0f, -100.0f, DT_S));
    CHECK(NEAR(st.output, 1.0f));
    CHECK(st.i < i_before);
}

static void test_invalid_input_changes_nothing(void) {
    PID_Config_t cfg = make_config(0.01f, 0.1f, 0.001f);
    PID_State_t  st;
    PID_Reset(&st);
    CHECK(PID_Update(&cfg, &st, 10.0f, 0.0f, 0.0f, DT_S));
    PID_State_t before = st;

    CHECK(!PID_Update(&cfg, &st, 20.0f, 0.0f, 0.0f, 0.0f));
    CHECK(!PID_Update(&cfg, &st, 20.0f, 0.0f, 0.0f, -DT_S));
    CHECK(!PID_Update(&cfg, &st, 20.0f, 0.0f, 0.0f, NAN));
    CHECK(!PID_Update(&cfg, &st, NAN, 0.0f, 0.0f, DT_S));
    CHECK(!PID_Update(&cfg, &st, 20.0f, INFINITY, 0.0f, DT_S));
    CHECK(!PID_Update(&cfg, &st, 20.0f, 0.0f, NAN, DT_S));
    CHECK(!PID_Update(NULL, &st, 20.0f, 0.0f, 0.0f, DT_S));
    CHECK(!PID_Update(&cfg, NULL, 20.0f, 0.0f, 0.0f, DT_S));
    CHECK(NEAR(st.p, before.p) && NEAR(st.i, before.i));
    CHECK(NEAR(st.d, before.d) && NEAR(st.output, before.output));
}

static void test_config_validation(void) {
    PID_Config_t cfg = make_config(0.0f, 0.0f, 0.0f);
    CHECK(PID_ConfigIsValid(&cfg));
    CHECK(!PID_ConfigIsValid(NULL));
    cfg = make_config(-0.1f, 0.0f, 0.0f);
    CHECK(!PID_ConfigIsValid(&cfg));
    cfg = make_config(0.0f, NAN, 0.0f);
    CHECK(!PID_ConfigIsValid(&cfg));
    cfg         = make_config(0.1f, 0.0f, 0.0f);
    cfg.out_min = 1.0f;
    CHECK(!PID_ConfigIsValid(&cfg));
}

int main(void) {
    RUN_TEST(test_sign_direction);
    RUN_TEST(test_integral_removes_error);
    RUN_TEST(test_no_derivative_kick);
    RUN_TEST(test_output_clamping);
    RUN_TEST(test_anti_windup);
    RUN_TEST(test_integral_can_unwind);
    RUN_TEST(test_invalid_input_changes_nothing);
    RUN_TEST(test_config_validation);

    if (s_failures != 0) {
        fprintf(stderr, "%d failure(s) across %d test(s)\n", s_failures, s_tests_run);
        return 1;
    }
    printf("OK (%d test groups passed)\n", s_tests_run);
    return 0;
}
