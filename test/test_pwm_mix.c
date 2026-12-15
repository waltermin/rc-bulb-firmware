// test_pwm_mix.c — host unit tests for the mixer's power budget, built against the
// Athom variant (five direct strings with a VARIANT_POWER_BUDGET_W).
//   cd test && make        # runs this plus the other host tests

#include <math.h>
#include <stdio.h>

#include "pwm_mix.h"

static int g_fail = 0;

#define CHECK(cond)                                                        \
    do {                                                                   \
        if (!(cond)) {                                                     \
            printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);       \
            g_fail++;                                                      \
        }                                                                  \
    } while (0)

#define N ((int)(sizeof(s_channels) / sizeof(s_channels[0])))
#define NEAR(a, b) (fabsf((a) - (b)) < 1e-4f)

static float watts(const float *out) {
    float w = 0.0f;
    for (int i = 0; i < N; i++) w += s_channels[i].full_watts * out[i];
    return w;
}

// Mix a logical colour and return the duty landing on that colour's channel.
static float duty_of(const float *out, int color) {
    for (int i = 0; i < N; i++) {
        if (s_channels[i].source == color) return out[i];
    }
    return -1.0f;
}

static void test_within_budget_untouched(void) {
    // Full RGB is 4.375 W: under budget, so every duty passes through as given.
    color5_t c = {{1.0f, 1.0f, 1.0f, 0.0f, 0.0f}};
    float out[N];
    pwm_mix(c, s_channels, N, out);
    CHECK(duty_of(out, COLOR_R) == 1.0f);
    CHECK(duty_of(out, COLOR_G) == 1.0f);
    CHECK(duty_of(out, COLOR_B) == 1.0f);
    CHECK(duty_of(out, COLOR_WW) == 0.0f);
    CHECK(duty_of(out, COLOR_CW) == 0.0f);
}

static void test_all_channels_scaled_to_budget(void) {
    // All five at full is over budget: allowed, but scaled so the total is exactly
    // the budget, every channel by the same factor (the colour mix is kept).
    color5_t c = {{1.0f, 1.0f, 1.0f, 1.0f, 1.0f}};
    float out[N];
    pwm_mix(c, s_channels, N, out);
    CHECK(NEAR(watts(out), VARIANT_POWER_BUDGET_W));
    const float k = VARIANT_POWER_BUDGET_W /
        (ATHOM_W_RED + ATHOM_W_GREEN + ATHOM_W_BLUE + ATHOM_W_CW + ATHOM_W_WW);
    for (int i = 0; i < N; i++) CHECK(NEAR(out[i], k));
}

static void test_ratios_kept_when_scaled(void) {
    // RGB + one white over budget: the 2:1 R:G ratio and white share survive.
    color5_t c = {{0.8f, 0.4f, 0.0f, 0.0f, 1.0f}};
    float out[N];
    pwm_mix(c, s_channels, N, out);
    CHECK(NEAR(watts(out), VARIANT_POWER_BUDGET_W));
    CHECK(NEAR(duty_of(out, COLOR_R), 2.0f * duty_of(out, COLOR_G)));
    CHECK(NEAR(duty_of(out, COLOR_CW) * 0.8f, duty_of(out, COLOR_R)));
    CHECK(duty_of(out, COLOR_B) == 0.0f);
}

static void test_lone_whites(void) {
    // The budget covers the hottest string at full: each white alone runs at full
    // (CW lands exactly on the budget and must not be scaled), both together are
    // scaled back to the budget.
    color5_t cw = {{0.0f, 0.0f, 0.0f, 0.0f, 1.0f}};
    color5_t ww = {{0.0f, 0.0f, 0.0f, 1.0f, 0.0f}};
    color5_t both = {{0.0f, 0.0f, 0.0f, 1.0f, 1.0f}};
    float out[N];
    pwm_mix(cw, s_channels, N, out);
    CHECK(duty_of(out, COLOR_CW) == 1.0f);
    pwm_mix(ww, s_channels, N, out);
    CHECK(duty_of(out, COLOR_WW) == 1.0f);
    pwm_mix(both, s_channels, N, out);
    CHECK(NEAR(watts(out), VARIANT_POWER_BUDGET_W));
    CHECK(NEAR(duty_of(out, COLOR_CW), duty_of(out, COLOR_WW)));
}

static void test_driver_inputs_not_scaled(void) {
    // pwm_power_limit counts and scales LED strings only; a driver-IC input in the
    // table (a CCT position) is neither budgeted nor changed.
    const pwm_channel_t mixed[] = {
        {0, COLOR_R, CH_ROLE_DIRECT, 10, 0.0f, false, false, 10.0f},
        {1, 0,       CH_ROLE_CCT,    8,  0.0f, true,  true,  100.0f},
    };
    float out[2] = {1.0f, 0.7f};
    float k = pwm_power_limit(out, mixed, 2, 5.0f);
    CHECK(NEAR(k, 0.5f));
    CHECK(NEAR(out[0], 0.5f));
    CHECK(out[1] == 0.7f);
}

int main(void) {
    test_within_budget_untouched();
    test_all_channels_scaled_to_budget();
    test_ratios_kept_when_scaled();
    test_lone_whites();
    test_driver_inputs_not_scaled();
    if (g_fail) {
        printf("test_pwm_mix: %d failure(s)\n", g_fail);
        return 1;
    }
    printf("test_pwm_mix: all passed\n");
    return 0;
}
