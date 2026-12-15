// test_pwm_mix.c — host unit tests for the mixer's power budget. The limiter is
// tested against small local channel tables, so the cases hold whatever the Athom
// calibration says; one case checks that pwm_mix applies the variant's budget.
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

#define NEAR(a, b) (fabsf((a) - (b)) < 1e-4f)

static float watts(const float *out, const pwm_channel_t *ch, int n) {
    float w = 0.0f;
    for (int i = 0; i < n; i++) w += ch[i].full_watts * out[i];
    return w;
}

// Two 4 W strings and one 2 W string, all direct.
static const pwm_channel_t k_three[] = {
    {0, COLOR_R,  CH_ROLE_DIRECT, 10, 0.0f, false, false, 2.0f},
    {1, COLOR_WW, CH_ROLE_DIRECT, 10, 0.0f, false, false, 4.0f},
    {2, COLOR_CW, CH_ROLE_DIRECT, 10, 0.0f, false, false, 4.0f},
};

static void test_under_and_at_budget_untouched(void) {
    // 2 + 4 * 0.5 = 4 W against a 5 W budget, then exactly 5 W: both pass as given.
    float under[3] = {1.0f, 0.5f, 0.0f};
    CHECK(pwm_power_limit(under, k_three, 3, 5.0f) == 1.0f);
    CHECK(under[0] == 1.0f && under[1] == 0.5f && under[2] == 0.0f);

    float at[3] = {0.5f, 1.0f, 0.0f};
    CHECK(pwm_power_limit(at, k_three, 3, 5.0f) == 1.0f);
    CHECK(at[0] == 0.5f && at[1] == 1.0f && at[2] == 0.0f);
}

static void test_over_budget_lands_on_budget(void) {
    // All at full is 10 W against 5 W: one common factor of 0.5 lands on the budget.
    float out[3] = {1.0f, 1.0f, 1.0f};
    float k = pwm_power_limit(out, k_three, 3, 5.0f);
    CHECK(NEAR(k, 0.5f));
    CHECK(NEAR(watts(out, k_three, 3), 5.0f));
    for (int i = 0; i < 3; i++) CHECK(NEAR(out[i], 0.5f));
}

static void test_ratios_kept_when_scaled(void) {
    // 2 * 0.8 + 4 * 0.4 + 4 * 1.0 = 7.2 W against 3.6 W: halved, ratios intact.
    float out[3] = {0.8f, 0.4f, 1.0f};
    pwm_power_limit(out, k_three, 3, 3.6f);
    CHECK(NEAR(watts(out, k_three, 3), 3.6f));
    CHECK(NEAR(out[0], 2.0f * out[1]));
    CHECK(NEAR(out[2], 2.5f * out[1]));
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

static void test_mix_applies_variant_budget(void) {
    // Every channel at full exceeds the Athom budget: pwm_mix itself holds it there.
    const int n = (int)(sizeof(s_channels) / sizeof(s_channels[0]));
    color5_t c = {{1.0f, 1.0f, 1.0f, 1.0f, 1.0f}};
    float out[sizeof(s_channels) / sizeof(s_channels[0])];
    pwm_mix(c, s_channels, n, out);
    CHECK(watts(out, s_channels, n) <= VARIANT_POWER_BUDGET_W + 1e-4f);
    CHECK(NEAR(watts(out, s_channels, n), VARIANT_POWER_BUDGET_W));
}

int main(void) {
    test_under_and_at_budget_untouched();
    test_over_budget_lands_on_budget();
    test_ratios_kept_when_scaled();
    test_driver_inputs_not_scaled();
    test_mix_applies_variant_budget();
    if (g_fail) {
        printf("test_pwm_mix: %d failure(s)\n", g_fail);
        return 1;
    }
    printf("test_pwm_mix: all passed\n");
    return 0;
}
