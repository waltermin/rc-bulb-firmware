// pwm_mix.h -- logical colour (R G B CW WW) -> the variant's physical channels.
#ifndef BULB_PWM_MIX_H
#define BULB_PWM_MIX_H

#include "variant.h"

// `duties` are already curve-mapped and max-power-capped. `out` receives one
// normalised duty per physical channel, in channel-table order. On a variant with
// VARIANT_POWER_BUDGET_W the result is also held to that budget (pwm_power_limit).
void pwm_mix(color5_t duties, const pwm_channel_t *chans, int n, float *out);

// Scale the direct-string duties in `out` by one common factor so that
// sum(full_watts * duty) <= budget_w. Returns the factor applied (1 if within budget).
float pwm_power_limit(float *out, const pwm_channel_t *chans, int n, float budget_w);

#endif  // BULB_PWM_MIX_H
