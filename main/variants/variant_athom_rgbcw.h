// variant_athom_rgbcw.h -- Athom / IoTorero 12 W RGBCW E27 bulb (ESP32-C3).
//
// Five direct LED strings, like the Kauf bulb. Pins from Athom's own ESPHome config
// for the 12 W bulb (athom-tech/esp32-configs athom-rgbcw-light.yaml), matching the
// Tasmota template for the LB01-12W-E27. Athom's other bulb file
// (athom-rgbcw-bulb.yaml) has R3 G4 B5 CW6 WW7: if colours come out swapped, that
// is the board you have. All five pins are in the C3's safe set (clear of the SPI
// flash 11-17, USB 18/19 and UART0 20/21); GPIO3..7 are not strapping pins.
//
// POWER. The stock firmware never lets RGB and white run together
// (color_interlock) and never lets both whites run at full together
// (constant_brightness); Athom warns the bulb is damaged otherwise. That is a power
// limit expressed as exclusions. Instead, this variant declares each channel's
// full-duty draw and a total budget; pwm_mix.c scales every channel down by one
// common factor whenever the sum would exceed it (colour kept, brightness lost).
// That allows any channel mix, including all five at once.
//
// Draw, from wall readings on this bulb (Dec 2026, plug-in meter; 0.6 W with LEDs
// off subtracted). The colour strings are linear in duty and match a full-duty draw
// of R 1.125 W, G 1.75 W, B 1.5 W. The white strings are NOT linear. They follow a
// straight line up to about 0.9 duty, then climb steeply (the WW slot: 0.80 / 0.90 /
// 0.95 / 1.00 duty drew 6.2 / 6.9 / 7.8 / 8.8 W). One likely cause is the driver
// holding current through the short off-time of a ~1 kHz PWM period (51 us at 0.95).
//
// The limiter's model is linear, so each white is modelled by a straight line that
// lies on or above its convex curve everywhere: it never under-predicts. WW: through
// its full-duty reading, 8.8 W. CW was measured only up to 0.95 (8.8 W, 13 % above
// WW's 7.8 W there); WW's last step, 0.95 -> 1.00, added 13 %, so CW at full is
// estimated at 8.8 * 8.8 / 7.8 = 9.93 W and modelled as 10.0 W. That line passes
// above every CW reading (9.5 W modelled at 0.95). Below about 0.9 duty the model
// over-predicts by up to 25 %, so mixes land under the budget (all five at 255 read
// 8.8 W at the wall against a modelled 9.4 under the earlier 8.8 W budget).
//
// The budget: the bulb's 12 W rating at the wall, less the 0.6 W the bulb draws
// with LEDs off, so 11.4 W of LED power. At the earlier 10.0 W budget the bulb
// measured 10 W at the wall with each white alone at full and with all five at full
// (the model over-predicts mixes), and ran warm but comfortable to hold. No lone
// channel reaches this budget; it only lets mixes run brighter.

#ifndef BULB_VARIANT_ATHOM_RGBCW_H
#define BULB_VARIANT_ATHOM_RGBCW_H

#include "config.h"

#define ATHOM_GPIO_RED   6
#define ATHOM_GPIO_GREEN 7
#define ATHOM_GPIO_BLUE  5
#define ATHOM_GPIO_CW    3
#define ATHOM_GPIO_WW    4

// Full-duty draw per channel, watts, as the limiter models it (see above).
#define ATHOM_W_RED   1.125f
#define ATHOM_W_GREEN 1.75f
#define ATHOM_W_BLUE  1.5f
#define ATHOM_W_CW    10.0f
#define ATHOM_W_WW    8.8f

// Total LED budget, watts: applied to EVERY drive path, the raw 0x06 one included.
#define VARIANT_POWER_BUDGET_W 11.4f

// The budget is what protects this board, so level 255 means full duty (the
// default 0.80 cap, PWM_MAX_POWER, would only cost brightness here).
#define VARIANT_MAX_POWER 1.0f

static const pwm_channel_t s_channels[] = {
    { ATHOM_GPIO_CW,    COLOR_CW, CH_ROLE_DIRECT, PWM_PERIOD_LOG2_CW,    PWM_PHASE_CW,    false, false, ATHOM_W_CW    },
    { ATHOM_GPIO_RED,   COLOR_R,  CH_ROLE_DIRECT, PWM_PERIOD_LOG2_RED,   PWM_PHASE_RED,   false, false, ATHOM_W_RED   },
    { ATHOM_GPIO_GREEN, COLOR_G,  CH_ROLE_DIRECT, PWM_PERIOD_LOG2_GREEN, PWM_PHASE_GREEN, false, false, ATHOM_W_GREEN },
    { ATHOM_GPIO_BLUE,  COLOR_B,  CH_ROLE_DIRECT, PWM_PERIOD_LOG2_BLUE,  PWM_PHASE_BLUE,  false, false, ATHOM_W_BLUE  },
    { ATHOM_GPIO_WW,    COLOR_WW, CH_ROLE_DIRECT, PWM_PERIOD_LOG2_WW,    PWM_PHASE_WW,    false, false, ATHOM_W_WW    },
};

#define PWM_VARIANT_NAME "athom_rgbcw"

#endif  // BULB_VARIANT_ATHOM_RGBCW_H
