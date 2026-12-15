// pwm_output.h — 5-channel LED PWM on a custom, self-contained software engine.
//
// Each channel has its own duty, phase, and period. The engine runs on the Wi-Fi
// WDEV/TSF0 timer (NMI level, 1 us ticks) and compiles the channels into one
// repeatable edge table walked by an IRAM-resident ISR that keeps running through
// OTA flash writes. A static default color shows at boot; real modulation begins
// once the radio (hence the TSF timer) is up — see pwm_output_start_after_radio().
//
// The drive path is: pwm_output_set() runs the duty-response curve + max-power cap
// (levels_to_duties()), then pwm_compile() (in pwm_schedule.c) turns per-channel
// {duty, phase, period} into the edge table. To experiment with duty curves,
// change levels_to_duties(); to experiment with the schedule/edge model, change
// pwm_schedule.c — nothing else needs to move.

#ifndef BULB_PWM_OUTPUT_H
#define BULB_PWM_OUTPUT_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Initialize the PWM engine: configure the channel GPIOs as outputs, build the
// state->GPIO lookup tables, compile the default color, and drive its static level.
// The engine rides the Wi-Fi WDEV/TSF0 timer (for glitch-free, WiFi-priority edge
// timing), which does not tick until the radio is up — so this only shows a static
// color; pwm_output_start_after_radio() begins actual PWM. Call early in app_main.
void pwm_output_init(void);

// Register the WDEV/TSF0 timer interrupt and start real PWM output. Call once, just
// after esp_wifi_start() — the TSF timer this engine rides only runs with the radio.
void pwm_output_start_after_radio(void);

// Set all five channels from normalized levels in [0.0, 1.0] (clamped to range).
// The gamma/perceptual curve, max-power cap, per-channel phase and period are all
// applied internally; the new frame is published to the ISR glitch-free.
void pwm_output_set(float r, float g, float b, float ww, float cw);

// Apply the compile-time / NVS DEFAULT_* color. Idempotent.
void pwm_output_set_default(void);

// Duty resolution, in bits, of the channels a PWM peripheral drives (variant hw_pwm:
// the panel's driver inputs), or 0 if the board has none.
unsigned pwm_output_hw_bits(void);

// Set all five channels from RAW duty cycles: clamped to [0.0, 1.0] ONLY — no
// gamma/perceptual curve and no max-power cap, so values above 0.8 WILL overdrive
// the LEDs. The one exception is a variant power budget (VARIANT_POWER_BUDGET_W,
// pwm_mix.c), which no path bypasses. Each channel also carries its own PWM period
// as a log2(ticks) exponent (clamped to the firmware's supported range). Both arrays
// are indexed by logical color in the fixed order R, G, B, WW, CW. Backs the 0x06
// RawLightUpdate path.
void pwm_output_set_raw(const float duties[5], const uint8_t period_log2[5]);

#ifdef __cplusplus
}
#endif

#endif  // BULB_PWM_OUTPUT_H
