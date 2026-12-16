/*
 * SERVO SPEED TEST WITH ONBOARD RGB LED AS A CAMERA SYNC MARKER (film at 240 fps)
 * Env: esp32s3_servo_led_test   (autonomous, no serial needed; serial only logs)
 *
 * Servo is NEVER driven outside [SERVO_PULSE_MIN_US, SERVO_PULSE_MAX_US] (steer lock):
 * every output goes through drive(), which clamps and is the only code touching LEDC.
 *
 * Pattern (repeats forever). For each amplitude f in {100%, 50%, 25%} of the lock span:
 *   1. dim-blue LED : servo parks at (centre - f*halfspan), settles SETTLE_MS
 *   2. LED jumps to bright colour at the SAME instant the new pulse is commanded:
 *        100% = RED, 50% = YELLOW, 25% = GREEN  (full brightness  = travelling to the +side)
 *   3. hold HOLD_MS, then step back (colour at 1/4 brightness = travelling back to -side)
 * Speed = angle travelled / (frame where servo stops - frame where LED changes) / 240 fps.
 */
#include <Arduino.h>
#include <Preferences.h>
#include "vehicle_params.h"

#undef RGB_BUILTIN
#define RGB_BUILTIN 48            // onboard WS2812, per pin_solver.py (ONBOARD_WS2812_LED)

#define SERVO_PIN     SERVO_STEER_PWM_PIN
#define PWM_RES       SERVO_PWM_RESOLUTION
#define SETTLE_MS     1200
#define HOLD_MS       1200
#define ROUNDS_PER_AMP 3

// Steer lock = the CALIBRATED values the main firmware saved in NVS (namespace "servo_cfg",
// SERVO_CAL_SAVE): min = neutral+trim-left_span, max = neutral+trim+right_span.
// config-file pulse_min/max are only the fallback if nothing was ever saved.
static float LOCK_MIN_US, LOCK_MAX_US, CENTRE_US, HALF_US;

static void loadLock() {
    Preferences p;
    p.begin("servo_cfg", true);
    float trim = p.getFloat("trim_us", 0.0f);
    float ls = p.getFloat("left_span_us", SERVO_PULSE_NEUTRAL_US - SERVO_PULSE_MIN_US);
    float rs = p.getFloat("right_span_us", SERVO_PULSE_MAX_US - SERVO_PULSE_NEUTRAL_US);
    p.end();
    if (isnan(trim)) trim = 0.0f;
    if (isnan(ls) || ls < 30.0f || ls > 900.0f) ls = SERVO_PULSE_NEUTRAL_US - SERVO_PULSE_MIN_US;
    if (isnan(rs) || rs < 30.0f || rs > 900.0f) rs = SERVO_PULSE_MAX_US - SERVO_PULSE_NEUTRAL_US;
    float c = SERVO_PULSE_NEUTRAL_US + trim;
    LOCK_MIN_US = fmaxf(500.0f, c - ls);
    LOCK_MAX_US = fminf(2500.0f, c + rs);
    CENTRE_US = c;                       // true centre (not midpoint: spans may differ)
    HALF_US = fminf(c - LOCK_MIN_US, LOCK_MAX_US - c);   // symmetric amplitudes stay inside lock
    Serial.printf("NVS trim=%.1f left=%.1f right=%.1f\n", trim, ls, rs);
}

static float curUs = SERVO_PULSE_NEUTRAL_US;

// Single hardware gate: clamps to steer lock, converts us -> LEDC duty.
static void drive(float us) {
    if (us < LOCK_MIN_US) us = LOCK_MIN_US;
    if (us > LOCK_MAX_US) us = LOCK_MAX_US;
    curUs = us;
    const float periodUs = 1000000.0f / (float)SERVO_PWM_FREQ_HZ;
    const uint32_t maxDuty = (1UL << PWM_RES) - 1;
    uint32_t duty = (uint32_t)(us / periodUs * (float)maxDuty + 0.5f);
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWrite(SERVO_PIN, duty);
#else
    ledcWrite(SERVO_PWM_CHANNEL, duty);
#endif
}

static void led(uint8_t r, uint8_t g, uint8_t b) { neopixelWrite(RGB_BUILTIN, r, g, b); }

// LED first (~30 us), then servo: the LED edge marks the command instant.
// Real servo reaction is then delayed 0..3 ms by the next 333 Hz PWM frame (+ servo electronics).
static void step(float us, uint8_t r, uint8_t g, uint8_t b, int amp, const char *dir) {
    uint32_t t = micros();
    led(r, g, b);
    drive(us);
    Serial.printf("STEP t_us=%lu amp=%d%% dir=%s to=%.0fus\n", (unsigned long)t, amp, dir, curUs);
}

void setup() {
    Serial.begin(921600);
    loadLock();
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(SERVO_PIN, SERVO_PWM_FREQ_HZ, PWM_RES);
#else
    ledcSetup(SERVO_PWM_CHANNEL, SERVO_PWM_FREQ_HZ, PWM_RES);
    ledcAttachPin(SERVO_PIN, SERVO_PWM_CHANNEL);
#endif
    drive(CENTRE_US);
    led(0, 0, 8);
    delay(1500);
    Serial.printf("servo_led_test: lock %.0f..%.0f us, centre %.0f us\n", LOCK_MIN_US, LOCK_MAX_US, CENTRE_US);
}

void loop() {
    const int   amps[3]   = {100, 50, 25};
    const uint8_t col[3][3] = {{255, 0, 0}, {255, 160, 0}, {0, 255, 0}};
    for (int a = 0; a < 3; a++) {
        float lo = CENTRE_US - (CENTRE_US - LOCK_MIN_US) * amps[a] / 100.0f;   // 100% = true left lock
        float hi = CENTRE_US + (LOCK_MAX_US - CENTRE_US) * amps[a] / 100.0f;   // 100% = true right lock
        led(0, 0, 8);
        drive(lo);
        delay(SETTLE_MS);
        for (int i = 0; i < ROUNDS_PER_AMP; i++) {
            step(hi, col[a][0], col[a][1], col[a][2], amps[a], "up");
            delay(HOLD_MS);
            step(lo, col[a][0] / 4, col[a][1] / 4, col[a][2] / 4, amps[a], "down");
            delay(HOLD_MS);
        }
    }
}
