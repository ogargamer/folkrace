/*
 * =========================================================================================
 * FOLKRACE — ESP32-S3 HIGH-RATE (333 Hz) DIGITAL SERVO FIRMWARE
 * =========================================================================================
 * Target: ESP32-S3 (ESP32-S3-WROOM-1 / DevKitC-1 N8R8 / N16R8)
 *
 * SERVO SPECIFICATIONS:
 *   - Modulation:       Digital
 *   - Rotational Range: 180°
 *   - Refresh Rate:     333 Hz (Period = 3003.0 µs ≈ 3.0 ms)
 *   - Pulse Width:      boot default = servo.pulse_min/max_us from vehicle_config.json,
 *                       adjustable at runtime with LIM inside the 500-2500 µs hard range
 *   - Neutral Position: servo.pulse_neutral_us from vehicle_config.json (Center / 90°)
 *   - Dead Band:        2 µs
 *   - Control System:   PWM (LEDC Peripheral, 14-bit resolution = 0.183 µs/tick)
 *
 * RECOMMENDED PWM PIN FOR ESP32-S3:
 *   - BEST PIN: GPIO 21 (Matches "FOLKRACE" master SERVO_FRONT_PWM allocation).
 *     Why: Free of internal Octal PSRAM/Flash (GPIO 26-37), no strapping roles,
 *          full push-pull drive (unlike input-only GPIO 46), glitch-free boot,
 *          and physically routed to the outer header.
 *   - Alternatives: GPIO 38, GPIO 47, GPIO 1, GPIO 2.
 *   - NEVER USE ON S3:
 *       * GPIO 22-25: DO NOT EXIST in ESP32-S3 silicon!
 *       * GPIO 26-37: Reserved for Octal Flash & PSRAM (immediate fatal crash).
 *       * GPIO 46: INPUT-ONLY (GPI, lacks output transistors).
 *       * GPIO 48: DevKit onboard WS2812 RGB LED.
 *       * GPIO 43/44: UART0 console TX/RX.
 *       * GPIO 19/20: Native USB D-/D+.
 *
 * SERIAL COMMAND PROTOCOL (921600 Baud, LF / \n terminated):
 *   - P<us>        : Set pulse width in microseconds (e.g. "P1510"), must be within LIM
 *   - PRAW <us>    : Same as P<us> (the main firmware's untrimmed command; the GUI sends this)
 *   - LIM <min> <max> : Set runtime pulse limits (500 <= min < neutral < max <= 2500)
 *   - A<deg>       : Set angle in degrees (e.g. "A90.0", "A0", "A180")
 *   - D or DISABLE : Cut PWM output (0% duty) so servo motor rests without holding torque
 *   - E or ENABLE  : Re-enable PWM output at the last target pulse width
 *   - STATUS       : Query current telemetry / state
 *   - PING         : Responds with "PONG"
 * =========================================================================================
 */

#include <Arduino.h>
#include "vehicle_params.h"
#include "esp_timer.h"

// -----------------------------------------------------------------------------
// Pin and Hardware Configuration (synced from brain/vehicle_config.json)
// -----------------------------------------------------------------------------
#define SERVO_PIN         SERVO_STEER_PWM_PIN
#define PWM_FREQ_HZ       SERVO_PWM_FREQ_HZ
#define PWM_CHANNEL       SERVO_PWM_CHANNEL
#define PWM_RESOLUTION    SERVO_PWM_RESOLUTION

// Servo Mechanical & Electrical Limits
// Boot defaults come from vehicle_config.json; LIM changes them at runtime (not saved).
#define PULSE_NEUTRAL_US  ((uint16_t)SERVO_PULSE_NEUTRAL_US)
#define PULSE_HARD_MIN_US 500       // Servo's absolute electrical range
#define PULSE_HARD_MAX_US 2500
#define LIMIT_MIN_GAP_US  10        // min/max must stay this far from neutral
#define DEAD_BAND_US      2         // Minimum movement threshold

uint16_t pulseMinUs = (uint16_t)SERVO_PULSE_MIN_US;
uint16_t pulseMaxUs = (uint16_t)SERVO_PULSE_MAX_US;
#define PULSE_MIN_US      pulseMinUs
#define PULSE_MAX_US      pulseMaxUs

// Math Constants for LEDC PWM
// At 333 Hz, period = 1,000,000 / 333 = 3003.003 us
const float PWM_PERIOD_US = 1000000.0f / (float)PWM_FREQ_HZ;
const uint32_t PWM_MAX_DUTY = (1UL << PWM_RESOLUTION) - 1; // 16383

// -----------------------------------------------------------------------------
// Global State Variables
// -----------------------------------------------------------------------------
volatile uint16_t currentPulseUs = PULSE_NEUTRAL_US;
volatile float currentAngleDeg = 90.0f;
volatile bool isPwmEnabled = true;

// Measured output (edge ISR on the LEDC pin): what the pin REALLY emits, not what was asked for.
volatile uint32_t edgeRiseUs = 0;
volatile uint32_t measHighUs = 0;
volatile uint32_t measPeriodUs = 0;
volatile uint32_t lastEdgeUs = 0;

void IRAM_ATTR onServoPinEdge() {
    uint32_t now = (uint32_t)esp_timer_get_time();
    if (gpio_get_level((gpio_num_t)SERVO_PIN)) {
        measPeriodUs = now - edgeRiseUs;
        edgeRiseUs = now;
    } else {
        measHighUs = now - edgeRiseUs;
    }
    lastEdgeUs = now;
}

// -----------------------------------------------------------------------------
// Helper: Map Angle (0-180°) to Pulse Width (min..max µs with neutral at 90°)
// -----------------------------------------------------------------------------
uint16_t angleToPulseUs(float angleDeg) {
    if (angleDeg < 0.0f) angleDeg = 0.0f;
    if (angleDeg > 180.0f) angleDeg = 180.0f;

    // Piecewise linear mapping respecting the exact neutral pulse at 90°
    if (angleDeg <= 90.0f) {
        return (uint16_t)(PULSE_MIN_US + (angleDeg / 90.0f) * (PULSE_NEUTRAL_US - PULSE_MIN_US) + 0.5f);
    } else {
        return (uint16_t)(PULSE_NEUTRAL_US + ((angleDeg - 90.0f) / 90.0f) * (PULSE_MAX_US - PULSE_NEUTRAL_US) + 0.5f);
    }
}

// -----------------------------------------------------------------------------
// Helper: Map Pulse Width (min..max µs) back to Angle (0-180°)
// -----------------------------------------------------------------------------
float pulseUsToAngle(uint16_t pulseUs) {
    if (pulseUs <= PULSE_NEUTRAL_US) {
        if (pulseUs < PULSE_MIN_US) pulseUs = PULSE_MIN_US;
        return ((float)(pulseUs - PULSE_MIN_US) / (float)(PULSE_NEUTRAL_US - PULSE_MIN_US)) * 90.0f;
    } else {
        if (pulseUs > PULSE_MAX_US) pulseUs = PULSE_MAX_US;
        return 90.0f + ((float)(pulseUs - PULSE_NEUTRAL_US) / (float)(PULSE_MAX_US - PULSE_NEUTRAL_US)) * 90.0f;
    }
}

// -----------------------------------------------------------------------------
// Hardware PWM Output Control
// -----------------------------------------------------------------------------
void writeHardwarePwm(uint16_t pulseUs) {
    if (!isPwmEnabled) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
        ledcWrite(SERVO_PIN, 0);
#else
        ledcWrite(PWM_CHANNEL, 0);
#endif
        return;
    }

    if (pulseUs < PULSE_MIN_US) pulseUs = PULSE_MIN_US;
    if (pulseUs > PULSE_MAX_US) pulseUs = PULSE_MAX_US;

    // Calculate duty cycle: duty = (pulse_us / period_us) * MAX_DUTY
    uint32_t duty = (uint32_t)(((float)pulseUs / PWM_PERIOD_US) * (float)PWM_MAX_DUTY + 0.5f);
    if (duty > PWM_MAX_DUTY) duty = PWM_MAX_DUTY;

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWrite(SERVO_PIN, duty);
#else
    ledcWrite(PWM_CHANNEL, duty);
#endif
}

void setPulseWidth(uint16_t pulseUs) {
    if (pulseUs < PULSE_MIN_US) pulseUs = PULSE_MIN_US;
    if (pulseUs > PULSE_MAX_US) pulseUs = PULSE_MAX_US;

    currentPulseUs = pulseUs;
    currentAngleDeg = pulseUsToAngle(pulseUs);
    writeHardwarePwm(currentPulseUs);
}

void setAngle(float angleDeg) {
    if (angleDeg < 0.0f) angleDeg = 0.0f;
    if (angleDeg > 180.0f) angleDeg = 180.0f;

    currentAngleDeg = angleDeg;
    currentPulseUs = angleToPulseUs(angleDeg);
    writeHardwarePwm(currentPulseUs);
}

void setPwmEnabled(bool enable) {
    isPwmEnabled = enable;
    if (isPwmEnabled) {
        writeHardwarePwm(currentPulseUs);
    } else {
        writeHardwarePwm(0);
    }
}

// -----------------------------------------------------------------------------
// Telemetry & Feedback
// -----------------------------------------------------------------------------
void sendTelemetry() {
    Serial.print("{\"pin\":");
    Serial.print(SERVO_PIN);
    Serial.print(",\"pulse_us\":");
    Serial.print(currentPulseUs);
    Serial.print(",\"angle\":");
    Serial.print(currentAngleDeg, 2);
    Serial.print(",\"freq_hz\":");
    Serial.print(PWM_FREQ_HZ);
    Serial.print(",\"period_us\":");
    Serial.print(PWM_PERIOD_US, 1);
    Serial.print(",\"enabled\":");
    Serial.print(isPwmEnabled ? "true" : "false");
    Serial.print(",\"min_us\":");
    Serial.print(pulseMinUs);
    Serial.print(",\"neutral_us\":");
    Serial.print(PULSE_NEUTRAL_US);
    Serial.print(",\"max_us\":");
    Serial.print(pulseMaxUs);

    // Hardware readback: the pulse/period seen on the pin.
    // Only valid while the PWM is running (edges seen within the last 50 ms).
    uint32_t hi, per, age;
    noInterrupts();
    hi = measHighUs; per = measPeriodUs;
    age = (uint32_t)esp_timer_get_time() - lastEdgeUs;
    interrupts();
    bool live = isPwmEnabled && age < 50000;
    Serial.print(",\"meas_pulse_us\":");
    if (live) Serial.print(hi); else Serial.print("null");
    Serial.print(",\"meas_period_us\":");
    if (live) Serial.print(per); else Serial.print("null");
    Serial.println("}");
}

// -----------------------------------------------------------------------------
// Command Parser
// -----------------------------------------------------------------------------
void processCommand(String line) {
    line.trim();
    if (line.length() == 0) return;

    if (line.equalsIgnoreCase("PING")) {
        Serial.println("PONG");
    }
    else if (line.equalsIgnoreCase("STATUS")) {
        sendTelemetry();
    }
    else if (line.equalsIgnoreCase("D") || line.equalsIgnoreCase("DISABLE")) {
        setPwmEnabled(false);
        sendTelemetry();
    }
    else if (line.equalsIgnoreCase("E") || line.equalsIgnoreCase("ENABLE")) {
        setPwmEnabled(true);
        sendTelemetry();
    }
    else if (line.length() >= 3 && line.substring(0, 3).equalsIgnoreCase("LIM")) {
        // Runtime pulse limits, e.g. "LIM 500 2500"
        long lo = 0, hi = 0;
        if (sscanf(line.c_str() + 3, " %ld %ld", &lo, &hi) != 2) {
            Serial.println("{\"error\":\"Usage: LIM <min_us> <max_us>\"}");
        } else if (lo < PULSE_HARD_MIN_US || hi > PULSE_HARD_MAX_US ||
                   lo > (long)PULSE_NEUTRAL_US - LIMIT_MIN_GAP_US ||
                   hi < (long)PULSE_NEUTRAL_US + LIMIT_MIN_GAP_US) {
            Serial.printf("{\"error\":\"LIM out of range: need %d <= min <= %d and %d <= max <= %d, got %ld %ld\"}\n",
                          PULSE_HARD_MIN_US, PULSE_NEUTRAL_US - LIMIT_MIN_GAP_US,
                          PULSE_NEUTRAL_US + LIMIT_MIN_GAP_US, PULSE_HARD_MAX_US, lo, hi);
        } else {
            pulseMinUs = (uint16_t)lo;
            pulseMaxUs = (uint16_t)hi;
            // Re-clamp the held pulse; this only moves the servo if it is outside the new range.
            setPulseWidth(currentPulseUs);
            sendTelemetry();
        }
    }
    else if (line.charAt(0) == 'P' || line.charAt(0) == 'p') {
        // Direct pulse width command, e.g. "P1500" or "PRAW 1500"
        bool raw = line.substring(0, 4).equalsIgnoreCase("PRAW");
        long us = line.substring(raw ? 4 : 1).toInt();
        if (us >= PULSE_MIN_US && us <= PULSE_MAX_US) {
            setPwmEnabled(true);
            setPulseWidth((uint16_t)us);
            sendTelemetry();
        } else {
            Serial.printf("{\"error\":\"Pulse out of bounds (%u-%u us): %ld\"}\n",
                          PULSE_MIN_US, PULSE_MAX_US, us);
        }
    }
    else if (line.charAt(0) == 'A' || line.charAt(0) == 'a') {
        // Angle command, e.g. "A90.0"
        float deg = line.substring(1).toFloat();
        if (deg >= 0.0f && deg <= 180.0f) {
            setPwmEnabled(true);
            setAngle(deg);
            sendTelemetry();
        } else {
            Serial.print("{\"error\":\"Angle out of bounds (0-180 deg): ");
            Serial.print(deg);
            Serial.println("\"}");
        }
    }
    else {
        Serial.print("{\"error\":\"Unknown command: ");
        Serial.print(line);
        Serial.println("\"}");
    }
}

// -----------------------------------------------------------------------------
// Setup & Loop
// -----------------------------------------------------------------------------
void setup() {
    Serial.begin(921600);
    delay(500);

    Serial.println("\n--- ESP32-S3 333Hz Digital Servo Controller Initialized ---");
    Serial.printf("Config: Pin=%d, Freq=%dHz, Resolution=%d bits (0-%d)\n",
                  SERVO_PIN, PWM_FREQ_HZ, PWM_RESOLUTION, PWM_MAX_DUTY);
    Serial.printf("Limits: Min=%d us (0°), Neutral=%d us (90°), Max=%d us (180°)\n",
                  PULSE_MIN_US, PULSE_NEUTRAL_US, PULSE_MAX_US);

    // Initialize LEDC Hardware Timer & Channel
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    // Arduino ESP32 Core v3.0+ API
    ledcAttach(SERVO_PIN, PWM_FREQ_HZ, PWM_RESOLUTION);
#else
    // Arduino ESP32 Core v2.x API
    ledcSetup(PWM_CHANNEL, PWM_FREQ_HZ, PWM_RESOLUTION);
    ledcAttachPin(SERVO_PIN, PWM_CHANNEL);
#endif

    // Edge capture on the LEDC output (core enables pin input for peripheral outputs)
    attachInterrupt(digitalPinToInterrupt(SERVO_PIN), onServoPinEdge, CHANGE);

    // Move to the neutral position immediately
    setPulseWidth(PULSE_NEUTRAL_US);
    sendTelemetry();
}

void loop() {
    static String rxBuffer = "";

    while (Serial.available()) {
        char c = (char)Serial.read();
        if (c == '\n' || c == '\r') {
            if (rxBuffer.length() > 0) {
                processCommand(rxBuffer);
                rxBuffer = "";
            }
        } else {
            if (rxBuffer.length() < 64) {
                rxBuffer += c;
            }
        }
    }
}
