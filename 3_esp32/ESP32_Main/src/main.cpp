#include "config.h"
#include "electronic_diff.h"
#include "imu_bno08x.h"
#include "mcu_telemetry_protocol.h"
#include "sensor_fusion.h"
#include "servo_controller.h"
#include "spsc_triple_buffer.h"
#include "stm32_link.h"
#include <Arduino.h>
#include <Preferences.h>
#include <atomic>
#include <esp_cpu.h>
#include <esp_task_wdt.h>
#include <esp_timer.h>

// =============================================================================
// Inter-Core Shared Memory Structures (Allocated in Internal SRAM)
// =============================================================================
struct SharedSensorInputs {
  float target_v;             // Commanded forward velocity (m/s)
  float target_steer_rad;     // Commanded center steering angle (rad)
  float gyro_y;               // IMU body pitch rate (rad/s)
  float gyro_z;               // IMU body yaw rate (rad/s)
  uint32_t gyro_seq;          // Fresh IMU gyro report counter
  uint64_t gyro_timestamp_us; // IMU gyro report timestamp (us)
  float accel_fwd;            // IMU forward linear acceleration (m/s^2)
  float accel_lat;            // IMU lateral acceleration (m/s^2)
  float accel_z;              // IMU vertical linear acceleration (m/s^2)
  float roll_deg;             // IMU Euler roll
  float pitch_deg;            // IMU Euler pitch
  float yaw_deg;              // IMU Euler yaw
  float fl_rpm;               // Front-Left motor actual RPM
  float fr_rpm;               // Front-Right motor actual RPM
  float rl_rpm;               // Rear-Left motor actual RPM
  float rr_rpm;               // Rear-Right motor actual RPM
  bool override_active;       // Manual override flag
  bool fake_data_mode;        // Synthetic benchmark mode
  bool raw_servo_mode;        // Servo driven by raw PRAW pulses (steering calibration)
  bool imu_valid;             // True only when IMU reports are fresh (within 50 ms)
};

struct SharedControlOutputs {
  // Actuator Setpoints
  float fl_target_rpm;
  float fr_target_rpm;
  float rl_target_rpm;
  float rr_target_rpm;
  float steer_rad;
  float steer_deg;
  float driver_steer_deg;
  float servo_pulse_us;

  // Kinematics & States
  float rate_limited_v;
  float v_FL, v_FR, v_RL, v_RR;
  float omega_cmd;
  float scale_factor;
  VehicleSlipState slip_state;
  float yaw_error;

  // Torque Envelope & Rear TV Diagnostics
  float delta_omega_tv;
  float delta_vtrq_tv;
  float vtrq_max_FL;
  float vtrq_max_FR;
  float vtrq_max_RL;
  float vtrq_max_RR;
  float vtrq_ff_FL;
  float vtrq_ff_FR;
  float vtrq_ff_RL;
  float vtrq_ff_RR;
  bool is_countersteering;
  uint8_t wheel_health_mask;
  uint8_t isolated_wheel_mask;
  bool ramp_active;

  // Fused Odometry
  float v_est;
  float v_wheels;
  float yaw_est;
  float total_distance_m;
  float slip_ratio;
  float slip_diff_err;        // raw slip_ratio inputs (see FusionOutputs)
  float slip_axle_disc;
  float slip_accel_mismatch;

  // 400 Hz Real-Time Profiler Metrics
  uint32_t cycle_count;
  float exec_us;
  float exec_us_min;
  float exec_us_max;
  float exec_us_avg;
  float jitter_us;
  uint32_t overrun_count;
};

// Lock-Free Triple Buffers
static SPSCTripleBuffer<SharedSensorInputs> s_sensorInputs;
static SPSCTripleBuffer<SharedControlOutputs> s_controlOutputs;

// Lock-Free SPSC Ring Buffer for 400 Hz Telemetry Samples (Core 1 producer -> Core 0 100 Hz TX)
static_assert(sizeof(Mcu400HzSample) == 28, "Mcu400HzSample must stay 28 bytes packed");
static constexpr uint32_t kMcu400RingSize = 32;  // 80 ms @ 400 Hz (power of 2)
static Mcu400HzSample s_mcu400Ring[kMcu400RingSize];
static std::atomic<uint32_t> s_mcu400Head{0};    // Written only by Core 1
static std::atomic<uint32_t> s_mcu400Tail{0};    // Written only by Core 0

// Core 1 Control Task & Timer Handles
static TaskHandle_t s_controlTaskHandle = nullptr;
static esp_timer_handle_t s_controlTimer = nullptr;

// Peripherals & Subsystems (Instantiated in SRAM)
static ElectronicDifferential4WD s_ediff;
static ServoController s_servo;
// Saturating float -> int16 (NaN -> 0) for scaled telemetry fields.
static inline int16_t clamp_i16(float v) {
  if (!(v == v)) return 0;
  if (v > 32767.0f) return 32767;
  if (v < -32768.0f) return -32768;
  return (int16_t)v;
}

static IMUEncoderFusion s_fusion;
static STM32DualLink s_stm32Link;
static BNO08xIMU s_imu;
#define s_piSerial                                                             \
  Serial // Telemetry & Motion Commands routed directly over USB Serial cable

// Global State
static volatile bool s_fake_data_active =
    false; // Default to live sensors (manual toggle only)
static volatile float s_manual_v = 0.0f;
static volatile float s_manual_steer = 0.0f;
static volatile bool s_manual_override = false;
static volatile bool s_cli_override_active = false;
static volatile bool s_manual_servo_direct = false;
static volatile bool s_manual_servo_raw_abs = false;
static volatile float s_direct_servo_pulse = SERVO_PULSE_NEUTRAL_US;
static volatile float s_servo_trim_us = 0.0f;
static volatile float s_servo_left_span_us = SERVO_PULSE_NEUTRAL_US - SERVO_PULSE_MIN_US;
static volatile float s_servo_right_span_us = SERVO_PULSE_MAX_US - SERVO_PULSE_NEUTRAL_US;
static volatile bool s_estop_latched = false;
static volatile bool s_drive_stopped = true;
static volatile bool s_imu_usb_stream = false;

static constexpr int64_t CORE0_HEARTBEAT_TIMEOUT_US = 150000LL;
static constexpr int64_t AUTO_CMD_TIMEOUT_US = 150000LL;
static constexpr int64_t CLI_DRIVE_TIMEOUT_US = 500000LL;

enum PendingSTM32Op : uint32_t {
  STM32_OP_ENABLE     = (1u << 0),
  STM32_OP_SET_PID    = (1u << 1),
  STM32_OP_SAVE_FLASH = (1u << 2),
  STM32_OP_ENTER_DFU  = (1u << 3),
  STM32_OP_CALIB      = (1u << 4),
  STM32_OP_CALIB_ALL  = (1u << 5),
  STM32_OP_SET_ENC_MAP = (1u << 6),
};

static std::atomic<int64_t> s_core0_heartbeat_us{0};
static std::atomic<int64_t> s_last_binary_cmd_us{0};
static std::atomic<int64_t> s_last_cli_drive_us{0};
static std::atomic<uint32_t> s_stm32_pending_ops{0};
static std::atomic<bool> s_clear_wheel_isolation{false};
static std::atomic<float> s_road_mu{DEFAULT_ROAD_MU};
static bool s_os_mu_manual_override = false;
static float s_pending_pid_kp = 0.1f;
static float s_pending_pid_ki = 1.5f;
static bool s_pending_dfu_front = true;
static bool s_pending_dfu_rear = true;
static uint8_t s_pending_calib_axle = 0;
static int s_pending_calib_motor = 1;
static float s_pending_calib_v = 4.0f;
static float s_pending_calib_all_v[4] = {4.0f, 4.0f, 4.0f, 4.0f};
static std::atomic<int8_t> s_pending_enc_map[2] = {{-1}, {-1}}; // [front, rear]: -1 none, 0 normal, 1 swapped

static inline float servoPulseToAngle(float pulse_us) {
  float eff_center = SERVO_PULSE_NEUTRAL_US + s_servo_trim_us;
  float left_span = fmaxf(30.0f, s_servo_left_span_us);
  float right_span = fmaxf(30.0f, s_servo_right_span_us);
  float eff_min = eff_center - left_span;
  float eff_max = eff_center + right_span;
  if (pulse_us <= eff_center) {
    if (pulse_us < eff_min)
      pulse_us = eff_min;
    return ((pulse_us - eff_min) / left_span) * 90.0f;
  } else {
    if (pulse_us > eff_max)
      pulse_us = eff_max;
    return 90.0f + ((pulse_us - eff_center) / right_span) * 90.0f;
  }
}

static inline float servoAngleToPulse(float angle_deg) {
  if (angle_deg < 0.0f)
    angle_deg = 0.0f;
  if (angle_deg > 180.0f)
    angle_deg = 180.0f;
  // Dial is linear in steering ANGLE (0 = full left, 90 = center, 180 = full
  // right); the per-side linkage curve maps that angle to servo span.
  float left_span = fmaxf(30.0f, s_servo_left_span_us);
  float right_span = fmaxf(30.0f, s_servo_right_span_us);
  if (angle_deg <= 90.0f) {
    float n = (90.0f - angle_deg) / 90.0f;
    return SERVO_PULSE_NEUTRAL_US - s_ediff.steerNormToSpanFrac(n, true) * left_span;
  } else {
    float n = (angle_deg - 90.0f) / 90.0f;
    return SERVO_PULSE_NEUTRAL_US + s_ediff.steerNormToSpanFrac(n, false) * right_span;
  }
}

// Pulse offset from center (us, + = left) -> steering angle (rad, + = left) via linkage curve
static inline float servoOffsetToSteerRad(float left_offset_us) {
  float max_rad = s_ediff.getMaxSteerRad();
  if (left_offset_us >= 0.0f) {
    float s = left_offset_us / fmaxf(30.0f, s_servo_left_span_us);
    return fminf(1.05f, s_ediff.spanFracToSteerNorm(fminf(1.0f, s), true) * max_rad * fmaxf(1.0f, s));
  }
  float s = -left_offset_us / fmaxf(30.0f, s_servo_right_span_us);
  return fmaxf(-1.05f, -s_ediff.spanFracToSteerNorm(fminf(1.0f, s), false) * max_rad * fmaxf(1.0f, s));
}

static void sendServoCurveJson(bool left_side) {
  int count = 0;
  float n[ElectronicDifferential4WD::kServoCurveMaxKnots];
  float s[ElectronicDifferential4WD::kServoCurveMaxKnots];
  s_ediff.getServoCurve(left_side, &count, n, s);
  Serial.print('[');
  for (int i = 0; i < count; ++i) {
    Serial.printf("%s[%.4f,%.4f]", i ? "," : "", n[i], s[i]);
  }
  Serial.print(']');
}

static void sendServoCalibrationJson() {
  float eff_center = SERVO_PULSE_NEUTRAL_US + s_servo_trim_us;
  float eff_min = fmaxf(SERVO_HARD_MIN_US, eff_center - s_servo_left_span_us);
  float eff_max = fminf(SERVO_HARD_MAX_US, eff_center + s_servo_right_span_us);
  float max_steer_deg = s_ediff.getMaxSteerRad() * (180.0f / 3.14159265358979323846f);
  float ack_pct = s_ediff.getAckermannPercent() * 100.0f;
  Serial.printf(
      "{\"servo_cal\":1,\"servo_min_us\":%.1f,\"servo_center_us\":%.1f,"
      "\"servo_max_us\":%.1f,\"servo_trim_us\":%.1f,\"servo_neutral_us\":%.1f,"
      "\"servo_left_span_us\":%.1f,\"servo_right_span_us\":%.1f,"
      "\"max_steer_deg\":%.2f,\"ackermann_pct\":%.1f,\"curve_l\":",
      eff_min, eff_center, eff_max, s_servo_trim_us, SERVO_PULSE_NEUTRAL_US,
      s_servo_left_span_us, s_servo_right_span_us, max_steer_deg, ack_pct);
  sendServoCurveJson(true);
  Serial.print(",\"curve_r\":");
  sendServoCurveJson(false);
  Serial.print("}\n");
}

static void sendServoTelemetry() {
  float cur_pulse =
      s_manual_servo_direct
          ? fmaxf(SERVO_HARD_MIN_US,
                  fminf(SERVO_HARD_MAX_US,
                        s_manual_servo_raw_abs
                            ? s_direct_servo_pulse
                            : (s_direct_servo_pulse + s_servo_trim_us)))
          : s_servo.getCurrentPulseUs();
  float angle = servoPulseToAngle(cur_pulse);
  float period_us = 1000000.0f / (float)SERVO_PWM_FREQ_HZ;
  Serial.printf("{\"pin\":%d,\"pulse_us\":%d,\"angle\":%.2f,\"freq_hz\":%d,"
                "\"period_us\":%.1f,\"enabled\":%s}\n",
                SERVO_STEER_PWM_PIN, (int)cur_pulse, angle,
                (int)SERVO_PWM_FREQ_HZ, period_us,
                s_servo.isEnabled() ? "true" : "false");
}

// Wheel map persistence (L/R swap per axle + per-channel direction), see stm32_link.h
static void saveWheelMapToNvs(uint8_t map) {
  Preferences prefs;
  prefs.begin("wheel_map", false);
  prefs.putUChar("map", map);
  prefs.end();
}

static void printWheelMap() {
  uint8_t map = s_stm32Link.getWheelMap();
  static const char *kWheel[4] = {"FL", "FR", "RL", "RR"};
  static const char *kCh[4] = {"F.M1", "F.M2", "R.M1", "R.M2"};
  Serial.printf(">>> Wheel map 0x%02X: front %s, rear %s |", (unsigned)map,
                (map & WHEEL_MAP_FRONT_SWAP) ? "SWAPPED" : "normal",
                (map & WHEEL_MAP_REAR_SWAP) ? "SWAPPED" : "normal");
  for (int w = 0; w < 4; w++) {
    int ch = s_stm32Link.wheelChannel(w);
    Serial.printf(" %s=%s(%c)", kWheel[w], kCh[ch], (map & WHEEL_MAP_CH_REV(ch)) ? '-' : '+');
  }
  Serial.println();
}

static int parseWheelName(const String &name) {
  if (name.equalsIgnoreCase("FL")) return 0;
  if (name.equalsIgnoreCase("FR")) return 1;
  if (name.equalsIgnoreCase("RL")) return 2;
  if (name.equalsIgnoreCase("RR")) return 3;
  return -1;
}

static int parseAxleName(const String &name) {
  if (name.equalsIgnoreCase("F") || name.equalsIgnoreCase("FRONT") || name == "1") return 1;
  if (name.equalsIgnoreCase("R") || name.equalsIgnoreCase("REAR") || name == "2") return 2;
  return 0;
}

static inline float estimateWheelVtrq(float omega_cmd,
                                      float v_min,
                                      float v_max,
                                      float v_ff,
                                      float omega_meas) {
  if (v_min > v_max) {
    float mid = 0.5f * (v_min + v_max);
    v_min = mid;
    v_max = mid;
  }
  float est = v_ff + 0.10f * (omega_cmd - omega_meas);
  return fmaxf(v_min, fminf(v_max, est));
}

// =============================================================================
// Hardware Timer ISR Callback (Fires periodically every 2500 us / 400 Hz)
// =============================================================================
static void IRAM_ATTR onControlTimerAlarm(void *arg) {
  if (s_controlTaskHandle != nullptr) {
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    vTaskNotifyGiveFromISR(s_controlTaskHandle, &xHigherPriorityTaskWoken);
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
  }
}

// =============================================================================
// CORE 1: Real-Time Deterministic Control Task (400 Hz / Priority 24)
// =============================================================================
static void IRAM_ATTR realTimeControlTask(void *pvParameters) {
  s_controlTaskHandle = xTaskGetCurrentTaskHandle();
  esp_task_wdt_add(nullptr);

  // Start 400 Hz High-Resolution Hardware Timer (2500 microseconds)
  const esp_timer_create_args_t timer_args = {.callback = &onControlTimerAlarm,
                                              .arg = nullptr,
                                              .dispatch_method = ESP_TIMER_TASK,
                                              .name = "ctrl_400hz"};
  ESP_ERROR_CHECK(esp_timer_create(&timer_args, &s_controlTimer));
  ESP_ERROR_CHECK(
      esp_timer_start_periodic(s_controlTimer, CONTROL_LOOP_PERIOD_US));

  uint32_t cycle_counter = 0;
  uint32_t overrun_counter = 0;
  float min_exec_us = 99999.0f;
  float max_exec_us = 0.0f;
  float avg_exec_us = 0.0f;
  int64_t last_tick_time_us = esp_timer_get_time();
  float max_jitter_us = 0.0f;
  static ElectronicDiffOutputs s_prev_diff = {};
  static bool s_prev_diff_valid = false;
  static bool s_front_seen_online = false;
  static bool s_rear_seen_online = false;
  static float s_last_v_est = 0.0f;
  static uint8_t s_isolated_wheel_mask = 0;
  static float s_wheel_anom_s[4] = {0.0f, 0.0f, 0.0f, 0.0f};
  static uint8_t s_enc_bad_ticks[4] = {0, 0, 0, 0};
  static uint8_t s_dis_ticks[4] = {0, 0, 0, 0};
  static uint32_t s_drive_active_ticks = 0;
  static float s_pitch_filt_deg = 0.0f;
  static bool s_pitch_filt_init = false;
  static bool s_ramp_active = false;
  static float s_ramp_hold_s = 0.0f;

  for (;;) {
    // Wait for deterministic hardware timer notification
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    esp_task_wdt_reset();

    int64_t now_us = esp_timer_get_time();
    int64_t period_us = now_us - last_tick_time_us;
    last_tick_time_us = now_us;

    float jitter = fabsf((float)period_us - (float)CONTROL_LOOP_PERIOD_US);
    if (cycle_counter > 50 && jitter > max_jitter_us) {
      max_jitter_us = jitter;
    }

    uint32_t t_start_cycles = esp_cpu_get_ccount();

    if (s_clear_wheel_isolation.exchange(false, std::memory_order_acq_rel)) {
      s_isolated_wheel_mask = 0;
      for (int i = 0; i < 4; i++) {
        s_wheel_anom_s[i] = 0.0f;
        s_enc_bad_ticks[i] = 0;
        s_dis_ticks[i] = 0;
      }
      s_drive_active_ticks = 0;
    }

    // 1. Read latest snapshot from Core 0 via lock-free triple buffer
    s_sensorInputs.updateRead();
    const SharedSensorInputs &inputs = s_sensorInputs.getReadBuffer();

    // 1b. Drain STM32 feedback inside the deterministic task so the UART link
    // is never delayed by IMU SPI waits / USB shell work on Core 0.
    s_stm32Link.update();

    bool front_conn = s_stm32Link.isFrontConnected();
    bool rear_conn = s_stm32Link.isRearConnected();
    if (s_drive_stopped) {
      s_front_seen_online = front_conn;
      s_rear_seen_online = rear_conn;
      s_drive_active_ticks = 0;
      for (int i = 0; i < 4; i++) {
        s_dis_ticks[i] = 0;
        s_wheel_anom_s[i] = 0.0f;
      }
    } else {
      if (front_conn) s_front_seen_online = true;
      if (rear_conn) s_rear_seen_online = true;
      if (s_drive_active_ticks < 100000U) s_drive_active_ticks++;
    }

    int64_t core0_hb = s_core0_heartbeat_us.load(std::memory_order_acquire);
    bool core0_stale = (core0_hb > 0) && ((now_us - core0_hb) > CORE0_HEARTBEAT_TIMEOUT_US);
    bool auto_stale = !inputs.fake_data_mode && inputs.override_active &&
                      !s_cli_override_active &&
                      ((now_us - s_last_binary_cmd_us.load(std::memory_order_acquire)) > AUTO_CMD_TIMEOUT_US);
    bool cli_stale = !s_drive_stopped && (s_cli_override_active || inputs.fake_data_mode) &&
                     ((now_us - s_last_cli_drive_us.load(std::memory_order_acquire)) > CLI_DRIVE_TIMEOUT_US);

    // Build live 4-bit wheel health mask [FL, FR, RL, RR]
    uint8_t wheel_mask = WHEEL_MASK_ALL;
    if (!inputs.fake_data_mode) {

      // Per-wheel (mapped through the L/R swap) driver health
      const bool ch_conn[4]  = {front_conn, front_conn, rear_conn, rear_conn};
      const bool ch_fault[4] = {s_stm32Link.isWheelFault(0), s_stm32Link.isWheelFault(1),
                                s_stm32Link.isWheelFault(2), s_stm32Link.isWheelFault(3)};
      const bool ch_enc[4]   = {s_stm32Link.isWheelEncOk(0), s_stm32Link.isWheelEncOk(1),
                                s_stm32Link.isWheelEncOk(2), s_stm32Link.isWheelEncOk(3)};
      const bool ch_en[4]    = {s_stm32Link.isWheelEnabled(0), s_stm32Link.isWheelEnabled(1),
                                s_stm32Link.isWheelEnabled(2), s_stm32Link.isWheelEnabled(3)};

      const bool cmd_active[4] = {
        s_prev_diff_valid && (fabsf(s_prev_diff.rpm_FL) > 5.0f || s_prev_diff.vtrq_max_FL > 0.25f || s_prev_diff.vtrq_min_FL < -0.25f),
        s_prev_diff_valid && (fabsf(s_prev_diff.rpm_FR) > 5.0f || s_prev_diff.vtrq_max_FR > 0.25f || s_prev_diff.vtrq_min_FR < -0.25f),
        s_prev_diff_valid && (fabsf(s_prev_diff.rpm_RL) > 5.0f || s_prev_diff.vtrq_max_RL > 0.25f || s_prev_diff.vtrq_min_RL < -0.25f),
        s_prev_diff_valid && (fabsf(s_prev_diff.rpm_RR) > 5.0f || s_prev_diff.vtrq_max_RR > 0.25f || s_prev_diff.vtrq_min_RR < -0.25f)
      };

      wheel_mask = 0;
      for (int i = 0; i < 4; i++) {
        uint8_t bit = (uint8_t)(1u << i);
        bool ok = ch_conn[i] && !ch_fault[i] && ((s_isolated_wheel_mask & bit) == 0);

        if (ch_conn[i] && !ch_enc[i]) {
          if (s_enc_bad_ticks[i] < 255) s_enc_bad_ticks[i]++;
          if (s_enc_bad_ticks[i] >= 5) ok = false; // 12.5 ms debounce @ 400 Hz
        } else {
          s_enc_bad_ticks[i] = 0;
        }

        if (!s_drive_stopped && !s_estop_latched && s_drive_active_ticks > 20 &&
            ch_conn[i] && cmd_active[i] && !ch_en[i]) {
          if (s_dis_ticks[i] < 255) s_dis_ticks[i]++;
          if (s_dis_ticks[i] >= 20) ok = false; // 50 ms debounce @ 400 Hz
        } else {
          s_dis_ticks[i] = 0;
        }

        if (ok) wheel_mask |= bit;
      }
    }

    // Working variables
    float target_v;
    float target_steer;
    float gyro_y = 0.0f;
    float gyro_z;
    uint32_t gyro_seq = 0;
    uint64_t gyro_ts_us = 0;
    float accel_fwd;
    float accel_z = 0.0f;
    bool imu_valid = false;
    float fl_rpm, fr_rpm, rl_rpm, rr_rpm;

    if (inputs.fake_data_mode) {
      // -----------------------------------------------------------------
      // SYNTHETIC BENCHMARK SIGNAL GENERATOR (Fake Data Mode)
      // -----------------------------------------------------------------
      imu_valid = true;
      float t_sec = (float)cycle_counter * CONTROL_LOOP_DT_S;
      target_v = 1.5f + 3.0f * sinf(t_sec * 0.5f);
      target_steer = 0.45f * sinf(t_sec * 1.2f);
      float clean_omega = (target_v * tanf(target_steer)) / VEHICLE_WHEELBASE_M;
      gyro_z = clean_omega + 0.03f * sinf(t_sec * 10.0f);
      gyro_seq = cycle_counter + 1U;
      gyro_ts_us = (uint64_t)now_us;
      accel_fwd =
          (3.0f * 0.5f * cosf(t_sec * 0.5f)) + 0.1f * sinf(t_sec * 15.0f);

      float rad_to_rpm = 60.0f / (2.0f * 3.14159265f);
      float sim_rpm = (target_v / VEHICLE_WHEEL_RADIUS_M) * rad_to_rpm *
                      (VEHICLE_MOTOR_DIR);
      fl_rpm = sim_rpm;
      fr_rpm = sim_rpm;
      rl_rpm = sim_rpm;
      rr_rpm = sim_rpm;
      s_ramp_active = false;
    } else {
      // Live Sensor Inputs from Core 0
      target_v = inputs.override_active ? inputs.target_v : 0.0f;
      target_steer =
          inputs.override_active ? inputs.target_steer_rad : 0.0f;
      imu_valid = inputs.imu_valid;
      if (imu_valid && inputs.gyro_timestamp_us > 0ULL &&
          (uint64_t)now_us > inputs.gyro_timestamp_us &&
          (((uint64_t)now_us - inputs.gyro_timestamp_us) > BNO08xIMU::DEFAULT_STALE_TIMEOUT_US)) {
        imu_valid = false;
      }
      gyro_y = imu_valid ? inputs.gyro_y : 0.0f;
      gyro_z = imu_valid ? inputs.gyro_z : 0.0f;
      gyro_seq = imu_valid ? inputs.gyro_seq : 0U;
      gyro_ts_us = imu_valid ? inputs.gyro_timestamp_us : 0ULL;
      accel_fwd = imu_valid ? inputs.accel_fwd : 0.0f;
      accel_z = imu_valid ? inputs.accel_z : 0.0f;
      fl_rpm = s_stm32Link.getFL_RPM(); // mapped + signed (+ = chassis forward)
      fr_rpm = s_stm32Link.getFR_RPM();
      rl_rpm = s_stm32Link.getRL_RPM();
      rr_rpm = s_stm32Link.getRR_RPM();

      // Uniform Hardware Ramp Speed Governor (thresholds & limit synced from brain/vehicle_config.json)
      constexpr float kPitchLpfTauS = 0.050f;
      constexpr float kPitchAlpha = CONTROL_LOOP_DT_S / (kPitchLpfTauS + CONTROL_LOOP_DT_S);
      const float pitch_in_deg = imu_valid ? inputs.pitch_deg : 0.0f;

      if (!s_pitch_filt_init) {
        s_pitch_filt_deg = pitch_in_deg;
        s_pitch_filt_init = true;
      } else {
        s_pitch_filt_deg += kPitchAlpha * (pitch_in_deg - s_pitch_filt_deg);
      }

      float abs_pitch_deg = fabsf(s_pitch_filt_deg);
      if (abs_pitch_deg >= RAMP_ENTER_PITCH_DEG) {
        s_ramp_active = true;
        s_ramp_hold_s = RAMP_HOLD_TIME_S;
      } else if (s_ramp_active) {
        if (abs_pitch_deg >= RAMP_EXIT_PITCH_DEG) {
          // Stay continuously armed while above exit hysteresis floor so a brief dip gets the full hold window
          s_ramp_hold_s = RAMP_HOLD_TIME_S;
        } else if (s_ramp_hold_s > 0.0f) {
          s_ramp_hold_s = fmaxf(0.0f, s_ramp_hold_s - CONTROL_LOOP_DT_S);
          if (s_ramp_hold_s <= 0.0f) {
            s_ramp_active = false;
          }
        } else {
          s_ramp_active = false;
        }
      }

      if (s_ramp_active) {
        if (target_v > 0.0f) {
          target_v = fminf(target_v, RAMP_SPEED_LIMIT_MPS);
        } else if (target_v < 0.0f) {
          target_v = fmaxf(target_v, -RAMP_SPEED_LIMIT_MPS);
        }
      }
    }

    // 2. Estimate axle torque effort from previous tick & run 400 Hz cross-wheel fault isolation
    float front_vtrq_avg = 0.0f;
    float rear_vtrq_avg = 0.0f;
    if (s_prev_diff_valid && !s_estop_latched && !s_drive_stopped) {
      constexpr float rpm_to_rad_s = (2.0f * 3.14159265f) / 60.0f;
      constexpr float rpm_to_mps = rpm_to_rad_s * VEHICLE_WHEEL_RADIUS_M * VEHICLE_MOTOR_DIR;

      float vtrq_est[4] = {
        estimateWheelVtrq(s_prev_diff.omega_FL, s_prev_diff.vtrq_min_FL,
                          s_prev_diff.vtrq_max_FL, s_prev_diff.vtrq_ff_FL,
                          fl_rpm * rpm_to_rad_s),
        estimateWheelVtrq(s_prev_diff.omega_FR, s_prev_diff.vtrq_min_FR,
                          s_prev_diff.vtrq_max_FR, s_prev_diff.vtrq_ff_FR,
                          fr_rpm * rpm_to_rad_s),
        estimateWheelVtrq(s_prev_diff.omega_RL, s_prev_diff.vtrq_min_RL,
                          s_prev_diff.vtrq_max_RL, s_prev_diff.vtrq_ff_RL,
                          rl_rpm * rpm_to_rad_s),
        estimateWheelVtrq(s_prev_diff.omega_RR, s_prev_diff.vtrq_min_RR,
                          s_prev_diff.vtrq_max_RR, s_prev_diff.vtrq_ff_RR,
                          rr_rpm * rpm_to_rad_s)
      };

      // Cross-wheel single-motor anomaly check (400 Hz): isolate 1 stuck/fighting motor to Hi-Z
      int healthy_cnt_pre = 0;
      for (int i = 0; i < 4; i++) {
        if (wheel_mask & (1u << i)) healthy_cnt_pre++;
      }
      if (!inputs.fake_data_mode && healthy_cnt_pre >= 3 && fabsf(s_last_v_est) > 0.60f) {
        const float move_dir = (s_last_v_est >= 0.0f) ? 1.0f : -1.0f;
        const float v_w[4] = {
          fl_rpm * rpm_to_mps, fr_rpm * rpm_to_mps,
          rl_rpm * rpm_to_mps, rr_rpm * rpm_to_mps
        };
        const float v_cmd_w[4] = {
          s_prev_diff.v_FL, s_prev_diff.v_FR,
          s_prev_diff.v_RL, s_prev_diff.v_RR
        };
        const bool torque_ok[4] = {
          (move_dir > 0.0f) ? (s_prev_diff.vtrq_max_FL > 0.50f) : (s_prev_diff.vtrq_min_FL < -0.50f),
          (move_dir > 0.0f) ? (s_prev_diff.vtrq_max_FR > 0.50f) : (s_prev_diff.vtrq_min_FR < -0.50f),
          (move_dir > 0.0f) ? (s_prev_diff.vtrq_max_RL > 0.50f) : (s_prev_diff.vtrq_min_RL < -0.50f),
          (move_dir > 0.0f) ? (s_prev_diff.vtrq_max_RR > 0.50f) : (s_prev_diff.vtrq_min_RR < -0.50f)
        };

        int moving_healthy = 0;
        for (int i = 0; i < 4; i++) {
          if ((wheel_mask & (1u << i)) && (v_w[i] * move_dir > 0.45f)) {
            moving_healthy++;
          }
        }

        int anom_cnt = 0;
        int anom_idx = -1;
        if (moving_healthy >= 2) {
          for (int i = 0; i < 4; i++) {
            if (!(wheel_mask & (1u << i))) continue;
            if ((v_cmd_w[i] * move_dir > 0.35f) && torque_ok[i]) {
              bool stuck_zero = (fabsf(v_w[i]) < 0.08f);
              bool fighting = (v_w[i] * move_dir < -0.15f) ||
                              ((v_w[i] * move_dir < 0.25f * fabsf(s_last_v_est)) &&
                               (vtrq_est[i] * move_dir > 1.50f));
              if (stuck_zero || fighting) {
                anom_cnt++;
                anom_idx = i;
              }
            }
          }
        }

        if (anom_cnt == 1 && anom_idx >= 0) {
          for (int i = 0; i < 4; i++) {
            if (i == anom_idx) {
              s_wheel_anom_s[i] += CONTROL_LOOP_DT_S;
            } else {
              s_wheel_anom_s[i] = fmaxf(0.0f, s_wheel_anom_s[i] - 2.0f * CONTROL_LOOP_DT_S);
            }
          }
          if (s_wheel_anom_s[anom_idx] >= 0.50f) {
            uint8_t bit = (uint8_t)(1u << anom_idx);
            s_isolated_wheel_mask |= bit;
            wheel_mask &= (uint8_t)~bit;
            s_stm32Link.disableWheel(bit);
          }
        } else {
          for (int i = 0; i < 4; i++) {
            s_wheel_anom_s[i] = fmaxf(0.0f, s_wheel_anom_s[i] - 2.0f * CONTROL_LOOP_DT_S);
          }
        }
      }

      if ((wheel_mask & WHEEL_MASK_FRONT) == WHEEL_MASK_FRONT) {
        front_vtrq_avg = 0.5f * (vtrq_est[0] + vtrq_est[1]);
      } else if (wheel_mask & WHEEL_BIT_FL) {
        front_vtrq_avg = vtrq_est[0];
      } else if (wheel_mask & WHEEL_BIT_FR) {
        front_vtrq_avg = vtrq_est[1];
      }

      if ((wheel_mask & WHEEL_MASK_REAR) == WHEEL_MASK_REAR) {
        rear_vtrq_avg = 0.5f * (vtrq_est[2] + vtrq_est[3]);
      } else if (wheel_mask & WHEEL_BIT_RL) {
        rear_vtrq_avg = vtrq_est[2];
      } else if (wheel_mask & WHEEL_BIT_RR) {
        rear_vtrq_avg = vtrq_est[3];
      }
    }

    // Evaluate drivetrain viability: allow 4WD -> 3WD -> 2WD; E-stop only if <2 healthy wheels or same-side pair dead
    int healthy_count = 0;
    for (int i = 0; i < 4; i++) {
      if (wheel_mask & (1u << i)) healthy_count++;
    }
    bool both_left_dead  = ((wheel_mask & WHEEL_MASK_LEFT) == 0);
    bool both_right_dead = ((wheel_mask & WHEEL_MASK_RIGHT) == 0);
    bool drivetrain_unusable = !inputs.fake_data_mode &&
                               (s_front_seen_online || s_rear_seen_online) &&
                               ((healthy_count < 2) || both_left_dead || both_right_dead);
    bool hard_fault_trip = core0_stale || (!s_drive_stopped && drivetrain_unusable);
    bool cmd_timeout_trip = auto_stale || cli_stale;
    if (hard_fault_trip || cmd_timeout_trip) {
      if (!s_drive_stopped && drivetrain_unusable) {
        s_estop_latched = true;
      }
      s_drive_stopped = true;
      s_prev_diff_valid = false;
    }

    // 3. Execute 4WD/3WD/2WD Electronic Differential, Kamm Front Circle, Rear TV & Smart ABS
    //    While PRAW drives the servo (steering calibration), let the diff follow
    //    the real tested angle (PRAW's steer arg, up to 60 deg) instead of
    //    clamping it to the currently calibrated max steer.
    s_ediff.setSteerCapOverrideRad(inputs.raw_servo_mode ? 1.05f : 0.0f);
    constexpr float kRpmToWheelMps = (2.0f * 3.14159265f / 60.0f) * VEHICLE_WHEEL_RADIUS_M * VEHICLE_MOTOR_DIR;
    const float wheel_v_act[4] = {
      fl_rpm * kRpmToWheelMps,
      fr_rpm * kRpmToWheelMps,
      rl_rpm * kRpmToWheelMps,
      rr_rpm * kRpmToWheelMps
    };
    const float ediff_gyro_z = imu_valid ? gyro_z : NAN;
    const float ediff_accel_fwd = imu_valid ? accel_fwd : NAN;
    const float ramp_speed_cap = s_ramp_active ? RAMP_SPEED_LIMIT_MPS : 0.0f;
    ElectronicDiffOutputs diff =
        s_ediff.update(target_v, target_steer, ediff_gyro_z, CONTROL_LOOP_DT_S,
                       s_road_mu.load(std::memory_order_relaxed), s_last_v_est,
                       gyro_seq, gyro_ts_us, wheel_mask, ediff_accel_fwd, wheel_v_act,
                       ramp_speed_cap);

    // 4. Command Single Steering Servo on LEDC PWM (GPIO 21 @ 333 Hz)
    float servo_pulse_cmd =
        s_manual_servo_direct
            ? (s_manual_servo_raw_abs ? s_direct_servo_pulse
                                      : (s_direct_servo_pulse + s_servo_trim_us))
            : (diff.servo_pulse_us + s_servo_trim_us);
    servo_pulse_cmd =
        fmaxf(SERVO_HARD_MIN_US, fminf(SERVO_HARD_MAX_US, servo_pulse_cmd));
    s_servo.setPulseUs(servo_pulse_cmd);

    // 5. Execute Torque-Gated Reference Odometry + IMU Complementary Sensor Fusion
    FusionOutputs fusion =
        s_fusion.update(fl_rpm, fr_rpm, rl_rpm, rr_rpm, gyro_z, accel_fwd,
                        diff.steer_rad, CONTROL_LOOP_DT_S, front_vtrq_avg,
                        rear_vtrq_avg, wheel_mask, imu_valid, gyro_y, accel_z);
    s_last_v_est = fusion.v_est;

    // 5b. Record full 400 Hz control tick into SPSC ring for Core 0 batched TX
    {
      uint32_t head = s_mcu400Head.load(std::memory_order_relaxed);
      uint32_t tail = s_mcu400Tail.load(std::memory_order_acquire);
      if ((head - tail) < kMcu400RingSize) {
        constexpr float kRadToDegX10 = (180.0f / 3.14159265f) * 10.0f;
        Mcu400HzSample &smp = s_mcu400Ring[head & (kMcu400RingSize - 1u)];
        smp.timestamp_us = (uint32_t)esp_timer_get_time();
        smp.driver_steer_x10 = clamp_i16(diff.driver_steer_deg * 10.0f);
        smp.steer_act_x10 = clamp_i16(diff.steer_deg * 10.0f);
        smp.delta_gyro_x10 = clamp_i16(diff.delta_gyro_rad * kRadToDegX10);
        smp.gyro_z_mrad_s = imu_valid ? clamp_i16(gyro_z * 1000.0f) : 0;
        smp.omega_ref_mrad_s = clamp_i16(diff.omega_ref * 1000.0f);
        smp.v_cmd_mm_s = clamp_i16(diff.rate_limited_v * 1000.0f);
        smp.v_est_mm_s = clamp_i16(fusion.v_est * 1000.0f);
        smp.fl_rpm_act = clamp_i16(fl_rpm);
        smp.fr_rpm_act = clamp_i16(fr_rpm);
        smp.rl_rpm_act = clamp_i16(rl_rpm);
        smp.rr_rpm_act = clamp_i16(rr_rpm);
        smp.slip_state = (uint8_t)diff.slip_state;
        smp.flags = (uint8_t)((diff.abs_active_mask & MCU_400HZ_FLAG_ABS_MASK) |
                              (diff.is_countersteering ? MCU_400HZ_FLAG_COUNTERSTEER : 0) |
                              (s_ramp_active ? MCU_400HZ_FLAG_RAMP_ACTIVE : 0) |
                              (imu_valid ? MCU_400HZ_FLAG_IMU_VALID : 0) |
                              ((!s_drive_stopped && !s_estop_latched) ? MCU_400HZ_FLAG_DRIVE_ACTIVE : 0));
        s_mcu400Head.store(head + 1u, std::memory_order_release);
      }
    }

    // 6. Measure Compute Latency (Cycles -> Microseconds @ 240 MHz)
    uint32_t t_exec_cycles = esp_cpu_get_ccount() - t_start_cycles;
    float exec_us = (float)t_exec_cycles * (1.0f / 240.0f);

    if (exec_us > (float)CONTROL_LOOP_PERIOD_US) {
      overrun_counter++;
    }

    if (cycle_counter > 50) {
      if (exec_us < min_exec_us)
        min_exec_us = exec_us;
      if (exec_us > max_exec_us)
        max_exec_us = exec_us;
      avg_exec_us = 0.995f * avg_exec_us + 0.005f * exec_us;
    } else {
      avg_exec_us = exec_us;
    }
    cycle_counter++;

    // 6b. Dispatch serialized one-shot STM32 ops and 400 Hz command (Core 1 sole TX owner)
    uint32_t pending_ops = s_stm32_pending_ops.exchange(0, std::memory_order_acq_rel);
    if (pending_ops & STM32_OP_SET_PID) {
      s_stm32Link.setPID(s_pending_pid_kp, s_pending_pid_ki);
    }
    if (pending_ops & STM32_OP_SAVE_FLASH) {
      s_stm32Link.saveFlash();
    }
    if (pending_ops & STM32_OP_CALIB) {
      s_stm32Link.startCalibration(s_pending_calib_axle, s_pending_calib_motor, s_pending_calib_v);
    }
    if (pending_ops & STM32_OP_SET_ENC_MAP) {
      for (int a = 0; a < 2; a++) {
        int8_t v = s_pending_enc_map[a].exchange(-1, std::memory_order_acq_rel);
        if (v >= 0) s_stm32Link.setEncoderMap((uint8_t)(a + 1), v != 0);
      }
    }
    if (pending_ops & STM32_OP_CALIB_ALL) {
      s_stm32Link.startCalibrationAll(s_pending_calib_all_v[0],
                                      s_pending_calib_all_v[1],
                                      s_pending_calib_all_v[2],
                                      s_pending_calib_all_v[3]);
    }
    if (pending_ops & STM32_OP_ENTER_DFU) {
      s_stm32Link.emergencyStop();
      s_stm32Link.enterDFU(s_pending_dfu_front, s_pending_dfu_rear);
    }
    if ((pending_ops & STM32_OP_ENABLE) && !s_estop_latched && !s_drive_stopped &&
        !hard_fault_trip && !cmd_timeout_trip) {
      s_stm32Link.enableDrivers();
    }

    if (s_estop_latched || hard_fault_trip) {
      s_stm32Link.emergencyStop();
      s_prev_diff_valid = false;
    } else if (s_drive_stopped || cmd_timeout_trip) {
      if (!(pending_ops & (STM32_OP_CALIB | STM32_OP_CALIB_ALL | STM32_OP_ENTER_DFU))) {
        s_stm32Link.disableDrivers();
      }
      s_prev_diff_valid = false;
    } else {
      // Retry per-motor Hi-Z disable if an isolated motor still reports enabled
      if (s_isolated_wheel_mask != 0) {
        for (int w = 0; w < 4; w++) {
          uint8_t bit = (uint8_t)(1u << w);
          if ((s_isolated_wheel_mask & bit) && s_stm32Link.isWheelEnabled(w)) {
            s_stm32Link.disableWheel(bit);
          }
        }
      }
      const STM32WheelCmd zero_cmd = {0.0f, 0.0f, 0.0f, 0.0f};
      STM32WheelCmd cmd_fl = (wheel_mask & WHEEL_BIT_FL)
                                 ? STM32WheelCmd(diff.rpm_FL, diff.vtrq_min_FL,
                                                 diff.vtrq_max_FL, diff.vtrq_ff_FL)
                                 : zero_cmd;
      STM32WheelCmd cmd_fr = (wheel_mask & WHEEL_BIT_FR)
                                 ? STM32WheelCmd(diff.rpm_FR, diff.vtrq_min_FR,
                                                 diff.vtrq_max_FR, diff.vtrq_ff_FR)
                                 : zero_cmd;
      STM32WheelCmd cmd_rl = (wheel_mask & WHEEL_BIT_RL)
                                 ? STM32WheelCmd(diff.rpm_RL, diff.vtrq_min_RL,
                                                 diff.vtrq_max_RL, diff.vtrq_ff_RL)
                                 : zero_cmd;
      STM32WheelCmd cmd_rr = (wheel_mask & WHEEL_BIT_RR)
                                 ? STM32WheelCmd(diff.rpm_RR, diff.vtrq_min_RR,
                                                 diff.vtrq_max_RR, diff.vtrq_ff_RR)
                                 : zero_cmd;
      s_stm32Link.sendDriveTorque(cmd_fl, cmd_fr, cmd_rl, cmd_rr);
      s_prev_diff = diff;
      s_prev_diff_valid = true;
    }

    // 7. Commit outputs to Core 0 via lock-free triple buffer
    SharedControlOutputs &out = s_controlOutputs.getWriteBuffer();
    out.fl_target_rpm = diff.rpm_FL;
    out.fr_target_rpm = diff.rpm_FR;
    out.rl_target_rpm = diff.rpm_RL;
    out.rr_target_rpm = diff.rpm_RR;
    out.steer_rad = diff.steer_rad;
    out.steer_deg = diff.steer_deg;
    out.driver_steer_deg = diff.driver_steer_deg;
    out.servo_pulse_us = servo_pulse_cmd;
    out.rate_limited_v = diff.rate_limited_v;
    out.v_FL = diff.v_FL;
    out.v_FR = diff.v_FR;
    out.v_RL = diff.v_RL;
    out.v_RR = diff.v_RR;
    out.omega_cmd = diff.omega_cmd;
    out.scale_factor = diff.scale_factor;
    out.slip_state = diff.slip_state;
    out.yaw_error = diff.yaw_error;

    out.delta_omega_tv = diff.delta_omega_tv;
    out.delta_vtrq_tv = diff.delta_vtrq_tv;
    out.vtrq_max_FL = diff.vtrq_max_FL;
    out.vtrq_max_FR = diff.vtrq_max_FR;
    out.vtrq_max_RL = diff.vtrq_max_RL;
    out.vtrq_max_RR = diff.vtrq_max_RR;
    out.vtrq_ff_FL = diff.vtrq_ff_FL;
    out.vtrq_ff_FR = diff.vtrq_ff_FR;
    out.vtrq_ff_RL = diff.vtrq_ff_RL;
    out.vtrq_ff_RR = diff.vtrq_ff_RR;
    out.is_countersteering = diff.is_countersteering;
    out.wheel_health_mask = wheel_mask;
    out.isolated_wheel_mask = s_isolated_wheel_mask;
    out.ramp_active = s_ramp_active;

    out.v_est = fusion.v_est;
    out.v_wheels = fusion.v_wheels;
    out.yaw_est = fusion.yaw_est;
    out.total_distance_m = fusion.total_distance_m;
    out.slip_ratio = fusion.slip_ratio;
    out.slip_diff_err = fusion.slip_diff_err;
    out.slip_axle_disc = fusion.slip_axle_disc;
    out.slip_accel_mismatch = fusion.slip_accel_mismatch;

    out.cycle_count = cycle_counter;
    out.exec_us = exec_us;
    out.exec_us_min = min_exec_us;
    out.exec_us_max = max_exec_us;
    out.exec_us_avg = avg_exec_us;
    out.jitter_us = jitter;
    out.overrun_count = overrun_counter;

    s_controlOutputs.commitWrite();
  }
}

// =============================================================================
// Non-Blocking ASCII Command Handler (Zero Stream Timeout Stalls)
// =============================================================================
static void handleAsciiCommand(const char *raw_line) {
  String line(raw_line);
  line.trim();
  if (line.length() == 0)
    return;

  if (line.equalsIgnoreCase("PING")) {
    s_last_cli_drive_us.store(esp_timer_get_time(), std::memory_order_release);
    Serial.println("PONG");
  } else if (line.equalsIgnoreCase("CLI_KEEPALIVE")) {
    s_last_cli_drive_us.store(esp_timer_get_time(), std::memory_order_release);
  } else if (line.equalsIgnoreCase("D") || line.equalsIgnoreCase("SERVO_DISABLE")) {
    s_manual_v = 0.0f;
    s_manual_override = false;
    s_cli_override_active = false;
    s_fake_data_active = false;
    s_drive_stopped = true;
    s_manual_servo_direct = true;
    s_servo.disable();
    sendServoTelemetry();
  } else if (line.equalsIgnoreCase("E") || line.equalsIgnoreCase("ENABLE")) {
    s_servo.enable();
    sendServoTelemetry();
  } else if (line.startsWith("PRAW ") || line.startsWith("praw ")) {
    float abs_us = SERVO_PULSE_NEUTRAL_US;
    float steer_deg = 0.0f;
    int parsed = sscanf(line.c_str() + 5, "%f %f", &abs_us, &steer_deg);
    if (parsed >= 1 && abs_us >= SERVO_HARD_MIN_US && abs_us <= SERVO_HARD_MAX_US) {
      s_direct_servo_pulse = abs_us;
      s_manual_servo_direct = true;
      s_manual_servo_raw_abs = true;
      s_servo.enable();
      s_servo.setPulseUs(abs_us);
      if (parsed >= 2) {
        float max_rad = fmaxf(0.15f, s_ediff.getMaxSteerRad());
        s_manual_steer = fmaxf(-1.05f, fminf(1.05f, steer_deg * (3.14159265358979323846f / 180.0f)));
        (void)max_rad;
      } else {
        float eff_center = SERVO_PULSE_NEUTRAL_US + s_servo_trim_us;
        s_manual_steer = servoOffsetToSteerRad(eff_center - abs_us);
      }
      if (s_cli_override_active) {
        s_manual_override = true;
      }
      sendServoTelemetry();
    } else {
      Serial.printf("{\"error\":\"Raw pulse out of bounds (%.0f-%.0f us): %.1f\"}\n",
                    SERVO_HARD_MIN_US, SERVO_HARD_MAX_US, abs_us);
    }
  } else if (line.charAt(0) == 'P' || line.charAt(0) == 'p') {
    String valStr = line.substring(1);
    valStr.trim();
    float us = valStr.toFloat();
    float min_bound = fmaxf(SERVO_HARD_MIN_US, SERVO_PULSE_NEUTRAL_US - s_servo_left_span_us);
    float max_bound = fminf(SERVO_HARD_MAX_US, SERVO_PULSE_NEUTRAL_US + s_servo_right_span_us);
    if (us >= min_bound && us <= max_bound) {
      s_direct_servo_pulse = us;
      s_manual_servo_direct = true;
      s_manual_servo_raw_abs = false;
      s_servo.enable();
      float trimmed_us = fmaxf(
          SERVO_HARD_MIN_US,
          fminf(SERVO_HARD_MAX_US, s_direct_servo_pulse + s_servo_trim_us));
      s_servo.setPulseUs(trimmed_us);
      s_manual_steer = servoOffsetToSteerRad(SERVO_PULSE_NEUTRAL_US - us);
      if (s_cli_override_active) {
        s_manual_override = true;
      }
      sendServoTelemetry();
    } else {
      Serial.printf(
          "{\"error\":\"Pulse out of bounds (%.0f-%.0f us): %.1f\"}\n",
          min_bound, max_bound, us);
    }
  } else if (line.equalsIgnoreCase("BENCH") || line.equalsIgnoreCase("FAKE")) {
    s_fake_data_active = !s_fake_data_active;
    s_manual_servo_direct = false;
    if (s_fake_data_active) {
      s_cli_override_active = false;
      s_manual_override = false;
      if (!s_estop_latched) {
        s_last_cli_drive_us.store(esp_timer_get_time(), std::memory_order_release);
        if (s_drive_stopped) {
          s_drive_stopped = false;
          s_stm32_pending_ops.fetch_or(STM32_OP_ENABLE, std::memory_order_release);
        }
      } else {
        s_fake_data_active = false;
      }
    } else {
      s_drive_stopped = true;
    }
    Serial.printf("\n>>> [MODE] Synthetic 400Hz Benchmark Mode: %s\n",
                  s_fake_data_active ? "ENABLED (Fake Data)"
                                     : "DISABLED (Live Sensors)");
  } else if (line.equalsIgnoreCase("STATUS") || line.equalsIgnoreCase("S")) {
    sendServoTelemetry();
    const SharedControlOutputs &c = s_controlOutputs.getReadBuffer();
    Serial.println(
        F("\n========================================================"));
    Serial.println(
        F(" FOLKRACE ESP32-S3 REAL-TIME DUAL-CORE STATUS REPORT    "));
    Serial.println(
        F("========================================================"));
    Serial.printf(
        " Mode: %s | Core 1 Control Loop: 400.0 Hz (Period: 2500 us)\n",
        s_fake_data_active ? "BENCHMARK (SYNTHETIC)" : "LIVE SENSORS");
    Serial.printf(" Compute Latency: Current: %.2f us | Min: %.2f us | Max: "
                  "%.2f us | Avg: %.2f us\n",
                  c.exec_us, c.exec_us_min, c.exec_us_max, c.exec_us_avg);
    Serial.printf(" Core 1 CPU Utilization: %.2f%% (Headroom: %.2f%%)\n",
                  (c.exec_us_avg / 2500.0f) * 100.0f,
                  100.0f - (c.exec_us_avg / 2500.0f) * 100.0f);
    Serial.printf(" Jitter: %.2f us | Deadline Overruns: %u / %u cycles\n",
                  c.jitter_us, c.overrun_count, c.cycle_count);
    Serial.printf(
        " Steering: %.2f deg (%.4f rad) | Servo PWM: %.1f us | Trim: %+.1f us (GPIO %d)\n",
        c.steer_deg, c.steer_rad, c.servo_pulse_us, s_servo_trim_us, SERVO_STEER_PWM_PIN);
    Serial.printf(
        " Speed Cmd: %.2f m/s (Rate-Limited: %.2f m/s) | Scale: %.2f\n",
        s_manual_v, c.rate_limited_v, c.scale_factor);
    Serial.printf(
        " Motor Targets (RPM): FL: %+.1f | FR: %+.1f | RL: %+.1f | RR: %+.1f\n",
        c.fl_target_rpm, c.fr_target_rpm, c.rl_target_rpm, c.rr_target_rpm);
    Serial.printf(" Fused Odometry: v_est = %.2f m/s | v_wheels = %.2f m/s | "
                  "Dist = %.2f m\n",
                  c.v_est, c.v_wheels, c.total_distance_m);
    Serial.printf(
        " Slip State: %s (Slip Ratio: %.2f, Yaw Error: %+.2f rad/s, Countersteer: %s)\n",
        c.slip_state == SLIP_OVERSTEER
            ? "OVERSTEER"
            : (c.slip_state == SLIP_UNDERSTEER ? "UNDERSTEER" : "NORMAL"),
        c.slip_ratio, c.yaw_error, c.is_countersteering ? "YES" : "NO");
    Serial.printf(
        " Traction Ctrl: GYRO=%d TV=%d FENV=%d ABS=%d MU=%.2f OS_MU=%.2f | TV(Kp=%.2f Kd=%.3f Vff=%.2f) | dOmegaTV=%+.2f rad/s dVff=%+.2f V\n",
        s_ediff.isGyroAssistEnabled() ? 1 : 0,
        s_ediff.isRearTVEnabled() ? 1 : 0,
        s_ediff.isFrontEnvelopeEnabled() ? 1 : 0,
        s_ediff.isSmartAbsEnabled() ? 1 : 0,
        s_road_mu.load(std::memory_order_relaxed),
        s_ediff.getOversteerMuCap(),
        s_ediff.getTvKpPsi(),
        s_ediff.getTvKdPsi(),
        s_ediff.getTvMaxVff(),
        c.delta_omega_tv,
        c.delta_vtrq_tv);
    Serial.printf(
        " Vtrq Envelope: FL(max=%.2f ff=%+.2f) FR(max=%.2f ff=%+.2f) RL(max=%.2f ff=%+.2f) RR(max=%.2f ff=%+.2f)\n",
        c.vtrq_max_FL, c.vtrq_ff_FL,
        c.vtrq_max_FR, c.vtrq_ff_FR,
        c.vtrq_max_RL, c.vtrq_ff_RL,
        c.vtrq_max_RR, c.vtrq_ff_RR);
    char ramp_str[24];
    if (c.ramp_active) {
      snprintf(ramp_str, sizeof(ramp_str), "LIMIT(%.1fm/s)", (double)RAMP_SPEED_LIMIT_MPS);
    } else {
      snprintf(ramp_str, sizeof(ramp_str), "OFF");
    }
    Serial.printf(
        " Drivetrain: Mask=0x%X [FL:%d FR:%d RL:%d RR:%d] | Isolated=0x%X | Ramp=%s\n",
        c.wheel_health_mask,
        (c.wheel_health_mask & WHEEL_BIT_FL) ? 1 : 0,
        (c.wheel_health_mask & WHEEL_BIT_FR) ? 1 : 0,
        (c.wheel_health_mask & WHEEL_BIT_RL) ? 1 : 0,
        (c.wheel_health_mask & WHEEL_BIT_RR) ? 1 : 0,
        c.isolated_wheel_mask,
        ramp_str);
    auto formatCalibStatus = [](const STM32Channel &ch, char *buf, size_t n) {
      uint8_t raw = ch.getCalibProgress();
      if (ch.isCalibActive()) {
        int m = (raw & 0x80U) ? 2 : 1;
        unsigned pct = (unsigned)(raw & 0x7FU);
        snprintf(buf, n, "ACTIVE(M%d %u%%)", m, pct);
      } else if (raw & 0x80U) {
        static const char *kRes[] = {"IDLE", "OK", "FAIL", "ABORT"};
        unsigned r1 = raw & 0x03U;
        unsigned r2 = (raw >> 2) & 0x03U;
        bool swp = (raw & 0x10U) != 0U;
        bool sav = (raw & 0x20U) != 0U;
        snprintf(buf, n, "M1:%s M2:%s %s%s", kRes[r1], kRes[r2],
                 swp ? "SWAP" : "NORM", sav ? " SAVED" : "");
      } else {
        snprintf(buf, n, "%u%%", (unsigned)raw);
      }
    };
    char f_cal_str[40], r_cal_str[40];
    formatCalibStatus(s_stm32Link.getFront(), f_cal_str, sizeof(f_cal_str));
    formatCalibStatus(s_stm32Link.getRear(), r_cal_str, sizeof(r_cal_str));
    Serial.printf(" STM32 Front (FL/FR): %s | Actual RPM: %+.1f / %+.1f | "
                  "Pkts: %u (Err: %u) | En: %d/%d | Enc: %d/%d | Flt: %d/%d | Calib: %s\n",
                  s_stm32Link.isFrontConnected() ? "ONLINE" : "OFFLINE",
                  s_stm32Link.getFL_RPM(), s_stm32Link.getFR_RPM(),
                  s_stm32Link.getFront().getValidPacketCount(),
                  s_stm32Link.getFront().getChecksumErrorCount(),
                  s_stm32Link.getFront().isM1Enabled(),
                  s_stm32Link.getFront().isM2Enabled(),
                  s_stm32Link.getFront().isEnc1Ok(),
                  s_stm32Link.getFront().isEnc2Ok(),
                  s_stm32Link.getFront().isM1Fault(),
                  s_stm32Link.getFront().isM2Fault(),
                  f_cal_str);
    Serial.printf(" STM32 Rear  (RL/RR): %s | Actual RPM: %+.1f / %+.1f | "
                  "Pkts: %u (Err: %u) | En: %d/%d | Enc: %d/%d | Flt: %d/%d | Calib: %s\n",
                  s_stm32Link.isRearConnected() ? "ONLINE" : "OFFLINE",
                  s_stm32Link.getRL_RPM(), s_stm32Link.getRR_RPM(),
                  s_stm32Link.getRear().getValidPacketCount(),
                  s_stm32Link.getRear().getChecksumErrorCount(),
                  s_stm32Link.getRear().isM1Enabled(),
                  s_stm32Link.getRear().isM2Enabled(),
                  s_stm32Link.getRear().isEnc1Ok(),
                  s_stm32Link.getRear().isEnc2Ok(),
                  s_stm32Link.getRear().isM1Fault(),
                  s_stm32Link.getRear().isM2Fault(),
                  r_cal_str);
    Serial.println(
        F("========================================================\n"));
  } else if (line.equalsIgnoreCase("ESTOP") || line.equalsIgnoreCase("STOP") ||
             line.equalsIgnoreCase("X")) {
    s_manual_v = 0.0f;
    s_manual_override = false;
    s_cli_override_active = false;
    s_fake_data_active = false;
    s_estop_latched = true;
    s_drive_stopped = true;
    Serial.println(F(">>> 🛑 EMERGENCY STOP BROADCAST TO ALL STM32s!"));
  } else if (line.equalsIgnoreCase("MOTORS") ||
             line.equalsIgnoreCase("START")) {
    s_estop_latched = false;
    s_drive_stopped = false;
    s_clear_wheel_isolation.store(true, std::memory_order_release);
    s_stm32_pending_ops.fetch_or(STM32_OP_ENABLE, std::memory_order_release);
    Serial.println(F(">>> ⚡ MOTORS ENABLED ON ALL STM32s."));
  } else if (line.equalsIgnoreCase("DISABLE") ||
             line.equalsIgnoreCase("DISARM")) {
    s_manual_v = 0.0f;
    s_manual_override = false;
    s_cli_override_active = false;
    s_fake_data_active = false;
    s_drive_stopped = true;
    Serial.println(F(">>> 🔌 MOTOR DRIVERS DISABLED ON ALL STM32s."));
  } else if (line.startsWith("PID ") || line.startsWith("pid ")) {
    float kp = 0.1f, ki = 1.5f;
    sscanf(line.c_str() + 4, "%f %f", &kp, &ki);
    s_pending_pid_kp = kp;
    s_pending_pid_ki = ki;
    s_stm32_pending_ops.fetch_or(STM32_OP_SET_PID, std::memory_order_release);
    Serial.printf(">>> Velocity PID Dispatched to STM32s: Kp=%.3f, Ki=%.3f\n",
                  kp, ki);
  } else if (line.equalsIgnoreCase("SAVE")) {
    s_stm32_pending_ops.fetch_or(STM32_OP_SAVE_FLASH, std::memory_order_release);
    Serial.println(F(">>> 💾 FLASH SAVE DISPATCHED TO ALL STM32s."));
  } else if (line.equalsIgnoreCase("DFU")) {
    s_manual_v = 0.0f;
    s_manual_override = false;
    s_cli_override_active = false;
    s_fake_data_active = false;
    s_drive_stopped = true;
    s_pending_dfu_front = true;
    s_pending_dfu_rear = true;
    s_stm32_pending_ops.fetch_or(STM32_OP_ENTER_DFU, std::memory_order_release);
    Serial.println(F(">>> 🔄 DFU BOOTLOADER REBOOT DISPATCHED TO ALL STM32s."));
  } else if (line.equalsIgnoreCase("WHEEL_MAP")) {
    printWheelMap();
  } else if (line.startsWith("LR_SWAP ") || line.startsWith("WSIGN ") || line.startsWith("ENC_SWAP ")) {
    // Manual wheel/motor/encoder mapping (all stop the drive first):
    //   LR_SWAP <F|R> <0|1>      swap which STM32 motor (M1/M2) drives the left/right wheel
    //   WSIGN <FL|FR|RL|RR> <1|-1> direction of the motor channel currently behind that wheel
    //   ENC_SWAP <F|R> <0|1>     STM32 encoder pairing (0: M1->SPI1, 1: M1->SPI2); needs recalibration
    int sp1 = line.indexOf(' ');
    int sp2 = line.indexOf(' ', sp1 + 1);
    String a1 = (sp2 > sp1) ? line.substring(sp1 + 1, sp2) : String();
    String a2 = (sp2 > sp1) ? line.substring(sp2 + 1) : String();
    a1.trim();
    a2.trim();
    int val = a2.toInt();
    bool ok = false;
    s_manual_v = 0.0f;
    s_manual_override = false;
    s_cli_override_active = false;
    s_drive_stopped = true;
    if (line.startsWith("LR_SWAP ")) {
      int axle = parseAxleName(a1);
      if (axle != 0 && (val == 0 || val == 1)) {
        uint8_t bit = (axle == 1) ? WHEEL_MAP_FRONT_SWAP : WHEEL_MAP_REAR_SWAP;
        uint8_t map = s_stm32Link.getWheelMap();
        map = val ? (uint8_t)(map | bit) : (uint8_t)(map & ~bit);
        s_stm32Link.setWheelMap(map);
        saveWheelMapToNvs(map);
        s_clear_wheel_isolation.store(true, std::memory_order_release);
        ok = true;
      }
    } else if (line.startsWith("WSIGN ")) {
      int wheel = parseWheelName(a1);
      if (wheel >= 0 && (val == 1 || val == -1)) {
        uint8_t bit = (uint8_t)WHEEL_MAP_CH_REV(s_stm32Link.wheelChannel(wheel));
        uint8_t map = s_stm32Link.getWheelMap();
        map = (val < 0) ? (uint8_t)(map | bit) : (uint8_t)(map & ~bit);
        s_stm32Link.setWheelMap(map);
        saveWheelMapToNvs(map);
        ok = true;
      }
    } else {
      int axle = parseAxleName(a1);
      if (axle != 0 && (val == 0 || val == 1)) {
        s_pending_enc_map[axle - 1].store((int8_t)val, std::memory_order_release);
        s_stm32_pending_ops.fetch_or(STM32_OP_SET_ENC_MAP, std::memory_order_release);
        Serial.printf(">>> %s STM32 encoder pairing -> %s (recalibrate that axle)\n",
                      axle == 1 ? "Front" : "Rear",
                      val ? "SWAPPED (M1=SPI2, M2=SPI1)" : "NORMAL (M1=SPI1, M2=SPI2)");
        ok = true;
      }
    }
    if (ok) {
      printWheelMap();
    } else {
      Serial.println(F("{\"error\":\"Usage: LR_SWAP <F|R> <0|1> | WSIGN <FL|FR|RL|RR> <1|-1> | ENC_SWAP <F|R> <0|1>\"}"));
    }
  } else if (line.equalsIgnoreCase("CALIB_ALL") ||
             line.startsWith("CALIB_ALL ") || line.startsWith("calib_all ")) {
    float v_fl = 4.0f, v_fr = 4.0f, v_rl = 4.0f, v_rr = 4.0f;
    if (line.length() > 9) {
      int n = sscanf(line.c_str() + 9, "%f %f %f %f", &v_fl, &v_fr, &v_rl, &v_rr);
      if (n == 1) {
        v_fr = v_rl = v_rr = v_fl;
      } else if (n == 2) {
        v_rl = v_fl;
        v_rr = v_fr;
      } else if (n < 1) {
        v_fl = v_fr = v_rl = v_rr = 4.0f;
      }
    }
    auto clampCalV = [](float v) { return fmaxf(1.5f, fminf(8.0f, v)); };
    s_manual_v = 0.0f;
    s_manual_override = false;
    s_cli_override_active = false;
    s_fake_data_active = false;
    s_estop_latched = false;
    s_drive_stopped = true;
    s_pending_calib_all_v[0] = clampCalV(v_fl);
    s_pending_calib_all_v[1] = clampCalV(v_fr);
    s_pending_calib_all_v[2] = clampCalV(v_rl);
    s_pending_calib_all_v[3] = clampCalV(v_rr);
    s_stm32_pending_ops.fetch_or(STM32_OP_CALIB_ALL, std::memory_order_release);
    Serial.printf(">>> Calibrate All Dispatched (M1->M2 per STM32): FL=%.1fV FR=%.1fV RL=%.1fV RR=%.1fV\n",
                  s_pending_calib_all_v[0], s_pending_calib_all_v[1],
                  s_pending_calib_all_v[2], s_pending_calib_all_v[3]);
  } else if (line.startsWith("CALIB ") || line.startsWith("calib ")) {
    int axle = 0, motor = 1;
    float v = 4.0f;
    sscanf(line.c_str() + 6, "%d %d %f", &axle, &motor, &v);
    s_manual_v = 0.0f;
    s_manual_override = false;
    s_cli_override_active = false;
    s_fake_data_active = false;
    s_estop_latched = false;
    s_drive_stopped = true;
    s_pending_calib_axle = (uint8_t)axle;
    s_pending_calib_motor = motor;
    s_pending_calib_v = fmaxf(1.5f, fminf(8.0f, v));
    s_stm32_pending_ops.fetch_or(STM32_OP_CALIB, std::memory_order_release);
    Serial.printf(">>> Calibration Dispatched: Axle %d, Motor %d @ %.1fV\n",
                  axle, motor, s_pending_calib_v);
  } else if (line.startsWith("V ") || line.startsWith("v ")) {
    s_manual_v = line.substring(2).toFloat();
    bool nonzero = (fabsf(s_manual_v) > 0.001f);
    s_fake_data_active = false;
    if (!nonzero || s_estop_latched) {
      s_manual_v = 0.0f;
      s_cli_override_active = false;
      s_manual_override = false;
      s_drive_stopped = true;
    } else {
      s_cli_override_active = true;
      s_manual_override = true;
      s_last_cli_drive_us.store(esp_timer_get_time(), std::memory_order_release);
      if (s_drive_stopped) {
        s_drive_stopped = false;
        s_stm32_pending_ops.fetch_or(STM32_OP_ENABLE, std::memory_order_release);
      }
    }
    Serial.printf(">>> Manual Speed Setpoint: %.2f m/s\n", s_manual_v);
  } else if (line.equalsIgnoreCase("BRAKE")) {
    s_manual_v = 0.0f;
    s_fake_data_active = false;
    if (!s_estop_latched) {
      s_cli_override_active = true;
      s_manual_override = true;
      s_last_cli_drive_us.store(esp_timer_get_time(), std::memory_order_release);
      if (s_drive_stopped) {
        s_drive_stopped = false;
        s_stm32_pending_ops.fetch_or(STM32_OP_ENABLE, std::memory_order_release);
      }
    }
    Serial.println(F(">>> Active Brake Hold (0.00 m/s, drivers enabled)"));
  } else if (line.charAt(0) == 'A' || line.charAt(0) == 'a') {
    String valStr = line.substring(1);
    valStr.trim();
    float deg = valStr.toFloat();
    if (deg >= 0.0f && deg <= 180.0f) {
      s_direct_servo_pulse = servoAngleToPulse(deg);
      s_manual_servo_direct = true;
      s_manual_servo_raw_abs = false;
      s_servo.enable();
      float trimmed_us = fmaxf(
          SERVO_HARD_MIN_US,
          fminf(SERVO_HARD_MAX_US, s_direct_servo_pulse + s_servo_trim_us));
      s_servo.setPulseUs(trimmed_us);
      // Map 0..180 deg dial (0=Left -> +MAX_STEER, 90=Center -> 0, 180=Right -> -MAX_STEER)
      s_manual_steer = ((90.0f - deg) / 90.0f) * s_ediff.getMaxSteerRad();
      if (s_cli_override_active) {
        s_manual_override = true;
      }
      sendServoTelemetry();
    } else {
      Serial.printf("{\"error\":\"Angle out of bounds (0-180 deg): %.1f\"}\n",
                    deg);
    }
  } else if (line.startsWith("SERVO_CAL ") || line.startsWith("servo_cal ")) {
    float min_us = 0.0f, center_us = 0.0f, max_us = 0.0f;
    float max_steer_deg = s_ediff.getMaxSteerRad() * (180.0f / 3.14159265358979323846f);
    float ack_pct = s_ediff.getAckermannPercent() * 100.0f;
    int parsed = sscanf(line.c_str() + 10, "%f %f %f %f %f",
                        &min_us, &center_us, &max_us, &max_steer_deg, &ack_pct);
    if (parsed >= 3 && min_us >= SERVO_HARD_MIN_US && max_us <= SERVO_HARD_MAX_US &&
        (center_us - min_us) >= 30.0f && (max_us - center_us) >= 30.0f) {
      s_servo_trim_us = fmaxf(-500.0f, fminf(500.0f, center_us - SERVO_PULSE_NEUTRAL_US));
      s_servo_left_span_us = fmaxf(30.0f, fminf(900.0f, center_us - min_us));
      s_servo_right_span_us = fmaxf(30.0f, fminf(900.0f, max_us - center_us));
      s_ediff.setServoSpans(s_servo_left_span_us, s_servo_right_span_us);
      if (parsed >= 4) {
        if (max_steer_deg >= 10.0f && max_steer_deg <= 60.0f) {
          s_ediff.setMaxSteerRad(max_steer_deg * (3.14159265358979323846f / 180.0f));
        } else {
          Serial.printf("{\"warning\":\"SERVO_CAL max_steer_deg %.2f outside 10-60, kept %.2f\"}\n",
                        max_steer_deg, s_ediff.getMaxSteerRad() * (180.0f / 3.14159265358979323846f));
        }
      }
      if (parsed >= 5) {
        if (ack_pct >= 0.0f && ack_pct <= 150.0f) {
          s_ediff.setAckermannPercent(ack_pct / 100.0f);
        } else {
          Serial.printf("{\"warning\":\"SERVO_CAL ackermann_pct %.1f outside 0-150, kept %.1f\"}\n",
                        ack_pct, s_ediff.getAckermannPercent() * 100.0f);
        }
      }
      sendServoCalibrationJson();
    } else {
      Serial.println(F("{\"error\":\"Invalid SERVO_CAL args (min center max [max_steer_deg] [ack_pct])\"}"));
    }
  } else if (line.startsWith("SERVO_CURVE ") || line.startsWith("servo_curve ")) {
    // SERVO_CURVE <kL> (n s)*kL <kR> (n s)*kR   (k = 0 -> straight line)
    constexpr int kMax = ElectronicDifferential4WD::kServoCurveMaxKnots;
    float n[2][kMax];
    float s[2][kMax];
    int count[2] = {0, 0};
    bool ok = true;
    const char *p = line.c_str() + 12;
    char *end = nullptr;
    for (int side = 0; side < 2 && ok; ++side) {
      long k = strtol(p, &end, 10);
      if (end == p || k < 0 || k > kMax) { ok = false; break; }
      p = end;
      count[side] = (int)k;
      for (int i = 0; i < count[side] && ok; ++i) {
        n[side][i] = strtof(p, &end);
        if (end == p) { ok = false; break; }
        p = end;
        s[side][i] = strtof(p, &end);
        if (end == p) { ok = false; break; }
        p = end;
      }
    }
    // Validate both sides before applying either
    ElectronicDifferential4WD probe;
    if (ok && probe.setServoCurve(true, count[0], n[0], s[0]) &&
        probe.setServoCurve(false, count[1], n[1], s[1])) {
      s_ediff.setServoCurve(true, count[0], n[0], s[0]);
      s_ediff.setServoCurve(false, count[1], n[1], s[1]);
      sendServoCalibrationJson();
    } else {
      Serial.println(F("{\"error\":\"Invalid SERVO_CURVE (kL n s ... kR n s ...; k<=6, n and s strictly increasing in (0,1))\"}"));
    }
  } else if (line.equalsIgnoreCase("SERVO_CAL_SAVE")) {
    Preferences prefs;
    prefs.begin("servo_cfg", false);
    prefs.putFloat("trim_us", s_servo_trim_us);
    prefs.putFloat("left_span_us", s_servo_left_span_us);
    prefs.putFloat("right_span_us", s_servo_right_span_us);
    prefs.putFloat("max_steer_rad", s_ediff.getMaxSteerRad());
    prefs.putFloat("ackermann_pct", s_ediff.getAckermannPercent());
    for (int side = 0; side < 2; ++side) {
      int cnt = 0;
      float buf[2 * ElectronicDifferential4WD::kServoCurveMaxKnots];
      s_ediff.getServoCurve(side == 0, &cnt, buf, buf + ElectronicDifferential4WD::kServoCurveMaxKnots);
      prefs.putInt(side == 0 ? "curve_l_n" : "curve_r_n", cnt);
      prefs.putBytes(side == 0 ? "curve_l" : "curve_r", buf, sizeof(buf));
    }
    prefs.end();
    sendServoCalibrationJson();
  } else if (line.equalsIgnoreCase("SERVO_CAL_GET")) {
    sendServoCalibrationJson();
  } else if (line.startsWith("TRIM ") || line.startsWith("trim ")) {
    float trim_us = line.substring(5).toFloat();
    trim_us = fmaxf(-500.0f, fminf(500.0f, trim_us));
    s_servo_trim_us = trim_us;
    Serial.printf(
        ">>> Servo neutral trim: %+.1f us (effective neutral: %.1f us)\n",
        s_servo_trim_us, SERVO_PULSE_NEUTRAL_US + s_servo_trim_us);
  } else if (line.equalsIgnoreCase("TRIM_SAVE")) {
    Preferences prefs;
    prefs.begin("servo_cfg", false);
    prefs.putFloat("trim_us", s_servo_trim_us);
    prefs.end();
    Serial.printf(
        ">>> Servo neutral trim saved to NVS: %+.1f us (effective neutral: %.1f us)\n",
        s_servo_trim_us, SERVO_PULSE_NEUTRAL_US + s_servo_trim_us);
  } else if (line.equalsIgnoreCase("TRIM_GET")) {
    Serial.printf(
        "{\"servo_trim_us\":%.1f,\"servo_neutral_us\":%.1f,\"servo_center_us\":%.1f}\n",
        s_servo_trim_us, SERVO_PULSE_NEUTRAL_US,
        SERVO_PULSE_NEUTRAL_US + s_servo_trim_us);
  } else if (line.equalsIgnoreCase("RESET")) {
    s_manual_v = 0.0f;
    s_manual_steer = 0.0f;
    s_manual_override = false;
    s_cli_override_active = false;
    s_manual_servo_direct = false;
    s_manual_servo_raw_abs = false;
    s_fake_data_active = false;
    s_drive_stopped = true;
    s_clear_wheel_isolation.store(true, std::memory_order_release);
    s_road_mu.store(DEFAULT_ROAD_MU, std::memory_order_relaxed);
    s_ediff.reset();
    s_fusion.reset();
    s_servo.setPulseUs(fmaxf(
        SERVO_HARD_MIN_US,
        fminf(SERVO_HARD_MAX_US, SERVO_PULSE_NEUTRAL_US + s_servo_trim_us)));
    Serial.println(F(">>> Controller & Sensor Fusion State Reset."));
  } else if (line.length() == 1 && strchr("tTrR12345+-0mM", line[0])) {
    s_imu.handleSerialCommand(line[0], Serial);
  } else if (line.equalsIgnoreCase("IMU") || line.equalsIgnoreCase("I")) {
    s_imu.printCurrentReadings(Serial);
  } else if (line.equalsIgnoreCase("IMU_STREAM 1") ||
             line.equalsIgnoreCase("IMU_STREAM ON")) {
    s_imu_usb_stream = true;
    Serial.println(F("{\"imu_stream\":true}"));
  } else if (line.equalsIgnoreCase("IMU_STREAM 0") ||
             line.equalsIgnoreCase("IMU_STREAM OFF")) {
    s_imu_usb_stream = false;
    Serial.println(F("{\"imu_stream\":false}"));
  } else if (line.equalsIgnoreCase("IMU_TARE_ALL")) {
    s_imu.tareAllAxes(Serial);
  } else if (line.equalsIgnoreCase("IMU_TARE_YAW")) {
    s_imu.tareYawOnly(Serial);
  } else if (line.equalsIgnoreCase("IMU_SAVE")) {
    s_imu.saveTare(Serial);
  } else if (line.equalsIgnoreCase("IMU_CLEAR")) {
    s_imu.clearTare(Serial);
  } else if (line.startsWith("GYRO ") || line.startsWith("gyro ")) {
    bool en = (line.substring(5).toInt() != 0);
    s_ediff.setGyroAssistEnabled(en);
    Serial.printf(">>> Servo Gyro Countersteer: %s\n", en ? "ENABLED" : "DISABLED");
  } else if (line.startsWith("TV ") || line.startsWith("tv ")) {
    bool en = (line.substring(3).toInt() != 0);
    s_ediff.setRearTVEnabled(en);
    Serial.printf(">>> Rear Torque Vectoring: %s\n", en ? "ENABLED" : "DISABLED");
  } else if (line.startsWith("FENV ") || line.startsWith("fenv ")) {
    bool en = (line.substring(5).toInt() != 0);
    s_ediff.setFrontEnvelopeEnabled(en);
    Serial.printf(">>> Front Kamm Torque Envelope: %s\n", en ? "ENABLED" : "DISABLED");
  } else if (line.startsWith("ABS ") || line.startsWith("abs ")) {
    bool en = (line.substring(4).toInt() != 0);
    s_ediff.setSmartAbsEnabled(en);
    Serial.printf(">>> Per-Wheel Smart ABS: %s\n", en ? "ENABLED" : "DISABLED");
  } else if (line.startsWith("TV_GAINS ") || line.startsWith("tv_gains ")) {
    float kp = s_ediff.getTvKpPsi();
    float kd = s_ediff.getTvKdPsi();
    float max_vff = s_ediff.getTvMaxVff();
    int n = sscanf(line.c_str() + 9, "%f %f %f", &kp, &kd, &max_vff);
    if (n >= 2) {
      s_ediff.setRearTVGains(kp, kd, max_vff);
      Serial.printf(">>> Rear TV Gains: Kp=%.3f, Kd=%.4f, MaxVff=%.2fV\n",
                    s_ediff.getTvKpPsi(), s_ediff.getTvKdPsi(), s_ediff.getTvMaxVff());
    }
  } else if (line.startsWith("OS_MU ") || line.startsWith("os_mu ")) {
    float mu_os = line.substring(6).toFloat();
    if (mu_os <= 0.0f) {
      s_os_mu_manual_override = false;
      float cur_mu = s_road_mu.load(std::memory_order_relaxed);
      float auto_os = fmaxf(0.65f, fminf(1.20f, cur_mu * 1.50f));
      s_ediff.setOversteerMuCap(auto_os);
      Serial.printf(">>> Oversteer Mu Cap: AUTO (%.2f)\n", s_ediff.getOversteerMuCap());
    } else if (mu_os >= 0.40f && mu_os <= 2.50f) {
      s_os_mu_manual_override = true;
      s_ediff.setOversteerMuCap(mu_os);
      Serial.printf(">>> Oversteer Mu Cap (manual): %.2f\n", s_ediff.getOversteerMuCap());
    }
  } else if (line.startsWith("MU ") || line.startsWith("mu ")) {
    float mu_val = line.substring(3).toFloat();
    if (mu_val >= 0.30f && mu_val <= 1.30f) {
      s_road_mu.store(mu_val, std::memory_order_relaxed);
      if (!s_os_mu_manual_override) {
        float auto_os = fmaxf(0.65f, fminf(1.20f, mu_val * 1.50f));
        s_ediff.setOversteerMuCap(auto_os);
      }
      Serial.printf(">>> Road Mu Updated: %.3f (OS_MU=%.2f)\n",
                    mu_val, s_ediff.getOversteerMuCap());
    }
  }
}

// =============================================================================
// CORE 0: Communications & Peripheral Task (Priority 15)
// =============================================================================
static void ioTask(void *pvParameters) {
  esp_task_wdt_add(nullptr);
  uint32_t last_report_ms = millis();
  static uint32_t s_last_cmd_time_ms = 0;
  static uint8_t s_rx_buf[256];
  static size_t s_rx_len = 0;
  static char s_ascii_buf[96];
  static size_t s_ascii_len = 0;

  for (;;) {
    esp_task_wdt_reset();
    s_core0_heartbeat_us.store(esp_timer_get_time(), std::memory_order_release);
    uint32_t now = millis();

    // 1. Non-Blocking Ingestion: Binary Motion Commands (Pi 4) & ASCII Shell
    // Commands
    int avail = Serial.available();
    if (avail > 0) {
      size_t space = sizeof(s_rx_buf) - s_rx_len;
      if (space == 0) {
        // Buffer full of unparseable data; drop oldest half
        memmove(s_rx_buf, s_rx_buf + 128, sizeof(s_rx_buf) - 128);
        s_rx_len -= 128;
        space = 128;
      }
      size_t to_read = ((size_t)avail < space) ? (size_t)avail : space;
      for (size_t i = 0; i < to_read; i++) {
        int c = Serial.read();
        if (c < 0)
          break;
        s_rx_buf[s_rx_len++] = (uint8_t)c;
      }

      size_t pos = 0;
      while (pos < s_rx_len) {
        uint8_t b0 = s_rx_buf[pos];
        if (b0 == PI_UART_SYNC_1) {
          size_t rem = s_rx_len - pos;
          if (rem < 2) {
            break; // Need at least 2 bytes to verify 0x55 0xAA vs ASCII 'U'
          }
          if (s_rx_buf[pos + 1] == PI_UART_SYNC_2) {
            if (rem < 3) {
              break; // Wait for msg_type byte
            }
            if (s_rx_buf[pos + 2] == MSG_ID_MOTION_CMD) {
              if (rem < sizeof(MotionCommandPacket)) {
                break; // Wait for remaining bytes of 13-byte frame
              }
              const uint8_t *frame = &s_rx_buf[pos];
              uint8_t chk =
                  mcu_calc_checksum(frame, sizeof(MotionCommandPacket) - 1);
              if (chk == frame[sizeof(MotionCommandPacket) - 1]) {
                const MotionCommandPacket *cmd =
                    (const MotionCommandPacket *)frame;
                s_last_cmd_time_ms = millis();
                s_last_binary_cmd_us.store(esp_timer_get_time(),
                                           std::memory_order_release);
                if (cmd->run_mode == 2) {
                  // Emergency brake
                  s_manual_v = 0.0f;
                  s_manual_override = false;
                  s_cli_override_active = false;
                  s_fake_data_active = false;
                  s_estop_latched = true;
                  s_drive_stopped = true;
                } else if (!s_cli_override_active) {
                  if (cmd->run_mode == 1 || cmd->run_mode == 3) {
                    s_manual_v = (float)cmd->target_v_mm_s / 1000.0f;
                    s_manual_steer = (float)cmd->target_steer_mrad / 1000.0f;
                    s_manual_override = true;
                    s_manual_servo_direct = false;
                    s_manual_servo_raw_abs = false;
                    s_fake_data_active = false;
                    if (cmd->target_v_mm_s != 0 && !s_estop_latched &&
                        s_drive_stopped) {
                      s_drive_stopped = false;
                      s_stm32_pending_ops.fetch_or(STM32_OP_ENABLE,
                                                   std::memory_order_release);
                    }
                  } else {
                    s_manual_v = 0.0f;
                    s_manual_steer = 0.0f;
                    s_manual_override = false;
                    s_drive_stopped = true;
                  }
                }
                pos += sizeof(MotionCommandPacket);
                s_ascii_len = 0;
                continue;
              } else {
                // Checksum mismatch: advance past 0x55 0xAA so nested sync
                // isn't missed
                pos += 2;
                continue;
              }
            } else {
              pos += 2;
              continue;
            }
          }
          // 0x55 not followed by 0xAA -> treat as ASCII 'U' (e.g. in "STATUS"
          // or "IMU")
        }

        // Non-binary byte processing for ASCII commands
        pos++;
        if (b0 == '\n' || b0 == '\r') {
          if (s_ascii_len > 0) {
            s_ascii_buf[s_ascii_len] = '\0';
            handleAsciiCommand(s_ascii_buf);
            s_ascii_len = 0;
          }
        } else if (b0 >= 32 && b0 <= 126) {
          if (s_ascii_len < sizeof(s_ascii_buf) - 1) {
            s_ascii_buf[s_ascii_len++] = (char)b0;
          } else {
            s_ascii_len = 0;
          }
        } else {
          // Non-printable byte: clear ASCII accumulator
          s_ascii_len = 0;
        }
      }

      if (pos > 0) {
        if (pos < s_rx_len) {
          memmove(s_rx_buf, s_rx_buf + pos, s_rx_len - pos);
          s_rx_len -= pos;
        } else {
          s_rx_len = 0;
        }
      }
    }

    // 2. Process BNO086 IMU over SPI2 (if not fake data)
    if (!s_fake_data_active && s_imu.isInitialized()) {
      s_imu.update();
    }

    // 3. STM32 UART RX/TX now runs in the 400 Hz control task (Core 1).

    // Command Loss Watchdog:
    // 1) 150 ms dead-man switch for autonomous binary stream
    int64_t wdt_now_us = esp_timer_get_time();
    if (s_manual_override && !s_cli_override_active && !s_fake_data_active &&
        ((wdt_now_us - s_last_binary_cmd_us.load(std::memory_order_acquire)) >
         AUTO_CMD_TIMEOUT_US)) {
      s_manual_v = 0.0f;
      s_manual_steer = 0.0f;
      s_manual_override = false;
      s_drive_stopped = true;
    }
    // 2) 500 ms dead-man switch for CLI manual drive / BRAKE / BENCH mode
    if (!s_drive_stopped && (s_cli_override_active || s_fake_data_active) &&
        ((wdt_now_us - s_last_cli_drive_us.load(std::memory_order_acquire)) >
         CLI_DRIVE_TIMEOUT_US)) {
      s_manual_v = 0.0f;
      s_manual_override = false;
      s_cli_override_active = false;
      s_fake_data_active = false;
      s_drive_stopped = true;
    }

    // 4. Update Shared Sensor Inputs for Core 1
    SharedSensorInputs &inputs = s_sensorInputs.getWriteBuffer();
    inputs.fake_data_mode = s_fake_data_active;
    inputs.override_active = s_manual_override;
    inputs.target_v = s_manual_v;
    inputs.target_steer_rad = s_manual_steer;
    inputs.raw_servo_mode = s_manual_servo_direct && s_manual_servo_raw_abs;

    if (!s_fake_data_active) {
      const bool imu_fresh = s_imu.isFresh();
      inputs.imu_valid = imu_fresh;
      if (imu_fresh) {
        const auto &imu_data = s_imu.getData();
        inputs.gyro_y = imu_data.gyro_y;
        inputs.gyro_z = imu_data.gyro_z;
        inputs.gyro_seq = imu_data.gyro_seq;
        inputs.gyro_timestamp_us = imu_data.gyro_timestamp_us;
        inputs.accel_fwd = imu_data.lin_accel_x; // local body forward
        inputs.accel_lat = imu_data.lin_accel_y;
        inputs.accel_z = imu_data.lin_accel_z;
        inputs.roll_deg = imu_data.roll_deg;
        inputs.pitch_deg = imu_data.pitch_deg;
        inputs.yaw_deg = imu_data.yaw_deg;
      } else {
        inputs.gyro_y = 0.0f;
        inputs.gyro_z = 0.0f;
        inputs.gyro_seq = 0;
        inputs.gyro_timestamp_us = 0;
        inputs.accel_fwd = 0.0f;
        inputs.accel_lat = 0.0f;
        inputs.accel_z = 0.0f;
        inputs.roll_deg = 0.0f;
        inputs.pitch_deg = 0.0f;
        inputs.yaw_deg = 0.0f;
      }
    } else {
      inputs.imu_valid = true;
    }

    inputs.fl_rpm = s_stm32Link.getFL_RPM(); // mapped + signed (+ = chassis forward)
    inputs.fr_rpm = s_stm32Link.getFR_RPM();
    inputs.rl_rpm = s_stm32Link.getRL_RPM();
    inputs.rr_rpm = s_stm32Link.getRR_RPM();
    s_sensorInputs.commitWrite();

    // 5. Receive latest control outputs from Core 1 and dispatch to STM32s @
    // 400 Hz
    s_controlOutputs.updateRead();

    // 6. Periodic Binary Telemetry Dispatch to Pi 4 @ 100 Hz (10 ms period)
    static uint32_t s_last_pi_tx_ms = 0;
    static uint32_t s_telem_seq = 0;
    if (now - s_last_pi_tx_ms >= 10) {
      s_last_pi_tx_ms = now;
      const SharedControlOutputs &c = s_controlOutputs.getReadBuffer();
      const SharedSensorInputs &in = s_sensorInputs.getReadBuffer();

      ChassisTelemetryPacket pkt;
      pkt.sync[0] = MCU_UART_SYNC_1;
      pkt.sync[1] = MCU_UART_SYNC_2;
      pkt.msg_type = MSG_ID_CHASSIS_TELEM;
      pkt.payload_len = sizeof(pkt) - 5;
      pkt.seq = s_telem_seq++;
      pkt.timestamp_us = (uint32_t)esp_timer_get_time();

      const bool imu_online = s_fake_data_active ? s_imu.isInitialized() : s_imu.isFresh();
      const bool imu_telem_valid = s_fake_data_active || (imu_online && in.imu_valid);
      pkt.yaw_deg_x10 = imu_telem_valid ? (int16_t)(in.yaw_deg * 10.0f) : 0;
      pkt.pitch_deg_x10 = imu_telem_valid ? (int16_t)(in.pitch_deg * 10.0f) : 0;
      pkt.roll_deg_x10 = imu_telem_valid ? (int16_t)(in.roll_deg * 10.0f) : 0;
      pkt.gyro_z_mrad_s = imu_telem_valid ? (int16_t)(in.gyro_z * 1000.0f) : 0;
      pkt.accel_fwd_cm_s2 = imu_telem_valid ? (int16_t)(in.accel_fwd * 100.0f) : 0;
      pkt.accel_lat_cm_s2 = imu_telem_valid ? (int16_t)(in.accel_lat * 100.0f) : 0;

      pkt.steer_cmd_deg_x10 = (int16_t)(c.driver_steer_deg * 10.0f);
      pkt.steer_act_deg_x10 = (int16_t)(c.steer_deg * 10.0f);
      pkt.servo_pulse_us = (uint16_t)c.servo_pulse_us;
      pkt.v_cmd_mm_s = (int16_t)(c.rate_limited_v * 1000.0f);
      pkt.v_est_mm_s = (int16_t)(c.v_est * 1000.0f);

      pkt.fl_rpm_cmd = (int16_t)c.fl_target_rpm;
      pkt.fr_rpm_cmd = (int16_t)c.fr_target_rpm;
      pkt.rl_rpm_cmd = (int16_t)c.rl_target_rpm;
      pkt.rr_rpm_cmd = (int16_t)c.rr_target_rpm;
      pkt.fl_rpm_act = (int16_t)in.fl_rpm;
      pkt.fr_rpm_act = (int16_t)in.fr_rpm;
      pkt.rl_rpm_act = (int16_t)in.rl_rpm;
      pkt.rr_rpm_act = (int16_t)in.rr_rpm;

      pkt.slip_state = (uint8_t)c.slip_state;
      pkt.slip_ratio_pct = (int8_t)(c.slip_ratio * 100.0f);
      pkt.flags =
          (in.override_active ? FLAG_OVERRIDE_ACTIVE : 0) |
          (s_fake_data_active ? FLAG_BENCH_FAKE_DATA : 0) |
          (imu_online ? FLAG_IMU_ONLINE : 0) |
          (s_stm32Link.isFrontConnected() ? FLAG_STM32_FRONT_ONLINE : 0) |
          (s_stm32Link.isRearConnected() ? FLAG_STM32_REAR_ONLINE : 0) |
          (s_cli_override_active ? FLAG_MANUAL_OVERRIDE : 0) |
          (s_estop_latched ? FLAG_ESTOP_LATCHED : 0) |
          (s_drive_stopped ? FLAG_DRIVE_STOPPED : 0);

      pkt.checksum = mcu_calc_checksum((const uint8_t *)&pkt, sizeof(pkt) - 1);
      if (s_piSerial.availableForWrite() >= (int)sizeof(pkt)) {
        s_piSerial.write((const uint8_t *)&pkt, sizeof(pkt));
      }

      // Raw slip_ratio inputs, tagged with the chassis packet's seq so the Pi can pair them.
      // Separate message: an older Pi skips unknown ids and an older ESP32 simply never sends it.
      SlipDiagPacket diag;
      diag.sync[0] = MCU_UART_SYNC_1;
      diag.sync[1] = MCU_UART_SYNC_2;
      diag.msg_type = MSG_ID_SLIP_DIAG;
      diag.payload_len = sizeof(diag) - 5;
      diag.seq = pkt.seq;
      diag.diff_err_mrad_s = clamp_i16(c.slip_diff_err * 1000.0f);
      diag.axle_disc_mm_s = clamp_i16(c.slip_axle_disc * 1000.0f);
      diag.accel_mismatch_cm_s2 = clamp_i16(c.slip_accel_mismatch * 100.0f);
      diag.checksum = mcu_calc_checksum((const uint8_t *)&diag, sizeof(diag) - 1);
      if (s_piSerial.availableForWrite() >= (int)sizeof(diag)) {
        s_piSerial.write((const uint8_t *)&diag, sizeof(diag));
      }

      // Batched 400 Hz Core 1 control ticks (up to 2 batches per 10 ms tick to catch up bursts)
      for (int batch_i = 0; batch_i < 2; batch_i++) {
        uint32_t head = s_mcu400Head.load(std::memory_order_acquire);
        uint32_t tail = s_mcu400Tail.load(std::memory_order_relaxed);
        uint32_t avail = head - tail;
        if (avail == 0) {
          break;
        }
        if (avail > kMcu400RingSize) {
          tail = head - kMcu400RingSize;
          avail = kMcu400RingSize;
        }
        uint8_t cnt = (avail > MCU_400HZ_MAX_BATCH) ? (uint8_t)MCU_400HZ_MAX_BATCH : (uint8_t)avail;
        const size_t body_len = 5u + (size_t)cnt * sizeof(Mcu400HzSample);
        const size_t pkt_len = body_len + 1u;
        if (s_piSerial.availableForWrite() < (int)pkt_len) {
          break;
        }
        Mcu400HzBatchPacket batch;
        batch.sync[0] = MCU_UART_SYNC_1;
        batch.sync[1] = MCU_UART_SYNC_2;
        batch.msg_type = MSG_ID_MCU_400HZ_BATCH;
        batch.payload_len = (uint8_t)(1u + (size_t)cnt * sizeof(Mcu400HzSample));
        batch.count = cnt;
        for (uint8_t i = 0; i < cnt; i++) {
          batch.samples[i] = s_mcu400Ring[(tail + i) & (kMcu400RingSize - 1u)];
        }
        s_mcu400Tail.store(tail + cnt, std::memory_order_release);
        uint8_t *raw = (uint8_t *)&batch;
        raw[body_len] = mcu_calc_checksum(raw, body_len);
        s_piSerial.write(raw, pkt_len);
      }
    }

    // 6b. Compact STM32 Status & Calibration Telemetry JSON to Pi 4 (on change <= 5 Hz, or 1 Hz heartbeat)
    static uint32_t s_last_stm32_json_ms = 0;
    static uint64_t s_last_stm32_sig = 0xFFFFFFFFFFFFFFFFULL;
    {
      uint8_t f_on = s_stm32Link.isFrontConnected() ? 1U : 0U;
      uint8_t f_st = s_stm32Link.getFront().getStatusFlags();
      uint8_t f_pr = s_stm32Link.getFront().getCalibProgress();
      uint8_t r_on = s_stm32Link.isRearConnected() ? 1U : 0U;
      uint8_t r_st = s_stm32Link.getRear().getStatusFlags();
      uint8_t r_pr = s_stm32Link.getRear().getCalibProgress();
      uint8_t wmap = s_stm32Link.getWheelMap();
      uint64_t sig = ((uint64_t)wmap << 48) | ((uint64_t)f_on << 40) | ((uint64_t)f_st << 32) | ((uint64_t)f_pr << 24) |
                     ((uint64_t)r_on << 16) | ((uint64_t)r_st << 8)  | ((uint64_t)r_pr);
      bool changed = (sig != s_last_stm32_sig);
      bool due_change = changed && ((now - s_last_stm32_json_ms) >= 200U);
      bool due_hb = (now - s_last_stm32_json_ms) >= 1000U;
      if ((due_change || due_hb) && (s_piSerial.availableForWrite() >= 112)) {
        s_last_stm32_json_ms = now;
        s_last_stm32_sig = sig;
        s_piSerial.printf(
            "{\"stm32_telem\":1,\"f_on\":%u,\"f_st\":%u,\"f_pr\":%u,"
            "\"r_on\":%u,\"r_st\":%u,\"r_pr\":%u,\"wmap\":%u}\n",
            (unsigned)f_on, (unsigned)f_st, (unsigned)f_pr,
            (unsigned)r_on, (unsigned)r_st, (unsigned)r_pr, (unsigned)wmap);
      }
    }

    // 7. Periodic USB IMU JSON Stream (50 Hz when enabled via IMU_STREAM 1)
    static uint32_t s_last_imu_stream_ms = 0;
    if (s_imu_usb_stream && (now - s_last_imu_stream_ms >= 20)) {
      s_last_imu_stream_ms = now;
      if (s_imu.isFresh()) {
        const auto &d = s_imu.getData();
        Serial.printf(
            "{\"imu\":1,\"online\":1,\"qw\":%.4f,\"qx\":%.4f,\"qy\":%.4f,"
            "\"qz\":%.4f,\"r\":%.2f,\"p\":%.2f,\"y\":%.2f,\"ax\":%.2f,"
            "\"ay\":%.2f,\"az\":%.2f,\"gx\":%.3f,\"gy\":%.3f,\"gz\":%.3f,"
            "\"lax\":%.2f,\"lay\":%.2f,\"acc\":%u}\n",
            d.quat_w, d.quat_x, d.quat_y, d.quat_z, d.roll_deg, d.pitch_deg,
            d.yaw_deg, d.accel_x, d.accel_y, d.accel_z, d.gyro_x, d.gyro_y,
            d.gyro_z, d.lin_accel_x, d.lin_accel_y, d.quat_accuracy);
      } else {
        Serial.println(F("{\"imu\":1,\"online\":0}"));
      }
    }

    // 8. Periodic Benchmark Telemetry to Serial (every 500 ms = 2 Hz, bench
    // mode only)
    if (now - last_report_ms >= 500) {
      last_report_ms = now;
      if (s_fake_data_active && !s_manual_override) {
        const SharedControlOutputs &c = s_controlOutputs.getReadBuffer();
        float cpu_pct = (c.exec_us_avg / 2500.0f) * 100.0f;

        Serial.printf(
            "[400Hz BENCH] Cycles: %6u | T_exec: %5.2fus (min: %5.2f, max: "
            "%5.2f, avg: %5.2f) | CPU: %4.1f%% | Overruns: %u | v_est: "
            "%+.2fm/s | Steer: %+.1fdeg | PWM: %4.0fus\n",
            c.cycle_count, c.exec_us, c.exec_us_min, c.exec_us_max,
            c.exec_us_avg, cpu_pct, c.overrun_count, c.v_est, c.steer_deg,
            c.servo_pulse_us);
      }
    }

    // Low-latency 1ms polling cadence for dual STM32 UART link and Pi USB
    // telemetry
    vTaskDelay(pdMS_TO_TICKS(1));
  }
}

// =============================================================================
// Arduino Setup & Core Assignment
// =============================================================================
void setup() {
  // 1. Initialize Single Ackermann Steering Servo immediately (GPIO 21 @ 333 Hz LEDC)
  //    Load saved NVS trim first so the very first PWM pulse is already trimmed.
  {
    Preferences prefs;
    prefs.begin("servo_cfg", true);
    float saved_trim = prefs.getFloat("trim_us", 0.0f);
    float saved_lspan = prefs.getFloat("left_span_us", SERVO_PULSE_NEUTRAL_US - SERVO_PULSE_MIN_US);
    float saved_rspan = prefs.getFloat("right_span_us", SERVO_PULSE_MAX_US - SERVO_PULSE_NEUTRAL_US);
    float saved_max_steer = prefs.getFloat("max_steer_rad", VEHICLE_MAX_STEER_RAD);
    float saved_ack = prefs.getFloat("ackermann_pct", VEHICLE_ACKERMANN_PCT);
    for (int side = 0; side < 2; ++side) {
      constexpr int kMax = ElectronicDifferential4WD::kServoCurveMaxKnots;
      int cnt = prefs.getInt(side == 0 ? "curve_l_n" : "curve_r_n", 0);
      float buf[2 * kMax] = {};
      if (cnt > 0 && cnt <= kMax &&
          prefs.getBytes(side == 0 ? "curve_l" : "curve_r", buf, sizeof(buf)) == sizeof(buf)) {
        s_ediff.setServoCurve(side == 0, cnt, buf, buf + kMax);  // rejected if invalid -> linear
      }
    }
    prefs.end();
    if (!isnan(saved_trim)) {
      s_servo_trim_us = fmaxf(-500.0f, fminf(500.0f, saved_trim));
    }
    if (!isnan(saved_lspan) && saved_lspan >= 30.0f && saved_lspan <= 900.0f) {
      s_servo_left_span_us = saved_lspan;
    }
    if (!isnan(saved_rspan) && saved_rspan >= 30.0f && saved_rspan <= 900.0f) {
      s_servo_right_span_us = saved_rspan;
    }
    s_ediff.setServoSpans(s_servo_left_span_us, s_servo_right_span_us);
    if (!isnan(saved_max_steer) && saved_max_steer >= 0.15f && saved_max_steer <= 1.05f) {
      s_ediff.setMaxSteerRad(saved_max_steer);
    }
    if (!isnan(saved_ack) && saved_ack >= 0.0f && saved_ack <= 1.50f) {
      s_ediff.setAckermannPercent(saved_ack);
    }
  }
  s_servo.begin(SERVO_PULSE_NEUTRAL_US + s_servo_trim_us);

  Serial.setRxBufferSize(2048);
  Serial.setTxBufferSize(2048);
  Serial.begin(921600);
  Serial.setTimeout(0);
  delay(200);

  Serial.println(
      F("\n========================================================"));
  Serial.println(F("  FOLKRACE ESP32-S3 HIGH-PERFORMANCE MASTER CONTROLLER  "));
  Serial.println(F("  Deterministic 400Hz (2500us) Math + Dual-Core RTOS    "));
  Serial.println(F("  4WD Electronic Diff + 333Hz Servo + IMU Sensor Fusion "));
  Serial.println(F("========================================================"));
  Serial.printf(
      "[+] Ackermann Steering Servo Initialized on GPIO 21 (333 Hz, trim: %+.1f us).\n",
      s_servo_trim_us);

  // 2. Initialize Dual STM32 UART Links (UART1 Front, UART2 Rear @ 921,600
  // Baud)
  {
    Preferences prefs;
    prefs.begin("wheel_map", true);
    uint8_t saved_map = prefs.getUChar("map", WHEEL_MAP_DEFAULT);
    prefs.end();
    s_stm32Link.setWheelMap(saved_map);
  }
  s_stm32Link.begin(STM32_1_UART_BAUD, STM32_1_UART_RX_PIN, STM32_1_UART_TX_PIN,
                    STM32_2_UART_RX_PIN, STM32_2_UART_TX_PIN);
  Serial.println(
      F("[+] Dual STM32 FOC UART Links Initialized (UART1 & UART2 @ 921.6k)."));

  // 2b. Raspberry Pi 4 Direct USB Serial Link
  Serial.println(
      F("[+] Raspberry Pi 4 Direct USB Link Online (Serial @ 921.6k)."));

  // 3. Initialize BNO086 IMU over SPI2 (CS=10, INT=9, SCK=12, MOSI=11, MISO=13,
  // RST=14)
  if (s_imu.begin(IMU_SPI_CS_PIN, IMU_SPI_MISO_PIN, IMU_SPI_MOSI_PIN,
                  IMU_SPI_SCK_PIN, IMU_INT_PIN, IMU_RST_PIN)) {
    Serial.println(F("[+] BNO086 9-DOF IMU Connected over SPI2 Master."));
  } else {
    Serial.println(
        F("[!] BNO086 IMU not detected. Operating in live mode without IMU."));
  }

  // 4. Configure Task Watchdog and Pin Core 1 / Core 0 Tasks
  esp_task_wdt_init(2, true);
  s_core0_heartbeat_us.store(esp_timer_get_time(), std::memory_order_release);

  xTaskCreatePinnedToCore(realTimeControlTask, "RealTimeControl", 8192, nullptr,
                          24, // High priority (preempts background tasks)
                          &s_controlTaskHandle,
                          1 // Core 1 (APP CPU)
  );
  Serial.println(F("[+] Core 1 Control Task Launched (Priority 24, 400 Hz)."));

  // 5. Pin Core 0 Task: Asynchronous Communications, Sensor Polling & Telemetry
  // (Priority 15)
  xTaskCreatePinnedToCore(ioTask, "CommIO", 8192, nullptr,
                          15, // Medium priority
                          nullptr,
                          0 // Core 0 (PRO CPU)
  );
  Serial.println(
      F("[+] Core 0 I/O Task Launched (Priority 15, Asynchronous).\n"));
}

void loop() {
  // Main Arduino loop sleeps; tasks are handled by FreeRTOS on Core 0 and Core
  // 1
  vTaskDelay(pdMS_TO_TICKS(1000));
}
