#include "imu_bno08x.h"
#include "config.h"
#include <cmath>
#include <esp_timer.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

namespace {
constexpr uint64_t kUpdateTimeBudgetUs       = 4000ULL;    // Max 4 ms per update() call on Core 0
constexpr uint64_t kReenableSettleUs         = 15000ULL;   // Non-blocking settle after hasReset()
constexpr uint64_t kFeatureSendTimeoutUs     = 80000ULL;   // Max wait for INT==LOW per feature send before RST
constexpr uint64_t kRstLowHoldUs             = 5000ULL;    // Hardware RST active-LOW hold (datasheet min << 2 ms)
constexpr uint64_t kBootMinWaitUs            = 25000ULL;   // Ignore reset-edge noise right after RST HIGH
constexpr uint64_t kBootMaxWaitUs            = 250000ULL;  // Max wait for post-RST boot INT (~104 ms typ)
constexpr uint64_t kBootDrainTimeoutUs       = 100000ULL;  // Max wait to drain startup reset packet
constexpr uint64_t kStaleRecoveryTriggerUs   = 200000ULL;  // Silent > 200 ms -> hardware RST recovery
constexpr uint64_t kFastCooldownUs           = 500000ULL;  // 500 ms backoff for attempts 1..3
constexpr uint64_t kSlowCooldownUs           = 3000000ULL; // 3 s backoff for attempts 4..6
constexpr uint64_t kOfflinePollIntervalUs    = 50000ULL;   // Rate-limit polling if sensor stays dead
constexpr uint32_t kMaxFastRecoveries        = 3U;
constexpr uint32_t kMaxTotalRecoveries       = 6U;
} // namespace

BNO08xIMU::BNO08xIMU() {
}

BNO08xIMU::~BNO08xIMU() {
}

bool BNO08xIMU::begin(int csPin, int misoPin, int mosiPin, int sckPin, int intPin, int rstPin) {
    Serial.println(F("\n========================================================"));
    Serial.println(F(" [BNO08x IMU] SparkFun Hardware SPI Driver Initialization"));
    Serial.println(F("========================================================"));
    Serial.printf(" [Config] CS=%d, INT=%d, RST=%d, SCK=%d, MISO=%d, MOSI=%d\n",
                  csPin, intPin, rstPin, sckPin, misoPin, mosiPin);

    // Initialize ESP32-S3 Hardware SPI bus
    SPI.begin(sckPin, misoPin, mosiPin, csPin);
    runtime_nonblocking_ = false;
    recovery_state_ = RECOVERY_IDLE;
    has_valid_report_ = false;
    last_report_us_ = 0;
    stale_cleared_ = false;
    recovery_attempts_ = 0;
    reset_count_ = 0;

    // Attempt 1: Standard Pin Assignment (CS=10, INT=9)
    Serial.printf(" [SPI Attempt 1/2] Connecting with CS=%d, INT=%d, RST=%d...\n", csPin, intPin, rstPin);
    if (bno08x_.beginSPI(csPin, 255, intPin, rstPin, 3000000, SPI)) {
        Serial.println(F(" [SUCCESS] SparkFun BNO08x Connected over SPI (CS=10, INT=9)!"));
        cs_pin_ = csPin;
        int_pin_ = intPin;
        rst_pin_ = rstPin;
        initialized_ = true;
        recovery_state_ts_us_ = (uint64_t)esp_timer_get_time();
        delay(100);
        setReportModeUs(REPORT_MODE_FUSION_GAME, DEFAULT_IMU_INTERVAL_US);
        return true;
    }

    // Attempt 2: Swapped Pin Assignment (CS=9, INT=10)
    Serial.printf(" [SPI Attempt 2/2] Swapping pins CS=%d, INT=%d, RST=%d...\n", intPin, csPin, rstPin);
    if (bno08x_.beginSPI(intPin, 255, csPin, rstPin, 3000000, SPI)) {
        Serial.println(F(" [SUCCESS] SparkFun BNO08x Connected over SPI (Swapped Pins CS=9, INT=10)!"));
        cs_pin_ = intPin;
        int_pin_ = csPin;
        rst_pin_ = rstPin;
        initialized_ = true;
        recovery_state_ts_us_ = (uint64_t)esp_timer_get_time();
        delay(100);
        setReportModeUs(REPORT_MODE_FUSION_GAME, DEFAULT_IMU_INTERVAL_US);
        return true;
    }

    Serial.println(F(" [ERROR] Unable to establish SPI link with BNO08x IMU over CS=10/INT=9 or CS=9/INT=10."));
    initialized_ = false;
    return false;
}

void BNO08xIMU::disableAllReports() {
    if (!initialized_) return;
}

bool BNO08xIMU::setFeatureReportRateUs(uint8_t reportID, uint32_t intervalUs, uint32_t specificConfig) {
    bno08x_.shtpData[0] = SHTP_REPORT_SET_FEATURE_COMMAND;
    bno08x_.shtpData[1] = reportID;
    bno08x_.shtpData[2] = 0;
    bno08x_.shtpData[3] = 0;
    bno08x_.shtpData[4] = 0;
    bno08x_.shtpData[5] = (intervalUs >> 0) & 0xFF;
    bno08x_.shtpData[6] = (intervalUs >> 8) & 0xFF;
    bno08x_.shtpData[7] = (intervalUs >> 16) & 0xFF;
    bno08x_.shtpData[8] = (intervalUs >> 24) & 0xFF;
    bno08x_.shtpData[9] = 0;
    bno08x_.shtpData[10] = 0;
    bno08x_.shtpData[11] = 0;
    bno08x_.shtpData[12] = 0;
    bno08x_.shtpData[13] = (specificConfig >> 0) & 0xFF;
    bno08x_.shtpData[14] = (specificConfig >> 8) & 0xFF;
    bno08x_.shtpData[15] = (specificConfig >> 16) & 0xFF;
    bno08x_.shtpData[16] = (specificConfig >> 24) & 0xFF;
    return bno08x_.sendPacket(CHANNEL_CONTROL, 17);
}

bool BNO08xIMU::trySendFeatureReportRateUs(uint8_t reportID, uint32_t intervalUs, uint32_t specificConfig) {
    // BNO08x SHTP-SPI holds INT (HINTN) LOW until host drives CS LOW. Checking INT == LOW
    // before sendPacket() guarantees SparkFun's waitForSPI() returns immediately (0 ms delay)
    // instead of blocking for 125 ms when the sensor is silent.
    if (int_pin_ >= 0 && digitalRead(int_pin_) != LOW) {
        return false;
    }
    return setFeatureReportRateUs(reportID, intervalUs, specificConfig);
}

void BNO08xIMU::buildFeatureList(ReportMode mode, uint32_t intervalUs) {
    if (intervalUs < 2000U) intervalUs = 2000U;
    current_mode_ = mode;
    report_interval_us_ = intervalUs;

    uint32_t fusion_us = (intervalUs < 5000U) ? 5000U : intervalUs;   // Game RV / Gravity max 200 Hz to preserve SH-2 CPU headroom
    uint32_t aux_us = (intervalUs < 10000U) ? 10000U : intervalUs;     // Raw accel & mag capped at 100 Hz

    pending_feature_count_ = 0;
    pending_feature_idx_ = 0;
    auto pushFeature = [&](uint8_t id, uint32_t us, uint32_t cfg = 0) {
        if (pending_feature_count_ < kMaxPendingFeatures) {
            PendingFeature &f = pending_features_[pending_feature_count_++];
            f.report_id = id;
            f.interval_us = us;
            f.specific_config = cfg;
        }
    };

    // Always enable the fastest report (gyro) first so 400 Hz INT pulses immediately keep
    // the SPI channel active for subsequent non-blocking feature commands.
    switch (mode) {
        case REPORT_MODE_FUSION_GAME:
            pushFeature(SENSOR_REPORTID_GYROSCOPE, intervalUs);
            pushFeature(SENSOR_REPORTID_LINEAR_ACCELERATION, intervalUs);
            pushFeature(SENSOR_REPORTID_GAME_ROTATION_VECTOR, fusion_us);
            pushFeature(SENSOR_REPORTID_ACCELEROMETER, aux_us);
            break;

        case REPORT_MODE_FUSION_9AXIS:
            pushFeature(SENSOR_REPORTID_GYROSCOPE, intervalUs);
            pushFeature(SENSOR_REPORTID_LINEAR_ACCELERATION, intervalUs);
            pushFeature(SENSOR_REPORTID_ROTATION_VECTOR, fusion_us);
            pushFeature(SENSOR_REPORTID_ACCELEROMETER, aux_us);
            pushFeature(SENSOR_REPORTID_MAGNETIC_FIELD, aux_us);
            break;

        case REPORT_MODE_FILTERED_IMU:
            pushFeature(SENSOR_REPORTID_GYROSCOPE, intervalUs);
            pushFeature(SENSOR_REPORTID_LINEAR_ACCELERATION, intervalUs);
            pushFeature(SENSOR_REPORTID_ACCELEROMETER, aux_us);
            pushFeature(SENSOR_REPORTID_GRAVITY, fusion_us);
            break;

        case REPORT_MODE_RAW_MEMS:
            pushFeature(SENSOR_REPORTID_UNCALIBRATED_GYRO, intervalUs);
            pushFeature(SENSOR_REPORTID_ACCELEROMETER, intervalUs);
            pushFeature(SENSOR_REPORTID_MAGNETIC_FIELD, aux_us);
            break;

        case REPORT_MODE_ALL:
            pushFeature(SENSOR_REPORTID_GYROSCOPE, intervalUs);
            pushFeature(SENSOR_REPORTID_LINEAR_ACCELERATION, intervalUs);
            pushFeature(SENSOR_REPORTID_GAME_ROTATION_VECTOR, fusion_us);
            pushFeature(SENSOR_REPORTID_ROTATION_VECTOR, aux_us);
            pushFeature(SENSOR_REPORTID_ACCELEROMETER, aux_us);
            pushFeature(SENSOR_REPORTID_MAGNETIC_FIELD, aux_us);
            pushFeature(SENSOR_REPORTID_GRAVITY, aux_us);
            break;
    }
}

void BNO08xIMU::queueFeatureReenable(uint64_t now_us, bool wait_settle) {
    buildFeatureList(current_mode_, report_interval_us_);
    recovery_state_ = wait_settle ? RECOVERY_WAIT_REENABLE : RECOVERY_SEND_FEATURES;
    recovery_state_ts_us_ = now_us;
}

void BNO08xIMU::startHardwareReset(uint64_t now_us) {
    clearStaleKinematics();
    if (recovery_attempts_ >= kMaxTotalRecoveries) {
        recovery_state_ = RECOVERY_IDLE;
        recovery_state_ts_us_ = now_us;
        return;
    }
    recovery_attempts_++;
    if (rst_pin_ >= 0) {
        Serial.printf("[BNO08x IMU] Recovery attempt %u/%u: pulsing RST (GPIO %d)...\n",
                      (unsigned)recovery_attempts_, (unsigned)kMaxTotalRecoveries, rst_pin_);
        pinMode(rst_pin_, OUTPUT);
        digitalWrite(rst_pin_, LOW);
        recovery_state_ = RECOVERY_RST_LOW;
        recovery_state_ts_us_ = now_us;
        boot_packets_drained_ = 0;
    } else {
        Serial.printf("[BNO08x IMU] Recovery attempt %u/%u (no RST pin): cooldown before re-enable...\n",
                      (unsigned)recovery_attempts_, (unsigned)kMaxTotalRecoveries);
        recovery_state_ = RECOVERY_COOLDOWN;
        recovery_state_ts_us_ = now_us;
    }
}

void BNO08xIMU::clearStaleKinematics() {
    data_.accel_x = 0.0f;
    data_.accel_y = 0.0f;
    data_.accel_z = 0.0f;
    data_.gyro_x = 0.0f;
    data_.gyro_y = 0.0f;
    data_.gyro_z = 0.0f;
    data_.lin_accel_x = 0.0f;
    data_.lin_accel_y = 0.0f;
    data_.lin_accel_z = 0.0f;
    data_.updated = false;
    stale_cleared_ = true;
}

bool BNO08xIMU::isFresh(uint64_t now_us, uint64_t max_age_us) const {
    if (!initialized_ || !has_valid_report_ || recovery_state_ != RECOVERY_IDLE) {
        return false;
    }
    if (now_us == 0) {
        now_us = (uint64_t)esp_timer_get_time();
    }
    if (now_us < last_report_us_) {
        return true;
    }
    return (now_us - last_report_us_) <= max_age_us;
}

void BNO08xIMU::requestRecovery() {
    if (!initialized_) return;
    recovery_attempts_ = 0;
    uint64_t now_us = (uint64_t)esp_timer_get_time();
    if (rst_pin_ >= 0) {
        startHardwareReset(now_us);
    } else {
        clearStaleKinematics();
        queueFeatureReenable(now_us, false);
    }
}

void BNO08xIMU::setReportMode(ReportMode mode, uint32_t intervalMs) {
    uint32_t clampedMs = (intervalMs == 0U) ? 1U : intervalMs;
    setReportModeUs(mode, clampedMs * 1000U);
}

void BNO08xIMU::setReportModeUs(ReportMode mode, uint32_t intervalUs) {
    if (!initialized_) return;

    buildFeatureList(mode, intervalUs);

    uint32_t rate_hz = 1000000U / report_interval_us_;
    uint32_t fusion_us = (report_interval_us_ < 5000U) ? 5000U : report_interval_us_;

    if (runtime_nonblocking_) {
        // Non-blocking runtime reconfiguration: drain feature commands 1 packet per tick when INT==LOW
        recovery_state_ = RECOVERY_SEND_FEATURES;
        recovery_state_ts_us_ = (uint64_t)esp_timer_get_time();
        return;
    }

    Serial.printf("[BNO08x IMU] Enabling Report Mode %d (Gyro/LinAcc: %u us / %u Hz, Fusion: %u us)...\n",
                  (int)mode, report_interval_us_, rate_hz, fusion_us);

    for (uint8_t i = 0; i < pending_feature_count_; ++i) {
        setFeatureReportRateUs(pending_features_[i].report_id,
                               pending_features_[i].interval_us,
                               pending_features_[i].specific_config);
    }
    pending_feature_idx_ = pending_feature_count_;
}

// Rotate a 3D vector from IMU sensor frame to Robot Body frame (+X Forward, +Y Left, +Z Up).
// IMU_MOUNT_VERSION (config.h) selects the chassis mount.
static constexpr float kInvSqrt2 = 0.70710678118654752f;
#if IMU_MOUNT_VERSION == 1
// V1: IMU +X Left (+Y_body), +Y Back (-X_body), +Z Up (+Z_body). R = Rz(+90 deg).
static inline void rotateImuToBody(float ix, float iy, float iz, float &bx, float &by, float &bz) {
    bx = -iy;
    by = ix;
    bz = iz;
}
// Body orientation q_b = kQuatWorld * q_sensor * kQuatMount, kQuatMount = q(R^T)
static constexpr float kQuatMount[4] = {kInvSqrt2, 0.0f, 0.0f, -kInvSqrt2};
#elif IMU_MOUNT_VERSION == 2
// V2: IMU +X Right (-Y_body), +Y Back (-X_body), +Z Down (-Z_body).
// R = 180 deg about (1,-1,0)/sqrt2 (symmetric: R^T = R).
static inline void rotateImuToBody(float ix, float iy, float iz, float &bx, float &by, float &bz) {
    bx = -iy;
    by = -ix;
    bz = -iz;
}
static constexpr float kQuatMount[4] = {0.0f, kInvSqrt2, -kInvSqrt2, 0.0f};
#else
#error "IMU_MOUNT_VERSION must be 1 (V1 chassis) or 2 (V2 chassis)"
#endif
// World-frame yaw reference kept identical to the legacy V1 remap (Rz(+90 deg)),
// so heading continuity / yaw offsets do not shift between mounts.
static constexpr float kQuatWorld[4] = {kInvSqrt2, 0.0f, 0.0f, kInvSqrt2};

static inline void quatMul(const float a[4], const float b[4], float out[4]) {
    out[0] = a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3];
    out[1] = a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2];
    out[2] = a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1];
    out[3] = a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0];
}

// Sensor orientation quaternion (sensor -> world) to body orientation (body -> world).
// A proper frame change (right-multiply by the mount), not a conjugation: with a
// flipped (Z-down) board, conjugation would also flip the world frame and invert yaw.
static inline void sensorQuatToBody(float qw, float qx, float qy, float qz, float out[4]) {
    const float qs[4] = {qw, qx, qy, qz};
    float tmp[4];
    quatMul(qs, kQuatMount, tmp);
    quatMul(kQuatWorld, tmp, out);
}

void BNO08xIMU::stepRecovery(uint64_t now_us) {
    uint64_t elapsed_us = (now_us >= recovery_state_ts_us_) ? (now_us - recovery_state_ts_us_) : 0ULL;

    switch (recovery_state_) {
        case RECOVERY_WAIT_REENABLE:
            if (elapsed_us >= kReenableSettleUs) {
                recovery_state_ = RECOVERY_SEND_FEATURES;
                recovery_state_ts_us_ = now_us;
            }
            break;

        case RECOVERY_SEND_FEATURES:
            if (pending_feature_idx_ >= pending_feature_count_) {
                (void)bno08x_.hasReset();
                recovery_state_ = RECOVERY_IDLE;
                recovery_state_ts_us_ = now_us;
                break;
            }
            // Send at most 1 feature packet per update() tick, and ONLY when INT == LOW
            // so SparkFun's sendPacket() never blocks in waitForSPI().
            if (trySendFeatureReportRateUs(pending_features_[pending_feature_idx_].report_id,
                                           pending_features_[pending_feature_idx_].interval_us,
                                           pending_features_[pending_feature_idx_].specific_config)) {
                pending_feature_idx_++;
                recovery_state_ts_us_ = now_us;
                if (pending_feature_idx_ >= pending_feature_count_) {
                    (void)bno08x_.hasReset();
                    recovery_state_ = RECOVERY_IDLE;
                }
            } else if (elapsed_us >= kFeatureSendTimeoutUs) {
                // Sensor is not asserting INT (e.g. startup packets already drained or bus frozen).
                // Escalate to bounded non-blocking hardware RST pulse.
                startHardwareReset(now_us);
            }
            break;

        case RECOVERY_RST_LOW:
            if (elapsed_us >= kRstLowHoldUs) {
                if (rst_pin_ >= 0) {
                    digitalWrite(rst_pin_, HIGH);
                }
                recovery_state_ = RECOVERY_WAIT_BOOT;
                recovery_state_ts_us_ = now_us;
                boot_packets_drained_ = 0;
            }
            break;

        case RECOVERY_WAIT_BOOT:
            if (elapsed_us >= kBootMinWaitUs && (int_pin_ < 0 || digitalRead(int_pin_) == LOW)) {
                // Consume mandatory SHTP Advertisement packet (1 packet, non-blocking since INT==LOW)
                (void)bno08x_.receivePacket();
                (void)bno08x_.hasReset();
                boot_packets_drained_ = 1;
                recovery_state_ = RECOVERY_DRAIN_BOOT;
                recovery_state_ts_us_ = now_us;
            } else if (elapsed_us >= kBootMaxWaitUs) {
                recovery_state_ = RECOVERY_COOLDOWN;
                recovery_state_ts_us_ = now_us;
            }
            break;

        case RECOVERY_DRAIN_BOOT:
            if (int_pin_ < 0 || digitalRead(int_pin_) == LOW) {
                // Consume Reset Complete packet, leaving Unsolicited Init to assert INT==LOW
                // for our first SET_FEATURE_COMMAND.
                (void)bno08x_.receivePacket();
                (void)bno08x_.hasReset();
                boot_packets_drained_++;
                if (boot_packets_drained_ >= 2) {
                    queueFeatureReenable(now_us, false);
                } else {
                    recovery_state_ts_us_ = now_us;
                }
            } else if (elapsed_us >= kBootDrainTimeoutUs) {
                queueFeatureReenable(now_us, false);
            }
            break;

        case RECOVERY_COOLDOWN: {
            uint64_t cooldown_us = (recovery_attempts_ <= kMaxFastRecoveries)
                                       ? kFastCooldownUs
                                       : kSlowCooldownUs;
            if (elapsed_us >= cooldown_us) {
                if (recovery_attempts_ < kMaxTotalRecoveries) {
                    startHardwareReset(now_us);
                } else {
                    recovery_state_ = RECOVERY_IDLE;
                    recovery_state_ts_us_ = now_us;
                }
            }
            break;
        }

        case RECOVERY_IDLE:
        default:
            break;
    }
}

bool BNO08xIMU::update() {
    if (!initialized_) return false;
    runtime_nonblocking_ = true;

    const uint64_t start_us = (uint64_t)esp_timer_get_time();

    // Non-blocking recovery state machine (never calls delay() or unbounded waitForSPI())
    if (recovery_state_ != RECOVERY_IDLE) {
        stepRecovery(start_us);
        return false;
    }

    // Check if BNO08x reported a reset event before draining
    if (bno08x_.hasReset()) {
        reset_count_++;
        recovery_attempts_ = 0;
        clearStaleKinematics();
        Serial.println(F("[BNO08x IMU] WARNING: BNO08x reset detected; scheduling non-blocking re-enable..."));
        queueFeatureReenable(start_us, true);
        return false;
    }

    // If sensor is offline and recoveries are exhausted, rate-limit SPI polling so a severed/floating
    // bus cannot burn Core 0 CPU cycles.
    const bool exhausted_offline = (!isFresh(start_us) && recovery_attempts_ >= kMaxTotalRecoveries);
    if (exhausted_offline && (start_us - last_offline_poll_us_) < kOfflinePollIntervalUs) {
        return false;
    }
    if (exhausted_offline) {
        last_offline_poll_us_ = start_us;
    }

    bool got_new_data = false;

    // Drain pending SHTP packets (bounded by both packet count AND 4 ms wall-clock budget)
    uint16_t report_id = 0;
    int drained = 0;
    const int max_drain = exhausted_offline ? 1 : 8;
    while (drained++ < max_drain) {
        if (drained > 1 && (((uint64_t)esp_timer_get_time() - start_us) >= kUpdateTimeBudgetUs)) {
            break;
        }
        report_id = bno08x_.getReadings();
        if (report_id == 0) {
            if (bno08x_.hasReset()) {
                reset_count_++;
                recovery_attempts_ = 0;
                clearStaleKinematics();
                Serial.println(F("[BNO08x IMU] WARNING: BNO08x reset packet received; scheduling non-blocking re-enable..."));
                queueFeatureReenable((uint64_t)esp_timer_get_time(), true);
                return false;
            }
            break;
        }

        uint64_t pkt_us = (uint64_t)esp_timer_get_time();
        bool is_sensor_report = true;

        switch (report_id) {
            case SENSOR_REPORTID_ROTATION_VECTOR:
            case SENSOR_REPORTID_GAME_ROTATION_VECTOR:
            case SENSOR_REPORTID_AR_VR_STABILIZED_ROTATION_VECTOR:
            case SENSOR_REPORTID_AR_VR_STABILIZED_GAME_ROTATION_VECTOR: {
                float qb[4];
                sensorQuatToBody(bno08x_.getQuatReal(), bno08x_.getQuatI(), bno08x_.getQuatJ(),
                                 bno08x_.getQuatK(), qb);
                float qw = qb[0];
                float qx = qb[1];
                float qy = qb[2];
                float qz = qb[3];
                float qnorm = sqrtf(qw * qw + qx * qx + qy * qy + qz * qz);
                if (qnorm > 1e-6f) {
                    float inv = 1.0f / qnorm;
                    qw *= inv;
                    qx *= inv;
                    qy *= inv;
                    qz *= inv;
                }
                data_.quat_w = qw;
                data_.quat_x = qx;
                data_.quat_y = qy;
                data_.quat_z = qz;
                convertQuaternionToEuler(qw, qx, qy, qz, data_.roll_deg, data_.pitch_deg, data_.yaw_deg);
                data_.quat_accuracy = bno08x_.getQuatRadianAccuracy();
                break;
            }

            case SENSOR_REPORTID_ACCELEROMETER:
                rotateImuToBody(bno08x_.getAccelX(), bno08x_.getAccelY(), bno08x_.getAccelZ(),
                                data_.accel_x, data_.accel_y, data_.accel_z);
                break;

            case SENSOR_REPORTID_GYROSCOPE:
                rotateImuToBody(bno08x_.getGyroX(), bno08x_.getGyroY(), bno08x_.getGyroZ(),
                                data_.gyro_x, data_.gyro_y, data_.gyro_z);
                data_.gyro_seq++;
                data_.gyro_timestamp_us = pkt_us;
                break;

            case SENSOR_REPORTID_UNCALIBRATED_GYRO:
                rotateImuToBody(bno08x_.getUncalibratedGyroX(), bno08x_.getUncalibratedGyroY(), bno08x_.getUncalibratedGyroZ(),
                                data_.gyro_x, data_.gyro_y, data_.gyro_z);
                data_.gyro_seq++;
                data_.gyro_timestamp_us = pkt_us;
                break;

            case SENSOR_REPORTID_MAGNETIC_FIELD:
                rotateImuToBody(bno08x_.getMagX(), bno08x_.getMagY(), bno08x_.getMagZ(),
                                data_.mag_x, data_.mag_y, data_.mag_z);
                break;

            case SENSOR_REPORTID_LINEAR_ACCELERATION:
                rotateImuToBody(bno08x_.getLinAccelX(), bno08x_.getLinAccelY(), bno08x_.getLinAccelZ(),
                                data_.lin_accel_x, data_.lin_accel_y, data_.lin_accel_z);
                data_.lin_accel_seq++;
                data_.lin_accel_timestamp_us = pkt_us;
                break;

            case SENSOR_REPORTID_GRAVITY:
                rotateImuToBody(bno08x_.getGravityX(), bno08x_.getGravityY(), bno08x_.getGravityZ(),
                                data_.gravity_x, data_.gravity_y, data_.gravity_z);
                break;

            default:
                is_sensor_report = false;
                break;
        }

        if (is_sensor_report) {
            got_new_data = true;
            has_valid_report_ = true;
            last_report_us_ = pkt_us;
            data_.last_report_us = pkt_us;
            data_.last_update_ms = millis();
            data_.updated = true;
            stale_cleared_ = false;
            recovery_attempts_ = 0;
        }

        // Catch reset-complete packet immediately inside the drain loop
        if (bno08x_.hasReset()) {
            reset_count_++;
            recovery_attempts_ = 0;
            clearStaleKinematics();
            Serial.println(F("[BNO08x IMU] WARNING: BNO08x reset detected during drain; scheduling non-blocking re-enable..."));
            queueFeatureReenable(pkt_us, true);
            return false;
        }
    }

    // Staleness check & automatic bounded hardware RST recovery if reports stop arriving
    const uint64_t end_us = (uint64_t)esp_timer_get_time();
    if (!isFresh(end_us)) {
        if (!stale_cleared_) {
            clearStaleKinematics();
        }
        uint64_t ref_ts_us = has_valid_report_ ? last_report_us_ : recovery_state_ts_us_;
        if (recovery_state_ts_us_ > ref_ts_us) {
            ref_ts_us = recovery_state_ts_us_;
        }
        if (recovery_attempts_ < kMaxTotalRecoveries &&
            end_us >= ref_ts_us &&
            (end_us - ref_ts_us) >= kStaleRecoveryTriggerUs) {
            startHardwareReset(end_us);
        }
    }

    return got_new_data;
}

void BNO08xIMU::convertQuaternionToEuler(float w, float x, float y, float z, float &roll, float &pitch, float &yaw) {
    float sinr_cosp = 2.0f * (w * x + y * z);
    float cosr_cosp = 1.0f - 2.0f * (x * x + y * y);
    roll = atan2(sinr_cosp, cosr_cosp) * (180.0f / M_PI);

    float sinp = 2.0f * (w * y - z * x);
    if (fabs(sinp) >= 1.0f)
        pitch = copysign(90.0f, sinp);
    else
        pitch = asin(sinp) * (180.0f / M_PI);

    float siny_cosp = 2.0f * (w * z + x * y);
    float cosy_cosp = 1.0f - 2.0f * (y * y + z * z);
    yaw = atan2(siny_cosp, cosy_cosp) * (180.0f / M_PI);
}

void BNO08xIMU::printMenu(Stream &out) {
    out.println(F("\n=============================================="));
    out.println(F("     BNO08x IMU Interactive Report Menu       "));
    out.println(F("=============================================="));
    out.println(F(" [1] Mode 1: 6-DOF Game Rotation Vector (Quaternion + Roll/Pitch/Yaw)"));
    out.println(F(" [2] Mode 2: 9-DOF Rotation Vector (Mag Integrated)"));
    out.println(F(" [3] Mode 3: Filtered IMU (Accel, Gyro, LinAccel, Gravity)"));
    out.println(F(" [4] Mode 4: Raw MEMS Counts (Raw Accel, Gyro, Mag)"));
    out.println(F(" [5] Mode 5: ALL Reports Active (Full Telemetry)"));
    out.println(F(" [+] Increase Rate (up to 400Hz)"));
    out.println(F(" [-] Decrease Rate (down to 50Hz)"));
    out.println(F(" [0] Reset Rate to Default (400Hz / 2500us)"));
    out.println(F(" [m] Display Menu"));
    out.println(F("==============================================\n"));
}

void BNO08xIMU::printCurrentReadings(Stream &out) {
    if (!initialized_) {
        out.println(F("[IMU] Hardware Not Initialized! Retry in progress..."));
        return;
    }

    switch (current_mode_) {
        case REPORT_MODE_FUSION_GAME:
        case REPORT_MODE_FUSION_9AXIS:
            out.printf("[FUSION %s] Quat (W:%.3f X:%.3f Y:%.3f Z:%.3f) | R: %6.2f°  P: %6.2f°  Y: %6.2f°\n",
                       (current_mode_ == REPORT_MODE_FUSION_GAME) ? "6DOF" : "9DOF",
                       data_.quat_w, data_.quat_x, data_.quat_y, data_.quat_z,
                       data_.roll_deg, data_.pitch_deg, data_.yaw_deg);
            break;

        case REPORT_MODE_FILTERED_IMU:
            out.printf("[FILTERED] Accel(m/s²): [%6.2f %6.2f %6.2f] | Gyro(rad/s): [%6.2f %6.2f %6.2f] | LinAcc: [%6.2f %6.2f %6.2f]\n",
                       data_.accel_x, data_.accel_y, data_.accel_z,
                       data_.gyro_x, data_.gyro_y, data_.gyro_z,
                       data_.lin_accel_x, data_.lin_accel_y, data_.lin_accel_z);
            break;

        case REPORT_MODE_RAW_MEMS:
            out.printf("[RAW MEMS] RawAccel: [%6d %6d %6d] | RawGyro: [%6d %6d %6d] | RawMag: [%6d %6d %6d]\n",
                       data_.raw_accel_x, data_.raw_accel_y, data_.raw_accel_z,
                       data_.raw_gyro_x, data_.raw_gyro_y, data_.raw_gyro_z,
                       data_.raw_mag_x, data_.raw_mag_y, data_.raw_mag_z);
            break;

        case REPORT_MODE_ALL:
            out.printf("[ALL TELEMETRY] R:%6.1f° P:%6.1f° Y:%6.1f° | Accel:[%.1f %.1f %.1f] | Gyro:[%.2f %.2f %.2f]\n",
                       data_.roll_deg, data_.pitch_deg, data_.yaw_deg,
                       data_.accel_x, data_.accel_y, data_.accel_z,
                       data_.gyro_x, data_.gyro_y, data_.gyro_z);
            break;
    }
}

void BNO08xIMU::handleSerialCommand(char cmd, Stream &out) {
    switch (cmd) {
        case '1':
            setReportModeUs(REPORT_MODE_FUSION_GAME, report_interval_us_);
            out.println(F("[BNO08x] Switched to Mode 1: 6-DOF Game Rotation Vector."));
            break;
        case '2':
            setReportModeUs(REPORT_MODE_FUSION_9AXIS, report_interval_us_);
            out.println(F("[BNO08x] Switched to Mode 2: 9-DOF Rotation Vector."));
            break;
        case '3':
            setReportModeUs(REPORT_MODE_FILTERED_IMU, report_interval_us_);
            out.println(F("[BNO08x] Switched to Mode 3: Filtered IMU (Accel/Gyro/LinAccel)."));
            break;
        case '4':
            setReportModeUs(REPORT_MODE_RAW_MEMS, report_interval_us_);
            out.println(F("[BNO08x] Switched to Mode 4: Raw MEMS Counts."));
            break;
        case '5':
            setReportModeUs(REPORT_MODE_ALL, report_interval_us_);
            out.println(F("[BNO08x] Switched to Mode 5: ALL Reports Active."));
            break;
        case 't':
        case 'T':
            tareAllAxes(out);
            break;
        case 'z':
        case 'Z':
            tareYawOnly(out);
            break;
        case 'p':
        case 'P':
            saveTare(out);
            break;
        case 'c':
        case 'C':
            clearTare(out);
            break;
        case 'r':
        case 'R':
            requestRecovery();
            out.println(F("[BNO08x] Non-blocking IMU recovery scheduled."));
            break;
        case '+':
        case 'h': // Step up: 50Hz -> 100Hz -> 200Hz -> 400Hz
            if (report_interval_us_ > 10000U) {
                report_interval_us_ = 10000U;
            } else if (report_interval_us_ > 5000U) {
                report_interval_us_ = 5000U;
            } else {
                report_interval_us_ = DEFAULT_IMU_INTERVAL_US;
            }
            setReportModeUs(current_mode_, report_interval_us_);
            out.printf("[BNO08x] Rate updated to %u Hz (%u us).\n",
                       1000000U / report_interval_us_, report_interval_us_);
            break;
        case '-':
        case 'l': // Step down: 400Hz -> 200Hz -> 100Hz -> 50Hz
            if (report_interval_us_ < 5000U) {
                report_interval_us_ = 5000U;
            } else if (report_interval_us_ < 10000U) {
                report_interval_us_ = 10000U;
            } else {
                report_interval_us_ = 20000U;
            }
            setReportModeUs(current_mode_, report_interval_us_);
            out.printf("[BNO08x] Rate updated to %u Hz (%u us).\n",
                       1000000U / report_interval_us_, report_interval_us_);
            break;
        case '0': // Default (400Hz)
            report_interval_us_ = DEFAULT_IMU_INTERVAL_US;
            setReportModeUs(current_mode_, report_interval_us_);
            out.println(F("[BNO08x] Rate updated to 400Hz (2500 us)."));
            break;
        case 'm':
        case 'M':
            printMenu(out);
            break;
        default:
            break;
    }
}

void BNO08xIMU::tareAllAxes(Stream &out) {
    if (!initialized_) {
        out.println(F("[BNO08x] ERROR: IMU not initialized."));
        return;
    }
    uint8_t basis = (current_mode_ == REPORT_MODE_FUSION_9AXIS)
                        ? TARE_ROTATION_VECTOR
                        : TARE_GAME_ROTATION_VECTOR;
    bno08x_.tareNow(false, basis);
    out.println(F("[BNO08x] TARE_ALL COMPLETE: Roll, Pitch & Yaw set to 0."));
}

void BNO08xIMU::tareYawOnly(Stream &out) {
    if (!initialized_) {
        out.println(F("[BNO08x] ERROR: IMU not initialized."));
        return;
    }
    uint8_t basis = (current_mode_ == REPORT_MODE_FUSION_9AXIS)
                        ? TARE_ROTATION_VECTOR
                        : TARE_GAME_ROTATION_VECTOR;
    bno08x_.tareNow(true, basis);
    out.println(F("[BNO08x] TARE_YAW COMPLETE: Heading (Yaw) set to 0."));
}

void BNO08xIMU::saveTare(Stream &out) {
    if (!initialized_) {
        out.println(F("[BNO08x] ERROR: IMU not initialized."));
        return;
    }
    bno08x_.saveTare();
    out.println(F("[BNO08x] SAVE_TARE COMPLETE: Orientation persisted to BNO08x flash."));
}

void BNO08xIMU::clearTare(Stream &out) {
    if (!initialized_) {
        out.println(F("[BNO08x] ERROR: IMU not initialized."));
        return;
    }
    bno08x_.clearTare();
    out.println(F("[BNO08x] CLEAR_TARE COMPLETE: Persisted orientation reset to factory default."));
}
