#ifndef IMU_BNO08X_H
#define IMU_BNO08X_H

#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include "SparkFun_BNO080_Arduino_Library.h"

// Default SPI Pinout (CS=GPIO 10, INT=GPIO 9, MOSI=11, SCK=12, MISO=13, RST=14)
constexpr int DEFAULT_IMU_SPI_CS   = 10; // GPIO 10 (Pin 15)
constexpr int DEFAULT_IMU_SPI_MOSI = 11; // GPIO 11 (Pin 16)
constexpr int DEFAULT_IMU_SPI_SCK  = 12; // GPIO 12 (Pin 17)
constexpr int DEFAULT_IMU_SPI_MISO = 13; // GPIO 13 (Pin 18)
constexpr int DEFAULT_IMU_SPI_INT  = 9;  // GPIO 9  (Pin 14 / ADC1)
constexpr int DEFAULT_IMU_SPI_RST  = 14; // GPIO 14 (Pin 19 / ADC2)

enum ReportMode {
    REPORT_MODE_FUSION_GAME = 1, // 6-DOF Game Rotation Vector (Quaternion + YPR)
    REPORT_MODE_FUSION_9AXIS,    // 9-DOF Rotation Vector (Mag + Accel + Gyro)
    REPORT_MODE_FILTERED_IMU,   // Filtered Accel, Gyro, Linear Accel, Gravity
    REPORT_MODE_RAW_MEMS,        // Raw MEMS Accelerometer, Gyroscope, Magnetometer
    REPORT_MODE_ALL              // All major reports active
};

struct IMUData {
    // Sensor Fusion / Orientation
    float quat_w = 1.0f;
    float quat_x = 0.0f;
    float quat_y = 0.0f;
    float quat_z = 0.0f;
    float roll_deg = 0.0f;
    float pitch_deg = 0.0f;
    float yaw_deg = 0.0f;
    uint8_t quat_accuracy = 0;

    // Filtered Kinematics (m/s^2, rad/s, uT)
    float accel_x = 0.0f, accel_y = 0.0f, accel_z = 0.0f;
    float gyro_x = 0.0f, gyro_y = 0.0f, gyro_z = 0.0f;
    float mag_x = 0.0f, mag_y = 0.0f, mag_z = 0.0f;
    float lin_accel_x = 0.0f, lin_accel_y = 0.0f, lin_accel_z = 0.0f;
    float gravity_x = 0.0f, gravity_y = 0.0f, gravity_z = 0.0f;

    // Raw MEMS Counts
    int16_t raw_accel_x = 0, raw_accel_y = 0, raw_accel_z = 0;
    int16_t raw_gyro_x = 0, raw_gyro_y = 0, raw_gyro_z = 0;
    int16_t raw_mag_x = 0, raw_mag_y = 0, raw_mag_z = 0;

    uint32_t last_update_ms = 0;
    uint64_t last_report_us = 0;
    uint32_t gyro_seq = 0;
    uint64_t gyro_timestamp_us = 0;
    uint32_t lin_accel_seq = 0;
    uint64_t lin_accel_timestamp_us = 0;
    bool updated = false;
};

class BNO08xIMU {
public:
    static constexpr uint32_t DEFAULT_IMU_INTERVAL_US = 2500;       // 400 Hz
    static constexpr uint64_t DEFAULT_STALE_TIMEOUT_US = 50000ULL;  // 50 ms freshness window

    BNO08xIMU();
    ~BNO08xIMU();

    bool begin(int csPin = DEFAULT_IMU_SPI_CS,
               int misoPin = DEFAULT_IMU_SPI_MISO,
               int mosiPin = DEFAULT_IMU_SPI_MOSI,
               int sckPin = DEFAULT_IMU_SPI_SCK,
               int intPin = DEFAULT_IMU_SPI_INT,
               int rstPin = DEFAULT_IMU_SPI_RST);

    bool update();
    void setReportMode(ReportMode mode, uint32_t intervalMs = 10);
    void setReportModeUs(ReportMode mode, uint32_t intervalUs = DEFAULT_IMU_INTERVAL_US);
    void disableAllReports();
    void requestRecovery();

    const IMUData& getData() const { return data_; }
    ReportMode getCurrentReportMode() const { return current_mode_; }
    uint32_t getReportIntervalUs() const { return report_interval_us_; }
    bool isInitialized() const { return initialized_; }
    bool isFresh(uint64_t now_us = 0, uint64_t max_age_us = DEFAULT_STALE_TIMEOUT_US) const;
    bool isOnline() const { return isFresh(); }
    bool isRecovering() const { return recovery_state_ != RECOVERY_IDLE; }
    uint32_t getResetCount() const { return reset_count_; }
    uint32_t getRecoveryAttempts() const { return recovery_attempts_; }

    void printMenu(Stream &out = Serial);
    void printCurrentReadings(Stream &out = Serial);
    void handleSerialCommand(char cmd, Stream &out = Serial);

    void tareAllAxes(Stream &out = Serial);
    void tareYawOnly(Stream &out = Serial);
    void saveTare(Stream &out = Serial);
    void clearTare(Stream &out = Serial);

private:
    enum RecoveryState : uint8_t {
        RECOVERY_IDLE = 0,
        RECOVERY_WAIT_REENABLE,
        RECOVERY_SEND_FEATURES,
        RECOVERY_RST_LOW,
        RECOVERY_WAIT_BOOT,
        RECOVERY_DRAIN_BOOT,
        RECOVERY_COOLDOWN
    };

    struct PendingFeature {
        uint8_t report_id = 0;
        uint32_t interval_us = DEFAULT_IMU_INTERVAL_US;
        uint32_t specific_config = 0;
    };

    static constexpr uint8_t kMaxPendingFeatures = 8;

    bool setFeatureReportRateUs(uint8_t reportID, uint32_t intervalUs, uint32_t specificConfig = 0);
    bool trySendFeatureReportRateUs(uint8_t reportID, uint32_t intervalUs, uint32_t specificConfig = 0);
    void buildFeatureList(ReportMode mode, uint32_t intervalUs);
    void queueFeatureReenable(uint64_t now_us, bool wait_settle);
    void startHardwareReset(uint64_t now_us);
    void stepRecovery(uint64_t now_us);
    void clearStaleKinematics();
    void convertQuaternionToEuler(float w, float x, float y, float z, float &roll, float &pitch, float &yaw);

    BNO080 bno08x_;
    IMUData data_;
    ReportMode current_mode_ = REPORT_MODE_FUSION_GAME;
    uint32_t report_interval_us_ = DEFAULT_IMU_INTERVAL_US;
    bool initialized_ = false;
    bool runtime_nonblocking_ = false;

    int cs_pin_ = -1;
    int int_pin_ = -1;
    int rst_pin_ = -1;

    RecoveryState recovery_state_ = RECOVERY_IDLE;
    uint64_t recovery_state_ts_us_ = 0;
    uint64_t last_report_us_ = 0;
    uint64_t last_offline_poll_us_ = 0;
    bool has_valid_report_ = false;
    bool stale_cleared_ = false;
    uint8_t boot_packets_drained_ = 0;
    uint8_t pending_feature_count_ = 0;
    uint8_t pending_feature_idx_ = 0;
    PendingFeature pending_features_[kMaxPendingFeatures];
    uint32_t reset_count_ = 0;
    uint32_t recovery_attempts_ = 0;
};

#endif // IMU_BNO08X_H
