#ifndef ESP32_CONFIG_H
#define ESP32_CONFIG_H

#include <Arduino.h>
#include "vehicle_params.h"

// =============================================================================
// FOLKRACE Master ESP32-S3 Hardware Pinout Configuration
// Generated / Verified by pin_solver.py
// MCU: ESP32-S3-DevKitC-1 (N16R8 Octal Flash/PSRAM)
// =============================================================================

// --- BNO086 9-DOF IMU (SPI2 Master) ---
#define IMU_SPI_SCK_PIN          12  // Header J1 Pin 18 (SCK)
#define IMU_SPI_MOSI_PIN         11  // Header J1 Pin 17 (MOSI)
#define IMU_SPI_MISO_PIN         13  // Header J1 Pin 19 (MISO)
#define IMU_SPI_CS_PIN           10  // Header J1 Pin 16 (CS Active LOW)
#define IMU_INT_PIN              9   // Header J1 Pin 15 (INT Active LOW)
#define IMU_RST_PIN              14  // Header J1 Pin 20 (RST Active LOW)
// Chassis IMU mount (sensor -> body frame +X fwd, +Y left, +Z up):
//   1 = V1: IMU +X left,  +Y back, +Z up
//   2 = V2: IMU +X right, +Y back, +Z down (board flipped 180 deg about body X)
// Wrong value inverts gyro_z / accel_lat: e-diff gyro countersteer becomes
// positive feedback and Pi calibrations see every turn mirrored.
#ifndef IMU_MOUNT_VERSION
#define IMU_MOUNT_VERSION        2
#endif

// --- Single Ackermann Steering Servo (LEDC PWM) ---
// (SERVO_STEER_PWM_PIN, FREQ, RESOLUTION, and PULSE widths defined in vehicle_params.h)
#define SERVO_ACKERMANN_PWM_PIN  SERVO_STEER_PWM_PIN

// --- STM32 Motor Controller #1: Front Axle (M1 FL, M2 FR) ---
#define STM32_1_UART_NUM         1
#define STM32_1_UART_BAUD        921600
#define STM32_1_UART_TX_PIN      18  // ESP32 TX -> STM32 Front PA10 RX
#define STM32_1_UART_RX_PIN      17  // ESP32 RX <- STM32 Front PA9 TX

// --- STM32 Motor Controller #2: Rear Axle (M1 RL, M2 RR) ---
#define STM32_2_UART_NUM         2
#define STM32_2_UART_BAUD        921600
#define STM32_2_UART_TX_PIN      16  // ESP32 TX -> STM32 Rear PA10 RX
#define STM32_2_UART_RX_PIN      15  // ESP32 RX <- STM32 Rear PA9 TX

// --- Raspberry Pi 4 Telemetry Link (Direct USB Serial Cable) ---
#define PI_UART_BAUD             921600
#define PI_USE_USB_SERIAL        1
// Zero header wires required: Host link runs over onboard USB Serial directly to Pi 4 USB port.

// Note: Real-time control loop frequencies, vehicle physical geometry, kinematics,
// servo pulses, slip thresholds, and friction parameters are synchronized from
// brain/vehicle_config.json via include/vehicle_params.h.

// --- 4WD Wheel Polarity & Live 4-Bit Wheel Health Mask ---
// Physical shaft polarity so +RPM always drives the chassis forward.
// Defaults per STM32 motor channel (FL = front M1, FR = front M2, RL = rear M1,
// RR = rear M2). A sign stays with its motor channel when an axle's left/right
// wheels are swapped. Runtime overrides live in ESP32 NVS ("wheel_map", set from
// the Pi GUI); these defaults apply only when nothing is saved there.
#define WHEEL_SIGN_FL     (-1.0f) // Bench-verified: front axle reads negative when rolling forward
#define WHEEL_SIGN_FR     (-1.0f) // Bench-verified: front axle reads negative when rolling forward
#define WHEEL_SIGN_RL     (-1.0f) // Bench-verified: rear axle reads negative when rolling forward
#define WHEEL_SIGN_RR     ( 1.0f) // Bench-verified: rear axle reads negative when rolling forward

// Live 4-bit Wheel Health Mask [FL, FR, RL, RR]
#define WHEEL_BIT_FL      (1u << 0)
#define WHEEL_BIT_FR      (1u << 1)
#define WHEEL_BIT_RL      (1u << 2)
#define WHEEL_BIT_RR      (1u << 3)
#define WHEEL_MASK_ALL    (WHEEL_BIT_FL | WHEEL_BIT_FR | WHEEL_BIT_RL | WHEEL_BIT_RR)
#define WHEEL_MASK_FRONT  (WHEEL_BIT_FL | WHEEL_BIT_FR)
#define WHEEL_MASK_REAR   (WHEEL_BIT_RL | WHEEL_BIT_RR)
#define WHEEL_MASK_LEFT   (WHEEL_BIT_FL | WHEEL_BIT_RL)
#define WHEEL_MASK_RIGHT  (WHEEL_BIT_FR | WHEEL_BIT_RR)

// =============================================================================
// STM32 FOC Dual-Motor Real-Time 400 Hz Protocol
// =============================================================================
#define STM32_CMD_SYNC_1           0xAA
#define STM32_CMD_SYNC_2           0x55
#define STM32_FEEDBACK_SYNC_1      0xAA
#define STM32_FEEDBACK_SYNC_2      0x55

enum STM32CommandMode : uint8_t {
    STM32_CMD_DRIVE      = 0x00, // Regular 400Hz velocity+torque command
    STM32_CMD_ESTOP      = 0x01, // Immediate E-stop: cut PWM, zero voltage, disable drivers
    STM32_CMD_ENABLE     = 0x02, // Enable motor drivers
    STM32_CMD_DISABLE    = 0x03, // Disable motor drivers (Hi-Z, non-latched stop)
    STM32_CMD_DISABLE_M1 = 0x04, // Disable ONLY Motor 1 (Hi-Z, leave M2 running)
    STM32_CMD_DISABLE_M2 = 0x05, // Disable ONLY Motor 2 (Hi-Z, leave M1 running)
    STM32_CMD_CALIB_M1   = 0x10, // Start Motor 1 Calibration (param1=align_voltage)
    STM32_CMD_CALIB_M2   = 0x11, // Start Motor 2 Calibration (param1=align_voltage)
    STM32_CMD_CALIB_ALL  = 0x12, // Start Sequential M1->M2 Calibration + Auto-Save (param1=v1, param2=v2)
    STM32_CMD_SET_ENC_MAP = 0x13, // Manual encoder mapping (param1: 0 = M1->SPI1/M2->SPI2, 1 = swapped)
    STM32_CMD_SET_PID    = 0x20, // Set velocity PID (param1=Kp, param2=Ki)
    STM32_CMD_SAVE_FLASH = 0x30, // Save active calibration & gains to STM32 Flash
    STM32_CMD_ENTER_DFU  = 0xDF  // Reboot into ROM DFU bootloader
};

// 24-Byte Robust Command Packet (transmitted from ESP32 to each STM32 at 400 Hz)
struct __attribute__((__packed__)) STM32MotorCommandPacket {
    uint8_t header[2];       // 0xAA, 0x55 (STM32_CMD_SYNC_1, STM32_CMD_SYNC_2)
    uint8_t cmd_mode;        // STM32CommandMode
    float   param1;          // m1 target RPM / Kp / align_voltage
    float   param2;          // m2 target RPM / Ki
    int16_t m1_vtrq_min_mv;  // M1 min torque voltage (mV)
    int16_t m1_vtrq_max_mv;  // M1 max torque voltage (mV)
    int16_t m1_vtrq_ff_mv;   // M1 feedforward torque voltage (mV)
    int16_t m2_vtrq_min_mv;  // M2 min torque voltage (mV)
    int16_t m2_vtrq_max_mv;  // M2 max torque voltage (mV)
    int16_t m2_vtrq_ff_mv;   // M2 feedforward torque voltage (mV)
    uint8_t checksum;        // XOR of bytes 2..22
};
static_assert(sizeof(STM32MotorCommandPacket) == 24, "STM32MotorCommandPacket must be 24 bytes");

// Status Flags Bitfield (from STM32)
#define STM32_STATUS_M1_ENABLED     (1 << 0)
#define STM32_STATUS_M2_ENABLED     (1 << 1)
#define STM32_STATUS_CALIB_ACTIVE   (1 << 2)
#define STM32_STATUS_STALL_WARNING  (1 << 3)
#define STM32_STATUS_M1_FAULT       (1 << 4)
#define STM32_STATUS_ENC1_OK        (1 << 5)
#define STM32_STATUS_ENC2_OK        (1 << 6)
#define STM32_STATUS_M2_FAULT       (1 << 7)
#define STM32_STATUS_LATCHED_FAULT  (STM32_STATUS_M1_FAULT | STM32_STATUS_M2_FAULT)

// 13-Byte High-Speed Feedback Packet (received from STM32 in 400 Hz ping-pong reply)
struct __attribute__((__packed__)) STM32FeedbackPacket {
    uint8_t header[2];      // 0xAA, 0x55
    uint8_t status_flags;   // Bitfield (enabled, calib, stall, fault, enc_ok)
    float   m1_actual_rpm;  // Actual shaft RPM
    float   m2_actual_rpm;  // Actual shaft RPM
    uint8_t calib_progress; // 0..100%
    uint8_t checksum;       // XOR over bytes 2..11 (status_flags, m1, m2, calib_progress)
};
static_assert(sizeof(STM32FeedbackPacket) == 13, "STM32FeedbackPacket must be 13 bytes");

#endif // ESP32_CONFIG_H
