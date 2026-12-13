# STM32 Dual-Motor FOC Architecture

The Folkrace drivetrain is driven by **two independent STM32G474CBT6 microcontrollers**, each controlling a single axle with two direct-drive brushless motors running hardware-accelerated Field Oriented Control (FOC):

1. **Front Axle Controller**: Drives Front-Left (M1) and Front-Right (M2) direct-drive motors.
2. **Rear Axle Controller**: Drives Rear-Left (M3) and Rear-Right (M4) direct-drive motors.

Both microcontrollers run identical high-performance firmware, receiving individual velocity setpoints from the **ESP32 Main** chassis master over high-speed UART and executing closed-loop velocity FOC.

---

## 1. System Specifications & Features

* **MCU**: STM32G474CBT6 (Arm Cortex-M4F @ 170 MHz with hardware CORDIC and trig accelerators).
* **Motors**: GM3506 Brushless Gimbal Motors (24N22P, zero-backlash direct-drive). Electrical settings are the `MOTOR_*` defines in [`src/config_pins.h`](src/config_pins.h).
* **Encoders**: 2x MT6816 14-bit magnetic angle encoders connected via **two independent hardware SPI peripherals** (SPI1 and SPI2) for deterministic, low-latency position acquisition.
* **Control Frequencies** (all in [`src/config_pins.h`](src/config_pins.h)):
  * **Hard Real-Time Commutation** (`FOC_COMMUTATION_HZ`): Center-aligned PWM generation on TIM2 and TIM3.
  * **Velocity PID Loop** (`MOTION_DOWNSAMPLE_RATIO`): Downsampled velocity tracking with back-EMF feedforward (`MOTOR_KV_RATING`).
  * **Telemetry Stream** (`TELEMETRY_RATE_HZ`): Reports actual shaft RPM and diagnostic metrics.
* **Calibration & Non-Linearity Compensation**:
  * Stepped Harmonic Linearization Look-Up Table (LUT, `CALIB_TOTAL_STEPS`) to eliminate magnet non-linearity and cogging torque.
  * Automatic electrical zero alignment and phase symmetry tuning.

---

## 2. Hardware Architecture & Interfaces

```mermaid
flowchart TD
    subgraph ESP_MASTER["ESP32-S3 Main (Chassis Master)"]
        DIFF["4WD Electronic Differential"]
    end

    subgraph STM32_BOARD["STM32G474 Axle Controller"]
        direction TB
        UART_IF["USART1 Protocol Engine<br/>(Packet Link)"]
        FOC_CORE["SimpleFOC Engine <br/>Hardware CORDIC Sine/Cosine"]
        LUT["Stepped Calibration LUT"]
        TIM2_PWM["TIM2 (M1 PWM: PA5, PA1, PA2)"]
        TIM3_PWM["TIM3 (M2 PWM: PA6, PA4, PB0)"]
        SPI1_DRV["SPI1 Master (PB3, PB4, PB5, PA15)"]
        SPI2_DRV["SPI2 Master (PB13, PB14, PB15, PB11)"]

        UART_IF --> FOC_CORE
        FOC_CORE --> TIM2_PWM & TIM3_PWM
        SPI1_DRV --> LUT --> FOC_CORE
        SPI2_DRV --> LUT --> FOC_CORE
    end

    subgraph AXLE_HARDWARE["Physical Axle Hardware"]
        M1_MOTOR["Left Motor (Direct-Drive GM3506)"]
        M2_MOTOR["Right Motor (Direct-Drive GM3506)"]
        ENC1["MT6816 14-Bit Magnetic Encoder 1"]
        ENC2["MT6816 14-Bit Magnetic Encoder 2"]
    end

    ESP_MASTER -->|"Target Left/Right RPM (UART)"| UART_IF
    UART_IF -->|"Shaft RPM Telemetry (UART)"| ESP_MASTER
    TIM2_PWM --> M1_MOTOR
    TIM3_PWM --> M2_MOTOR
    ENC1 --> SPI1_DRV
    ENC2 --> SPI2_DRV
```

---

## 3. Pin Mapping & Hardware Peripherals

Pins are defined in [`src/config_pins.h`](src/config_pins.h). The solder guide with header positions and wire colors is [`PINOUT.md`](PINOUT.md).

---

## 4. Communication Protocol with ESP32 Main

Communication occurs over USART1 (`ESP_UART_BAUD` in `src/config_pins.h`) with structured binary packets. Both sides define the same structs: [`src/main.cpp`](src/main.cpp) and [`ESP32_Main/include/config.h`](../3_esp32/ESP32_Main/include/config.h).

### Downlink (ESP32 Main -> STM32):
* **Format**: `STM32MotorCommandPacket`: command mode, target RPM and torque voltage limits per motor, XOR checksum.
* **Rate**: `control_loop_freq_hz` in `brain/vehicle_config.json`.

### Uplink (STM32 -> ESP32 Main):
* **Format**: `STM32FeedbackPacket`: status flags, actual RPM per motor, calibration progress, XOR checksum.
* **Rate**: see where `src/main.cpp` sends `STM32FeedbackPacket`.

---

## 5. Firmware Build & USB DFU Flashing

The firmware is built using PlatformIO and uploaded over native USB via DFU:

```bash
# Build firmware
pio run -e stm32_dual_foc

# Flash over USB DFU bootloader
pio run -e stm32_dual_foc -t upload
```

> [!TIP]
> If flashing over USB DFU, ensure the board is in bootloader mode (BOOT0 pulled High on reset, or using the hands-free DFU jump routine).

---

## 6. Calibration & Bench Testing

* **Closed-Loop Bench Calibration GUI**:
  ```bash
  python 1_launchers/9_stm32_encoder_motor_gui.py
  ```
  Provides a real-time oscilloscope, target RPM sliders, LUT calibration routines, and harmonic distortion analysis.

* **Automatic Symmetry Tuner**:
  ```bash
  python 4_stm32/auto_symmetry_tuner.py
  ```
  Tunes phase-to-phase PWM symmetry and verifies encoder linearity across full 360-degree mechanical rotations.
