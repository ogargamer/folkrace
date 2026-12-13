# ESP32 Dual-Controller Architecture

The Folkrace platform delegates low-level embedded responsibilities between **two dedicated ESP32-S3 microcontrollers** to separate high-frequency optical sensor processing from hard real-time chassis dynamics and motor orchestration:

1. **[ESP32 Main (`ESP32_Main/`)](file:///c:/Users/nurmi/Documents/Folkrace/3_esp32/ESP32_Main/)**: Real-time vehicle dynamics engine, BNO08x 9-DOF IMU reading, steering servo actuation, 4WD electronic differential, and master UART links to both front and rear STM32 FOC motor controllers.
2. **[ESP32 ToF Hub (`ESP32_ToF/`)](file:///c:/Users/nurmi/Documents/Folkrace/3_esp32/ESP32_ToF/)**: Dedicated perception co-processor interfacing with 4x VL53L8CX multizone Time-of-Flight sensors over a shared SPI bus, executing outlier filtering, and streaming 16 distance readings to the Raspberry Pi 4.

---

## 1. Subsystem Division of Responsibilities

```mermaid
flowchart TD
    subgraph PI4["Raspberry Pi 4 (Brain)"]
        PLANNER["Curvilinear SL-MPC"]
    end

    subgraph ESP_TOF["ESP32-S3 ToF Perception Hub"]
        direction TB
        SPI_DRIVER["Quad VL53L8CX Driver<br/>(Shared SPI + Dedicated MISO)"]
        FILTER["Outlier Rejection & Target Aggregator"]
        STREAM["16-Zone Matrix Streamer"]
        
        SPI_DRIVER --> FILTER --> STREAM
    end

    subgraph ESP_MAIN["ESP32-S3 Main (Dynamics & Chassis Master)"]
        direction TB
        IMU_DRIVER["BNO08x 9-DOF IMU Driver (SPI)"]
        DIFF_ENGINE["4WD Electronic Differential<br/>Ackermann Kinematics + Torque Vectoring"]
        SLIP_MON["Slip Ratio & Spinout Watchdog"]
        SERVO_CTRL["Digital Steering Servo PWM"]
        STM_DISPATCH["Dual-Axle STM32 Packet Link"]

        IMU_DRIVER --> SLIP_MON
        DIFF_ENGINE --> SLIP_MON
        DIFF_ENGINE --> SERVO_CTRL
        SLIP_MON --> STM_DISPATCH
    end

    subgraph SENSORS_ACTUATORS["Sensors & Actuators"]
        TOFS["4x VL53L8CX Multizone ToFs"]
        IMU["BNO08x 9-DOF Sensor"]
        SERVO["Digital Steering Servo"]
        STM_F["STM32 Front Axle (M1, M2)"]
        STM_R["STM32 Rear Axle (M3, M4)"]
    end

    TOFS --> SPI_DRIVER
    STREAM -->|"16 Clean Distance Readings (UART)"| PLANNER
    PLANNER -->|"Target Speed v & Steering Delta (UART)"| DIFF_ENGINE
    IMU --> IMU_DRIVER
    SERVO_CTRL --> SERVO
    STM_DISPATCH -->|"Front Left/Right RPM"| STM_F
    STM_DISPATCH -->|"Rear Left/Right RPM"| STM_R
```

---

## 2. ESP32 Main: Motion, Dynamics & Chassis Master

### Key Responsibilities
* **Real-Time Dynamics Loop** (`control_loop_freq_hz` in `brain/vehicle_config.json`):
  * Receives target longitudinal speed `v` and virtual steering angle `delta` from Raspberry Pi 4.
  * Calculates geometric front wheel Ackermann angles for steering servo.
  * **4WD Electronic Differential**:
    * Rear axle speeds: `v_RL = v - (omega_cmd * W_r * 0.5)`, `v_RR = v + (omega_cmd * W_r * 0.5)`
    * Front axle speeds: computed along independent Ackermann wheel vectors.
    * Proportional saturation scaling preserves turning radius without inducing uncommanded yaw jerks.
* **BNO08x 9-DOF IMU Interface**:
  * High-speed SPI communication with interrupt pin (`INT`).
  * Extracts zero-drift quaternions, calibrated yaw rate (`omega_z`), and lateral acceleration.
  * Streams binary telemetry frames to Raspberry Pi 4 (`ChassisTelemetryPacket` in `ESP32_Main/include/mcu_telemetry_protocol.h`).
* **Traction Control & Slip Detection**:
  * Compares commanded kinematic yaw rate with IMU gyro feedback.
  * Detects wheel spinout or severe understeer and clamps motor speed targets.
* **Dual STM32 Communication**:
  * High-speed UART link (`STM32_1_UART_BAUD`, `STM32_2_UART_BAUD`) streaming binary target RPM packets to the front and rear axle STM32 controllers.

### Hardware Pinout
GPIO numbers are defined in [`ESP32_Main/include/config.h`](ESP32_Main/include/config.h), the steering servo in `servo.pwm_pin` of [`brain/vehicle_config.json`](../brain/vehicle_config.json).

| Function | Defined as | Connected Device / Role |
| :--- | :--- | :--- |
| **STM32 Front UART** | `STM32_1_UART_TX_PIN`, `STM32_1_UART_RX_PIN` | STM32 Front `PIN_ESP_UART_RX`, `PIN_ESP_UART_TX` |
| **STM32 Rear UART** | `STM32_2_UART_TX_PIN`, `STM32_2_UART_RX_PIN` | STM32 Rear `PIN_ESP_UART_RX`, `PIN_ESP_UART_TX` |
| **Host Link (Pi 4)** | `PI_UART_BAUD` | Raspberry Pi 4 USB port, direct USB cable |
| **IMU SPI** | `IMU_SPI_SCK_PIN`, `IMU_SPI_MOSI_PIN`, `IMU_SPI_MISO_PIN`, `IMU_SPI_CS_PIN` | BNO08x SCK, MOSI / DI, MISO / DO, CSN (active low) |
| **IMU INT / RST** | `IMU_INT_PIN`, `IMU_RST_PIN` | BNO08x HINTN (data ready), NRST |
| **Steering PWM** | `SERVO_STEER_PWM_PIN` | Front steering servo |

---

## 3. ESP32 ToF Hub: Dedicated Perception MCU

### Key Responsibilities
* **Quad VL53L8CX Sensor Management**:
  * Operates 4 multizone Time-of-Flight sensors (Front-Left, Front-Right, Side-Left, Side-Right).
  * Uses a **single shared SPI bus** for SCK and MOSI.
  * Employs **dedicated per-sensor MISO lines** to eliminate bus contention caused by unbuffered tri-state pins on standard breakout boards.
* **Real-Time Data Filtering & Matrix Extraction**:
  * Gathers ranging matrices per sensor (`current_resolution` and `current_frequency_hz` in `ESP32_ToF/src/main.cpp`).
  * Applies outlier filtering, signal-to-noise gating, and multi-target extraction (closest obstacle selection).
  * Formats and packages a consolidated stream of **16 distance readings** for dynamic costmap creation on the Raspberry Pi 4.

### Hardware Pinout
GPIO numbers are defined at the top of [`ESP32_ToF/src/main.cpp`](ESP32_ToF/src/main.cpp). `<n>` is the sensor number.

| Function | Defined as | Role |
| :--- | :--- | :--- |
| **Shared SPI** | `TOF_SHARED_SCK_PIN`, `TOF_SHARED_MOSI_PIN` | Common clock and data to all sensors |
| **ToF n MISO** | `TOF<n>_MISO_PIN` | Dedicated data out |
| **ToF n LPN** | `TOF<n>_LPN_PIN` | Power enable / reset |
| **ToF n INT** | `TOF<n>_INT_PIN` | Data ready interrupt |
| **ToF n CS** | `TOF<n>_CS_PIN` | Chip select (active low) |
| **Host Link (Pi 4)** | `Serial.begin` in `setup()` | Direct USB connection to the Pi 4 |

---

## 4. Building & Flashing Firmware

Using PlatformIO from the root workspace directory:

```bash
# Flash ESP32 Main (Chassis & Dynamics Master)
pio run -e esp32_main -t upload

# Flash ESP32 ToF Hub (Perception Hub)
pio run -e esp32_tof -t upload

# Monitor ESP32 Main telemetry
pio device monitor -e esp32_main

# Monitor ESP32 ToF Hub ranging data
pio device monitor -e esp32_tof
```

---

## 5. Diagnostic Launchers

* **Quad VL53L8CX ToF Multi-Target Telemetry & Radar**:
  ```bash
  python 1_launchers/6_esp32_tof_gui.py
  ```
* **BNO086 9-DOF IMU 3D Mission Dashboard**:
  ```bash
  python 1_launchers/7_esp32_imu_gui.py
  ```
* **High-Rate Digital Steering Servo Bench**:
  ```bash
  python 1_launchers/8_esp32_servo_gui.py
  ```
