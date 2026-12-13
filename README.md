# Folkrace Autonomous High-Speed Racing Platform vibecoded with Gemini

An autonomous, 1:20-scale high-speed racing vehicle powered by a distributed multi-processor architecture: a **Raspberry Pi 4** companion computer running Curvilinear SL-MPC path planning, an **ESP32-S3 Main** chassis controller handling high-rate vehicle dynamics, a dedicated **ESP32-S3 ToF Hub** filtering quad multizone Time-of-Flight sensors, and **two STM32G474** microcontrollers driving 4 independent direct-drive brushless motors via hardware Field Oriented Control (FOC).

> [!IMPORTANT]
> **No LiDAR is used in this vehicle.** Perception is 100% solid-state, utilizing a quad VL53L8CX multizone Time-of-Flight array on a shared SPI bus that streams 16 distance zones directly to the Raspberry Pi 4.

---

## 1. System Hardware Architecture

```mermaid
flowchart TD
    subgraph PI4["Raspberry Pi 4 (High-Level Brain)"]
        direction TB
        MPC["Core 0/1: Curvilinear SL-MPC Path Planner<br/>(Frenet OSQP Solver)"]
        DBG["Core 2/3: Telemetry & Debug Server<br/>(Live Radar, HUD, WebSocket / HTTP)"]
    end

    subgraph ESP_TOF["ESP32-S3 ToF Perception Hub"]
        direction TB
        TOF_FILT["Quad VL53L8CX SPI Driver & Filter<br/>(Outlier Rejection, Multi-Target Parsing)"]
    end

    subgraph TOF_SENSORS["Solid-State Perception Array"]
        T1["Front-Left VL53L8CX"]
        T2["Front-Right VL53L8CX"]
        T3["Side-Left VL53L8CX"]
        T4["Side-Right VL53L8CX"]
    end

    subgraph ESP_MAIN["ESP32-S3 Main (Chassis & Dynamics Master)"]
        direction TB
        DYN["Vehicle Dynamics Engine<br/>Ackermann Steering + 4WD Electronic Diff"]
        SLIP["IMU Slip Detection & Traction Control"]
        SERVO_DRV["Digital Steering Servo PWM"]
    end

    subgraph SENSORS_ACTUATORS["Chassis I/O"]
        IMU["BNO08x 9-DOF IMU (SPI)"]
        SERVO["Front Steering Servo"]
    end

    subgraph STM_FRONT["STM32G474 (Front Axle Controller)"]
        direction TB
        FOC_F["Dual-Motor FOC (SimpleFOC)<br/>Closed-Loop Velocity PID"]
        M1["M1: Front-Left GM3506 Direct-Drive"]
        M2["M2: Front-Right GM3506 Direct-Drive"]
        E1["ENC1: MT6816 SPI Magnetic Encoder"]
        E2["ENC2: MT6816 SPI Magnetic Encoder"]
    end

    subgraph STM_REAR["STM32G474 (Rear Axle Controller)"]
        direction TB
        FOC_R["Dual-Motor FOC (SimpleFOC)<br/>Closed-Loop Velocity PID"]
        M3["M3: Rear-Left GM3506 Direct-Drive"]
        M4["M4: Rear-Right GM3506 Direct-Drive"]
        E3["ENC3: MT6816 SPI Magnetic Encoder"]
        E4["ENC4: MT6816 SPI Magnetic Encoder"]
    end

    %% Sensor to ToF Hub
    T1 & T2 & T3 & T4 -->|"Shared SPI Bus + Dedicated MISO"| TOF_FILT

    %% ToF Hub to Pi 4
    TOF_FILT -->|"16 Clean Distance Readings (UART)"| MPC

    %% Pi 4 to ESP32 Main
    MPC -->|"Target Velocity v & Steering Delta (UART)"| DYN
    DYN -->|"IMU & Telemetry Feedback (UART)"| DBG

    %% ESP32 Main I/O
    IMU -->|"Zero-Drift Quaternions & Rates (SPI)"| SLIP
    SERVO_DRV -->|"High-Rate PWM"| SERVO

    %% ESP32 Main to STM32 Axle Controllers
    DYN -->|"Front Left/Right RPM Targets (UART)"| FOC_F
    DYN -->|"Rear Left/Right RPM Targets (UART)"| FOC_R
    FOC_F -->|"Shaft RPM Telemetry"| DYN
    FOC_R -->|"Shaft RPM Telemetry"| DYN

    %% STM32 Motor Actuation
    FOC_F --> M1 & M2
    E1 & E2 --> FOC_F
    FOC_R --> M3 & M4
    E3 & E4 --> FOC_R
```

---

## 2. Distributed Subsystems Summary

| Subsystem | Hardware Platform | Primary Responsibilities | Key Communication |
| :--- | :--- | :--- | :--- |
| **Brain** | [Raspberry Pi 4](file:///c:/Users/nurmi/Documents/Folkrace/2_pi4/README.md) | High-level path planning via Curvilinear SL-MPC on Core 0/1; live telemetry and debugging server on Core 2/3. No LiDAR. | UART from ESP32 ToF (16 zones), UART with ESP32 Main |
| **Chassis Dynamics** | [ESP32 Main](file:///c:/Users/nurmi/Documents/Folkrace/3_esp32/README.md) | Real-time control loop: BNO08x 9-DOF IMU reading, steering servo control, 4WD electronic differential, slip/spinout watchdog. | High-speed UART to Pi 4; dual UART links to 2x STM32 |
| **Perception Hub** | [ESP32 ToF Hub](file:///c:/Users/nurmi/Documents/Folkrace/3_esp32/README.md) | Manages 4x VL53L8CX multizone ToFs on one shared SPI bus with dedicated MISO lines; filters data into 16 distance zones. | UART output to Pi 4 |
| **Front Axle Motors** | [STM32 Front](file:///c:/Users/nurmi/Documents/Folkrace/4_stm32/README.md) | Controls 2x direct-drive GM3506 BLDC motors (FL, FR) with 2x MT6816 SPI magnetic encoders via hardware SimpleFOC. | UART link with ESP32 Main; SPI1/SPI2 for encoders |
| **Rear Axle Motors** | [STM32 Rear](file:///c:/Users/nurmi/Documents/Folkrace/4_stm32/README.md) | Controls 2x direct-drive GM3506 BLDC motors (RL, RR) with 2x MT6816 SPI magnetic encoders via hardware SimpleFOC. | UART link with ESP32 Main; SPI1/SPI2 for encoders |

---

## 3. Directory Structure

* **[1_launchers/](file:///c:/Users/nurmi/Documents/Folkrace/1_launchers/README.md)**: Consolidated one-click launcher scripts for simulation, genetic algorithm optimization, and hardware test benches.
* **[2_pi4/](file:///c:/Users/nurmi/Documents/Folkrace/2_pi4/README.md)**: Raspberry Pi 4 companion stack, SL-MPC planner configuration, debug server notes, and pin mapping.
* **[3_esp32/](file:///c:/Users/nurmi/Documents/Folkrace/3_esp32/README.md)**:
  * **`ESP32_Main/`**: Real-time vehicle dynamics, electronic differential, BNO08x IMU driver, steering servo actuation, and STM32 UART link.
  * **`ESP32_ToF/`**: Quad VL53L8CX multi-zone Time-of-Flight driver suite, dedicated MISO bus architecture, and 16-zone distance matrix stream.
* **[4_stm32/](file:///c:/Users/nurmi/Documents/Folkrace/4_stm32/README.md)**: Dual-motor Field Oriented Control (SimpleFOC), MT6816 SPI magnetic encoder drivers, LUT calibration, and hardware timer configurations.
* **[5_webots/](file:///c:/Users/nurmi/Documents/Folkrace/5_webots/README.md)**: Webots physics simulation, Curvilinear SL-MPC C++ solvers (`curvilinear_sl_mpc.dll`), genetic algorithm tuning benches, and virtual race tracks.

---

## 4. Parameters & Pinouts

Docs do not repeat parameter values. The table of where each kind of parameter is defined is in [`.agents/rules/parameters_in_docs.md`](.agents/rules/parameters_in_docs.md). The main vehicle parameters are in [`brain/vehicle_config.json`](brain/vehicle_config.json).

* STM32 pins: [`4_stm32/src/config_pins.h`](4_stm32/src/config_pins.h), solder guide in [`4_stm32/PINOUT.md`](4_stm32/PINOUT.md).
* ESP32 pins: [`3_esp32/README.md`](3_esp32/README.md) lists the names and the files that define them.

---

## 5. Firmware Quick Start (PlatformIO)

The root [`platformio.ini`](file:///c:/Users/nurmi/Documents/Folkrace/platformio.ini) manages all microcontroller firmware targets:

```bash
# Build & flash STM32 Dual-FOC controller over USB DFU
pio run -e stm32_dual_foc -t upload

# Build & flash ESP32 Main (Chassis & Dynamics Master)
pio run -e esp32_main -t upload

# Build & flash ESP32 ToF Hub (Quad VL53L8CX Driver)
pio run -e esp32_tof -t upload
```

---

## 6. Verification & Test Launchers

All diagnostic GUIs and simulation suites are centralized in [`1_launchers/`](file:///c:/Users/nurmi/Documents/Folkrace/1_launchers/README.md):

```bash
# Launch physical quad VL53L8CX ToF multi-target visualizer
python 1_launchers/6_esp32_tof_gui.py

# Launch physical high-rate steering servo calibration bench
python 1_launchers/8_esp32_servo_gui.py

# Launch physical STM32 motor closed-loop FOC & encoder GUI
python 1_launchers/9_stm32_encoder_motor_gui.py

# Launch Webots 3D simulation with Curvilinear SL-MPC & dynamic obstacles
python 1_launchers/1_champion_preview.py
```
