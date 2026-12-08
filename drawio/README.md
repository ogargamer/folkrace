# Folkrace Robot Draw.io Schematics & Hardware Assets

This folder holds the editable Draw.io wiring schematic (`folkrace_wiring.drawio`) and component images (`assets/`) for the Folkrace 4WD autonomous robot.

## Tooling Setup
- **IDE Extension**: `hediet.vscode-drawio` (**Draw.io Integration**) opens `folkrace_wiring.drawio` directly inside the IDE with live canvas reload.
- **AI CLI Toolset**: `tools/drawio_tool.py` (documented in `.agents/skills/drawio/SKILL.md`) provides schematic inspection, netlist extraction, automated routing/collision auditing, firmware pinout cross-checking, pure-Python visual rendering (`render`), image optimization, and safe XML edits without needing Draw.io Desktop or Node.js.

### Quick Commands
```powershell
python tools/drawio_tool.py summary
python tools/drawio_tool.py audit
python tools/drawio_tool.py verify-firmware
python tools/drawio_tool.py netlist --color "#111111"
python tools/drawio_tool.py render --zone 5 --scale 0.8 --out scratch/zone5.png
python tools/drawio_tool.py render --board box_461 --scale 2.4 --annotate --out scratch/stm32.png
```

## Hardware Assets (`drawio/assets/`)
| Filename | Qty in Schematic | Component | Notes |
| :--- | :---: | :--- | :--- |
| `raspberry_pi4.png` | 1 | **Raspberry Pi 4 Model B** | Top-down 40-pin GPIO + USB3/USB2 ports |
| `esp32_s3_sixspan.png` | 2 | **YD-ESP32-S3 (Sixspan / VCC-GND)** | Used for `ESP32_Main` (`/dev/ttyACM0`) and `ESP32_ToF` (`/dev/ttyACM1`) via CH343P `COM` port |
| `stm32g474_weact.png` | 2 | **WeAct Studio STM32G474CBT6 Core Board** | Front Axle (`FL/FR`) & Rear Axle (`RL/RR`) 20 kHz FOC MCUs |
| `bno086_module.png` | 1 | **BNO086 9-DOF IMU Breakout** | SPI2 @ 3 MHz (`SCK/MOSI/MISO/CS/INT/RST`) |
| `vl53l8cx_tof.png` | 4 | **VL53L8CX Multizone ToF Breakout** | Quad SPI + dedicated MISO/CS/INT/LPn + `SPI_I2C_N` -> 3.3V |
| `mt6816_purple.png` | 4 | **MT6816 14-bit Magnetic Encoder** | SPI1 (`FL/RL`) and SPI2 (`FR/RR`) |
| `simplefoc_mini_v1_top.png` | 4 | **SimpleFOC Mini v1.1 (DRV8313)** | 3-PWM BLDC driver (`IN1/IN2/IN3/EN/GND/GND`) |
| `gm3506_motor.png` | 4 | **GM3506 Brushless Gimbal Motor** | Direct-drive 12V motor |
| `servo_ptk9497.png` | 1 | **PTK 9497 MG-D Digital Servo** | 333 Hz Ackermann steering servo (8.4V powered) |
| `battery_tattu_3s_lipo.png` | 1 | **Tattu 3S 550mAh 95C 11.4V LiHV** | Main battery pack (13.05V max, XT30) |
| `buck_8v4_stepdown.png` | 1 | **8.4V Step-Down Buck Converter** | Dedicated steering servo rail |
| `buck_5v_mini560_pro.png` | 1 | **5V Mini560 Pro Step-Down Buck** | Logic power rail (Pi 4 + STM32s) |
