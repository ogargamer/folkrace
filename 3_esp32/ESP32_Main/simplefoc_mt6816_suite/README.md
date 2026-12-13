# ESP32-S3 SimpleFOC & MT6816 SPI Encoder Test Suite

This suite provides the complete firmware and visual testing interface for driving a GM3506 brushless gimbal motor using SimpleFOC with an MT6816 magnetic angle encoder on an ESP32-S3.

## Features
- **Continuous Zero Vector alignment** for GM3506 (24N22P)
- **2-Harmonic Fourier linearization** for sub-degree angle precision
- **Dynamic Speed Lag Lead Compensation**
- **NVS Flash persistence** for calibration offsets
- **Dual SPI support**: 4-Wire Hardware SPI & 3-Wire SPI

## Hardware Connections
Pin numbers are the `PIN_*` and `M1_*` defines at the top of [`src/main.cpp`](src/main.cpp): driver phases A/B/C and enable (high = enabled), encoder SPI (SCK, MOSI / 3-wire SDAT, MISO, CS) and the thermistor input.

## Visual UI & Calibration
Run the companion visual interface:
```bash
python test_mt6818_ui.py
```
This renders a visual dial, raw 14-bit parity status, magnetic field strength checks, and allows 1-click Fourier calibration commands.
