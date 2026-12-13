---
name: drawio
description: Inspect, render, audit, netlist-trace, firmware-verify, and safely edit Draw.io (.drawio) hardware wiring schematics in drawio/ using tools/drawio_tool.py.
---

# Draw.io Schematic AI Toolset & Workflow

Use `tools/drawio_tool.py` instead of raw regex/text scraping on `.drawio` XML files (which contain multi-MB base64 data URIs). Default target is `drawio/folkrace_wiring.drawio`.

## Standard Review & Edit Workflow
1. **Triage structure**: Run `summary`, `audit`, and `verify-firmware` first to catch broken edges, overlaps, wire-over-callout crossings, firmware pin mismatches, and electrical topology issues.
2. **Trace electrical nets**: Run `netlist` (optionally filtered by `--board`, `--color`, or `--search`) to verify star-grounding, power rails, UART crossovers, and SPI buses across junctions.
3. **Visual verification (mandatory for pin/layout edits)**: Use `render` to generate a PNG overview, zone view, or zoomed `--board <id> --annotate` crop in `scratch/`, then inspect it with `read_file` to verify physical pin dots land dead-center on PCB silkscreen pads and no wires/labels collide. Delete temporary `scratch/*.png` renders when finished.
4. **Apply surgical XML edits**: Use `set-text`, `move`, `style`, `add-vertex`, `add-edge`, `delete`, `embed-image`, or `optimize-images` — then re-run `audit`, `verify-firmware`, and `render` to confirm the fix visually.

## Commands
```powershell
# Inspection & Analysis
python tools/drawio_tool.py summary [file] [--json]
python tools/drawio_tool.py list [file] [--layer 1..4] [--kind pin|image|label|edge|junction|zone] [--zone 1..6] [--color "#FF0000"] [--search TEXT]
python tools/drawio_tool.py inspect <cell_id ...> [--file FILE]
python tools/drawio_tool.py netlist [file] [--board SUBSTR] [--color "#111111"] [--search TEXT] [--json]
python tools/drawio_tool.py audit [file] [--strict] [--json]
python tools/drawio_tool.py verify-firmware [file] [--json]

# Pure-Python Visual Rendering (Pillow, no Draw.io binary or Node.js needed)
python tools/drawio_tool.py render [file] --scale 0.5 --out scratch/overview.png
python tools/drawio_tool.py render [file] --zone 5 --scale 0.8 --out scratch/zone5.png
python tools/drawio_tool.py render [file] --board box_461 --pad 90 --scale 2.4 --annotate --grid 50 --out scratch/stm32.png
python tools/drawio_tool.py render [file] --crop 40,135,1040,500 --scale 1.0 --annotate --out scratch/crop.png

# Safe XML Edits & Asset Management
python tools/drawio_tool.py set-text <cell_id> "Line 1\nLine 2"
python tools/drawio_tool.py move <cell_id> --dx 20 --dy -10 [--with-edges]
python tools/drawio_tool.py style <cell_id> strokeColor=#FF0000 strokeWidth=2.5
python tools/drawio_tool.py add-vertex --id box_900 --parent 4 --x 100 --y 200 --w 180 --h 24 --value "Note"
python tools/drawio_tool.py add-edge --id w_900 --parent 3 --source pin_1 --target pin_2 --points "120,200;120,300" --color "#FF0000" --width 2.0
python tools/drawio_tool.py delete <cell_id ...> [--cascade]
python tools/drawio_tool.py embed-image <cell_id> drawio/assets/board.png [--max-px 800] [--keep-aspect]
python tools/drawio_tool.py optimize-images [file] [--scale 2.0] [--dry-run]
python tools/drawio_tool.py extract-assets [file] --out-dir scratch/extracted_assets
```

## Folkrace Schematic Conventions & Guardrails
- **Directory**: Editable schematics live in `drawio/`, source PNG assets live in `drawio/assets/`.
- **Layer stack (`folkrace_wiring.drawio`)**:
  - Layer `1`: `Zones & Title` (zone containers, headers, title block, legend container)
  - Layer `2`: `Boards & Components` (embedded top-down board PNGs)
  - Layer `3`: `Wires & Buses` (orthogonal polyline edges with explicit waypoints)
  - Layer `4`: `Pins, Junctions & Callouts` (6-8 px pin dots `pin_*`, 8-10 px junctions `jnc_*`, callout badges `box_*`)
- **Draw.io image URI quirk**: Draw.io style strings omit `;base64` because `;` is the style delimiter — always use `image=data:image/png,<base64>` (handled automatically by `embed-image` and `optimize-images`).
- **Firmware sources of truth** (never guess pinouts from older READMEs):
  - STM32G474 Front/Rear: `4_stm32/src/config_pins.h`, `4_stm32/src/main.cpp`
  - ESP32_Main (IMU, Servo, STM32 UART1/2, wheel signs): `3_esp32/ESP32_Main/include/config.h`, `3_esp32/ESP32_Main/include/vehicle_params.h`, `3_esp32/ESP32_Main/src/imu_bno08x.cpp`
  - ESP32_ToF (4x VL53L8CX): `3_esp32/ESP32_ToF/src/main.cpp` (`TOF*_PIN` defines; ignore legacy `include/tof_pinout.h`)
  - Raspberry Pi 4 host links: `2_pi4/mcu_uart_bridge.py`, `platformio.ini` (`ARDUINO_USB_CDC_ON_BOOT=0` uses CH343P `COM` port on YD-ESP32-S3, which enumerates as `/dev/ttyACM*`).
- **Electrical verification checklist**:
  - Keep high-current motor power GND (4x SimpleFOC Mini) star-returned to the battery XT30 GND, not routed through the 5V logic buck `OUT-`.
  - Verify UART TX->RX crossovers (`STM32_1_UART_TX_PIN` / `STM32_2_UART_TX_PIN` -> STM32 `PIN_ESP_UART_RX`, `STM32_1_UART_RX_PIN` / `STM32_2_UART_RX_PIN` <- STM32 `PIN_ESP_UART_TX`) and common GND reference.
  - Verify pin dots against real PCB silkscreen holes via zoomed `--annotate` renders (e.g., BNO086 staggered inner pad row vs outer row, SimpleFOC Mini v1.1 top row `IN1/IN2/IN3/EN/GND/GND` left-to-right).
