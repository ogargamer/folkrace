---
name: esp32-pi-flash
description: >-
  Build ESP32-S3 firmware locally and flash ESP32_Main or ESP32_ToF over USB via Raspberry Pi 4.
---

# ESP32 Flashing via Pi 4

## Device Mapping
Resolve the Pi first via `python tools/pi_connect.py` (`PI_TARGET`), per `.agents/rules/pi_connectivity.md`. Prefer `/dev/serial/by-id/` over `/dev/ttyACM*` so swapped USB ports do not matter:
- `esp32_main`: `/dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_*5B90128539*` (USB serial `5B90128539`, MAC `ac:a7:04:1d:a4:fc`)
- `esp32_tof`: `/dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_*5B8E139240*` (USB serial `5B8E139240`)
- Verify port roles with the service stopped: `python tools/pi_connect.py --run "cd /home/admin/folkrace && python3 -c \"import mcu_uart_bridge as m; print(m.probe_port_role('/dev/ttyACM0'), m.probe_port_role('/dev/ttyACM1'))\""`

## Build & Flash (`<env>` = `esp32_main` | `esp32_tof`, `<port>` = by-id path or `/dev/ttyACM*`)
```powershell
pio run -e <env>
scp .pio/build/<env>/bootloader.bin .pio/build/<env>/partitions.bin .pio/build/<env>/firmware.bin <PI_TARGET>:/home/admin/folkrace/esp_flash/
ssh <PI_TARGET> 'echo l | sudo -S systemctl stop folkrace && cd /home/admin/folkrace/esp_flash && python3 -m esptool --chip esp32s3 --port <port> --baud 921600 write-flash 0x0 bootloader.bin 0x8000 partitions.bin 0x10000 firmware.bin && echo l | sudo -S systemctl start folkrace'
```
- ESP32 servo calibration in NVS survives flashing `0x0`, `0x8000`, `0x10000`.
- PC USB fallback (`pio run -e <env> -t upload`): check Device Manager first, as Windows `COM` ports may only be Bluetooth.
