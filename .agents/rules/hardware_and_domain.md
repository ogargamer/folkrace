---
trigger: always_on
description: Core V2 hardware facts, ramp ToF constraint, and upload terminology.
---

# Hardware & Domain Facts

- **V2 chassis:** Since Dec 2026 the car runs V2 with the BNO086 IMU flipped 180 deg about body X (`IMU_MOUNT_VERSION` in `3_esp32/ESP32_Main/include/config.h`) and shifted mounts. Older tests in `tools/` may assume V1 geometry/signs—suspect V1 assumptions first when signs look mirrored.
- **Ramp ToF:** The ramp is the only guaranteed clear path forward. Ramp surface ToF returns must be treated as clear (never blocking) without hiding real obstacles on the ramp. Keep ramp frames in flight analysis, reported separately from flat frames.
- **"Upload" means Pi deploy:** Deploy to the robot with `python tools/pi_connect.py`, not `git push` (`main` is routinely ahead of `origin`).
