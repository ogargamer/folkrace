---
trigger: always_on
description: Never copy parameter values into docs or rules; point to the defining symbol and file.
---

# Parameters in Docs

Rules, skills, READMEs and other docs never state a parameter's value. Name the parameter and the file that defines it. Copied values go stale and then mislead whoever reads them.

- **Parameter:** anything set in code or config that someone could change: limits, speeds, rates, gains, thresholds, weights, timeouts, baud rates, dimensions, pins, packet sizes.
- **Write:** "the steering limit (`max_steering_rad` in `brain/vehicle_config.json`)". Not the number, not even in brackets or "currently".
- **No name to point to?** Point to the function or file that holds it.
- **No copied code or config blocks** that restate values. Link the real file.
- **Need the value?** Read it from the source file, never from a doc.
- **Numbers that may stay:** part names and fixed hardware facts, protocol or device IDs, exit codes, arguments in example commands, addresses the user types, and measured results. `4_stm32/PINOUT.md` keeps the STM32 solder map, checked against `4_stm32/src/config_pins.h`.

Where parameters live:

| What | Source |
|---|---|
| Vehicle size, steering, servo, speed limits, grip, loop rates, costmap | `brain/vehicle_config.json` (generates `brain/vehicle_params.py` and `vehicle_params.h`) |
| Planner, recovery, shield, ramp, ToF range | `brain/planner_config.py` |
| Tuned genes that override the planner defaults | `best_planner_genome.json` in `5_webots/optimization/ga_planner_optimizer/` |
| GA search, scenarios, fitness | `ga_planner_config.py` in the same folder |
| ESP32 Main pins, UART, STM32 packets | `3_esp32/ESP32_Main/include/config.h` |
| ESP32 Main differential and traction gains | `3_esp32/ESP32_Main/src/electronic_diff.cpp` |
| ESP32 ToF pins and rates | `3_esp32/ESP32_ToF/src/main.cpp` |
| STM32 pins, motor, PID, loop rates | `4_stm32/src/config_pins.h` |
