---
trigger: always_on
description: Reach, sync, rebuild native libraries on, and verify the Raspberry Pi 4 only through tools/pi_connect.py.
---

# Raspberry Pi Connectivity & Sync Rule

The Pi's IP changes per network (phone hotspot) and it needs time to boot and join Wi-Fi. Reach it only through `tools/pi_connect.py`, never with a hand-typed `ssh robot` / fixed IP.

## Connecting
- **Run exactly this to connect:** `python tools/pi_connect.py`. It wraps Pi4 Debug Studio's `resolve_ssh_host()` (last known host, ARP cache, mDNS, defaults, subnet probe) in a single bounded boot-wait timer (`DEFAULT_WAIT_S`, at most `MAX_WAIT_S`, both in the script; `--wait N` overrides, `--wait 0` = one attempt), printing elapsed/remaining time. The last stdout line on success is `PI_TARGET=<target>` (`admin@<ip>`, or `robot` on the old Wi-Fi). Use that target for every ssh/scp.
- Follow-ups go through the same script so discovery runs once: `--run "<cmd>"` (command on the Pi), `--sync` (`sync_pi_stack`), `--restart` (`restart_remote_service`), `--map <file>` / `--remove-map` (track map and racing line). Example: `python tools/pi_connect.py --sync --restart`.
- The script owns the wait. Do not wrap it in a loop, call it again, or add your own `sleep`/ping loops, subnet sweeps, `ssh -o ConnectTimeout` guessing against fixed addresses, or `connect_to_pi()`. Do not call `resolve_ssh_host()` directly.
- Exit 1 means the Pi stayed unreachable for the whole wait window. Stop and report immediately (common causes: still booting longer than the window, brownout/undervoltage from weak USB power, powered off, or off the Wi-Fi/hotspot) and ask the user how to proceed. Rerun only after the user says the Pi is back (`python tools/pi_connect.py`) or gives a host (`--host <ip>`).
- If the user says the Pi was just powered on, the default window already covers boot; do not lengthen it unless they say it is slower.

## Syncing & Deploying Checklist
- **Before syncing:** if `brain/vehicle_config.json` changed, run `python tools/sync_params.py` so `brain/vehicle_params.py` and generated C++ headers match.
- **Standard sync (`--sync`):** uploads `2_pi4/` runtime scripts and web UI, `brain/` Python modules (removing Windows `*.dll`), `5_webots/optimization/ga_planner_optimizer/best_planner_genome.json`, and `build_info.json` (git snapshot recorded in `.flog` headers). Never hand-`scp` Python files around `--sync`—it breaks `build_info.json` provenance and flags `mismatched` files in flight logs.
- **C++ native libraries (`*.so`) are NOT synced or rebuilt by `--sync`!** Whenever any file under `5_webots/simulation/my_project/controllers/tof_path_planner/cpp/` (`curvilinear_sl_mpc.cpp`, `smart_hybrid_costmap_front.cpp`, `track_flow_core.cpp`, `path_scout.hpp`, `osqp_codegen_sl_mpc/`) or `brain/vehicle_params.h` changed (or if `.flog` shows a stale native hash / unexpected planner behavior):
  1. Stop the service (`python tools/pi_connect.py --run "sudo systemctl stop folkrace"`).
  2. Upload the updated `.cpp`/`.hpp` sources (and `2_pi4/build_so.sh` if edited) to `/home/admin/folkrace/cpp/` (and `/home/admin/folkrace/build_so.sh`) using the `PI_TARGET` returned by `pi_connect.py`.
  3. Rebuild on the Pi: `python tools/pi_connect.py --run "bash /home/admin/folkrace/build_so.sh"` and confirm both `smart_hybrid_costmap_front.so` and `curvilinear_sl_mpc.so` compile cleanly with fresh timestamps.
  4. Sync Python/genome and restart: `python tools/pi_connect.py --sync --restart`.
- **Track maps & racing lines:** `--sync` does not touch the active track map; upload with `python tools/pi_connect.py --map <name>_map.json` or clear with `--remove-map`.
- **MCU firmware:** `--sync` only updates the Pi 4. Changes under `3_esp32/` must be built and flashed via the `esp32-pi-flash` skill, and changes under `4_stm32/` via the `stm32-dfu` skill.
- **Post-deploy verification:** after `--restart`, confirm `systemctl is-active folkrace` is `active` and check recent service logs (`journalctl -u folkrace -n 20 --no-pager`) for import errors, missing `.so` symbols, or link failures before declaring deploy done.
