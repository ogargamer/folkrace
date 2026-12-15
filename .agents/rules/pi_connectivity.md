---
trigger: always_on
description: Reach and deploy to the Raspberry Pi 4 only through tools/pi_connect.py.
---

# Raspberry Pi Connectivity Rule

The Pi's IP changes per network (phone hotspot) and it needs time to boot and join Wi-Fi. Reach it only through the one script below, never with a hand-typed `ssh robot` / fixed IP.

- **Run exactly this to connect:** `python tools/pi_connect.py`. It wraps Pi4 Debug Studio's `resolve_ssh_host()` (last known host, ARP cache, mDNS, defaults, subnet probe) in a single bounded boot-wait timer (`DEFAULT_WAIT_S`, at most `MAX_WAIT_S`, both in the script; `--wait N` overrides, `--wait 0` = one attempt), printing elapsed/remaining time. The last stdout line on success is `PI_TARGET=<target>` (`admin@<ip>`, or `robot` on the old Wi-Fi). Use that target for every ssh/scp.
- Follow-ups go through the same script so discovery runs once: `--run "<cmd>"` (command on the Pi), `--sync` (`sync_pi_stack`), `--restart` (`restart_remote_service`), `--map <file>` / `--remove-map` (track map and racing line). Example: `python tools/pi_connect.py --sync --restart`.
- The script owns the wait. Do not wrap it in a loop, call it again, or add your own `sleep`/ping loops, subnet sweeps, `ssh -o ConnectTimeout` guessing against fixed addresses, or `connect_to_pi()`. Do not call `resolve_ssh_host()` directly.
- Exit 1 means the Pi stayed unreachable for the whole wait window. Stop and report immediately (common causes: still booting longer than the window, brownout/undervoltage from weak USB power, powered off, or off the Wi-Fi/hotspot) and ask the user how to proceed. Rerun only after the user says the Pi is back (`python tools/pi_connect.py`) or gives a host (`--host <ip>`).
- If the user says the Pi was just powered on, the default window already covers boot; do not lengthen it unless they say it is slower.
