---
name: pi-ssh
description: SSH connection, command execution, and code deployment for Raspberry Pi 4 (pi4).
---

# Raspberry Pi 4 SSH

- **SSH Target (Old Wi-Fi)**: `robot` (`admin@robot`, `~/.ssh/config` hardcodes `192.168.20.120`, uses `~/.ssh/id_ed25519`, sudo password: `l`)
- **SSH Target (Phone Hotspot)**: Dynamic IP (e.g., `10.88.202.59`). Because `~/.ssh/config` hardcodes `192.168.20.120` for `robot` and `robot.local` mDNS may not resolve on hotspots, connect with `ssh admin@<ip>` or `ssh -o HostName=<ip> robot`.
- **Finding Hotspot IP (No Subnet Scan)**: Check the local ARP table (`arp -a`) for the Pi's MAC OUI (`dc-a6-32-...`, e.g. `dc-a6-32-f0-ce-c9`).
- **Local Source**: `2_pi4/`
- **Remote Target**: `/home/admin/folkrace/`

## Connection Guidelines
- Follow `.agents/rules/pi_connectivity.md`: run `python tools/pi_connect.py` (bounded boot-wait around Pi4 Debug Studio's `resolve_ssh_host()`), take `PI_TARGET=<target>` from its last line and use it for every command below instead of the hardcoded `robot` alias. Deploy with `python tools/pi_connect.py --sync --restart`; run a command with `--run "<cmd>"`.
- If it exits 1, **stop immediately**: do NOT rerun it in a loop and do NOT run your own scans. Tell the user the Pi is unreachable (e.g. still booting, brownout, power off, or network loss) and ask how to proceed.

## Quick Commands
- **Upload code ("upload" = Pi deploy, not `git push`)**: `python tools/pi_connect.py --sync` (never a hand `scp`: it skips the git snapshot the flight logs name)
- **What `--sync` skips**:
  - **C++ planner/costmap**: stop service (`sudo systemctl stop folkrace`), `scp` `5_webots/simulation/my_project/controllers/tof_path_planner/cpp/*.cpp` and `*.hpp` to `/home/admin/folkrace/cpp/`, run `bash /home/admin/folkrace/build_so.sh` on the Pi, then `--restart`.
  - **Planner genome**: `scp` `5_webots/optimization/ga_planner_optimizer/best_planner_genome.json` to `/home/admin/folkrace/`, then `--restart`.
- **Upload a track map with its racing line**: `python tools/pi_connect.py --map <name>_map.json` (`--remove-map` takes it away again). The Track Studio button does the same.
- **Run command**: `python tools/pi_connect.py --run "<command>"`
- **Check USB/Serial**: `python tools/pi_connect.py --run "ls -l /dev/serial/by-id/ /dev/ttyACM*"`
