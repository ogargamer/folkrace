#!/usr/bin/env python
"""
Single entry point for AI agents (and humans) to reach the Raspberry Pi 4.

Uses Pi4 Debug Studio's own discovery (`resolve_ssh_host`: last known host, ARP, mDNS,
defaults, subnet probe) inside ONE bounded boot-wait window, so a Pi that is still booting
is picked up without the caller writing any retry loop. Run it once; do not wrap it in a loop.

  python tools/pi_connect.py                    # find the Pi (waits up to 90 s for boot)
  python tools/pi_connect.py --host 10.1.2.3    # user-supplied host (skips discovery)
  python tools/pi_connect.py --wait 0           # single attempt, no boot wait
  python tools/pi_connect.py --run "ls /home/admin/folkrace"   # run a command on the Pi
  python tools/pi_connect.py --sync --restart   # deploy 2_pi4 + brain, restart service

Output: the last stdout line on success is `PI_TARGET=<target>` (e.g. admin@10.88.202.59).
Exit codes: 0 reachable (and any --run/--sync/--restart succeeded), 1 unreachable after the
whole wait window, 2 reachable but a follow-up action failed.
"""
import argparse
import importlib.util
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
STUDIO = ROOT / "1_launchers" / "4_pi4_debug_studio.py"
DEFAULT_WAIT_S = 90.0   # Pi 4 cold boot + Wi-Fi join is typically 40-70 s
MAX_WAIT_S = 180.0
RETRY_GAP_S = 3.0


def load_studio():
    spec = importlib.util.spec_from_file_location("folkrace_pi4_studio", STUDIO)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def connect(studio, preferred_host=None, wait_s=DEFAULT_WAIT_S):
    """Resolve the SSH target, retrying until the boot-wait budget is spent. Returns target or None."""
    wait_s = max(0.0, min(wait_s, MAX_WAIT_S))
    start = time.time()
    attempt = 0
    while True:
        attempt += 1
        target = studio.resolve_ssh_host(preferred_host)
        elapsed = time.time() - start
        if target:
            print(f"[pi_connect] reachable after {elapsed:.0f}s (attempt {attempt}): {target}")
            return target
        remaining = wait_s - elapsed
        if remaining <= 0:
            print(f"[pi_connect] NOT reachable after {elapsed:.0f}s / {attempt} attempt(s).")
            return None
        print(f"[pi_connect] attempt {attempt}: no Pi yet ({elapsed:.0f}s elapsed, "
              f"{remaining:.0f}s of boot-wait left; booting / joining Wi-Fi?)", flush=True)
        time.sleep(min(RETRY_GAP_S, remaining))


def main():
    ap = argparse.ArgumentParser(description="Find the Pi 4 over SSH with a bounded boot-wait.")
    ap.add_argument("--host", help="host/IP given by the user (skips discovery)")
    ap.add_argument("--wait", type=float, default=DEFAULT_WAIT_S,
                    help=f"max seconds to wait for a booting Pi (default {DEFAULT_WAIT_S:.0f}, max {MAX_WAIT_S:.0f}; 0 = single attempt)")
    ap.add_argument("--run", metavar="CMD", help="run this shell command on the Pi after connecting")
    ap.add_argument("--sync", action="store_true", help="sync_pi_stack(): upload 2_pi4 + brain")
    ap.add_argument("--restart", action="store_true", help="restart_remote_service()")
    args = ap.parse_args()

    studio = load_studio()
    target = connect(studio, args.host, args.wait)
    if not target:
        print("[pi_connect] Pi unreachable. Do NOT retry or scan. Report to the user (still booting, "
              "brownout/weak USB power, powered off, or off the Wi-Fi/hotspot) and ask how to proceed; "
              "rerun with --host <ip> only after the user says the Pi is back or gives a host.")
        return 1

    print(f"PI_TARGET={target}")
    try:
        if args.sync:
            studio.sync_pi_stack(target)
        if args.restart:
            studio.restart_remote_service(target)
        if args.run:
            res = subprocess.run(["ssh", *studio.SSH_OPTS, target, args.run])
            if res.returncode != 0:
                return 2
    except subprocess.CalledProcessError as e:
        print(f"[pi_connect] follow-up action failed: {e}")
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
