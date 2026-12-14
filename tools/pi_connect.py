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
  python tools/pi_connect.py --map <track>_map.json   # send a track map with racing line (tools/make_track_map.py)
  python tools/pi_connect.py --remove-map       # drive by sight only again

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


def remote(studio, target, cmd):
    """Runs a command on the Pi. Returns its exit code and output."""
    res = subprocess.run(["ssh", *studio.SSH_OPTS, target, cmd], capture_output=True, text=True, encoding="utf-8",
                         errors="replace")
    return res.returncode, (res.stdout + res.stderr).strip()


def send_map(studio, target, path):
    """Uploads a track map, lets the Pi check it, and only then makes it the one the robot drives with."""
    folder = studio.REMOTE_DIR
    code, _ = remote(studio, target, f"grep -q TRACK_MAP_PATH {folder}/path_planner_runner.py")
    if code == 255:
        print("[map] The connection to the Pi broke. Nothing was changed.")
        return False
    if code != 0:
        print("[map] The code on the Pi is older and does not use maps. Nothing was changed. "
              "Upload the code first: python tools/pi_connect.py --sync --restart")
        return False
    subprocess.run(["scp", *studio.SSH_OPTS, str(path), studio.scp_remote(target, f"{folder}/track_map.new")], check=True)
    code, out = remote(studio, target, f"cd {folder} && python3 brain/known_track.py track_map.new")
    print("\n".join(f"[map] {line}" for line in out.splitlines() if line.startswith("MAP ")) or f"[map] {out[-600:]}")
    if code != 0 or "MAP OK" not in out:
        remote(studio, target, f"rm -f {folder}/track_map.new")
        print("[map] The robot cannot use this map. It keeps what it had before.")
        return False
    code, out = remote(studio, target, f"mv {folder}/track_map.new {folder}/track_map.json")
    if code != 0:
        print(f"[map] Not switched to the new map: {out}")
        return False
    studio.restart_remote_service(target)
    print("[map] The robot now has this track and racing line. Put it where the start is drawn, facing the same way.")
    return True


def main():
    ap = argparse.ArgumentParser(description="Find the Pi 4 over SSH with a bounded boot-wait.")
    ap.add_argument("--host", help="host/IP given by the user (skips discovery)")
    ap.add_argument("--wait", type=float, default=DEFAULT_WAIT_S,
                    help=f"max seconds to wait for a booting Pi (default {DEFAULT_WAIT_S:.0f}, max {MAX_WAIT_S:.0f}; 0 = single attempt)")
    ap.add_argument("--run", metavar="CMD", help="run this shell command on the Pi after connecting")
    ap.add_argument("--sync", action="store_true", help="sync_pi_stack(): upload 2_pi4 + brain")
    ap.add_argument("--restart", action="store_true", help="restart_remote_service()")
    ap.add_argument("--map", type=Path, metavar="FILE", help="send a track map, check it on the Pi and restart the service")
    ap.add_argument("--remove-map", action="store_true", help="delete the track map from the Pi and restart the service")
    args = ap.parse_args()
    if args.map and not args.map.is_file():
        ap.error(f"no such map: {args.map}")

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
        if args.map and not send_map(studio, target, args.map):
            return 2
        if args.remove_map:
            code, out = remote(studio, target, f"rm -f {studio.REMOTE_DIR}/track_map.json")
            if code != 0:
                print(f"[map] Not removed: {out}")
                return 2
            studio.restart_remote_service(target)
            print("[map] Map removed, the robot drives by sight only.")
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
