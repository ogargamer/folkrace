# Raspberry Pi Connectivity Rule

Find and reach the Pi with the same code as Pi4 Debug Studio (`1_launchers/4_pi4_debug_studio.py`), never with a hand-typed `ssh robot` / fixed IP. The Pi's IP changes per network (phone hotspot), and the studio already handles that: last known host, ARP cache, mDNS, defaults, then a subnet probe.

- Resolve the SSH target once with `resolve_ssh_host()` (returns `admin@<ip>`, or `robot` on the old Wi-Fi, or `None`). Use the returned target for every ssh/scp. Run the studio's own functions for deploys: `sync_pi_stack(target)` and `restart_remote_service(target)`.
- Call it from Python (the filename starts with a digit, so load it with importlib):

  ```
  python -c "import importlib.util as u; s=u.spec_from_file_location('studio','1_launchers/4_pi4_debug_studio.py'); m=u.module_from_spec(s); s.loader.exec_module(m); t=m.resolve_ssh_host(); print(t)"
  ```

- The studio's discovery is the only network probing allowed. Do not write your own ping loops, subnet sweeps, retry loops, or `ssh -o ConnectTimeout` guessing against fixed addresses, and do not use `connect_to_pi()` (it retries for 90 s).
- If `resolve_ssh_host()` returns `None`: the Pi is unreachable. Do not call it again in a loop. Report immediately (common causes: still booting, brownout/undervoltage from weak USB power, powered off, or off the Wi-Fi/hotspot) and ask the user how to proceed. Call it again only after the user says the Pi is back or gives a host, passing that host as `preferred_host`.
