#!/usr/bin/env python3
"""
ToF failsafe test: runs the real Pi planner loop against simulated sensor telemetry and
checks the motion commands it sends to the ESP32.
  1. A lost side sensor never stops the car; one lost front sensor limits the speed, both stop it
  2. Late front-ToF frames brake at once, holding the steering, and clear on a fresh frame
  3. A full ToF hub restart brakes, switches the motors off and resumes by itself
  4. Pressing Stop during the restart cancels the automatic resume
  5. A hub that stays offline disarms the planner
  6. The bridge needs only one fresh front sensor, brakes when both are late, and ignores side sensors;
     it restarts the ToF hub only after both front sensors have been silent for FRONT_TOF_REBOOT_S
  7. An ESP32 Main reboot is detected once, and normal running never looks like one
Uses UDP port 9877 (fixed in the runner), so it cannot run next to a live MCU bridge.
"""

import json
import os
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
PI4 = ROOT / "2_pi4"
sys.path[:0] = [str(PI4), str(ROOT)]

BRAKE_S = 0.6    # shortened failsafe timings so the test stays quick
RESUME_S = 3.0
SENSOR_PORT, CMD_PORT, DEBUG_PORT, MCU_PORT = 19875, 19878, 19876, 9877

# Left-hand corner ahead, so the planner holds a clear steering command
TOF_OK = [0.55, 0.60, 0.70, 0.85, 1.10, 1.40, 1.70, 1.80, 0.50, 0.45, 0.42, 0.40, 0.38, 0.36, 0.35, 0.34]


class Rig:
    """Stands in for the MCU bridge: feeds telemetry at 60 Hz and records every command."""

    def __init__(self, data_dir: str):
        self.rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx.bind(("127.0.0.1", MCU_PORT))
        self.rx.setblocking(False)
        self.tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.v = 1.5
        self.seq = 10000  # ESP32 Main frame counter, restarts from 0 when it reboots
        env = dict(os.environ, SENSOR_UDP_PORT=str(SENSOR_PORT), PLANNER_CMD_UDP_PORT=str(CMD_PORT),
                   DEBUG_UDP_PORT=str(DEBUG_PORT), PYTHONIOENCODING="utf-8")
        boot = (
            f"import sys; sys.path[:0]=[{str(PI4)!r},{str(ROOT)!r}]\n"
            "import flog_logger, path_planner_runner as r\n"
            f"r.BRAKE_DURATION_S={BRAKE_S}; r.TOF_RESUME_MAX_S={RESUME_S}\n"
            "L=r.BinaryFlightLogger\n"
            f"r.BinaryFlightLogger=lambda **k: L({data_dir!r}, **k)\n"
            "r.run_path_planner()\n"
        )
        self.log = open(os.path.join(data_dir, "runner.log"), "w+", encoding="utf-8")
        self.proc = subprocess.Popen([sys.executable, "-u", "-c", boot], env=env, cwd=str(ROOT),
                                     stdout=self.log, stderr=subprocess.STDOUT)

    def planner(self, cmd: str) -> None:
        self.tx.sendto(cmd.encode(), ("127.0.0.1", CMD_PORT))

    def run(self, seconds: float, ranges=TOF_OK, hub=True, front_ok=True, stale=False, pitch_deg: float = 0.0):
        """Feeds one sensor state for `seconds`; returns (motion commands, text commands)."""
        motion, text = [], []
        t0 = time.perf_counter()
        n = 0
        while time.perf_counter() - t0 < seconds:
            self.seq += 1
            pkt = {
                "seq": self.seq,
                "rpms_act": [0] * 4, "v_est": self.v, "steer_actual_deg": 0.0, "gyro_z": 0.0, "yaw_deg": 0.0,
                "pitch_deg": pitch_deg, "roll_deg": 0.0,
                "mcu_main_connected": True, "flags": {"stm32_front": True, "stm32_rear": True, "imu_online": True},
                "mcu_tof_connected": hub, "tof_front_ok": front_ok, "tof_front_stale": stale,
                "tof_ranges_raw": list(ranges),
            }
            self.tx.sendto(json.dumps(pkt).encode(), ("127.0.0.1", SENSOR_PORT))
            n += 1
            while time.perf_counter() - t0 < n / 60.0:
                time.sleep(0.001)
            while True:
                try:
                    raw = self.rx.recv(512)
                except OSError:
                    break
                if len(raw) == 13:
                    _, _, _, v, steer, mode, _ = struct.unpack("<2sBIhhBB", raw)
                    motion.append((v / 1000.0, steer / 1000.0, mode))
                else:
                    text.append(raw.decode("ascii", "ignore").strip())
        return motion, text

    def read_log(self) -> str:
        with open(self.log.name, encoding="utf-8", errors="replace") as f:
            return f.read()

    def close(self) -> str:
        self.proc.terminate()
        self.proc.wait(10)
        self.log.seek(0)
        out = self.log.read()
        self.log.close()
        self.rx.close()
        self.tx.close()
        return out


def drive(rig: Rig):
    """Asserts the car is driving, and returns the last motion command."""
    motion, _ = rig.run(0.6)
    assert motion and motion[-1][2] == 1 and motion[-1][0] > 0.3, f"not driving: {motion[-3:]}"
    return motion[-1]


def test_runner(rig: Rig) -> None:
    for _ in range(60):  # wait for the brain to load
        if rig.run(0.5)[0]:
            break
    motion, _ = rig.run(0.3)
    assert motion and all(m[0] == 0.0 and m[2] == 0 for m in motion[-5:]), "must stay stopped before Start"

    # Late front frames right at Start must not produce a driving command
    rig.run(0.2, stale=True)
    rig.planner("START")
    motion, text = rig.run(0.3, stale=True)
    assert all(m[0] == 0.0 for m in motion), f"drove on stale data at start: {motion}"
    assert "MOTORS" in text
    drive(rig)

    # 1. Side sensors offline (ToF 1 = channels 4-7, ToF 3 = channels 12-15)
    for dead in (range(4, 8), range(12, 16)):
        motion, text = rig.run(0.8, [0.0 if i in dead else r for i, r in enumerate(TOF_OK)])
        assert all(m[2] == 1 for m in motion) and "ESTOP" not in text, "side sensor loss stopped the car"
        assert motion[-1][0] > 0.3, f"side sensor loss stopped the car: {motion[-1]}"
    print("  [1] side sensor loss keeps driving: PASS")

    # 1b. Front sensor policy on an open straight (v_est fixed at 1.5 m/s)
    from brain.planner_config import MPC_V_CRUISE_MIN as vmin
    OPEN = [2.40] * 16
    def zones(sensor_slots):
        return [0.0 if i in sensor_slots else r for i, r in enumerate(OPEN)]
    rig.run(0.8, OPEN)
    healthy = max(m[0] for m in rig.run(0.8, OPEN)[0])
    assert healthy > 1.5 * vmin + 0.05, f"healthy open straight should run fast: {healthy}"
    for dead in (range(0, 4), range(8, 12)):          # one front sensor offline
        rig.run(0.8, zones(dead))
        sp = [m[0] for m in rig.run(0.6, zones(dead))[0]]
        assert max(sp) <= 2.5 * vmin + 1e-3 and sp[-1] > 0.3, f"one front sensor offline must keep driving within 2.5x minimum: {max(sp)}"
    rig.run(0.8, zones(range(4, 8)))
    sp = [m[0] for m in rig.run(0.6, zones(range(4, 8)))[0]]
    assert max(sp) <= 2.0 * vmin + 1e-3 and sp[-1] > 0.3, f"side sensor offline limit: {max(sp)}"
    motion, _ = rig.run(0.8, zones(list(range(0, 4)) + list(range(8, 12))))  # both front sensors offline
    assert motion[-1][0] == 0.0, f"both front sensors offline must stop: {motion[-1]}"
    rig.run(0.8, OPEN)
    print("  [1b] front sensor policy (one front: 2.5x cruise min, side: 2.0x, both front: stop): PASS")

    # 2. Late front frames
    steer = drive(rig)[1]
    motion, text = rig.run(0.2, stale=True)
    late = motion[3:]
    assert late and all(m[0] == 0.0 and m[2] == 1 for m in late), f"no braking on stale front ToF: {late}"
    assert max(m[1] for m in late) - min(m[1] for m in late) < 1e-6, "steering moved on stale data"
    assert abs(steer) > 0.02 and late[-1][1] * steer > 0, f"steering not held: {steer} -> {late[-1][1]}"
    assert "ESTOP" not in text
    drive(rig)
    print("  [2] late front frames brake with steering held, then resume: PASS")

    # 3. Full hub restart
    rig.run(0.15, stale=True)
    gone = dict(hub=False, front_ok=False, stale=True)
    motion, text = rig.run(BRAKE_S * 0.7, **gone)
    assert all(m[0] == 0.0 and m[2] == 1 for m in motion), "must brake actively first"
    assert abs(motion[-1][1]) > 0.02, "must hold the corner steering while still rolling"
    rig.v = 0.0
    motion, text = rig.run(BRAKE_S * 0.8, **gone)
    assert motion[-1] == (0.0, 0.0, 0) and "ESTOP" in text, f"must end stopped, centered, motors off: {motion[-1]}"
    motion, text = rig.run(0.5)
    assert "E" in text and "MOTORS" in text, f"motors not re-enabled after hub restart: {text}"
    assert motion[-1][0] > 0.3 and motion[-1][2] == 1, f"did not resume: {motion[-1]}"
    print("  [3] hub restart brakes, stops and resumes: PASS")

    # 4. Stop pressed during the outage
    rig.v = 1.5
    drive(rig)
    rig.run(0.3, **gone)
    rig.planner("STOP")
    rig.run(0.3, **gone)
    motion, text = rig.run(BRAKE_S + 0.8)
    assert all(m[0] == 0.0 for m in motion) and "MOTORS" not in text, "drove off after Stop was pressed"
    assert motion[-1][2] == 0
    print("  [4] Stop during the outage cancels the resume: PASS")

    # 5. Hub never comes back in time
    rig.planner("START")
    drive(rig)
    rig.run(RESUME_S + 0.5, **gone)
    motion, text = rig.run(0.8)
    assert all(m[0] == 0.0 for m in motion) and "MOTORS" not in text, "resumed after the time limit"
    print("  [5] long outage disarms: PASS")

    # 7. ESP32 Main reboot restarts the IMU heading, so the learned track must be dropped (once)
    assert "ESP32 Main rebooted" not in rig.read_log(), "false reboot detection during normal running"
    rig.seq = 0
    rig.run(0.5)
    assert rig.read_log().count("ESP32 Main rebooted") == 1, "ESP32 Main reboot not detected exactly once"
    print("  [7] ESP32 Main reboot relearns the track: PASS")

    # 8. RampDetector resets on Stop/Start so stale incline/bridge state never leaks into the next run
    rig.planner("START")
    drive(rig)
    rig.run(0.35, pitch_deg=15.0)   # Latch climb + ramp state during run 1
    rig.run(0.10, pitch_deg=0.0)    # Enter flat bridge-deck timer latch
    rig.planner("STOP")
    rig.run(BRAKE_S + 0.3, pitch_deg=0.0)
    rig.planner("START")
    rig.run(0.5, pitch_deg=0.5)     # Flat ground right after Start
    rig.planner("STOP")
    rig.run(BRAKE_S + 0.3, pitch_deg=0.0)
    from flog_logger import FlogReader
    flogs = sorted(Path(rig.log.name).parent.glob("*.flog"), key=lambda p: p.stat().st_mtime)
    assert flogs, "expected .flog recording from runner"
    frames = list(FlogReader(str(flogs[-1])).iter_frames())
    stepped = [f for f in frames if f["flags_dict"]["brain_stepped"]]
    assert stepped, "expected stepped frames in post-restart .flog"
    ramp_hits = sum(1 for f in stepped[:25] if f["flags_dict"]["is_on_ramp"])
    assert ramp_hits == 0, f"stale ramp_detector state leaked across Stop/Start: {ramp_hits} ramp frames"
    print("  [8] RampDetector resets cleanly on Stop/Start: PASS")


def test_bridge() -> None:
    import mcu_uart_bridge as b

    br = b.MCU_UART_Bridge.__new__(b.MCU_UART_Bridge)
    now = 100.0
    br.last_tof_sensor_rx = {1: 0.0, 2: now - 0.03, 3: 0.0, 4: now - 0.03}
    assert br._front_tofs_online(now, b.FRONT_TOF_STALE_S) == 2, "dead side sensors must not count"
    # One front sensor late or gone: the other keeps the car driving (the brain limits the speed)
    br.last_tof_sensor_rx[4] = now - 0.10
    assert br._front_tofs_online(now, b.FRONT_TOF_STALE_S) == 1
    assert br._are_front_tofs_fresh(now, b.FRONT_TOF_STALE_S), "one fresh front sensor is enough to drive"
    br.last_tof_sensor_rx[4] = now - 0.30
    assert br._front_tofs_online(now) == 1 and br._are_front_tofs_fresh(now)
    # Both front sensors late: brake; both gone: failsafe
    br.last_tof_sensor_rx[2] = now - 0.10
    assert not br._are_front_tofs_fresh(now, b.FRONT_TOF_STALE_S), "both front frames late -> brake"
    assert br._are_front_tofs_fresh(now), "but not yet offline"
    br.last_tof_sensor_rx[2] = now - 0.30
    assert not br._are_front_tofs_fresh(now)
    # Front sensors drop out of the ranges quickly, side sensors keep the longer link timeout
    assert br._tof_sensor_timeout_s(2) == b.FRONT_TOF_STALE_S and br._tof_sensor_timeout_s(4) == b.FRONT_TOF_STALE_S
    assert br._tof_sensor_timeout_s(1) == b.LINK_TIMEOUT_S and br._tof_sensor_timeout_s(3) == b.LINK_TIMEOUT_S
    print("  [6] bridge front-sensor freshness: PASS")

    # Hub restart: only when neither front sensor has delivered a frame for a long time
    def ingest(sensor_id: int) -> None:
        br._ingest_packet(b.MSG_ID_TOF_SUB_TELEM, {"sensor_id": sensor_id, "distances_m": [1.0] * 4})

    br.lock = threading.Lock()
    br.latest_tof_ranges_raw = [0.0] * 16
    for name in ("target0_mm", "target1_mm", "target0_status", "target1_status"):
        setattr(br, "latest_tof_" + name, [0] * 16)
    br.last_tof_sensor_rx = {1: 0.0, 2: 0.0, 3: 0.0, 4: 0.0}
    br._last_front_tof_rx = br._tof_boot_ref_ts = 0.0
    ingest(1)
    assert br._last_front_tof_rx == 0.0, "a side sensor does not count as a front frame"
    ingest(4)
    t = br._last_front_tof_rx
    assert t > 0.0 and br.last_tof_sensor_rx[2] == 0.0
    assert not br._tof_reboot_due(t + 0.5 * b.FRONT_TOF_REBOOT_S), "one front sensor dead: no restart"
    br._tof_boot_ref_ts = t - 100.0
    assert not br._tof_reboot_due(t + b.FRONT_TOF_REBOOT_S - 0.1), "short outage of both: no restart"
    assert br._tof_reboot_due(t + b.FRONT_TOF_REBOOT_S + 0.1), "long outage of both: restart"
    br._tof_boot_ref_ts = t
    assert not br._tof_reboot_due(t + b.TOF_BOOT_GRACE_S - 0.1), "still booting: no second restart"
    print("  [6] hub restart only after a long outage of both front sensors: PASS")


if __name__ == "__main__":
    print("ToF failsafe test")
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as tmp:
        rig = Rig(tmp)
        try:
            test_runner(rig)
        except BaseException:
            print(rig.close()[-3000:])
            raise
        rig.close()
    test_bridge()
    print("ALL PASS")
