#!/usr/bin/env python3
"""
ToF failsafe test: runs the real Pi planner loop against simulated sensor telemetry and
checks the motion commands it sends to the ESP32.
  1. A lost side sensor never stops the car
  2. Late front-ToF frames brake at once, holding the steering, and clear on a fresh frame
  3. A full ToF hub restart brakes, switches the motors off and resumes by itself
  4. Pressing Stop during the restart cancels the automatic resume
  5. A hub that stays offline disarms the planner
  6. The bridge reports stale front sensors, and ignores side sensors
Uses UDP port 9877 (fixed in the runner), so it cannot run next to a live MCU bridge.
"""

import json
import os
import socket
import struct
import subprocess
import sys
import tempfile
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

    def run(self, seconds: float, ranges=TOF_OK, hub=True, front_ok=True, stale=False):
        """Feeds one sensor state for `seconds`; returns (motion commands, text commands)."""
        motion, text = [], []
        t0 = time.perf_counter()
        n = 0
        while time.perf_counter() - t0 < seconds:
            pkt = {
                "rpms_act": [0] * 4, "v_est": self.v, "steer_actual_deg": 0.0, "gyro_z": 0.0, "yaw_deg": 0.0,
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


def test_bridge() -> None:
    import mcu_uart_bridge as b

    br = b.MCU_UART_Bridge.__new__(b.MCU_UART_Bridge)
    now = 100.0
    br.last_tof_sensor_rx = {1: 0.0, 2: now - 0.03, 3: 0.0, 4: now - 0.03}
    assert br._are_front_tofs_fresh(now, b.FRONT_TOF_STALE_S), "dead side sensors must not count"
    br.last_tof_sensor_rx[4] = now - 0.10
    assert not br._are_front_tofs_fresh(now, b.FRONT_TOF_STALE_S), "100 ms old front frame is stale"
    assert br._are_front_tofs_fresh(now), "but not yet offline"
    br.last_tof_sensor_rx[4] = now - 0.30
    assert not br._are_front_tofs_fresh(now)
    print("  [6] bridge front-sensor freshness: PASS")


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
