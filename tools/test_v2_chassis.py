"""
V2 chassis tests: flipped BNO086 mount, steering-cal form persistence (Sync Config).

V1 tests assumed IMU +Z up. On the V2 chassis the board is flipped 180 deg about
the body X axis; field logs (2026-12-11) showed roll ~178 deg at standstill and
gyro_z / accel_lat mirrored against wheel encoders and the fused yaw.
"""

import json
import math
import os
import re
import sys
import tempfile
import unittest
from typing import Dict, List, Tuple
from unittest import mock

ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PI4_DIR = os.path.join(ROOT_DIR, "2_pi4")
TOOLS_DIR = os.path.join(ROOT_DIR, "tools")
for path_dir in (ROOT_DIR, PI4_DIR, TOOLS_DIR):
    if path_dir not in sys.path:
        sys.path.insert(0, path_dir)

from auto_steering_cal import (  # noqa: E402
    apply_manual_steering_params,
    build_esp_servo_cal_commands,
    normalize_servo_calibration,
)
from test_auto_steering_cal import (  # noqa: E402
    SimulatedSteeringVehicle,
    VirtualSteeringCalibrator,
    _wait_done,
)

IMU_CPP = os.path.join(ROOT_DIR, "3_esp32", "ESP32_Main", "src", "imu_bno08x.cpp")
CONFIG_H = os.path.join(ROOT_DIR, "3_esp32", "ESP32_Main", "include", "config.h")

Quat = Tuple[float, float, float, float]


# ----------------------------------------------------------------------------- #
# Quaternion helpers (Python mirror of quatMul / convertQuaternionToEuler)
# ----------------------------------------------------------------------------- #
def qmul(a: Quat, b: Quat) -> Quat:
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return (
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
    )


def qconj(q: Quat) -> Quat:
    return (q[0], -q[1], -q[2], -q[3])


def qrot(q: Quat, v: Tuple[float, float, float]) -> Tuple[float, float, float]:
    r = qmul(qmul(q, (0.0, *v)), qconj(q))
    return (r[1], r[2], r[3])


def euler_to_q(roll: float, pitch: float, yaw: float) -> Quat:
    r, p, y = (math.radians(a) / 2.0 for a in (roll, pitch, yaw))
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return (
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    )


def q_to_euler(q: Quat) -> Tuple[float, float, float]:
    w, x, y, z = q
    roll = math.degrees(math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)))
    pitch = math.degrees(math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x)))))
    yaw = math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
    return roll, pitch, yaw


def _wrap_deg(a: float) -> float:
    return (a + 180.0) % 360.0 - 180.0


# ----------------------------------------------------------------------------- #
# Parse the firmware mount tables so the tests follow the real source
# ----------------------------------------------------------------------------- #
def _mount_block(version: int) -> str:
    with open(IMU_CPP, "r", encoding="utf-8") as f:
        src = f.read()
    m = re.search(
        rf"#(?:el)?if IMU_MOUNT_VERSION == {version}\n(.*?)(?=\n#elif|\n#else)", src, re.S
    )
    assert m, f"IMU_MOUNT_VERSION == {version} block not found in imu_bno08x.cpp"
    return m.group(1)


def _parse_remap(block: str):
    """Returns f(ix,iy,iz)->(bx,by,bz) from the rotateImuToBody body."""
    terms = {}
    for axis in ("bx", "by", "bz"):
        m = re.search(rf"{axis}\s*=\s*(-?)i([xyz]);", block)
        assert m, f"{axis} assignment not found"
        terms[axis] = (-1.0 if m.group(1) else 1.0, "xyz".index(m.group(2)))

    def remap(v: Tuple[float, float, float]) -> Tuple[float, float, float]:
        return tuple(s * v[i] for s, i in (terms["bx"], terms["by"], terms["bz"]))  # type: ignore[return-value]

    return remap


def _parse_quat(block_or_src: str, name: str) -> Quat:
    m = re.search(rf"{name}\[4\]\s*=\s*\{{([^}}]*)\}}", block_or_src)
    assert m, f"{name} not found"
    inv = 1.0 / math.sqrt(2.0)
    vals = []
    for tok in m.group(1).split(","):
        tok = tok.strip().replace("f", "") if "kInvSqrt2" not in tok else tok.strip()
        vals.append(-inv if tok == "-kInvSqrt2" else inv if tok == "kInvSqrt2" else float(tok))
    return tuple(vals)  # type: ignore[return-value]


def _world_quat() -> Quat:
    with open(IMU_CPP, "r", encoding="utf-8") as f:
        return _parse_quat(f.read(), "kQuatWorld")


def sensor_to_body(version: int, q_sensor: Quat) -> Quat:
    """Python mirror of sensorQuatToBody()."""
    q_m = _parse_quat(_mount_block(version), "kQuatMount")
    return qmul(_world_quat(), qmul(q_sensor, q_m))


class TestImuMountV2(unittest.TestCase):
    def test_config_defaults_to_v2_chassis(self) -> None:
        with open(CONFIG_H, "r", encoding="utf-8") as f:
            cfg = f.read()
        m = re.search(r"#define IMU_MOUNT_VERSION\s+(\d+)", cfg)
        self.assertIsNotNone(m)
        self.assertEqual(int(m.group(1)), 2)

    def test_mount_quaternion_matches_vector_remap(self) -> None:
        """kQuatMount must be the same rotation as rotateImuToBody (q(R^T))."""
        for version in (1, 2):
            block = _mount_block(version)
            remap = _parse_remap(block)
            q_m = _parse_quat(block, "kQuatMount")
            for v in ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), (0.3, -0.7, 0.5)):
                # body vector b = R s  <=>  s = R^T b = q_m b q_m*
                b = remap(v)
                s_back = qrot(q_m, b)
                for got, want in zip(s_back, v):
                    self.assertAlmostEqual(got, want, places=6, msg=f"V{version} v={v}")

    def test_v2_remap_is_flip_about_body_x(self) -> None:
        remap = _parse_remap(_mount_block(2))
        # Gyro: car yawing CCW (+Z_body) reads -Z on the flipped board -> must map back to +
        self.assertEqual(remap((0.0, 0.0, -1.0)), (0.0, 0.0, 1.0))
        # Forward axis keeps its sign (accel_fwd matched dv/dt in field logs, ratio +0.95)
        self.assertEqual(remap((0.0, -1.0, 0.0))[0], 1.0)
        # Lateral is mirrored vs V1 (centripetal accel_lat read negative in left arcs)
        self.assertEqual(remap((1.0, 0.0, 0.0))[1], -_parse_remap(_mount_block(1))((1.0, 0.0, 0.0))[1])

    def test_field_standstill_attitude_becomes_level(self) -> None:
        """Logged V2 standstill (old V1 remap): roll 178.1, pitch 7.8. With V2 the car reads level-ish."""
        a = 1.0 / math.sqrt(2.0)
        m0 = (a, 0.0, 0.0, a)  # legacy V1 remap conjugated the quaternion by Rz(+90)
        for yaw in (0.0, 47.0, -133.0):
            q_logged = euler_to_q(178.1, 7.8, yaw)
            q_sensor = qmul(qmul(qconj(m0), q_logged), m0)
            roll, pitch, yaw_new = q_to_euler(sensor_to_body(2, q_sensor))
            self.assertLess(abs(roll), 3.0, (roll, pitch))
            self.assertLess(abs(pitch), 9.0, (roll, pitch))
            # World yaw reference unchanged vs legacy (no heading jump after re-flash)
            self.assertAlmostEqual(_wrap_deg(yaw_new - yaw), 0.0, delta=0.5)

    def test_ccw_turn_gives_positive_gyro_and_increasing_yaw(self) -> None:
        remap = _parse_remap(_mount_block(2))
        q_m = _parse_quat(_mount_block(2), "kQuatMount")
        q_body0 = euler_to_q(0.0, 0.0, 10.0)
        q_body1 = qmul(euler_to_q(0.0, 0.0, 30.0), q_body0)  # +30 deg CCW about world up
        # Physical sensor orientation for each body pose: Q_s = Q_b R  (q_s = q_b * q_m*)
        q_s0 = qmul(q_body0, qconj(q_m))
        q_s1 = qmul(q_body1, qconj(q_m))
        y0 = q_to_euler(sensor_to_body(2, q_s0))[2]
        y1 = q_to_euler(sensor_to_body(2, q_s1))[2]
        self.assertAlmostEqual(_wrap_deg(y1 - y0), 30.0, delta=1e-6)
        # Gyro: body rate +Z expressed in sensor frame, then remapped back
        w_sensor = qrot(qconj(q_m), (0.0, 0.0, 1.0))
        self.assertAlmostEqual(remap(w_sensor)[2], 1.0, places=6)

    def test_field_arc_evidence_consistent_after_fix(self) -> None:
        """
        Steering-cal left arc (1130 us, forward, 0.35 m/s), V1 firmware on V2 chassis:
        gyro_z -1.369 rad/s, yaw_deg -15 -> +123 deg, wheels commanded 138 rpm each,
        actual RL 94 / RR 148 rpm. Encoders + fused yaw say LEFT (CCW); old gyro said right.
        """
        old_remap = _parse_remap(_mount_block(1))
        new_remap = _parse_remap(_mount_block(2))
        # Reconstruct the raw sensor z-rate from the logged V1 value, re-map with V2
        raw = (0.0, 0.0, -1.369)  # V1 bz = iz
        self.assertAlmostEqual(old_remap(raw)[2], -1.369)
        gz_v2 = new_remap(raw)[2]
        rear_diff = 148.0 - 94.0  # RR - RL > 0 => CCW
        yaw_change = 123.0 - (-15.0)
        self.assertGreater(gz_v2, 0.0)
        self.assertGreater(gz_v2 * rear_diff, 0.0)
        self.assertGreater(gz_v2 * yaw_change, 0.0)


class TestMirroredGyroDiagnosis(unittest.TestCase):
    def test_mirrored_gyro_reports_mount_hint(self) -> None:
        sim = SimulatedSteeringVehicle(true_center_us=1510.0, spike_hook=lambda _i, _leg, gz: -gz)
        cal = VirtualSteeringCalibrator(sim)
        res = cal.start(mode="calibrate_endpoints", min_pwm_us=1240.0, max_pwm_us=1780.0)
        self.assertTrue(res["started"], res)
        st = _wait_done(cal)
        self.assertEqual(st["phase"], "ERROR", st)
        self.assertIn("mirrored", st["message"])
        self.assertIn("IMU_MOUNT_VERSION", st["message"])


def _v2_sim(**kw) -> SimulatedSteeringVehicle:
    """V2 numbers from the 2026-12-11 run: center 1382.3, 20.6° at 1134 us, 22.0° at 1630 us."""
    sim = SimulatedSteeringVehicle(
        true_center_us=1382.3,
        left_gain_deg_per_us=20.6 / (1382.3 - 1134.0),
        right_gain_deg_per_us=22.0 / (1630.0 - 1382.3),
        supports_praw=True,
        **kw,
    )
    with sim.lock:
        sim.cal = normalize_servo_calibration({"servo_center_us": 1382.3})
        sim.trim_us = 1382.3 - 1510.0
    return sim


class TestSteeringCalVerification(unittest.TestCase):
    def _run(self, sim: SimulatedSteeringVehicle) -> Dict[str, object]:
        cal = VirtualSteeringCalibrator(sim)
        res = cal.start(mode="calibrate_endpoints", min_pwm_us=1134.0, max_pwm_us=1630.0)
        self.assertTrue(res["started"], res)
        return _wait_done(cal)

    def test_verify_pass_drives_esp_full_lock_commands(self) -> None:
        sim = _v2_sim()
        st = self._run(sim)
        self.assertEqual(st["phase"], "CALIBRATED", st["message"])
        self.assertTrue(st["verified"])
        self.assertEqual(st["max_iterations"], 4)
        hist = st["history"]
        self.assertEqual([h["method"] for h in hist], ["measure", "measure", "verify", "verify"])
        # Verify goes through the ESP32's own steering path, after the calibration was sent
        cmds = sim.commands
        i_save = max(i for i, c in enumerate(cmds) if c.startswith("SERVO_CAL "))
        self.assertIn("A 0.0", cmds[i_save:])
        self.assertIn("A 180.0", cmds[i_save:])
        saved = sim.cal
        verify = {h["side"]: h for h in hist if h["method"] == "verify"}
        # Right side is commanded at the shortened ESP endpoint, never driven during measure
        self.assertAlmostEqual(verify["RIGHT"]["pwm_us"], saved["cmd_max_us"], delta=1.0)
        self.assertLess(saved["cmd_max_us"], 1630.0)
        for h in verify.values():
            self.assertEqual(h["target_deg"], saved["effective_max_steer_deg"])
            self.assertLessEqual(abs(h["err_deg"]), 1.5)
        self.assertIn("Verified", st["message"])

    def test_verify_flags_esp_not_applying_servo_cal(self) -> None:
        class StaleEspSim(SimulatedSteeringVehicle):
            def send_cmd(self, raw: bytes) -> bool:
                if raw.decode().upper().startswith("SERVO_CAL "):
                    with self.lock:
                        self.commands.append(raw.decode().strip())
                    return True  # firmware ignores the new endpoints
                return super().send_cmd(raw)

        sim = StaleEspSim(
            true_center_us=1382.3,
            left_gain_deg_per_us=20.6 / 248.3,
            right_gain_deg_per_us=22.0 / 247.7,
            supports_praw=True,
        )
        with sim.lock:
            sim.cal = normalize_servo_calibration({"servo_center_us": 1382.3})
            sim.trim_us = 1382.3 - 1510.0
            sim.esp_left_span_us = sim.esp_right_span_us = 271.0  # Endpoints from before this calibration
        st = self._run(sim)
        self.assertEqual(st["phase"], "VERIFY_FAILED", st["message"])
        self.assertFalse(st["verified"])
        self.assertIn("SERVO_CAL not applied", st["message"])
        # The measured calibration is still saved
        self.assertTrue(sim.cal["calibrated"])
        self.assertEqual(sim.cal["servo_min_us"], 1134.0)

    def test_verify_flags_unrepeatable_angle(self) -> None:
        sim = _v2_sim()

        def loosen_after_save(s: SimulatedSteeringVehicle) -> None:
            if any(c == "SERVO_CAL_SAVE" for c in s.commands):
                s.step_hook = None
                s.left_gain_deg_per_us *= 1.15  # linkage slop: left lock now ~3° further

        sim.step_hook = loosen_after_save
        st = self._run(sim)
        self.assertEqual(st["phase"], "VERIFY_FAILED", st["message"])
        self.assertIn("left full lock", st["message"])
        self.assertIn("Re-tune Saved Angles", st["message"])

    def test_legacy_firmware_skips_verify(self) -> None:
        sim = _v2_sim()
        sim.supports_praw = False
        cal = VirtualSteeringCalibrator(sim)
        cal._supports_praw = None  # no PRAW/SERVO_CAL: A dial uses compile-time spans
        self.assertTrue(cal.start(mode="calibrate_endpoints", min_pwm_us=1134.0, max_pwm_us=1630.0)["started"])
        st = _wait_done(cal)
        self.assertEqual(st["phase"], "CALIBRATED", st["message"])
        # No "verify" entries. (The legacy A dial itself may reach A 180: the measured
        # 22.0° right lock is past the configured steering limit.)
        self.assertEqual([h["method"] for h in st["history"]], ["measure", "measure"])


class TestSteeringFormPersistence(unittest.TestCase):
    """GUI Sync Config must save typed params permanently (like Set Center)."""

    BASE = {
        "servo_center_us": 1382.3,
        "servo_min_us": 1111.3,
        "servo_max_us": 1653.3,
        "left_angle_deg": 32.22,
        "right_angle_deg": 32.22,
        "ackermann_percent": 30.0,
        "calibrated": True,
        "endpoints_verified_at_center": True,
    }

    def test_apply_manual_endpoints_estimates_angles(self) -> None:
        cal = normalize_servo_calibration(self.BASE)
        out = apply_manual_steering_params(cal, min_pwm_us=1134.0, max_pwm_us=1630.0)
        self.assertEqual(out["servo_min_us"], 1134.0)
        self.assertEqual(out["servo_max_us"], 1630.0)
        self.assertEqual(out["endpoint_source"], "manual")
        self.assertFalse(out["calibrated"])
        # Shorter spans -> smaller (estimated) angles, never larger
        self.assertLess(out["left_angle_deg"], 32.22)
        self.assertLess(out["right_angle_deg"], 32.22)
        self.assertGreater(out["left_angle_deg"], 25.0)
        # New endpoints become the physical lock; commands stay inside it, and the
        # side with the smaller angle (sets effective_max_steer) goes exactly there
        self.assertEqual(out["lock_left_span_us"], round(1382.3 - 1134.0, 1))
        self.assertGreaterEqual(out["cmd_min_us"], 1134.0)
        self.assertLessEqual(out["cmd_max_us"], 1630.0)
        tight = "cmd_min_us" if out["left_angle_deg"] <= out["right_angle_deg"] else "cmd_max_us"
        self.assertAlmostEqual(out[tight], 1134.0 if tight == "cmd_min_us" else 1630.0, delta=0.05)

    def test_unchanged_endpoints_keep_calibrated_state(self) -> None:
        cal = normalize_servo_calibration(self.BASE)
        out = apply_manual_steering_params(cal, min_pwm_us=1111.3, max_pwm_us=1653.3, arc_distance_m=0.8)
        self.assertTrue(out["calibrated"])
        self.assertTrue(out["endpoints_verified_at_center"])
        self.assertEqual(out["left_angle_deg"], 32.22)
        self.assertEqual(out["ui_arc_distance_m"], 0.8)

    def test_inner_outer_lock_sets_measured_ackermann(self) -> None:
        cal = normalize_servo_calibration(self.BASE)
        out = apply_manual_steering_params(cal, inner_lock_deg=35.0, outer_lock_deg=29.5)
        self.assertEqual(out["ackermann_source"], "measured_inner_outer")
        self.assertEqual(out["inner_lock_deg"], 35.0)
        self.assertEqual(out["outer_lock_deg"], 29.5)
        self.assertEqual(out["ui_inner_lock_deg"], 35.0)
        with self.assertRaises(ValueError):
            apply_manual_steering_params(cal, inner_lock_deg=35.0, outer_lock_deg=None)
        with self.assertRaises(ValueError):
            apply_manual_steering_params(cal, inner_lock_deg=29.0, outer_lock_deg=31.0)

    def test_debug_server_sync_persists_across_restart_and_calibration(self) -> None:
        import debug_server  # noqa: E402

        orig_path = debug_server.SERVO_TRIM_CFG_PATH
        sent: List[bytes] = []
        with tempfile.TemporaryDirectory() as tmpdir:
            cfg_file = os.path.join(tmpdir, "servo_trim.json")
            debug_server.SERVO_TRIM_CFG_PATH = cfg_file
            try:
                with open(cfg_file, "w", encoding="utf-8") as f:
                    json.dump(self.BASE, f)
                with mock.patch.object(debug_server, "send_mcu_cmd", side_effect=lambda c: sent.append(c) or True):
                    state = debug_server.DebugServerState()
                    form: Dict[str, object] = {
                        "min_pwm_us": 1134.0,
                        "max_pwm_us": 1630.0,
                        "arc_distance_m": 0.70,
                        "cruise_speed": 0.35,
                        "inner_lock_deg": 34.0,
                        "outer_lock_deg": 29.0,
                    }
                    saved = state.save_manual_steering_params(form)

                # ESP32 got the new endpoints and an NVS save
                txt = b"".join(sent).decode()
                self.assertIn(
                    f"SERVO_CAL {saved['cmd_min_us']:.1f} 1382.3 {saved['cmd_max_us']:.1f} "
                    f"{saved['effective_max_steer_deg']:.2f}",
                    txt,
                )
                self.assertIn("SERVO_CAL_SAVE", txt)
                self.assertIn("TRIM_SAVE", txt)

                # "Restart": a fresh state reads everything back from disk
                state2 = debug_server.DebugServerState()
                cal2 = state2.get_servo_calibration()
                for key, want in (
                    ("servo_min_us", 1134.0),
                    ("servo_max_us", 1630.0),
                    ("ui_arc_distance_m", 0.70),
                    ("ui_cruise_speed", 0.35),
                    ("ui_inner_lock_deg", 34.0),
                    ("ui_outer_lock_deg", 29.0),
                    ("ackermann_percent", saved["ackermann_percent"]),
                    ("endpoint_source", "manual"),
                ):
                    self.assertEqual(cal2[key], want, key)

                # A calibration run rebuilds the dict from scratch: form values must survive
                cal3 = state2.save_servo_calibration(
                    {
                        "servo_center_us": 1382.3,
                        "servo_min_us": 1120.0,
                        "servo_max_us": 1640.0,
                        "left_angle_deg": 31.0,
                        "right_angle_deg": 30.5,
                        "calibrated": True,
                    }
                )
                self.assertEqual(cal3["ui_arc_distance_m"], 0.70)
                self.assertEqual(cal3["ui_cruise_speed"], 0.35)
                self.assertEqual(cal3["endpoint_source"], "measured")

                # Set Center keeps them too
                state2.save_servo_center(1390.0)
                with open(cfg_file, "r", encoding="utf-8") as f:
                    persisted = json.load(f)
                self.assertEqual(persisted["ui_arc_distance_m"], 0.70)
                self.assertEqual(persisted["ui_inner_lock_deg"], 34.0)

                # Blank lock inputs clear the stored form values but keep the Ackermann %
                with mock.patch.object(debug_server, "send_mcu_cmd", return_value=True):
                    pct_before = state2.get_servo_calibration()["ackermann_percent"]
                    cleared = state2.save_manual_steering_params({"inner_lock_deg": None, "outer_lock_deg": None})
                self.assertIsNone(cleared["ui_inner_lock_deg"])
                self.assertEqual(cleared["ackermann_percent"], pct_before)
            finally:
                debug_server.SERVO_TRIM_CFG_PATH = orig_path

    def test_legacy_file_without_form_fields_gets_defaults(self) -> None:
        cal = normalize_servo_calibration({"servo_center_us": 1382.3})
        self.assertEqual(cal["ui_arc_distance_m"], 0.55)
        self.assertEqual(cal["ui_cruise_speed"], 0.40)
        self.assertIsNone(cal["ui_inner_lock_deg"])
        self.assertEqual(cal["endpoint_source"], "default")
        # ESP command builder unaffected by the extra keys
        self.assertTrue(any(c.startswith(b"SERVO_CAL ") for c in build_esp_servo_cal_commands(cal)))


if __name__ == "__main__":
    unittest.main()
