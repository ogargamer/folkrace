"""Phone start/stop: 5 s countdown on the Pi, stop, cancellation and stale-start rejection."""

import json
import os
import sys
import threading
import time
import unittest
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer
from unittest import mock

ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PI4_DIR = os.path.join(ROOT_DIR, "2_pi4")
for path_dir in (ROOT_DIR, PI4_DIR):
    if path_dir not in sys.path:
        sys.path.insert(0, path_dir)

import debug_server as ds  # noqa: E402

DELAY_S = 0.4
BRIDGE_OK = {"mcu_main_connected": True, "tof_front_ok": True, "flags": {"stm32_front": True, "stm32_rear": True}}


class PhoneRunTest(unittest.TestCase):
    def setUp(self) -> None:
        self.planner_cmds = []
        self.mcu_cmds = []
        self.state = ds.DebugServerState()
        for p in (
            mock.patch.object(ds, "START_DELAY_S", DELAY_S),
            mock.patch.object(ds, "STATE", self.state),
            mock.patch.object(ds, "send_planner_cmd", side_effect=lambda c: self.planner_cmds.append(c) or True),
            mock.patch.object(ds, "send_mcu_cmd", side_effect=lambda c: self.mcu_cmds.append(c) or True),
        ):
            p.start()
            self.addCleanup(p.stop)
        self.httpd = ThreadingHTTPServer(("127.0.0.1", 0), ds.DebugHTTPRequestHandler)
        self.httpd.daemon_threads = True
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()
        self.addCleanup(self.httpd.server_close)
        self.addCleanup(self.httpd.shutdown)
        self.feed()

    def feed(self, running: bool = False, mode: str = "STOPPED", bridge=BRIDGE_OK) -> None:
        self.state.last_planner_pkt_time = time.time()
        self.state.note_run_telemetry({"planner_running": running, "mode": mode}, True)
        self.state.note_run_telemetry(bridge, False)

    def req(self, path, body=None):
        data = None if body is None else json.dumps(body).encode()
        r = urllib.request.Request(f"http://127.0.0.1:{self.httpd.server_port}{path}", data=data)
        try:
            with urllib.request.urlopen(r, timeout=3) as resp:
                raw = resp.read()
        except urllib.error.HTTPError as e:
            raw = e.read()
        return raw if path == "/phone" else json.loads(raw)

    def start(self):
        return self.req("/api/run/start", {"token": self.req("/api/run")["token"]})

    def test_start_waits_for_delay_then_drives(self) -> None:
        res = self.start()
        self.assertTrue(res["ok"])
        self.assertEqual(res["state"], "countdown")
        time.sleep(DELAY_S * 0.5)
        self.assertEqual(self.planner_cmds, [])
        time.sleep(DELAY_S)
        self.assertEqual(self.planner_cmds, [b"START\n"])
        self.assertEqual(self.mcu_cmds, [b"E\n", b"MOTORS\n"])
        self.assertEqual(self.req("/api/run")["state"], "running")

    def test_stop_during_countdown_prevents_start(self) -> None:
        self.start()
        self.assertTrue(self.req("/api/run/stop", {})["ok"])
        time.sleep(DELAY_S * 1.8)
        self.assertEqual(self.planner_cmds, [b"STOP\n"])

    def test_stop_while_driving_leaves_braking_to_planner(self) -> None:
        self.state.set_planner_run(True)
        self.mcu_cmds.clear()
        self.feed(running=True, mode="DRIVE")
        self.assertEqual(self.req("/api/run/stop", {})["state"], "braking")
        self.assertEqual(self.planner_cmds[-1], b"STOP\n")
        self.assertEqual(self.mcu_cmds, [])  # an ESTOP here would cut the active braking

    def test_stop_without_planner_cuts_motors(self) -> None:
        self.state.last_planner_pkt_time = 0.0
        self.req("/api/run/stop", {})
        self.assertEqual(self.mcu_cmds, [b"ESTOP\n", b"RESET\n"])

    def test_late_or_repeated_start_is_rejected(self) -> None:
        token = self.req("/api/run")["token"]
        self.req("/api/run/stop", {})
        self.assertFalse(self.req("/api/run/start", {"token": token})["ok"])
        self.assertFalse(self.req("/api/run/start", {})["ok"])
        time.sleep(DELAY_S * 1.5)
        self.assertNotIn(b"START\n", self.planner_cmds)

    def test_missing_link_blocks_start_and_cancels_countdown(self) -> None:
        self.state._link_ok_t.pop("tof")
        self.assertIn("Front ToF offline", self.start()["error"])
        self.feed()
        self.assertTrue(self.start()["ok"])
        self.state._link_ok_t.pop("main")
        time.sleep(DELAY_S * 1.8)
        st = self.req("/api/run")
        self.assertEqual(self.planner_cmds, [])
        self.assertIn("Start cancelled", st["message"])

    def test_dashboard_estop_cancels_countdown_but_keepalive_does_not(self) -> None:
        self.start()
        self.req("/api/mcu/command", {"action": "keepalive"})
        self.assertEqual(self.req("/api/run")["state"], "countdown")
        self.req("/api/mcu/command", {"action": "estop"})
        time.sleep(DELAY_S * 1.8)
        self.assertEqual(self.planner_cmds, [])

    def test_dashboard_toggle_still_works(self) -> None:
        self.assertTrue(self.req("/api/mcu/command", {"action": "planner", "enable": True})["planner_running"])
        self.assertFalse(self.req("/api/mcu/command", {"action": "planner", "enable": False})["planner_running"])
        self.assertEqual(self.planner_cmds, [b"START\n", b"STOP\n"])

    def test_planner_disarming_itself_is_shown(self) -> None:
        self.state.set_planner_run(True)
        self.state._run_cmd_t -= 1.0
        self.feed(running=False, mode="STOPPED")
        self.assertEqual(self.req("/api/run")["state"], "stopped")

    def test_phone_stays_lightweight(self) -> None:
        page = self.req("/phone")
        self.assertIn(b"/api/run/stop", page)
        self.assertLess(len(page), 10_000)
        # No HUD stream and no UDP telemetry forwarding for the phone, even from a LAN address
        handler = object.__new__(ds.DebugHTTPRequestHandler)
        handler.client_address = ("10.0.0.5", 5000)
        handler._send_json = lambda *a, **k: None
        handler._serve_file = lambda *a, **k: None
        for path in ("/phone", "/api/run"):
            handler.path = path
            handler.do_GET()
        self.assertEqual(self.state.forward_targets, set())
        self.assertFalse(self.state.has_live_viewer())


if __name__ == "__main__":
    unittest.main()
