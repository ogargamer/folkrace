#!/usr/bin/env python3
"""
================================================================================
  10. LAUNCHER: MODULAR RACE TRACK STUDIO & WEBOTS/MAP EXPORTER
================================================================================
  Interactive 1200mm Tile Snapping, Custom Obstacle Drawing & Local Bundle Export.
  "Test in Webots" computes the racing line and opens the champion preview on the drawn track.
  "Upload to robot" sends the track with its line to the Pi.
  Runs a zero-dependency local web server on port 8088 and opens your browser.

  Usage:
    python 1_launchers/10_track_studio.py
================================================================================
"""

import argparse
import base64
import json
import os
import subprocess
import sys
import threading
import time
import urllib.parse
import webbrowser
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer

DEFAULT_PORT = 8088
DEFAULT_HOST = "0.0.0.0"

ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
STATIC_DIR = os.path.join(ROOT_DIR, "5_webots", "assets", "track_builder")
DEFAULT_OUTPUT_DIR = os.path.join(ROOT_DIR, "data", "maps")
MY_PROJECT_DIR = os.path.join(ROOT_DIR, "5_webots", "simulation", "my_project")
WORLDS_DIR = os.path.join(MY_PROJECT_DIR, "worlds")
WORLD_NAME = "track_studio"  # always the same, so every new track replaces the one before
MAP_FILE = os.path.join(ROOT_DIR, "5_webots", "optimization", "ga_planner_optimizer", "data", f"{WORLD_NAME}_map.json")
PREVIEW_SCRIPT = os.path.join(ROOT_DIR, "1_launchers", "1_champion_preview.py")
REQUIRED_ASSETS = ("track_builder.html", "track_builder.css", "track_builder.js")


def save_bundle(output_dir: str, data: dict) -> list:
    """Writes what the page sent (map picture, map.yaml, layout, Webots world). Returns the file names."""
    os.makedirs(output_dir, exist_ok=True)
    saved = []
    if data.get("png_b64"):
        try:
            png = base64.b64decode(data["png_b64"], validate=True)
        except Exception as e:
            raise ValueError(f"Invalid base64 PNG data: {e}") from e
        with open(os.path.join(output_dir, "track_map.png"), "wb") as f:
            f.write(png)
        saved.append("track_map.png")
    for key, name in (("yaml", "track_map.yaml"), ("track_json", "track_layout.json"), ("wbt", "track_world.wbt")):
        if data.get(key):
            with open(os.path.join(output_dir, name), "w", encoding="utf-8") as f:
                f.write(data[key])
            saved.append(name)
    return saved


class StepFailed(Exception):
    """Shown to the user as it is."""


class TrackRunner:
    """Takes the drawn track through racing line, Webots preview and upload, one job at a time in the background."""

    def __init__(self, output_dir: str):
        self.world_file = os.path.join(output_dir, "track_world.wbt")
        self.lock = threading.Lock()
        self.status = {"running": False, "ok": None, "step": "", "detail": "", "started": 0.0, "line": None}
        self.built = ""      # the world the present map was made from
        self.preview = None  # the champion preview we opened

    def start(self, work) -> bool:
        with self.lock:
            if self.status["running"]:
                return False
            self.status = {"running": True, "ok": None, "step": "Starting", "detail": "", "started": time.time(),
                           "line": None}
        threading.Thread(target=self._run, args=(work,), daemon=True).start()
        return True

    def get_status(self) -> dict:
        status = dict(self.status)
        status["seconds"] = round(time.time() - status.pop("started"))
        return status

    def _run(self, work) -> None:
        try:
            done, ok = work(), True
        except StepFailed as e:
            done, ok = str(e), False
        except Exception as e:
            done, ok = f"{type(e).__name__}: {e}", False
        print(f"[Track Studio] {done}", flush=True)
        self.status = {**self.status, "running": False, "ok": ok, "step": done, "detail": ""}

    def _tool(self, step: str, *cmd: str) -> tuple:
        """Runs a script of tools/ and shows its last line meanwhile. Returns its exit code and lines."""
        self.status = {**self.status, "step": step, "detail": ""}
        print(f"[Track Studio] {step}...", flush=True)
        env = {**os.environ, "PYTHONIOENCODING": "utf-8"}
        proc = subprocess.Popen(
            [sys.executable, "-u", os.path.join(ROOT_DIR, "tools", cmd[0]), *cmd[1:]], cwd=ROOT_DIR, env=env,
            stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, encoding="utf-8",
            errors="replace")
        lines = []
        for line in proc.stdout:
            if line.strip():
                lines.append(line.strip())
                print(f"    {lines[-1]}", flush=True)
                self.status = {**self.status, "detail": lines[-1]}
        return proc.wait(), lines or ["no output"]

    def build(self, world: str) -> dict:
        """Webots world with opponents, and the map with the racing line. Nothing is done twice for the same track."""
        if not world:
            raise StepFailed("There is no track to work with")
        if world != self.built or not os.path.isfile(MAP_FILE):
            self.built = ""
            code, lines = self._tool("Adding opponents", "import_track.py", self.world_file, "--name", WORLD_NAME)
            if code != 0:
                raise StepFailed(lines[-1])
            code, lines = self._tool("Searching the racing line", "make_track_map.py",
                                     os.path.join(WORLDS_DIR, f"{WORLD_NAME}.wbt"), "--out", MAP_FILE)
            if code != 0:
                raise StepFailed(next((x for x in lines if x.startswith("BAD LINE")), lines[-1]))
            self.built = world
        with open(MAP_FILE, encoding="utf-8") as f:
            track = json.load(f)
        self.status = {**self.status, "line": {"points": [[p[0], p[1], p[3]] for p in track["line"]],
                                               "lap_s": track["lap_time_s"]}}
        return track

    def test(self, world: str) -> str:
        close_preview(self.preview)
        track = self.build(world)
        self.status = {**self.status, "step": "Opening Webots"}
        self.preview = subprocess.Popen([sys.executable, PREVIEW_SCRIPT, "--world", WORLD_NAME, "--track", "1"],
                                        cwd=ROOT_DIR)
        time.sleep(3.0)
        if self.preview.poll() is not None:
            raise StepFailed("Webots did not open, see the terminal of the Track Studio")
        return f"Racing line ready, {track['lap_time_s']:.1f} s per lap expected. Webots is open"

    def upload(self, world: str) -> str:
        self.build(world)
        code, lines = self._tool("Sending the track to the robot", "pi_connect.py", "--map", MAP_FILE)
        self._check_pi(code, lines)
        return "The robot has this track and racing line. " + next(
            (x.removeprefix("[map] MAP OK: ") for x in lines if "MAP OK" in x), "")

    def remove_map(self) -> str:
        self._check_pi(*self._tool("Removing the track from the robot", "pi_connect.py", "--remove-map"))
        return "The robot has no track map now and drives by sight only"

    @staticmethod
    def _check_pi(code: int, lines: list) -> None:
        if code == 1:
            raise StepFailed("The robot did not answer. Is the Pi on, and on the same Wi-Fi or hotspot as this PC?")
        if code != 0:
            said = [x.removeprefix("[map] ") for x in lines if x.startswith("[map] ")]
            raise StepFailed(" ".join(said) or lines[-1])


def close_preview(proc) -> None:
    """Closes a preview opened from here, with its Webots and telemetry window: two at once share the same ports."""
    if proc is None or proc.poll() is not None:
        return
    if sys.platform == "win32":
        subprocess.run(["taskkill", "/F", "/T", "/PID", str(proc.pid)], stdout=subprocess.DEVNULL,
                       stderr=subprocess.DEVNULL)
    else:
        proc.terminate()
    proc.wait(timeout=10)


class TrackStudioServer(ThreadingHTTPServer):
    allow_reuse_address = True

    def __init__(self, server_address, handler_class, output_dir: str):
        self.output_dir = os.path.abspath(output_dir)
        self.runner = TrackRunner(self.output_dir)
        super().__init__(server_address, handler_class)


class TrackStudioHandler(SimpleHTTPRequestHandler):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=STATIC_DIR, **kwargs)

    def _send_json(self, status_code: int, payload: dict) -> None:
        raw = json.dumps(payload).encode("utf-8")
        self.send_response(status_code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(raw)))
        self.end_headers()
        self.wfile.write(raw)

    def _serve_static_file(self, filename: str, content_type: str) -> None:
        filepath = os.path.join(STATIC_DIR, filename)
        with open(filepath, "rb") as f:
            data = f.read()
        self.send_response(200)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        parsed = urllib.parse.urlparse(self.path)
        if parsed.path in ("/", "/index.html"):
            self._serve_static_file("track_builder.html", "text/html; charset=utf-8")
            return
        if parsed.path == "/track_builder.css":
            self._serve_static_file("track_builder.css", "text/css; charset=utf-8")
            return
        if parsed.path == "/track_builder.js":
            self._serve_static_file("track_builder.js", "application/javascript; charset=utf-8")
            return

        if parsed.path == "/api/job":
            self._send_json(200, self.server.runner.get_status())
            return

        return super().do_GET()

    def log_message(self, format, *args):
        if "/api/job" not in str(args[0] if args else ""):  # asked twice a second
            super().log_message(format, *args)

    def _is_local_page(self) -> bool:
        """Only the studio page opened on this PC may start programs or reach the robot, no other website or device."""
        host = self.headers.get("Host", "")
        origin = self.headers.get("Origin")
        return (
            self.client_address[0] in ("127.0.0.1", "::1")
            and host.rsplit(":", 1)[0] in ("localhost", "127.0.0.1")
            and origin in (None, f"http://{host}")
        )

    def do_POST(self):
        path = urllib.parse.urlparse(self.path).path
        if path not in ("/api/save_local", "/api/test_track", "/api/upload_map", "/api/remove_map"):
            self._send_json(404, {"status": "error", "message": "Endpoint not found"})
            return
        if path != "/api/save_local" and not self._is_local_page():
            self._send_json(403, {"status": "error", "message": "Only possible on the PC itself, at http://localhost"})
            return

        try:
            content_length = int(self.headers.get("Content-Length", 0))
            data = json.loads(self.rfile.read(content_length).decode("utf-8") or "{}")
        except (ValueError, UnicodeDecodeError) as e:
            self._send_json(400, {"status": "error", "message": f"Invalid JSON payload: {e}"})
            return

        output_dir = self.server.output_dir
        try:
            if path == "/api/save_local":
                saved_files = save_bundle(output_dir, data)
                try:
                    display_dir = os.path.relpath(output_dir, ROOT_DIR)
                except ValueError:
                    display_dir = output_dir
                print(f"[OK] Saved track bundle ({', '.join(saved_files)}) in: {output_dir}")
                self._send_json(200, {"status": "ok", "message": f"Saved track bundle to {display_dir}",
                                      "files": saved_files})
                return

            runner = self.server.runner
            if path == "/api/remove_map":
                work = runner.remove_map
            else:
                save_bundle(output_dir, data)
                world = data.get("wbt") or ""
                work = (lambda: runner.test(world)) if path == "/api/test_track" else (lambda: runner.upload(world))
            if runner.start(work):
                self._send_json(200, {"status": "ok"})
            else:
                self._send_json(409, {"status": "error", "message": "Still busy with the last one"})
        except ValueError as e:
            self._send_json(400, {"status": "error", "message": str(e)})
        except Exception as e:
            self._send_json(500, {"status": "error", "message": str(e)})


def validate_static_assets() -> bool:
    if not os.path.isdir(STATIC_DIR):
        print(f"[ERROR] Track Studio static directory not found: {STATIC_DIR}", file=sys.stderr)
        return False
    missing = [name for name in REQUIRED_ASSETS if not os.path.isfile(os.path.join(STATIC_DIR, name))]
    if missing:
        print(
            f"[ERROR] Missing required Track Studio assets in {STATIC_DIR}: {', '.join(missing)}",
            file=sys.stderr,
        )
        return False
    return True


def run_server(host: str, port: int, output_dir: str, open_browser_tab: bool = True) -> None:
    if not validate_static_assets():
        sys.exit(1)

    print("=" * 70)
    print("  10. MODULAR RACE TRACK STUDIO & WEBOTS/MAP EXPORTER")
    print(f"  WEB STUDIO READY AT: http://localhost:{port}")
    print(f"  LOCAL BUNDLE DIR:    {os.path.abspath(output_dir)}")
    print("=" * 70)

    server = TrackStudioServer((host, port), TrackStudioHandler, output_dir=output_dir)

    if open_browser_tab:
        def open_browser():
            time.sleep(0.5)
            webbrowser.open(f"http://localhost:{port}")

        threading.Thread(target=open_browser, daemon=True).start()

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n[Track Studio Stopped]")
    finally:
        server.server_close()


def main() -> None:
    parser = argparse.ArgumentParser(description="Folkrace Modular Race Track Studio (Launcher 10)")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT, help=f"HTTP port (default: {DEFAULT_PORT})")
    parser.add_argument("--host", default=DEFAULT_HOST, help=f"Bind address (default: {DEFAULT_HOST})")
    parser.add_argument(
        "--output-dir",
        default=DEFAULT_OUTPUT_DIR,
        help=f"Local export bundle directory (default: {DEFAULT_OUTPUT_DIR})",
    )
    parser.add_argument("--no-browser", action="store_true", help="Do not open a browser window automatically")
    args = parser.parse_args()
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(errors="replace")  # the output of the tools is passed on, whatever the terminal can show

    run_server(
        host=args.host,
        port=args.port,
        output_dir=args.output_dir,
        open_browser_tab=not args.no_browser,
    )


if __name__ == "__main__":
    main()
