#!/usr/bin/env python3
"""
================================================================================
  FOLKRACE PI 4: HIGH-SPEED MCU BINARY UART INGESTION BRIDGE
================================================================================
  Listens to binary UART telemetry from:
    1. ESP32 Main (Chassis Dynamics, 4-Wheel RPMs, IMU, Servo Feedback) @ 100 Hz
    2. ESP32 ToF Hub (VL53L8CX 16-zone distance arrays) @ 60 Hz

  Feeds parsed real-hardware frames directly to:
    - Path Planner Pipeline (Core 1)
    - Debug Server & Black Box Flight Recorder (Core 2) via UDP 127.0.0.1:9876
================================================================================
"""

import os
import sys
import time
import signal
import socket
import select
import json
import glob
import threading
from collections import deque
from typing import Optional, Dict, Any, Tuple, List, Set

CURR_DIR = os.path.dirname(os.path.abspath(__file__))
if CURR_DIR not in sys.path:
    sys.path.insert(0, CURR_DIR)

from mcu_telemetry_protocol import (
    MCU_SYNC,
    PI_SYNC,
    MSG_ID_CHASSIS_TELEM,
    MSG_ID_SLIP_DIAG,
    SLIP_DIAG_SIZE,
    decode_slip_diag_packet,
    MSG_ID_MCU_400HZ_BATCH,
    MCU_400HZ_MAX_BATCH,
    MCU_400HZ_SAMPLE_SIZE,
    decode_mcu_400hz_batch,
    MSG_ID_TOF_TELEM,
    MSG_ID_TOF_SUB_TELEM,
    CHASSIS_SIZE,
    TOF_SIZE,
    TOF_SUB_SIZE,
    TOF_SUB44_SIZE,
    TOF_SUB52_SIZE,
    TOF_SUB60_SIZE,
    CMD_SIZE,
    decode_chassis_packet,
    decode_tof_packet,
    decode_tof_sub_packet,
    encode_motion_command,
)
from tof_latency_compensator import ToFLatencyCompensator, SENSOR_NAMES

# Mapping of sensor_id (1..4) from ESP32_ToF to 16-channel array slots matching SENSOR_NAMES:
# Sensor 1: Front-Left Outer (49.1° to 82.9° Left)  -> slots 4..7
# Sensor 2: Front-Left Center (4.1° to 37.9° Left)   -> slots 0..3
# Sensor 3: Front-Right Outer (49.1° to 82.9° Right) -> slots 12..15
# Sensor 4: Front-Right Center (4.1° to 37.9° Right) -> slots 8..11
SENSOR_CHANNEL_SLOTS = {
    1: [4, 5, 6, 7],
    2: [0, 1, 2, 3],
    3: [12, 13, 14, 15],
    4: [8, 9, 10, 11],
}
CRITICAL_TOF_SENSORS = (2, 4)  # Front-Left Center & Front-Right Center (critical for forward driving)

try:
    import serial
    HAS_SERIAL = True
except ImportError:
    HAS_SERIAL = False

UDP_DISPATCH_HOST = "127.0.0.1"
UDP_DISPATCH_PORT = 9876
UDP_CMD_PORT = 9877
UART_BAUD = 921600
LINK_TIMEOUT_S = 0.25          # 250ms link-loss failsafe (matches ESP32-STM32 250ms timeout)
RECONNECT_SILENCE_S = 1.2      # 1.2s total silence before tearing down & re-probing USB port
FRONT_TOF_STALE_S = 0.08       # 80ms without a front-ToF frame: planner brakes (normal worst gap ~38ms)
FRONT_TOF_REBOOT_S = 3.0       # Both front ToFs silent this long before auto-rebooting ESP32_ToF (it reloads them itself first)
TOF_BOOT_GRACE_S = 6.0         # No auto-reboot this soon after a connect or reboot (VL53L8CX firmware upload)
MAX_TEXT_LINE = 2048           # Longest ASCII line from ESP32-Main held while waiting for its newline


class BinaryStreamParser:
    """Zero-allocation rolling stream parser for binary UART packets."""

    def __init__(self, is_tof_port: bool = False):
        self.is_tof_port = is_tof_port
        self.buffer = bytearray()

    def feed(self, chunk: bytes):
        self.buffer.extend(chunk)

    def extract_packets(self):
        """Yields (msg_type, decoded_dict) for all valid packets in buffer."""
        while len(self.buffer) >= 3:
            # 1. Search for sync header 0xAA 0x55
            idx = self.buffer.find(MCU_SYNC)
            if idx == -1:
                # Check for complete ASCII text lines from MCU (e.g. status or command responses)
                if not self.is_tof_port and b"\n" in self.buffer:
                    nl_idx = self.buffer.rfind(b"\n")
                    text_bytes = bytes(self.buffer[:nl_idx])
                    del self.buffer[:nl_idx + 1]
                    try:
                        text_str = text_bytes.decode("utf-8", errors="ignore")
                        for line in text_str.splitlines():
                            line = line.strip()
                            if line and len(line) >= 3 and all(c.isprintable() or c in "\r\n\t" for c in line):
                                yield ("TEXT", line)
                    except Exception:
                        pass
                elif self.is_tof_port or len(self.buffer) > MAX_TEXT_LINE:
                    # Keep last byte in case header split across reads
                    self.buffer = self.buffer[-1:]
                # else: main port mid-line, keep it until the rest (and its newline) arrives
                break

            if idx > 0:
                if not self.is_tof_port:
                    prefix = bytes(self.buffer[:idx])
                    if b"\n" in prefix:
                        try:
                            text_str = prefix.decode("utf-8", errors="ignore")
                            for line in text_str.splitlines():
                                line = line.strip()
                                if line and len(line) >= 3 and all(c.isprintable() or c in "\r\n\t" for c in line):
                                    yield ("TEXT", line)
                        except Exception:
                            pass
                del self.buffer[:idx]

            if len(self.buffer) < 3:
                break

            msg_type_or_sensor_id = self.buffer[2]

            if not self.is_tof_port:
                # ESP32-Main Port
                if msg_type_or_sensor_id == MSG_ID_CHASSIS_TELEM:
                    if len(self.buffer) >= 4 and self.buffer[3] != (CHASSIS_SIZE - 5):
                        # False sync header inside payload; advance 2 bytes to rescan
                        del self.buffer[:2]
                        continue
                    if len(self.buffer) < CHASSIS_SIZE:
                        break
                    raw_pkt = bytes(self.buffer[:CHASSIS_SIZE])
                    decoded = decode_chassis_packet(raw_pkt)
                    if decoded:
                        del self.buffer[:CHASSIS_SIZE]
                        yield (MSG_ID_CHASSIS_TELEM, decoded)
                    else:
                        # Checksum mismatch on false sync; advance 2 bytes so nested header isn't lost
                        del self.buffer[:2]
                elif msg_type_or_sensor_id == MSG_ID_SLIP_DIAG:
                    if len(self.buffer) >= 4 and self.buffer[3] != (SLIP_DIAG_SIZE - 5):
                        del self.buffer[:2]
                        continue
                    if len(self.buffer) < SLIP_DIAG_SIZE:
                        break
                    decoded = decode_slip_diag_packet(bytes(self.buffer[:SLIP_DIAG_SIZE]))
                    if decoded:
                        del self.buffer[:SLIP_DIAG_SIZE]
                        yield (MSG_ID_SLIP_DIAG, decoded)
                    else:
                        del self.buffer[:2]
                elif msg_type_or_sensor_id == MSG_ID_MCU_400HZ_BATCH:
                    if len(self.buffer) < 5:
                        break
                    payload_len = self.buffer[3]
                    cnt = self.buffer[4]
                    if not (1 <= cnt <= MCU_400HZ_MAX_BATCH) or payload_len != (1 + cnt * MCU_400HZ_SAMPLE_SIZE):
                        del self.buffer[:2]
                        continue
                    pkt_size = 5 + cnt * MCU_400HZ_SAMPLE_SIZE + 1
                    if len(self.buffer) < pkt_size:
                        break
                    decoded = decode_mcu_400hz_batch(bytes(self.buffer[:pkt_size]))
                    if decoded:
                        del self.buffer[:pkt_size]
                        yield (MSG_ID_MCU_400HZ_BATCH, decoded)
                    else:
                        del self.buffer[:2]
                else:
                    del self.buffer[:2]
            else:
                # ESP32-ToF Port (supports 44B multi-target Pi frame, 52B debug frame, 20B lean frame, and 78B full array)
                if 1 <= msg_type_or_sensor_id <= 4:
                    matched_pkt = None
                    for pkt_size in (TOF_SUB44_SIZE, TOF_SUB52_SIZE, TOF_SUB_SIZE):
                        if len(self.buffer) >= pkt_size:
                            chk_calc = 0
                            for b in self.buffer[: pkt_size - 1]:
                                chk_calc ^= b
                            if chk_calc == self.buffer[pkt_size - 1]:
                                raw_pkt = bytes(self.buffer[:pkt_size])
                                decoded = decode_tof_sub_packet(raw_pkt)
                                if decoded:
                                    del self.buffer[:pkt_size]
                                    matched_pkt = decoded
                                    break

                    if matched_pkt is not None:
                        yield (MSG_ID_TOF_SUB_TELEM, matched_pkt)
                        continue

                    if len(self.buffer) >= TOF_SUB52_SIZE:
                        del self.buffer[:2]
                        continue
                    else:
                        break
                elif msg_type_or_sensor_id == MSG_ID_TOF_TELEM:
                    if len(self.buffer) < TOF_SIZE:
                        break
                    raw_pkt = bytes(self.buffer[:TOF_SIZE])
                    del self.buffer[:TOF_SIZE]
                    decoded = decode_tof_packet(raw_pkt)
                    if decoded:
                        yield (MSG_ID_TOF_TELEM, decoded)
                else:
                    del self.buffer[:2]


def open_low_latency_serial(port: str, baud: int = UART_BAUD) -> Any:
    """
    Opens a serial port with non-blocking raw I/O, clears HUPCL so closing/reopening
    never drops DTR/RTS to reset the ESP32, and enables kernel ASYNC_LOW_LATENCY.
    """
    ser = serial.Serial(port, baud, timeout=0.0, write_timeout=0.0)

    # Configure Linux termios (~HUPCL + VMIN=0/VTIME=0) and kernel low-latency flag
    if sys.platform == "linux":
        try:
            import fcntl
            import termios
            import array
            fd = ser.fileno()
            attrs = termios.tcgetattr(fd)
            # Clear HUPCL so closing the port never pulses DTR/RTS to reset the ESP32
            attrs[2] &= ~termios.HUPCL
            # Raw VMIN=0, VTIME=0 for instant non-blocking os.read()
            attrs[6][termios.VMIN] = 0
            attrs[6][termios.VTIME] = 0
            termios.tcsetattr(fd, termios.TCSANOW, attrs)
            try:
                # TIOCGSERIAL = 0x541E, TIOCSSERIAL = 0x541F, ASYNC_LOW_LATENCY = 0x2000
                buf = array.array("i", [0] * 32)
                fcntl.ioctl(fd, 0x541E, buf, True)
                buf[4] |= 0x2000
                fcntl.ioctl(fd, 0x541F, buf, False)
            except Exception:
                pass
        except Exception:
            pass
    return ser


def get_available_serial_ports() -> List[str]:
    """Returns sorted list of unique canonical (realpath) USB/ACM serial port device nodes."""
    ports: List[str] = []
    seen_real: Set[str] = set()

    def _add(path_candidate: str):
        if not path_candidate or not os.path.exists(path_candidate):
            return
        try:
            real_p = os.path.realpath(path_candidate)
        except Exception:
            real_p = path_candidate
        base = os.path.basename(real_p)
        # Skip onboard Pi SoC UARTs (/dev/ttyS0, /dev/ttyAMA0) when auto-scanning USB MCUs
        if base.startswith(("ttyS", "ttyAMA", "ttyprintk")):
            return
        if real_p not in seen_real and os.path.exists(real_p):
            seen_real.add(real_p)
            ports.append(real_p)

    if HAS_SERIAL:
        try:
            import serial.tools.list_ports
            for p in serial.tools.list_ports.comports():
                if p.device:
                    _add(p.device)
        except Exception:
            pass

    for pattern in ["/dev/ttyUSB*", "/dev/ttyACM*", "/dev/serial/by-id/*"]:
        for p in glob.glob(pattern):
            _add(p)

    return sorted(ports)


def probe_port_role(port: str, baud: int = UART_BAUD) -> Optional[str]:
    """
    Non-intrusively sniffs live binary frames on port (~10 ms typical) to identify ESP32 role
    using full XOR checksum validation before falling back to ASCII PING.
    """
    if not HAS_SERIAL or not os.path.exists(port):
        return None
    ser = None
    try:
        ser = open_low_latency_serial(port, baud)
        fd = ser.fileno()
        main_parser = BinaryStreamParser(is_tof_port=False)
        tof_parser = BinaryStreamParser(is_tof_port=True)
        accum = bytearray()

        # Phase 1: Passive binary/boot stream sniff (returns in ~10ms once streaming, up to 600ms on cold boot)
        t_deadline = time.perf_counter() + 0.600
        while time.perf_counter() < t_deadline:
            rem = max(0.001, t_deadline - time.perf_counter())
            rlist, _, _ = select.select([fd], [], [], rem)
            if rlist:
                chunk = os.read(fd, 4096)
                if chunk:
                    accum.extend(chunk)
                    main_parser.feed(chunk)
                    for msg_type, _ in main_parser.extract_packets():
                        if msg_type == MSG_ID_CHASSIS_TELEM:
                            return "main"
                    tof_parser.feed(chunk)
                    for msg_type, _ in tof_parser.extract_packets():
                        if msg_type in (MSG_ID_TOF_SUB_TELEM, MSG_ID_TOF_TELEM):
                            return "tof"
                    if (
                        b"PONG" in accum
                        or b"FOLKRACE" in accum
                        or b"STATUS REPORT" in accum
                        or b"[SPI Attempt" in accum
                        or b"STM32" in accum
                    ):
                        return "main"
                    if (
                        b"VL53L8CX" in accum
                        or b"[ToF " in accum
                        or b"Waking ToF" in accum
                        or b"RANGING" in accum
                    ):
                        return "tof"

        # Phase 2: Active ASCII ping fallback if stream was silent
        os.write(fd, b"PING\n")
        t_deadline = time.perf_counter() + 0.150
        while time.perf_counter() < t_deadline:
            rem = max(0.001, t_deadline - time.perf_counter())
            rlist, _, _ = select.select([fd], [], [], rem)
            if rlist:
                chunk = os.read(fd, 4096)
                if chunk:
                    accum.extend(chunk)
                    main_parser.feed(chunk)
                    for msg_type, _ in main_parser.extract_packets():
                        if msg_type == MSG_ID_CHASSIS_TELEM:
                            return "main"
                    tof_parser.feed(chunk)
                    for msg_type, _ in tof_parser.extract_packets():
                        if msg_type in (MSG_ID_TOF_SUB_TELEM, MSG_ID_TOF_TELEM):
                            return "tof"
                    if b"PONG" in accum or b"FOLKRACE" in accum or b"STATUS" in accum or b"STM32" in accum:
                        return "main"
                    if b"VL53L8CX" in accum or b"[ToF " in accum or b"Waking ToF" in accum or b"RANGING" in accum:
                        return "tof"
    except Exception:
        pass
    finally:
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass
    return None


def resolve_serial_ports(
    main_port: Optional[str] = "auto",
    tof_port: Optional[str] = "auto",
    baud: int = UART_BAUD
) -> Tuple[Optional[str], Optional[str]]:
    """Auto-detects and binds USB / UART serial ports to ESP32 Main and ESP32 ToF."""
    candidates = get_available_serial_ports()

    resolved_main = main_port if main_port and main_port != "auto" and os.path.exists(main_port) else None
    resolved_tof = tof_port if tof_port and tof_port != "auto" and os.path.exists(tof_port) else None

    # Filter out already explicitly claimed ports
    available = [c for c in candidates if c not in (resolved_main, resolved_tof) and os.path.exists(c)]

    # If both need detection, probe each available USB port
    if (resolved_main is None or resolved_tof is None) and available:
        probed_roles = {}
        for p in available:
            role = probe_port_role(p, baud)
            if role:
                probed_roles[p] = role

        # Assign based on probe findings
        for p, role in probed_roles.items():
            if role == "main" and resolved_main is None:
                resolved_main = p
            elif role == "tof" and resolved_tof is None:
                resolved_tof = p

        # Fallback for remaining unprobed or unassigned ports
        remaining = [p for p in available if p not in (resolved_main, resolved_tof)]
        if resolved_main is None and remaining:
            resolved_main = remaining.pop(0)
        if resolved_tof is None and remaining:
            resolved_tof = remaining.pop(0)

    return resolved_main, resolved_tof


def _decode_wheel_map(wmap: Optional[int], rear: bool) -> Dict[str, Any]:
    """ESP32 wheel map byte (see stm32_link.h): bit0/bit1 = front/rear L/R swap,
    bits 4..7 = channel (front M1, front M2, rear M1, rear M2) reversed."""
    if wmap is None:
        return {"wheel_map_known": False, "lr_swapped": False, "left_motor": 1, "right_motor": 2,
                "m1_reversed": False, "m2_reversed": False}
    wmap = int(wmap)
    swapped = bool(wmap & (0x02 if rear else 0x01))
    ch0 = 2 if rear else 0
    return {
        "wheel_map_known": True,
        "lr_swapped": swapped,
        "left_motor": 2 if swapped else 1,
        "right_motor": 1 if swapped else 2,
        "m1_reversed": bool(wmap & (1 << (4 + ch0))),
        "m2_reversed": bool(wmap & (1 << (5 + ch0))),
    }


def _decode_stm32_axle_telem(online: bool, st: int, raw_pr: int,
                             wmap: Optional[int] = None, rear: bool = False) -> Dict[str, Any]:
    res_names = ("IDLE", "OK", "FAILED", "ABORTED")
    m1_en = bool(online and (st & (1 << 0)))
    m2_en = bool(online and (st & (1 << 1)))
    calib_active = bool(online and (st & (1 << 2)))
    stall_warn = bool(online and (st & (1 << 3)))
    m1_fault = bool(online and (st & (1 << 4)))
    enc1_ok = bool(online and (st & (1 << 5)))
    enc2_ok = bool(online and (st & (1 << 6)))
    m2_fault = bool(online and (st & (1 << 7)))

    active_motor = 0
    progress_pct = 0
    m1_res = "IDLE"
    m2_res = "IDLE"
    encoders_swapped = False
    flash_saved = False
    pair_conflict = False
    has_structured_idle = False

    if online:
        if calib_active:
            active_motor = 2 if (raw_pr & 0x80) else 1
            progress_pct = min(100, raw_pr & 0x7F)
        elif raw_pr & 0x80:
            has_structured_idle = True
            m1_res = res_names[raw_pr & 0x03]
            m2_res = res_names[(raw_pr >> 2) & 0x03]
            encoders_swapped = bool(raw_pr & 0x10)
            flash_saved = bool(raw_pr & 0x20)
            pair_conflict = bool(raw_pr & 0x40)

    return {
        "online": bool(online),
        "status_raw": int(st),
        "m1_enabled": m1_en,
        "m2_enabled": m2_en,
        "calib_active": calib_active,
        "active_motor": active_motor,
        "calib_progress": progress_pct,
        "stall_warning": stall_warn,
        "m1_fault": m1_fault,
        "m2_fault": m2_fault,
        "enc1_ok": enc1_ok,
        "enc2_ok": enc2_ok,
        "m1_calib_res": m1_res,
        "m2_calib_res": m2_res,
        "encoders_swapped": encoders_swapped,
        "m1_spi": 2 if encoders_swapped else 1,
        "m2_spi": 1 if encoders_swapped else 2,
        "flash_saved": flash_saved,
        "pair_conflict": pair_conflict,
        "has_structured_idle": has_structured_idle,
        **_decode_wheel_map(wmap, rear),
    }


class MCU_UART_Bridge:
    def __init__(
        self,
        main_port: Optional[str] = "auto",
        tof_port: Optional[str] = "auto",
        baud: int = UART_BAUD,
        udp_host: str = UDP_DISPATCH_HOST,
        udp_port: int = UDP_DISPATCH_PORT,
    ):
        self.main_port_arg = main_port
        self.tof_port_arg = tof_port
        self.baud = baud
        self.udp_host = udp_host
        self.udp_target = (udp_host, udp_port)
        self.running = False

        self.assigned_ports: Dict[str, Optional[str]] = {"ESP32_Main": None, "ESP32_ToF": None}
        self.last_known_ports: Dict[str, Optional[str]] = {"main": None, "tof": None}
        self.link_active: Dict[str, bool] = {"ESP32_Main": False, "ESP32_ToF": False}
        self.last_rx_timestamp: Dict[str, float] = {"ESP32_Main": 0.0, "ESP32_ToF": 0.0}
        self.force_reconnect_flag = False
        self.reconnect_gen = 0  # bumped per reset request so BOTH links always see it
        self.tof_reconnect_gen = 0  # bumped to reboot ONLY ESP32_ToF without resetting ESP32_Main
        self._last_front_tof_rx = 0.0  # Last frame from either front ToF; survives link loss
        self._tof_boot_ref_ts = 0.0    # Last ESP32_ToF connect or reboot
        self.discovery_lock = threading.Lock()

        self.udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.udp_sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 524288)
        except Exception:
            pass
        self.udp_sock.setblocking(False)

        self.serial_lock = threading.Lock()
        self.main_serial: Optional[Any] = None
        self.tof_serial: Optional[Any] = None
        self.latest_mcu_msg: str = ""
        self.mcu_log: list = []
        self.mcu_log_seq = 0  # entries ever appended; lets the planner pick out the new ones

        # State aggregation & Option 1 Latency Compensator
        self.compensator = ToFLatencyCompensator()
        self.lock = threading.Lock()
        self.latest_chassis: Dict[str, Any] = {}
        self.latest_slip_diag: Dict[str, Any] = {}  # raw slip_ratio inputs; paired with latest_chassis by seq
        self.pending_mcu_400hz: deque = deque(maxlen=128)  # 320 ms buffer of raw 14-int 400 Hz samples
        self.latest_esp_servo_center_us: Optional[float] = None
        self.latest_esp_servo_trim_us: Optional[float] = None
        self.latest_esp_servo_cal: Optional[Dict[str, Any]] = None
        self.latest_stm32_telem: Optional[Dict[str, Any]] = None
        self._prev_stm32_calib_active: Dict[str, bool] = {"front": False, "rear": False}
        self.latest_tof_ranges = [0.0] * 16
        self.latest_tof_ranges_raw = [0.0] * 16
        self.latest_tof_target0_mm = [0] * 16
        self.latest_tof_target1_mm = [0] * 16
        self.latest_tof_target0_status = [255] * 16
        self.latest_tof_target1_status = [255] * 16
        self.last_tof_sensor_rx: Dict[int, float] = {sid: 0.0 for sid in SENSOR_CHANNEL_SLOTS}
        self._last_debug_dispatch = 0.0
        self._last_planner_dispatch = 0.0

    def _is_link_fresh(self, label: str, now: Optional[float] = None) -> bool:
        """True only when valid packets have arrived within LINK_TIMEOUT_S (mirrors STM32Channel::isConnected)."""
        if not self.link_active.get(label, False):
            return False
        t_rx = self.last_rx_timestamp.get(label, 0.0)
        if t_rx <= 0.0:
            return False
        t_now = time.monotonic() if now is None else now
        return (t_now - t_rx) <= LINK_TIMEOUT_S

    def _are_front_tofs_fresh(self, now: Optional[float] = None, max_age_s: float = LINK_TIMEOUT_S) -> bool:
        """True while AT LEAST ONE critical front ToF sensor (2 or 4) has reported within max_age_s.

        One front sensor is enough to keep driving, slowly (the brain caps the speed). Only when both
        are gone does the car stop.
        """
        return self._front_tofs_online(now, max_age_s) > 0

    def _front_tofs_online(self, now: Optional[float] = None, max_age_s: float = LINK_TIMEOUT_S) -> int:
        """Number of critical front ToF sensors (2 & 4) that have reported within max_age_s."""
        t_now = time.monotonic() if now is None else now
        online = 0
        for sid in CRITICAL_TOF_SENSORS:
            t_rx = self.last_tof_sensor_rx.get(sid, 0.0)
            if t_rx > 0.0 and (t_now - t_rx) <= max_age_s:
                online += 1
        return online

    @staticmethod
    def _tof_sensor_timeout_s(sid: int) -> float:
        """A front sensor's slots are zeroed as soon as its frames are late, side sensors get the link timeout."""
        return FRONT_TOF_STALE_S if sid in CRITICAL_TOF_SENSORS else LINK_TIMEOUT_S

    def _tof_reboot_due(self, now: float) -> bool:
        """True only when BOTH front ToFs have been silent for a long time, with boot time allowed for."""
        return (now - self._last_front_tof_rx) > FRONT_TOF_REBOOT_S and (now - self._tof_boot_ref_ts) > TOF_BOOT_GRACE_S

    def _append_log(self, text: str) -> None:
        """Adds one line to the MCU log. The caller holds self.lock."""
        self.mcu_log.append(text)
        if len(self.mcu_log) > 50:
            self.mcu_log = self.mcu_log[-50:]
        self.mcu_log_seq += 1

    def _bridge_event(self, text: str) -> None:
        """Puts a link event into the MCU log, so it reaches the flight recording."""
        with self.lock:
            self._append_log(f"Bridge: {text}")

    def trigger_tof_reboot(self, reason: str = "Front ToF failure") -> None:
        """Pulses EN on ESP32_ToF only, without disrupting ESP32_Main."""
        self._tof_boot_ref_ts = time.monotonic()
        print(f"[MCU Bridge] Auto-rebooting ESP32_ToF ({reason})...")
        self._bridge_event(f"rebooting ESP32_ToF ({reason})")
        self.tof_reconnect_gen += 1

    def _clear_link_state(self, label: str):
        """Resets cached telemetry for a disconnected/timed-out MCU link (zero fake/stale data)."""
        with self.lock:
            if label == "ESP32_ToF":
                self.latest_tof_ranges = [0.0] * 16
                self.latest_tof_ranges_raw = [0.0] * 16
                self.latest_tof_target0_mm = [0] * 16
                self.latest_tof_target1_mm = [0] * 16
                self.latest_tof_target0_status = [255] * 16
                self.latest_tof_target1_status = [255] * 16
                for sid in self.last_tof_sensor_rx:
                    self.last_tof_sensor_rx[sid] = 0.0
            else:
                self.latest_chassis = {}
                self.latest_esp_servo_center_us = None
                self.latest_esp_servo_trim_us = None
                self.latest_esp_servo_cal = None
                self.latest_stm32_telem = None
                self._prev_stm32_calib_active = {"front": False, "rear": False}

    @property
    def main_port(self) -> Optional[str]:
        return self.assigned_ports.get("ESP32_Main")

    @property
    def tof_port(self) -> Optional[str]:
        return self.assigned_ports.get("ESP32_ToF")

    def trigger_reconnect(self):
        """Forces immediate re-probe and reconnect across all MCU serial links."""
        print("[MCU Bridge] Manual reconnect command received. Re-detecting all MCU links...")
        self.reconnect_gen += 1
        self.force_reconnect_flag = True
        def _clear():
            time.sleep(1.0)
            self.force_reconnect_flag = False
        threading.Thread(target=_clear, daemon=True).start()

    def find_matching_port(self, target_role: str, excluded_ports: Set[Optional[str]]) -> Optional[str]:
        """
        Dynamically searches available serial ports for a matching MCU role ('main' or 'tof').
        Excludes canonical realpath ports actively assigned to other workers.
        """
        excluded_real = set()
        for ep in excluded_ports:
            if ep:
                try:
                    excluded_real.add(os.path.realpath(ep))
                except Exception:
                    excluded_real.add(ep)

        candidates = get_available_serial_ports()
        available = [p for p in candidates if p and p not in excluded_real and os.path.exists(p)]
        if not available:
            return None

        # Prioritize last known good port for this role to minimize reconnection time
        preferred = self.last_known_ports.get(target_role)
        if preferred and preferred in available:
            available.remove(preferred)
            available.insert(0, preferred)

        # 1. Probe roles
        for p in available:
            role = probe_port_role(p, self.baud)
            if role:
                self.last_known_ports[role] = p
            if role == target_role:
                return p

        # 2. Check explicit configured arg if it exists and wasn't claimed
        configured = self.tof_port_arg if target_role == "tof" else self.main_port_arg
        if configured and configured != "auto":
            try:
                conf_real = os.path.realpath(configured)
            except Exception:
                conf_real = configured
            if conf_real in available:
                return conf_real

        return None

    def start(self):
        if not HAS_SERIAL:
            print("[MCU Bridge ERROR] pyserial is not installed on this system!")
            return

        self.running = True

        # Start Command Ingestion Worker (listens for uplink packets to forward to ESP32 Main)
        t_cmd = threading.Thread(target=self._command_listener_worker, name="MCUCommandWorker", daemon=True)
        t_cmd.start()

        # Start resilient supervisor workers for both ESP32 Main and ESP32 ToF Hub
        t_main = threading.Thread(target=self._mcu_worker, args=("ESP32_Main",), name="Worker_ESP32_Main", daemon=True)
        t_main.start()

        t_tof = threading.Thread(target=self._mcu_worker, args=("ESP32_ToF",), name="Worker_ESP32_ToF", daemon=True)
        t_tof.start()

    def stop(self):
        self.send_to_main_mcu(b"ESTOP\n")
        self.running = False

    def _command_listener_worker(self):
        """Listens on UDP 127.0.0.1:9877 for motion/motor commands from GUI or planner and writes to ESP32."""
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 262144)
        except Exception:
            pass
        try:
            sock.bind((self.udp_host, UDP_CMD_PORT))
            print(f"[MCU Bridge] Uplink Command Listener active on {self.udp_host}:{UDP_CMD_PORT}")
        except Exception as e:
            print(f"[MCU Bridge ERROR] Cannot bind UDP command port {UDP_CMD_PORT}: {e}")
            return

        sock.setblocking(False)
        while self.running:
            try:
                rlist, _, _ = select.select([sock], [], [], 0.05)
                if not rlist:
                    continue

                latest_motion_cmd: Optional[bytes] = None
                # Drain socket so bursts of 60Hz binary motion commands coalesce to the freshest frame
                while True:
                    try:
                        data, _ = sock.recvfrom(2048)
                    except (BlockingIOError, socket.error):
                        break
                    if not data:
                        continue

                    # Fast-path for 13-byte binary MotionCommandPacket (0x55 0xAA)
                    if len(data) == CMD_SIZE and data[:2] == PI_SYNC:
                        latest_motion_cmd = data
                        continue

                    d_strip = data.strip()
                    if d_strip in (b"RECONNECT", b"RESET_PORTS", b"RESTART_BRIDGE"):
                        self.trigger_reconnect()
                        continue
                    try:
                        if d_strip.startswith(b"{"):
                            cmd_obj = json.loads(data.decode("utf-8", errors="ignore"))
                            if isinstance(cmd_obj, dict) and cmd_obj.get("action") in ("reconnect", "reset_ports"):
                                self.trigger_reconnect()
                                continue
                    except Exception:
                        pass

                    # Immediate dispatch for explicit ASCII/control commands
                    self.send_to_main_mcu(data)

                if latest_motion_cmd is not None:
                    # Safety interlock: never drive without a fresh ToF link AND at least one critical front ToF
                    if not self._is_link_fresh("ESP32_ToF") or not self._are_front_tofs_fresh():
                        latest_motion_cmd = encode_motion_command(0.0, 0.0, 0, 0)
                    self.send_to_main_mcu(latest_motion_cmd)
            except Exception:
                pass
        try:
            sock.close()
        except Exception:
            pass

    def send_to_tof_mcu(self, data: bytes):
        """Thread-safe transmission to ESP32 ToF Hub over USB Serial."""
        with self.serial_lock:
            if self.tof_serial and getattr(self.tof_serial, "is_open", False):
                try:
                    os.write(self.tof_serial.fileno(), data)
                except Exception as e:
                    print(f"[MCU Bridge ERROR] Failed writing to ESP32 ToF: {e}")

    def send_to_main_mcu(self, data: bytes):
        """Thread-safe zero-blocking transmission to ESP32 Main over USB Serial."""
        is_binary_motion = (len(data) == CMD_SIZE and data[:2] == PI_SYNC)
        with self.serial_lock:
            if self.main_serial and getattr(self.main_serial, "is_open", False):
                try:
                    os.write(self.main_serial.fileno(), data)
                    if not is_binary_motion:
                        preview = data.decode("utf-8", errors="replace").strip()
                        print(f"[MCU Bridge -> ESP32] Sent: {preview}")
                except Exception as e:
                    if not is_binary_motion:
                        print(f"[MCU Bridge ERROR] Failed writing to ESP32: {e}")
            elif not is_binary_motion:
                print(f"[MCU Bridge WARN] Cannot dispatch command (ESP32 serial offline)")

    def _mcu_worker(self, label: str):
        """
        Self-healing low-latency worker for an MCU connection.
        Uses event-driven select() + os.read() for <0.2ms packet ingestion latency
        (zero 256-byte buffering lag), detects disconnects, and reconnects in 250ms.
        """
        is_tof = (label == "ESP32_ToF")
        role_target = "tof" if is_tof else "main"
        silence_reconnect = False  # reopening a silent port is not a fresh boot
        configured_port = self.tof_port_arg if is_tof else self.main_port_arg

        while self.running:
            # 1. Port Acquisition Phase
            port = None
            if configured_port and configured_port != "auto" and os.path.exists(configured_port):
                try:
                    conf_real = os.path.realpath(configured_port)
                except Exception:
                    conf_real = configured_port
                with self.discovery_lock:
                    other_label = "ESP32_ToF" if label == "ESP32_Main" else "ESP32_Main"
                    if conf_real != self.assigned_ports.get(other_label):
                        port = conf_real
            else:
                with self.discovery_lock:
                    other_label = "ESP32_ToF" if label == "ESP32_Main" else "ESP32_Main"
                    excluded = {self.assigned_ports.get(other_label)}
                    port = self.find_matching_port(role_target, excluded)

            if not port:
                self.link_active[label] = False
                self.assigned_ports[label] = None
                time.sleep(0.5)
                continue

            self.assigned_ports[label] = port
            self.last_known_ports[role_target] = port
            print(f"[MCU Bridge] Connecting to {label} on {port} @ {self.baud} baud...")

            # 2. Connection and Low-Latency Event-Driven Streaming Phase
            parser = BinaryStreamParser(is_tof_port=is_tof)
            ser = None
            try:
                ser = open_low_latency_serial(port, self.baud)
                fd = ser.fileno()

                with self.serial_lock:
                    if is_tof:
                        self.tof_serial = ser
                    else:
                        self.main_serial = ser

                # Initialize MCU parameters without resetting or blocking
                try:
                    if is_tof:
                        os.write(fd, b"T\n")  # Pi multi-target mode: 44B (no SPAD)
                    else:
                        os.write(fd, b"STATUS\n")
                        os.write(fd, b"TRIM_GET\n")
                        os.write(fd, b"SERVO_CAL_GET\n")
                except Exception:
                    pass

                print(f"[MCU Bridge] Connected to {label} ({port}). Waiting for valid telemetry...")
                # Do NOT mark link_active=True until a checksum-validated packet arrives
                self.link_active[label] = False
                last_pkt_time = time.monotonic()
                if is_tof and not silence_reconnect:
                    self._tof_boot_ref_ts = last_pkt_time
                silence_reconnect = False
                my_gen = self.reconnect_gen
                my_tof_gen = self.tof_reconnect_gen

                while self.running:
                    if self.reconnect_gen != my_gen or (is_tof and self.tof_reconnect_gen != my_tof_gen):
                        print(f"[MCU Bridge] Reset requested for {label}. Sending reboot & pulsing EN...")
                        if is_tof:
                            try:
                                os.write(fd, b"R\n")  # Software ESP.restart() for native USB CDC (ttyACM*)
                            except Exception:
                                pass
                        try:
                            ser.dtr = False
                            ser.rts = True
                            time.sleep(0.1)
                            ser.rts = False
                        except Exception:
                            pass
                        break

                    # Event-driven wait: wakes immediately (<0.1ms) when USB URB arrives
                    rlist, _, _ = select.select([fd], [], [], 0.020)
                    now = time.monotonic()
                    if rlist:
                        data = os.read(fd, 4096)
                        if not data:
                            # EOF on tty device node (USB unplugged)
                            raise OSError("Serial device returned EOF (USB disconnected)")

                        parser.feed(data)
                        had_valid_packet = False
                        needs_dispatch = False
                        for msg_type, decoded in parser.extract_packets():
                            if self._ingest_packet(msg_type, decoded):
                                needs_dispatch = True
                            had_valid_packet = True

                        if had_valid_packet:
                            last_pkt_time = now
                            self.last_rx_timestamp[label] = now
                            if not self.link_active.get(label, False):
                                self._bridge_event(f"{label} link up")
                            self.link_active[label] = True

                        if needs_dispatch:
                            self._dispatch_telemetry(now, force_planner=is_tof)

                    # Fast link-loss safeguard (250 ms): mark offline and clear stale state immediately
                    if self.link_active.get(label, False) and (now - self.last_rx_timestamp.get(label, 0.0) > LINK_TIMEOUT_S):
                        print(f"[MCU Bridge] Failsafe: {label} telemetry timed out (>{int(LINK_TIMEOUT_S*1000)}ms). Marking OFFLINE.")
                        self._bridge_event(f"{label} link lost (telemetry timed out)")
                        self.link_active[label] = False
                        self._clear_link_state(label)
                        self._dispatch_telemetry(now, force_planner=True)

                    # One dead front sensor is not worth a hub restart: the car keeps driving slowly on the
                    # other one while ESP32_ToF reloads it in the background.
                    if is_tof and self._tof_reboot_due(now):
                        self.trigger_tof_reboot(reason="both front ToF sensors silent")
                        continue  # the reset itself happens at the top of this loop

                    # Watchdog: Silence detection (1.2 seconds with no valid telemetry packets)
                    if now - last_pkt_time > RECONNECT_SILENCE_S:
                        print(f"[MCU Bridge] Watchdog: No telemetry from {label} on {port} for {RECONNECT_SILENCE_S:.1f}s. Reconnecting...")
                        silence_reconnect = True
                        break

            except (serial.SerialException, OSError) as e:
                print(f"[MCU Bridge] Connection lost on {label} ({port}): {e}")
            except Exception as e:
                print(f"[MCU Bridge] Error in {label} worker ({port}): {e}")
            finally:
                with self.serial_lock:
                    if is_tof:
                        self.tof_serial = None
                    else:
                        self.main_serial = None
                if ser is not None:
                    try:
                        ser.close()
                    except Exception:
                        pass
                if self.link_active.get(label, False):
                    self._bridge_event(f"{label} link lost (serial port closed)")
                self.link_active[label] = False
                self.last_rx_timestamp[label] = 0.0
                self.assigned_ports[label] = None
                self._clear_link_state(label)
                self._dispatch_telemetry(time.monotonic(), force_planner=True)
                print(f"[MCU Bridge] {label} disconnected. Re-probing in 0.25s...")
                time.sleep(0.25)

    def _ingest_packet(self, msg_type: Any, pkt: Any) -> bool:
        """Updates internal state for a single decoded packet. Returns True if telemetry should be dispatched."""
        with self.lock:
            if msg_type == "TEXT":
                text = str(pkt)
                if text.startswith("{") and '"stm32_telem":1' in text:
                    try:
                        obj = json.loads(text)
                        if isinstance(obj, dict) and obj.get("stm32_telem") == 1:
                            wmap = obj.get("wmap")
                            front = _decode_stm32_axle_telem(
                                bool(obj.get("f_on", 0)),
                                int(obj.get("f_st", 0)),
                                int(obj.get("f_pr", 0)),
                                wmap,
                                rear=False,
                            )
                            rear = _decode_stm32_axle_telem(
                                bool(obj.get("r_on", 0)),
                                int(obj.get("r_st", 0)),
                                int(obj.get("r_pr", 0)),
                                wmap,
                                rear=True,
                            )
                            self.latest_stm32_telem = {"front": front, "rear": rear}
                            for key, label, w1, w2, axle in (
                                ("front", "STM32 Front", "FL", "FR", front),
                                ("rear", "STM32 Rear", "RL", "RR", rear),
                            ):
                                was_act = self._prev_stm32_calib_active.get(key, False)
                                is_act = axle["calib_active"]
                                self._prev_stm32_calib_active[key] = is_act
                                if was_act and not is_act and axle["online"]:
                                    pair_str = (
                                        "SWAPPED (M1->SPI2, M2->SPI1)"
                                        if axle["encoders_swapped"]
                                        else "NORMAL (M1->SPI1, M2->SPI2)"
                                    )
                                    flash_str = "SAVED" if axle["flash_saved"] else "NOT SAVED"
                                    conflict_str = " | PAIR CONFLICT!" if axle["pair_conflict"] else ""
                                    summary = (
                                        f">>> [{label}] Calibration complete: "
                                        f"{w1}={axle['m1_calib_res']}, {w2}={axle['m2_calib_res']} | "
                                        f"Pairing: {pair_str} | Flash: {flash_str}{conflict_str}"
                                    )
                                    self.latest_mcu_msg = summary
                                    self._append_log(summary)
                                    print(f"[MCU Main Text] {summary}")
                            return True
                    except Exception:
                        pass
                self.latest_mcu_msg = text
                self._append_log(text)
                if text.startswith("{") and "servo_center_us" in text:
                    try:
                        trim_obj = json.loads(text)
                        if isinstance(trim_obj, dict) and "servo_center_us" in trim_obj:
                            self.latest_esp_servo_center_us = float(trim_obj["servo_center_us"])
                            if "servo_trim_us" in trim_obj:
                                self.latest_esp_servo_trim_us = float(trim_obj["servo_trim_us"])
                            if trim_obj.get("servo_cal") == 1 or ("servo_min_us" in trim_obj and "servo_max_us" in trim_obj):
                                self.latest_esp_servo_cal = trim_obj
                    except Exception:
                        pass
                print(f"[MCU Main Text] {text}")
                return True

            if msg_type == MSG_ID_CHASSIS_TELEM:
                pkt["chassis_rx_mono"] = time.monotonic()  # the planner logs the data's age
                self.latest_chassis = pkt
                return True
            elif msg_type == MSG_ID_SLIP_DIAG:
                self.latest_slip_diag = pkt
                return False  # diagnostics only: never triggers a dispatch
            elif msg_type == MSG_ID_MCU_400HZ_BATCH:
                samples = pkt.get("samples")
                if samples:
                    self.pending_mcu_400hz.extend(samples)
                return False  # batched 400 Hz ticks: flushed on next planner dispatch
            elif msg_type == MSG_ID_TOF_SUB_TELEM:
                now_rx = time.monotonic()
                sensor_id = pkt.get("sensor_id", 0)
                dists = pkt.get("distances_m", [])
                slots = SENSOR_CHANNEL_SLOTS.get(sensor_id, [])
                if sensor_id in self.last_tof_sensor_rx:
                    self.last_tof_sensor_rx[sensor_id] = now_rx
                if sensor_id in CRITICAL_TOF_SENSORS:
                    self._last_front_tof_rx = now_rx
                t0_mm = pkt.get("target0_mm")
                t1_mm = pkt.get("target1_mm")
                t0_st = pkt.get("target0_status")
                t1_st = pkt.get("target1_status")
                for i, slot in enumerate(slots):
                    if i < len(dists):
                        self.latest_tof_ranges_raw[slot] = dists[i]
                    if t0_mm is not None and i < len(t0_mm):
                        self.latest_tof_target0_mm[slot] = t0_mm[i]
                    if t1_mm is not None and i < len(t1_mm):
                        self.latest_tof_target1_mm[slot] = t1_mm[i]
                    if t0_st is not None and i < len(t0_st):
                        self.latest_tof_target0_status[slot] = t0_st[i]
                    if t1_st is not None and i < len(t1_st):
                        self.latest_tof_target1_status[slot] = t1_st[i]

                # Zero out any individual ToF sensor whose packets have gone stale
                for sid, s_slots in SENSOR_CHANNEL_SLOTS.items():
                    t_sid = self.last_tof_sensor_rx.get(sid, 0.0)
                    if t_sid <= 0.0 or (now_rx - t_sid) > self._tof_sensor_timeout_s(sid):
                        for s_idx in s_slots:
                            self.latest_tof_ranges_raw[s_idx] = 0.0
                            self.latest_tof_target0_mm[s_idx] = 0
                            self.latest_tof_target1_mm[s_idx] = 0
                            self.latest_tof_target0_status[s_idx] = 255
                            self.latest_tof_target1_status[s_idx] = 255

                return True
            elif msg_type == MSG_ID_TOF_TELEM:
                now_rx = time.monotonic()
                dists = pkt.get("distances_m", [])
                if len(dists) == 16:
                    for sid in self.last_tof_sensor_rx:
                        self.last_tof_sensor_rx[sid] = now_rx
                    self._last_front_tof_rx = now_rx
                    self.latest_tof_ranges_raw = list(dists)
                return True
        return False

    def _dispatch_telemetry(self, now: float, force_planner: bool = False):
        """Composes and dispatches telemetry to Core 1 Planner and Core 2 Debug Server (rate-limited for non-ToF bursts)."""
        send_debug = (now - self._last_debug_dispatch >= 0.05)
        main_fresh = self._is_link_fresh("ESP32_Main", now)
        tof_fresh = self._is_link_fresh("ESP32_ToF", now)
        planner_min_dt = 0.012 if tof_fresh else 0.05
        send_planner = force_planner or (now - self._last_planner_dispatch >= planner_min_dt)
        if not send_planner and not send_debug:
            return
        if send_planner:
            self._last_planner_dispatch = now
        front_tofs_ok = tof_fresh and self._are_front_tofs_fresh(now)
        with self.lock:
            telemetry = dict(self.latest_chassis) if main_fresh else {}
            # Attach raw slip terms from this chassis packet's diag frame. The diag frame trails the
            # chassis frame by well under a millisecond, so allow it to lag by up to 2 packets (20 ms at
            # 100 Hz). Absent on older ESP32 firmware, so downstream treats missing keys as "not available".
            if telemetry and "seq" in self.latest_slip_diag and "seq" in telemetry and (
                ((int(telemetry["seq"]) - int(self.latest_slip_diag["seq"])) & 0xFFFFFFFF) <= 2
            ):
                for _k in ("slip_diff_err", "slip_axle_disc", "slip_accel_mismatch"):
                    telemetry[_k] = self.latest_slip_diag[_k]
            telemetry["timestamp"] = time.time()
            if tof_fresh:
                # Zero any individual sensor slots that have gone stale
                for sid, s_slots in SENSOR_CHANNEL_SLOTS.items():
                    t_sid = self.last_tof_sensor_rx.get(sid, 0.0)
                    if t_sid <= 0.0 or (now - t_sid) > self._tof_sensor_timeout_s(sid):
                        for s_idx in s_slots:
                            self.latest_tof_ranges_raw[s_idx] = 0.0
                            self.latest_tof_ranges[s_idx] = 0.0
                            self.latest_tof_target0_mm[s_idx] = 0
                            self.latest_tof_target1_mm[s_idx] = 0
                            self.latest_tof_target0_status[s_idx] = 255
                            self.latest_tof_target1_status[s_idx] = 255
                tof_raw = list(self.latest_tof_ranges_raw)
                t0_mm_list = list(self.latest_tof_target0_mm)
                t1_mm_list = list(self.latest_tof_target1_mm)
                t0_st_list = list(self.latest_tof_target0_status)
                t1_st_list = list(self.latest_tof_target1_status)
            else:
                tof_raw = [0.0] * 16
                t0_mm_list = [0] * 16
                t1_mm_list = [0] * 16
                t0_st_list = [255] * 16
                t1_st_list = [255] * 16
            tof_live = [v for v in tof_raw if v > 0.0]  # offline sensors read 0.0 and must not count as "touching"
            f_tof_raw_val = round(float(min(tof_live)), 3) if tof_fresh and tof_live else 0.0
            telemetry["tof_ranges"] = tof_raw
            telemetry["tof_ranges_raw"] = tof_raw
            telemetry["tof_target0_mm"] = t0_mm_list
            telemetry["tof_target1_mm"] = t1_mm_list
            telemetry["tof_target0_status"] = t0_st_list
            telemetry["tof_target1_status"] = t1_st_list
            telemetry["f_tof"] = f_tof_raw_val
            telemetry["f_tof_raw"] = f_tof_raw_val
            telemetry["mcu_msg"] = self.latest_mcu_msg
            telemetry["mcu_log"] = list(self.mcu_log[-10:])
            telemetry["mcu_log_seq"] = self.mcu_log_seq
            telemetry["mcu_main_connected"] = main_fresh
            telemetry["mcu_tof_connected"] = tof_fresh
            telemetry["tof_front_ok"] = front_tofs_ok
            # Early warning ahead of tof_front_ok: the planner brakes on this one
            telemetry["tof_front_stale"] = not (tof_fresh and self._are_front_tofs_fresh(now, FRONT_TOF_STALE_S))
            telemetry["tof_sensor_rx_mono"] = {str(sid): t for sid, t in self.last_tof_sensor_rx.items()}
            telemetry["tof_sensor_online"] = {
                str(sid): (
                    tof_fresh
                    and self.last_tof_sensor_rx.get(sid, 0.0) > 0.0
                    and (now - self.last_tof_sensor_rx.get(sid, 0.0)) <= self._tof_sensor_timeout_s(sid)
                )
                for sid in SENSOR_CHANNEL_SLOTS
            }
            telemetry["mcu_main_port"] = self.assigned_ports.get("ESP32_Main") or "Offline"
            telemetry["mcu_tof_port"] = self.assigned_ports.get("ESP32_ToF") or "Offline"
            if main_fresh and self.latest_esp_servo_center_us is not None:
                telemetry["esp_servo_center_us"] = self.latest_esp_servo_center_us
                if self.latest_esp_servo_trim_us is not None:
                    telemetry["esp_servo_trim_us"] = self.latest_esp_servo_trim_us
            if main_fresh and self.latest_esp_servo_cal is not None:
                telemetry["esp_servo_cal"] = dict(self.latest_esp_servo_cal)
                telemetry["esp_servo_cal_supported"] = True
            if main_fresh and self.latest_stm32_telem is not None:
                telemetry["stm32_telem"] = {
                    "front": dict(self.latest_stm32_telem["front"]),
                    "rear": dict(self.latest_stm32_telem["rear"]),
                }

            debug_telemetry = None
            if send_debug:
                self._last_debug_dispatch = now
                v_curr = float(telemetry.get("v_est", 0.0))
                w_curr = float(telemetry.get("gyro_z", 0.0))
                if tof_fresh:
                    tof_comp = self.compensator.compensate_list(
                        tof_raw, v_est=v_curr, gyro_z=w_curr, dt=0.01667
                    )
                    self.latest_tof_ranges = tof_comp
                else:
                    tof_comp = [0.0] * 16
                debug_telemetry = dict(telemetry)
                debug_telemetry["tof_ranges"] = tof_comp
                debug_telemetry["f_tof"] = round(float(min(tof_comp)), 3) if tof_fresh and tof_comp else 0.0
                debug_telemetry["tof"] = {
                    SENSOR_NAMES[i]: round(tof_comp[i], 3)
                    for i in range(min(len(SENSOR_NAMES), len(tof_comp)))
                }
                debug_telemetry["tof_raw"] = {
                    SENSOR_NAMES[i]: round(tof_raw[i], 3)
                    for i in range(min(len(SENSOR_NAMES), len(tof_raw)))
                }
                debug_telemetry["tof_target0_mm"] = t0_mm_list
                debug_telemetry["tof_target1_mm"] = t1_mm_list
                debug_telemetry["tof_target0_status"] = t0_st_list
                debug_telemetry["tof_target1_status"] = t1_st_list
                debug_telemetry["tof_anchor_proj"] = list(self.compensator.compute_projected_anchor(v_curr, w_curr, 0.01667))

            # Drain accumulated 400 Hz MCU samples ONLY onto planner telemetry (never bloat live WS HUD)
            if send_planner and self.pending_mcu_400hz:
                telemetry["mcu_400hz"] = list(self.pending_mcu_400hz)
                self.pending_mcu_400hz.clear()

        try:
            if send_planner:
                raw = json.dumps(telemetry).encode("utf-8")
                self.udp_sock.sendto(raw, (self.udp_host, 9875))  # Real-time feed to Path Planner Core 1
            if debug_telemetry is not None:
                debug_raw = json.dumps(debug_telemetry).encode("utf-8")
                self.udp_sock.sendto(debug_raw, self.udp_target)
        except Exception:
            pass


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser(description="Folkrace MCU Binary UART Bridge")
    parser.add_argument("--main", default="auto", help="ESP32 Main serial device (auto-detects /dev/ttyUSB0, /dev/ttyACM0, etc.)")
    parser.add_argument("--tof", default="auto", help="ESP32 ToF Hub serial device (auto-detects /dev/ttyUSB1, /dev/ttyACM1, etc.)")
    parser.add_argument("--baud", type=int, default=UART_BAUD, help="UART baud rate")
    args = parser.parse_args()

    def _handle_sigterm(_signum, _frame):
        raise KeyboardInterrupt()

    signal.signal(signal.SIGTERM, _handle_sigterm)

    bridge = MCU_UART_Bridge(main_port=args.main, tof_port=args.tof, baud=args.baud)
    bridge.start()

    print("[MCU Bridge] Active. Press Ctrl+C to terminate.")
    try:
        while True:
            time.sleep(1.0)
    except KeyboardInterrupt:
        bridge.stop()
        print("\n[MCU Bridge] Terminated.")

