#!/usr/bin/env python3
"""
Rayforge GRBL telnet simulator with a graphical work-area preview.

Requirements:
  - Python 3.10 or newer
  - Tkinter (included with most Python installations)
  - pip install: none

On Debian/Ubuntu, install Tkinter if necessary with:
  sudo apt install python3-tk

The application exposes a small GRBL-compatible TCP server for Rayforge. It
shows the simulated X/Y/Z position, laser and fan states, draws laser-on linear
and G2/G3 arc moves on a 400 x 400 mm work area, and displays command and full
protocol logs. The work area can be zoomed with the scroll wheel or the +/-
buttons and panned by dragging with the middle mouse button or the arrow
buttons. On first start it creates laser-simulator-config.json next to
this script. Simulation settings can also be edited and saved from the GUI.
"""

import json
import math
import queue
import re
import select
import socket
import threading
import time
import tkinter as tk
from collections import deque
from pathlib import Path
from tkinter import messagebox, scrolledtext, ttk

CONFIG_PATH = Path(__file__).with_name("laser-simulator-config.json")
DEFAULT_CONFIG = {
    "host": "127.0.0.1",
    "port": 2323,
    "work_area_width_mm": 400.0,
    "work_area_height_mm": 400.0,
    "rapid_rate_mm_min": 3000.0,
    "max_cut_rate_mm_min": 3000.0,
    "max_laser_power": 1000.0,
    "planner_buffer_size": 15,
    "rx_buffer_size": 128,
    "ui_update_ms": 20,
    "arc_max_segment_mm": 0.5,
    "arc_max_angle_degrees": 3.0,
    "canvas_padding_px": 30,
    "zoom_step": 1.25,
    "pan_step_px": 60,
    "beam_width_mm": 0.2,
    "preview_speed_multiplier": 4.0,
    "high_speed_preview": False,
    "simulate_burn_intensity": True,
}
MIN_ZOOM = 0.25
MAX_ZOOM = 200.0
CONFIG = dict(DEFAULT_CONFIG)
POSITIVE_FLOAT_CONFIG_KEYS = {
    "work_area_width_mm",
    "work_area_height_mm",
    "rapid_rate_mm_min",
    "max_cut_rate_mm_min",
    "max_laser_power",
    "arc_max_segment_mm",
    "arc_max_angle_degrees",
    "zoom_step",
    "beam_width_mm",
    "preview_speed_multiplier",
}
POSITIVE_INT_CONFIG_KEYS = {
    "port",
    "planner_buffer_size",
    "rx_buffer_size",
    "ui_update_ms",
    "canvas_padding_px",
    "pan_step_px",
}


def save_config():
    """Write the current configuration in a readable, stable format."""
    temporary_path = CONFIG_PATH.with_suffix(".json.tmp")
    temporary_path.write_text(
        json.dumps(CONFIG, indent=2, sort_keys=True) + "\n",
        encoding="utf-8",
    )
    temporary_path.replace(CONFIG_PATH)


def load_config():
    """Load saved settings, creating the configuration file when absent."""
    if not CONFIG_PATH.exists():
        save_config()
        return

    try:
        saved = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as error:
        raise RuntimeError(f"Cannot read {CONFIG_PATH}: {error}") from error

    if not isinstance(saved, dict):
        raise RuntimeError(f"{CONFIG_PATH} must contain a JSON object")

    merged = dict(DEFAULT_CONFIG)
    merged.update({key: saved[key] for key in DEFAULT_CONFIG if key in saved})

    try:
        for key in POSITIVE_FLOAT_CONFIG_KEYS:
            merged[key] = float(merged[key])
            if not math.isfinite(merged[key]) or merged[key] <= 0:
                raise ValueError
        for key in POSITIVE_INT_CONFIG_KEYS:
            value = merged[key]
            if isinstance(value, bool) or int(value) != float(value):
                raise ValueError
            merged[key] = int(value)
            if merged[key] <= 0:
                raise ValueError
    except (TypeError, ValueError, OverflowError) as error:
        raise RuntimeError(
            f"{CONFIG_PATH} contains invalid numeric settings"
        ) from error

    if not isinstance(merged["host"], str) or not merged["host"]:
        raise RuntimeError(f"{CONFIG_PATH} contains an invalid host")
    if not 1 <= merged["port"] <= 65535:
        raise RuntimeError(f"{CONFIG_PATH} contains an invalid port")
    if merged["zoom_step"] <= 1.0:
        raise RuntimeError(f"{CONFIG_PATH} requires zoom_step greater than 1")
    if not isinstance(merged["simulate_burn_intensity"], bool):
        raise RuntimeError(
            f"{CONFIG_PATH} contains an invalid simulate_burn_intensity value"
        )
    if not isinstance(merged["high_speed_preview"], bool):
        raise RuntimeError(
            f"{CONFIG_PATH} contains an invalid high_speed_preview value"
        )
    if merged["preview_speed_multiplier"] < 1.0:
        raise RuntimeError(
            f"{CONFIG_PATH} requires preview_speed_multiplier of at least 1"
        )

    CONFIG.clear()
    CONFIG.update(merged)
    save_config()

RECOGNIZED_STANDALONE = {
    "G0",
    "G00",
    "G1",
    "G01",
    "G2",
    "G02",
    "G3",
    "G03",
    "G90",
    "G91",
    "M3",
    "M4",
    "M5",
    "M8",
    "M9",
}
WCS_TOKENS = {"G54", "G55", "G56", "G57", "G58", "G59"}
MISC_G_TOKENS = {
    "G4",
    "G04",
    "G17",
    "G18",
    "G19",
    "G20",
    "G21",
    "G28",
    "G30",
    "G92",
}
NUMBERED_PREFIXES = ("X", "Y", "Z", "I", "J", "F", "S", "T", "M")


class GrblSimulator:
    """Maintain GRBL state and simulate queued movement."""

    def __init__(self, event_queue):
        self.events = event_queue
        self.lock = threading.RLock()
        self.mpos = [0.0, 0.0, 0.0]
        self.last_commanded_pos = list(self.mpos)
        self.active_wcs = 1
        self.wcs_offsets = {
            index: [0.0, 0.0, 0.0] for index in range(1, 7)
        }
        self.is_relative = False
        self.feedrate = 1000.0
        self.laser_enabled = False
        self.laser_mode = "M4"
        self.laser_power = 0.0
        self.fan_on = False
        self.move_queue = deque()
        self.current_segment = None
        self.playback_speed = 1.0

    def is_moving(self):
        with self.lock:
            return self.current_segment is not None or bool(self.move_queue)

    def snapshot(self):
        with self.lock:
            segment = self.current_segment
            effective_laser = (
                segment["laser_on"] if segment is not None else self.laser_enabled
            )
            return {
                "position": tuple(self.mpos),
                "moving": segment is not None or bool(self.move_queue),
                "laser_on": effective_laser,
                "laser_power": self.laser_power,
                "fan_on": self.fan_on,
            }

    def update_motion(self):
        with self.lock:
            self._update_motion_locked()

    def set_playback_speed(self, multiplier):
        """Speed up only the visual animation, not the simulated engraving."""
        with self.lock:
            self.playback_speed = max(float(multiplier), 1e-6)

    def abort(self):
        """Immediately stop motion, clear queued work, and disable the laser."""
        with self.lock:
            self._update_motion_locked()
            self.current_segment = None
            self.move_queue.clear()
            self.last_commanded_pos = list(self.mpos)
            self.laser_enabled = False
            self.laser_power = 0.0
            self.events.put(
                ("command", "[SIMULATOR] Abort: motion queue cleared")
            )

    def _update_motion_locked(self):
        now = time.monotonic()

        if self.current_segment is None and self.move_queue:
            target, rate, laser_on, burn_intensity = self.move_queue.popleft()
            start_pos = list(self.mpos)
            distance = math.sqrt(
                sum((target[index] - start_pos[index]) ** 2 for index in range(3))
            )
            duration = (
                distance / (rate / 60.0) if rate > 0 and distance > 0 else 0.0
            )
            # Only the animation is accelerated; burn intensity was already
            # derived from the real feedrate when the move was queued.
            duration /= max(self.playback_speed, 1e-6)
            self.current_segment = {
                "start": start_pos,
                "target": target,
                "start_time": now,
                "duration": duration,
                "laser_on": laser_on,
                "burn_intensity": burn_intensity,
            }

        segment = self.current_segment
        if segment is None:
            return

        previous = tuple(self.mpos)
        elapsed = now - segment["start_time"]
        duration = segment["duration"]

        if duration <= 0 or elapsed >= duration:
            self.mpos[:] = segment["target"]
            self.current_segment = None
        else:
            progress = elapsed / duration
            for index in range(3):
                start = segment["start"][index]
                target = segment["target"][index]
                self.mpos[index] = start + (target - start) * progress

        current = tuple(self.mpos)
        if segment["laser_on"] and current[:2] != previous[:2]:
            self.events.put(
                ("draw", previous, current, segment["burn_intensity"])
            )

        if self.current_segment is None and self.move_queue:
            self._update_motion_locked()

    def enqueue_move(self, new_target, tokens):
        is_rapid = any(token in ("G0", "G00") for token in tokens)
        rate = (
            CONFIG["rapid_rate_mm_min"]
            if is_rapid
            else (
                self.feedrate
                if self.feedrate > 0
                else CONFIG["rapid_rate_mm_min"]
            )
        )
        burns_material = (
            self.laser_enabled and self.laser_power > 0 and not is_rapid
        )
        burn_intensity = self._burn_intensity(self.laser_power, rate)
        self.move_queue.append(
            (list(new_target), rate, burns_material, burn_intensity)
        )

    def enqueue_arc(self, new_target, i_offset, j_offset, clockwise, tokens):
        """Approximate a G2/G3 XY-plane arc with short linear segments."""
        start = list(self.last_commanded_pos)
        center_x = start[0] + i_offset
        center_y = start[1] + j_offset
        start_radius = math.hypot(start[0] - center_x, start[1] - center_y)
        end_radius = math.hypot(
            new_target[0] - center_x, new_target[1] - center_y
        )

        if start_radius == 0 or end_radius == 0:
            self.events.put(
                ("command", "[SIMULATOR] Invalid G2/G3 arc: zero radius")
            )
            return False

        start_angle = math.atan2(start[1] - center_y, start[0] - center_x)
        end_angle = math.atan2(
            new_target[1] - center_y, new_target[0] - center_x
        )

        if clockwise:
            sweep = (start_angle - end_angle) % math.tau
            direction = -1
        else:
            sweep = (end_angle - start_angle) % math.tau
            direction = 1

        if sweep < 1e-9:
            sweep = math.tau

        arc_length = max(start_radius, end_radius) * sweep
        segment_count = max(
            1,
            math.ceil(arc_length / CONFIG["arc_max_segment_mm"]),
            math.ceil(
                sweep / math.radians(CONFIG["arc_max_angle_degrees"])
            ),
        )

        for step in range(1, segment_count + 1):
            progress = step / segment_count
            if step == segment_count:
                point = list(new_target)
            else:
                angle = start_angle + direction * sweep * progress
                radius = start_radius + (end_radius - start_radius) * progress
                point = [
                    center_x + radius * math.cos(angle),
                    center_y + radius * math.sin(angle),
                    start[2] + (new_target[2] - start[2]) * progress,
                ]
            self.enqueue_move(point, tokens)
        return True

    def report_unsupported(self, line, tokens):
        unknown = []
        for token in tokens:
            if (
                token in RECOGNIZED_STANDALONE
                or token in WCS_TOKENS
                or token in MISC_G_TOKENS
            ):
                continue
            if token and token[0] in NUMBERED_PREFIXES and len(token) > 1:
                continue
            # G4 dwell: P is the pause time (seconds in GRBL 1.1). The
            # simulator accepts it without actually pausing.
            if (
                token.startswith("P")
                and len(token) > 1
                and any(t in ("G4", "G04") for t in tokens)
            ):
                continue
            unknown.append(token)

        if unknown:
            self.events.put(
                (
                    "command",
                    f"[UNKNOWN] line='{line}' unrecognized tokens={unknown}",
                )
            )

    def status_response(self):
        with self.lock:
            self._update_motion_locked()
            offset = self.wcs_offsets[self.active_wcs]
            state = "Run" if self.current_segment or self.move_queue else "Idle"
            effective_laser = (
                self.current_segment["laser_on"]
                if self.current_segment is not None
                else self.laser_enabled
            )
            return (
                f"<{state}|MPos:{self.mpos[0]:.3f},{self.mpos[1]:.3f},"
                f"{self.mpos[2]:.3f}|FS:{self.feedrate:.0f},"
                f"{self.laser_power if effective_laser else 0:.0f}|"
                f"WCO:{offset[0]:.3f},{offset[1]:.3f},{offset[2]:.3f}>\r\n"
            )

    def parse_and_execute_line(self, line):
        """Parse one complete command line and return its GRBL response."""
        with self.lock:
            command = line.strip()
            if not command:
                return "ok\r\n"

            command_upper = command.upper()

            if command_upper == "$$":
                return (
                    "$0=10\r\n$1=25\r\n$32=1\r\n"
                    f"$110={CONFIG['max_cut_rate_mm_min']:.0f}\r\n"
                    f"$111={CONFIG['max_cut_rate_mm_min']:.0f}\r\nok\r\n"
                )

            if command_upper == "$#":
                response = ""
                for index in range(1, 7):
                    offset = self.wcs_offsets[index]
                    response += (
                        f"[G{53 + index}:{offset[0]:.3f},{offset[1]:.3f},"
                        f"{offset[2]:.3f}]\r\n"
                    )
                return (
                    response
                    + "[G28:0.000,0.000,0.000]\r\n"
                    + "[G30:0.000,0.000,0.000]\r\nok\r\n"
                )

            if command_upper == "$G":
                wcs_name = f"G{53 + self.active_wcs}"
                distance_mode = "G91" if self.is_relative else "G90"
                laser_mode = self.laser_mode if self.laser_enabled else "M5"
                fan_mode = "M8" if self.fan_on else "M9"
                return (
                    f"[GC:G0 {wcs_name} G17 G21 {distance_mode} {laser_mode} "
                    f"{fan_mode} T0 F{self.feedrate:.0f} S{self.laser_power:.0f}]"
                    "\r\nok\r\n"
                )

            if command_upper == "$I":
                return (
                    "[VER:1.1h.20260922:RayforgeSimGUI]\r\n"
                    f"[OPT:VMP,{CONFIG['planner_buffer_size']},"
                    f"{CONFIG['rx_buffer_size']}]\r\n"
                    "ok\r\n"
                )

            if command_upper == "$FOCUS" or "G38.2" in command_upper:
                self.events.put(("command", "[SIMULATOR] Running auto-focus cycle..."))
                self._update_motion_locked()
                self.mpos[2] = -5.0
                self.last_commanded_pos = list(self.mpos)
                self.current_segment = None
                self.move_queue.clear()
                return "ok\r\n"

            if command_upper == "$HZ1":
                # Auto-focus on the real machine: simulated as a rapid move
                # of X/Y to the center of the work area (Z is left alone).
                self.events.put(
                    ("command", "[SIMULATOR] $HZ1 auto-focus: moving to work area center")
                )
                center = [
                    CONFIG["work_area_width_mm"] / 2,
                    CONFIG["work_area_height_mm"] / 2,
                    self.last_commanded_pos[2],
                ]
                self.enqueue_move(center, ("G0",))
                self.last_commanded_pos = list(center)
                return "ok\r\n"

            if command_upper == "$H":
                # Homing cycle: rapid move to machine origin.
                self.events.put(("command", "[SIMULATOR] $H homing: moving to 0,0,0"))
                origin = [0.0, 0.0, 0.0]
                self.enqueue_move(origin, ("G0",))
                self.last_commanded_pos = list(origin)
                return "ok\r\n"

            clean_line = command_upper
            if clean_line.startswith("$J="):
                clean_line = clean_line[3:]
            tokens = clean_line.split()

            if "G10" not in clean_line:
                self.report_unsupported(command, tokens)

            if "G10" in tokens:
                self._set_wcs_offset(clean_line)
                return "ok\r\n"

            target_x = None
            target_y = None
            target_z = None
            i_offset = None
            j_offset = None
            arc_clockwise = None

            for token in tokens:
                if token == "G90":
                    self.is_relative = False
                elif token == "G91":
                    self.is_relative = True
                elif token in WCS_TOKENS:
                    self.active_wcs = int(token[1:]) - 53
                elif token in ("M3", "M4"):
                    self.laser_enabled = True
                    self.laser_mode = token
                elif token == "M5":
                    self.laser_enabled = False
                elif token == "M8":
                    self.fan_on = True
                elif token == "M9":
                    self.fan_on = False
                elif token.startswith("F"):
                    self.feedrate = self._parse_number(token, self.feedrate)
                elif token.startswith("S"):
                    self.laser_power = self._parse_number(token, self.laser_power)
                elif token.startswith("X"):
                    target_x = self._parse_number(token)
                elif token.startswith("Y"):
                    target_y = self._parse_number(token)
                elif token.startswith("Z"):
                    target_z = self._parse_number(token)
                elif token.startswith("I"):
                    i_offset = self._parse_number(token)
                elif token.startswith("J"):
                    j_offset = self._parse_number(token)

                if token in ("G2", "G02"):
                    arc_clockwise = True
                elif token in ("G3", "G03"):
                    arc_clockwise = False

            offset = self.wcs_offsets[self.active_wcs]
            new_target = list(self.last_commanded_pos)
            moved = False

            for index, target in enumerate((target_x, target_y, target_z)):
                if target is None:
                    continue
                moved = True
                if self.is_relative:
                    new_target[index] = self.last_commanded_pos[index] + target
                else:
                    new_target[index] = target + offset[index]

            if moved:
                move_enqueued = False
                if arc_clockwise is not None:
                    if i_offset is None and j_offset is None:
                        self.events.put(
                            (
                                "command",
                                "[SIMULATOR] G2/G3 arcs require I and/or J offsets",
                            )
                        )
                    else:
                        move_enqueued = self.enqueue_arc(
                            new_target,
                            i_offset or 0.0,
                            j_offset or 0.0,
                            arc_clockwise,
                            tokens,
                        )
                else:
                    self.enqueue_move(new_target, tokens)
                    move_enqueued = True
                if move_enqueued:
                    self.last_commanded_pos = list(new_target)

            return "ok\r\n"

    def _set_wcs_offset(self, clean_line):
        p_match = re.search(r"P(\d+)", clean_line)
        p_number = int(p_match.group(1)) if p_match else self.active_wcs
        if p_number not in self.wcs_offsets:
            self.events.put(
                ("command", f"[UNKNOWN] unsupported WCS index P{p_number}")
            )
            return

        for index, axis in enumerate(("X", "Y", "Z")):
            match = re.search(rf"{axis}([-+]?\d*\.?\d+)", clean_line)
            if match:
                self.wcs_offsets[p_number][index] = float(match.group(1))

        self.events.put(
            (
                "command",
                f"[SIMULATOR] WCS G{53 + p_number} offset set to: "
                f"{self.wcs_offsets[p_number]}",
            )
        )

    @staticmethod
    def _parse_number(token, current=None):
        try:
            return float(token[1:])
        except ValueError:
            return current

    @staticmethod
    def _burn_intensity(power, rate):
        """Estimate deposited energy from normalized laser power per distance."""
        if power <= 0 or rate <= 0:
            return 0.0
        normalized_power = min(power / CONFIG["max_laser_power"], 1.0)
        relative_exposure = CONFIG["max_cut_rate_mm_min"] / rate
        return min(normalized_power * relative_exposure, 1.0)


class GrblTcpServer:
    """Run the TCP server without blocking Tkinter's event loop."""

    def __init__(self, simulator, event_queue):
        self.simulator = simulator
        self.events = event_queue
        self.stop_event = threading.Event()
        self.server_socket = None
        self.client_socket = None
        self.thread = threading.Thread(
            target=self._run, name="grbl-tcp-server", daemon=True
        )

    def start(self):
        self.thread.start()

    def stop(self):
        self.stop_event.set()
        for sock in (self.client_socket, self.server_socket):
            if sock is not None:
                try:
                    sock.close()
                except OSError:
                    pass

    def send(self, data):
        client = self.client_socket
        if client is None:
            return
        try:
            client.sendall(data.encode("utf-8"))
            self._log_traffic("TX", data)
        except OSError:
            self._disconnect_client()

    def _run(self):
        try:
            self.server_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.server_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self.server_socket.bind((CONFIG["host"], CONFIG["port"]))
            self.server_socket.listen(1)
            self.server_socket.setblocking(False)
            self.events.put(("server", "listening"))

            buffer = ""
            while not self.stop_event.is_set():
                self.simulator.update_motion()
                watch = [self.server_socket]
                if self.client_socket is not None:
                    watch.append(self.client_socket)

                try:
                    readable, _, _ = select.select(watch, [], [], 0.02)
                except (OSError, ValueError):
                    if self.stop_event.is_set():
                        break
                    raise

                for readable_socket in readable:
                    if readable_socket is self.server_socket:
                        buffer = self._accept_client()
                    elif readable_socket is self.client_socket:
                        buffer = self._receive_client_data(buffer)
        except OSError as error:
            if not self.stop_event.is_set():
                self.events.put(("server", f"error: {error}"))
        finally:
            self._disconnect_client()
            if self.server_socket is not None:
                try:
                    self.server_socket.close()
                except OSError:
                    pass
                self.server_socket = None

    def _accept_client(self):
        new_socket, address = self.server_socket.accept()
        self._disconnect_client()
        self.client_socket = new_socket
        self.events.put(("connection", True, f"{address[0]}:{address[1]}"))
        self.send("\r\nGrbl 1.1h ['$' for help]\r\n")
        return ""

    def _receive_client_data(self, buffer):
        try:
            data = self.client_socket.recv(1024)
        except OSError:
            data = b""

        if not data:
            self._disconnect_client()
            return ""

        for character in data.decode("utf-8", errors="replace"):
            if character == "\x18":
                self._log_traffic("RX", "<Ctrl-X: soft reset>")
                self.events.put(
                    ("command", "[Rayforge -> Laser] <Ctrl-X: soft reset>")
                )
                buffer = ""
                self.simulator.abort()
                self.send("\r\nGrbl 1.1h ['$' for help]\r\n")
            elif character == "?":
                self._log_traffic("RX", "?")
                self.send(self.simulator.status_response())
            elif character in ("\r", "\n"):
                if buffer:
                    self._log_traffic("RX", buffer)
                    self.events.put(("command", f"[Rayforge -> Laser] {buffer}"))
                    self.send(self.simulator.parse_and_execute_line(buffer))
                    buffer = ""
            else:
                buffer += character
        return buffer

    def _disconnect_client(self):
        if self.client_socket is None:
            return
        try:
            self.client_socket.close()
        except OSError:
            pass
        self.client_socket = None
        self.events.put(("connection", False, "No client connected"))

    def _log_traffic(self, direction, data):
        lines = data.replace("\r", "").split("\n")
        for line in lines:
            if line:
                self.events.put(("traffic", f"{direction}  {line}"))


class SimulatorGui:
    """Display simulator state, drawing output, and protocol logs."""

    def __init__(self, root, simulator, server, event_queue):
        self.root = root
        self.simulator = simulator
        self.server = server
        self.events = event_queue
        self.drawn_segments = []
        self.last_position = (0.0, 0.0, 0.0)
        self.closing = False
        self.zoom = 1.0
        self.pan = [0.0, 0.0]
        self.pan_origin = None

        self.root.title("Rayforge GRBL Laser Simulator")
        self.root.geometry("1250x850")
        self.root.minsize(900, 650)
        self.root.protocol("WM_DELETE_WINDOW", self.close)

        self.connection_var = tk.StringVar(value="Starting server...")
        self.position_var = tk.StringVar(
            value="X    0.000  Y    0.000  Z    0.000"
        )
        self.motion_var = tk.StringVar(value="Idle")
        self.laser_var = tk.StringVar(value="OFF")
        self.fan_var = tk.StringVar(value="OFF")
        self.intensity_mode_var = tk.BooleanVar(
            value=CONFIG["simulate_burn_intensity"]
        )
        self.zoom_var = tk.StringVar(value="100%")
        self.high_speed_var = tk.BooleanVar(value=CONFIG["high_speed_preview"])
        self.settings_vars = {
            "work_area_width_mm": tk.StringVar(),
            "work_area_height_mm": tk.StringVar(),
            "rapid_rate_mm_min": tk.StringVar(),
            "max_cut_rate_mm_min": tk.StringVar(),
            "max_laser_power": tk.StringVar(),
            "arc_max_segment_mm": tk.StringVar(),
            "arc_max_angle_degrees": tk.StringVar(),
            "beam_width_mm": tk.StringVar(),
            "preview_speed_multiplier": tk.StringVar(),
        }
        self._load_settings_fields()

        self._build_interface()
        self.root.after(CONFIG["ui_update_ms"], self._update_ui)

    def _build_interface(self):
        header = ttk.Frame(self.root, padding=(10, 8))
        header.pack(fill=tk.X)

        ttk.Label(
            header,
            text=(
                f"Server: {CONFIG['host']}:{CONFIG['port']}   "
                f"Connect locally: 127.0.0.1:{CONFIG['port']}"
            ),
            font=("TkDefaultFont", 10, "bold"),
        ).pack(side=tk.LEFT)
        self.connection_label = tk.Label(
            header,
            textvariable=self.connection_var,
            foreground="#9a6700",
            anchor=tk.E,
        )
        self.connection_label.pack(side=tk.RIGHT)

        main_pane = ttk.Panedwindow(self.root, orient=tk.VERTICAL)
        main_pane.pack(fill=tk.BOTH, expand=True, padx=10, pady=(0, 10))

        preview_frame = ttk.Frame(main_pane)
        main_pane.add(preview_frame, weight=3)

        self.canvas_frame = ttk.LabelFrame(preview_frame)
        self.canvas_frame.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        self.canvas = tk.Canvas(
            self.canvas_frame,
            background="#fafafa",
            highlightthickness=0,
        )
        self._build_view_controls(self.canvas_frame)
        self.canvas.pack(fill=tk.BOTH, expand=True)
        self.canvas.bind("<Configure>", self._redraw_canvas)
        self.canvas.bind("<MouseWheel>", self._on_mouse_wheel)
        self.canvas.bind("<Button-4>", self._on_mouse_wheel)
        self.canvas.bind("<Button-5>", self._on_mouse_wheel)
        self.canvas.bind("<ButtonPress-2>", self._on_pan_start)
        self.canvas.bind("<B2-Motion>", self._on_pan_drag)
        self.canvas.bind("<ButtonRelease-2>", self._on_pan_end)

        status_frame = ttk.LabelFrame(preview_frame, text="Machine status", padding=12)
        status_frame.pack(side=tk.RIGHT, fill=tk.Y, padx=(10, 0))

        self._status_row(status_frame, "Position", self.position_var, 0)
        self._status_row(status_frame, "Motion", self.motion_var, 1)
        self._status_row(status_frame, "Laser", self.laser_var, 2)
        self._status_row(status_frame, "Fan / air assist", self.fan_var, 3)

        ttk.Separator(status_frame).grid(
            row=4, column=0, columnspan=2, sticky="ew", pady=(14, 8)
        )
        ttk.Checkbutton(
            status_frame,
            text="Simulate burn intensity",
            variable=self.intensity_mode_var,
            command=self._toggle_intensity_mode,
        ).grid(row=5, column=0, columnspan=2, sticky="w")
        self.intensity_formula_label = ttk.Label(
            status_frame,
            foreground="#6e7781",
        )
        self.intensity_formula_label.grid(
            row=6, column=0, columnspan=2, sticky="w", pady=(2, 0)
        )

        ttk.Checkbutton(
            status_frame,
            text="High-speed preview",
            variable=self.high_speed_var,
            command=self._toggle_high_speed,
        ).grid(row=7, column=0, columnspan=2, sticky="w", pady=(10, 0))
        self.speed_hint_label = ttk.Label(status_frame, foreground="#6e7781")
        self.speed_hint_label.grid(
            row=8, column=0, columnspan=2, sticky="w", pady=(2, 0)
        )

        settings_frame = ttk.LabelFrame(
            status_frame, text="Simulation settings", padding=8
        )
        settings_frame.grid(
            row=9, column=0, columnspan=2, sticky="ew", pady=(14, 0)
        )
        settings = (
            ("Work width (mm)", "work_area_width_mm"),
            ("Work height (mm)", "work_area_height_mm"),
            ("Rapid rate", "rapid_rate_mm_min"),
            ("Reference cut rate", "max_cut_rate_mm_min"),
            ("Maximum laser S", "max_laser_power"),
            ("Arc segment (mm)", "arc_max_segment_mm"),
            ("Arc angle (deg)", "arc_max_angle_degrees"),
            ("Beam width (mm)", "beam_width_mm"),
            ("Preview speed (x)", "preview_speed_multiplier"),
        )
        for row, (label, key) in enumerate(settings):
            ttk.Label(settings_frame, text=label).grid(
                row=row, column=0, sticky="w", pady=2
            )
            ttk.Entry(
                settings_frame,
                textvariable=self.settings_vars[key],
                width=10,
            ).grid(row=row, column=1, sticky="e", padx=(8, 0), pady=2)
        ttk.Button(
            settings_frame,
            text="Save settings",
            command=self.save_settings,
        ).grid(
            row=len(settings),
            column=0,
            columnspan=2,
            sticky="ew",
            pady=(8, 0),
        )

        ttk.Button(
            status_frame,
            text="Clear work area",
            command=self.clear_work_area,
        ).grid(row=10, column=0, columnspan=2, sticky="ew", pady=(14, 0))

        self._refresh_config_labels()

        logs = ttk.Panedwindow(main_pane, orient=tk.HORIZONTAL)
        main_pane.add(logs, weight=2)
        self.command_log = self._create_log(logs, "Received commands")
        self.traffic_log = self._create_log(logs, "Full protocol traffic")

    def _load_settings_fields(self):
        for key, variable in self.settings_vars.items():
            variable.set(f"{CONFIG[key]:g}")

    def _refresh_config_labels(self):
        self.canvas_frame.configure(
            text=(
                f"Work area ({CONFIG['work_area_width_mm']:g} x "
                f"{CONFIG['work_area_height_mm']:g} mm)"
            )
        )
        self.intensity_formula_label.configure(
            text=(
                f"Uses S/{CONFIG['max_laser_power']:g} × "
                f"{CONFIG['max_cut_rate_mm_min']:g}/F"
            )
        )
        self._apply_playback_speed()

    def _toggle_intensity_mode(self):
        CONFIG["simulate_burn_intensity"] = self.intensity_mode_var.get()
        try:
            save_config()
        except OSError as error:
            messagebox.showerror("Cannot save settings", str(error))
        self._redraw_canvas()

    def _toggle_high_speed(self):
        CONFIG["high_speed_preview"] = self.high_speed_var.get()
        self._apply_playback_speed()
        try:
            save_config()
        except OSError as error:
            messagebox.showerror("Cannot save settings", str(error))

    def _apply_playback_speed(self):
        multiplier = (
            CONFIG["preview_speed_multiplier"]
            if self.high_speed_var.get()
            else 1.0
        )
        self.simulator.set_playback_speed(multiplier)
        self.speed_hint_label.configure(
            text=(
                f"Animation at {multiplier:g}x; burn darkness unchanged"
            )
        )

    def save_settings(self):
        updated = {}
        try:
            for key, variable in self.settings_vars.items():
                value = float(variable.get())
                if not math.isfinite(value) or value <= 0:
                    raise ValueError
                updated[key] = value
        except ValueError:
            messagebox.showerror(
                "Invalid settings",
                "All simulation settings must be positive numbers.",
            )
            return

        if updated["preview_speed_multiplier"] < 1.0:
            messagebox.showerror(
                "Invalid settings",
                "Preview speed must be 1 or higher.",
            )
            return

        CONFIG.update(updated)
        CONFIG["simulate_burn_intensity"] = self.intensity_mode_var.get()
        CONFIG["high_speed_preview"] = self.high_speed_var.get()
        try:
            save_config()
        except OSError as error:
            messagebox.showerror("Cannot save settings", str(error))
            return

        self._load_settings_fields()
        self._refresh_config_labels()
        self._clamp_pan()
        self._redraw_canvas()

    @staticmethod
    def _status_row(parent, label, variable, row):
        ttk.Label(parent, text=f"{label}:").grid(
            row=row, column=0, sticky=tk.W, pady=4
        )
        # A fixed width and monospaced font keep the panel from resizing as
        # the reported values change length.
        ttk.Label(
            parent,
            textvariable=variable,
            width=30,
            anchor=tk.W,
            font=("TkFixedFont", 9),
        ).grid(row=row, column=1, sticky=tk.W, padx=(10, 0), pady=4)

    @staticmethod
    def _create_log(parent, title):
        frame = ttk.LabelFrame(parent, text=title)
        parent.add(frame, weight=1)
        widget = scrolledtext.ScrolledText(
            frame,
            wrap=tk.NONE,
            height=10,
            state=tk.DISABLED,
            font=("TkFixedFont", 9),
        )
        widget.pack(fill=tk.BOTH, expand=True)
        return widget

    def _update_ui(self):
        if self.closing:
            return

        self._process_events()
        snapshot = self.simulator.snapshot()
        x, y, z = snapshot["position"]
        self.last_position = snapshot["position"]
        self.position_var.set(f"X {x:8.3f}  Y {y:8.3f}  Z {z:8.3f}")
        self.motion_var.set("Running" if snapshot["moving"] else "Idle")
        self.laser_var.set(
            f"ON (S{snapshot['laser_power']:.0f})"
            if snapshot["laser_on"]
            else "OFF"
        )
        self.fan_var.set("ON" if snapshot["fan_on"] else "OFF")
        self._draw_position_marker()
        self.root.after(CONFIG["ui_update_ms"], self._update_ui)

    def _process_events(self):
        while True:
            try:
                event = self.events.get_nowait()
            except queue.Empty:
                break

            event_type = event[0]
            if event_type == "draw":
                self._add_draw_segment(event[1], event[2], event[3])
            elif event_type == "command":
                self._append_log(self.command_log, event[1])
            elif event_type == "traffic":
                self._append_log(self.traffic_log, event[1])
            elif event_type == "connection":
                connected, description = event[1], event[2]
                self.connection_var.set(
                    f"Connected: {description}" if connected else description
                )
                self.connection_label.configure(
                    foreground="#1a7f37" if connected else "#6e7781"
                )
            elif event_type == "server":
                status = event[1]
                if status == "listening":
                    self.connection_var.set("Listening - no client connected")
                    self.connection_label.configure(foreground="#6e7781")
                else:
                    self.connection_var.set(status)
                    self.connection_label.configure(foreground="#cf222e")

    @staticmethod
    def _append_log(widget, message):
        timestamp = time.strftime("%H:%M:%S")
        widget.configure(state=tk.NORMAL)
        widget.insert(tk.END, f"{timestamp}  {message}\n")
        widget.see(tk.END)
        widget.configure(state=tk.DISABLED)

    def _build_view_controls(self, parent):
        controls = ttk.Frame(parent, padding=(6, 4))
        controls.pack(side=tk.BOTTOM, fill=tk.X)

        ttk.Button(
            controls, text="−", width=3, command=lambda: self.zoom_by(1 / CONFIG["zoom_step"])
        ).pack(side=tk.LEFT)
        ttk.Button(
            controls, text="+", width=3, command=lambda: self.zoom_by(CONFIG["zoom_step"])
        ).pack(side=tk.LEFT, padx=(4, 0))
        ttk.Label(controls, textvariable=self.zoom_var, width=7, anchor=tk.CENTER).pack(
            side=tk.LEFT, padx=(6, 0)
        )
        ttk.Button(controls, text="Fit", width=5, command=self.reset_view).pack(
            side=tk.LEFT, padx=(6, 0)
        )

        ttk.Separator(controls, orient=tk.VERTICAL).pack(
            side=tk.LEFT, fill=tk.Y, padx=10
        )

        step = CONFIG["pan_step_px"]
        for text, delta_x, delta_y in (
            ("◀", step, 0),
            ("▶", -step, 0),
            ("▲", 0, step),
            ("▼", 0, -step),
        ):
            ttk.Button(
                controls,
                text=text,
                width=3,
                command=lambda dx=delta_x, dy=delta_y: self.pan_by(dx, dy),
            ).pack(side=tk.LEFT, padx=(0, 4))

        ttk.Label(
            controls,
            text="Scroll wheel zooms, middle-drag pans",
            foreground="#6e7781",
        ).pack(side=tk.RIGHT)

    def zoom_by(self, factor, focus=None):
        """Zoom around the pointer, or the canvas center when unspecified."""
        new_zoom = max(MIN_ZOOM, min(self.zoom * factor, MAX_ZOOM))
        if new_zoom == self.zoom:
            return

        if focus is None:
            focus = (
                max(self.canvas.winfo_width(), 1) / 2,
                max(self.canvas.winfo_height(), 1) / 2,
            )

        anchor_mm = self._mm_from_canvas(*focus)
        self.zoom = new_zoom
        anchor_px = self._canvas_coordinates(*anchor_mm)
        self.pan[0] += focus[0] - anchor_px[0]
        self.pan[1] += focus[1] - anchor_px[1]
        self._clamp_pan()
        self._redraw_canvas()

    def pan_by(self, delta_x, delta_y):
        self.pan[0] += delta_x
        self.pan[1] += delta_y
        self._clamp_pan()
        self._redraw_canvas()

    def reset_view(self):
        self.zoom = 1.0
        self.pan = [0.0, 0.0]
        self._redraw_canvas()

    def _clamp_pan(self):
        """Keep part of the work area visible so the view cannot be lost."""
        width = max(self.canvas.winfo_width(), 1)
        height = max(self.canvas.winfo_height(), 1)
        scale = self._scale()
        limit_x = (width + CONFIG["work_area_width_mm"] * scale) / 2
        limit_y = (height + CONFIG["work_area_height_mm"] * scale) / 2
        self.pan[0] = max(-limit_x, min(self.pan[0], limit_x))
        self.pan[1] = max(-limit_y, min(self.pan[1], limit_y))

    def _on_mouse_wheel(self, event):
        if event.num == 5 or getattr(event, "delta", 0) < 0:
            factor = 1 / CONFIG["zoom_step"]
        elif event.num == 4 or getattr(event, "delta", 0) > 0:
            factor = CONFIG["zoom_step"]
        else:
            return
        self.zoom_by(factor, focus=(event.x, event.y))

    def _on_pan_start(self, event):
        self.pan_origin = (event.x, event.y)
        self.canvas.configure(cursor="fleur")

    def _on_pan_drag(self, event):
        if self.pan_origin is None:
            return
        self.pan_by(event.x - self.pan_origin[0], event.y - self.pan_origin[1])
        self.pan_origin = (event.x, event.y)

    def _on_pan_end(self, _event=None):
        self.pan_origin = None
        self.canvas.configure(cursor="")

    def _scale(self):
        """Return pixels per millimeter for the current zoom level."""
        width = max(self.canvas.winfo_width(), 1)
        height = max(self.canvas.winfo_height(), 1)
        padding = CONFIG["canvas_padding_px"]
        usable_width = max(width - 2 * padding, 1)
        usable_height = max(height - 2 * padding, 1)
        fit_scale = min(
            usable_width / CONFIG["work_area_width_mm"],
            usable_height / CONFIG["work_area_height_mm"],
        )
        return fit_scale * self.zoom

    def _canvas_coordinates(self, x, y):
        width = max(self.canvas.winfo_width(), 1)
        height = max(self.canvas.winfo_height(), 1)
        scale = self._scale()
        left = (width - CONFIG["work_area_width_mm"] * scale) / 2 + self.pan[0]
        top = (height - CONFIG["work_area_height_mm"] * scale) / 2 + self.pan[1]
        return (
            left + x * scale,
            top + (CONFIG["work_area_height_mm"] - y) * scale,
        )

    def _mm_from_canvas(self, canvas_x, canvas_y):
        width = max(self.canvas.winfo_width(), 1)
        height = max(self.canvas.winfo_height(), 1)
        scale = self._scale()
        left = (width - CONFIG["work_area_width_mm"] * scale) / 2 + self.pan[0]
        top = (height - CONFIG["work_area_height_mm"] * scale) / 2 + self.pan[1]
        return (
            (canvas_x - left) / scale,
            CONFIG["work_area_height_mm"] - (canvas_y - top) / scale,
        )

    def _beam_width(self):
        return max(1, round(CONFIG["beam_width_mm"] * self._scale()))

    def _add_draw_segment(self, start, end, intensity):
        segment = (start[0], start[1], end[0], end[1], intensity)
        self.drawn_segments.append(segment)
        x1, y1 = self._canvas_coordinates(start[0], start[1])
        x2, y2 = self._canvas_coordinates(end[0], end[1])
        self.canvas.create_line(
            x1,
            y1,
            x2,
            y2,
            fill=self._burn_color(intensity),
            width=self._beam_width(),
            capstyle=tk.ROUND,
            tags="burn",
        )

    def _redraw_canvas(self, _event=None):
        self.canvas.delete("all")
        self._draw_grid()
        beam_width = self._beam_width()
        for x1, y1, x2, y2, intensity in self.drawn_segments:
            start = self._canvas_coordinates(x1, y1)
            end = self._canvas_coordinates(x2, y2)
            self.canvas.create_line(
                *start,
                *end,
                fill=self._burn_color(intensity),
                width=beam_width,
                capstyle=tk.ROUND,
                tags="burn",
            )
        self._draw_position_marker()
        self.zoom_var.set(f"{self.zoom * 100:.0f}%")

    def _burn_color(self, intensity):
        if not self.intensity_mode_var.get():
            return "#d1242f"
        channel = round(225 * (1.0 - max(0.0, min(intensity, 1.0))))
        return f"#{channel:02x}{channel:02x}{channel:02x}"

    def _draw_grid(self):
        left, bottom = self._canvas_coordinates(0, 0)
        right, top = self._canvas_coordinates(
            CONFIG["work_area_width_mm"], CONFIG["work_area_height_mm"]
        )
        self.canvas.create_rectangle(
            left, top, right, bottom, outline="#57606a", width=2, tags="grid"
        )

        step = self._grid_step()
        for coordinate in range(
            step, math.ceil(CONFIG["work_area_width_mm"]), step
        ):
            x, _ = self._canvas_coordinates(coordinate, 0)
            self.canvas.create_line(
                x, top, x, bottom, fill="#d8dee4", tags="grid"
            )
            self.canvas.create_text(
                x, bottom + 13, text=str(coordinate), fill="#57606a", tags="grid"
            )

        for coordinate in range(
            step, math.ceil(CONFIG["work_area_height_mm"]), step
        ):
            _, y = self._canvas_coordinates(0, coordinate)
            self.canvas.create_line(
                left, y, right, y, fill="#d8dee4", tags="grid"
            )
            self.canvas.create_text(
                left - 15, y, text=str(coordinate), fill="#57606a", tags="grid"
            )

        self.canvas.create_text(
            left, bottom + 13, text="0", fill="#57606a", tags="grid"
        )
        self.canvas.tag_lower("grid")

    def _grid_step(self):
        """Pick a grid spacing in mm that stays readable at the current zoom."""
        scale = self._scale()
        for step in (1, 2, 5, 10, 20, 50, 100, 200, 500):
            if step * scale >= 45:
                return step
        return 1000

    def _draw_position_marker(self):
        self.canvas.delete("position")
        x, y = self._canvas_coordinates(
            self.last_position[0], self.last_position[1]
        )
        radius = 4
        self.canvas.create_oval(
            x - radius,
            y - radius,
            x + radius,
            y + radius,
            fill="#0969da",
            outline="white",
            tags="position",
        )

    def clear_work_area(self):
        self.drawn_segments.clear()
        self._redraw_canvas()

    def close(self):
        self.closing = True
        self.server.stop()
        self.root.destroy()


def main():
    load_config()
    event_queue = queue.Queue()
    simulator = GrblSimulator(event_queue)
    server = GrblTcpServer(simulator, event_queue)

    root = tk.Tk()
    SimulatorGui(root, simulator, server, event_queue)
    server.start()
    root.mainloop()


if __name__ == "__main__":
    main()
