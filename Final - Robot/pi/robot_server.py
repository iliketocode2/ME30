#!/usr/bin/env python3
"""
ME30 Project 5 - rail robot web control.  Runs on the Raspberry Pi.

Serves a web page (http://<pi-ip>:8000) with hold-to-drive buttons for the
drive motor (M1) and the lift motor (M2), wired through an L298N.

    python3 robot_server.py              # on the Pi, real motors
    python3 robot_server.py --port 8080  # different port
    python  robot_server.py --mock       # on a laptop, fake GPIO (pip install gpiozero)

Safety features
  * Watchdog: the page re-sends the command every 150 ms while a button is
    held. If nothing arrives for WATCHDOG_S (Wi-Fi drop, tab closed, laptop
    asleep), that motor stops immediately.
  * Ramp: speed changes are smoothed over RAMP_S so a hanging payload does not
    swing. STOP and the watchdog skip the ramp and cut power at once.
  * Motors are switched off on Ctrl-C / systemd stop.

Wiring: see ../circuit/circuit_diagram.png.  Pin numbers below are BCM GPIO
numbers, NOT physical header pin numbers.
"""

import argparse
import collections
import glob
import json
import os
import re
import select
import signal
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

# --------------------------------------------------------------------------
# Settings
# --------------------------------------------------------------------------
# M1 - drive motor (L298N channel A: ENA, IN1, IN2 -> OUT1, OUT2)
DRIVE_ENA = 12   # physical pin 32, hardware-PWM capable
DRIVE_IN1 = 23   # physical pin 16
DRIVE_IN2 = 24   # physical pin 18
# M2 - lift motor (L298N channel B: ENB, IN3, IN4 -> OUT3, OUT4)
LIFT_ENB = 25    # physical pin 22
LIFT_IN3 = 16    # physical pin 36
LIFT_IN4 = 20    # physical pin 38

DRIVE_INVERT = False   # set True if "Forward" drives the robot backwards
LIFT_INVERT = False    # set True if "Up" lowers the payload

PWM_FREQ_HZ = 1000     # PWM frequency on ENA / ENB
WATCHDOG_S = 0.6       # stop a motor if no command for this long
RAMP_S = 0.4           # seconds to ramp 0 -> 100 % (0 = no ramp)
CONTROL_HZ = 50        # control loop rate
DEFAULT_PORT = 8000
HEARTBEAT_MS = 150     # how often the page repeats a held command

# KB2040 load cell board, plugged into a Pi USB port (CircuitPython USB serial)
LOADCELL_PORTS = ["/dev/serial/by-id/*KB2040*", "/dev/serial/by-id/*Adafruit*", "/dev/ttyACM*"]
LOAD_HISTORY_S = 30    # seconds of readings kept for the graph
WEIGHT_CLASSES = [
    {"label": "LIGHT", "reference_g": 200.0},
    {"label": "MEDIUM", "reference_g": 600.0},
    {"label": "HEAVY", "reference_g": 1000.0},
]


# --------------------------------------------------------------------------
# Motor control
# --------------------------------------------------------------------------
class Motor:
    """One L298N channel.  value in [-1, 1]: sign = direction, size = duty."""

    def __init__(self, name, en_pin, in_a_pin, in_b_pin, invert=False):
        from gpiozero import DigitalOutputDevice, PWMOutputDevice

        self.name = name
        self.invert = invert
        self.en = PWMOutputDevice(en_pin, frequency=PWM_FREQ_HZ, initial_value=0)
        self.in_a = DigitalOutputDevice(in_a_pin, initial_value=False)
        self.in_b = DigitalOutputDevice(in_b_pin, initial_value=False)
        self.target = 0.0     # what the web page asked for
        self.current = 0.0    # ramped value actually being output
        self.last_cmd = 0.0   # time.monotonic() of last command
        self.sid = None       # page session id + sequence number of the newest
        self.seq = -1         # command, so late (out-of-order) requests are dropped
        self._applied = None
        self._dir = 0

    def apply(self, value):
        """Drive the pins for a signed speed.  Only touches GPIO on change."""
        if value == self._applied:
            return
        v = -value if self.invert else value
        direction = (v > 0) - (v < 0)
        if direction != self._dir:
            self.en.value = 0                  # never flip direction under power
            if direction > 0:                  # IN_A=1, IN_B=0 -> forward
                self.in_b.off()
                self.in_a.on()
            elif direction < 0:                # IN_A=0, IN_B=1 -> reverse
                self.in_a.off()
                self.in_b.on()
            else:                              # both low + EN low -> coast
                self.in_a.off()
                self.in_b.off()
            self._dir = direction
        self.en.value = abs(v)
        self._applied = value

    def close(self):
        try:
            self.apply(0.0)
        finally:
            for dev in (self.en, self.in_a, self.in_b):
                dev.close()


class Robot:
    def __init__(self):
        self.lock = threading.Lock()
        self.motors = {
            "drive": Motor("drive", DRIVE_ENA, DRIVE_IN1, DRIVE_IN2, DRIVE_INVERT),
            "lift": Motor("lift", LIFT_ENB, LIFT_IN3, LIFT_IN4, LIFT_INVERT),
        }
        self.watchdog_trips = 0
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._loop, daemon=True)

    def start(self):
        self._thread.start()

    @staticmethod
    def _is_newest(m, sid, seq):
        """Wi-Fi can deliver requests out of order.  Accept a command only if it
        is newer than the last one from the same page (or from a new page)."""
        if sid is None or seq is None:
            return True                      # e.g. plain curl testing
        if sid == m.sid and seq <= m.seq:
            return False
        m.sid, m.seq = sid, seq
        return True

    def command(self, name, value, sid=None, seq=None):
        value = max(-1.0, min(1.0, value))
        with self.lock:
            m = self.motors[name]
            if self._is_newest(m, sid, seq):
                m.target = value
                m.last_cmd = time.monotonic()

    def stop_all(self, sid=None, seq=None):
        """Emergency stop: no ramp.  Also makes older in-flight commands stale."""
        with self.lock:
            for m in self.motors.values():
                self._is_newest(m, sid, seq)
                m.target = m.current = 0.0
                m.apply(0.0)

    def status(self):
        with self.lock:
            s = {name: {"target": round(m.target * 100), "output": round(m.current * 100)}
                 for name, m in self.motors.items()}
            s["watchdog_trips"] = self.watchdog_trips
            return s

    def _loop(self):
        period = 1.0 / CONTROL_HZ
        last = time.monotonic()
        while not self._stop.is_set():
            now = time.monotonic()
            # step from real elapsed time, so ramp speed doesn't depend on loop timing
            step = (now - last) / RAMP_S if RAMP_S > 0 else 2.0
            last = now
            with self.lock:
                for m in self.motors.values():
                    if m.target != 0 and now - m.last_cmd > WATCHDOG_S:
                        print(f"[watchdog] no command for {WATCHDOG_S}s - stopping {m.name}")
                        m.target = m.current = 0.0
                        self.watchdog_trips += 1
                    diff = m.target - m.current
                    m.current = m.target if abs(diff) <= step else m.current + step * (1 if diff > 0 else -1)
                    m.apply(m.current)
            self._stop.wait(period)

    def shutdown(self):
        self._stop.set()
        if self._thread.is_alive():
            self._thread.join(timeout=1)
        with self.lock:
            for m in self.motors.values():
                m.close()


# --------------------------------------------------------------------------
# Load cell (KB2040 over USB serial)
# --------------------------------------------------------------------------
class LoadCell:
    """Reads the KB2040's lines in a background thread.

    "(raw, filtered)"  -> a graph sample (grams once calibrated, mV before)
    "# status: units=g ..." -> plot units
    "# stable: 123.4 g"     -> latest stable weight
    any other line          -> shown in the page's log
    """

    # Commands the page may send (KB2040 code.py): t, s, v, h, l, x, f, a <g>, c <g>.
    # Anything else is refused, so the page can never send e.g. Ctrl-C.
    SAFE_CMD = re.compile(r"^(?:[tsvhlxf]|[ac]\s+\d{1,5}(?:\.\d{1,3})?)$")
    SAMPLE = re.compile(r"^\(\s*(-?[\d.]+)\s*,\s*(-?[\d.]+)\s*\)$")

    def __init__(self, port=None):
        self.port_override = port
        self.lock = threading.Lock()
        self.samples = collections.deque(maxlen=LOAD_HISTORY_S * 40)  # (seq, t, raw, filt)
        self.messages = collections.deque(maxlen=60)                  # (seq, text)
        self.seq = 0
        self.msg_seq = 0
        self.units = None
        self.tare_v = None    # KB2040 zero (volts), from its status / tare lines
        self.stable = None
        self.port = None
        self._fd = None
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._loop, daemon=True)

    def start(self):
        self._thread.start()

    def shutdown(self):
        self._stop.set()
        self._thread.join(timeout=2)

    # ---- serial port ----
    def _find_port(self):
        if self.port_override:
            return self.port_override if os.path.exists(self.port_override) else None
        for pattern in LOADCELL_PORTS:
            found = sorted(glob.glob(pattern))
            if found:
                return found[0]
        return None

    def _open(self, path):
        import termios
        import tty
        fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            tty.setraw(fd)  # no echo, no line editing; also raises DTR so CircuitPython talks
            attrs = termios.tcgetattr(fd)
            attrs[4] = attrs[5] = termios.B115200
            termios.tcsetattr(fd, termios.TCSANOW, attrs)
        except termios.error:
            pass  # a pty in tests; fine
        return fd

    def send(self, cmd):
        cmd = cmd.strip()
        if not self.SAFE_CMD.match(cmd):
            return False, "command not allowed"
        fd = self._fd
        if fd is None:
            return False, "load cell not connected"
        try:
            os.write(fd, (cmd + "\r\n").encode())
        except OSError as e:
            return False, str(e)
        self._add_message(f"> {cmd}")
        return True, "sent"

    def _loop(self):
        while not self._stop.is_set():
            path = self._find_port()
            if path is None:
                self._stop.wait(1.0)
                continue
            try:
                fd = self._open(path)
            except (OSError, ImportError) as e:
                self._add_message(f"! cannot open {path}: {e}")
                self._stop.wait(2.0)
                continue
            with self.lock:
                self._fd, self.port = fd, path
            self._add_message(f"! connected to {path}")
            self.send("s")  # ask for units
            buf = b""
            try:
                while not self._stop.is_set():
                    ready, _, _ = select.select([fd], [], [], 0.5)
                    if not ready:
                        continue
                    data = os.read(fd, 4096)
                    if not data:
                        raise OSError("device closed")
                    buf += data
                    *lines, buf = buf.split(b"\n")
                    buf = buf[-1024:]
                    for raw in lines:
                        self._handle(raw.decode("utf-8", "replace").strip())
            except OSError as e:
                self._add_message(f"! disconnected ({e})")
            finally:
                with self.lock:
                    self._fd = self.port = None
                try:
                    os.close(fd)
                except OSError:
                    pass
            self._stop.wait(1.0)

    # ---- parsing ----
    def _add_message(self, text):
        with self.lock:
            self.msg_seq += 1
            self.messages.append((self.msg_seq, text))

    def _handle(self, line):
        line = line.strip("\x1b").strip()
        if not line:
            return
        m = self.SAMPLE.match(line)
        if m:
            with self.lock:
                self.seq += 1
                self.samples.append((self.seq, time.monotonic(), float(m.group(1)), float(m.group(2))))
            return
        text = line[1:].strip() if line.startswith("#") else line
        tv = re.search(r"tare\s*=\s*(-?[\d.]+)", text)
        if tv:
            with self.lock:
                self.tare_v = float(tv.group(1))
        if text.startswith("status:"):
            u = re.search(r"units=(\w+)", text)
            with self.lock:
                self.units = u.group(1) if u else self.units
                if self.units == "mV":
                    self.stable = None
        elif text.startswith("stable:"):
            g = re.search(r"(-?[\d.]+)", text)
            if g:
                with self.lock:
                    self.stable = float(g.group(1))
        elif text.startswith(("single-point calibration", "using ")):
            with self.lock:
                self.units = "g"
        self._add_message(text)

    def samples_since(self, t0):
        """(raw, filtered) pairs received at or after time.monotonic() == t0."""
        with self.lock:
            return [(r, f) for _, t, r, f in self.samples if t >= t0]

    def snapshot(self, since=0, msince=0):
        now = time.monotonic()
        with self.lock:
            return {
                "connected": self._fd is not None,
                "port": self.port,
                "units": self.units,
                "stable": self.stable,
                "seq": self.seq,
                "msg_seq": self.msg_seq,
                # t = seconds ago (<= 0), so the browser needs no clock sync
                "samples": [[s, round(t - now, 3), r, f] for s, t, r, f in self.samples
                            if s > since and now - t <= LOAD_HISTORY_S],
                "messages": [[s, m] for s, m in self.messages if s > msince],
            }


# --------------------------------------------------------------------------
# Calibration / noise trials -> CSV
# --------------------------------------------------------------------------
TRIALS_CSV = os.path.join(os.path.dirname(os.path.abspath(__file__)), "trials.csv")
TRIAL_FIELDS = ["time", "trial", "ref_g", "note", "units", "n", "mean_raw", "sd_raw", "mean_filt", "sd_filt",
                "min_raw", "max_raw", "tare_v", "drive_max_pct", "lift_max_pct", "secs"]


class TrialLog:
    """Records a few seconds of load cell readings per trial and appends one CSV row."""

    NOTE_OK = re.compile(r"[^\w .%+\-/]")

    def __init__(self, robot, loadcell, path=TRIALS_CSV):
        self.robot, self.loadcell, self.path = robot, loadcell, path
        self.lock = threading.Lock()   # one trial at a time
        self.count = self._existing_rows()

    def _existing_rows(self):
        try:
            with open(self.path) as f:
                return max(0, sum(1 for _ in f) - 1)
        except OSError:
            return 0

    def record(self, ref_g, secs, note=""):
        import csv
        import statistics
        note = self.NOTE_OK.sub("", note)[:40].strip()
        if not self.lock.acquire(blocking=False):
            return None, "a trial is already recording"
        try:
            if self.loadcell.snapshot(10**12, 10**12)["connected"] is False:
                return None, "load cell not connected"
            t0 = time.monotonic()
            drive_max = lift_max = 0
            while time.monotonic() - t0 < secs:   # watch the motors during the window
                st = self.robot.status()
                drive_max = max(drive_max, abs(st["drive"]["output"]))
                lift_max = max(lift_max, abs(st["lift"]["output"]))
                time.sleep(0.05)
            pts = self.loadcell.samples_since(t0)
            if len(pts) < 5:
                return None, f"only {len(pts)} readings arrived - is the KB2040 streaming?"
            raw = [r for r, _ in pts]
            filt = [f for _, f in pts]
            snap = self.loadcell.snapshot(10**12, 10**12)
            self.count += 1
            row = {
                "time": time.strftime("%Y-%m-%d %H:%M:%S"), "trial": self.count, "ref_g": ref_g, "note": note,
                "units": snap["units"] or "?", "n": len(pts),
                "mean_raw": round(statistics.fmean(raw), 3), "sd_raw": round(statistics.pstdev(raw), 3),
                "mean_filt": round(statistics.fmean(filt), 3), "sd_filt": round(statistics.pstdev(filt), 3),
                "min_raw": min(raw), "max_raw": max(raw),
                "tare_v": self.loadcell.tare_v if self.loadcell.tare_v is not None else "",
                "drive_max_pct": drive_max, "lift_max_pct": lift_max, "secs": secs,
            }
            new_file = not os.path.exists(self.path) or os.path.getsize(self.path) == 0
            with open(self.path, "a", newline="") as f:
                w = csv.DictWriter(f, fieldnames=TRIAL_FIELDS)
                if new_file:
                    w.writeheader()
                w.writerow(row)
            motor = f", drive {drive_max}%" if drive_max else ""
            motor += f", lift {lift_max}%" if lift_max else ""
            self.loadcell._add_message(
                f"trial {row['trial']}: ref {ref_g:g} g -> {row['mean_filt']:.1f} {row['units']}"
                f" (sd {row['sd_raw']:.1f}, n={row['n']}{motor}){' [' + note + ']' if note else ''}")
            return row, None
        finally:
            self.lock.release()

    def clear(self):
        """Start the trial log over.  The old file is kept as trials_previous.csv
        (replacing any earlier one) so one mistaken clear can be undone."""
        if not self.lock.acquire(blocking=False):
            return None, "a trial is recording - try again when it finishes"
        try:
            n = self.count
            if os.path.exists(self.path):
                os.replace(self.path, os.path.join(os.path.dirname(self.path), "trials_previous.csv"))
            self.count = 0
            self.loadcell._add_message(f"trial data cleared ({n} trials; old copy kept as trials_previous.csv)")
            return n, None
        finally:
            self.lock.release()

    def csv_bytes(self):
        try:
            with open(self.path, "rb") as f:
                return f.read()
        except OSError:
            return (",".join(TRIAL_FIELDS) + "\n").encode()

    def fit_report(self):
        import csv
        import math
        import statistics

        with self.lock:
            try:
                with open(self.path, newline="") as f:
                    saved = list(csv.DictReader(f))
            except OSError:
                saved = []

        points = []
        meta = []         # trial number + time for each point, same order as points
        ignored = 0
        for row in saved:
            try:
                if row["units"] != "mV" or float(row["drive_max_pct"]) or float(row["lift_max_pct"]):
                    ignored += 1
                    continue
                points.append((float(row["mean_filt"]) / 1000.0, float(row["ref_g"])))
                meta.append((int(row["trial"]), row.get("time", "")))
            except (KeyError, TypeError, ValueError):
                ignored += 1

        levels = sorted(set(y for _, y in points))
        class_refs = [item["reference_g"] for item in WEIGHT_CLASSES]
        classification = {
            "classes": WEIGHT_CLASSES,
            "thresholds_g": [(a + b) / 2 for a, b in zip(class_refs, class_refs[1:])],
            "missing_g": [g for g in class_refs if g not in levels],
        }
        classification["ready"] = not classification["missing_g"]
        if len(points) < 3 or len(levels) < 3:
            return {
                "ok": False,
                "error": "Record at least 3 different reference weights with the motors stopped.",
                "n": len(points),
                "levels": levels,
                "ignored": ignored,
                "classification": classification,
            }

        def fit(data):
            s2 = sum(x * x for x, _ in data)
            s3 = sum(x ** 3 for x, _ in data)
            s4 = sum(x ** 4 for x, _ in data)
            t1 = sum(x * y for x, y in data)
            t2 = sum(x * x * y for x, y in data)
            det = s2 * s4 - s3 * s3
            scale = max(abs(s2 * s4), abs(s3 * s3), 1e-30)
            if abs(det) <= 1e-12 * scale:
                return None
            return ((t1 * s4 - t2 * s3) / det,
                    (s2 * t2 - s3 * t1) / det)

        coefficients = fit(points)
        if coefficients is None:
            return {
                "ok": False,
                "error": "The load-cell readings do not vary enough to fit a stable quadratic.",
                "n": len(points),
                "levels": levels,
                "ignored": ignored,
                "classification": classification,
            }

        def zero_cutoff(data):
            """0 g cutoff: halfway between the 0 g readings and the next-lightest
            weight's readings.  Anything on the 0 g side of it is shown as 0 g, so
            noise around an empty scale can't swing the curve to +/-100 g."""
            empty = [x for x, y in data if y == 0]
            loaded = sorted(y for _, y in data if y > 0)
            if not empty or not loaded:
                return None
            nxt = [x for x, y in data if y == loaded[0]]
            zero_v, next_v = statistics.fmean(empty), statistics.fmean(nxt)
            if zero_v == next_v:
                return None
            return {"cutoff_v": (zero_v + next_v) / 2, "zero_below": next_v > zero_v,
                    "zero_mean_v": zero_v, "next_g": loaded[0], "next_mean_v": next_v}

        def make_predict(coef, zero):
            ca, cb = coef

            def predict(x):
                if zero and (x <= zero["cutoff_v"] if zero["zero_below"] else x >= zero["cutoff_v"]):
                    return 0.0
                return max(0.0, ca * x + cb * x * x)   # a weight can't be negative
            return predict

        a, b = coefficients
        zero = zero_cutoff(points)
        predict = make_predict(coefficients, zero)

        fitted = [(y, predict(x)) for x, y in points]
        residuals = [pred - actual for actual, pred in fitted]
        mse = statistics.fmean(e * e for e in residuals)
        mean_y = statistics.fmean(y for _, y in points)
        sst = sum((y - mean_y) ** 2 for _, y in points)
        r2 = 1.0 - sum(e * e for e in residuals) / sst if sst else None

        cv_errors = []
        for i, (x, y) in enumerate(points):
            rest = points[:i] + points[i + 1:]
            fold = fit(rest)
            if fold is None:
                cv_errors = []
                break
            cv_errors.append(make_predict(fold, zero_cutoff(rest))(x) - y)

        # Snapped weight: 0 g or one of the class weights, whichever's average
        # reading is nearest.  The cutoffs are the midpoints between neighbouring
        # averages (the 0 g cutoff is the same idea).  Checked leave-one-out.
        snap_refs = [0.0] + class_refs

        def snap_model(data):
            means = []
            for g in snap_refs:
                xs = [x for x, y in data if y == g]
                if xs:
                    means.append((statistics.fmean(xs), g))
            means.sort()
            return means

        def snap(means, x):
            return min(means, key=lambda m: abs(m[0] - x))[1]

        snap_means = snap_model(points)
        snap_tests = {}                    # reference g -> [right, tried]
        for i, (x, y) in enumerate(points):
            if y not in snap_refs:
                continue
            means = snap_model(points[:i] + points[i + 1:])
            if len(means) < 2:
                continue
            t = snap_tests.setdefault(y, [0, 0])
            t[0] += snap(means, x) == y
            t[1] += 1
        tried = sum(t[1] for t in snap_tests.values())
        snapping = {
            "levels": [{"reference_g": g, "mean_mv": v * 1000.0} for v, g in snap_means],
            "cutoffs": [{"cutoff_mv": (v1 + v2) * 500.0, "below_g": g1, "above_g": g2}
                        for (v1, g1), (v2, g2) in zip(snap_means, snap_means[1:])],
            "accuracy": (sum(t[0] for t in snap_tests.values()) / tried) if tried else None,
            "accuracy_by_g": {f"{g:g}": t[0] / t[1] for g, t in snap_tests.items()},  # "0", "200", ...
        }

        groups = []
        for level in levels:
            predictions = [pred for actual, pred in fitted if actual == level]
            readings = [x * 1000.0 for x, y in points if y == level]
            errors = [pred - level for pred in predictions]
            groups.append({
                "reference_g": level,
                "n": len(predictions),
                "reading_mean_mv": statistics.fmean(readings),
                "reading_sd_mv": statistics.pstdev(readings),
                "predicted_mean_g": statistics.fmean(predictions),
                "bias_g": statistics.fmean(errors),
                "error_sd_g": statistics.pstdev(errors),
            })

        # Can the reading tell neighbouring weights apart?  For each pair of
        # adjacent reference weights: the gap between their mean readings, in
        # units of the scatter between repeat trials at the same weight.
        # A usable load cell has every gap positive and many scatters wide.
        def scatter(level):
            return [x * 1000.0 - g["reading_mean_mv"] for g in groups if g["reference_g"] == level
                    for x, y in points if y == level]
        within = [e for g in groups for e in scatter(g["reference_g"])]
        noise = math.sqrt(statistics.fmean(e * e for e in within)) if within else 0.0
        pairs = []
        for lo_g, hi_g in zip(groups, groups[1:]):
            pooled = scatter(lo_g["reference_g"]) + scatter(hi_g["reference_g"])
            sd = math.sqrt(statistics.fmean(e * e for e in pooled)) if pooled else 0.0
            gap = hi_g["reading_mean_mv"] - lo_g["reading_mean_mv"]
            pairs.append({"from_g": lo_g["reference_g"], "to_g": hi_g["reference_g"],
                          "gap_mv": gap, "scatter_mv": sd,
                          "separation": gap / sd if sd > 0 else None})
        rated = [p for p in pairs if p["separation"] is not None]
        sensitivity = {
            "noise_mv": noise,
            "pairs": pairs,
            "worst": min(rated, key=lambda p: p["separation"]) if rated else None,
        }

        return {
            "ok": True,
            "model": "weight_g = a * volts + b * volts^2",
            "n": len(points),
            "levels": levels,
            "ignored": ignored,
            "classification": classification,
            "coefficients": {"a": a, "b": b},
            # readings on the 0 g side of cutoff_mv are shown as 0 g (see zero_cutoff)
            "zero": None if zero is None else {
                "cutoff_mv": zero["cutoff_v"] * 1000.0, "zero_below": zero["zero_below"],
                "zero_mean_mv": zero["zero_mean_v"] * 1000.0,
                "next_g": zero["next_g"], "next_mean_mv": zero["next_mean_v"] * 1000.0,
            },
            "snap": snapping,
            "saved_cal": f"SAVED_CAL = ({a:.4f}, {b:.4f})",
            "metrics": {
                "loss_mse_g2": mse,
                "rmse_g": math.sqrt(mse),
                "mae_g": statistics.fmean(abs(e) for e in residuals),
                "max_error_g": max(abs(e) for e in residuals),
                "r2": r2,
                "loocv_rmse_g": (
                    math.sqrt(statistics.fmean(e * e for e in cv_errors))
                    if cv_errors else None
                ),
            },
            "groups": groups,
            "sensitivity": sensitivity,
            "points": [
                {"trial": trial, "time": when, "reference_g": actual, "reading_mv": x * 1000.0,
                 "predicted_g": pred, "error_g": pred - actual}
                for (x, _), (actual, pred), (trial, when) in zip(points, fitted, meta)
            ],
        }


# --------------------------------------------------------------------------
# Web page
# --------------------------------------------------------------------------
PAGE = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, user-scalable=no">
<title>Rail Robot</title>
<style>
  * { box-sizing: border-box; }
  html, body { height: 100%; margin: 0; overflow: hidden; }
  body { font-family: system-ui, sans-serif; background: #15181d; color: #e8e8e8;
         user-select: none; -webkit-user-select: none; touch-action: manipulation; }
  main { height: 100vh; height: 100dvh; display: grid; gap: 10px; padding: 10px;
         grid-template-columns: minmax(300px, 380px) 1fr; grid-template-rows: auto 1fr; }
  header { grid-column: 1 / -1; display: flex; align-items: baseline; gap: 14px; flex-wrap: wrap; }
  h1 { font-size: 1.15rem; margin: 0; }
  .muted { color: #8a94a0; font-size: .85rem; }
  .ok { color: #5ad47a; font-weight: 600; } .bad { color: #ff5c5c; font-weight: 600; }
  .col { display: flex; flex-direction: column; gap: 10px; min-height: 0; }
  .card { background: #20252c; border-radius: 10px; padding: 10px 12px; }
  .title { display: flex; justify-content: space-between; align-items: baseline; margin-bottom: 8px;
           font-size: .85rem; font-weight: 700; letter-spacing: .04em; color: #aab4c0; }
  .title b { color: #e8e8e8; font-variant-numeric: tabular-nums; }
  .row { display: flex; gap: 8px; }
  button { font: inherit; border: 0; color: #fff; cursor: pointer; }
  button.hold { flex: 1; height: clamp(52px, 11vh, 96px); font-size: 1.25rem; font-weight: 700;
                border-radius: 10px; background: #3a4a5e; touch-action: none; }
  button.hold.active { background: #2f8f4e; }
  .meter { height: 6px; background: #333a44; border-radius: 3px; margin-top: 8px; position: relative; }
  .meter > div { position: absolute; top: 0; bottom: 0; left: 50%; background: #4fa3ff; border-radius: 3px; }
  label { display: flex; align-items: center; gap: 8px; margin-top: 6px; font-size: .85rem; color: #aab4c0; }
  label span { width: 3.2em; text-align: right; font-variant-numeric: tabular-nums; color: #e8e8e8; }
  input[type=range] { flex: 1; }
  #stop { flex: 1; min-height: 56px; max-height: 140px; border-radius: 10px; background: #c62828;
          font-size: 1.6rem; font-weight: 800; letter-spacing: .08em; }
  #stop:active { background: #e53935; }
  .load { display: flex; flex-direction: column; min-height: 0; }
  .readout { display: flex; align-items: baseline; gap: 10px; flex-wrap: wrap; }
  .big { font-size: 2rem; font-weight: 700; font-variant-numeric: tabular-nums; line-height: 1; }
  .legend { margin-left: auto; }
  .legend i { display: inline-block; width: 14px; height: 3px; vertical-align: middle; margin: 0 4px 0 10px; }
  .plot { flex: 1; min-height: 110px; position: relative; margin-top: 8px; }
  #loadPlot { position: absolute; inset: 0; width: 100%; height: 100%; background: #181c22; border-radius: 8px; }
  .tools { display: flex; flex-wrap: wrap; gap: 6px; margin-top: 8px; align-items: center; }
  .tools input.note { width: 150px; }
  .tools a { color: #4fa3ff; }
  #trialBtn { background: #2f6f9e; }
  #trialBtn:disabled { background: #555; cursor: wait; }
  .tools #clearBtn { background: #5a2a2a; }
  .tools #clearBtn:hover { background: #8a3030; }
  /* predicted weight, overlaid on the graph's top-right corner */
  .pred { position: absolute; top: 8px; right: 10px; padding: 6px 10px; border-radius: 8px; text-align: right;
          background: rgba(21, 24, 29, .85); border: 1px solid #2f3742; pointer-events: none; line-height: 1.1;
          max-width: 60%; }
  .pred-k { font-size: .68rem; font-weight: 700; letter-spacing: .06em; color: #8a94a0; }
  .pred-g { font-size: 1.7rem; font-weight: 700; color: #8fd3ff; font-variant-numeric: tabular-nums; }
  .pred-g small { font-size: .9rem; color: #aab4c0; margin-left: 2px; }
  .pred-i { font-size: .75rem; color: #aab4c0; margin-top: 2px; }
  .pred.low .pred-i { color: #fbb315; }
  .pred-x { font-size: .78rem; color: #c8d0d8; margin-top: 3px; padding-top: 3px; border-top: 1px solid #2f3742;
            font-variant-numeric: tabular-nums; }
  .pred-x:empty { display: none; }
  .tools button { height: 34px; padding: 0 12px; border-radius: 8px; background: #3a4a5e; font-weight: 600; font-size: .9rem; }
  .tools input { width: 84px; height: 34px; border-radius: 8px; border: 1px solid #3a4a5e; background: #15181d;
                 color: #fff; padding: 0 8px; font: inherit; font-size: .9rem; }
  #loadLog { height: 4.6em; margin-top: 8px; overflow-y: auto; font: 12px/1.15 ui-monospace, Consolas, monospace;
             background: #15181d; border-radius: 8px; padding: 4px 8px; color: #c8d0d8; white-space: pre-wrap; user-select: text; }
  /* phone / narrow window: one column, everything a bit smaller */
  @media (max-width: 720px) {
    main { grid-template-columns: 1fr; grid-template-rows: auto auto 1fr; gap: 8px; padding: 8px; }
    button.hold { height: clamp(44px, 8vh, 64px); font-size: 1.05rem; }
    #stop { flex: none; height: 48px; min-height: 0; font-size: 1.3rem; }
    .card { padding: 8px 10px; }
    .big { font-size: 1.6rem; }
    .plot { min-height: 60px; }
    .tools { flex-wrap: nowrap; gap: 5px; }
    .tools button { padding: 0 8px; font-size: .8rem; flex: none; }
    .tools input { width: 0; flex: 1; min-width: 56px; font-size: .8rem; }
    .tools input.note { width: 0; min-width: 70px; }
    #loadLog { height: 3.5em; }
    .pred { top: 5px; right: 6px; padding: 4px 7px; }
    .pred-g { font-size: 1.25rem; }
  }
  /* very small phones: drop the extras so the controls and graph still fit */
  @media (max-width: 360px) { .wd { display: none; } }
  @media (max-width: 720px) and (max-height: 620px) {
    #loadLog { display: none; }
    .title { margin-bottom: 4px; }
    label { margin-top: 2px; }
    .meter { margin-top: 5px; }
  }
</style>
</head>
<body>
<main>
  <header>
    <h1>Rail Robot</h1>
    <span class="muted">Link <span id="conn" class="bad">connecting...</span></span>
    <span class="muted wd">watchdog trips <span id="trips">0</span></span>
  </header>

  <div class="col">
    <div class="card">
      <div class="title">DRIVE <b><span id="driveOut">0</span>%</b></div>
      <div class="row">
        <button class="hold" data-motor="drive" data-dir="-1">&#9664; Back</button>
        <button class="hold" data-motor="drive" data-dir="1">Forward &#9654;</button>
      </div>
      <div class="meter"><div id="driveBar"></div></div>
      <label>Speed <input id="driveSpeed" type="range" min="10" max="100" value="60"><span><span id="driveSpeedVal">60</span>%</span></label>
    </div>

    <div class="card">
      <div class="title">LIFT <b><span id="liftOut">0</span>%</b></div>
      <div class="row">
        <button class="hold" data-motor="lift" data-dir="1">&#9650; Up</button>
        <button class="hold" data-motor="lift" data-dir="-1">&#9660; Down</button>
      </div>
      <div class="meter"><div id="liftBar"></div></div>
      <label>Speed <input id="liftSpeed" type="range" min="10" max="100" value="50"><span><span id="liftSpeedVal">50</span>%</span></label>
    </div>

    <button id="stop">STOP</button>
  </div>

  <div class="card load">
    <div class="title">LOAD CELL <span id="loadConn" class="bad">not connected</span></div>
    <div class="readout">
      <span class="big" id="loadNow">--</span><span class="muted" id="loadUnits"></span>
      <span class="muted">stable <b id="loadStable">--</b></span>
      <span class="muted legend"><i style="background:#5b6573"></i>raw<i style="background:#4fa3ff"></i>filtered</span>
    </div>
    <div class="plot">
      <canvas id="loadPlot"></canvas>
      <div id="predBox" class="pred">
        <div class="pred-k">PREDICTED WEIGHT</div>
        <div class="pred-g"><span id="predG">--</span><small>g</small></div>
        <div class="pred-i" id="predInfo">model not ready</div>
        <div class="pred-x" id="predExact"></div>
      </div>
    </div>
    <div class="tools">
      <button data-cmd="t">Tare</button>
      <input id="calGrams" type="number" min="1" step="any" placeholder="grams">
      <button id="calBtn">Calibrate</button>
      <button data-cmd="s">Status</button>
      <button data-cmd="v">Volts</button>
    </div>
    <div class="tools trial">
      <span class="muted">Trial</span>
      <input id="trialRef" type="number" min="0" step="any" placeholder="ref g">
      <input id="trialNote" type="text" maxlength="40" placeholder="note (optional)" class="note">
      <button id="trialBtn">Record 3 s</button>
      <span class="muted">n=<b id="trialCount">0</b></span>
      <a href="/trials.csv" class="muted">CSV</a>
      <button id="clearBtn">Clear data</button>
      <a href="/fit" target="_blank">Model page</a>
    </div>
    <div id="loadLog"></div>
  </div>
</main>
<script>
const HEARTBEAT_MS = __HEARTBEAT_MS__;
const held = { drive: 0, lift: 0 };
const timers = {};
const $ = id => document.getElementById(id);

function setConn(ok, text) {
  $("conn").textContent = text;
  $("conn").className = ok ? "ok" : "bad";
}

function showStatus(s) {
  for (const m of ["drive", "lift"]) {
    const out = s[m].output;
    $(m + "Out").textContent = out;
    const bar = $(m + "Bar");
    bar.style.width = Math.abs(out) / 2 + "%";
    bar.style.left = out >= 0 ? "50%" : (50 - Math.abs(out) / 2) + "%";
  }
  $("trips").textContent = s.watchdog_trips;
}

// Session id + sequence number let the Pi ignore requests that arrive late.
const SID = Math.random().toString(36).slice(2, 10);
let seq = 0;

function post(url) {
  url += (url.includes("?") ? "&" : "?") + `sid=${SID}&seq=${++seq}`;
  return fetch(url, { method: "POST", cache: "no-store" })
    .then(r => { if (!r.ok) throw new Error(r.status); return r.json(); })
    .then(showStatus)
    .catch(() => setConn(false, "NO CONNECTION"));
}

function send(motor) {
  const pct = held[motor] * Number($(motor + "Speed").value);
  post(`/api/${motor}?v=${pct}`);
}

function setHeld(motor, dir) {
  if (held[motor] === dir) return;
  held[motor] = dir;
  clearInterval(timers[motor]);
  send(motor);
  if (dir !== 0) timers[motor] = setInterval(() => send(motor), HEARTBEAT_MS);
  document.querySelectorAll(`button.hold[data-motor="${motor}"]`).forEach(b =>
    b.classList.toggle("active", Number(b.dataset.dir) === dir));
}

function release(motor, dir) {
  if (held[motor] === dir) setHeld(motor, 0);
}

function stopAll() {
  for (const m of ["drive", "lift"]) {
    clearInterval(timers[m]);
    held[m] = 0;
  }
  document.querySelectorAll("button.hold").forEach(b => b.classList.remove("active"));
  post("/api/stop");
}

// ---- touch / mouse ----
document.querySelectorAll("button.hold").forEach(b => {
  const motor = b.dataset.motor, dir = Number(b.dataset.dir);
  b.addEventListener("pointerdown", e => { b.setPointerCapture(e.pointerId); setHeld(motor, dir); });
  for (const ev of ["pointerup", "pointercancel", "lostpointercapture"])
    b.addEventListener(ev, () => release(motor, dir));
  b.addEventListener("contextmenu", e => e.preventDefault());
});
$("stop").addEventListener("click", stopAll);
for (const m of ["drive", "lift"])
  $(m + "Speed").addEventListener("input", e => { $(m + "SpeedVal").textContent = e.target.value; });

// ---- keyboard ----
const KEYS = {
  ArrowRight: ["drive", 1], d: ["drive", 1], ArrowLeft: ["drive", -1], a: ["drive", -1],
  ArrowUp: ["lift", 1], w: ["lift", 1], ArrowDown: ["lift", -1], s: ["lift", -1],
};
const typing = e => e.target instanceof HTMLInputElement && e.target.type !== "range";
document.addEventListener("keydown", e => {
  if (e.key === "Escape") { e.preventDefault(); stopAll(); if (typing(e)) e.target.blur(); return; }
  if (typing(e)) {  // typing in a field, not driving
    if (e.key === "Enter") (e.target.id.startsWith("trial") ? $("trialBtn") : $("calBtn")).click();
    return;
  }
  if (e.key === " ") { e.preventDefault(); stopAll(); return; }
  const k = KEYS[e.key.length === 1 ? e.key.toLowerCase() : e.key];
  if (!k) return;
  e.preventDefault();
  if (!e.repeat) setHeld(k[0], k[1]);
});
document.addEventListener("keyup", e => {
  if (typing(e)) return;
  if (e.key === " ") e.preventDefault();  // Space is STOP only: never also "click" a focused button
  const k = KEYS[e.key.length === 1 ? e.key.toLowerCase() : e.key];
  if (k) release(k[0], k[1]);
});
// a clicked button keeps keyboard focus; drop it so later keys can't re-trigger it
document.addEventListener("click", e => { if (e.target instanceof HTMLButtonElement) e.target.blur(); });

// Losing focus means we will never see the key-up / pointer-up: stop.
window.addEventListener("blur", stopAll);
document.addEventListener("visibilitychange", () => { if (document.hidden) stopAll(); });

// ---- load cell ----
const LOAD_WINDOW_S = __LOAD_WINDOW_S__;
const load = { samples: [], since: 0, msince: 0, units: null, lastFetch: 0 };
const weighing = { fit: null, trialCount: null, loading: false, message: "" };

function loadCmd(c) {
  fetch(`/api/load/cmd?c=${encodeURIComponent(c)}`, { method: "POST", cache: "no-store" })
    .then(r => r.json()).then(j => { if (!j.ok) logLine("! " + j.error); })
    .catch(() => logLine("! no connection to Pi"));
}
document.querySelectorAll("button[data-cmd]").forEach(b =>
  b.addEventListener("click", () => loadCmd(b.dataset.cmd)));
$("calBtn").addEventListener("click", () => {
  const g = Number($("calGrams").value);
  if (!(g > 0)) { logLine("! enter the known weight in grams first"); return; }
  loadCmd("c " + g);
});

$("trialBtn").addEventListener("click", () => {
  const ref = $("trialRef").value.trim();
  if (ref === "" || !(Number(ref) >= 0)) { logLine("! enter the reference weight in grams (spring scale reading)"); return; }
  const b = $("trialBtn");
  b.disabled = true; b.textContent = "Recording...";
  const q = `ref=${encodeURIComponent(ref)}&secs=3&note=${encodeURIComponent($("trialNote").value)}`;
  fetch(`/api/trial?${q}`, { method: "POST", cache: "no-store" })
    .then(r => r.json()).then(j => { if (!j.ok) logLine("! trial: " + j.error); })
    .catch(() => logLine("! no connection to Pi"))
    .finally(() => { b.disabled = false; b.textContent = "Record 3 s"; });
});

$("clearBtn").addEventListener("click", () => {
  const n = Number($("trialCount").textContent) || 0;
  if (!confirm(`Delete all ${n} recorded trials and start the model over?\n\n` +
               "(The Pi keeps the old file as trials_previous.csv until the next clear.)")) return;
  fetch("/api/trials/clear", { method: "POST", cache: "no-store" })
    .then(r => r.json()).then(j => { if (!j.ok) logLine("! clear: " + j.error); })
    .catch(() => logLine("! no connection to Pi"));
});

function setPrediction(grams, info, low, exact) {
  $("predG").textContent = grams;
  $("predInfo").textContent = info;
  $("predExact").textContent = exact || "";
  $("predBox").classList.toggle("low", !!low);
}

// Snapped weight: 0 g or a class weight, whichever's average trial reading is
// nearest (cutoffs halfway between neighbours, worked out on the Pi).
function snapGrams(fit, mv) {
  const lv = fit.snap && fit.snap.levels;
  if (!lv || !lv.length) return null;
  return lv.reduce((best, l) => Math.abs(l.mean_mv - mv) < Math.abs(best.mean_mv - mv) ? l : best).reference_g;
}
function classLabel(fit, g) {
  if (g === 0) return "no load";
  const c = fit.classification.classes.find(c => c.reference_g === g);
  return c ? c.label : "";
}

// Same rule as fit_report() on the Pi: on the 0 g side of the cutoff -> 0 g,
// otherwise the quadratic, never below 0 g.
function predictGrams(fit, mv) {
  const z = fit.zero;
  if (z && (z.zero_below ? mv <= z.cutoff_mv : mv >= z.cutoff_mv)) return 0;
  const V = mv / 1000;
  return Math.max(0, fit.coefficients.a * V + fit.coefficients.b * V * V);
}

const PREDICT_AVG_S = 1.0;   // average this much of the filtered reading before predicting
function updateWeightPrediction(last) {
  if (!last) { setPrediction("--", "no load cell reading"); return; }
  if (!weighing.fit) return;
  const fit = weighing.fit;
  const recent = load.samples.filter(s => s[0] >= last[0] - PREDICT_AVG_S);
  const value = recent.reduce((sum, s) => sum + s[2], 0) / recent.length;
  const exact = load.units === "g" ? Math.max(0, value) : predictGrams(fit, value);
  const rmse = fit.metrics.loocv_rmse_g;
  const exactText = `exact ${exact.toFixed(0)} g` + (rmse === null ? "" : ` (±${rmse.toFixed(0)})`);
  let snapped;
  if (load.units === "g") {      // KB2040 already calibrated: snap the grams themselves
    const refs = [0, ...fit.classification.classes.map(c => c.reference_g)];
    snapped = refs.reduce((b, g) => Math.abs(g - exact) < Math.abs(b - exact) ? g : b);
  } else {
    snapped = snapGrams(fit, value);
  }
  if (snapped === null) { setPrediction(exact.toFixed(0), "", rmse === null || rmse >= 200); return; }
  const acc = fit.snap && fit.snap.accuracy;
  const sure = load.units === "g" || (acc !== null && acc !== undefined && acc >= 0.9);
  const info = classLabel(fit, snapped) +
    (load.units === "g" || acc === null || acc === undefined ? "" : ` · right ${Math.round(acc * 100)}% in tests`);
  setPrediction(String(snapped), info, !sure, exactText);
}

function refreshWeightModel(trialCount) {
  if (weighing.loading || trialCount === weighing.trialCount) return;
  weighing.loading = true;
  weighing.trialCount = trialCount;
  setPrediction("--", "fitting model...");
  fetch("/api/fit", { cache: "no-store" })
    .then(r => r.json())
    .then(fit => {
      if (!fit.ok) throw new Error(fit.error);
      if (!fit.classification.ready)
        throw new Error(`need ${fit.classification.missing_g.join(", ")} g trials`);
      weighing.fit = fit;
      const message = `live prediction ready: validation RMSE ${fit.metrics.loocv_rmse_g?.toFixed(1) ?? "--"} g`;
      if (message !== weighing.message) logLine(message);
      weighing.message = message;
      setPrediction("--", "waiting for a reading");
    })
    .catch(error => {
      weighing.fit = null;
      const message = "prediction model: " + error.message;
      if (message !== weighing.message) logLine("! " + message);
      weighing.message = message;
      setPrediction("--", "model not ready: " + error.message, true);
    })
    .finally(() => { weighing.loading = false; });
}

function resetWeightModel() {
  if (weighing.loading) {
    return;
  }
  weighing.fit = null;
  weighing.trialCount = null;
}

function logLine(text) {
  const log = $("loadLog");
  const atBottom = log.scrollTop + log.clientHeight >= log.scrollHeight - 4;
  log.textContent += (log.textContent ? "\n" : "") + text;
  const lines = log.textContent.split("\n");
  if (lines.length > 200) log.textContent = lines.slice(-200).join("\n");
  if (atBottom) log.scrollTop = log.scrollHeight;
}

function pollLoad() {
  fetch(`/api/load?since=${load.since}&msince=${load.msince}`, { cache: "no-store" })
    .then(r => r.json())
    .then(d => {
      const now = performance.now() / 1000;
      // the Pi restarted: its counters went back, so start over
      if (d.seq < load.since || d.msg_seq < load.msince) {
        load.samples = []; load.since = 0; load.msince = 0; resetWeightModel(); return;
      }
      for (const [seq, ago, raw, filt] of d.samples) load.samples.push([now + ago, raw, filt]);
      if (d.samples.length) load.since = d.samples[d.samples.length - 1][0];
      for (const [mseq, text] of d.messages) logLine(text);
      if (d.messages.length) load.msince = d.messages[d.messages.length - 1][0];
      load.samples = load.samples.filter(s => s[0] >= now - LOAD_WINDOW_S);
      load.units = d.units;
      $("trialCount").textContent = d.trials;
      $("loadConn").textContent = d.connected ? "connected" : "not connected";
      $("loadConn").className = d.connected ? "ok" : "bad";
      const last = load.samples[load.samples.length - 1];
      $("loadNow").textContent = last ? last[2].toFixed(1) : "--";
      $("loadUnits").textContent = d.units === "mV" ? "mV (not calibrated)" : (d.units || "");
      $("loadStable").textContent = d.stable === null ? "--" : d.stable.toFixed(1) + " g";
      refreshWeightModel(d.trials);
      updateWeightPrediction(last);
    })
    .catch(() => {})
    .finally(() => setTimeout(pollLoad, 250));
}
pollLoad();

function drawLoad() {
  const cv = $("loadPlot"), dpr = window.devicePixelRatio || 1;
  const w = cv.clientWidth, h = cv.clientHeight;
  if (cv.width !== w * dpr || cv.height !== h * dpr) { cv.width = w * dpr; cv.height = h * dpr; }
  const ctx = cv.getContext("2d");
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, w, h);
  const L = 48, R = 8, T = 8, B = 20, pw = w - L - R, ph = h - T - B;
  const now = performance.now() / 1000, pts = load.samples;
  let lo = Infinity, hi = -Infinity;
  for (const [, r, f] of pts) { lo = Math.min(lo, r, f); hi = Math.max(hi, r, f); }
  if (!pts.length) { lo = 0; hi = 1; }
  const minSpan = load.units === "g" ? 20 : 5;            // don't zoom into noise
  if (hi - lo < minSpan) { const c = (hi + lo) / 2; lo = c - minSpan / 2; hi = c + minSpan / 2; }
  // extra room on top so the newest data runs below the predicted-weight overlay
  const pad = (hi - lo) * 0.08; lo -= pad; hi += pad + (hi - lo) * 0.35;
  const X = t => L + pw * (1 - (now - t) / LOAD_WINDOW_S);
  const Y = v => T + ph * (hi - v) / (hi - lo);
  // grid + labels
  ctx.font = "11px system-ui, sans-serif"; ctx.fillStyle = "#8a94a0"; ctx.strokeStyle = "#2a3038"; ctx.lineWidth = 1;
  const step = niceStep((hi - lo) / Math.max(1, Math.min(4, Math.floor(ph / 30))));  // fewer labels on a short graph
  for (let v = Math.ceil(lo / step) * step; v <= hi; v += step) {
    ctx.beginPath(); ctx.moveTo(L, Y(v)); ctx.lineTo(L + pw, Y(v)); ctx.stroke();
    ctx.textAlign = "right"; ctx.textBaseline = "middle"; ctx.fillText(+v.toFixed(3), L - 6, Y(v));
  }
  ctx.textAlign = "center"; ctx.textBaseline = "top";
  for (let s = 0; s <= LOAD_WINDOW_S; s += 5) ctx.fillText(s ? `-${s}s` : "now", L + pw * (1 - s / LOAD_WINDOW_S), T + ph + 5);
  if (load.units) { ctx.textAlign = "left"; ctx.fillText(load.units, 4, T); }
  // lines: raw (thin, grey) then filtered (blue)
  for (const [idx, color, lw] of [[1, "#5b6573", 1], [2, "#4fa3ff", 2]]) {
    ctx.strokeStyle = color; ctx.lineWidth = lw; ctx.beginPath();
    pts.forEach((p, i) => i ? ctx.lineTo(X(p[0]), Y(p[idx])) : ctx.moveTo(X(p[0]), Y(p[idx])));
    ctx.stroke();
  }
  requestAnimationFrame(drawLoad);
}
function niceStep(x) {
  const p = Math.pow(10, Math.floor(Math.log10(x))), n = x / p;
  return (n < 1.5 ? 1 : n < 3.5 ? 2 : n < 7.5 ? 5 : 10) * p;
}
requestAnimationFrame(drawLoad);

// ---- status poll ----
setInterval(() => {
  const t0 = performance.now();
  fetch("/api/status", { cache: "no-store" })
    .then(r => r.json())
    .then(s => { showStatus(s); setConn(true, `connected (${Math.round(performance.now() - t0)} ms)`); })
    .catch(() => setConn(false, "NO CONNECTION"));
}, 400);
</script>
</body>
</html>
"""
PAGE_BYTES = (
    PAGE.replace("__HEARTBEAT_MS__", str(HEARTBEAT_MS))
    .replace("__WATCHDOG_MS__", str(int(WATCHDOG_S * 1000)))
    .replace("__LOAD_WINDOW_S__", str(LOAD_HISTORY_S))
    .encode("utf-8")
)

FIT_PAGE_BYTES = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Load Cell Model</title>
<style>
  * { box-sizing: border-box; }
  body { margin: 0; background: #15181d; color: #e8e8e8; font-family: system-ui, sans-serif; }
  main { max-width: 1150px; margin: auto; padding: 16px; }
  header { display: flex; align-items: baseline; gap: 14px; flex-wrap: wrap; margin-bottom: 14px; }
  h1 { margin: 0; font-size: 1.4rem; } h2 { margin: 0 0 10px; font-size: .95rem; color: #aab4c0; }
  a { color: #4fa3ff; } .muted { color: #8a94a0; }
  button { font: inherit; border: 0; border-radius: 7px; padding: 7px 12px; background: #3a4a5e; color: #fff; cursor: pointer; }
  #reload { margin-left: auto; background: #2f6f9e; }
  .card { background: #20252c; border-radius: 10px; padding: 14px; }
  .verdict { display: flex; gap: 12px; align-items: flex-start; border-radius: 10px; padding: 12px 14px;
             margin-bottom: 14px; background: #20252c; border-left: 5px solid #8a94a0; }
  .verdict .icon { font-weight: 800; font-size: 1.1rem; width: 1.6em; height: 1.6em; border-radius: 50%;
                   display: grid; place-items: center; flex: none; background: #8a94a0; color: #15181d; }
  .verdict b { display: block; margin-bottom: 3px; }
  .verdict.good { border-color: #0aac23; } .verdict.good .icon { background: #0aac23; }
  .verdict.warn { border-color: #fbb315; } .verdict.warn .icon { background: #fbb315; }
  .verdict.bad  { border-color: #dc3c3d; } .verdict.bad  .icon { background: #dc3c3d; color: #fff; }
  .split { display: grid; grid-template-columns: 1fr 300px; gap: 14px; }
  .bar { display: flex; flex-wrap: wrap; gap: 6px; align-items: center; margin-bottom: 8px; }
  .seg button { background: #2a313a; color: #c8d0d8; padding: 6px 10px; font-size: .85rem; }
  .seg button.on { background: #4fa3ff; color: #0e1a28; font-weight: 700; }
  .legend { display: flex; flex-wrap: wrap; gap: 6px; margin: 0 0 8px; }
  .chip { display: inline-flex; align-items: center; gap: 6px; background: #2a313a; color: #e8e8e8;
          padding: 4px 9px; border-radius: 999px; font-size: .8rem; }
  .chip i { width: 10px; height: 10px; border-radius: 50%; display: inline-block; }
  .chip.off { opacity: .4; text-decoration: line-through; }
  .chip.model i { border-radius: 2px; height: 3px; width: 14px; }
  .plotwrap { position: relative; }
  canvas { display: block; width: 100%; height: 380px; background: #181c22; border-radius: 8px; }
  #tip { position: absolute; pointer-events: none; background: #0f1216; border: 1px solid #3a4350; border-radius: 7px;
         padding: 6px 9px; font-size: .8rem; line-height: 1.35; white-space: pre; display: none; z-index: 2; }
  .caption { margin: 8px 0 0; font-size: .82rem; }
  code { display: block; padding: 9px; background: #15181d; border-radius: 7px; color: #8fd3ff;
         overflow-wrap: anywhere; user-select: text; font-size: .82rem; margin-bottom: 8px; white-space: pre-wrap; }
  table { width: 100%; border-collapse: collapse; font-variant-numeric: tabular-nums; font-size: .88rem; }
  th, td { padding: 7px 8px; text-align: right; border-bottom: 1px solid #343b45; }
  th:first-child, td:first-child { text-align: left; }
  th { color: #8a94a0; font-size: .76rem; font-weight: 600; }
  td i { width: 9px; height: 9px; border-radius: 50%; display: inline-block; margin-right: 6px; }
  @media (max-width: 900px) {
    .split { grid-template-columns: 1fr; }
    canvas { height: 300px; }
  }
  @media (max-width: 520px) { main { padding: 10px; } }
</style>
</head>
<body>
<main>
  <header>
    <h1>Load Cell Model</h1>
    <a href="/">&larr; Robot controls</a>
    <a href="/trials.csv">Download CSV</a>
    <button id="reload">Recalculate</button>
  </header>

  <div id="verdict" class="verdict"><span class="icon">&hellip;</span><div><b>Loading trials...</b></div></div>

  <div id="report" hidden>

    <div class="split">
      <div class="card">
        <div class="bar">
          <div class="seg" id="views">
            <button data-view="reading" class="on">Reading vs weight</button>
            <button data-view="pred">Predicted vs actual</button>
            <button data-view="trial">Readings by trial</button>
          </div>
        </div>
        <div class="legend" id="legend"></div>
        <div class="plotwrap"><canvas id="plot"></canvas><div id="tip"></div></div>
        <p class="caption muted" id="caption"></p>
      </div>
      <div class="card">
        <h2>Model</h2>
        <p class="muted" id="summary" style="margin-top:0"></p>
        <code id="formula"></code>
        <p class="muted" style="font-size:.82rem">The robot page uses this exactly, on a 1 s average of the reading.
          The KB2040 line below has only the curve, not the 0 g cutoff: copy it into the KB2040 code only once the
          verdict above is green.</p>
        <code id="savedCal"></code>
      </div>
    </div>

    <div class="card" style="margin-top:14px">
      <h2>By reference weight</h2>
      <div style="overflow-x:auto">
      <table>
        <thead><tr><th>Reference</th><th>Trials</th><th>Mean reading</th><th>Reading scatter</th>
          <th>Mean prediction</th><th>Bias</th><th>Prediction scatter</th><th>Snapped right</th></tr></thead>
        <tbody id="groups"></tbody>
      </table>
      </div>
    </div>
  </div>
</main>
<script>
const $ = id => document.getElementById(id);
const fmt = (v, d = 1) => v === null || v === undefined || !Number.isFinite(v) ? "--" : Number(v).toFixed(d);
// ordinal one-hue ramp (validated on this dark surface): light = heavier
const RAMP = ["#1757ac", "#257de0", "#519ced", "#84b9f3", "#cce3fd"];
const MODEL_COLOR = "#e76624";
const VIEWS = {
  reading: "Each dot is one 3-second trial. With a working load cell the dots rise steeply with weight and each " +
           "weight's dots form a tight cluster well apart from the next. The orange line is the fitted model.",
  pred: "Dots on the dashed line are perfect predictions. The dotted lines are the LIGHT / MEDIUM / HEAVY boundaries.",
  trial: "Readings in the order they were recorded. A steady slide within one weight's block is drift, not weight.",
};
const state = { data: null, view: "reading", hidden: new Set(), hits: [] };

// same rule as the Pi: 0 g side of the cutoff -> 0 g, otherwise the quadratic, never below 0 g
function predictGrams(d, mv) {
  const z = d.zero;
  if (z && (z.zero_below ? mv <= z.cutoff_mv : mv >= z.cutoff_mv)) return 0;
  const V = mv / 1000;
  return Math.max(0, d.coefficients.a * V + d.coefficients.b * V * V);
}

function colorFor(level) {
  const lv = state.data.levels, n = lv.length, r = lv.indexOf(level);
  return RAMP[n <= 1 ? 4 : Math.round(r * 4 / (n - 1))];
}

function verdict(d) {
  const v = $("verdict"), rmse = d.metrics.loocv_rmse_g, s = d.sensitivity;
  const gap = d.classification.thresholds_g.length ? d.classification.classes[1].reference_g - d.classification.classes[0].reference_g : 400;
  let cls, icon, title;
  if (rmse === null) { cls = "bad"; icon = "✕"; title = "The model can't be checked: too few trials."; }
  else if (rmse < gap / 4) { cls = "good"; icon = "✓"; title = `Usable: predictions are typically within ±${fmt(rmse, 0)} g.`; }
  else if (rmse < gap / 2) { cls = "warn"; icon = "!"; title = `Marginal: typical error ±${fmt(rmse, 0)} g, so some LIGHT / MEDIUM / HEAVY calls will be wrong.`; }
  else { cls = "bad"; icon = "✕"; title = `Not usable: typical error ±${fmt(rmse, 0)} g, more than half the ${fmt(gap, 0)} g gap between weight classes.`; }
  let why = "";
  const w = s.worst;
  if (w) {
    const a = `${fmt(w.from_g, 0)} g`, b = `${fmt(w.to_g, 0)} g`;
    why = w.gap_mv <= 0
      ? `The reading goes down (by ${fmt(-w.gap_mv, 2)} mV) from ${a} to ${b}, so it isn't following the weight. `
      : `The readings for ${a} and ${b} differ by only ${fmt(w.gap_mv, 2)} mV, ${fmt(w.separation, 1)}× the ` +
        `${fmt(w.scatter_mv, 2)} mV scatter between repeat trials. `;
  }
  if (cls !== "good") why += "A working amplifier should change by hundreds of mV per kg: check the load cell " +
    "mounting and wiring, and record weights in mixed order so drift can't look like weight.";
  v.className = "verdict " + cls;
  v.innerHTML = `<span class="icon">${icon}</span><div><b></b><span class="muted"></span></div>`;
  v.querySelector("b").textContent = title;
  v.querySelector(".muted").textContent = why;
}

function render(d) {
  state.data = d;
  if (!d.ok) {
    $("verdict").className = "verdict bad";
    $("verdict").innerHTML = `<span class="icon">✕</span><div><b></b></div>`;
    $("verdict").querySelector("b").textContent =
      `${d.error} Usable trials: ${d.n || 0}; weights: ${(d.levels || []).join(", ") || "none"}.`;
    $("report").hidden = true;
    return;
  }
  verdict(d);
  $("report").hidden = false;
  $("summary").textContent = `${d.n} motor-off trials at ${d.levels.map(v => fmt(v, 0) + " g").join(", ")}` +
    (d.ignored ? ` (${d.ignored} ignored: motors running or not in mV).` : ".");
  const z = d.zero;
  $("formula").textContent = `weight_g = ${d.coefficients.a.toFixed(2)} × V + ${d.coefficients.b.toFixed(2)} × V²   (V in volts)` +
    (z ? `\n0 g when the reading is ${z.zero_below ? "≤" : "≥"} ${fmt(z.cutoff_mv, 2)} mV` +
         ` (halfway between 0 g at ${fmt(z.zero_mean_mv, 2)} mV and ${fmt(z.next_g, 0)} g at ${fmt(z.next_mean_mv, 2)} mV)` : "") +
    "\nnever below 0 g" +
    (d.snap && d.snap.cutoffs.length ? "\n\nSnapped weight (big number on the robot page):\n" +
      d.snap.cutoffs.map(c => `${fmt(c.below_g, 0)} g | ${fmt(c.above_g, 0)} g at ${fmt(c.cutoff_mv, 3)} mV`).join("\n") : "");
  $("savedCal").textContent = d.saved_cal;
  $("groups").innerHTML = d.groups.map(g =>
    `<tr><td><i style="background:${colorFor(g.reference_g)}"></i>${fmt(g.reference_g, 0)} g</td><td>${g.n}</td>` +
    `<td>${fmt(g.reading_mean_mv, 2)} mV</td><td>±${fmt(g.reading_sd_mv, 2)} mV</td>` +
    `<td>${fmt(g.predicted_mean_g, 0)} g</td><td>${g.bias_g >= 0 ? "+" : ""}${fmt(g.bias_g, 0)} g</td>` +
    `<td>±${fmt(g.error_sd_g, 0)} g</td>` +
    `<td>${(() => { const a = d.snap && d.snap.accuracy_by_g[String(Number(g.reference_g))];
                    return a === undefined ? "not a snap weight" : Math.round(a * 100) + "%"; })()}</td></tr>`).join("");
  legend();
  draw();
}

function legend() {
  const d = state.data;
  const chips = d.groups.map(g => {
    const off = state.hidden.has(g.reference_g) ? " off" : "";
    return `<button class="chip${off}" data-level="${g.reference_g}"><i style="background:${colorFor(g.reference_g)}"></i>` +
           `${fmt(g.reference_g, 0)} g <span class="muted">(${g.n})</span></button>`;
  });
  if (state.view === "reading") chips.push(`<span class="chip model"><i style="background:${MODEL_COLOR}"></i>model</span>`);
  $("legend").innerHTML = chips.join("");
  $("legend").querySelectorAll("button.chip").forEach(b => b.addEventListener("click", () => {
    const lv = Number(b.dataset.level);
    state.hidden.has(lv) ? state.hidden.delete(lv) : state.hidden.add(lv);
    legend(); draw();
  }));
  $("caption").textContent = VIEWS[state.view] + " Click a weight above to hide or show it; hover a dot for details.";
}

function niceStep(x) {
  const p = Math.pow(10, Math.floor(Math.log10(x))), n = x / p;
  return (n < 1.5 ? 1 : n < 3.5 ? 2 : n < 7.5 ? 5 : 10) * p;
}
function domain(vals, includeZero) {
  let lo = Math.min(...vals), hi = Math.max(...vals);
  if (includeZero) { lo = Math.min(lo, 0); hi = Math.max(hi, 0); }
  if (!(hi > lo)) { lo -= 1; hi += 1; }
  const pad = (hi - lo) * 0.08;
  return [lo - pad, hi + pad];
}

function draw() {
  const d = state.data; if (!d || !d.ok) return;
  const cv = $("plot"), dpr = devicePixelRatio || 1, w = cv.clientWidth, h = cv.clientHeight;
  cv.width = Math.round(w * dpr); cv.height = Math.round(h * dpr);
  const ctx = cv.getContext("2d"); ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  const L = 62, R = 16, T = 14, B = 44, pw = w - L - R, ph = h - T - B;
  const pts = d.points.filter(p => !state.hidden.has(p.reference_g));
  const view = state.view;
  const xOf = p => view === "trial" ? p.trial : p.reference_g;
  const yOf = p => view === "pred" ? p.predicted_g : p.reading_mv;
  const all = pts.length ? pts : d.points;
  const [x0, x1] = view === "trial" ? domain(all.map(xOf), false) : domain(d.levels, true);
  let yVals = all.map(yOf);
  if (view === "pred") yVals = yVals.concat(d.levels);
  const [y0, y1] = domain(yVals, view === "pred");
  const X = v => L + (v - x0) / (x1 - x0) * pw, Y = v => T + (y1 - v) / (y1 - y0) * ph;

  // grid + axes (recessive)
  ctx.font = "11px system-ui, sans-serif"; ctx.lineWidth = 1; ctx.strokeStyle = "#2a3038"; ctx.fillStyle = "#8a94a0";
  const ys = niceStep((y1 - y0) / 5);
  ctx.textAlign = "right"; ctx.textBaseline = "middle";
  for (let v = Math.ceil(y0 / ys) * ys; v <= y1; v += ys) {
    ctx.beginPath(); ctx.moveTo(L, Y(v)); ctx.lineTo(L + pw, Y(v)); ctx.stroke();
    ctx.fillText(+v.toFixed(3), L - 7, Y(v));
  }
  ctx.textAlign = "center"; ctx.textBaseline = "top";
  const xt = view === "trial" ? (() => { const s = Math.max(1, niceStep((x1 - x0) / 8)); const a = [];
    for (let v = Math.ceil(x0 / s) * s; v <= x1; v += s) a.push(v); return a; })() : d.levels;
  for (const v of xt) ctx.fillText(view === "trial" ? v : v + " g", X(v), T + ph + 6);
  ctx.fillStyle = "#aab4c0";
  ctx.fillText(view === "trial" ? "Trial number" : "Reference weight (g)", L + pw / 2, h - 16);
  ctx.save(); ctx.translate(14, T + ph / 2); ctx.rotate(-Math.PI / 2); ctx.textBaseline = "middle";
  ctx.fillText(view === "pred" ? "Predicted weight (g)" : "Reading (mV)", 0, 0); ctx.restore();

  ctx.save(); ctx.beginPath(); ctx.rect(L, T, pw, ph); ctx.clip();
  if (view === "pred") {          // perfect-prediction line + class boundaries
    ctx.strokeStyle = "#8a94a0"; ctx.setLineDash([6, 5]); ctx.beginPath();
    ctx.moveTo(X(x0), Y(x0)); ctx.lineTo(X(x1), Y(x1)); ctx.stroke();
    ctx.setLineDash([2, 4]); ctx.strokeStyle = "#5b6573"; ctx.fillStyle = "#8a94a0";
    ctx.textAlign = "left"; ctx.textBaseline = "bottom";
    const names = d.classification.classes.map(c => c.label);
    d.classification.thresholds_g.forEach((t, i) => {
      ctx.beginPath(); ctx.moveTo(L, Y(t)); ctx.lineTo(L + pw, Y(t)); ctx.stroke();
      ctx.fillText(`${names[i]} / ${names[i + 1]}`, L + 6, Y(t) - 2);
    });
    ctx.setLineDash([]);
  }
  if (view === "reading") {       // fitted model (with the 0 g cutoff), drawn as weight(reading)
    // snap cutoffs: a reading between two lines snaps to the weight named between them
    // labels alternate right / left so cutoffs that sit close together stay readable
    ctx.fillStyle = "#8a94a0"; ctx.textBaseline = "middle";
    (d.snap ? d.snap.cutoffs : []).forEach((c, i) => {
      ctx.strokeStyle = "#5b6573"; ctx.setLineDash([2, 4]); ctx.beginPath();
      ctx.moveTo(L, Y(c.cutoff_mv)); ctx.lineTo(L + pw, Y(c.cutoff_mv)); ctx.stroke(); ctx.setLineDash([]);
      const right = i % 2 === 0;
      ctx.textAlign = right ? "right" : "left";
      ctx.fillText(`${fmt(c.below_g, 0)} g ↓ | ↑ ${fmt(c.above_g, 0)} g  (${fmt(c.cutoff_mv, 3)} mV)`,
                   right ? L + pw - 6 : L + 6, Y(c.cutoff_mv) - 7);
    });
    ctx.strokeStyle = MODEL_COLOR; ctx.lineWidth = 2; ctx.beginPath();
    for (let i = 0; i <= 300; i++) {
      const v = y0 + (y1 - y0) * i / 300, g = predictGrams(d, v);
      i ? ctx.lineTo(X(g), Y(v)) : ctx.moveTo(X(g), Y(v));
    }
    ctx.stroke(); ctx.lineWidth = 1;
  }
  if (view === "trial") {         // thin line in recording order shows drift
    const ordered = [...pts].sort((p, q) => p.trial - q.trial);
    ctx.strokeStyle = "#3a4350"; ctx.beginPath();
    ordered.forEach((p, i) => i ? ctx.lineTo(X(xOf(p)), Y(yOf(p))) : ctx.moveTo(X(xOf(p)), Y(yOf(p))));
    ctx.stroke();
  }
  // dots: spread same-weight trials sideways a little so they don't hide each other
  state.hits = [];
  const seen = {};
  for (const p of pts) {
    let x = X(xOf(p));
    if (view !== "trial") { const k = seen[p.reference_g] = (seen[p.reference_g] || 0) + 1; x += ((k % 7) - 3) * 3; }
    const y = Y(yOf(p));
    ctx.beginPath(); ctx.arc(x, y, 4.5, 0, Math.PI * 2);
    ctx.fillStyle = colorFor(p.reference_g); ctx.fill();
    ctx.lineWidth = 1.5; ctx.strokeStyle = "#181c22"; ctx.stroke();
    state.hits.push({ x, y, p });
  }
  ctx.restore();
}

function tip(e) {
  const r = $("plot").getBoundingClientRect(), mx = e.clientX - r.left, my = e.clientY - r.top;
  let best = null, bd = 144;
  for (const hpt of state.hits) { const dd = (hpt.x - mx) ** 2 + (hpt.y - my) ** 2; if (dd < bd) { bd = dd; best = hpt; } }
  const t = $("tip");
  if (!best) { t.style.display = "none"; return; }
  const p = best.p, err = p.predicted_g - p.reference_g;
  t.textContent = `Trial ${p.trial} · ${fmt(p.reference_g, 0)} g\nreading ${fmt(p.reading_mv, 2)} mV\n` +
    `predicted ${fmt(p.predicted_g, 0)} g (${err >= 0 ? "+" : ""}${fmt(err, 0)})\n${p.time || ""}`;
  t.style.display = "block";
  const left = Math.min(best.x + 12, r.width - t.offsetWidth - 4);
  t.style.left = Math.max(4, left) + "px";
  t.style.top = Math.max(4, best.y - t.offsetHeight - 8) + "px";
}
$("plot").addEventListener("mousemove", tip);
$("plot").addEventListener("mouseleave", () => { $("tip").style.display = "none"; });

function setView(view) {
  if (!VIEWS[view]) return;
  state.view = view;
  $("views").querySelectorAll("button").forEach(x => x.classList.toggle("on", x.dataset.view === view));
  $("tip").style.display = "none";
  history.replaceState(null, "", "#" + view);   // /fit#trial opens that view
  if (state.data && state.data.ok) { legend(); draw(); }
}
$("views").querySelectorAll("button").forEach(b => b.addEventListener("click", () => setView(b.dataset.view)));
setView(location.hash.slice(1) || "reading");

function load() {
  fetch("/api/fit", { cache: "no-store" }).then(r => r.json()).then(render)
    .catch(e => { $("verdict").className = "verdict bad"; $("verdict").textContent = "Could not reach the Pi: " + e; });
}
$("reload").addEventListener("click", load);
addEventListener("resize", draw);
load();
</script>
</body>
</html>
""".encode("utf-8")


# --------------------------------------------------------------------------
# HTTP server
# --------------------------------------------------------------------------
class Handler(BaseHTTPRequestHandler):
    robot = None     # set in main()
    loadcell = None  # set in main()
    trials = None    # set in main()

    def _send(self, code, body, ctype):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _json(self, obj, code=200):
        self._send(code, json.dumps(obj).encode(), "application/json")

    def do_GET(self):
        path = urlparse(self.path).path
        if path in ("/", "/index.html"):
            self._send(200, PAGE_BYTES, "text/html; charset=utf-8")
        elif path in ("/fit", "/fit.html"):
            self._send(200, FIT_PAGE_BYTES, "text/html; charset=utf-8")
        elif path == "/api/status":
            self._json(self.robot.status())
        elif path == "/api/fit":
            self._json(self.trials.fit_report())
        elif path == "/api/load":
            q = parse_qs(urlparse(self.path).query)
            try:
                since = int(q.get("since", ["0"])[0])
                msince = int(q.get("msince", ["0"])[0])
            except ValueError:
                since = msince = 0
            snap = self.loadcell.snapshot(since, msince)
            snap["trials"] = self.trials.count if self.trials else 0
            self._json(snap)
        elif path == "/trials.csv":
            body = self.trials.csv_bytes()
            self.send_response(200)
            self.send_header("Content-Type", "text/csv")
            self.send_header("Content-Disposition", 'attachment; filename="trials.csv"')
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)
        else:
            self._json({"error": "not found"}, 404)

    def do_POST(self):
        url = urlparse(self.path)
        length = int(self.headers.get("Content-Length") or 0)
        if length:
            self.rfile.read(length)
        q = parse_qs(url.query)
        sid = q.get("sid", [None])[0]
        try:
            seq = int(q["seq"][0]) if "seq" in q else None
        except ValueError:
            seq = None
        if url.path == "/api/stop":
            self.robot.stop_all(sid, seq)
            self._json(self.robot.status())
        elif url.path == "/api/trial":
            try:
                ref = float(q["ref"][0])
                secs = float(q.get("secs", ["3"])[0])
                if not (0 <= ref <= 5000 and 0.5 <= secs <= 20):
                    raise ValueError
            except (KeyError, IndexError, ValueError):
                self._json({"ok": False, "error": "need ref=0..5000 g and secs=0.5..20"}, 400)
                return
            row, err = self.trials.record(ref, secs, q.get("note", [""])[0])
            self._json({"ok": row is not None, "row": row, "error": err}, 200 if row else 409)
        elif url.path == "/api/trials/clear":
            n, err = self.trials.clear()
            self._json({"ok": err is None, "cleared": n, "error": err}, 200 if err is None else 409)
        elif url.path == "/api/load/cmd":
            ok, info = self.loadcell.send(q.get("c", [""])[0])
            self._json({"ok": ok, "error": None if ok else info}, 200 if ok else 400)
        elif url.path in ("/api/drive", "/api/lift"):
            try:
                pct = float(q["v"][0])
                if pct != pct:  # NaN
                    raise ValueError
            except (KeyError, IndexError, ValueError):
                self._json({"error": "need ?v=-100..100"}, 400)
                return
            self.robot.command(url.path.rsplit("/", 1)[1], pct / 100.0, sid, seq)
            self._json(self.robot.status())
        else:
            self._json({"error": "not found"}, 404)

    def log_message(self, fmt, *args):
        pass  # heartbeats would flood the console


def local_ip():
    """IP of the interface used for outgoing traffic (no packets are sent)."""
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(("10.255.255.255", 1))
            return s.getsockname()[0]
    except OSError:
        return "127.0.0.1"


def main():
    ap = argparse.ArgumentParser(description="Rail robot web control")
    ap.add_argument("--port", type=int, default=DEFAULT_PORT)
    ap.add_argument("--mock", action="store_true", help="fake GPIO for testing on a laptop")
    ap.add_argument("--loadcell", help="serial port of the KB2040 (default: auto-detect)")
    args = ap.parse_args()

    if args.mock:
        from gpiozero import Device
        from gpiozero.pins.mock import MockFactory, MockPWMPin
        Device.pin_factory = MockFactory(pin_class=MockPWMPin)
        print("MOCK mode: no real GPIO is used")

    robot = Robot()
    Handler.robot = robot
    robot.start()
    loadcell = LoadCell(args.loadcell)
    Handler.loadcell = loadcell
    loadcell.start()
    Handler.trials = TrialLog(robot, loadcell)

    def on_sigterm(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, on_sigterm)

    try:
        server = ThreadingHTTPServer(("0.0.0.0", args.port), Handler)
        server.daemon_threads = True
        print(f"Robot control page:  http://{local_ip()}:{args.port}   "
              f"(or http://{socket.gethostname()}.local:{args.port})")
        print("Ctrl-C to quit.")
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        print("\nStopping motors.")
        robot.shutdown()
        loadcell.shutdown()


if __name__ == "__main__":
    main()
