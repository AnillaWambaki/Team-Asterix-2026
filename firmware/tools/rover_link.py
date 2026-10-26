"""Serial link to the rover's ESP32-S3, shared by rover_teleop.py and rover_setup.py.

Speaks the same newline-terminated ASCII protocol the Raspberry Pi uses (see
firmware/Robotics_Dojo_Rover_2026/README.md). Needs pyserial:

    sudo apt install python3-serial
"""
import glob
import math
import os
import sys
import time

try:
    import serial
except ImportError:  # pragma: no cover - friendly message instead of a traceback
    sys.exit("pyserial is missing. Install it with:  sudo apt install python3-serial")

# --- robot constants (same values as src/description/urdf/ros2_control.xacro) ---
CPR = 1980.0                # encoder ticks per wheel revolution
WHEEL_RADIUS = 0.045        # m
WHEEL_SEPARATION = 0.256    # m
PID_PERIOD = 0.05           # s, firmware PID_PERIOD_MS
# The firmware speaks "ticks per PID period"; this converts m/s to that unit (~350).
TICKS_PER_MPS = CPR / (2 * math.pi * WHEEL_RADIUS) * PID_PERIOD

MOTOR_NAMES = ["rear-left", "rear-right", "front-left", "front-right"]


def candidate_ports():
    """Serial devices that could be the rover, most likely first."""
    ports = []
    if os.path.exists("/dev/ttyUSB_ESP32"):     # udev symlink from firmware/udev
        ports.append("/dev/ttyUSB_ESP32")
    ports += sorted(glob.glob("/dev/ttyACM*"))  # native USB port of the ESP32-S3
    ports += sorted(glob.glob("/dev/ttyUSB*"))  # CH343 "COM/UART" port
    return ports


def find_port():
    ports = candidate_ports()
    return ports[0] if ports else None


class RoverLink:
    """Line-oriented serial connection with a few helpers."""

    def __init__(self, port=None, baud=115200, ser=None):
        self.port = port
        self.baud = baud
        self.ser = ser              # a ready-made serial-like object (used by the tests)
        self._buf = b""
        self.rx_lines = []

    # ---- open / close ----
    def open(self):
        if self.ser is not None:
            return
        if not self.port:
            self.port = find_port()
        if not self.port:
            raise SystemExit(
                "No serial port found. Plug the ESP32-S3 into the laptop with a data USB "
                "cable (check: ls /dev/ttyACM* /dev/ttyUSB*) or pass --port.")
        s = serial.Serial()
        s.port = self.port
        s.baudrate = self.baud
        s.timeout = 0
        s.write_timeout = 0.5
        s.dtr = False               # try not to reset the board when the port is opened
        s.rts = False
        try:
            s.open()
        except (serial.SerialException, OSError) as exc:
            raise SystemExit(
                f"Cannot open {self.port}: {exc}\n"
                "If it says 'Permission denied': sudo usermod -aG dialout $USER, then log out "
                "and back in.\nIf it says 'busy': close the serial monitor / other scripts.")
        self.ser = s

    def close(self):
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None

    # ---- raw I/O ----
    def send(self, text):
        self.ser.write((text.strip() + "\n").encode())

    def poll(self):
        """Read whatever has arrived; return the complete lines (str) received."""
        n = getattr(self.ser, "in_waiting", 0)
        data = self.ser.read(n) if n else b""
        if not data:
            return []
        self._buf += data
        *lines, self._buf = self._buf.split(b"\n")
        out = []
        for ln in lines:
            ln = ln.strip().decode(errors="replace")
            if ln:
                out.append(ln)
        return out

    def flush_input(self):
        self.poll()
        self._buf = b""

    # ---- request / reply ----
    def query(self, cmd, ntokens=None, timeout=1.0):
        """Send cmd and return the first reply line with ntokens fields (or any line)."""
        self.flush_input()
        self.send(cmd)
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            for ln in self.poll():
                if ntokens is None or len(ln.split()) == ntokens:
                    return ln
            time.sleep(0.01)
        return None

    def wait_ready(self, timeout=15.0, log=print):
        """Ping until the board answers (opening the port may reset it: ~4 s)."""
        end = time.monotonic() + timeout
        log(f"Waiting for the ESP32 on {self.port} ...")
        while time.monotonic() < end:
            self.send("p")
            t = time.monotonic() + 0.4
            while time.monotonic() < t:
                if any(ln.strip() == "pong" for ln in self.poll()):
                    return True
                time.sleep(0.01)
        return False

    # ---- typed helpers ----
    def get_ticks(self):
        """(left_ticks, right_ticks) from the 'b' state request, or None."""
        ln = self.query("b", ntokens=11, timeout=0.5)
        if ln is None:
            return None
        try:
            f = ln.split()
            return int(float(f[0])), int(float(f[1]))
        except ValueError:
            return None

    def get_ints(self, cmd, n):
        ln = self.query(cmd, ntokens=n)
        if ln is None:
            return None
        try:
            return [int(float(x)) for x in ln.split()]
        except ValueError:
            return None

    def get_floats(self, cmd, n):
        ln = self.query(cmd, ntokens=n)
        if ln is None:
            return None
        try:
            return [float(x) for x in ln.split()]
        except ValueError:
            return None

    def stop(self):
        for _ in range(3):
            try:
                self.send("s")
            except Exception:
                break
            time.sleep(0.02)
