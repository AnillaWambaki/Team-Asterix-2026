#!/usr/bin/env python3
"""Drive the rover from your laptop keyboard with the ARROW KEYS.

The laptop talks straight to the ESP32-S3 over USB (no ROS, no Pi needed). It sends
the same "m <left> <right>" wheel-speed commands the Pi sends, so the firmware's soft
start, speed matching and safety stops all apply.

    python3 firmware/tools/rover_teleop.py            # auto-detects the USB port
    python3 firmware/tools/rover_teleop.py --port /dev/ttyACM0

Keys
    UP / DOWN       forward / backward   (hold the key; the robot stops when you let go)
    LEFT / RIGHT    turn left / right    (hold UP and then also LEFT/RIGHT to drive an arc)
    SPACE or x      emergency stop
    + / -           faster / slower
    [ / ]           front-axle PWM scale -/+ 0.01 (live tuning, see the setup guide)
    m               switch between HOLD mode and STICKY mode (arrows add/remove speed)
    q or Ctrl-C     quit (stops the robot)
"""
import argparse
import curses
import math
import sys
import time

from rover_link import (RoverLink, TICKS_PER_MPS, WHEEL_SEPARATION, CPR, WHEEL_RADIUS,
                        candidate_ports)

# ----------------------------------------------------------------------------
# Tunables
# ----------------------------------------------------------------------------
SPEED_LEVELS = [0.08, 0.12, 0.16, 0.20, 0.25, 0.30, 0.35]   # m/s
DEFAULT_LEVEL = 3                                           # -> 0.20 m/s
ANG_PER_LIN = 5.0          # rad/s per m/s: level 0.20 m/s -> 1.0 rad/s turn rate
ACCEL_LIN = 0.25           # m/s^2   speeding up (gentle: no battery current spike)
DECEL_LIN = 0.60           # m/s^2   slowing down after you let go
ACCEL_ANG = 2.0            # rad/s^2
DECEL_ANG = 4.0            # rad/s^2
MAX_TICKS = 150.0          # hard cap on a wheel command, ticks per 50 ms
CONTROL_HZ = 20.0          # how often "m" is sent while moving

# Terminals only repeat the LAST key you hold, after an initial delay (typically 0.5 s).
# A key counts as "held" for FIRST_HOLD after its first event (covers that delay) and for
# REPEAT_HOLD after each following repeat event (so the robot stops ~0.12 s after release).
FIRST_HOLD = 0.60
REPEAT_HOLD = 0.12
REPEAT_GAP = 0.20          # events closer than this are auto-repeat


def slew(cur, tgt, acc, dec, dt):
    """Move cur toward tgt, at most acc*dt when speeding up and dec*dt when slowing."""
    if cur == tgt:
        return cur
    slowing = (tgt * cur < 0) or (abs(tgt) < abs(cur))
    step = (dec if slowing else acc) * dt
    if tgt > cur:
        return min(cur + step, tgt)
    return max(cur - step, tgt)


def wheel_ticks(v, w):
    """Body speed (m/s, rad/s) -> (left, right) wheel command in ticks per 50 ms."""
    vl = v - w * WHEEL_SEPARATION / 2.0
    vr = v + w * WHEEL_SEPARATION / 2.0
    left, right = vl * TICKS_PER_MPS, vr * TICKS_PER_MPS
    peak = max(abs(left), abs(right))
    if peak > MAX_TICKS:
        left, right = left * MAX_TICKS / peak, right * MAX_TICKS / peak
    return left, right


class Teleop:
    """Key events in, wheel commands out. No terminal or serial code in here."""

    def __init__(self, level=DEFAULT_LEVEL, sticky=False, first_hold=FIRST_HOLD):
        self.level = level
        self.sticky = sticky
        self.first_hold = first_hold  # seconds a first key press counts as "held"
        self.lin_hold_until = 0.0     # HOLD mode: forward/back key valid until
        self.ang_hold_until = 0.0     # HOLD mode: turn key valid until
        self.lin_dir = 0
        self.ang_dir = 0
        self.last_event = {}          # key -> time of its previous event
        self.sticky_v = 0.0           # STICKY mode latched targets
        self.sticky_w = 0.0
        self.v = 0.0                  # what is being sent right now (after ramping)
        self.w = 0.0

    # ---- speed limits for the current level ----
    @property
    def lin(self):
        return SPEED_LEVELS[self.level]

    @property
    def ang(self):
        return self.lin * ANG_PER_LIN

    def faster(self):
        self.level = min(self.level + 1, len(SPEED_LEVELS) - 1)

    def slower(self):
        self.level = max(self.level - 1, 0)

    def toggle_mode(self):
        self.sticky = not self.sticky
        self.stop()

    def stop(self):
        """Emergency stop: forget every held key and latched speed, and zero the output."""
        self.lin_hold_until = self.ang_hold_until = 0.0
        self.lin_dir = self.ang_dir = 0
        self.sticky_v = self.sticky_w = 0.0
        self.v = self.w = 0.0

    # ---- arrow keys ----
    def arrow(self, key, now):
        """key is one of 'up', 'down', 'left', 'right'."""
        if self.sticky:
            if key == "up":
                self.sticky_v = min(self.sticky_v + 0.05, self.lin)
            elif key == "down":
                self.sticky_v = max(self.sticky_v - 0.05, -self.lin)
            elif key == "left":
                self.sticky_w = min(self.sticky_w + 0.3, self.ang)
            elif key == "right":
                self.sticky_w = max(self.sticky_w - 0.3, -self.ang)
            return
        prev = self.last_event.get(key)
        hold = REPEAT_HOLD if (prev is not None and now - prev <= REPEAT_GAP) else self.first_hold
        self.last_event[key] = now
        is_lin = key in ("up", "down")
        lin_active = now < self.lin_hold_until
        ang_active = now < self.ang_hold_until
        if is_lin:
            self.lin_dir = 1 if key == "up" else -1
            self.lin_hold_until = now + hold
            if ang_active:                         # keep an arc going while this key repeats
                self.ang_hold_until = max(self.ang_hold_until, now + hold)
        else:
            self.ang_dir = 1 if key == "left" else -1
            self.ang_hold_until = now + hold
            if lin_active:
                self.lin_hold_until = max(self.lin_hold_until, now + hold)

    # ---- called every control tick ----
    def tick(self, now, dt):
        """Advance the ramps; return the (left, right) wheel command in ticks per 50 ms."""
        if self.sticky:
            tv, tw = self.sticky_v, self.sticky_w
        else:
            tv = self.lin_dir * self.lin if now < self.lin_hold_until else 0.0
            tw = self.ang_dir * self.ang if now < self.ang_hold_until else 0.0
        self.v = slew(self.v, tv, ACCEL_LIN, DECEL_LIN, dt)
        self.w = slew(self.w, tw, ACCEL_ANG, DECEL_ANG, dt)
        if abs(self.v) < 1e-4:
            self.v = 0.0
        if abs(self.w) < 1e-4:
            self.w = 0.0
        return wheel_ticks(self.v, self.w)


# ----------------------------------------------------------------------------
# Terminal UI
# ----------------------------------------------------------------------------
def speed_from_ticks(dticks, dt):
    """Wheel speed in m/s from an encoder tick difference over dt seconds."""
    return dticks / CPR * 2 * math.pi * WHEEL_RADIUS / dt if dt > 0 else 0.0


def run_ui(stdscr, link, teleop, front_scale):
    try:
        curses.curs_set(0)
    except curses.error:
        pass
    stdscr.nodelay(True)
    stdscr.keypad(True)
    try:
        curses.use_default_colors()
        curses.init_pair(1, curses.COLOR_GREEN, -1)
        curses.init_pair(2, curses.COLOR_RED, -1)
        curses.init_pair(3, curses.COLOR_YELLOW, -1)
    except curses.error:
        pass

    KEYMAP = {
        curses.KEY_UP: "up", curses.KEY_DOWN: "down",
        curses.KEY_LEFT: "left", curses.KEY_RIGHT: "right",
        ord("w"): "up", ord("s"): "down", ord("a"): "left", ord("d"): "right",
        ord("W"): "up", ord("S"): "down", ord("A"): "left", ord("D"): "right",
    }
    period = 1.0 / CONTROL_HZ
    last = time.monotonic()
    next_state = 0.0
    next_debug = 0.0
    last_state_t = None
    last_ticks = None
    meas_l = meas_r = 0.0
    last_reply = time.monotonic()
    fault = False
    last_cmd = (None, None)
    last_sent = 0.0
    message = ""
    message_until = 0.0

    while True:
        now = time.monotonic()
        dt = now - last
        last = now

        # ---- keyboard: drain everything that arrived ----
        quit_now = False
        while True:
            ch = stdscr.getch()
            if ch == -1:
                break
            if ch in KEYMAP:
                teleop.arrow(KEYMAP[ch], now)
            elif ch in (ord(" "), ord("x"), ord("X")):
                teleop.stop()
                link.stop()
                message, message_until = "STOP", now + 2.0
            elif ch in (ord("+"), ord("=")):
                teleop.faster()
            elif ch in (ord("-"), ord("_")):
                teleop.slower()
            elif ch in (ord("m"), ord("M")):
                teleop.toggle_mode()
            elif ch in (ord("["), ord("]")):
                step = -0.01 if ch == ord("[") else 0.01
                front_scale[0] = round(max(0.0, front_scale[0] + step), 3)
                front_scale[1] = round(max(0.0, front_scale[1] + step), 3)
                link.send(f"f {front_scale[0]:.3f} {front_scale[1]:.3f}")
            elif ch in (ord(","), ord(".")):
                front_scale[2] = max(0, int(front_scale[2]) + (-1 if ch == ord(",") else 1))
                link.send(f"o {int(front_scale[2])}")
            elif ch in (ord("q"), ord("Q"), 3):
                quit_now = True
        if quit_now:
            break

        # ---- control output ----
        left, right = teleop.tick(now, dt)
        moving = abs(left) > 0.01 or abs(right) > 0.01
        # while moving: every tick; while idle: 5 Hz keep-alive (firmware watchdog is 0.5 s)
        if moving or now - last_sent >= 0.2:
            link.send(f"m {left:.1f} {right:.1f}")
            last_sent = now
        last_cmd = (left, right)

        # ---- feedback: ask for state 4x a second ----
        if now >= next_state:
            link.send("b")
            next_state = now + 0.25
        if now >= next_debug:
            link.send("d")
            next_debug = now + 1.0
        for ln in link.poll():
            f = ln.split()
            try:
                if len(f) == 11:                      # state: ticks, imu
                    lt, rt = int(float(f[0])), int(float(f[1]))
                    if last_ticks is not None and last_state_t is not None:
                        d = now - last_state_t
                        meas_l = speed_from_ticks(lt - last_ticks[0], d)
                        meas_r = speed_from_ticks(rt - last_ticks[1], d)
                    last_ticks, last_state_t = (lt, rt), now
                    last_reply = now
                elif len(f) == 8:                     # 'd' debug: 4th field = runaway fault
                    fault = int(float(f[3])) != 0
                    last_reply = now
                elif len(f) == 2:                     # reply to 'f': front scales
                    front_scale[0], front_scale[1] = float(f[0]), float(f[1])
                elif len(f) == 1 and f[0].lstrip("-").isdigit():   # reply to 'o': front start offset
                    front_scale[2] = int(f[0])
            except ValueError:
                pass

        # ---- draw ----
        try:
            stdscr.erase()
            h, w = stdscr.getmaxyx()
            link_ok = now - last_reply < 1.5
            stdscr.addstr(0, 0, f" ROVER TELEOP   {link.port}   ", curses.A_BOLD)
            stdscr.addstr("link OK" if link_ok else "NO REPLY FROM ESP32",
                          curses.color_pair(1 if link_ok else 2) | curses.A_BOLD)
            mode = "STICKY (arrows add/remove speed)" if teleop.sticky else "HOLD (moves while the key is held)"
            stdscr.addstr(1, 1, f"mode: {mode}")
            stdscr.addstr(2, 1, f"speed level {teleop.level + 1}/{len(SPEED_LEVELS)}:  "
                                f"{teleop.lin:.2f} m/s forward,  {teleop.ang:.1f} rad/s turn")
            stdscr.addstr(4, 1, f"command   v {teleop.v:+.2f} m/s   w {teleop.w:+.2f} rad/s     "
                                f"wheels L {last_cmd[0]:+6.1f}  R {last_cmd[1]:+6.1f}  ticks/50ms")
            stdscr.addstr(5, 1, f"measured  L {meas_l:+.2f} m/s   R {meas_r:+.2f} m/s     (rear encoders)")
            stdscr.addstr(6, 1, f"front PWM scale  L {front_scale[0]:.2f}  R {front_scale[1]:.2f}   "
                                f"start offset {int(front_scale[2])}")
            if fault:
                stdscr.addstr(7, 1, "MOTOR FAULT: a rear wheel stalled or its encoder is wrong - all motors cut. "
                                    "Press SPACE.", curses.color_pair(2) | curses.A_BOLD)
            elif message and now < message_until:
                stdscr.addstr(7, 1, message, curses.color_pair(3))
            stdscr.addstr(9, 1, "UP/DOWN forward/back   LEFT/RIGHT turn   SPACE stop   +/- speed   "
                                ", . front start   [ ] front scale   m mode   q quit")
            stdscr.refresh()
        except curses.error:
            pass   # terminal too small for the panel: keep driving anyway

        # ---- pace the loop ----
        time.sleep(max(0.0, period - (time.monotonic() - now)))


def main():
    ap = argparse.ArgumentParser(description="Arrow-key teleop for the rover (talks to the ESP32 over USB).")
    ap.add_argument("--port", help="serial device, e.g. /dev/ttyACM0 (default: auto-detect)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--sticky", action="store_true", help="start in STICKY mode (arrows add/remove speed)")
    ap.add_argument("--level", type=int, default=DEFAULT_LEVEL + 1,
                    help=f"start speed level 1-{len(SPEED_LEVELS)} (default {DEFAULT_LEVEL + 1})")
    ap.add_argument("--first-hold", type=float, default=FIRST_HOLD,
                    help="seconds a first key press counts as held; must exceed your keyboard's "
                         f"auto-repeat delay (default {FIRST_HOLD})")
    args = ap.parse_args()

    if not sys.stdin.isatty():
        sys.exit("This needs a real terminal (it reads single key presses).")

    link = RoverLink(args.port, args.baud)
    link.open()
    if not link.wait_ready():
        link.close()
        ports = ", ".join(candidate_ports()) or "none found"
        sys.exit(f"No answer from the ESP32 on {link.port}. Ports seen: {ports}.\n"
                 "Try the other USB-C port of the board (--port), and make sure the firmware is flashed.")
    print("Connected. Starting teleop - keep the robot on a stand until you trust it.")
    link.send("s")
    scale = list(link.get_floats("f", 2) or [0.55, 0.55])
    off = link.get_ints("o", 1)
    scale.append(off[0] if off else 12)        # scale = [left, right, start offset]
    teleop = Teleop(level=max(0, min(len(SPEED_LEVELS) - 1, args.level - 1)), sticky=args.sticky,
                    first_hold=args.first_hold)
    try:
        curses.wrapper(run_ui, link, teleop, scale)
    except KeyboardInterrupt:
        pass
    finally:
        link.stop()
        link.close()
        print("Stopped. Bye.")


if __name__ == "__main__":
    main()
