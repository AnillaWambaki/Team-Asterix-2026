#!/usr/bin/env python3
"""Self-tests for rover_teleop.py / rover_setup.py. No robot needed:

    python3 firmware/tools/test_rover_tools.py

A FakeRover object imitates the ESP32 firmware's serial protocol closely enough to run
the bench and calibration tools end to end.
"""
import math
import os
import sys
import time
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import rover_setup
import rover_teleop
from rover_link import CPR, RoverLink, TICKS_PER_MPS, WHEEL_SEPARATION


class FakeRover:
    """Serial-like object that behaves like the firmware (protocol + simple wheel model)."""

    def __init__(self, motor_wiring=(1, -1, 1, -1), enc_wiring=(1, -1), front_over_rear=1.0,
                 inv=(0, 1, 0, 1), enc_inv=(0, 1)):
        self.motor_wiring = list(motor_wiring)   # physical: +1 = positive duty turns the wheel forward
        self.enc_wiring = list(enc_wiring)       # physical: +1 = encoder counts up when wheel goes forward
        self.inv = list(inv)                     # firmware polarity flags (x command)
        self.enc_inv = list(enc_inv)             # firmware encoder flags (e command)
        self.front_scale = [0.55, 0.55]
        self.front_over_rear = front_over_rear   # true front speed / rear speed at the current scale
        self.rx = b""
        self.ticks = [0.0, 0.0]
        self.m_cmd = [0.0, 0.0]
        self.raw = {}                            # motor -> (pwm, valid_until)
        self.last_t = time.monotonic()
        self.last_dir = {}                       # motor -> +1/-1 physical direction of the last raw run
        self.sent_m = []                         # every "m" command received (for assertions)
        self.closed = False

    # --- physics, integrated lazily ---
    def _advance(self):
        now = time.monotonic()
        dt, self.last_t = now - self.last_t, now
        for m, (pwm, until) in list(self.raw.items()):
            if now > until + dt:
                del self.raw[m]
                continue
            if m < 2:
                fwd = pwm * self.motor_wiring[m] * (-1 if self.inv[m] else 1)
                rate = fwd * 1.0 * 20                 # ticks/s per PWM count (~1 tick/period per count)
                sgn = self.enc_wiring[m] * (-1 if self.enc_inv[m] else 1)
                self.ticks[m] += rate * sgn * dt
            self.last_dir[m] = 1 if pwm * self.motor_wiring[m] * (-1 if self.inv[m] else 1) > 0 else -1
        for s in (0, 1):
            self.ticks[s] += self.m_cmd[s] / 0.05 * dt * (1 if self.enc_inv[s] == (1 if self.enc_wiring[s] < 0 else 0) else -1)

    # --- serial-like API ---
    @property
    def in_waiting(self):
        return len(self.rx)

    def read(self, n=1):
        out, self.rx = self.rx[:n], self.rx[n:]
        return out

    def close(self):
        self.closed = True

    def write(self, data):
        for line in data.decode().splitlines():
            self._cmd(line.strip())
        return len(data)

    def _reply(self, text):
        self.rx += (text + "\n").encode()

    def _cmd(self, line):
        if not line:
            return
        self._advance()
        c, args = line[0], line[1:].split()
        if c == "p":
            self._reply("pong")
        elif c == "b":
            self._reply(f"{int(self.ticks[0])} {int(self.ticks[1])} 0 0 9.8 0 0 0 0 0 0")
        elif c == "d":
            self._reply("0 0 1.000 0 0 0.000 0.00 0")
        elif c == "m":
            self.sent_m.append((float(args[0]), float(args[1])))
            self.m_cmd = [float(args[0]), float(args[1])]
        elif c == "s":
            self.m_cmd = [0.0, 0.0]
            self.raw.clear()
        elif c == "w":
            self.raw[int(args[0])] = (int(args[1]), time.monotonic() + 0.5)
        elif c == "x":
            if len(args) == 4:
                self.inv = [int(a) for a in args]
            self._reply(" ".join(map(str, self.inv)))
        elif c == "e":
            if len(args) == 2:
                self.enc_inv = [int(a) for a in args]
            self._reply(" ".join(map(str, self.enc_inv)))
        elif c == "f":
            if len(args) == 2:
                self.front_scale = [float(a) for a in args]
            self._reply(f"{self.front_scale[0]:.3f} {self.front_scale[1]:.3f}")


def link_for(fake):
    link = RoverLink(port="fake", ser=fake)
    return link


class TeleopLogic(unittest.TestCase):
    def test_wheel_math(self):
        l, r = rover_teleop.wheel_ticks(0.2, 0.0)
        self.assertAlmostEqual(l, 0.2 * TICKS_PER_MPS, places=3)
        self.assertAlmostEqual(l, r)
        l, r = rover_teleop.wheel_ticks(0.0, 1.0)          # CCW = turn left: right wheel faster
        self.assertLess(l, 0)
        self.assertGreater(r, 0)
        self.assertAlmostEqual(r, 0.5 * WHEEL_SEPARATION * TICKS_PER_MPS, places=3)
        l, r = rover_teleop.wheel_ticks(10.0, 0.0)         # absurd request is capped
        self.assertLessEqual(max(abs(l), abs(r)), rover_teleop.MAX_TICKS + 1e-9)

    def test_ramp_is_gentle_and_never_jumps(self):
        t = rover_teleop.Teleop()
        now, prev = 0.0, 0.0
        t.arrow("up", now)
        peak_step = 0.0
        for _ in range(200):
            now += 0.05
            if now < 1.5:
                t.arrow("up", now)           # key held (auto-repeat)
            l, r = t.tick(now, 0.05)
            peak_step = max(peak_step, abs(t.v - prev))
            prev = t.v
        self.assertLessEqual(peak_step, rover_teleop.DECEL_LIN * 0.05 + 1e-9)
        self.assertEqual(t.v, 0.0)           # came to rest after release

    def test_release_stops_quickly_but_smoothly(self):
        t = rover_teleop.Teleop()
        now = 0.0
        for i in range(60):                  # hold UP for 3 s, repeat events every 33 ms
            now += 0.05
            t.arrow("up", now)
            t.tick(now, 0.05)
        self.assertAlmostEqual(t.v, t.lin, places=3)
        released = now
        stopped_at = None
        while now < released + 2:
            now += 0.05
            t.tick(now, 0.05)
            if t.v == 0.0:
                stopped_at = now - released
                break
        self.assertIsNotNone(stopped_at)
        self.assertLess(stopped_at, 0.9)     # 0.12 s hold + ramp-down of 0.2 m/s at 0.6 m/s^2

    def test_tap_moves_a_little_then_stops(self):
        t = rover_teleop.Teleop()
        now = 0.0
        t.arrow("down", now)
        peak = 0.0
        for _ in range(100):
            now += 0.05
            t.tick(now, 0.05)
            peak = max(peak, abs(t.v))
        self.assertGreater(peak, 0.0)
        self.assertLess(peak, 0.2)           # a tap never reaches full speed
        self.assertEqual(t.v, 0.0)

    def test_holding_through_the_initial_repeat_delay_does_not_stutter(self):
        # typical keyboard: event at 0, then nothing for 0.5 s, then repeats every 33 ms
        t = rover_teleop.Teleop()
        events = [0.0] + [0.5 + 0.033 * i for i in range(60)]
        now, ei, speeds = 0.0, 0, []
        while now < 2.4:
            now += 0.05
            while ei < len(events) and events[ei] <= now:
                t.arrow("up", events[ei])
                ei += 1
            t.tick(now, 0.05)
            speeds.append(t.v)
        first = speeds.index(next(s for s in speeds if s > 0))
        run = speeds[first:first + 30]       # 1.5 s after it started moving
        self.assertTrue(all(b >= a - 1e-9 for a, b in zip(run, run[1:])), "speed dipped while holding")

    def test_arc_when_steering_while_driving(self):
        t = rover_teleop.Teleop()
        now = 0.0
        for i in range(40):                  # hold UP
            now += 0.033
            t.arrow("up", now)
            t.tick(now, 0.033)
        # now hold LEFT too: the terminal only repeats LEFT (UP stops repeating)
        for i in range(60):
            now += 0.033
            t.arrow("left", now)
            t.tick(now, 0.033)
        self.assertGreater(t.v, 0.15)        # still driving forward
        self.assertGreater(t.w, 0.5)         # and turning left
        l, r = rover_teleop.wheel_ticks(t.v, t.w)
        self.assertLess(l, r)

    def test_opposite_keys_replace_each_other_and_pass_through_zero(self):
        t = rover_teleop.Teleop()
        now = 0.0
        for _ in range(60):
            now += 0.033
            t.arrow("up", now)
            t.tick(now, 0.033)
        for _ in range(80):
            now += 0.033
            t.arrow("down", now)
            t.tick(now, 0.033)
        self.assertLess(t.v, 0)

    def test_space_stops_instantly(self):
        t = rover_teleop.Teleop()
        now = 0.0
        for _ in range(40):
            now += 0.033
            t.arrow("up", now)
            t.tick(now, 0.033)
        t.stop()
        l, r = t.tick(now + 0.033, 0.033)
        self.assertEqual((l, r), (0.0, 0.0))

    def test_sticky_mode(self):
        t = rover_teleop.Teleop(sticky=True)
        t.arrow("up", 0.0)
        t.arrow("up", 0.1)
        now = 0.0
        for _ in range(100):
            now += 0.05
            t.tick(now, 0.05)
        self.assertAlmostEqual(t.v, 0.10, places=3)      # two steps of 0.05, no timeout
        for _ in range(100):
            now += 0.05
            t.tick(now, 0.05)
        self.assertAlmostEqual(t.v, 0.10, places=3)
        t.stop()
        self.assertEqual(t.tick(now, 0.05), (0.0, 0.0))

    def test_speed_levels_are_capped(self):
        t = rover_teleop.Teleop()
        for _ in range(20):
            t.faster()
        self.assertEqual(t.lin, max(rover_teleop.SPEED_LEVELS))
        for _ in range(20):
            t.slower()
        self.assertEqual(t.lin, min(rover_teleop.SPEED_LEVELS))


class BenchTool(unittest.TestCase):
    def run_bench(self, fake):
        link = link_for(fake)

        def answers(prompt):
            if prompt.startswith("Which way did the"):
                m = next(i for i, n in enumerate(rover_setup.MOTOR_NAMES) if n in prompt)
                return "f" if fake.last_dir.get(m, 1) > 0 else "b"
            return ""

        return rover_setup.bench(link, input_fn=answers, seconds=0.35)

    def test_correct_defaults_need_no_change(self):
        fake = FakeRover()          # wiring matches the default flags
        inv, enc = self.run_bench(fake)
        self.assertEqual(inv, [0, 1, 0, 1])
        self.assertEqual(enc, [0, 1])

    def test_finds_reversed_motors_and_encoders(self):
        # RL, FL and FR are wired the other way round from the defaults; right encoder too
        fake = FakeRover(motor_wiring=(-1, -1, -1, 1), enc_wiring=(1, 1))
        inv, enc = self.run_bench(fake)
        # after the tool's fixes, a positive command turns every wheel forward
        for m in range(4):
            fwd = fake.motor_wiring[m] * (-1 if inv[m] else 1)
            self.assertEqual(fwd, 1, f"motor {m} still reversed: inv={inv}")
        # and the encoders count up for forward motion
        for s in (0, 1):
            self.assertEqual(fake.enc_wiring[s] * (-1 if enc[s] else 1), 1, f"encoder {s} still reversed: {enc}")


class FrontCalibration(unittest.TestCase):
    def test_scale_is_corrected_from_turn_counts(self):
        fake = FakeRover()
        link = link_for(fake)
        # the real front wheel turns 8 % slower than the rear wheel at scale 0.55
        # (rear: rate*time turns; the user counts a bit under that)
        def answers(prompt):
            if prompt.startswith("How many turns"):
                rear_turns = abs(link_ticks_delta[0]) / CPR
                return f"{rear_turns * 0.92:.2f}"
            return ""

        link_ticks_delta = [0]
        orig = link.get_ticks
        seen = []

        def spy():
            r = orig()
            seen.append(r)
            if len(seen) >= 2:
                link_ticks_delta[0] = seen[-1][0] - seen[-2][0]
            return r

        link.get_ticks = spy
        new = rover_setup.fcal_side(link, 0, 0.55, input_fn=answers, ramp=0.3, count=1.0, speed=70.0)
        self.assertIsNotNone(new)
        # rear / front = 1 / 0.92 -> the scale must go UP by about 8.7 %
        self.assertAlmostEqual(new, 0.55 / 0.92, delta=0.01)

    def test_nonsense_count_is_rejected(self):
        fake = FakeRover()
        link = link_for(fake)
        new = rover_setup.fcal_side(link, 1, 0.55, input_fn=lambda p: "0.01" if p.startswith("How") else "",
                                    ramp=0.3, count=1.0, speed=70.0)
        self.assertIsNone(new)


if __name__ == "__main__":
    unittest.main(verbosity=2)
