#!/usr/bin/env python3
"""Arrow-key teleop for ROS 2 (use this while `ros2 launch bringup asterix_bringup.launch.py`
is running; the launch owns the ESP32 port, so rover_teleop.py cannot be used at the same time).

    source /opt/ros/jazzy/setup.bash
    source ~/RDJ-2026/install/setup.bash
    export ROS_DOMAIN_ID=0
    python3 ~/RDJ-2026/firmware/tools/ros_arrow_teleop.py

Publishes geometry_msgs/TwistStamped on /asterixbot/cmd_vel (what diff_drive_controller
expects on Jazzy) with the same gentle ramps as rover_teleop.py.

    UP / DOWN       forward / backward   (hold the key; it stops when you let go)
    LEFT / RIGHT    turn                 (hold UP then LEFT/RIGHT for an arc)
    SPACE or x      stop
    + / -           faster / slower
    m               HOLD / STICKY mode
    q or Ctrl-C     quit (sends stop)
"""
import argparse
import curses
import sys
import time
import types

try:                     # rover_link (imported by rover_teleop) wants pyserial; we don't use it here
    import serial        # noqa: F401
except ImportError:
    sys.modules["serial"] = types.ModuleType("serial")

import rclpy
from geometry_msgs.msg import TwistStamped

from rover_teleop import SPEED_LEVELS, Teleop, FIRST_HOLD, CONTROL_HZ

TOPIC = "/asterixbot/cmd_vel"


def run_ui(stdscr, node, pub, teleop):
    try:
        curses.curs_set(0)
    except curses.error:
        pass
    stdscr.nodelay(True)
    stdscr.keypad(True)
    keymap = {
        curses.KEY_UP: "up", curses.KEY_DOWN: "down",
        curses.KEY_LEFT: "left", curses.KEY_RIGHT: "right",
        ord("w"): "up", ord("s"): "down", ord("a"): "left", ord("d"): "right",
        ord("W"): "up", ord("S"): "down", ord("A"): "left", ord("D"): "right",
    }
    period = 1.0 / CONTROL_HZ
    last = time.monotonic()
    msg_text, msg_until = "", 0.0

    def publish(v, w):
        m = TwistStamped()
        m.header.stamp = node.get_clock().now().to_msg()
        m.twist.linear.x = float(v)
        m.twist.angular.z = float(w)
        pub.publish(m)

    while True:
        now = time.monotonic()
        dt, last = now - last, now
        quit_now = False
        while True:
            ch = stdscr.getch()
            if ch == -1:
                break
            if ch in keymap:
                teleop.arrow(keymap[ch], now)
            elif ch in (ord(" "), ord("x"), ord("X")):
                teleop.stop()
                publish(0.0, 0.0)
                msg_text, msg_until = "STOP", now + 2.0
            elif ch in (ord("+"), ord("=")):
                teleop.faster()
            elif ch in (ord("-"), ord("_")):
                teleop.slower()
            elif ch in (ord("m"), ord("M")):
                teleop.toggle_mode()
            elif ch in (ord("q"), ord("Q"), 3):
                quit_now = True
        if quit_now:
            break

        teleop.tick(now, dt)             # updates teleop.v (m/s) and teleop.w (rad/s)
        publish(teleop.v, teleop.w)

        try:
            stdscr.erase()
            stdscr.addstr(0, 0, f" ROS ARROW TELEOP  ->  {TOPIC}", curses.A_BOLD)
            mode = "STICKY" if teleop.sticky else "HOLD (moves while the key is held)"
            stdscr.addstr(1, 1, f"mode: {mode}")
            stdscr.addstr(2, 1, f"speed level {teleop.level + 1}/{len(SPEED_LEVELS)}: "
                                f"{teleop.lin:.2f} m/s forward, {teleop.ang:.1f} rad/s turn")
            stdscr.addstr(4, 1, f"sending   v {teleop.v:+.2f} m/s   w {teleop.w:+.2f} rad/s")
            if msg_text and now < msg_until:
                stdscr.addstr(5, 1, msg_text, curses.A_BOLD)
            stdscr.addstr(7, 1, "UP/DOWN forward/back   LEFT/RIGHT turn   SPACE stop   +/- speed   m mode   q quit")
            stdscr.refresh()
        except curses.error:
            pass

        rclpy.spin_once(node, timeout_sec=0)
        left = period - (time.monotonic() - now)
        if left > 0:
            time.sleep(left)


def main():
    ap = argparse.ArgumentParser(description="Arrow-key teleop publishing TwistStamped for ROS 2.")
    ap.add_argument("--level", type=int, default=3, help=f"start speed level 1-{len(SPEED_LEVELS)} (default 3 = 0.16 m/s)")
    ap.add_argument("--topic", default=TOPIC)
    ap.add_argument("--sticky", action="store_true")
    ap.add_argument("--first-hold", type=float, default=FIRST_HOLD)
    args = ap.parse_args()
    if not sys.stdin.isatty():
        sys.exit("This needs a real terminal (it reads single key presses).")

    rclpy.init()
    node = rclpy.create_node("arrow_teleop")
    pub = node.create_publisher(TwistStamped, args.topic, 10)
    teleop = Teleop(level=max(0, min(len(SPEED_LEVELS) - 1, args.level - 1)), sticky=args.sticky,
                    first_hold=args.first_hold)
    try:
        curses.wrapper(run_ui, node, pub, teleop)
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(5):                         # make sure it stops
            m = TwistStamped()
            m.header.stamp = node.get_clock().now().to_msg()
            pub.publish(m)
            time.sleep(0.02)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
