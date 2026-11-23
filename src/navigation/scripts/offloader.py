#!/usr/bin/env python3
"""Hopper door servo, driven over a second serial link to the ESP32.

The ESP32 firmware accepts commands on three ports at once (comms.cpp polls
Serial1/GPIO-UART, Serial/native-USB and Serial0/CH343), and ros2_control already
owns one of them. This node opens a DIFFERENT one, so the wheels and the hopper
never fight over a port.

Protocol (firmware main.cpp):
    v <door_deg> <pan_deg>   set hopper door + ultrasonic pan, no reply
    p                        ping, replies "pong"

Topics:
    /arm/command (std_msgs/String)  open | close | offload
    /arm/status  (std_msgs/String)  idle | busy | done | error
Service:
    /arm/offload (std_srvs/Trigger) open, dwell, close - blocks until finished
"""

import os
import sys
import time

import rclpy
import serial
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

ROS2_CONTROL_PORT = '/dev/ttyUSB_ESP32'


def same_device(a, b):
    """True if two paths resolve to the same device node."""
    try:
        return os.path.realpath(a) == os.path.realpath(b)
    except OSError:
        return False


class Offloader(Node):
    def __init__(self):
        super().__init__('offloader')
        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baud', 115200)
        self.declare_parameter('open_deg', 90)
        self.declare_parameter('closed_deg', 0)
        self.declare_parameter('pan_deg', 90)       # 90 = ultrasonic dead ahead
        self.declare_parameter('dwell_s', 3.0)      # how long the door stays open
        self.declare_parameter('settle_s', 0.6)     # let the servo reach the angle

        port = self.get_parameter('port').value
        if same_device(port, ROS2_CONTROL_PORT):
            self.get_logger().fatal(
                '%s is the same device ros2_control uses (%s). Two processes cannot share '
                'a serial port. Pick the other ESP32 port - see /dev/serial/by-id/.'
                % (port, ROS2_CONTROL_PORT))
            raise SystemExit(2)

        try:
            self.ser = serial.Serial(port, self.get_parameter('baud').value, timeout=0.5)
        except serial.SerialException as e:
            self.get_logger().fatal('cannot open %s: %s' % (port, e))
            raise SystemExit(2)
        time.sleep(2.0)                              # ESP32 resets when the port opens

        self.status_pub = self.create_publisher(String, '/arm/status', 10)
        self.create_subscription(String, '/arm/command', self.on_command, 10)
        self.create_service(Trigger, '/arm/offload', self.srv_offload)

        if self.ping():
            self.get_logger().info('ESP32 answered on %s' % port)
        else:
            self.get_logger().warn(
                'no "pong" from %s - commands will still be sent, but check the cable '
                'and that this is an ESP32 port' % port)
        self.close_door()
        self.publish('idle')
        self.get_logger().info('offloader ready: open=%d closed=%d dwell=%.1fs'
                               % (self.get_parameter('open_deg').value,
                                  self.get_parameter('closed_deg').value,
                                  self.get_parameter('dwell_s').value))

    # -- serial ---------------------------------------------------------
    def send(self, line):
        self.ser.write((line + '\n').encode())
        self.ser.flush()

    def ping(self):
        self.ser.reset_input_buffer()
        self.send('p')
        deadline = time.time() + 2.0
        while time.time() < deadline:
            if self.ser.readline().strip() == b'pong':
                return True
        return False

    def door(self, angle):
        self.send('v %d %d' % (int(angle), int(self.get_parameter('pan_deg').value)))

    def open_door(self):
        self.door(self.get_parameter('open_deg').value)

    def close_door(self):
        self.door(self.get_parameter('closed_deg').value)

    def publish(self, s):
        self.status_pub.publish(String(data=s))

    # -- actions --------------------------------------------------------
    def offload(self):
        """Open, dwell, close. Blocks for settle + dwell + settle."""
        settle = float(self.get_parameter('settle_s').value)
        self.publish('busy')
        self.get_logger().info('opening hopper door')
        self.open_door()
        time.sleep(settle)
        time.sleep(float(self.get_parameter('dwell_s').value))
        self.close_door()
        time.sleep(settle)
        self.get_logger().info('hopper door closed')
        self.publish('done')

    def on_command(self, msg):
        cmd = msg.data.strip().lower()
        if cmd == 'open':
            self.open_door(); self.publish('done')
        elif cmd == 'close':
            self.close_door(); self.publish('done')
        elif cmd == 'offload':
            self.offload()
        else:
            self.get_logger().warn('unknown command: %r' % cmd)
            self.publish('error')

    def srv_offload(self, request, response):
        self.offload()
        response.success = True
        response.message = 'offloaded'
        return response

    def destroy_node(self):
        try:
            self.close_door()
            self.ser.close()
        except Exception:
            pass
        super().destroy_node()


def main():
    rclpy.init()
    try:
        node = Offloader()
    except SystemExit as e:
        rclpy.shutdown()
        sys.exit(e.code)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
