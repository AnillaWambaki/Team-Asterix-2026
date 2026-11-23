#!/usr/bin/env python3
"""Bench test for the hopper door servo. No ROS, no Nav2, no robot stack.

Run it with the robot on blocks and the ESP32 powered:

    python3 test_offloader.py --list                 # which serial ports exist
    python3 test_offloader.py                        # ping, then open/close 3x
    python3 test_offloader.py --sweep                # step 0..180 to find the angles
    python3 test_offloader.py --angle 90             # hold one angle
    python3 test_offloader.py --interactive          # type angles, watch the door

It speaks the firmware protocol directly:  v <door_deg> <pan_deg>   /  p -> pong
Do NOT point it at the port ros2_control is using; stop that stack first or use
the ESP32's other port.
"""

import argparse
import glob
import os
import sys
import time

try:
    import serial
except ImportError:
    sys.exit('pyserial missing:  sudo apt install python3-serial')

ROS2_CONTROL_PORT = '/dev/ttyUSB_ESP32'


def list_ports():
    found = sorted(glob.glob('/dev/ttyACM*') + glob.glob('/dev/ttyUSB*')
                   + glob.glob('/dev/ttyAMA*') + glob.glob('/dev/serial0'))
    if not found:
        print('no serial ports found')
        return
    busy = os.path.realpath(ROS2_CONTROL_PORT) if os.path.exists(ROS2_CONTROL_PORT) else None
    print('%-20s %s' % ('PORT', 'NOTE'))
    for p in found:
        note = 'used by ros2_control' if busy and os.path.realpath(p) == busy else 'free'
        print('%-20s %s' % (p, note))
    print('\nby-id (stable names):')
    for p in sorted(glob.glob('/dev/serial/by-id/*')):
        print('  %s -> %s' % (p, os.path.realpath(p)))


class Link:
    def __init__(self, port, baud, pan):
        if os.path.exists(ROS2_CONTROL_PORT) and \
                os.path.realpath(port) == os.path.realpath(ROS2_CONTROL_PORT):
            sys.exit('%s is the port ros2_control uses. Stop that stack or pick the '
                     "ESP32's other port (see --list)." % port)
        self.pan = pan
        try:
            self.ser = serial.Serial(port, baud, timeout=0.5)
        except serial.SerialException as e:
            sys.exit('cannot open %s: %s' % (port, e))
        print('opened %s at %d baud, waiting for the ESP32 to boot' % (port, baud))
        time.sleep(2.0)

    def send(self, line):
        self.ser.write((line + '\n').encode())
        self.ser.flush()

    def ping(self):
        self.ser.reset_input_buffer()
        self.send('p')
        end = time.time() + 2.0
        while time.time() < end:
            if self.ser.readline().strip() == b'pong':
                return True
        return False

    def door(self, angle):
        self.send('v %d %d' % (int(angle), int(self.pan)))

    def distance(self):
        self.ser.reset_input_buffer()
        self.send('u')
        line = self.ser.readline().strip()
        try:
            return float(line)
        except ValueError:
            return None


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', default='/dev/ttyACM0')
    ap.add_argument('--baud', type=int, default=115200)
    ap.add_argument('--open', type=int, default=90, help='open angle (default 90)')
    ap.add_argument('--closed', type=int, default=0, help='closed angle (default 0)')
    ap.add_argument('--pan', type=int, default=90, help='ultrasonic pan, 90 = ahead')
    ap.add_argument('--dwell', type=float, default=2.0, help='seconds held open')
    ap.add_argument('--cycles', type=int, default=3)
    ap.add_argument('--sweep', action='store_true', help='step 0..180 in 15 deg steps')
    ap.add_argument('--angle', type=int, help='send one angle and hold it')
    ap.add_argument('--interactive', action='store_true', help='type angles by hand')
    ap.add_argument('--list', action='store_true', help='list serial ports and exit')
    args = ap.parse_args()

    if args.list:
        list_ports()
        return

    link = Link(args.port, args.baud, args.pan)
    if link.ping():
        print('ESP32 replied "pong" - the link works')
    else:
        print('NO REPLY. The servo may still move if this is the right board, but '
              'check the cable, the baud rate, and that nothing else holds the port.')

    d = link.distance()
    if d is not None:
        print('ultrasonic reads %.1f cm (-1 means no echo)' % d)

    try:
        if args.angle is not None:
            print('holding %d deg - Ctrl-C to stop' % args.angle)
            link.door(args.angle)
            while True:
                time.sleep(1)

        elif args.interactive:
            print('type an angle 0-180 and press Enter, or q to quit')
            while True:
                raw = input('angle> ').strip()
                if raw in ('q', 'quit', 'exit'):
                    break
                try:
                    a = max(0, min(180, int(raw)))
                except ValueError:
                    print('  not a number')
                    continue
                link.door(a)
                print('  sent v %d %d' % (a, args.pan))

        elif args.sweep:
            print('sweeping 0..180. Note the angle where the door is fully shut and '
                  'the angle where it is fully open.')
            for a in list(range(0, 181, 15)) + list(range(165, -1, -15)):
                print('  %3d deg' % a)
                link.door(a)
                time.sleep(0.7)
            link.door(args.closed)

        else:
            print('cycling closed=%d open=%d, %d times' % (args.closed, args.open, args.cycles))
            for i in range(1, args.cycles + 1):
                print('  cycle %d: open' % i)
                link.door(args.open)
                time.sleep(args.dwell)
                print('  cycle %d: close' % i)
                link.door(args.closed)
                time.sleep(args.dwell)
            print('done - if the door did not move, see the checklist in the chat')
    except KeyboardInterrupt:
        pass
    finally:
        link.door(args.closed)
        time.sleep(0.3)
        link.ser.close()


if __name__ == '__main__':
    main()
