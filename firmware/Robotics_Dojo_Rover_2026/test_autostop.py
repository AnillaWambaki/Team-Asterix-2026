#!/usr/bin/env python3
"""Checks the ESP32 ultrasonic auto-stop over serial without moving the robot:
forward commands are only sent while the auto-stop is active, and the motor
outputs ('g') must stay at 0. Stop ROS first (it holds the port).

  python3 test_autostop.py [/dev/ttyUSB_ESP32]
"""
import sys
import time

import serial

port = sys.argv[1] if len(sys.argv) > 1 else '/dev/ttyUSB_ESP32'
s = serial.Serial(port, 115200, timeout=0.3)
time.sleep(2.0)            # board resets when the port opens
s.reset_input_buffer()


def ask(cmd):
    s.write((cmd + '\n').encode())
    return s.readline().decode(errors='replace').strip()


def send(cmd):
    s.write((cmd + '\n').encode())


ok = True
print('ping            ->', ask('p'))
dists = []
for _ in range(5):
    dists.append(ask('u'))
    time.sleep(0.07)
print('distance (cm)   ->', ', '.join(dists))
print('stop setting    ->', ask('a'), '  (cm, blocked)')

# Raise the stop distance above whatever is in front so the auto-stop trips.
near = [float(d) for d in dists if d not in ('', '-1.0')]
if not near:
    print('No echo (nothing within ~4 m) - put something 10-30 cm in front and rerun.')
    sys.exit(1)
trip = min(near) + 20.0
send('a %.1f' % trip); s.readline()
time.sleep(0.2)
state = ask('a')
print('stop at %.0f cm  -> %s' % (trip, state))
if not state.endswith(' 1'):
    print('FAIL: auto-stop did not trip')
    ok = False

# Forward while blocked: outputs must stay 0 (robot must not move).
peak = 0
end = time.time() + 0.6
while time.time() < end:
    send('m 10 10')
    out = ask('g').split()
    if len(out) >= 4:
        peak = max(peak, max(abs(int(v)) for v in out[:4]))
    time.sleep(0.03)
print('forward blocked -> max motor PWM %d' % peak)
if peak != 0:
    ok = False
    print('FAIL: motors got PWM while blocked')

send('s')
send('a 15'); s.readline()
print('restored        ->', ask('a'))
print('PASS' if ok else 'FAIL')
sys.exit(0 if ok else 1)
