#!/usr/bin/env python3
"""Guided commissioning of the 4-motor rover over USB (no ROS needed).

    python3 firmware/tools/rover_setup.py bench     # motor + encoder polarity, one motor at a time
    python3 firmware/tools/rover_setup.py fcal      # make the front wheels match the rear wheels

Both need the robot ON A STAND with all four wheels off the ground.

bench  spins each motor alone and asks which way the wheel turned. It flips the motor
       or encoder polarity LIVE in the firmware until a positive command means "toward
       the front of the robot" and the encoder counts up. At the end it prints the
       #define lines to paste into include/pinout.h (then reflash once).

fcal   spins one side at a time, measures the rear wheel's turns with the encoder while
       you count the turns of the front wheel on the same side (mark it with tape), and
       corrects FRONT_SCALE_L / FRONT_SCALE_R. Repeat it until the ratio reads ~1.00.
"""
import argparse
import sys
import time

from rover_link import RoverLink, CPR, MOTOR_NAMES, candidate_ports

PREFIX = ["RL", "RR", "FL", "FR"]   # pin-name prefixes in include/pinout.h
BENCH_PWM = 70          # raw PWM for the bench test (the firmware ramps it up gently)
BENCH_SECONDS = 1.5
FCAL_TICKS = 70.0       # wheel speed for the calibration run, ticks per 50 ms (~0.2 m/s)
FCAL_RAMP_S = 3.0       # let the speed settle before the counting window starts
FCAL_COUNT_S = 15.0     # counting window
MIN_TICKS = 40          # fewer ticks than this during the bench run = encoder not counting


def ask(prompt, valid=None, input_fn=input):
    while True:
        ans = input_fn(prompt).strip().lower()
        if valid is None or ans in valid:
            return ans
        print(f"  please answer one of: {', '.join(valid)}")


def run_motor(link, motor, pwm, seconds):
    """Raw-drive one motor for `seconds` (the firmware stops 0.5 s after the last 'w')."""
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        link.send(f"w {motor} {pwm}")
        link.poll()
        time.sleep(0.1)
    link.send("s")
    time.sleep(0.4)
    link.flush_input()


def connect(args):
    link = RoverLink(args.port)
    link.open()
    if not link.wait_ready():
        ports = ", ".join(candidate_ports()) or "none found"
        link.close()
        sys.exit(f"No answer from the ESP32 on {link.port} (ports seen: {ports}). "
                 "Is the new firmware flashed? Try the other USB-C port with --port.")
    link.send("s")
    return link


# ----------------------------------------------------------------------------
# bench
# ----------------------------------------------------------------------------
def bench(link, input_fn=input, seconds=BENCH_SECONDS):
    print("\n=== MOTOR / ENCODER POLARITY TEST ===")
    print("Robot on a stand, ALL FOUR WHEELS OFF THE GROUND, motor battery connected.")
    print("Each motor is spun alone for ~1.5 s. 'Forward' means the way the wheel turns when")
    print("the robot drives toward its FRONT (the end with the ultrasonic sensor).\n")
    input_fn("Press Enter to start... ")

    inv = link.get_ints("x", 4)
    enc = link.get_ints("e", 2)
    if inv is None or enc is None:
        sys.exit("The firmware did not answer 'x' / 'e'. Flash the new firmware first.")
    print(f"Current polarity in the firmware:  motors RL RR FL FR = {inv}   encoders L R = {enc}")

    for m, name in enumerate(MOTOR_NAMES):
        print(f"\n--- {name} motor ---")
        while True:
            before = link.get_ticks()
            run_motor(link, m, BENCH_PWM, seconds)
            after = link.get_ticks()
            if before is None or after is None:
                sys.exit("Lost contact with the ESP32.")
            dl, dr = after[0] - before[0], after[1] - before[1]
            ans = ask(f"Which way did the {name} wheel turn?  "
                      "[f]orward / [b]ackward / [n]ot at all / [r]epeat the test: ",
                      ("f", "b", "n", "r"), input_fn)
            if ans == "r":
                continue
            if ans == "n":
                print("  Nothing moved. Check: motor battery on? driver R_EN/L_EN tied to 5 V? RPWM/LPWM wires on")
                print(f"  the right GPIOs? (this motor: {PREFIX[m]}_RPWM / {PREFIX[m]}_LPWM in include/pinout.h)")
                if ask("  [r]etry or [s]kip this motor? ", ("r", "s"), input_fn) == "s":
                    break
                continue
            if ans == "b":
                inv[m] ^= 1
                link.query("x " + " ".join(map(str, inv)), ntokens=4)
                print(f"  Flipped the polarity of the {name} motor (now {inv}). Testing again...")
                continue
            # ans == "f": the motor now turns the right way. Check the encoder on rear wheels.
            if m < 2:
                own, other = (dl, dr) if m == 0 else (dr, dl)
                side = 0 if m == 0 else 1
                if abs(own) < MIN_TICKS:
                    print(f"  WARNING: the {'left' if m == 0 else 'right'} encoder only counted {own} ticks. "
                          "Check its A/B/VCC/GND wires and pins (L: GPIO15/16, R: GPIO17/18).")
                elif abs(other) > abs(own):
                    print(f"  WARNING: the OTHER encoder counted more ({other} vs {own}). The left and right "
                          "encoder cables are swapped - swap them on the board.")
                elif own < 0:
                    enc[side] ^= 1
                    link.query("e " + " ".join(map(str, enc)), ntokens=2)
                    print(f"  The encoder counted DOWN ({own} ticks) while driving forward - flipped its "
                          f"direction (now {enc}). Testing again...")
                    continue
                else:
                    print(f"  OK: the encoder counted {own} ticks forward.")
            else:
                print("  OK (front motors have no encoder).")
            break

    print("\n=== RESULT ===  (live in the firmware until reset)")
    print("Paste into firmware/Robotics_Dojo_Rover_2026/include/pinout.h, then reflash once:\n")
    print(f"#define RL_MOTOR_INVERT {inv[0]}")
    print(f"#define RR_MOTOR_INVERT {inv[1]}")
    print(f"#define FL_MOTOR_INVERT {inv[2]}")
    print(f"#define FR_MOTOR_INVERT {inv[3]}")
    print(f"#define LEFT_ENC_INVERT {enc[0]}")
    print(f"#define RIGHT_ENC_INVERT {enc[1]}")
    return inv, enc


# ----------------------------------------------------------------------------
# front-scale calibration
# ----------------------------------------------------------------------------
def fcal_side(link, side, scale, input_fn=input, ramp=FCAL_RAMP_S, count=FCAL_COUNT_S, speed=FCAL_TICKS):
    """Spin one side; return the new front scale for it (or None to skip)."""
    name = "left" if side == 0 else "right"
    print(f"\n--- {name} side ---")
    print(f"Put a strip of tape on the FRONT-{name.upper()} wheel so you can see it turn.")
    print(f"The {name} wheels spin up for {ramp:.0f} s, then you count the turns of the front-{name} wheel for "
          f"{count:.0f} s (watch for the 'GO' and 'STOP' lines).")
    input_fn("Press Enter to start... ")
    cmd = f"m {speed:.1f} 0" if side == 0 else f"m 0 {speed:.1f}"

    def hold(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            link.send(cmd)
            link.poll()
            time.sleep(0.1)

    hold(ramp)
    start = link.get_ticks()
    print(">>> GO - count the front wheel's turns now <<<", flush=True)
    hold(count)
    end = link.get_ticks()
    print(">>> STOP counting <<<", flush=True)
    link.send("m 0 0")
    time.sleep(0.8)
    link.send("s")
    if start is None or end is None:
        print("  Lost contact with the ESP32 - skipping this side.")
        return None
    rear_ticks = abs((end[side] - start[side]))
    rear_turns = rear_ticks / CPR
    print(f"The rear {name} wheel made {rear_turns:.2f} turns ({rear_ticks} ticks).")
    if rear_ticks < 200:
        print("  The rear encoder barely counted - run the 'bench' test first.")
        return None
    while True:
        txt = input_fn(f"How many turns did the FRONT-{name} wheel make? (decimals ok, e.g. 10.5, or 's' to skip): ").strip()
        if txt.lower() == "s":
            return None
        try:
            front_turns = float(txt)
            if front_turns > 0:
                break
        except ValueError:
            pass
        print("  please type a number greater than 0")
    ratio = rear_turns / front_turns
    new = scale * ratio
    print(f"Rear turned {rear_turns:.2f}, front turned {front_turns:.2f}  ->  ratio rear/front = {ratio:.3f}")
    if abs(ratio - 1) < 0.03:
        print("  Already within 3 % - good enough.")
    if not 0.2 <= new <= 1.5:
        print(f"  The new scale {new:.3f} looks implausible - check your count (or that the front wheel really "
              "spins freely). Not applying.")
        return None
    return new


def fcal(link, input_fn=input):
    print("\n=== FRONT AXLE CALIBRATION ===")
    print("Robot on a stand, all four wheels off the ground, motor battery connected.")
    cur = link.get_floats("f", 2)
    if cur is None:
        sys.exit("The firmware did not answer 'f'. Flash the new firmware first.")
    scale = list(cur)
    print(f"Current front scale: left {scale[0]:.3f}, right {scale[1]:.3f}  (front PWM = rear PWM x scale)")
    for side in (0, 1):
        new = fcal_side(link, side, scale[side], input_fn)
        if new is not None:
            scale[side] = new
            link.query(f"f {scale[0]:.3f} {scale[1]:.3f}", ntokens=2)
            print(f"  Applied live: front scale left {scale[0]:.3f}, right {scale[1]:.3f}")
    print("\n=== RESULT ===  (live in the firmware until reset)")
    print("Paste into firmware/Robotics_Dojo_Rover_2026/include/pinout.h, then reflash:\n")
    print(f"#define FRONT_SCALE_L {scale[0]:.3f}f")
    print(f"#define FRONT_SCALE_R {scale[1]:.3f}f")
    print("\nRun 'fcal' once more to check: the ratio should now read about 1.00 on both sides.")
    return scale


def main():
    ap = argparse.ArgumentParser(description="Guided setup for the 4-motor rover.")
    ap.add_argument("task", choices=["bench", "fcal"], help="bench = motor/encoder polarity, fcal = front scale")
    ap.add_argument("--port", help="serial device (default: auto-detect)")
    args = ap.parse_args()
    link = connect(args)
    try:
        if args.task == "bench":
            bench(link)
        else:
            fcal(link)
    except KeyboardInterrupt:
        print("\nInterrupted.")
    finally:
        link.stop()
        link.close()


if __name__ == "__main__":
    main()
