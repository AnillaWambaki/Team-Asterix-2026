# Rover 4-driver firmware: Ubuntu quick guide

1. `cd ~/RDJ-2026 && sudo apt install python3-serial && sudo usermod -aG dialout $USER` (log out/in once)
2. `cd firmware/Robotics_Dojo_Rover_2026 && pio run && pio run -t upload`
   (upload hangs? hold BOOT, tap RESET, release BOOT)
3. Wheels OFF the ground: `cd ../.. && python3 firmware/tools/rover_setup.py bench`
   Paste the printed `#define` lines into `include/pinout.h`, then `pio run -t upload` again.
4. `python3 firmware/tools/rover_setup.py fcal` (repeat until ratio ~1.00), paste `FRONT_SCALE_*`, reflash.
5. Drive: `python3 firmware/tools/rover_teleop.py`
   Arrows move, SPACE stops, +/- speed, [ ] front-scale nudge, m hold/sticky, q quit.
Close any serial monitor / ROS node on the same port first.
