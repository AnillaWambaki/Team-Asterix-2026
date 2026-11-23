#!/bin/bash
# Flash the ESP32 that is plugged into the Raspberry Pi, from your WSL terminal.
#   bash firmware/tools/flash_to_pi.sh [ssh-host]      (default host: asterix)
# Needs: a PlatformIO build in C:\Users\Jimmy\rover_fw_build, and ~/esp/bin/esptool on the Pi.
# Stop ROS on the Pi first (Ctrl-C the launch/teleop tabs) - it holds the serial port.
set -e
HOST=${1:-asterix}
B=/mnt/c/Users/Jimmy/rover_fw_build/.pio/build/freenove_esp32_s3_wroom
BOOT=/mnt/c/Users/Jimmy/.platformio/packages/framework-arduinoespressif32/tools/partitions/boot_app0.bin

scp -q "$B/bootloader.bin" "$B/partitions.bin" "$B/firmware.bin" "$BOOT" "$HOST:/tmp/"
ssh "$HOST" 'set -e
  # [r]/[t]: keep the pattern from matching this ssh shell, whose own command line contains it
  if pgrep -f "[r]os2_control_node|[t]eleop_twist" > /dev/null; then
    echo "ROS is still running on the Pi - stop it first (Ctrl-C the launch and teleop tabs)."; exit 1
  fi
  # ttyUSB_ARDUINO: name given by the Pi'"'"'s older udev rule (99-asterix-motor.rules)
  PORT=
  for L in /dev/ttyUSB_ESP32 /dev/ttyUSB_ARDUINO; do [ -e "$L" ] && { PORT=$(readlink -f "$L"); break; }; done
  [ -e "$PORT" ] || { echo "ESP32 not found (/dev/ttyUSB_ESP32 missing) - check the USB cable."; ls /dev/ttyACM* /dev/ttyUSB* 2>&1; exit 1; }
  echo "flashing via $PORT"
  cd /tmp && ~/esp/bin/esptool --chip esp32s3 -p "$PORT" -b 460800 write-flash \
    0x0 bootloader.bin 0x8000 partitions.bin 0xe000 boot_app0.bin 0x10000 firmware.bin
  echo "flashed OK"'
