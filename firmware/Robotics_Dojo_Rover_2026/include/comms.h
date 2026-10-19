#ifndef COMMS_H
#define COMMS_H

#include <Arduino.h>

// The Pi link. Commands are accepted on ALL of: the GPIO UART (Serial1, pins
// PI_RX/PI_TX), the native USB port (Serial) and UART0 (Serial0, the CH343
// USB-serial bridge). Every reply goes back out of the port the command
// arrived on. So USB to the Pi (/dev/ttyACM0 native, /dev/ttyUSB0 CH343) and
// the wired UART (/dev/ttyAMA0) all work.
//
// Nothing else may print on either port: the Pi parses every line it gets.
void initComms();

// Non-blocking. Returns true when a full line has arrived on either port and
// copies it (without the newline) to buf; `from` is the port to reply on.
bool pollCommand(char *buf, size_t size, Stream *&from);

#endif // COMMS_H
