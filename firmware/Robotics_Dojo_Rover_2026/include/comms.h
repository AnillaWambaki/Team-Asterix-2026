#ifndef COMMS_H
#define COMMS_H

#include <Arduino.h>

// The Pi link. Commands are accepted on BOTH the GPIO UART (Serial1, pins
// PI_RX/PI_TX) and the native USB port (Serial), and every reply goes back
// out of the port the command arrived on. So a USB cable to the Pi
// (/dev/ttyACM0) and the wired UART (/dev/ttyAMA0) both work.
//
// Nothing else may print on either port: the Pi parses every line it gets.
void initComms();

// Non-blocking. Returns true when a full line has arrived on either port and
// copies it (without the newline) to buf; `from` is the port to reply on.
bool pollCommand(char *buf, size_t size, Stream *&from);

#endif // COMMS_H
