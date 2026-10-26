#include "comms.h"
#include "pinout.h"

static const size_t LINE_MAX_LEN = 96;

struct LineReader {
    Stream *port;
    char buf[LINE_MAX_LEN];
    size_t len;
    bool overflow;
};

static LineReader readers[3] = {{&Serial1, {0}, 0, false}, {&Serial, {0}, 0, false}, {&Serial0, {0}, 0, false}};

void initComms() {
    // 115200 8N1 - must match baud_rate in the Pi's ros2_control.xacro.
    Serial1.begin(115200, SERIAL_8N1, PI_RX, PI_TX);
    Serial.begin(115200);
    // UART0 = the CH343 USB-serial bridge (the port labelled COM/UART on the board).
    Serial0.begin(115200);
    // Never stall the control loop if the USB cable is unplugged.
    Serial.setTxTimeoutMs(0);
}

bool pollCommand(char *buf, size_t size, Stream *&from) {
    for (LineReader &r : readers) {
        while (r.port->available() > 0) {
            char c = (char)r.port->read();
            if (c == '\n' || c == '\r') {
                bool ok = (r.len > 0 && !r.overflow);
                size_t n = r.len;
                r.len = 0;
                r.overflow = false;
                if (ok) {
                    size_t m = n < size - 1 ? n : size - 1;
                    memcpy(buf, r.buf, m);
                    buf[m] = '\0';
                    from = r.port;
                    return true;
                }
            } else if (r.len < LINE_MAX_LEN - 1) {
                r.buf[r.len++] = c;
            } else {
                r.overflow = true; // garbage / too long: drop the line
            }
        }
    }
    return false;
}
