"""Exercise production RX/loop scheduling against a timed, finite UART FIFO."""
import re
import unittest

from test_serial_watchdog import ARDUINO, execute, function


class SerialSchedulingTest(unittest.TestCase):
    def test_long_frame_survives_sensor_work_and_truncated_frame_recovers(self):
        firmware = (ARDUINO / "main" / "main.ino").read_text()
        source = r'''
#include <cassert>
#include <cstdint>
#include <deque>
#include <string>
#include <vector>
uint64_t clockUs = 100000;
uint32_t millis() { return static_cast<uint32_t>(clockUs / 1000); }
void advance(uint32_t us);
struct {
    std::deque<char> rx;
    std::string wire;
    size_t sent = 0;
    uint64_t nextByte = 0;
    int dropped = 0;
    size_t capacity = 63;
    int available() { return rx.size(); }
    char read() { char c = rx.front(); rx.pop_front(); return c; }
    void start(const std::string &s) {
        wire = s; sent = 0; nextByte = clockUs + 87;
    }
} Serial;
void advance(uint32_t us) {
    clockUs += us;
    while (Serial.sent < Serial.wire.size() && Serial.nextByte <= clockUs) {
        // The AVR UART ISR can still receive while loop() runs sensor work.
        if (Serial.rx.size() < Serial.capacity) Serial.rx.push_back(Serial.wire[Serial.sent]);
        else ++Serial.dropped;
        ++Serial.sent;
        Serial.nextByte += 87;  // 115200 baud, 8N1
    }
}
constexpr int MAX_FRAME_LEN = 255, CONTROL_TX_DEPTH = 4;
constexpr uint32_t HANDSHAKE_TIMEOUT_MS = 5000;
char inputBuffer[MAX_FRAME_LEN + 1] = {};
uint16_t inputLength = 0;
uint32_t lastSerialByteAt = 0;
bool discardInputUntilNewline = false, dhtAfterAcceptedFrame = false;
int controlTxCount = 0;
bool handshakeComplete = true, i2cBusTimedOut = false, servoHardwareReady = true;
uint32_t lastCommandAt = 0;
bool framePending = false;
int ackCount = 0, imuCalls = 0, watchdogCalls = 0;
std::vector<std::string> received;
bool frameTxBusy() { return framePending; }
bool controlTxBusy() { return controlTxCount != 0; }
bool queueControl(const char *) { ++controlTxCount; return true; }
void processLine(const char *line) { received.emplace_back(line); framePending = true; }
void serviceMotionWatchdog() { ++watchdogCalls; }
void serviceSerialTransmit() {
    if (framePending) { framePending = false; ++ackCount; }
    controlTxCount = 0;
}
std::string injectDuringImu;
void serviceImu() {
    ++imuCalls;
    if (!injectDuringImu.empty()) {
        Serial.start(injectDuringImu); injectDuringImu.clear();
    }
    advance(12000);
}
void prepareImuFrame() { advance(3000); }
void serviceSensors() { advance(3000); }
void serviceDht() { advance(1000); }
'''
        gap = re.search(r'^#define SERIAL_RX_GAP_TIMEOUT_MS .*$', firmware, re.M)
        if gap:
            source += gap.group(0) + '\n'
        source += function(firmware, 'void serviceSerialReceive()') + '\n'
        if 'bool serviceSerialPriority()' in firmware:
            source += function(firmware, 'bool serviceSerialPriority()') + '\n'
        source += function(firmware, 'void loop()') + '\n'
        source += r'''
void pump(int iterations) {
    for (int i = 0; i < iterations; ++i) { advance(50); loop(); }
}
int main() {
    // A long command starts just before an IMU transaction becomes due.
    std::string frame = "{\"seq\":2,\"payload\":\"" + std::string(170, '7') + "\"}";
    Serial.start(frame + "\n"); advance(500);
    pump(600);
    assert(Serial.dropped == 0);
    assert(received.size() == 1 && received[0] == frame && ackCount == 1);
    assert(imuCalls > 0 && watchdogCalls >= 600);

    // An interrupted USB record cannot starve IMU/safety service indefinitely,
    // and its suffix must not be interpreted as an independent command.
    int imuBefore = imuCalls;
    Serial.start("{\"seq\":3"); advance(200); pump(800);
    assert(inputLength == 0 && discardInputUntilNewline);
    assert(imuCalls > imuBefore);
    Serial.start("bad suffix\nPING\n"); advance(100); pump(500);
    assert(received.size() == 2 && received.back() == "PING");
    assert(!discardInputUntilNewline);

    // millis() rollover must expire a stale partial record as well.
    clockUs = (static_cast<uint64_t>(UINT32_MAX) - 10) * 1000;
    Serial.start("partial"); advance(200); pump(800);
    assert(inputLength == 0 && discardInputUntilNewline);

    // A line can start after the last RX check, while sensor I/O is already
    // running. The production 256-byte ring (255 usable) absorbs that burst.
    discardInputUntilNewline = false;
    Serial.capacity = 255;
    injectDuringImu = frame + "\n";
    pump(600);
    assert(Serial.dropped == 0);
    assert(received.size() == 3 && received.back() == frame && ackCount == 3);
}
'''
        execute(source)


if __name__ == '__main__':
    unittest.main()
