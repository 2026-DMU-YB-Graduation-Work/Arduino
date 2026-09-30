"""Run production watchdog/HELLO and test-console handlers with a fake clock/UART."""
import pathlib
import re
import subprocess
import tempfile
import unittest


ARDUINO = pathlib.Path(__file__).parent


def function(source, signature):
    start = source.index(signature)
    opening = source.index("{", start)
    depth = 1
    end = opening + 1
    while depth:
        depth += (source[end] == "{") - (source[end] == "}")
        end += 1
    return source[start:end]


def execute(source):
    with tempfile.TemporaryDirectory() as directory:
        cpp = pathlib.Path(directory) / "test.cpp"
        exe = pathlib.Path(directory) / "test"
        cpp.write_text(source)
        subprocess.run(
            ["g++", "-std=c++11", "-Wall", "-Wextra", "-Werror",
             str(cpp), "-o", str(exe)], check=True, capture_output=True, text=True)
        subprocess.run([str(exe)], check=True)


class SerialWatchdogTest(unittest.TestCase):
    def test_late_frame_hello_retries_and_idle_recovery(self):
        firmware = (ARDUINO / "main" / "main.ino").read_text()
        source = r'''
#include <cassert>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>
constexpr uint32_t SERIAL_TIMEOUT_MS = 1000, SENSOR_INTERVAL_MS = 2000;
uint32_t clockMs, lastCommandAt, lastSensorAt, lastDhtAt, dhtAfterAcceptedFrameAt;
uint32_t millis() { return clockMs; }
uint32_t micros() { return clockMs * 1000; }
bool handshakeComplete, failSafeActive, servoHardwareReady, servoOutputsArmed;
bool calibrationLoaded;
bool lastAppliedWasNeutralStand, persistentMotionTimeoutLatched;
bool motionLatchStorageReady, motionLatchClearPendingReset, i2cBusTimedOut;
bool preArmImuTimeout, mpuConnected, dhtAfterAcceptedFrame;
constexpr int MAX_FRAME_LEN = 255;
bool lastAcceptedFrameValid, replayedAcceptedFrame;
unsigned long lastAcceptedFrameSequence;
char lastAcceptedFrame[MAX_FRAME_LEN + 1] = {};
enum ImuMode { IMU_MODE_UNSELECTED, IMU_MODE_ENABLED, IMU_MODE_DISABLED };
ImuMode imuMode;
struct { bool calibrated; uint32_t lastAttemptAtUs; } imu;
int applied, persisted, armCalls;
std::vector<std::string> messages;
bool queueControl(const char *message) { messages.push_back(message); return true; }
bool persistMotionTimeoutLatch() {
    ++persisted; persistentMotionTimeoutLatched = true; return true;
}
bool clearPersistentMotionLatchForSupportedRecovery() { return true; }
bool initializeConnectedImu() { return true; }
bool preArmPcaControllersReachableReadOnly() { return true; }
bool revalidateServoHardwareOutputsOff() { return true; }
bool armStandSlowly() { ++armCalls; return true; }
bool queueFrameResult(bool accepted, unsigned long, const char *reason) {
    messages.push_back(accepted ? "ACK:FRAME" : reason); return true;
}
// Replace only JSON/PWM dependencies: keep the production admission gate.
'''
        command = function(firmware, "bool processCommand(")
        gate = command[command.index("    if (i2cBusTimedOut)"):
                       command.index('    if (!doc["L"]')]
        source += function(firmware, "void serviceMotionWatchdog()")
        source += "\nbool processCommand(const char *json, unsigned long &sequence, const char *&reason) {\n"
        source += gate
        source += "++applied; lastCommandAt = millis(); failSafeActive = false; return true; }\n"
        source += function(firmware, "void processLine(")
        source += r'''
void reset(uint32_t last = 100) {
    clockMs = last; lastCommandAt = last; lastSensorAt = 17;
    handshakeComplete = servoHardwareReady = servoOutputsArmed = true;
    calibrationLoaded = true;
    motionLatchStorageReady = mpuConnected = imu.calibrated = true;
    failSafeActive = persistentMotionTimeoutLatched = false;
    motionLatchClearPendingReset = i2cBusTimedOut = preArmImuTimeout = false;
    lastAppliedWasNeutralStand = false;
    imuMode = IMU_MODE_DISABLED;
    lastAcceptedFrameValid = replayedAcceptedFrame = false;
    lastAcceptedFrameSequence = 0; lastAcceptedFrame[0] = '\0';
    applied = persisted = armCalls = 0; messages.clear();
}
int main() {
    for (const char *line : {"HELLO", "HELLO:IMU_OFF"}) {
        reset(); handshakeComplete = servoOutputsArmed = false;
        calibrationLoaded = false; imuMode = IMU_MODE_UNSELECTED;
        processLine(line);
        assert(messages.back() == "NACK:HELLO:CALIBRATION_REQUIRED");
        assert(armCalls == 0 && !handshakeComplete && !servoOutputsArmed);
        assert(imuMode == IMU_MODE_UNSELECTED);
    }
    // The first complete line after the deadline must latch before admission.
    for (const char *line : {"frame", "HELLO:IMU_OFF", "PING"}) {
        reset(); clockMs += 1001; processLine(line);
        assert(failSafeActive && persistentMotionTimeoutLatched);
        assert(persisted == 1 && applied == 0 && armCalls == 0);
        assert(lastCommandAt == 100);
        processLine("frame"); assert(applied == 0 && persisted == 1);
    }
    reset(); clockMs += 1000; processLine("frame");
    assert(applied == 1 && !failSafeActive);
    reset();
    for (int i = 1; i <= 4; ++i) {
        clockMs = 100 + i * 200; processLine("HELLO:IMU_OFF");
        assert(messages.back() == "ACK:HELLO:IMU_OFF");
        assert(lastCommandAt == 100 && lastSensorAt == 17 && armCalls == 0);
    }
    clockMs = 1101; processLine("HELLO:IMU_OFF");
    assert(messages.back() == "NACK:HELLO:SERIAL_TIMEOUT_LATCHED");
    reset(); lastAppliedWasNeutralStand = true; clockMs += 1001;
    processLine("HELLO:IMU_OFF");
    assert(messages.back() == "ACK:HELLO:IMU_OFF");
    assert(!failSafeActive && !persistentMotionTimeoutLatched);
    assert(lastCommandAt == clockMs && persisted == 0);
    reset(); imuMode = IMU_MODE_ENABLED;
    processLine("HELLO:IMU_OFF");
    assert(messages.back() == "NACK:HELLO:IMU_MODE_LOCKED");
    // AVR millis rollover: 1001 elapsed milliseconds still expires.
    reset(UINT32_MAX - 500); clockMs = 500; processLine("frame");
    assert(persistentMotionTimeoutLatched && applied == 0);
}
'''
        execute(source)

    def test_watchdog_runs_even_without_a_complete_serial_record(self):
        firmware = (ARDUINO / "main" / "main.ino").read_text()
        loop = function(firmware, "void loop()")
        self.assertLess(loop.index("serviceMotionWatchdog();"),
                        loop.index("serviceSerialReceive();"))

    def test_pattern_selection_interrupts_continuous_test_without_pwm(self):
        firmware = (ARDUINO / "ARES" / "ARES.ino").read_text()
        source = r'''
#include <cassert>
#include <cstdint>
#include <deque>
#include <string>
#define F(x) x
struct {
    std::deque<char> input;
    int available() { return input.size(); }
    char read() { char c = input.front(); input.pop_front(); return c; }
    void println(const char *) {}
} Serial;
bool motionCancelled, standReady;
int pwmWrites, selected;
void disableAllServos() { ++pwmWrites; motionCancelled = true; }
void selectGait(uint8_t mode) { selected = mode; standReady = false; }
'''
        source += function(firmware, "bool checkEmergencyInput()")
        source += r'''
int main() {
    for (char command : std::string("123")) {
        Serial.input = {'\r', command, '\n'};
        motionCancelled = false; standReady = true; pwmWrites = selected = 0;
        assert(checkEmergencyInput());
        assert(motionCancelled && !standReady && selected == command - '0');
        assert(pwmWrites == 0);
        assert(!checkEmergencyInput()); // CRLF does not trigger another action.
    }
    for (char command : std::string("xXoO")) {
        Serial.input = {command}; motionCancelled = false; pwmWrites = 0;
        assert(checkEmergencyInput() && motionCancelled);
        assert(pwmWrites == (command == 'o' || command == 'O'));
    }
}
'''
        execute(source)

    def test_wave_table_visits_frames_above_255_and_repeats_only_steady_cycle(self):
        firmware = (ARDUINO / "ARES" / "ARES.ino").read_text()
        source = r'''
#include <cassert>
#include <cstdint>
#define F(x) x
constexpr uint16_t SIM_GAIT_FRAME_COUNT = 324, SIM_GAIT_LOOP_START = 216;
const int16_t (*selectedGaitCommands)[18] = nullptr;
struct {
    template<typename T> void print(T) {}
    template<typename T> void println(T) {}
} Serial;
uint16_t visited;
bool applySimulationFrameFromTable(const int16_t (*)[18], uint16_t frame,
                                  uint16_t count) {
    assert(count == 324); visited = frame; return true;
}
'''
        for name in ("simulationGaitFrame", "selectedGaitFrameCount", "selectedGaitLoopStart"):
            source += re.search(rf"^uint\d+_t {name} = .*;$", firmware, re.M).group(0)
        source += function(firmware, "bool applySimulationFrame(")
        source += function(firmware, "bool executeNextSimulationFrame()")
        source += r'''
int main() {
    for (uint16_t frame = 0; frame < 324; ++frame) {
        assert(executeNextSimulationFrame() && visited == frame);
    }
    assert(simulationGaitFrame == 216);
    for (uint16_t frame = 216; frame < 324; ++frame) {
        assert(executeNextSimulationFrame() && visited == frame);
    }
    assert(simulationGaitFrame == 216);
}
'''
        execute(source)


if __name__ == "__main__":
    unittest.main()
