"""Run the production EEPROM loader and arm boundary against fake EEPROM/PWM."""
import re
import unittest

from test_serial_watchdog import ARDUINO, execute, function


class CalibrationGateTest(unittest.TestCase):
    def test_missing_corrupt_and_invalid_records_never_energize_outputs(self):
        firmware = (ARDUINO / "main" / "main.ino").read_text()
        source = r'''
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
using std::isfinite;
'''
        for name in ("CALIBRATION_MAGIC", "CALIBRATION_VERSION", "ARM_CHANNEL_DELAY_MS"):
            source += re.search(rf"^#define {name} .*?$", firmware, re.M).group(0) + "\n"
        start = firmware.index("struct ServoCalibration {")
        end = firmware.index("struct __attribute__((packed)) PersistentMotionLatch")
        source += firmware[start:end]
        source += r'''
struct {
    StoredCalibration stored;
    void get(int address, StoredCalibration &target) {
        assert(address == 0); target = stored;
    }
} EEPROM;
bool calibrationLoaded = false, servoHardwareReady = true, servoOutputsArmed;
int pwmWrites, standCommits;
const float STAND_COMMAND[2][3] = {{0,-39.5,35.1},{0,39.5,-35.1}};
bool angleToCalibratedPwm(float, uint8_t, uint8_t, uint8_t, uint16_t &pwm) {
    pwm = 307; return true;
}
struct Driver { int setPWM(int, int, int) { ++pwmWrites; return 0; } } driver;
Driver &servoDriver(uint8_t) { return driver; }
void markServoBoardFault(uint8_t) { assert(false); }
void disableAvailableServoOutputs() { assert(false); }
void delay(unsigned long) {}
void commitAppliedStand() { ++standCommits; }
'''
        source += function(firmware, "uint32_t calibrationChecksum(")
        source += function(firmware, "bool loadStoredCalibration()")
        source += function(firmware, "bool armStandSlowly()")
        source += r'''
void expectRefused() {
    calibrationLoaded = loadStoredCalibration();
    assert(!calibrationLoaded);
    assert(!armStandSlowly() && !servoOutputsArmed);
    assert(pwmWrites == 0 && standCommits == 0);
    // Failed records cannot leave a partially applied set of trims.
    for (auto &board : servoCalibration)
        for (auto &leg : board)
            for (auto &joint : leg) assert(joint.trimDeg == 0);
}
StoredCalibration validRecord() {
    StoredCalibration record = {};
    record.magic = CALIBRATION_MAGIC; record.version = CALIBRATION_VERSION;
    record.trims[1][2][2] = 1.5f;
    record.checksum = calibrationChecksum(record);
    return record;
}
int main() {
    memset(&EEPROM.stored, 0xff, sizeof(EEPROM.stored)); expectRefused();
    EEPROM.stored = {}; expectRefused();
    EEPROM.stored = validRecord(); ++EEPROM.stored.version; expectRefused();
    EEPROM.stored = validRecord(); EEPROM.stored.checksum ^= 1; expectRefused();
    for (float invalid : {NAN, INFINITY, 30.1f, -30.1f}) {
        EEPROM.stored = validRecord(); EEPROM.stored.trims[1][2][2] = invalid;
        EEPROM.stored.checksum = calibrationChecksum(EEPROM.stored); expectRefused();
    }
    EEPROM.stored = validRecord(); calibrationLoaded = loadStoredCalibration();
    assert(calibrationLoaded && servoCalibration[1][2][2].trimDeg == 1.5f);
    assert(armStandSlowly() && servoOutputsArmed);
    assert(pwmWrites == 18 && standCommits == 1);
    assert(armStandSlowly() && pwmWrites == 18); // No repeat initial activation.
}
'''
        source = '#include <initializer_list>\n' + source
        execute(source)


if __name__ == "__main__":
    unittest.main()
