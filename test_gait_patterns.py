"""Offline trajectory checks and execution of ARES.ino with fake hardware."""
import importlib.util
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location('gait_tables', ROOT / 'tools/generate_gait_tables.py')
generator = importlib.util.module_from_spec(spec)
spec.loader.exec_module(generator)
from gait import TripodGaitPlanner, to_servo_commands, neutral_foot
from posture import PostureCompensator, PostureConfig


class GaitTableTest(unittest.TestCase):
    def test_generated_tables_are_reproducible(self):
        self.assertEqual(generator.generate(), (ROOT / 'ARES/additional_gaits.h').read_text())

    def test_support_count_bounds_and_repeat_seam(self):
        source = (ROOT / 'ARES/additional_gaits.h').read_text()
        for mode, lifted in [('RIPPLE', 2), ('WAVE', 1)]:
            with self.subTest(mode=mode):
                planner = TripodGaitPlanner(gait_mode=mode,
                    posture_compensator=PostureCompensator(config=PostureConfig(enabled=False)))
                count = planner.cycle_frame_count
                body = re.search(rf'{mode}_COMMANDS.*?= \{{(.*?)\n\}};', source, re.S).group(1)
                rows = [[int(v) for v in re.findall(r'-?\d+', row)]
                        for row in re.findall(r'\{([^{}]+)\}', body)]
                self.assertEqual(len(rows), 3 * count)
                previous = [0, -395, 351] * 3 + [0, 395, -351] * 3
                for frame in range(4 * count):
                    positions, angles = planner.next_frame(-1.0)
                    commands = to_servo_commands(angles)
                    self.assertIsNotNone(commands)
                    actual = [round(v * 10) for leg in commands for v in leg]
                    index = frame if frame < 3 * count else 2 * count + frame % count
                    self.assertEqual(actual, rows[index])
                    airborne = sum(p[2] > neutral_foot(i)[2] + 1e-6
                                   for i, p in enumerate(positions))
                    self.assertEqual(airborne, 0 if (frame + 1) % 18 == 0 else lifted)
                    self.assertLessEqual(max(abs(a-b) for a,b in zip(actual, previous)), 192)
                    previous = actual

    @unittest.skipUnless(shutil.which('g++'), 'g++ is needed for firmware host execution')
    def test_firmware_selection_loop_stop_and_range_checks(self):
        stub = r'''
#pragma once
#include <cstdint>
#include <cstring>
#include <cmath>
#include <string>
#include <vector>
#define F(x) x
#define HEX 16
template<class T> T constrain(T x, T lo, T hi) { return x < lo ? lo : x > hi ? hi : x; }
#define PROGMEM
inline int16_t pgm_read_word(const int16_t* p) { return *p; }
inline float pgm_read_float(const float* p) { return *p; }
inline unsigned long ticks = 0;
inline unsigned long interruptAt = ~0UL;
inline char interruptCommand = 'X';
inline unsigned long millis() { return ticks; }
inline void delay(unsigned long ms) { ticks += ms; }
struct SerialMock {
  std::string input;
  void begin(int) {}
  int available() {
    if (ticks >= interruptAt) { input += interruptCommand; interruptAt = ~0UL; }
    return input.size();
  }
  char read() { char c=input[0]; input.erase(0,1); return c; }
  template<class... T> void print(T...) {}
  template<class... T> void println(T...) {}
};
inline SerialMock Serial;
struct WireMock {
  bool timeout = false;
  void begin() {}
  void setWireTimeout(unsigned long, bool) {}
  bool getWireTimeoutFlag() { return timeout; }
  void clearWireTimeoutFlag() { timeout = false; }
};
inline WireMock Wire;
struct EEPROMMock {
  template<class T> void get(int, T &v) { memset(&v, 0, sizeof(v)); }
  template<class T> void put(int, const T&) {}
};
inline EEPROMMock EEPROM;
inline int writes = 0;
struct PwmWrite { int address, channel, value; unsigned long time; };
inline std::vector<PwmWrite> pwmWrites;
inline int failAtWrite = -1;
class Adafruit_PWMServoDriver {
 int address;
 public:
  Adafruit_PWMServoDriver(int address) : address(address) {}
  bool begin() { return true; }
  void setPWMFreq(int) {}
  uint8_t setPWM(int channel, int, int value) {
    pwmWrites.push_back({address, channel, value, ticks});
    return ++writes == failAtWrite ? 1 : 0;
  }
};
'''
        harness = r'''
#include <cassert>
#include "ARES.ino"
int main() {
  setup();
  assert(!outputsEnabled);
  // S from power-off: nine channels per tripod, no inter-channel delay.
  servoCalibration[LEFT][0][FEMUR].trimDeg = 5;
  pwmWrites.clear();
  const auto enabledAt = ticks;
  Serial.input = "S"; loop();
  assert(outputsEnabled && !standReady && simulationGaitFrame == 0);
  assert(pwmWrites.size() == 18);
  const int expectedLegs[] = {0, 4, 2, 3, 1, 5};
  for (int i = 0; i < 18; ++i) {
    const int leg = expectedLegs[i / 3];
    const auto &w = pwmWrites[i];
    assert(w.address == (leg < 3 ? 0x40 : 0x41));
    assert(w.channel == (leg % 3) * 3 + i % 3 && w.value == 307);
    assert(w.time == enabledAt + (i / 9) * ENABLE_TRIPOD_DELAY_MS);
  }
  // Powered S interpolates A first while B keeps its previous commands.
  for (int b=0; b<2; ++b) for (int s=0; s<3; ++s)
    for (int j=0; j<3; ++j) currentCommand[b][s][j] += 6;
  float held[2][3][3]; copyCurrent(held);
  pwmWrites.clear();
  Serial.input = "s"; loop();
  assert(pwmWrites.size() == 2 * SLOW_LERP_STEPS * 18);
  for (int step=0; step<SLOW_LERP_STEPS; ++step) {
    for (int leg : {3, 1, 5}) for (int j=0; j<3; ++j) {
      uint16_t expected;
      assert(commandToPwm(held[leg/3][leg%3][j], leg/3, leg%3, j, expected));
      assert(pwmWrites[step*18 + leg*3+j].value == expected);
    }
  }
  for (const auto &w : std::vector<PwmWrite>(pwmWrites.end()-18, pwmWrites.end()))
    assert(w.value == 307);
  // Abort during either group's enable settling; partial arming must turn off.
  for (char stop : {'X', 'O'}) for (int group=0; group<2; ++group) {
    disableAllServos(); pwmWrites.clear();
    interruptAt = ticks + group * ENABLE_TRIPOD_DELAY_MS + 1;
    interruptCommand = stop;
    assert(!slowMechanicalNeutral() && !outputsEnabled && !standReady);
    int active = 0;
    for (const auto &w : pwmWrites) if (w.value != 0) ++active;
    assert(active == (group+1)*9);
  }
  // Every channel write failure leaves S unarmed.
  for (int failure=1; failure<=18; ++failure) {
    hardwareReady = true; boardReady[0] = boardReady[1] = true;
    failAtWrite = writes + failure;
    assert(!slowMechanicalNeutral() && !outputsEnabled && !standReady);
    failAtWrite = -1;
  }
  hardwareReady = true; boardReady[0] = boardReady[1] = true;
  assert(slowStand());
  interruptAt = ticks + 1; interruptCommand = 'X';
  assert(!slowMechanicalNeutral() && outputsEnabled && !standReady);
  interruptAt = ticks + 1; interruptCommand = 'O';
  assert(!slowMechanicalNeutral() && !outputsEnabled && !standReady);
  servoCalibration[LEFT][0][FEMUR].trimDeg = 0;
  for (uint8_t mode = 1; mode <= 3; ++mode) {
    const int before = writes;
    Serial.input = std::string(1, '0' + mode); loop();
    assert(writes == before && !standReady);
    assert(!executeNextSimulationFrame());
    assert(writes == before);
    assert(slowStand());
    for (int i=0; i<selectedGaitFrameCount; ++i) assert(executeNextSimulationFrame());
    assert(simulationGaitFrame == selectedGaitLoopStart);
    assert(executeNextSimulationFrame());
    Serial.input = "X";
    assert(!executeNextSimulationFrame() && motionCancelled && outputsEnabled);
    Serial.input = "O";
    assert(!executeNextSimulationFrame() && !outputsEnabled);
    assert(!executeNextSimulationFrame());
    assert(slowStand());
    const float oldTrim = servoCalibration[0][0][1].trimDeg;
    servoCalibration[0][0][1].trimDeg = -1000;
    const int rangeBefore = writes;
    assert(!executeNextSimulationFrame() && writes == rangeBefore);
    assert(!simulationGaitFitsCalibration(false));
    servoCalibration[0][0][1].trimDeg = oldTrim;
    runOneSimulationCycle();
    assert(standReady && simulationGaitFrame == 0);
  }
  Wire.timeout = true;
  assert(latchWireTimeout());
  assert(!slowStand() && !slowMechanicalNeutral() && !executeNextSimulationFrame());
}
'''
        with tempfile.TemporaryDirectory() as directory:
            temp = Path(directory)
            (temp / 'avr').mkdir()
            (temp / 'Arduino.h').write_text(stub)
            for name in ['Wire.h', 'EEPROM.h', 'Adafruit_PWMServoDriver.h', 'avr/pgmspace.h']:
                (temp / name).write_text('#include <Arduino.h>\n')
            (temp / 'test.cpp').write_text(harness)
            result = subprocess.run(['g++', '-std=c++17', '-I', str(temp), '-I', str(ROOT / 'ARES'),
                str(temp / 'test.cpp'), '-o', str(temp / 'test')], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)
            subprocess.run([str(temp / 'test')], check=True, timeout=10)


if __name__ == '__main__':
    unittest.main()
