"""Exercise production DHT scheduling and SENSOR values with a fake clock/driver."""
import re
import unittest

from test_serial_watchdog import ARDUINO, execute, function


class EnvironmentSensorTest(unittest.TestCase):
    def test_busy_serial_expires_cached_environment_and_fresh_read_recovers(self):
        firmware = (ARDUINO / "main" / "main.ino").read_text()
        source = r'''
#include <cassert>
#include <cmath>
#include <cstdint>
#include <map>
#include <string>
using std::isfinite;
using std::isnan;
uint32_t clockMs, lastDhtAt, lastCommandAt, dhtAfterAcceptedFrameAt;
uint32_t lastDhtSuccessAt;
uint32_t millis() { return clockMs; }
bool handshakeComplete = true, dhtAfterAcceptedFrame, failSafeActive;
bool frameBusy, controlBusy;
bool frameTxBusy() { return frameBusy; }
bool controlTxBusy() { return controlBusy; }
struct { int pending = 0; int available() { return pending; } } Serial;
struct {
    int reads = 0;
    float humidity = 40, temperature = 30;
    float readHumidity() { ++reads; return humidity; }
    float readTemperature() { return temperature; }
} dht;
float cachedHumidity = NAN, cachedAirTemp = NAN;
struct Value {
    bool missing = true;
    float number = NAN;
    Value &operator=(std::nullptr_t) { missing = true; return *this; }
    Value &operator=(float v) { missing = false; number = v; return *this; }
};
std::map<std::string, Value> output;
struct JsonObject { Value &operator[](const char *key) { return output[key]; } };
struct { JsonObject createNestedObject(const char *) { return {}; } } doc;
'''
        for name in ("SENSOR_INTERVAL_MS", "DHT_ACK_WINDOW_MAX_MS",
                     "DHT_QUIET_WINDOW_MS", "DHT_CACHE_MAX_AGE_MS"):
            source += re.search(rf"^#define {name} .*?$", firmware, re.M).group(0) + "\n"
        source += function(firmware, "void serviceDht()")
        serializer = function(firmware, "void prepareSensorFrame(")
        start = serializer.index('    JsonObject dht11 =')
        end = serializer.index('    JsonObject posture =', start)
        source += "\nvoid emitEnvironment() {\nconst uint32_t nowMs = millis();\n" + serializer[start:end] + "}\n"
        source += r'''
void expectMissing() {
    emitEnvironment();
    assert(output["temperature"].missing && output["humidity"].missing);
    assert(output["sampleAgeMs"].missing);
}
void expectValues() {
    emitEnvironment();
    assert(!output["temperature"].missing && !output["humidity"].missing);
    assert(output["temperature"].number == dht.temperature);
    assert(output["humidity"].number == dht.humidity);
    assert(!output["sampleAgeMs"].missing);
    assert(output["sampleAgeMs"].number == (uint32_t)(clockMs - lastDhtSuccessAt));
}
void freshAck() {
    Serial.pending = 0;
    dhtAfterAcceptedFrame = true;
    dhtAfterAcceptedFrameAt = clockMs;
    serviceDht();
}
int main() {
    // No actual measurement at boot must never become zero or a valid sample.
    clockMs = 2000; expectMissing();
    freshAck(); assert(dht.reads == 1); expectValues();
    // Continuous incoming traffic prevents the safe read slot. SENSOR may still
    // be produced: only the environment expires, rather than extending its age.
    Serial.pending = 1;
    clockMs = 7000; serviceDht(); assert(dht.reads == 1); expectValues();
    clockMs = 7001; serviceDht(); assert(dht.reads == 1); expectMissing();
    clockMs = 60000; serviceDht(); expectMissing();
    freshAck(); assert(dht.reads == 2); expectValues();
    // Either failed sensor component invalidates the pair until a fresh read.
    clockMs += 2000; dht.humidity = NAN; freshAck(); expectMissing();
    assert(lastDhtSuccessAt == 60000);
    clockMs += 2000; dht.humidity = 50; dht.temperature = INFINITY;
    freshAck(); expectMissing();
    clockMs += 2000; dht.temperature = 31; freshAck(); expectValues();
    // Unsigned millis wrap retains the same finite age rule.
    lastDhtSuccessAt = UINT32_MAX - 1000;
    clockMs = 3999; expectValues();
    clockMs = 4000; expectMissing();
}
'''
        execute(source)


if __name__ == "__main__":
    unittest.main()
