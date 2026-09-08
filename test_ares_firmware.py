import re
import unittest
from pathlib import Path


ARES_SOURCE = (Path(__file__).parent / "ARES" / "ARES.ino").read_text(
    encoding="utf-8"
)
MAIN_SOURCE = (Path(__file__).parent / "main" / "main.ino").read_text(
    encoding="utf-8"
)
GAIT_SOURCE = (Path(__file__).parents[1] / "RaspberryPi" / "gait.py").read_text(
    encoding="utf-8"
)


class AresI2cFailSafeContractTest(unittest.TestCase):
    def test_wire_timeout_is_configured_before_pca_initialization(self):
        setup = ARES_SOURCE.split("void setup()", 1)[1]
        self.assertIn("Wire.setWireTimeout(I2C_WIRE_TIMEOUT_US, true)", setup)
        self.assertLess(setup.index("Wire.setWireTimeout"), setup.index("pcaLeft.begin"))

    def test_timeout_latch_cannot_be_cleared_without_reset(self):
        self.assertEqual(
            1,
            len(re.findall(r"i2cBusTimedOut\s*=\s*false", ARES_SOURCE)),
        )
        latch = ARES_SOURCE.split("bool latchWireTimeout", 1)[1].split(
            "void markBoardFault", 1
        )[0]
        self.assertIn("Wire.getWireTimeoutFlag()", latch)
        self.assertIn("i2cBusTimedOut = true", latch)
        self.assertIn("hardwareReady = false", latch)
        self.assertIn("outputsEnabled = false", latch)
        self.assertIn("motionCancelled = true", latch)

    def test_motion_rejects_latched_bus_but_off_still_attempts_pwm(self):
        apply_servo = ARES_SOURCE.split("bool applyServo", 1)[1].split(
            "void disableServo", 1
        )[0]
        disable_servo = ARES_SOURCE.split("void disableServo", 1)[1].split(
            "void disableAllServos", 1
        )[0]
        self.assertIn("if (i2cBusTimedOut)", apply_servo)
        self.assertIn("setPWM", disable_servo)
        self.assertNotIn("if (i2cBusTimedOut) return", disable_servo)


class MainSerialFailSafeContractTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        def constant(name):
            match = re.search(
                rf"#define\s+{name}\s+([0-9.]+)f", MAIN_SOURCE
            )
            if match is None:
                raise AssertionError(f"missing firmware constant: {name}")
            return float(match.group(1))

        cls.max_delta = constant("MAX_FRAME_DELTA_DEG")
        cls.max_speed = constant("MAX_JOINT_SPEED_DEG_PER_SEC")
        cls.epsilon = constant("SLEW_FLOAT_EPSILON_DEG")

    def allowed_delta(self, elapsed_ms):
        return min(
            self.max_delta,
            self.max_speed * elapsed_ms / 1000.0,
        )

    def accepts_delta(self, delta, elapsed_ms):
        return delta <= self.allowed_delta(elapsed_ms) + self.epsilon

    def test_frame_delta_matches_pi_speed_and_hold_contract(self):
        delta = re.search(
            r"#define\s+MAX_FRAME_DELTA_DEG\s+([0-9.]+)f", MAIN_SOURCE
        )
        speed = re.search(
            r"MAX_JOINT_SPEED_DEG_S\s*=\s*([0-9.]+)", GAIT_SOURCE
        )
        profiles = re.search(
            r'GAIT_PROFILE_SETTINGS\s*=\s*\{.*?'
            r'"SAFE"\s*:\s*\((\d+),\s*([0-9.]+)\).*?'
            r'"NORMAL"\s*:\s*\((\d+),\s*([0-9.]+)\)',
            GAIT_SOURCE,
            re.DOTALL,
        )
        self.assertIsNotNone(delta)
        self.assertIsNotNone(speed)
        self.assertIsNotNone(profiles)
        safe_hold = float(profiles.group(2))
        normal_hold = float(profiles.group(4))
        self.assertAlmostEqual(
            float(delta.group(1)),
            float(speed.group(1)) * safe_hold,
        )
        self.assertEqual(float(speed.group(1)), self.max_speed)
        self.assertLessEqual(self.max_speed * normal_hold, self.max_delta)

    def test_time_gate_boundaries_and_fast_large_frame_rejection(self):
        self.assertFalse(self.accepts_delta(28.0, 5))
        self.assertTrue(self.accepts_delta(19.2, 80))
        self.assertFalse(self.accepts_delta(19.3, 80))
        self.assertEqual(1.2, self.allowed_delta(5))

    def test_fast_small_frames_cannot_accumulate_above_240_deg_per_second(self):
        elapsed_ms = 5
        delta = 1.2
        accepted_total = 0.0
        elapsed_total = 0
        for _ in range(200):
            self.assertTrue(self.accepts_delta(delta, elapsed_ms))
            self.assertFalse(self.accepts_delta(delta + 0.1, elapsed_ms))
            accepted_total += delta
            elapsed_total += elapsed_ms
        self.assertLessEqual(
            accepted_total / (elapsed_total / 1000.0), self.max_speed
        )

    def test_identical_neutral_frame_is_valid_immediately_after_hello(self):
        self.assertTrue(self.accepts_delta(0.0, 0))
        first_gait_delta = 1.1
        required_ms = first_gait_delta / self.max_speed * 1000.0
        self.assertLess(required_ms, 5.0)
        self.assertTrue(self.accepts_delta(first_gait_delta, 5))

    def test_firmware_uses_wrap_safe_elapsed_time_and_hard_cap(self):
        limit = MAIN_SOURCE.split("float allowedFrameDeltaDeg", 1)[1].split(
            "void commitAppliedFrame", 1
        )[0]
        self.assertIn(
            "const uint32_t elapsedMs = (uint32_t)(nowMs - lastAppliedAtMs);",
            limit,
        )
        self.assertIn("MAX_JOINT_SPEED_DEG_PER_SEC", limit)
        self.assertIn("MAX_FRAME_DELTA_DEG", limit)
        self.assertIn("SLEW_FLOAT_EPSILON_DEG", limit)

    def test_persistent_latch_region_cannot_overlap_calibration(self):
        self.assertIn("static_assert(sizeof(StoredCalibration) == 82", MAIN_SOURCE)
        self.assertIn(
            "static_assert(sizeof(PersistentMotionLatch) == 12", MAIN_SOURCE
        )
        address = MAIN_SOURCE.split("uint16_t motionLatchAddress", 1)[1].split(
            "bool motionLatchRegionSeparated", 1
        )[0]
        self.assertIn(
            "EEPROM.length() - sizeof(PersistentMotionLatch)", address
        )
        separated = MAIN_SOURCE.split("bool motionLatchRegionSeparated", 1)[1].split(
            "uint32_t motionLatchChecksum", 1
        )[0]
        self.assertIn("sizeof(StoredCalibration)", separated)
        self.assertIn("sizeof(PersistentMotionLatch)", separated)

    def test_torn_or_corrupt_persistent_record_fails_closed(self):
        load = MAIN_SOURCE.split("bool loadPersistentMotionLatch", 1)[1].split(
            "bool persistMotionTimeoutLatch", 1
        )[0]
        self.assertIn("motionLatchRecordIsClear", load)
        self.assertIn("motionLatchRecordIsValid", load)
        self.assertIn("|| !motionLatchRecordIsClear(stored)", load)

    def test_motion_timeout_is_persisted_once_before_latched_status(self):
        loop = MAIN_SOURCE.split("void loop()", 1)[1]
        timeout = loop.split(
            "if (handshakeComplete && !failSafeActive", 1
        )[1].split("// Move pending ACK/NACK", 1)[0]
        self.assertLess(
            timeout.index("persistMotionTimeoutLatch"),
            timeout.index("MOTION_HOLD_LATCHED"),
        )
        persist = MAIN_SOURCE.split("bool persistMotionTimeoutLatch", 1)[1].split(
            "bool clearPersistentMotionLatchForSupportedRecovery", 1
        )[0]
        self.assertIn("if (persistentMotionTimeoutLatched) return true;", persist)
        self.assertEqual(1, persist.count("EEPROM.put"))

    def test_reboot_loads_latch_before_any_hello_can_arm(self):
        setup = MAIN_SOURCE.split("void setup()", 1)[1].split("void loop()", 1)[0]
        self.assertIn("loadPersistentMotionLatch", setup)
        hello = MAIN_SOURCE.split("void processLine", 1)[1].split(
            "void serviceSerialReceive", 1
        )[0]
        self.assertLess(
            hello.index("persistentMotionTimeoutLatched"),
            hello.index("armStandSlowly"),
        )
        self.assertIn("NACK:HELLO:SERIAL_TIMEOUT_LATCHED", hello)

    def test_on_site_clear_requires_outputs_off_and_reset(self):
        process_line = MAIN_SOURCE.split("void processLine", 1)[1].split(
            "void serviceSerialReceive", 1
        )[0]
        clear = process_line.split(
            'strcmp(line, "CLEAR_MOTION_TIMEOUT_LATCH")', 1
        )[1].split('strcmp(line, "HELLO")', 1)[0]
        self.assertIn("servoOutputsArmed || handshakeComplete", clear)
        self.assertIn("motionLatchClearPendingReset = true", clear)
        self.assertIn("ACK:CLEAR_MOTION_TIMEOUT_LATCH:RESET_REQUIRED", clear)
        self.assertNotIn("persistentMotionTimeoutLatched = false", clear)

    def test_successful_arm_publishes_neutral_cache_after_all_writes(self):
        arm = MAIN_SOURCE.split("bool armStandSlowly", 1)[1].split(
            "bool controlTxBusy", 1
        )[0]
        self.assertIn("commitAppliedStand();", arm)
        self.assertGreater(
            arm.index("commitAppliedStand();"), arm.rindex("setPWM")
        )
        self.assertLess(
            arm.index("commitAppliedStand();"),
            arm.index("servoOutputsArmed = true;"),
        )

    def test_frame_cache_and_watchdog_commit_only_after_full_apply(self):
        command = MAIN_SOURCE.split("bool processCommand", 1)[1].split(
            "void processLine", 1
        )[0]
        self.assertLess(
            command.index("frameWithinSlewLimit"), command.index("setAllServos")
        )
        self.assertLess(
            command.index("setAllServos"), command.index("commitAppliedFrame")
        )
        self.assertLess(
            command.index("commitAppliedFrame"), command.index("lastCommandAt = millis()")
        )
        self.assertEqual(1, command.count("frameValidatedAtMs = millis()"))

        hardware_apply = MAIN_SOURCE.split("bool setAllServos", 1)[1].split(
            "bool standDefault", 1
        )[0]
        self.assertNotIn("commitAppliedFrame", hardware_apply)
        self.assertNotIn("lastCommandAt", hardware_apply)
        self.assertNotIn("lastAppliedAtMs", hardware_apply)

        stand = MAIN_SOURCE.split("bool standDefault", 1)[1].split(
            "bool armStandSlowly", 1
        )[0]
        self.assertLess(
            stand.index("setAllServos"), stand.index("commitAppliedFrame")
        )

    def test_slew_rejection_occurs_before_any_pwm_write(self):
        command = MAIN_SOURCE.split("bool processCommand", 1)[1].split(
            "void processLine", 1
        )[0]
        self.assertIn('reason = "SLEW_LIMIT"; return false;', command)
        self.assertLess(
            command.index('reason = "SLEW_LIMIT"'), command.index("setAllServos")
        )

    def test_non_neutral_timeout_latches_hello_and_frames(self):
        command = MAIN_SOURCE.split("bool processCommand", 1)[1].split(
            "void processLine", 1
        )[0]
        hello = MAIN_SOURCE.split("void processLine", 1)[1].split(
            "void serviceSerialReceive", 1
        )[0]
        self.assertIn("failSafeActive && !lastAppliedWasNeutralStand", command)
        self.assertIn('reason = "SERIAL_TIMEOUT_LATCHED"', command)
        self.assertIn("failSafeActive && !lastAppliedWasNeutralStand", hello)
        self.assertIn("NACK:HELLO:SERIAL_TIMEOUT_LATCHED", hello)

    def test_timeout_holds_without_stand_or_torque_off(self):
        loop = MAIN_SOURCE.split("void loop()", 1)[1]
        timeout = loop.split(
            "if (handshakeComplete && !failSafeActive", 1
        )[1].split("// Move pending ACK/NACK", 1)[0]
        self.assertIn("STATUS:SERIAL_TIMEOUT:IDLE_HOLD", timeout)
        self.assertIn("STATUS:SERIAL_TIMEOUT:MOTION_HOLD_LATCHED", timeout)
        self.assertNotIn("standDefault", timeout)
        self.assertNotIn("disableAvailableServoOutputs", timeout)
        self.assertNotIn("setPWM", timeout)

    def test_ping_is_diagnostic_only(self):
        process_line = MAIN_SOURCE.split("void processLine", 1)[1].split(
            "void serviceSerialReceive", 1
        )[0]
        ping = re.search(
            r'if \(strcmp\(line, "PING"\) == 0\)\s*\{([^}]*)\}',
            process_line,
        )
        self.assertIsNotNone(ping)
        self.assertIn('queueControl("ACK:PING")', ping.group(1))
        self.assertNotIn("lastCommandAt", ping.group(1))
        self.assertNotIn("failSafeActive", ping.group(1))
        self.assertNotIn("commitApplied", ping.group(1))


if __name__ == "__main__":
    unittest.main()
