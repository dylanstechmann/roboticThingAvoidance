#!/usr/bin/env python3
"""Read-only parity tests verifying arena_sim Pico 2 firmware parameter export
and bench calibration schema compatibility against read-only firmware/pico2/config.py
and tools/bench/fit_motor.py (never mutates firmware/ or root tools/).
"""

from __future__ import annotations

import importlib.util
import json
import pathlib
import re
import unittest


REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
FIRMWARE_CONFIG_PATH = REPO_ROOT / "firmware" / "pico2" / "config.py"
FIT_MOTOR_PATH = REPO_ROOT / "tools" / "bench" / "fit_motor.py"
HARDWARE_BRIDGE_GD = REPO_ROOT / "arena_sim" / "project" / "sim_core" / "hardware_bridge.gd"
CATALOG_JSON = REPO_ROOT / "arena_sim" / "project" / "data" / "arena-catalog.json"


def _load_firmware_config():
    spec = importlib.util.spec_from_file_location("pico2_config_readonly", FIRMWARE_CONFIG_PATH)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _load_fit_motor():
    spec = importlib.util.spec_from_file_location("fit_motor_readonly", FIT_MOTOR_PATH)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class TestFirmwareParity(unittest.TestCase):
    def test_firmware_config_exists_and_exposes_all_expected_constants(self) -> None:
        self.assertTrue(FIRMWARE_CONFIG_PATH.is_file(), f"Missing {FIRMWARE_CONFIG_PATH}")
        fw = _load_firmware_config()
        bridge_src = HARDWARE_BRIDGE_GD.read_text(encoding="utf-8")

        required_constants = [
            "PWM_FREQ_HZ",
            "CONTROL_HZ",
            "ENCODER_POLL_HZ",
            "LOG_EVERY_N_TICKS",
            "COUNTS_PER_OUTPUT_REV",
            "MAX_OUTPUT_RPM",
            "AUTO_STOP_MS",
            "COMMAND_TIMEOUT_MS",
            "START_STATIC_MS",
            "WHEEL_RADIUS_M",
            "HALF_TRACK_M",
            "MAX_WHEEL_RPM",
            "MAX_ACCEL_M_S2",
            "MAX_BRAKE_M_S2",
            "MAX_YAW_ACCEL_RAD_S2",
            "LEFT_MOTOR_SIGN",
            "RIGHT_MOTOR_SIGN",
            "LEFT_ENCODER_SIGN",
            "RIGHT_ENCODER_SIGN",
            "CURRENT_SENSE_V_PER_A",
            "BATTERY_DIVIDER_RATIO",
        ]
        for key in required_constants:
            self.assertTrue(hasattr(fw, key), f"firmware/pico2/config.py missing {key}")
            self.assertIn(f'"{key}"', bridge_src, f"hardware_bridge.gd missing constant key {key}")
            self.assertIn(f"{key} = ", bridge_src, f"hardware_bridge.gd Python export missing {key}")

    def test_provisional_pins_parity(self) -> None:
        fw = _load_firmware_config()
        bridge_src = HARDWARE_BRIDGE_GD.read_text(encoding="utf-8")
        self.assertIsInstance(fw.PINS, dict)
        for pin_name, pin_num in fw.PINS.items():
            pattern = rf'"{re.escape(pin_name)}"\s*:\s*{int(pin_num)}\b'
            self.assertRegex(
                bridge_src,
                pattern,
                f"Provisional pin '{pin_name}': {pin_num} out of sync with hardware_bridge.gd",
            )

    def test_safety_and_drivetrain_mule_numbers_match(self) -> None:
        fw = _load_firmware_config()
        catalog = json.loads(CATALOG_JSON.read_text(encoding="utf-8"))
        bridge_src = HARDWARE_BRIDGE_GD.read_text(encoding="utf-8")

        # Hard GM2 / GM1 safety constants must match verbatim
        self.assertEqual(fw.PWM_FREQ_HZ, 20000)
        self.assertEqual(fw.CONTROL_HZ, 200)
        self.assertEqual(fw.ENCODER_POLL_HZ, 1000)
        self.assertEqual(fw.LOG_EVERY_N_TICKS, 4)
        self.assertEqual(fw.AUTO_STOP_MS, 178000)
        self.assertEqual(fw.COMMAND_TIMEOUT_MS, 250)
        self.assertEqual(fw.START_STATIC_MS, 5000)
        self.assertIn('"AUTO_STOP_MS": 178000', bridge_src)
        self.assertIn('"START_STATIC_MS": 5000', bridge_src)
        self.assertIn('"COMMAND_TIMEOUT_MS": 250', bridge_src)

        # Verify #4754 70:1 mule parameters derive exact firmware values:
        # 4480 CPR / 4 (PIO x1 decoding) == 1120 counts/rev; 80 mm wheel -> 0.040 m; 202 mm mule -> 0.101 m
        motors = catalog.get("motors", {})
        p4754 = motors.get("pololu_4754_70to1", {})
        cpr = int(p4754.get("output_cpr", 4480))
        self.assertEqual(cpr // 4, fw.COUNTS_PER_OUTPUT_REV)
        self.assertAlmostEqual(float(p4754.get("no_load_rpm", 150.0)), float(fw.MAX_OUTPUT_RPM), places=3)
        self.assertAlmostEqual(0.080 / 2.0, float(fw.WHEEL_RADIUS_M), places=4)
        self.assertAlmostEqual(0.202 / 2.0, float(fw.HALF_TRACK_M), places=4)
        self.assertLessEqual(float(fw.MAX_WHEEL_RPM), float(fw.MAX_OUTPUT_RPM))

        # Verify honest unvalidated disclaimer is present in hardware_bridge.gd
        self.assertIn("UNVALIDATED simulation-derived starting values", bridge_src)
        self.assertIn("Does not overwrite firmware/pico2/config.py", bridge_src)

    def test_fit_motor_v1_schema_compatible_with_hardware_bridge(self) -> None:
        fit_mod = _load_fit_motor()
        bridge_src = HARDWARE_BRIDGE_GD.read_text(encoding="utf-8")

        # Synthesize minimal valid E02 telemetry records and run fit_motor.fit() in memory
        records = []
        t_ms = 0
        for duty, rpm in [(0.4, 52.0), (0.8, 112.0)]:
            for _ in range(8):
                records.append({"t_ms": t_ms, "cmd": [duty, 0.0], "rpm": [rpm, 0.0]})
                t_ms += 20
        fitted = fit_mod.fit(records, "left")
        self.assertIn("k_rpm_per_duty", fitted)
        self.assertIn("deadband_duty", fitted)
        self.assertIn("tau_s", fitted)
        self.assertIn("rms_residual_rpm", fitted)
        self.assertGreater(fitted["k_rpm_per_duty"], 100.0)

        # Verify hardware_bridge.gd consumes exact schema & keys emitted by fit_motor.py
        fit_src = FIT_MOTOR_PATH.read_text(encoding="utf-8")
        self.assertIn('"motor-calibration/v1"', fit_src)
        self.assertIn('MOTOR_CALIBRATION_SCHEMA := "motor-calibration/v1"', bridge_src)
        self.assertIn('"k_rpm_per_duty"', bridge_src)
        self.assertIn('"deadband_duty"', bridge_src)


if __name__ == "__main__":
    unittest.main()
