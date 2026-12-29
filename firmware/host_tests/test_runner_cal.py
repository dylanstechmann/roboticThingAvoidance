# Host tests for the additive calibrated runner (firmware/pico2/runner_cal.py).
# Verifies default parity with runner.py, asymmetric L/R motor-calibration/v1 loading,
# exported config_sim_export-style kinematics, 16-bit PWM quantization, and safety latches.
import json
import math
import os
import pathlib
import sys
import types
import unittest

import bench_e02
import config
from host_tests.fakes import FakeHal, SimMotor
from runner import Runner
from runner_cal import CalibratedRunner, load_motor_calibration

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))
import micropython_lint  # noqa: E402
import telemetry_schema  # noqa: E402


def _make_cfg_namespace(**overrides):
    ns = types.SimpleNamespace()
    for name in (
        "CONTROL_HZ",
        "COUNTS_PER_OUTPUT_REV",
        "MAX_OUTPUT_RPM",
        "AUTO_STOP_MS",
        "COMMAND_TIMEOUT_MS",
        "LOG_EVERY_N_TICKS",
        "WHEEL_RADIUS_M",
        "HALF_TRACK_M",
        "MAX_WHEEL_RPM",
        "MAX_ACCEL_M_S2",
        "MAX_BRAKE_M_S2",
        "MAX_YAW_ACCEL_RAD_S2",
    ):
        setattr(ns, name, getattr(config, name))
    for k, v in overrides.items():
        setattr(ns, k, v)
    return ns


class CalibratedRunnerTests(unittest.TestCase):
    def test_default_config_matches_runner_bit_for_bit(self):
        hal_base = FakeHal()
        hal_cal = FakeHal()
        base = Runner(hal_base, mode="DRIVE", telemetry_capacity=500)
        cal = CalibratedRunner(hal_cal, mode="DRIVE", telemetry_capacity=500)

        self.assertFalse(cal.calibration["calibrated"])
        self.assertTrue(base.arm())
        self.assertTrue(cal.arm())

        for i in range(100):
            v = 0.25 if i < 60 else 0.10
            w = 0.35 if i >= 30 else 0.0
            base.drive(v, w)
            cal.drive(v, w)
            self.assertEqual(cal.applied, base.applied)
            self.assertEqual(cal.rpm, base.rpm)
            self.assertEqual(cal.left.output, base.left.output)
            self.assertEqual(cal.right.output, base.right.output)
            self.assertEqual(cal.shaper.speed, base.shaper.speed)
            self.assertEqual(cal.shaper.yaw_rate, base.shaper.yaw_rate)

        lines = []
        cal.log.dump(lines.append, json.dumps)
        self.assertGreater(len(lines), 10)
        for line in lines:
            self.assertEqual(telemetry_schema.validate(json.loads(line)), [])

    def test_load_motor_calibration_supports_all_v1_formats(self):
        cfg_asym = _make_cfg_namespace(
            LEFT_K_RPM_PER_DUTY=168.0,
            RIGHT_K_RPM_PER_DUTY=132.0,
            LEFT_DEADBAND_DUTY=0.04,
            RIGHT_DEADBAND_DUTY=0.08,
            LEFT_TAU_S=0.035,
            RIGHT_TAU_S=0.075,
        )
        c_mod = load_motor_calibration(cfg_asym)
        self.assertTrue(c_mod["calibrated"])
        self.assertAlmostEqual(c_mod["k_rpm_per_duty_l"], 168.0)
        self.assertAlmostEqual(c_mod["k_rpm_per_duty_r"], 132.0)
        self.assertAlmostEqual(c_mod["deadband_duty_l"], 0.04)
        self.assertAlmostEqual(c_mod["deadband_duty_r"], 0.08)
        self.assertAlmostEqual(c_mod["tau_s_l"], 0.035)
        self.assertAlmostEqual(c_mod["tau_s_r"], 0.075)

        paired_list = [
            {"schema": "motor-calibration/v1", "side": "left", "k_rpm_per_duty": 166.0, "deadband_duty": 0.03, "tau_s": 0.04},
            {"schema": "motor-calibration/v1", "side": "right", "k_rpm_per_duty": 134.0, "deadband_duty": 0.07, "tau_s": 0.07},
        ]
        c_list = load_motor_calibration(motor_cal=paired_list)
        self.assertAlmostEqual(c_list["k_rpm_per_duty_l"], 166.0)
        self.assertAlmostEqual(c_list["k_rpm_per_duty_r"], 134.0)
        self.assertAlmostEqual(c_list["deadband_duty_l"], 0.03)
        self.assertAlmostEqual(c_list["deadband_duty_r"], 0.07)

        paired_dict = {
            "schema": "caliper-bench/1",
            "motor_calibration": {
                "left": {"k_rpm_per_duty": 160.0, "deadband_duty": 0.035},
                "right": {"k_rpm_per_duty": 140.0, "deadband_duty": 0.065},
            },
        }
        c_dict = load_motor_calibration(motor_cal=paired_dict)
        self.assertAlmostEqual(c_dict["k_rpm_per_duty_l"], 160.0)
        self.assertAlmostEqual(c_dict["k_rpm_per_duty_r"], 140.0)
        self.assertAlmostEqual(c_dict["deadband_duty_l"], 0.035)
        self.assertAlmostEqual(c_dict["deadband_duty_r"], 0.065)

        flat_dict = {"k_rpm_per_duty_l": 162.0, "k_rpm_per_duty_r": 138.0, "deadband_duty_l": -0.02, "deadband_duty_r": 0.05}
        c_flat = load_motor_calibration(motor_cal=flat_dict)
        self.assertAlmostEqual(c_flat["k_rpm_per_duty_l"], 162.0)
        self.assertAlmostEqual(c_flat["k_rpm_per_duty_r"], 138.0)
        self.assertAlmostEqual(c_flat["deadband_duty_l"], 0.0)
        self.assertAlmostEqual(c_flat["deadband_duty_r"], 0.05)

        single_left = {"schema": "motor-calibration/v1", "side": "left", "k_rpm_per_duty": 165.0, "deadband_duty": 0.04}
        c_one = load_motor_calibration(motor_cal=single_left)
        self.assertAlmostEqual(c_one["k_rpm_per_duty_l"], 165.0)
        self.assertAlmostEqual(c_one["k_rpm_per_duty_r"], config.MAX_OUTPUT_RPM)

    def test_asymmetric_calibration_reduces_wheel_drift_on_asymmetric_plant(self):
        def _make_asym_hal():
            hal = FakeHal(step_us=1000)
            hal.left = SimMotor(rpm_per_duty=172.0, tau_s=0.06, deadband=0.02)
            hal.right = SimMotor(rpm_per_duty=125.0, tau_s=0.06, deadband=0.09)
            return hal

        hal_unc = _make_asym_hal()
        r_unc = Runner(hal_unc, mode="DRIVE", telemetry_capacity=300)
        self.assertTrue(r_unc.arm())

        hal_cal = _make_asym_hal()
        cfg_asym = _make_cfg_namespace(
            LEFT_K_RPM_PER_DUTY=172.0,
            RIGHT_K_RPM_PER_DUTY=125.0,
            LEFT_DEADBAND_DUTY=0.02,
            RIGHT_DEADBAND_DUTY=0.09,
        )
        r_cal = CalibratedRunner(hal_cal, mode="DRIVE", telemetry_capacity=300, cfg=cfg_asym)
        self.assertTrue(r_cal.arm())

        for _ in range(80):
            r_unc.drive(0.28, 0.0)
            r_cal.drive(0.28, 0.0)

        self.assertGreater(r_cal.applied[1], r_cal.applied[0] + 0.08)
        unc_drift = abs(r_unc.last_counts[0] - r_unc.last_counts[1])
        cal_drift = abs(r_cal.last_counts[0] - r_cal.last_counts[1])
        self.assertLess(cal_drift, unc_drift * 0.5, f"Expected calibrated drift {cal_drift} << uncalibrated {unc_drift}")

    def test_custom_config_and_16bit_pwm_quantization(self):
        cfg_custom = _make_cfg_namespace(
            COUNTS_PER_OUTPUT_REV=1600,
            WHEEL_RADIUS_M=0.030,
            HALF_TRACK_M=0.095,
            MAX_WHEEL_RPM=90.0,
            LEFT_K_RPM_PER_DUTY=166.0,
            RIGHT_K_RPM_PER_DUTY=134.0,
            LEFT_DEADBAND_DUTY=0.036,
            RIGHT_DEADBAND_DUTY=0.072,
            CONTROL_HZ=100,
            AUTO_STOP_MS=1000,
            COMMAND_TIMEOUT_MS=50,
        )
        hal = FakeHal()
        r = CalibratedRunner(hal, mode="DRIVE", telemetry_capacity=200, cfg=cfg_custom, quantize_pwm_16bit=True)
        self.assertEqual(r.counts_per_rev, 1600)
        self.assertAlmostEqual(r.shaper.wheel_radius, 0.030)
        self.assertAlmostEqual(r.shaper.half_track, 0.095)
        self.assertEqual(r.period_us, 10000)
        self.assertEqual((r.safety.auto_stop_ms, r.safety.command_timeout_ms), (1000, 50))
        for wheel, k_rpm, deadband in ((r.left, 166.0, 0.036), (r.right, 134.0, 0.072)):
            self.assertEqual((wheel.kff, wheel.static_duty), (1.0 / k_rpm, deadband))
        for exact, sent in zip((0.3, -0.7), r._quantize_duty((0.3, -0.7))):
            self.assertAlmostEqual(sent, exact, delta=0.5 / 65535)
        self.assertTrue(r.arm())
        r.step((60.0, 60.0), closed_loop=True)
        for d in r.applied:
            self.assertAlmostEqual(d * 65535.0, round(d * 65535.0), places=9)

    def test_safety_latch_and_bench_script_compatible(self):
        hal = FakeHal()
        r = CalibratedRunner(hal, mode="BENCH", telemetry_capacity=500)
        outcome = bench_e02.run(r, "both", steps=(0.5,), hold_ms=400, settle_ms=100)
        self.assertEqual(outcome, "completed")
        self.assertFalse(hal.enabled)
        self.assertEqual(hal.duty, (0.0, 0.0))

        hal2 = FakeHal()
        r2 = CalibratedRunner(hal2, mode="DRIVE", telemetry_capacity=100)
        self.assertTrue(r2.arm())
        r2.drive(0.2, 0.0)
        hal2.estop = True
        r2.drive(0.2, 0.0)
        self.assertEqual(r2.safety.stop_reason, "estop")
        self.assertEqual(r2.applied, (0.0, 0.0))
        self.assertFalse(hal2.enabled)
        hal2.estop = False
        r2.drive(0.2, 0.0)
        self.assertEqual(r2.applied, (0.0, 0.0))

    def test_rejects_invalid_calibration_values(self):
        bad_payloads = [
            {"k_rpm_per_duty": 99999.0},
            {"k_rpm_per_duty": float("nan")},
            {"k_rpm_per_duty": 150.0, "deadband_duty": 0.99},
            {"side": "center", "k_rpm_per_duty": 150.0},
            {"unrelated_key": 123},
            [],
        ]
        for payload in bad_payloads:
            with self.assertRaises(ValueError, msg=f"Expected ValueError for {payload!r}"):
                load_motor_calibration(motor_cal=payload)

        bad_cfg = _make_cfg_namespace(LEFT_K_RPM_PER_DUTY=-5.0)
        with self.assertRaises(ValueError):
            load_motor_calibration(bad_cfg)

    def test_micropython_lint_is_clean(self):
        self.assertEqual(micropython_lint.lint(ROOT / "firmware" / "pico2"), [])


if __name__ == "__main__":
    unittest.main()
