"""Host tests for additive firmware/pico2/main_v2.py (idle-on-boot REPL entrypoint)."""
from __future__ import annotations

import contextlib
import json
import math
import pathlib
import struct
import subprocess
import sys
import tempfile
import types
import unittest
from unittest import mock

FIRMWARE_ROOT = pathlib.Path(__file__).resolve().parents[1]
REPO_ROOT = FIRMWARE_ROOT.parent
PICO2_DIR = FIRMWARE_ROOT / "pico2"
if str(FIRMWARE_ROOT) not in sys.path:
    sys.path.insert(0, str(FIRMWARE_ROOT))
if str(PICO2_DIR) not in sys.path:
    sys.path.insert(0, str(PICO2_DIR))

from host_tests import fakes  # noqa: E402
from host_tests.fakes import FakeHal  # noqa: E402
from host_tests.test_mission_v2 import _build_synthetic_route_dir  # noqa: E402
import config  # noqa: E402
import floor_e03  # noqa: E402
import main_v2  # noqa: E402
import preflight_v2  # noqa: E402
import route_store  # noqa: E402


class _BenchFakeHal(FakeHal):
    """FakeHal extended with optional bus voltage and ToF readings for preflight_v2 + main_v2 tests."""

    def __init__(self, *, bus_v: float | None = 12.1, tof_rays: list[float | None] | None = None) -> None:
        super().__init__(step_us=500)
        self._bus_v = bus_v
        self._tof_rays = [18.5, 22.0, 11.2, 11.4] if tof_rays is None else list(tof_rays)

    def battery_v(self) -> float | None:
        return self._bus_v

    def read_tof_rays(self) -> list[float | None]:
        return list(self._tof_rays)


def _write_test_routes(route_dir: pathlib.Path) -> None:
    route_dir.mkdir(parents=True, exist_ok=True)
    count = 8
    step_in = 0.5
    xs = [8.6 + i * step_in for i in range(count)]
    ys = [31.5] * count
    hs = [0.0] * count
    cs = [0.0] * count
    ss = [10.0] * count
    for name in preflight_v2.REQUIRED_ROUTE_NAMES:
        with open(route_dir / f"{name}.rt", "wb") as fh:
            fh.write(route_store.MAGIC)
            fh.write(struct.pack("<If", count, float(step_in)))
            for col in (xs, ys, hs, cs, ss):
                fh.write(struct.pack("<%df" % count, *col))


class TestMainV2(unittest.TestCase):
    def test_idle_safe_and_micropython_lint_clean(self) -> None:
        hal = _BenchFakeHal()
        hal.set_enabled(True)
        hal.set_duty(0.4, -0.3)
        ret = main_v2.idle(hal)
        self.assertIs(ret, hal)
        self.assertFalse(hal.enabled)
        self.assertEqual(hal.duty, (0.0, 0.0))

        lint_script = REPO_ROOT / "tools" / "micropython_lint.py"
        res = subprocess.run(
            [sys.executable, "-I", str(lint_script), str(PICO2_DIR)],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(res.returncode, 0, f"MicroPython lint failed:\n{res.stdout}\n{res.stderr}")

    def test_preflight_gate_blocks_mission_on_estop_low_bus_and_missing_rl(self) -> None:
        with tempfile.TemporaryDirectory() as tmp_dir:
            tmp = pathlib.Path(tmp_dir)
            rdir = tmp / "routes"
            _write_test_routes(rdir)

            # 1. E-stop active blocks mission before motors ever enable
            hal_estop = _BenchFakeHal()
            hal_estop.estop = True
            rep_e = main_v2.mission(
                mode="route",
                routes_dir=str(rdir),
                max_steps=40,
                hal=hal_estop,
                out_dir=str(tmp),
            )
            self.assertFalse(rep_e["ok"])
            self.assertEqual(rep_e["reason"], "preflight_failed")
            self.assertIn("safety_latch", rep_e["preflight"]["failed"])
            self.assertNotIn(True, hal_estop.enable_history)

            # 2. Low bus voltage blocks mission before motors ever enable
            hal_low = _BenchFakeHal(bus_v=8.2)
            rep_low = main_v2.mission(
                mode="route",
                routes_dir=str(rdir),
                max_steps=40,
                hal=hal_low,
                out_dir=str(tmp),
            )
            self.assertFalse(rep_low["ok"])
            self.assertEqual(rep_low["reason"], "preflight_failed")
            self.assertIn("battery_voltage", rep_low["preflight"]["failed"])
            self.assertNotIn(True, hal_low.enable_history)

            # 3. RL mode without exported/override policy fails cleanly
            hal_rl = _BenchFakeHal()
            rep_no_rl = main_v2.mission(
                mode="rl",
                routes_dir=str(rdir),
                max_steps=40,
                hal=hal_rl,
                out_dir=str(tmp),
                rl_policy_override=None,
            )
            self.assertFalse(rep_no_rl["ok"])
            self.assertEqual(rep_no_rl["reason"], "missing_rl_policy")
            self.assertFalse(hal_rl.enabled)

    def test_bench_and_floor_calibrated_runner_roundtrip(self) -> None:
        with tempfile.TemporaryDirectory() as tmp_dir:
            tmp = pathlib.Path(tmp_dir)
            hal_b = _BenchFakeHal()
            res_b = main_v2.bench(
                motor="both",
                run_id=7,
                hal=hal_b,
                out_dir=str(tmp),
                steps=(0.2, 0.4),
                hold_ms=40,
                settle_ms=10,
            )
            self.assertEqual(res_b["outcome"], "completed")
            self.assertGreaterEqual(res_b["records"], 3)
            self.assertFalse(hal_b.enabled)
            e02_lines = pathlib.Path(res_b["path"]).read_text(encoding="utf-8").strip().splitlines()
            self.assertEqual(len(e02_lines), res_b["records"])
            first_rec = json.loads(e02_lines[0])
            self.assertEqual(first_rec.get("v"), 1)
            self.assertEqual(first_rec.get("mode"), "BENCH")
            self.assertEqual({json.loads(line)["cmd"][0] for line in e02_lines}, {0.0, 0.2, 0.4})

            hal_f = _BenchFakeHal()
            res_f = main_v2.floor(
                trial="straight",
                speed_in_s=8.0,
                length_m=0.15,
                run_id=8,
                hal=hal_f,
                out_dir=str(tmp),
            )
            self.assertEqual(res_f["summary"]["result"], "completed")
            self.assertGreater(res_f["records"], 5)
            self.assertFalse(hal_f.enabled)
            self.assertTrue(pathlib.Path(res_f["path"]).is_file())

    def test_mission_route_and_rl_modes_emit_telemetry_and_mission_log(self) -> None:
        mlp_path = REPO_ROOT / "arena_sim" / "project" / "data" / "rl_mlp_sensed_pico2_cem.json"
        mlp_pol = json.loads(mlp_path.read_text(encoding="utf-8"))

        def sensor_feed(step_idx: int, _sess: object) -> dict:
            obs = {}
            if step_idx == 0:
                obs["flag"] = True
            return {
                "gyro_rad_s": 0.0,
                "tof_readings": [24.0, 24.0, 12.0, 12.0],
                "observations": obs,
            }

        with tempfile.TemporaryDirectory() as tmp_dir:
            tmp = pathlib.Path(tmp_dir)
            rdir = tmp / "routes"
            _write_test_routes(rdir)

            # Route mode
            hal_r = _BenchFakeHal()
            rep_r = main_v2.mission(
                mode="route",
                routes_dir=str(rdir),
                assigned_box=1,
                run_id=1,
                max_steps=60,
                hal=hal_r,
                out_dir=str(tmp),
                sensor_step_fn=sensor_feed,
            )
            self.assertTrue(rep_r["ok"], rep_r)
            self.assertTrue(rep_r["preflight"]["ok"])
            self.assertEqual(rep_r["steps"], 60)
            self.assertGreater(rep_r["telemetry_records"], 10)
            self.assertGreater(rep_r["mission_log_records"], 2)
            self.assertFalse(hal_r.enabled)
            ml_first = json.loads(pathlib.Path(rep_r["mission_log_path"]).read_text(encoding="utf-8").splitlines()[0])
            self.assertEqual(ml_first.get("v"), 1)
            self.assertEqual(ml_first.get("log"), "mission")

            # RL mode with bundled v18 MLP-6 weights
            hal_rl = _BenchFakeHal()
            rep_rl = main_v2.mission(
                mode="rl",
                routes_dir=str(rdir),
                assigned_box=2,
                run_id=2,
                max_steps=60,
                hal=hal_rl,
                out_dir=str(tmp),
                sensor_step_fn=sensor_feed,
                rl_policy_override=mlp_pol,
            )
            self.assertTrue(rep_rl["ok"], rep_rl)
            self.assertTrue(rep_rl["preflight"]["ok"])
            self.assertIn("rl_policy", rep_rl["preflight"]["passed"])
            self.assertEqual(rep_rl["steps"], 60)
            self.assertFalse(hal_rl.enabled)
            self.assertTrue(pathlib.Path(rep_rl["telemetry_path"]).is_file())
            self.assertTrue(pathlib.Path(rep_rl["mission_log_path"]).is_file())


@contextlib.contextmanager
def _exported_config(**values):
    """The commands load config.py with these values changed, like a config_sim_export.py from the simulator."""
    cfg = types.SimpleNamespace(**{name: value for name, value in vars(config).items() if name.isupper()})
    vars(cfg).update(values)
    with mock.patch.dict(sys.modules, {"config_sim_export": cfg}):
        yield cfg


class CommandTests(unittest.TestCase):
    """What each command makes the robot do, and whether its report says so."""

    def setUp(self) -> None:
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.tmp = folder.name
        _build_synthetic_route_dir(pathlib.Path(self.tmp))

    def mission(self, hal, **options):
        return main_v2.mission(routes_dir=self.tmp, hal=hal, out_dir=self.tmp, **options)

    def drive_mission(self, stop_step=None, stop=None):
        """A mission whose gyro follows the wheels. At `stop_step`, `stop(hal)` returns extra observations."""
        hal = _BenchFakeHal()

        def sense(step, session):
            session.supervisor.lap_length_m = 2.0  # these routes are short
            wheels = (hal.right.rpm - hal.left.rpm) / 60.0 * 2.0 * math.pi * config.WHEEL_RADIUS_M
            seen = stop(hal) if step == stop_step else {}
            return {"gyro_rad_s": wheels / (2.0 * config.HALF_TRACK_M), "observations": {"start_signal": step >= 10, **seen}}

        report = self.mission(hal, assigned_box=2, sensor_step_fn=sense)
        self.assertEqual((hal.duty, hal.enabled), ((0.0, 0.0), False))
        return report

    def test_floor_trials_measure_with_the_exported_robot(self) -> None:
        # 90 mm wheels, a 190 mm track and 50:1 motors. With config.py's values it drove 1.6 m instead of 1 m.
        with _exported_config(WHEEL_RADIUS_M=0.045, HALF_TRACK_M=0.095, COUNTS_PER_OUTPUT_REV=800) as cfg, mock.patch.object(fakes, "config", cfg):
            hal = FakeHal()
            report = main_v2.floor("straight", length_m=1.0, hal=hal, out_dir=self.tmp)
            travelled_m = (hal.left.position_rev + hal.right.position_rev) / 2 * 2 * math.pi * 0.045
            self.assertAlmostEqual(travelled_m, 1.0, delta=0.02)
            self.assertAlmostEqual(report["summary"]["distance_m"], travelled_m, delta=0.005)
            for direction, degrees in (("left", 360), ("right", -360)):
                hal = FakeHal()
                report = main_v2.floor("spin", direction, hal=hal, out_dir=self.tmp)
                turned = (hal.right.position_rev - hal.left.position_rev) * 360 * 0.045 / (2 * 0.095)
                self.assertAlmostEqual(turned, degrees, delta=5)
                self.assertAlmostEqual(report["summary"]["yaw_deg"], turned, delta=1)
        self.assertIs(floor_e03.config, config, "main.py's floor trials use the robot of config.py")

    def test_unknown_names_are_refused_before_the_motors_turn_on(self) -> None:
        for command in (
            lambda hal: main_v2.floor("circle", hal=hal, out_dir=self.tmp),
            lambda hal: main_v2.floor("spin", "up", hal=hal, out_dir=self.tmp),
            lambda hal: self.mission(hal, mode="auto"),
        ):
            hal = FakeHal()
            with self.assertRaises(ValueError):
                command(hal)
            self.assertEqual(hal.enable_history, [])
        self.assertIs(floor_e03.config, config)

    def test_a_refused_mission_turns_the_motors_off(self) -> None:
        for mode, reason in (("rl", "missing_rl_policy"), ("route", "preflight_failed")):
            hal = _BenchFakeHal(bus_v=8.2)
            hal.set_enabled(True)
            hal.set_duty(0.4, 0.4)
            report = self.mission(hal, mode=mode)
            self.assertEqual((report["ok"], report["reason"]), (False, reason))
            self.assertEqual((hal.duty, hal.enabled), ((0.0, 0.0), False))

    def test_a_finished_mission_ends_by_itself(self) -> None:
        report = self.drive_mission()
        self.assertEqual((report["state"], report["laps"], report["reason"]), ("DONE", 3, "completed"))
        log = [json.loads(line) for line in pathlib.Path(report["mission_log_path"]).read_text(encoding="utf-8").splitlines()]
        self.assertEqual((len(log), report["mission_log_dropped"]), (report["mission_log_records"], 0))
        self.assertEqual([r["state"] for r in log[-2:]], ["PARK", "DONE"])
        self.assertTrue(13.5 < log[-1]["pose"][1] < 25.5, "it parks in the assigned box")

    def test_a_stopped_mission_says_why(self) -> None:
        # The motor loop sees a stop at once. The supervisor sees one that only the observations tell about, every tenth step.
        for step, reason, state, stop in (
            (105, "estop", "ENTER", lambda hal: setattr(hal, "estop", True) or {}),
            (105, "driver_fault", "ENTER", lambda hal: setattr(hal, "fault", True) or {}),
            (110, "estop", "STOPPED", lambda hal: {"estop": True}),
        ):
            report = self.drive_mission(step, stop)
            self.assertEqual((report["reason"], report["state"], report["steps"]), (reason, state, step + 1))

    def test_a_mission_without_sensors_waits_until_the_time_is_up(self) -> None:
        hal = _BenchFakeHal(bus_v=8.2)  # would not pass the preflight, which is off
        with _exported_config(AUTO_STOP_MS=500):
            report = self.mission(hal, require_preflight=False)
        self.assertEqual((report["reason"], report["state"], report["steps"]), ("step_limit", "WAIT_START", 100))
        self.assertIsNone(report["preflight"])
        self.assertEqual((hal.left.position_rev, hal.right.position_rev), (0.0, 0.0))

    def test_a_pressed_estop_keeps_the_motors_off(self) -> None:
        hal = _BenchFakeHal()
        hal.estop = True
        report = self.mission(hal, require_preflight=False)
        self.assertEqual((report["reason"], report["steps"]), ("not_armed", 1))
        self.assertNotIn(True, hal.enable_history)

    def test_the_policy_drives_only_in_rl_mode(self) -> None:
        policy = {"weights": [0.0] * 38, "arch": "linear"}
        for mode, expected in (("route", None), ("rl", policy)):
            seen = []
            self.mission(FakeHal(), mode=mode, rl_policy_override=policy, max_steps=1, require_preflight=False,
                         sensor_step_fn=lambda step, session: seen.append(session.rl_policy) or {})
            self.assertEqual(seen, [expected])


if __name__ == "__main__":
    unittest.main()
