"""Host tests for additive firmware/pico2/main_v2.py (idle-on-boot REPL entrypoint)."""
from __future__ import annotations

import json
import pathlib
import struct
import subprocess
import sys
import tempfile
import unittest

FIRMWARE_ROOT = pathlib.Path(__file__).resolve().parents[1]
REPO_ROOT = FIRMWARE_ROOT.parent
PICO2_DIR = FIRMWARE_ROOT / "pico2"
if str(FIRMWARE_ROOT) not in sys.path:
    sys.path.insert(0, str(FIRMWARE_ROOT))
if str(PICO2_DIR) not in sys.path:
    sys.path.insert(0, str(PICO2_DIR))

from host_tests.fakes import FakeHal  # noqa: E402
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


if __name__ == "__main__":
    unittest.main()
