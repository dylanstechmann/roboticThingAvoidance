"""Host tests for additive firmware/pico2/preflight_v2.py (bench bring-up verifier)."""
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
if str(PICO2_DIR) not in sys.path:
    sys.path.insert(0, str(PICO2_DIR))

import preflight_v2  # noqa: E402
import route_store  # noqa: E402


class _MockBenchHal:
    def __init__(
        self,
        *,
        bus_v: float = 12.1,
        estop: bool = False,
        fault: bool = False,
        sign_l: float = 1.0,
        sign_r: float = 1.0,
        gain_l: float = 650.0,
        gain_r: float = 640.0,
        tof_rays: list[float | None] | None = None,
    ) -> None:
        self.bus_v = bus_v
        self.estop = estop
        self.fault = fault
        self.sign_l = sign_l
        self.sign_r = sign_r
        self.gain_l = gain_l
        self.gain_r = gain_r
        self.tof_rays = [18.5, 22.0, 11.2, 11.4] if tof_rays is None else list(tof_rays)
        self.duty_l = 0.0
        self.duty_r = 0.0
        self.acc_l = 0.0
        self.acc_r = 0.0
        self.max_duty_seen = 0.0

    def read_bus_voltage_v(self) -> float:
        return self.bus_v

    def estop_pressed(self) -> bool:
        return self.estop

    def driver_fault(self) -> bool:
        return self.fault

    def set_duty(self, left: float, right: float) -> None:
        self.duty_l = float(left)
        self.duty_r = float(right)
        self.max_duty_seen = max(self.max_duty_seen, abs(self.duty_l), abs(self.duty_r))

    def stop(self) -> None:
        self.duty_l = 0.0
        self.duty_r = 0.0

    def step(self, dt_s: float) -> None:
        self.acc_l += self.sign_l * self.duty_l * self.gain_l * dt_s
        self.acc_r += self.sign_r * self.duty_r * self.gain_r * dt_s

    def read_encoders(self) -> tuple[int, int]:
        return int(self.acc_l), int(self.acc_r)

    def read_tof_rays(self) -> list[float | None]:
        return list(self.tof_rays)


def _write_dummy_routes(route_dir: pathlib.Path) -> None:
    route_dir.mkdir(parents=True, exist_ok=True)
    count = 6
    step_in = 0.5
    xs = [10.0 + i * step_in for i in range(count)]
    ys = [12.0] * count
    hs = [0.0] * count
    cs = [0.0] * count
    ss = [8.0] * count
    for name in preflight_v2.REQUIRED_ROUTE_NAMES:
        with open(route_dir / f"{name}.rt", "wb") as fh:
            fh.write(route_store.MAGIC)
            fh.write(struct.pack("<If", count, float(step_in)))
            for col in (xs, ys, hs, cs, ss):
                fh.write(struct.pack("<%df" % count, *col))


class TestPreflightV2(unittest.TestCase):
    def test_nominal_preflight_passes_with_routes_and_bundled_mlp6_policy(self) -> None:
        hal = _MockBenchHal()
        mlp_path = REPO_ROOT / "arena_sim" / "project" / "data" / "rl_mlp_sensed_pico2_cem.json"
        mlp_pol = json.loads(mlp_path.read_text(encoding="utf-8"))
        with tempfile.TemporaryDirectory() as tmp_dir:
            rdir = pathlib.Path(tmp_dir) / "routes"
            _write_dummy_routes(rdir)
            rep = preflight_v2.run_bench_preflight(hal, route_dir=str(rdir), rl_policy=mlp_pol)
        self.assertTrue(rep["ok"], f"Expected preflight pass, got: {rep}")
        self.assertEqual(rep["failed"], [])
        self.assertEqual(len(rep["passed"]), 6)
        self.assertEqual(hal.duty_l, 0.0)
        self.assertEqual(hal.duty_r, 0.0)
        self.assertGreater(hal.max_duty_seen, 0.1)

    def test_estop_blocks_motor_nudge_completely(self) -> None:
        hal = _MockBenchHal(estop=True)
        rep = preflight_v2.run_bench_preflight(hal)
        self.assertFalse(rep["ok"])
        self.assertIn("safety_latch", rep["failed"])
        self.assertEqual(hal.max_duty_seen, 0.0, "E-stop must prevent any motor nudge duty")
        self.assertEqual(hal.duty_l, 0.0)
        self.assertEqual(hal.duty_r, 0.0)

    def test_inverted_encoder_polarity_and_low_battery_are_flagged(self) -> None:
        hal_inv = _MockBenchHal(sign_r=-1.0)
        rep_inv = preflight_v2.run_bench_preflight(hal_inv)
        self.assertFalse(rep_inv["ok"])
        self.assertIn("encoder_nudge", rep_inv["failed"])
        self.assertEqual(hal_inv.duty_l, 0.0)
        self.assertEqual(hal_inv.duty_r, 0.0)

        hal_low = _MockBenchHal(bus_v=7.8)
        rep_low = preflight_v2.run_bench_preflight(hal_low)
        self.assertFalse(rep_low["ok"])
        self.assertIn("battery_voltage", rep_low["failed"])
        self.assertEqual(hal_low.max_duty_seen, 0.0, "Low bus voltage must skip motor nudge")

    def test_bad_tof_and_bad_rl_weights_fail_cleanly(self) -> None:
        hal_tof = _MockBenchHal(tof_rays=[0.0, float("nan"), -1.0])
        bad_pol = {"arch": "mlp", "hidden_dim": 6, "weights": [0.1, 0.2]}
        rep = preflight_v2.run_bench_preflight(hal_tof, rl_policy=bad_pol)
        self.assertFalse(rep["ok"])
        self.assertIn("tof_bus", rep["failed"])
        self.assertIn("rl_policy", rep["failed"])

    def test_micropython_lint_passes_on_preflight_v2(self) -> None:
        res = subprocess.run(
            [sys.executable, "-I", str(REPO_ROOT / "tools" / "micropython_lint.py"), str(PICO2_DIR / "preflight_v2.py")],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(res.returncode, 0, f"MicroPython lint failed: {res.stdout}\n{res.stderr}")


if __name__ == "__main__":
    unittest.main()
