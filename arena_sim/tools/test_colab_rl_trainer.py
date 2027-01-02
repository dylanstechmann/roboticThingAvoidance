#!/usr/bin/env python3
"""Offline parity & determinism unit tests for arena_sim/tools/colab_rl_trainer.py.

Verifies that the vectorized NumPy/PyTorch batched rollout primitives match
train_modular_rl.py's physics, Pico 2 DriveShaper/PI loop, linear & MLP policy
evaluation, 2D SAT/circle OBB collisions, and OBB raycasts, and that the CLI
emits schema-valid deterministic rl-policy/1 & rl-policy/2 JSONs.
"""
from __future__ import annotations

import ast
import collections
import contextlib
import copy
import importlib.util
import inspect
import io
import json
import math
import pathlib
import subprocess
import sys
import tempfile
import types
import unittest
from unittest import mock

import numpy as np

REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
ARENA_SIM_ROOT = REPO_ROOT / "arena_sim"
CATALOG_PATH = ARENA_SIM_ROOT / "project" / "data" / "arena-catalog.json"
CLI_SCRIPT = ARENA_SIM_ROOT / "tools" / "colab_rl_trainer.py"

if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from arena_sim.tools import colab_rl_trainer as crt
from arena_sim.tools import train_modular_rl as tmr

FORBIDDEN_PATH_TOKENS = tmr.FORBIDDEN_PATH_TOKENS


def _make_full_robot_config(
    catalog_sha256: str,
    *,
    chassis_id: str = "square_10in",
    motor_id: str = "pololu_4754_70to1",
    wheel_id: str = "80mm_rubber",
    mechanism_id: str = "fork_and_54mm_gate",
    sensor_suite_id: str = "tof_5ray_plus_cam",
    track_mm: float = 202.0,
) -> dict:
    cfg = {
        "schema": tmr.ROBOT_CONFIG_SCHEMA,
        "catalog_sha256": catalog_sha256,
        "chassis_id": chassis_id,
        "motor_id": motor_id,
        "wheel_id": wheel_id,
        "mechanism_id": mechanism_id,
        "sensor_suite_id": sensor_suite_id,
        "electronics_mass_kg": 0.44,
        "driver_current_limit_a": 4.0,
        "source_voltage_v": 12.0,
        "source_resistance_ohm": 0.14,
        "track_mm": track_mm,
        "rolling_resistance_coeff": 0.025,
        "driven_weight_fraction": 0.65,
    }
    cfg.update(tmr.CHASSIS_PRESETS[chassis_id])
    cfg.update(tmr.MOTOR_PRESETS[motor_id])
    cfg.update(tmr.WHEEL_PRESETS[wheel_id])
    cfg.update(tmr.MECHANISM_PRESETS[mechanism_id])
    cfg.update(tmr.SENSOR_PRESETS[sensor_suite_id])
    return cfg


def _make_const_action_linear_weights(v_bias: float, w_bias: float) -> list[float]:
    w = [0.0] * tmr.POLICY_WEIGHT_COUNT
    w[tmr.OBS_LEN] = float(v_bias)
    w[2 * tmr.OBS_LEN + 1] = float(w_bias)
    return w


class _ShimTensor(np.ndarray):
    """Lightweight ndarray subclass providing torch.Tensor methods for offline CUDA-path tests."""

    def __new__(cls, data, dtype=None):
        arr = np.asarray(data, dtype=dtype)
        return arr.view(cls)

    def detach(self):
        return self

    def cpu(self):
        return self

    def numpy(self):
        return np.asarray(self)

    def to(self, dtype=None, **_kwargs):
        return _ShimTensor(self, dtype=dtype) if dtype is not None else self

    def unsqueeze(self, dim):
        return np.expand_dims(self, axis=dim).view(_ShimTensor)

    def squeeze(self, dim=None, axis=None):
        eff = axis if dim is None else dim
        return np.ndarray.squeeze(self, axis=eff).view(_ShimTensor)

    def transpose(self, *axes):
        if len(axes) == 2 and isinstance(axes[0], int) and isinstance(axes[1], int):
            return np.swapaxes(self, axes[0], axes[1]).view(_ShimTensor)
        return np.ndarray.transpose(self, *axes).view(_ShimTensor)

    def permute(self, *dims):
        return np.ndarray.transpose(self, *dims).view(_ShimTensor)

    def contiguous(self):
        return np.ascontiguousarray(self).view(_ShimTensor)


class _ShimGenerator:
    def __init__(self, device=None):
        self.device = device
        self._rng = np.random.default_rng(0)

    def manual_seed(self, seed: int):
        self._rng = np.random.default_rng(int(seed))
        return self


class _NumPyTorchShim:
    """NumPy-backed torch shim exercising _ArrayOps and _torch_* kernels offline."""

    float32 = np.float32
    float64 = np.float64
    int64 = np.int64
    bool = np.bool_
    Generator = _ShimGenerator

    def __init__(self) -> None:
        self.compiled_calls: list[tuple[str, dict]] = []
        self.inference_mode_entries: int = 0
        self.marked_static: list[tuple[tuple[int, ...], int]] = []
        self._dynamo = types.SimpleNamespace(mark_static=self._mark_static)

    def _mark_static(self, tensor, dim: int) -> None:
        self.marked_static.append((tuple(np.asarray(tensor).shape), int(dim)))

    def compile(self, fn, **kwargs):
        self.compiled_calls.append((getattr(fn, "__name__", repr(fn)), dict(kwargs)))
        return fn

    @contextlib.contextmanager
    def inference_mode(self):
        self.inference_mode_entries += 1
        yield

    @staticmethod
    def is_tensor(x) -> bool:
        return isinstance(x, np.ndarray)

    @staticmethod
    def as_tensor(arr, dtype=None, device=None):
        return _ShimTensor(arr, dtype=dtype)

    @staticmethod
    def tensor(val, dtype=None, device=None):
        return _ShimTensor(val, dtype=dtype)

    @staticmethod
    def zeros(shape, dtype=None, device=None):
        return np.zeros(shape, dtype=dtype).view(_ShimTensor)

    @staticmethod
    def full(shape, val, dtype=None, device=None):
        return np.full(shape, val, dtype=dtype).view(_ShimTensor)

    @staticmethod
    def arange(n, dtype=None, device=None):
        return np.arange(n, dtype=dtype).view(_ShimTensor)

    @staticmethod
    def abs(x):
        return np.abs(x).view(_ShimTensor) if isinstance(x, np.ndarray) else np.abs(x)

    @staticmethod
    def where(cond, a, b):
        res = np.where(cond, a, b)
        return res.view(_ShimTensor) if isinstance(res, np.ndarray) else _ShimTensor(res)

    @staticmethod
    def clamp(x, min=None, max=None):
        arr = np.asarray(x)
        if min is not None:
            arr = np.maximum(arr, min)
        if max is not None:
            arr = np.minimum(arr, max)
        return _ShimTensor(arr)

    @staticmethod
    def floor(x):
        return _ShimTensor(np.floor(x))

    @staticmethod
    def round(x):
        return _ShimTensor(np.round(x))

    @staticmethod
    def tanh(x):
        return _ShimTensor(np.tanh(x))

    @staticmethod
    def cos(x):
        return _ShimTensor(np.cos(x))

    @staticmethod
    def sin(x):
        return _ShimTensor(np.sin(x))

    @staticmethod
    def atan2(y, x):
        return _ShimTensor(np.arctan2(y, x))

    @staticmethod
    def sqrt(x):
        return _ShimTensor(np.sqrt(x))

    @staticmethod
    def sign(x):
        return _ShimTensor(np.sign(x))

    @staticmethod
    def minimum(a, b):
        return _ShimTensor(np.minimum(a, b))

    @staticmethod
    def maximum(a, b):
        return _ShimTensor(np.maximum(a, b))

    @staticmethod
    def any(x, dim=None):
        res = np.any(x, axis=dim)
        return _ShimTensor(res)

    @staticmethod
    def all(x, dim=None):
        res = np.all(x, axis=dim)
        return _ShimTensor(res)

    @staticmethod
    def argmin(x, dim=None):
        return _ShimTensor(np.argmin(x, axis=dim))

    @staticmethod
    def min(x, dim=None):
        if dim is None:
            return _ShimTensor(np.min(x))
        return collections.namedtuple("MinResult", ["values", "indices"])(
            _ShimTensor(np.min(x, axis=dim)),
            _ShimTensor(np.argmin(x, axis=dim)),
        )

    @staticmethod
    def stack(arrs, dim=-1):
        return _ShimTensor(np.stack(arrs, axis=dim))

    @staticmethod
    def cat(arrs, dim=0):
        return _ShimTensor(np.concatenate(arrs, axis=dim))

    @staticmethod
    def einsum(subscripts, *operands):
        return _ShimTensor(np.einsum(subscripts, *operands))

    @staticmethod
    def gather(x, dim, index):
        return _ShimTensor(np.take_along_axis(np.asarray(x), np.asarray(index, dtype=np.int64), axis=dim))

    @staticmethod
    def rand(shape, generator=None, dtype=None, device=None):
        return _ShimTensor(generator._rng.random(shape, dtype=np.float64), dtype=dtype)

    @staticmethod
    def randn(shape, generator=None, dtype=None, device=None):
        return _ShimTensor(generator._rng.standard_normal(shape), dtype=dtype)


def _run_cli(args: list[str]) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [sys.executable, "-B", str(CLI_SCRIPT), *args],
        cwd=str(REPO_ROOT),
        capture_output=True,
        text=True,
        check=False,
    )


class TestColabRlTrainerParity(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.catalog, cls.catalog_sha256 = tmr.load_catalog(CATALOG_PATH)
        cls.cfg_sq = _make_full_robot_config(
            cls.catalog_sha256,
            chassis_id="square_10in",
            motor_id="pololu_4754_70to1",
            wheel_id="80mm_rubber",
            track_mm=202.0,
        )
        cls.cfg_r85 = _make_full_robot_config(
            cls.catalog_sha256,
            chassis_id="round_8_5in",
            motor_id="pololu_4754_70to1",
            wheel_id="80mm_rubber",
            mechanism_id="compliant_roller_scoop",
            track_mm=190.0,
        )
        cls.xp = crt._ArrayOps("numpy", None, "cpu", dtype_name="float64")

    def test_wheel_forces_and_pico2_loop_parity_with_scalar_reference(self) -> None:
        gates = tmr.evaluate_robot_gates(self.cfg_sq)
        wi = tmr.WorldInstance(
            self.catalog, "world-ccw-line-sq-adv-align", self.cfg_sq, gates,
            seed=100, master_seed=20261215, obstacle_preset="single_plush",
        )
        pw = crt.PackedWorlds([("p2", True, True, 0.0, wi)], self.cfg_sq, self.xp)
        ref_p2 = tmr.Pico2LoopModel(self.cfg_sq, wi.v_max_in_s, wi.w_max_rad_s)

        p2_state = {
            k: self.xp.zeros((1,))
            for k in (
                "shaper_v", "shaper_w", "enc_acc_l", "enc_acc_r",
                "enc_cnt_l", "enc_cnt_r", "pi_int_l", "pi_int_r",
                "pi_out_l", "pi_out_r",
            )
        }
        v_m_s = 0.0
        w_rad_s = 0.0
        for tick in range(45):
            vc = 0.85 if tick < 25 else -0.25
            wc = 0.0 if tick < 10 else 0.45
            ov_ref, ow_ref = ref_p2.step_tick(vc, wc, v_m_s, w_rad_s, tmr.PICO2_DT_S)
            ov_vec, ow_vec = crt._batched_pico2_tick(
                self.xp, pw,
                self.xp.f([vc]), self.xp.f([wc]),
                self.xp.f([v_m_s]), self.xp.f([w_rad_s]),
                pw.v_max_m_s, pw.w_max_rad_s,
                p2_state, tmr.PICO2_DT_S,
            )
            self.assertAlmostEqual(float(ov_vec[0]), ov_ref, places=6)
            self.assertAlmostEqual(float(ow_vec[0]), ow_ref, places=6)

            ff_ref, yt_ref = tmr._wheel_forces_cached(ov_ref, ow_ref, v_m_s, w_rad_s, wi.dyn_cache)
            ff_vec, yt_vec = crt._batched_wheel_forces(
                self.xp, ov_vec, ow_vec, self.xp.f([v_m_s]), self.xp.f([w_rad_s]), pw.dyn_cols
            )
            self.assertAlmostEqual(float(ff_vec[0]), ff_ref, places=6)
            self.assertAlmostEqual(float(yt_vec[0]), yt_ref, places=6)
            v_m_s = max(-wi.v_max_in_s * tmr.IN_TO_M, min(wi.v_max_in_s * tmr.IN_TO_M, v_m_s + (ff_ref / wi.eff_mass_kg) * tmr.PICO2_DT_S))
            w_rad_s = max(-wi.w_max_rad_s, min(wi.w_max_rad_s, w_rad_s + (yt_ref / wi.eff_yaw_inertia) * tmr.PICO2_DT_S))

    def test_linear_and_mlp_batched_policy_eval_parity(self) -> None:
        rng = np.random.default_rng(123)
        obs = rng.normal(0.0, 0.5, size=(3, 4, tmr.OBS_LEN))

        w_lin = rng.normal(0.0, 0.4, size=(3, tmr.POLICY_WEIGHT_COUNT))
        v_b, w_b = crt._eval_policies_batched(self.xp, self.xp.f(w_lin), self.xp.f(obs), "linear", 0)
        for c in range(3):
            for w in range(4):
                vr, wr = tmr.eval_linear_policy(w_lin[c].tolist(), obs[c, w].tolist())
                self.assertAlmostEqual(float(v_b[c * 4 + w]), vr, places=6)
                self.assertAlmostEqual(float(w_b[c * 4 + w]), wr, places=6)

        h = 6
        w_mlp = rng.normal(0.0, 0.35, size=(3, tmr.mlp_weight_count(h)))
        vm_b, wm_b = crt._eval_policies_batched(self.xp, self.xp.f(w_mlp), self.xp.f(obs), "mlp", h)
        for c in range(3):
            for w in range(4):
                vr, wr = tmr.eval_mlp_policy(w_mlp[c].tolist(), obs[c, w].tolist(), h)
                self.assertAlmostEqual(float(vm_b[c * 4 + w]), vr, places=6)
                self.assertAlmostEqual(float(wm_b[c * 4 + w]), wr, places=6)

    def test_obb_collision_and_raycast_parity_under_g02_rotation(self) -> None:
        for cfg in (self.cfg_sq, self.cfg_r85):
            gates = tmr.evaluate_robot_gates(cfg)
            wi = tmr.WorldInstance(
                self.catalog, "world-ccw-line-sq-adv-align", cfg, gates,
                seed=101, master_seed=20261215, obstacle_preset="single_plush", g02_tolerance_in=1.0,
            )
            pw = crt.PackedWorlds([("g02", True, False, 1.0, wi)], cfg, self.xp)
            is_round = (cfg["chassis_shape"] == "round")
            half_l = 0.5 * float(cfg["chassis_length_in"])
            half_w = 0.5 * float(cfg["chassis_width_in"])
            r_sq = half_w * half_w

            poses = [
                (10.0, 10.0, 0.0),
                (48.0, 24.0, 0.35),
                (55.0, 16.5, 0.15),
                (85.0, 24.0, 1.57),
                (27.0, 20.0, 0.0),
                (92.0, 44.0, 0.7),
            ]
            px = self.xp.f([p[0] for p in poses])
            py = self.xp.f([p[1] for p in poses])
            pth = self.xp.f([p[2] for p in poses])
            bar_rep = np.repeat(pw.phys_bar, len(poses), axis=0)
            bval_rep = np.repeat(pw.phys_bar_valid, len(poses), axis=0)
            hits_vec = crt._batched_obb_overlaps(
                self.xp, px, py, pth, is_round, half_l, half_w, r_sq, bar_rep, bval_rep
            )
            for idx, (rx, ry, rth) in enumerate(poses):
                hit_ref = tmr._hits_barriers(rx, ry, rth, is_round, half_l, half_w, r_sq, wi.barriers)
                self.assertEqual(bool(hits_vec[idx]), hit_ref, f"Barrier hit mismatch on {cfg['chassis_id']} pose {idx}")

        # Verify raycast distance & normal against nominal AABBs
        gates = tmr.evaluate_robot_gates(self.cfg_sq)
        wi = tmr.WorldInstance(
            self.catalog, "world-ccw-line-sq-adv-align", self.cfg_sq, gates,
            seed=100, master_seed=20261215, obstacle_preset="single_plush",
        )
        pw = crt.PackedWorlds([("nom", True, False, 0.0, wi)], self.cfg_sq, self.xp)
        angles = [0.0, 0.52, -0.52, math.pi * 0.5, -math.pi * 0.5, math.pi]
        ox = self.xp.f([[55.0] * len(angles)])
        oy = self.xp.f([[16.5] * len(angles)])
        ux = self.xp.f([[math.cos(a) for a in angles]])
        uy = self.xp.f([[math.sin(a) for a in angles]])
        d_vec, nx_vec, ny_vec = crt._batched_ray_cast_obbs(
            self.xp, ox, oy, ux, uy, pw.nom_bar, pw.nom_bar_valid, tmr.TOF_MAX_RANGE_IN, want_normal=True
        )
        for k, a in enumerate(angles):
            ref = tmr._ray_cast_nominal_aabbs(55.0, 16.5, math.cos(a), math.sin(a), wi.nominal_barrier_aabbs, tmr.TOF_MAX_RANGE_IN)
            if ref is None:
                self.assertGreater(float(d_vec[0, k]), tmr.TOF_MAX_RANGE_IN)
            else:
                self.assertAlmostEqual(float(d_vec[0, k]), ref[0], places=5)
                self.assertAlmostEqual(float(nx_vec[0, k]), ref[1], places=5)
                self.assertAlmostEqual(float(ny_vec[0, k]), ref[2], places=5)

    def test_cli_curriculum_determinism_linear_and_mlp_on_numpy_cpu(self) -> None:
        bundled_sp = ARENA_SIM_ROOT / "project" / "data" / "rl_single_plush_cem.json"
        with tempfile.TemporaryDirectory() as tmp_dir:
            tmp = pathlib.Path(tmp_dir)
            cfg_path = tmp / "sq202.json"
            cfg_path.write_text(json.dumps(self.cfg_sq, indent=2), encoding="utf-8")
            out_a = tmp / "lin_a.json"
            out_b = tmp / "lin_b.json"
            out_mlp = tmp / "mlp_6.json"

            common = [
                "--config", str(cfg_path),
                "--world", "world-ccw-line-sq-adv-align",
                "--obstacle-preset", "single_plush",
                "--train-seeds", "0,1",
                "--generations", "3",
                "--population", "6",
                "--max-steps", "160",
                "--ego-symmetric",
                "--bidirectional",
                "--curriculum",
                "--backend", "numpy",
                "--seed", "20261215",
                "--quiet",
            ]
            ra = _run_cli(common + ["--init-policy", str(bundled_sp), "--init-std", "0.25", "--out", str(out_a)])
            rb = _run_cli(common + ["--init-policy", str(bundled_sp), "--init-std", "0.25", "--out", str(out_b)])
            self.assertEqual(ra.returncode, 0, f"colab_rl_trainer linear failed: {ra.stderr}")
            self.assertEqual(rb.returncode, 0, f"colab_rl_trainer repeat failed: {rb.stderr}")

            txt_a = out_a.read_text(encoding="utf-8")
            self.assertEqual(txt_a, out_b.read_text(encoding="utf-8"), "Batched trainer must be deterministic across repeats")
            for tok in FORBIDDEN_PATH_TOKENS:
                self.assertNotIn(tok, txt_a)
            pol = json.loads(txt_a)
            tmr.validate_policy_payload(pol)
            self.assertEqual(pol["schema"], "rl-policy/1")
            self.assertTrue(pol["curriculum"])
            self.assertEqual(len(pol["curriculum_stages"]), 3)
            self.assertIn("by_regime", pol["eval_summary"])
            self.assertIn("init_policy_sha256", pol)

            # MLP 18->6->2 curriculum run
            rm = _run_cli(common + ["--arch", "mlp", "--hidden-dim", "6", "--out", str(out_mlp)])
            self.assertEqual(rm.returncode, 0, f"colab_rl_trainer MLP failed: {rm.stderr}")
            pol_m = json.loads(out_mlp.read_text(encoding="utf-8"))
            tmr.validate_policy_payload(pol_m)
            self.assertEqual(pol_m["schema"], "rl-policy/2")
            self.assertEqual(pol_m["arch"], "mlp")
            self.assertEqual(pol_m["hidden_dim"], 6)
            self.assertEqual(len(pol_m["weights"]), tmr.mlp_weight_count(6))

            # Reject reserved seed overlap without writing output
            bad_out = tmp / "bad" / "pol.json"
            r_bad = _run_cli(["--config", str(cfg_path), "--out", str(bad_out), "--train-seeds", "0,100"])
            self.assertNotEqual(r_bad.returncode, 0)
            self.assertFalse(bad_out.exists())

            # Wave v17/v18: opt-in --speed-bonus-scale, --lv-penalty & --worst-regime-weight determinism & bounds
            fast_a = tmp / "fast_a.json"
            fast_b = tmp / "fast_b.json"
            v18_flags = ["--speed-bonus-scale", "0.55", "--lv-penalty", "15.0", "--worst-regime-weight", "0.70"]
            rf_a = _run_cli(common + v18_flags + ["--out", str(fast_a)])
            rf_b = _run_cli(common + v18_flags + ["--out", str(fast_b)])
            self.assertEqual(rf_a.returncode, 0, f"v18 objective flags failed: {rf_a.stderr}")
            self.assertEqual(rf_b.returncode, 0, f"v18 objective flags repeat failed: {rf_b.stderr}")
            self.assertEqual(fast_a.read_text(encoding="utf-8"), fast_b.read_text(encoding="utf-8"))
            bad_spd = tmp / "bad_spd.json"
            for bad_args in (
                ["--speed-bonus-scale", "-0.1"],
                ["--speed-bonus-scale", "6.0"],
                ["--lv-penalty", "-1.0"],
                ["--lv-penalty", "60.0"],
                ["--worst-regime-weight", "-0.1"],
                ["--worst-regime-weight", "3.0"],
            ):
                r_bad_opt = _run_cli(common + bad_args + ["--out", str(bad_spd)])
                self.assertNotEqual(r_bad_opt.returncode, 0, f"Expected rejection for {bad_args}")
            self.assertFalse(bad_spd.exists())

    def test_v19_also_configs_and_mix_bare_floor_determinism(self) -> None:
        with tempfile.TemporaryDirectory() as tmp_dir:
            tmp = pathlib.Path(tmp_dir)
            sq_path = tmp / "sq202.json"
            r85_path = tmp / "r85_190.json"
            sq_path.write_text(json.dumps(self.cfg_sq, indent=2), encoding="utf-8")
            r85_path.write_text(json.dumps(self.cfg_r85, indent=2), encoding="utf-8")
            out_a = tmp / "multi_a.json"
            out_b = tmp / "multi_b.json"

            common = [
                "--config", str(sq_path),
                "--also-configs", str(r85_path),
                "--world", "world-ccw-line-sq-adv-align",
                "--obstacle-preset", "single_plush",
                "--train-seeds", "0",
                "--generations", "2",
                "--population", "4",
                "--max-steps", "120",
                "--ego-symmetric",
                "--arch", "mlp",
                "--hidden-dim", "6",
                "--sensed-mode",
                "--mix-regimes",
                "--mix-bare-floor",
                "--speed-bonus-scale", "0.65",
                "--lv-penalty", "15.0",
                "--worst-regime-weight", "0.70",
                "--backend", "numpy",
                "--seed", "20261219",
                "--quiet",
            ]
            ra = _run_cli(common + ["--out", str(out_a)])
            rb = _run_cli(common + ["--out", str(out_b)])
            self.assertEqual(ra.returncode, 0, f"multi-config run failed: {ra.stderr}")
            self.assertEqual(rb.returncode, 0, f"multi-config repeat failed: {rb.stderr}")
            txt_a = out_a.read_text(encoding="utf-8")
            self.assertEqual(txt_a, out_b.read_text(encoding="utf-8"))
            for tok in FORBIDDEN_PATH_TOKENS:
                self.assertNotIn(tok, txt_a)
            pol = json.loads(txt_a)
            tmr.validate_policy_payload(pol)
            self.assertEqual(pol["extra_chassis_ids"], ["round_8_5in"])
            self.assertTrue(pol["mix_bare_floor"])
            by_reg = pol["eval_summary"]["by_regime"]
            self.assertTrue(any(k.startswith("square_10in_202mm:") and "_r14" in k for k in by_reg), by_reg.keys())
            self.assertTrue(any(k.startswith("round_8_5in_190mm:") and "_r0" in k for k in by_reg), by_reg.keys())

            # Missing extra config must fail cleanly without creating output
            bad_out = tmp / "bad_multi.json"
            r_bad = _run_cli([
                "--config", str(sq_path),
                "--also-configs", str(tmp / "missing_cfg.json"),
                "--out", str(bad_out),
                "--generations", "1",
                "--population", "2",
                "--backend", "numpy",
                "--quiet",
            ])
            self.assertNotEqual(r_bad.returncode, 0)
            self.assertFalse(bad_out.exists())

    def test_v21_enforced_lv_segment_crossing_and_penalty_forwarding(self) -> None:
        # 1. Scalar segment-crossing catches fast 20 Hz step tunneling across y=11.98 and y=36.02
        wi_enf = tmr.WorldInstance(
            self.catalog, "world-ccw-line-sq-enf-align", self.cfg_sq,
            tmr.evaluate_robot_gates(self.cfg_sq), seed=0, master_seed=20261221,
            obstacle_preset="single_plush",
        )
        o_lo = min(p[1] for p in wi_enf.outer_ring)
        o_hi = max(p[1] for p in wi_enf.outer_ring)
        i_lo = min(p[1] for p in wi_enf.inner_ring)
        i_hi = max(p[1] for p in wi_enf.inner_ring)
        # Step tunnels straight from y=10.2 to y=13.8 across band y=11.98 at x=60 (neither endpoint on white)
        hit_lo, now_w_lo = tmr._eval_straightaway_lv_step(
            59.5, 10.2, 60.5, 13.8, False, wi_enf.outer_ring, wi_enf.inner_ring,
            o_lo, o_hi, i_lo, i_hi, lv_margin_in=0.0,
        )
        self.assertTrue(hit_lo, "Segment crossing across y=11.98 must trigger LV even when endpoints miss white band")
        self.assertFalse(now_w_lo)
        # Step near white band outside raw ring triggers only when lv_margin_in > 0
        hit_raw, _ = tmr._eval_straightaway_lv_step(
            59.5, o_lo - 0.35, 60.5, o_lo - 0.35, False, wi_enf.outer_ring, wi_enf.inner_ring,
            o_lo, o_hi, i_lo, i_hi, lv_margin_in=0.0,
        )
        hit_buf, _ = tmr._eval_straightaway_lv_step(
            59.5, o_lo - 0.35, 60.5, o_lo - 0.35, False, wi_enf.outer_ring, wi_enf.inner_ring,
            o_lo, o_hi, i_lo, i_hi, lv_margin_in=0.6,
        )
        self.assertFalse(hit_raw)
        self.assertTrue(hit_buf, "lv_margin_in=0.6 must flag points within 0.35 in of enforced white band")

        # 2. Verify run_batched_rollout forwards lv_penalty and lv_margin_in cleanly (regression test)
        xp = crt._ArrayOps("numpy", None, "cpu", dtype_name="float64")
        pw_enf = crt.PackedWorlds([("sensed_nom", False, False, 0.0, wi_enf)], self.cfg_sq, xp)
        # Use bundled policy perturbed slightly toward the straightaway band so it reaches x in [44, 80] and triggers LV
        bundled_sp = json.loads(
            (REPO_ROOT / "arena_sim" / "project" / "data" / "rl_single_plush_cem.json").read_text(encoding="utf-8")
        )
        w_test = np.array([bundled_sp["weights"]], dtype=np.float64)
        w_test[0, 2 * tmr.OBS_LEN + 1] += 0.25
        r_low = crt.run_batched_rollout(
            w_test, pw_enf, max_steps=600, noise_seed=42, rigid_walls=True,
            arch="linear", hidden_dim=0, lv_penalty=3.5, lv_margin_in=2.0,
        )
        r_high = crt.run_batched_rollout(
            w_test, pw_enf, max_steps=600, noise_seed=42, rigid_walls=True,
            arch="linear", hidden_dim=0, lv_penalty=20.0, lv_margin_in=2.0,
        )
        lvs = float(r_low["line_violations"][0, 0])
        self.assertGreater(lvs, 0.0, "Test rollout must cross enforced white band to verify lv_penalty forwarding")
        self.assertAlmostEqual(
            float(r_low["reward"][0, 0] - r_high["reward"][0, 0]),
            (20.0 - 3.5) * lvs,
            places=5,
            msg="run_batched_rollout must forward lv_penalty to _run_batched_rollout_impl",
        )
        # Also verify scalar run_episode matches batched line_violations & lv_penalty delta
        s_low = tmr.run_episode(
            w_test[0].tolist(), wi_enf, self.cfg_sq, max_steps=600, noise_seed_offset=42,
            rigid_walls=True, arch="linear", hidden_dim=0, sensed_mode=False, pico2_loop=False,
            lv_penalty=3.5, lv_margin_in=2.0,
        )
        s_high = tmr.run_episode(
            w_test[0].tolist(), wi_enf, self.cfg_sq, max_steps=600, noise_seed_offset=42,
            rigid_walls=True, arch="linear", hidden_dim=0, sensed_mode=False, pico2_loop=False,
            lv_penalty=20.0, lv_margin_in=2.0,
        )
        self.assertEqual(int(s_low["line_violations"]), int(lvs), "Scalar and batched line_violations must match")
        self.assertAlmostEqual(s_low["reward"] - s_high["reward"], (20.0 - 3.5) * lvs, places=5)

        # 3. CLI --lv-margin-in determinism & out-of-range rejection
        with tempfile.TemporaryDirectory() as tmp_dir:
            tmp = pathlib.Path(tmp_dir)
            sq_path = tmp / "sq202.json"
            sq_path.write_text(json.dumps(self.cfg_sq, indent=2), encoding="utf-8")
            out_a = tmp / "lvm_a.json"
            out_b = tmp / "lvm_b.json"
            cmd = [
                "--config", str(sq_path),
                "--world", "world-ccw-line-sq-enf-align",
                "--obstacle-preset", "single_plush",
                "--train-seeds", "0",
                "--generations", "1",
                "--population", "4",
                "--max-steps", "80",
                "--ego-symmetric",
                "--lv-penalty", "20.0",
                "--lv-margin-in", "0.6",
                "--backend", "numpy",
                "--seed", "20261221",
                "--quiet",
            ]
            ra = _run_cli(cmd + ["--out", str(out_a)])
            rb = _run_cli(cmd + ["--out", str(out_b)])
            self.assertEqual(ra.returncode, 0, ra.stderr)
            self.assertEqual(rb.returncode, 0, rb.stderr)
            self.assertEqual(out_a.read_text(encoding="utf-8"), out_b.read_text(encoding="utf-8"))
            pol = json.loads(out_a.read_text(encoding="utf-8"))
            self.assertAlmostEqual(float(pol.get("lv_margin_in", 0.0)), 0.6, places=4)
            bad_out = tmp / "bad_lvm.json"
            for bad_v in ("-0.1", "3.5"):
                r_bad = _run_cli(cmd + ["--lv-margin-in", bad_v, "--out", str(bad_out)])
                self.assertNotEqual(r_bad.returncode, 0)
            self.assertFalse(bad_out.exists())

    def test_v24_torch_pico2_one_substep_decomposition(self) -> None:
        # Verify the 1-substep Triton compile boundary, packed p2_params parity across
        # asymmetric L/R motor calibration, PI anti-windup, and sub-saturated DriveShaper load,
        # plus end-to-end PyTorch rollout execution and C=1,W=1 Dynamo compile padding.
        tree = ast.parse(pathlib.Path(crt.__file__).read_text(encoding="utf-8"))
        compiled_calls: list[tuple[str, str]] = []
        for node in ast.walk(tree):
            if (
                isinstance(node, ast.Call)
                and isinstance(node.func, ast.Attribute)
                and node.func.attr == "get_compiled"
                and len(node.args) >= 2
                and isinstance(node.args[0], ast.Constant)
                and isinstance(node.args[0].value, str)
                and isinstance(node.args[1], ast.Name)
            ):
                compiled_calls.append((node.args[0].value, node.args[1].id))
        self.assertIn(("pico2_one_substep", "_torch_pico2_one_substep_fn"), compiled_calls)
        self.assertIn(("pico2_scale_cmd", "_torch_pico2_scale_cmd_fn"), compiled_calls)
        self.assertNotIn(("pico2_substeps", "_torch_pico2_substeps_fn"), compiled_calls)

        def _assert_40_substep_parity(cfg: dict, torch_mod, to_arr, to_np) -> None:
            gates = tmr.evaluate_robot_gates(cfg)
            wi = tmr.WorldInstance(
                self.catalog, "world-ccw-line-sq-adv-align", cfg, gates,
                seed=0, master_seed=20261250, obstacle_preset="single_plush",
            )
            pw = crt.PackedWorlds([("sensed_pico2", True, True, 0.0, wi)], cfg, self.xp)
            self.assertEqual(tuple(pw.p2_params.shape), (crt._P2_PARAM_COUNT,))

            # 3 lanes covering forward accel + anti-windup, sharp wheel-speed clamp, braking/reversal,
            # plus a gentle near-current-speed command so DriveShaper load <= 1.0 is also exercised.
            n_lanes = 3
            cmds = [
                (np.array([0.95, 0.85, 0.002]), np.array([0.15, 0.90, 0.002])),
                (np.array([0.90, 0.70, -0.60]), np.array([-0.25, 0.85, -0.50])),
                (np.array([0.62, 0.55, 0.50]), np.array([0.005, 0.02, 0.75])),
                (np.array([0.00, 0.60, -0.90]), np.array([0.00, -0.85, 0.35])),
            ]
            v_m_s = np.array([0.0, 0.35, -0.20], dtype=np.float64)
            w_cur = np.array([0.0, 0.45, -0.30], dtype=np.float64)
            x = np.array([10.0, 22.5, 48.0], dtype=np.float64)
            y = np.array([12.0, 24.0, 30.0], dtype=np.float64)
            th = np.array([0.1, -0.7, 2.9], dtype=np.float64)
            sv = np.array([0.25, 0.28, 0.0], dtype=np.float64)
            sw = np.array([0.0, 0.30, 0.0], dtype=np.float64)
            enc_acc_l = np.array([0.4, 3.7, -1.2], dtype=np.float64)
            enc_acc_r = np.array([0.6, 5.2, -0.8], dtype=np.float64)
            enc_cnt_l = np.floor(enc_acc_l)
            enc_cnt_r = np.floor(enc_acc_r)
            # Lane 0 starts with high positive pi_int and zero wheel speed so PI anti-windup triggers
            pi_int_l = np.array([0.98, 0.75, -0.40], dtype=np.float64)
            pi_int_r = np.array([0.98, 0.80, 0.25], dtype=np.float64)
            pi_out_l = np.array([0.95, 0.90, -0.50], dtype=np.float64)
            pi_out_r = np.array([0.95, 0.95, 0.30], dtype=np.float64)

            p2_models: list[tmr.Pico2LoopModel] = []
            sc_state: list[list[float]] = []
            for i in range(n_lanes):
                m = tmr.Pico2LoopModel(cfg, wi.v_max_in_s, wi.w_max_rad_s)
                m.shaper_v = float(sv[i])
                m.shaper_w = float(sw[i])
                m.enc_acc_l = float(enc_acc_l[i])
                m.enc_acc_r = float(enc_acc_r[i])
                m.enc_cnt_l = int(enc_cnt_l[i])
                m.enc_cnt_r = int(enc_cnt_r[i])
                m.pi_int_l = float(pi_int_l[i])
                m.pi_int_r = float(pi_int_r[i])
                m.pi_out_l = float(pi_out_l[i])
                m.pi_out_r = float(pi_out_r[i])
                p2_models.append(m)
                sc_state.append([float(v_m_s[i]), float(w_cur[i]), float(x[i]), float(y[i]), float(th[i])])

            dyn = to_arr(np.tile(pw.dyn_cols[0:1], (n_lanes, 1)))
            roll_weight_n = to_arr(np.full((n_lanes,), float(pw.roll_weight_n[0]), dtype=np.float64))
            eff_mass_kg = to_arr(np.full((n_lanes,), float(pw.eff_mass_kg[0]), dtype=np.float64))
            eff_yaw_inertia = to_arr(np.full((n_lanes,), float(pw.eff_yaw_inertia[0]), dtype=np.float64))
            v_max_m_s = to_arr(np.full((n_lanes,), float(pw.v_max_m_s[0]), dtype=np.float64))
            w_max_rad_s = to_arr(np.full((n_lanes,), float(pw.w_max_rad_s[0]), dtype=np.float64))
            p2_params = to_arr(np.asarray(pw.p2_params, dtype=np.float64))

            t_state = tuple(
                to_arr(a) for a in (
                    v_m_s, w_cur, x, y, th, sv, sw,
                    enc_acc_l, enc_acc_r, enc_cnt_l, enc_cnt_r,
                    pi_int_l, pi_int_r, pi_out_l, pi_out_r,
                )
            )

            dt_s = tmr.PICO2_DT_S
            roll_w_scalar = float(pw.roll_weight_n[0])
            eff_m_scalar = float(pw.eff_mass_kg[0])
            eff_j_scalar = float(pw.eff_yaw_inertia[0])
            vmax_scalar = float(pw.v_max_m_s[0])
            wmax_scalar = float(pw.w_max_rad_s[0])
            saw_low_load = False
            saw_windup = False

            with mock.patch.dict(sys.modules, {"torch": torch_mod}):
                for v_c, w_c in cmds:
                    call_count = 0

                    def _spy(*args):
                        nonlocal call_count
                        call_count += 1
                        return crt._torch_pico2_one_substep_fn(*args)

                    t_state = crt._torch_pico2_substeps_fn(
                        to_arr(v_c), to_arr(w_c), *t_state,
                        dyn, roll_weight_n, eff_mass_kg, eff_yaw_inertia, v_max_m_s, w_max_rad_s,
                        p2_params,
                        step_fn=_spy,
                        scale_fn=crt._torch_pico2_scale_cmd_fn,
                    )
                    self.assertEqual(call_count, tmr.PICO2_SUBSTEPS_PER_STEP)

                    for i in range(n_lanes):
                        m = p2_models[i]
                        vs, ws, xs, ys, ths = sc_state[i]
                        for _ in range(tmr.PICO2_SUBSTEPS_PER_STEP):
                            prev_pi_l = m.pi_int_l
                            prev_sv, prev_sw = m.shaper_v, m.shaper_w
                            ev, ew = m.step_tick(float(v_c[i]), float(w_c[i]), vs, ws, dt_s)
                            if (
                                abs(m.shaper_v - prev_sv) < m.max_accel * dt_s * 0.5
                                and abs(m.shaper_w - prev_sw) < m.max_yaw_accel * dt_s * 0.5
                            ):
                                saw_low_load = True
                            if prev_pi_l >= 0.9 and m.pi_int_l == prev_pi_l:
                                saw_windup = True
                            ff, yt = tmr._wheel_forces_cached(ev, ew, vs, ws, wi.dyn_cache)
                            rf = roll_w_scalar * math.tanh(vs / 0.03)
                            vs = max(-vmax_scalar, min(vmax_scalar, vs + ((ff - rf) / eff_m_scalar) * dt_s))
                            ws = max(-wmax_scalar, min(wmax_scalar, ws + ((yt - 0.14 * ws) / eff_j_scalar) * dt_s))
                            th_m = ths + 0.5 * ws * dt_s
                            v_st_in = vs * tmr.M_TO_IN
                            xs += v_st_in * math.cos(th_m) * dt_s
                            ys += v_st_in * math.sin(th_m) * dt_s
                            ths = ((ths + ws * dt_s + math.pi) % math.tau) - math.pi
                        sc_state[i] = [vs, ws, xs, ys, ths]

            self.assertTrue(saw_low_load, "Fixture must exercise DriveShaper load <= 1.0 path")
            self.assertTrue(saw_windup, "Fixture must exercise PI anti-windup clamp")

            out_np = [to_np(t) for t in t_state]
            field_names = (
                "v_m_s", "w_cur", "x", "y", "th", "sv", "sw",
                "enc_acc_l", "enc_acc_r", "enc_cnt_l", "enc_cnt_r",
                "pi_int_l", "pi_int_r", "pi_out_l", "pi_out_r",
            )
            for i in range(n_lanes):
                m = p2_models[i]
                expected = (
                    sc_state[i][0], sc_state[i][1], sc_state[i][2], sc_state[i][3], sc_state[i][4],
                    m.shaper_v, m.shaper_w, m.enc_acc_l, m.enc_acc_r,
                    float(m.enc_cnt_l), float(m.enc_cnt_r),
                    m.pi_int_l, m.pi_int_r, m.pi_out_l, m.pi_out_r,
                )
                for f_idx, (fname, exp_val) in enumerate(zip(field_names, expected)):
                    self.assertAlmostEqual(
                        float(out_np[f_idx][i]),
                        exp_val,
                        places=6,
                        msg=f"lane={i} field={fname} mismatch on chassis={cfg['chassis_id']}",
                    )

        cfg_asym = dict(self.cfg_sq)
        cfg_asym.update({
            "k_rpm_per_duty_l": 140.0,
            "k_rpm_per_duty_r": 165.0,
            "deadband_duty_l": 0.07,
            "deadband_duty_r": 0.11,
        })
        for cfg in (cfg_asym, self.cfg_r85):
            _assert_40_substep_parity(
                cfg,
                _NumPyTorchShim(),
                lambda a: np.asarray(a, dtype=np.float64),
                lambda a: np.asarray(a, dtype=np.float64),
            )
        if importlib.util.find_spec("torch") is not None:
            import torch as real_torch  # type: ignore[import-not-found]
            _assert_40_substep_parity(
                cfg_asym,
                real_torch,
                lambda a: real_torch.as_tensor(a, dtype=real_torch.float64),
                lambda a: a.detach().cpu().numpy(),
            )

        # End-to-end run_batched_rollout execution with xp.is_torch=True (mixed open-loop + pico2)
        wi_r85 = tmr.WorldInstance(
            self.catalog, "world-ccw-line-sq-adv-align", self.cfg_r85, tmr.evaluate_robot_gates(self.cfg_r85),
            seed=0, master_seed=20261250, obstacle_preset="single_plush", g02_tolerance_in=1.0,
        )
        entries = [
            ("sensed_nom", True, False, 0.0, wi_r85),
            ("sensed_pico2_g02", True, True, 1.0, wi_r85),
        ]
        w_batch = np.array(
            [
                _make_const_action_linear_weights(0.75, -0.45),
                _make_const_action_linear_weights(0.60, 0.30),
            ],
            dtype=np.float64,
        )
        pw_np = crt.PackedWorlds(entries, self.cfg_r85, self.xp)
        ref_np = crt.run_batched_rollout(
            w_batch, pw_np, max_steps=16, noise_seed=42, rigid_walls=True,
            arch="linear", hidden_dim=0, lv_penalty=10.0, lv_margin_in=0.2,
            turn_throttle_penalty=0.35,
        )

        # Also verify C=1, W=1 reference parity against a NumPy 2-row padded rollout sliced to [:1]
        pw_one_np = crt.PackedWorlds([("sensed_g02", True, False, 1.0, wi_r85)], self.cfg_r85, self.xp)
        ref_one_padded = crt.run_batched_rollout(
            np.repeat(w_batch[:1], 2, axis=0), pw_one_np, max_steps=10, noise_seed=42, rigid_walls=True,
            arch="linear", hidden_dim=0, lv_penalty=10.0, lv_margin_in=0.2,
            turn_throttle_penalty=0.35,
        )
        pw_one_p2_np = crt.PackedWorlds([("sensed_pico2", True, True, 0.0, wi_r85)], self.cfg_r85, self.xp)
        ref_one_p2_padded = crt.run_batched_rollout(
            np.repeat(w_batch[:1], 2, axis=0), pw_one_p2_np, max_steps=10, noise_seed=42, rigid_walls=True,
            arch="linear", hidden_dim=0, lv_penalty=10.0, lv_margin_in=0.2,
            turn_throttle_penalty=0.35,
        )

        shim = _NumPyTorchShim()
        saved_cache = dict(crt._TORCH_COMPILED_CACHE)
        crt._TORCH_COMPILED_CACHE.clear()
        try:
            with mock.patch.dict(sys.modules, {"torch": shim}):
                xp_t = crt._ArrayOps("torch", shim, "cuda:0", dtype_name="float64")
                pw_t = crt.PackedWorlds(entries, self.cfg_r85, xp_t)
                out_t = crt.run_batched_rollout(
                    w_batch, pw_t, max_steps=16, noise_seed=42, rigid_walls=True,
                    arch="linear", hidden_dim=0, lv_penalty=10.0, lv_margin_in=0.2,
                    turn_throttle_penalty=0.35,
                )
                # Exercise C=1, W=1 Dynamo 0/1-specialization padding guard on open-loop and pico2 worlds
                pw_one = crt.PackedWorlds([("sensed_g02", True, False, 1.0, wi_r85)], self.cfg_r85, xp_t)
                out_one = crt.run_batched_rollout(
                    w_batch[:1], pw_one, max_steps=10, noise_seed=42, rigid_walls=True,
                    arch="linear", hidden_dim=0, lv_penalty=10.0, lv_margin_in=0.2,
                    turn_throttle_penalty=0.35,
                )
                pw_one_p2 = crt.PackedWorlds([("sensed_pico2", True, True, 0.0, wi_r85)], self.cfg_r85, xp_t)
                out_one_p2 = crt.run_batched_rollout(
                    w_batch[:1], pw_one_p2, max_steps=10, noise_seed=42, rigid_walls=True,
                    arch="linear", hidden_dim=0, lv_penalty=10.0, lv_margin_in=0.2,
                    turn_throttle_penalty=0.35,
                )
        finally:
            crt._TORCH_COMPILED_CACHE.clear()
            crt._TORCH_COMPILED_CACHE.update(saved_cache)

        self.assertEqual(shim.inference_mode_entries, 3)
        compiled_names = [name for name, _kw in shim.compiled_calls]
        self.assertIn("_torch_pico2_scale_cmd_fn", compiled_names)
        self.assertIn("_torch_pico2_one_substep_fn", compiled_names)
        self.assertIn("_torch_nom_substeps_fn", compiled_names)
        self.assertNotIn("_torch_pico2_substeps_fn", compiled_names)
        for name, kw in shim.compiled_calls:
            self.assertEqual(kw, {"mode": "default", "dynamic": True}, f"Unexpected compile kwargs for {name}")
        self.assertIn(((crt._P2_PARAM_COUNT,), 0), shim.marked_static)
        # Prove pad_single padded C=1,W=1 calls to N=2 so N=1 never reached _run_batched_rollout_impl
        self.assertIn(((2, 11), 1), shim.marked_static)
        self.assertNotIn(((1, 11), 1), shim.marked_static)
        for k, arr_np in ref_np.items():
            np.testing.assert_allclose(out_t[k], arr_np, rtol=1e-6, atol=1e-6, err_msg=f"torch vs numpy mismatch on {k}")
        for k, arr_one in out_one.items():
            self.assertEqual(arr_one.shape, (1, 1), f"C=1,W=1 padded rollout must preserve (1, 1) shape for {k}")
            np.testing.assert_allclose(
                arr_one, ref_one_padded[k][:1], rtol=1e-6, atol=1e-6,
                err_msg=f"C=1,W=1 open-loop padded rollout mismatch on {k}",
            )
        for k, arr_one_p2 in out_one_p2.items():
            self.assertEqual(arr_one_p2.shape, (1, 1), f"C=1,W=1 pico2 padded rollout must preserve (1, 1) shape for {k}")
            np.testing.assert_allclose(
                arr_one_p2, ref_one_p2_padded[k][:1], rtol=1e-6, atol=1e-6,
                err_msg=f"C=1,W=1 pico2 padded rollout mismatch on {k}",
            )

    def test_v25_compile_fallback_warning_and_observability(self) -> None:
        # Verify synchronous and lazy first-call torch.compile() fallback warnings (printed once),
        # propagation of genuine eager runtime errors, and verbose CLI compile/regime/init logs.
        class _SyncFailingTorch:
            float32 = "f32"
            float64 = "f64"
            int64 = "i64"
            bool = "b"

            @staticmethod
            def compile(_fn, **_kwargs):
                raise RuntimeError("inductor sync boom")

        class _LazyFailingTorch:
            float32 = "f32"
            float64 = "f64"
            int64 = "i64"
            bool = "b"

            @staticmethod
            def compile(_fn, **_kwargs):
                def _bad_compiled(*_a, **_kw):
                    raise RuntimeError("triton lazy boom")
                return _bad_compiled

        def _dummy(x):
            return x + 1

        def _broken_eager(_x):
            raise ValueError("real runtime bug")

        # 1. Synchronous torch.compile() failure
        xp_sync = crt._ArrayOps("torch", _SyncFailingTorch(), "cuda:0", dtype_name="float32")
        self.assertTrue(xp_sync.use_compile)
        sync_key = "unit_test_sync_fallback:float32"
        crt._TORCH_COMPILED_CACHE.pop(sync_key, None)
        buf_sync = io.StringIO()
        try:
            with contextlib.redirect_stderr(buf_sync):
                fn1 = xp_sync.get_compiled("unit_test_sync_fallback", _dummy)
                fn2 = xp_sync.get_compiled("unit_test_sync_fallback", _dummy)
        finally:
            crt._TORCH_COMPILED_CACHE.pop(sync_key, None)
        self.assertIs(fn1, _dummy)
        self.assertIs(fn2, _dummy)
        err_sync = buf_sync.getvalue()
        self.assertEqual(err_sync.count("WARNING:"), 1, f"Expected one-time sync fallback warning, got: {err_sync!r}")
        self.assertIn("unit_test_sync_fallback", err_sync)
        self.assertIn("inductor sync boom", err_sync)

        # 2. Lazy first-call torch.compile() failure falls back once and caches eager fn
        xp_lazy = crt._ArrayOps("torch", _LazyFailingTorch(), "cuda:0", dtype_name="float32")
        lazy_key = "unit_test_lazy_fallback:float32"
        bug_key = "unit_test_lazy_bug:float32"
        crt._TORCH_COMPILED_CACHE.pop(lazy_key, None)
        crt._TORCH_COMPILED_CACHE.pop(bug_key, None)
        buf_lazy = io.StringIO()
        try:
            with contextlib.redirect_stderr(buf_lazy):
                wfn = xp_lazy.get_compiled("unit_test_lazy_fallback", _dummy)
                self.assertEqual(wfn(41), 42)
                self.assertEqual(wfn(99), 100)
                self.assertIs(crt._TORCH_COMPILED_CACHE.get(lazy_key), _dummy)
                # Genuine runtime error in eager fn must propagate rather than be masked
                bfn = xp_lazy.get_compiled("unit_test_lazy_bug", _broken_eager)
                with self.assertRaisesRegex(ValueError, "real runtime bug"):
                    bfn(1)
        finally:
            crt._TORCH_COMPILED_CACHE.pop(lazy_key, None)
            crt._TORCH_COMPILED_CACHE.pop(bug_key, None)
        err_lazy = buf_lazy.getvalue()
        self.assertEqual(err_lazy.count("WARNING:"), 1, f"Expected one-time lazy fallback warning, got: {err_lazy!r}")
        self.assertIn("unit_test_lazy_fallback", err_lazy)
        self.assertIn("triton lazy boom", err_lazy)

        # 3. First-call compile success promotes compiled wrapper into cache & does not catch post-promotion errors
        compiled_calls: list[int] = []
        compiled_wrapper_ref: list = []

        class _SucceedingTorch:
            float32 = "f32"
            float64 = "f64"
            int64 = "i64"
            bool = "b"

            @staticmethod
            def compile(fn, **_kwargs):
                def _compiled_wrapper(x):
                    compiled_calls.append(x)
                    if x < 0:
                        raise RuntimeError("post-promotion runtime error")
                    return fn(x) + 100
                compiled_wrapper_ref.append(_compiled_wrapper)
                return _compiled_wrapper

        xp_ok = crt._ArrayOps("torch", _SucceedingTorch(), "cuda:0", dtype_name="float32")
        ok_key = "unit_test_ok_compile:float32"
        crt._TORCH_COMPILED_CACHE.pop(ok_key, None)
        buf_ok = io.StringIO()
        try:
            with contextlib.redirect_stderr(buf_ok):
                guarded_fn = xp_ok.get_compiled("unit_test_ok_compile", _dummy)
                self.assertEqual(guarded_fn(5), 106)
                promoted = crt._TORCH_COMPILED_CACHE.get(ok_key)
                self.assertIs(promoted, compiled_wrapper_ref[0])
                self.assertIsNot(promoted, guarded_fn)
                self.assertIsNot(promoted, _dummy)
                self.assertEqual(xp_ok.get_compiled("unit_test_ok_compile", _dummy)(7), 108)
                with self.assertRaisesRegex(RuntimeError, "post-promotion runtime error"):
                    guarded_fn(-1)
                self.assertIs(crt._TORCH_COMPILED_CACHE.get(ok_key), compiled_wrapper_ref[0])
        finally:
            crt._TORCH_COMPILED_CACHE.pop(ok_key, None)
        self.assertEqual(buf_ok.getvalue(), "")
        self.assertEqual(compiled_calls, [5, 7, -1])

        # 4. Verbose CLI banner preserves prefix order and emits init/compile start + done lines
        with tempfile.TemporaryDirectory() as tmp_dir:
            tmp = pathlib.Path(tmp_dir)
            cfg_path = tmp / "r85.json"
            cfg_path.write_text(json.dumps(self.cfg_r85, indent=2), encoding="utf-8")
            out_p = tmp / "verbose.json"
            res = _run_cli([
                "--config", str(cfg_path),
                "--world", "world-ccw-line-sq-adv-align",
                "--obstacle-preset", "single_plush",
                "--train-seeds", "0",
                "--generations", "1",
                "--population", "2",
                "--max-steps", "10",
                "--mix-regimes",
                "--g02-tolerance-in", "1.0",
                "--include-open-loop-g02",
                "--backend", "numpy",
                "--seed", "20261250",
                "--out", str(out_p),
            ])
            self.assertEqual(res.returncode, 0, res.stderr)
            self.assertIn(
                "BACKEND: numpy device=cpu dtype=float32 arch=linear pop=2 gens=1 compile=0 "
                "regimes=sensed_nom,sensed_g02,sensed_pico2,sensed_pico2_g02",
                res.stdout,
            )
            self.assertIn("init/compile starting", res.stdout)
            self.assertIn("init/compile done in", res.stdout)

    def test_v25_open_loop_g02_and_turn_throttle_parity(self) -> None:
        # Exact analytical turn_throttle_penalty parity with constant-action linear fixtures,
        # plus end-to-end CEM fitness drop, --curriculum promotion, eval_summary exclusion,
        # inactive-flag warnings/metadata gating, and CLI validation ordering.
        wi = tmr.WorldInstance(
            self.catalog, "world-ccw-line-sq-adv-align", self.cfg_r85, tmr.evaluate_robot_gates(self.cfg_r85),
            seed=0, master_seed=20261250, obstacle_preset="single_plush", g02_tolerance_in=1.0,
        )
        pw = crt.PackedWorlds(
            [
                ("open_loop_g02", False, False, 1.0, wi),
                ("pico2_g02", False, True, 1.0, wi),
                ("sensed_g02", True, False, 1.0, wi),
            ],
            self.cfg_r85,
            self.xp,
        )
        steps = 20
        ttp = 0.5
        cases = (
            ("pos_pos", 0.8, 0.6),
            ("pos_neg", 0.8, -0.6),
            ("neg_pos", -0.8, 0.6),
            ("straight_only", 0.8, 0.0),
            ("spin_only", 0.0, 0.6),
        )
        for label, vb, wb in cases:
            w_list = _make_const_action_linear_weights(vb, wb)
            w_arr = np.array([w_list], dtype=np.float64)
            expected_delta = steps * ttp * abs(math.tanh(vb) * math.tanh(wb))

            b_zero = crt.run_batched_rollout(
                w_arr, pw, max_steps=steps, noise_seed=42, rigid_walls=True,
                arch="linear", hidden_dim=0, turn_throttle_penalty=0.0,
            )
            b_pen = crt.run_batched_rollout(
                w_arr, pw, max_steps=steps, noise_seed=42, rigid_walls=True,
                arch="linear", hidden_dim=0, turn_throttle_penalty=ttp,
            )
            s_zero = tmr.run_episode(
                w_list, wi, self.cfg_r85, max_steps=steps, noise_seed_offset=42,
                rigid_walls=True, arch="linear", hidden_dim=0, sensed_mode=False, pico2_loop=False,
                turn_throttle_penalty=0.0,
            )
            s_pen = tmr.run_episode(
                w_list, wi, self.cfg_r85, max_steps=steps, noise_seed_offset=42,
                rigid_walls=True, arch="linear", hidden_dim=0, sensed_mode=False, pico2_loop=False,
                turn_throttle_penalty=ttp,
            )
            b_delta_ol = float(b_zero["reward"][0, 0] - b_pen["reward"][0, 0])
            b_delta_p2 = float(b_zero["reward"][0, 1] - b_pen["reward"][0, 1])
            b_delta_sensed = float(b_zero["reward"][0, 2] - b_pen["reward"][0, 2])
            s_delta_ol = float(s_zero["reward"] - s_pen["reward"])

            self.assertAlmostEqual(b_delta_ol, expected_delta, places=9, msg=f"{label} batched open-loop delta")
            self.assertAlmostEqual(b_delta_sensed, expected_delta, places=9, msg=f"{label} batched sensed open-loop delta")
            self.assertAlmostEqual(s_delta_ol, expected_delta, places=9, msg=f"{label} scalar open-loop delta")
            self.assertAlmostEqual(b_delta_p2, 0.0, places=9, msg=f"{label} pico2 delta must be 0.0")

        # Verify --help documents --g02-tolerance-in > 0, per-step scale, and enforced-lane requirement
        r_help = _run_cli(["--help"])
        self.assertEqual(r_help.returncode, 0, r_help.stderr)
        self.assertIn("--g02-tolerance-in > 0", r_help.stdout)
        self.assertIn("0.03-0.06", r_help.stdout)
        self.assertIn("world-ccw-line-sq-enf-align", r_help.stdout)

        # CLI determinism, CEM fitness drop, --curriculum promotion, warnings, and bounds rejection
        with tempfile.TemporaryDirectory() as tmp_dir:
            tmp = pathlib.Path(tmp_dir)
            cfg_path = tmp / "r85.json"
            cfg_path.write_text(json.dumps(self.cfg_r85, indent=2), encoding="utf-8")
            base_cmd = [
                "--config", str(cfg_path),
                "--world", "world-ccw-line-sq-adv-align",
                "--obstacle-preset", "single_plush",
                "--train-seeds", "0",
                "--generations", "1",
                "--population", "4",
                "--max-steps", "40",
                "--backend", "numpy",
                "--seed", "20261250",
                "--quiet",
            ]
            mix_cmd = base_cmd + [
                "--ego-symmetric",
                "--mix-regimes",
                "--g02-tolerance-in", "1.0",
                "--include-open-loop-g02",
                "--turn-throttle-penalty", "0.05",
            ]
            out_a = tmp / "v25_a.json"
            out_b = tmp / "v25_b.json"
            ra = _run_cli(mix_cmd + ["--out", str(out_a)])
            rb = _run_cli(mix_cmd + ["--out", str(out_b)])
            self.assertEqual(ra.returncode, 0, ra.stderr)
            self.assertEqual(rb.returncode, 0, rb.stderr)
            self.assertNotIn("WARNING:", ra.stderr)
            self.assertEqual(out_a.read_text(encoding="utf-8"), out_b.read_text(encoding="utf-8"))
            pol = json.loads(out_a.read_text(encoding="utf-8"))
            tmr.validate_policy_payload(pol)
            self.assertTrue(pol.get("include_open_loop_g02"))
            self.assertAlmostEqual(float(pol.get("turn_throttle_penalty", 0.0)), 0.05, places=4)
            self.assertIn("sensed_g02", pol.get("eval_summary", {}).get("by_regime", {}))

            # Warm-started CEM fitness must drop strictly under --turn-throttle-penalty 0.5 vs 0.0,
            # while post-training eval_summary excludes training-only turn_throttle_penalty.
            init_pol = dict(pol)
            init_pol["weights"] = _make_const_action_linear_weights(0.8, -0.6)
            init_path = tmp / "init_const.json"
            init_path.write_text(json.dumps(init_pol, indent=2), encoding="utf-8")
            out_f0 = tmp / "fit_0.json"
            out_f5 = tmp / "fit_5.json"
            warm_cmd = base_cmd + [
                "--mix-regimes",
                "--g02-tolerance-in", "1.0",
                "--include-open-loop-g02",
                "--init-policy", str(init_path),
                "--init-std", "0.02",
            ]
            rf0 = _run_cli(warm_cmd + ["--turn-throttle-penalty", "0.0", "--out", str(out_f0)])
            rf5 = _run_cli(warm_cmd + ["--turn-throttle-penalty", "0.5", "--out", str(out_f5)])
            self.assertEqual(rf0.returncode, 0, rf0.stderr)
            self.assertEqual(rf5.returncode, 0, rf5.stderr)
            p_f0 = json.loads(out_f0.read_text(encoding="utf-8"))
            p_f5 = json.loads(out_f5.read_text(encoding="utf-8"))
            self.assertLess(
                p_f5["training_curve"][0]["best_fitness"],
                p_f0["training_curve"][0]["best_fitness"] - 1.0,
            )
            self.assertLess(
                p_f5["training_curve"][0]["mean_elite_fitness"],
                p_f0["training_curve"][0]["mean_elite_fitness"] - 1.0,
            )
            # Re-evaluate p_f5 weights on EVAL_SEEDS with turn_throttle_penalty=0.0 to confirm unpenalized eval
            gates_r85 = tmr.evaluate_robot_gates(self.cfg_r85)
            eval_entries = [
                (
                    r_lbl, r_s, r_p2, r_g02,
                    tmr.WorldInstance(
                        self.catalog, "world-ccw-line-sq-adv-align", self.cfg_r85, gates_r85,
                        seed=s, master_seed=20261250, obstacle_preset="single_plush",
                        g02_tolerance_in=r_g02,
                    ),
                )
                for r_lbl, r_s, r_p2, r_g02 in tmr._build_regime_schedule(True, True, 1.0, True, include_open_loop_g02=True)
                for s in tmr.EVAL_SEEDS
            ]
            pw_ev = crt.PackedWorlds(eval_entries, self.cfg_r85, crt._ArrayOps("numpy", None, "cpu", dtype_name="float32"))
            ev_check = crt.run_batched_rollout(
                np.array([p_f5["weights"]], dtype=np.float64), pw_ev,
                max_steps=40, noise_seed=20261250 + 1000, rigid_walls=True,
                arch="linear", hidden_dim=0, turn_throttle_penalty=0.0,
            )
            g02_idx = pw_ev.unique_regimes.index("sensed_g02")
            g02_mask = (pw_ev.regime_idx_np == g02_idx)
            self.assertAlmostEqual(
                p_f5["eval_summary"]["by_regime"]["sensed_g02"]["mean_reward"],
                round(float(np.mean(ev_check["reward"][0, g02_mask])), 4),
                places=4,
            )

            # --curriculum --include-open-loop-g02 promotes default g02 0.0 -> 1.0 with no warning
            out_curr = tmp / "v25_curr.json"
            r_curr = _run_cli(base_cmd + [
                "--curriculum", "--include-open-loop-g02", "--out", str(out_curr),
            ])
            self.assertEqual(r_curr.returncode, 0, r_curr.stderr)
            self.assertNotIn("WARNING:", r_curr.stderr)
            pol_curr = json.loads(out_curr.read_text(encoding="utf-8"))
            self.assertAlmostEqual(float(pol_curr["g02_tolerance_in"]), 1.0, places=4)
            self.assertTrue(pol_curr.get("include_open_loop_g02"))
            self.assertIn("sensed_g02", pol_curr.get("eval_summary", {}).get("by_regime", {}))

            # Bounds rejection and clean validation ordering (no WARNING before fatal ERROR)
            bad_out = tmp / "bad_ttp.json"
            for bad_v in ("-0.1", "2.5", "nan", "inf"):
                r_bad = _run_cli(base_cmd + ["--turn-throttle-penalty", bad_v, "--out", str(bad_out)])
                self.assertNotEqual(r_bad.returncode, 0, f"Expected rejection for --turn-throttle-penalty {bad_v}")
                self.assertIn("--turn-throttle-penalty", r_bad.stderr, f"Expected validation error for {bad_v}, got: {r_bad.stderr}")
            r_bad_init = _run_cli(base_cmd + [
                "--pico2-loop", "--include-open-loop-g02", "--init-std", "9.9", "--out", str(bad_out),
            ])
            self.assertNotEqual(r_bad_init.returncode, 0)
            self.assertNotIn("WARNING:", r_bad_init.stderr)
            self.assertFalse(bad_out.exists())

            # Inactive-flag metadata gating & stderr warnings (including --lv-margin-in on advisory world)
            out_zero = tmp / "v25_g02_zero.json"
            r_zero = _run_cli(base_cmd + [
                "--mix-regimes", "--g02-tolerance-in", "0.0", "--include-open-loop-g02", "--out", str(out_zero),
            ])
            self.assertEqual(r_zero.returncode, 0, r_zero.stderr)
            self.assertIn("WARNING:", r_zero.stderr)
            self.assertIn("--include-open-loop-g02", r_zero.stderr)
            pol_zero = json.loads(out_zero.read_text(encoding="utf-8"))
            self.assertNotIn("include_open_loop_g02", pol_zero)
            self.assertNotIn("sensed_g02", pol_zero.get("eval_summary", {}).get("by_regime", {}))

            out_p2_only = tmp / "v25_pico2_only.json"
            r_p2_only = _run_cli(base_cmd + [
                "--pico2-loop", "--turn-throttle-penalty", "0.2", "--include-open-loop-g02",
                "--lv-margin-in", "0.6", "--out", str(out_p2_only),
            ])
            self.assertEqual(r_p2_only.returncode, 0, r_p2_only.stderr)
            self.assertIn("WARNING:", r_p2_only.stderr)
            self.assertIn("--turn-throttle-penalty", r_p2_only.stderr)
            self.assertIn("--include-open-loop-g02", r_p2_only.stderr)
            self.assertIn("--lv-margin-in", r_p2_only.stderr)
            pol_p2_only = json.loads(out_p2_only.read_text(encoding="utf-8"))
            self.assertNotIn("turn_throttle_penalty", pol_p2_only)
            self.assertNotIn("include_open_loop_g02", pol_p2_only)
            self.assertNotIn("lv_margin_in", pol_p2_only)
            self.assertNotIn("mean_open_loop_turn_throttle", pol_p2_only["eval_summary"])

    def test_v26_m6_dead_lane_split_and_layout_parity(self) -> None:
        # 1. _eval_policies_batched layout="wc" parity with scalar eval_linear_policy & eval_mlp_policy
        rng = np.random.default_rng(456)
        obs_cw = rng.normal(0.0, 0.5, size=(3, 4, tmr.OBS_LEN))
        obs_wc = np.transpose(obs_cw, (1, 0, 2)).copy()  # [W=4, C=3, F]

        w_lin = rng.normal(0.0, 0.4, size=(3, tmr.POLICY_WEIGHT_COUNT))
        v_wc, w_wc = crt._eval_policies_batched(self.xp, self.xp.f(w_lin), self.xp.f(obs_wc), "linear", 0, layout="wc")
        for w_i in range(4):
            for c_i in range(3):
                vr, wr = tmr.eval_linear_policy(w_lin[c_i].tolist(), obs_wc[w_i, c_i].tolist())
                self.assertAlmostEqual(float(v_wc[w_i * 3 + c_i]), vr, places=6)
                self.assertAlmostEqual(float(w_wc[w_i * 3 + c_i]), wr, places=6)

        h = 6
        w_mlp = rng.normal(0.0, 0.35, size=(3, tmr.mlp_weight_count(h)))
        vm_wc, wm_wc = crt._eval_policies_batched(self.xp, self.xp.f(w_mlp), self.xp.f(obs_wc), "mlp", h, layout="wc")
        for w_i in range(4):
            for c_i in range(3):
                vr, wr = tmr.eval_mlp_policy(w_mlp[c_i].tolist(), obs_wc[w_i, c_i].tolist(), h)
                self.assertAlmostEqual(float(vm_wc[w_i * 3 + c_i]), vr, places=6)
                self.assertAlmostEqual(float(wm_wc[w_i * 3 + c_i]), wr, places=6)

        with self.assertRaises(ValueError):
            crt._eval_policies_batched(self.xp, self.xp.f(w_lin), self.xp.f(obs_cw), "linear", 0, layout="invalid")

        # 2. Asymmetric [nom, nom, pico2] PackedWorlds partitioning & caller-order metadata
        #    with distinct seeds so every (c, w) cell is uniquely identifiable against scalar run_episode().
        gates = tmr.evaluate_robot_gates(self.cfg_sq)
        wi_adv = tmr.WorldInstance(
            self.catalog, "world-ccw-line-sq-adv-align", self.cfg_sq, gates,
            seed=0, master_seed=20261260, obstacle_preset="single_plush",
        )
        wi_enf_s1 = tmr.WorldInstance(
            self.catalog, "world-ccw-line-sq-enf-align", self.cfg_sq, gates,
            seed=1, master_seed=20261260, obstacle_preset="single_plush", g02_tolerance_in=1.0,
        )
        wi_enf = tmr.WorldInstance(
            self.catalog, "world-ccw-line-sq-enf-align", self.cfg_sq, gates,
            seed=2, master_seed=20261260, obstacle_preset="single_plush", g02_tolerance_in=1.0,
        )
        asym_entries = [
            ("sensed_nom", True, False, 0.0, wi_adv),
            ("sensed_g02", True, False, 1.0, wi_enf_s1),
            ("sensed_pico2_g02", True, True, 1.0, wi_enf),
        ]
        asym_p2_major = [
            ("sensed_pico2", True, True, 0.0, wi_adv),
            ("sensed_pico2_g02", True, True, 1.0, wi_enf),
            ("sensed_nom", True, False, 0.0, wi_enf_s1),
        ]
        pw_asym_np = crt.PackedWorlds(asym_entries, self.cfg_sq, self.xp)
        self.assertEqual(pw_asym_np.p2_world_count, 1)
        self.assertEqual(pw_asym_np.nom_world_count, 2)
        np.testing.assert_array_equal(pw_asym_np.packed_to_orig_np, np.array([2, 0, 1], dtype=np.int64))
        np.testing.assert_array_equal(pw_asym_np.orig_to_packed_np, np.array([1, 2, 0], dtype=np.int64))
        self.assertEqual(pw_asym_np.regime_labels, ["sensed_nom", "sensed_g02", "sensed_pico2_g02"])
        np.testing.assert_array_equal(pw_asym_np.is_enforced_orig_np, np.array([False, True, True]))
        np.testing.assert_array_equal(pw_asym_np.pico2_flag_orig_np, np.array([False, False, True]))
        self.assertFalse(hasattr(pw_asym_np, "is_enforced_np"))

        # Verify PackedWorlds.unpack_to_caller_cw maps packed [W_packed, C] flat vector back to [C, W_orig]
        packed_probe = np.array([200.0, 201.0, 100.0, 101.0, 110.0, 111.0], dtype=np.float64)
        np.testing.assert_array_equal(
            pw_asym_np.unpack_to_caller_cw(packed_probe, 2),
            np.array([[100.0, 110.0, 200.0], [101.0, 111.0, 201.0]], dtype=np.float64),
        )

        # 3. End-to-end Torch-shim vs NumPy parity across all batch shapes, MLP layout="wc",
        #    independent per-(c, w) scalar oracle check, pad_single disjuncts, track_turn_throttle=False,
        #    and ~drive_p2 p2_state masking.
        w_batch2 = np.array(
            [
                _make_const_action_linear_weights(0.75, -0.45),
                _make_const_action_linear_weights(0.60, 0.30),
            ],
            dtype=np.float64,
        )
        all_p2_entries = [
            ("sensed_pico2", True, True, 0.0, wi_adv),
            ("sensed_pico2_g02", True, True, 1.0, wi_enf),
        ]
        all_nom_entries = [
            ("sensed_nom", True, False, 0.0, wi_adv),
            ("sensed_g02", True, False, 1.0, wi_enf),
        ]
        mixed_1_1_entries = [
            ("sensed_nom", True, False, 0.0, wi_adv),
            ("sensed_pico2", True, True, 0.0, wi_enf),
        ]
        ref_asym = crt.run_batched_rollout(
            w_batch2, pw_asym_np, max_steps=16, noise_seed=42, rigid_walls=True,
            arch="linear", hidden_dim=0, lv_penalty=10.0, lv_margin_in=0.2, turn_throttle_penalty=0.25,
        )
        # Independent per-(c, w) scalar run_episode() oracle check on non-self-inverse [nom, nom, pico2]
        # (immediately catches swapping orig_to_packed_np vs packed_to_orig_np or bad transpose)
        for c_i in range(2):
            for w_i, (_lbl, s_flag, p2_flag, _g02, wi_item) in enumerate(asym_entries):
                sc = tmr.run_episode(
                    w_batch2[c_i].tolist(), wi_item, self.cfg_sq, max_steps=16,
                    noise_seed_offset=42, rigid_walls=True, arch="linear", hidden_dim=0,
                    sensed_mode=s_flag, pico2_loop=p2_flag,
                    lv_penalty=10.0, lv_margin_in=0.2, turn_throttle_penalty=0.25,
                )
                for k_det in ("mean_open_loop_turn_throttle", "progress_in", "score", "wall_contacts", "vehicle_contacts", "line_violations"):
                    self.assertAlmostEqual(
                        float(ref_asym[k_det][c_i, w_i]), sc[k_det], places=6,
                        msg=f"Asymmetric oracle mismatch at (c={c_i}, w={w_i}) key={k_det}",
                    )
        # Verify track_turn_throttle=False preserves exact reward/score/progress while returning zero turn_throttle
        ref_asym_nott = crt.run_batched_rollout(
            w_batch2, pw_asym_np, max_steps=16, noise_seed=42, rigid_walls=True,
            arch="linear", hidden_dim=0, lv_penalty=10.0, lv_margin_in=0.2, turn_throttle_penalty=0.25,
            track_turn_throttle=False,
        )
        np.testing.assert_array_equal(ref_asym_nott["mean_open_loop_turn_throttle"], np.zeros((2, 3), dtype=np.float64))
        for k_keep in ("reward", "score", "laps", "completed", "finish_s", "progress_in", "line_violations"):
            np.testing.assert_allclose(ref_asym_nott[k_keep], ref_asym[k_keep], rtol=1e-9, atol=1e-9)

        ref_all_p2 = crt.run_batched_rollout(
            w_batch2, crt.PackedWorlds(all_p2_entries, self.cfg_sq, self.xp),
            max_steps=16, noise_seed=42, rigid_walls=True, arch="linear", hidden_dim=0,
        )
        ref_all_nom = crt.run_batched_rollout(
            w_batch2, crt.PackedWorlds(all_nom_entries, self.cfg_sq, self.xp),
            max_steps=16, noise_seed=42, rigid_walls=True, arch="linear", hidden_dim=0, turn_throttle_penalty=0.25,
        )
        ref_1_1_padded = crt.run_batched_rollout(
            np.repeat(w_batch2[:1], 2, axis=0),
            crt.PackedWorlds(mixed_1_1_entries, self.cfg_sq, self.xp),
            max_steps=12, noise_seed=42, rigid_walls=True, arch="linear", hidden_dim=0, turn_throttle_penalty=0.25,
        )
        ref_mlp_asym = crt.run_batched_rollout(
            w_mlp[:2], pw_asym_np, max_steps=10, noise_seed=42, rigid_walls=True,
            arch="mlp", hidden_dim=h, turn_throttle_penalty=0.15,
        )
        # Non-rigid-walls mixed batch parity against independent scalar run_episode (prev_x/prev_y safety)
        ref_nonrigid = crt.run_batched_rollout(
            w_batch2, pw_asym_np, max_steps=16, noise_seed=42, rigid_walls=False,
            arch="linear", hidden_dim=0, lv_penalty=10.0, lv_margin_in=0.2,
        )
        for c_i in range(2):
            for w_i, (_lbl, s_flag, p2_flag, _g02, wi_item) in enumerate(asym_entries):
                sc_nr = tmr.run_episode(
                    w_batch2[c_i].tolist(), wi_item, self.cfg_sq, max_steps=16,
                    noise_seed_offset=42, rigid_walls=False, arch="linear", hidden_dim=0,
                    sensed_mode=s_flag, pico2_loop=p2_flag, lv_penalty=10.0, lv_margin_in=0.2,
                )
                for k_nr in ("progress_in", "score", "line_violations"):
                    self.assertAlmostEqual(float(ref_nonrigid[k_nr][c_i, w_i]), sc_nr[k_nr], places=6)

        # Genuine PHASE_EXCHANGE -> PHASE_EXIT_PIT parity across mixed [pico2, open-loop] batch:
        # short straight route completes ENTER (+25) -> LAP1 (+40) -> LAP2 (+40) -> TO_PIT ->
        # 8 s EXCHANGE dwell (+65; reset_p2 & ~drive_p2 p2_state masking + PHASE_EXCHANGE L15 exclusion) ->
        # EXIT_PIT post-exchange driving in 210 steps (<0.2 s).
        wi_exch = copy.deepcopy(wi_adv)
        sx, sy = wi_exch.start_center
        def _short_route(x0: float, x1: float, n_pts: int) -> tmr.RoutePath:
            return tmr.RoutePath([(x0 + (x1 - x0) * i / (n_pts - 1), sy) for i in range(n_pts)])
        wi_exch.routes = {
            "ENTER": _short_route(sx, sx + 1.5, 4),
            "LAP": _short_route(sx + 1.5, sx + 3.5, 5),
            "TO_PIT": _short_route(sx + 3.5, sx + 5.0, 4),
            "EXIT_PIT": _short_route(sx + 5.0, sx + 10.0, 8),
            "PARK": _short_route(sx + 5.0, sx + 7.0, 4),
        }
        wi_exch.lap_length_in = 1.0
        w_exch = np.zeros((2, tmr.POLICY_WEIGHT_COUNT), dtype=np.float64)
        w_exch[:, tmr.OBS_LEN] = 0.7
        w_exch[0, 2 * tmr.OBS_LEN + 1] = 0.02
        w_exch[1, 2 * tmr.OBS_LEN + 1] = -0.02
        exch_entries = [
            ("sensed_nom", True, False, 0.0, wi_exch),
            ("sensed_pico2", True, True, 0.0, wi_exch),
        ]
        ref_exch = crt.run_batched_rollout(
            w_exch, crt.PackedWorlds(exch_entries, self.cfg_sq, self.xp),
            max_steps=210, noise_seed=42, rigid_walls=True, arch="linear", hidden_dim=0,
            turn_throttle_penalty=0.5,
        )
        # Score >= 180 proves ENTER (+25) + 2 clean laps (+80) + PHASE_EXCHANGE completion (+65);
        # progress_in > 9.0 proves post-exchange driving in PHASE_EXIT_PIT (>7.0 pre-exchange distance);
        # open-loop turn throttle > 0.010 proves 160 PHASE_EXCHANGE dwell steps were excluded from denominator.
        self.assertTrue(np.all(ref_exch["score"] >= 180.0))
        self.assertTrue(np.all(ref_exch["progress_in"] > 9.0))
        self.assertTrue(np.all(ref_exch["mean_open_loop_turn_throttle"][:, 1] == 0.0))
        self.assertTrue(np.all(ref_exch["mean_open_loop_turn_throttle"][:, 0] > 0.010))

        p2_shapes: list[tuple[int, ...]] = []
        nom_shapes: list[tuple[int, ...]] = []
        real_p2_one = crt._torch_pico2_one_substep_fn
        real_nom_sub = crt._torch_nom_substeps_fn

        def _spy_p2_one(*args, **kwargs):
            p2_shapes.append(tuple(np.asarray(args[0]).shape))
            return real_p2_one(*args, **kwargs)

        def _spy_nom_sub(*args, **kwargs):
            nom_shapes.append(tuple(np.asarray(args[0]).shape))
            return real_nom_sub(*args, **kwargs)

        shim = _NumPyTorchShim()
        saved_cache = dict(crt._TORCH_COMPILED_CACHE)
        crt._TORCH_COMPILED_CACHE.clear()
        try:
            with (
                mock.patch.dict(sys.modules, {"torch": shim}),
                mock.patch.object(crt, "_torch_pico2_one_substep_fn", side_effect=_spy_p2_one),
                mock.patch.object(crt, "_torch_nom_substeps_fn", side_effect=_spy_nom_sub),
            ):
                xp_t = crt._ArrayOps("torch", shim, "cuda:0", dtype_name="float64")
                # Exercise Torch _eval_policies_batched linear AND MLP layout="wc" directly
                vl_wc_t, wl_wc_t = crt._eval_policies_batched(xp_t, xp_t.f(w_lin), xp_t.f(obs_wc), "linear", 0, layout="wc")
                np.testing.assert_allclose(np.asarray(vl_wc_t), v_wc, rtol=1e-6, atol=1e-6)
                np.testing.assert_allclose(np.asarray(wl_wc_t), w_wc, rtol=1e-6, atol=1e-6)
                vm_wc_t, wm_wc_t = crt._eval_policies_batched(xp_t, xp_t.f(w_mlp), xp_t.f(obs_wc), "mlp", h, layout="wc")
                np.testing.assert_allclose(np.asarray(vm_wc_t), vm_wc, rtol=1e-6, atol=1e-6)
                np.testing.assert_allclose(np.asarray(wm_wc_t), wm_wc, rtol=1e-6, atol=1e-6)

                out_asym = crt.run_batched_rollout(
                    w_batch2, crt.PackedWorlds(asym_entries, self.cfg_sq, xp_t),
                    max_steps=16, noise_seed=42, rigid_walls=True, arch="linear", hidden_dim=0,
                    lv_penalty=10.0, lv_margin_in=0.2, turn_throttle_penalty=0.25,
                )
                # Verify zero dead lanes on asymmetric mixed batch: n_p2 = 1*2 = 2, n_nom = 2*2 = 4 (never 6!)
                self.assertTrue(len(p2_shapes) > 0 and all(s == (2,) for s in p2_shapes), f"Unexpected p2 shapes: {set(p2_shapes)}")
                self.assertTrue(len(nom_shapes) > 0 and all(s == (4,) for s in nom_shapes), f"Unexpected nom shapes: {set(nom_shapes)}")

                # End-to-end Torch-shim MLP-6 and non-rigid-walls rollouts on asymmetric mixed batch
                out_mlp_asym = crt.run_batched_rollout(
                    w_mlp[:2], crt.PackedWorlds(asym_entries, self.cfg_sq, xp_t),
                    max_steps=10, noise_seed=42, rigid_walls=True, arch="mlp", hidden_dim=h,
                    turn_throttle_penalty=0.15,
                )
                out_nonrigid = crt.run_batched_rollout(
                    w_batch2, crt.PackedWorlds(asym_entries, self.cfg_sq, xp_t),
                    max_steps=16, noise_seed=42, rigid_walls=False, arch="linear", hidden_dim=0,
                    lv_penalty=10.0, lv_margin_in=0.2,
                )
                # Torch-shim vs NumPy PHASE_EXCHANGE -> PHASE_EXIT_PIT parity across compiled mixed batch
                out_exch = crt.run_batched_rollout(
                    w_exch, crt.PackedWorlds(exch_entries, self.cfg_sq, xp_t),
                    max_steps=210, noise_seed=42, rigid_walls=True, arch="linear", hidden_dim=0,
                    turn_throttle_penalty=0.5,
                )

                p2_shapes.clear()
                nom_shapes.clear()
                out_all_p2 = crt.run_batched_rollout(
                    w_batch2, crt.PackedWorlds(all_p2_entries, self.cfg_sq, xp_t),
                    max_steps=16, noise_seed=42, rigid_walls=True, arch="linear", hidden_dim=0,
                )
                self.assertTrue(len(p2_shapes) > 0 and len(nom_shapes) == 0)

                p2_shapes.clear()
                nom_shapes.clear()
                out_all_nom = crt.run_batched_rollout(
                    w_batch2, crt.PackedWorlds(all_nom_entries, self.cfg_sq, xp_t),
                    max_steps=16, noise_seed=42, rigid_walls=True, arch="linear", hidden_dim=0,
                    turn_throttle_penalty=0.25,
                )
                self.assertTrue(len(nom_shapes) > 0 and len(p2_shapes) == 0)

                # Compiled C=1 pad_single disjuncts: (1+1), (1 p2 + 2 nom), and (2 p2 + 1 nom)
                p2_shapes.clear()
                nom_shapes.clear()
                out_1_1 = crt.run_batched_rollout(
                    w_batch2[:1], crt.PackedWorlds(mixed_1_1_entries, self.cfg_sq, xp_t),
                    max_steps=12, noise_seed=42, rigid_walls=True, arch="linear", hidden_dim=0,
                    turn_throttle_penalty=0.25,
                )
                out_1_2 = crt.run_batched_rollout(
                    w_batch2[:1], crt.PackedWorlds(asym_entries, self.cfg_sq, xp_t),
                    max_steps=8, noise_seed=42, rigid_walls=True, arch="linear", hidden_dim=0,
                    track_turn_throttle=False,
                )
                out_2_1 = crt.run_batched_rollout(
                    w_batch2[:1], crt.PackedWorlds(asym_p2_major, self.cfg_sq, xp_t),
                    max_steps=8, noise_seed=42, rigid_walls=True, arch="linear", hidden_dim=0,
                    track_turn_throttle=False,
                )
                self.assertNotIn((1,), set(p2_shapes))
                self.assertNotIn((1,), set(nom_shapes))
        finally:
            crt._TORCH_COMPILED_CACHE.clear()
            crt._TORCH_COMPILED_CACHE.update(saved_cache)

        self.assertNotIn(((1, 11), 1), shim.marked_static)
        for label, out_t, ref_np_dict in (
            ("asym_mixed", out_asym, ref_asym),
            ("asym_mlp6", out_mlp_asym, ref_mlp_asym),
            ("nonrigid_mixed", out_nonrigid, ref_nonrigid),
            ("exchange_mixed", out_exch, ref_exch),
            ("all_p2", out_all_p2, ref_all_p2),
            ("all_nom", out_all_nom, ref_all_nom),
        ):
            for k, arr_ref in ref_np_dict.items():
                np.testing.assert_allclose(out_t[k], arr_ref, rtol=1e-6, atol=1e-6, err_msg=f"{label} mismatch on {k}")
        for k, arr_1_1 in out_1_1.items():
            self.assertEqual(arr_1_1.shape, (1, 2), f"C=1,W=2 must preserve (1, 2) shape for {k}")
            np.testing.assert_allclose(arr_1_1, ref_1_1_padded[k][:1], rtol=1e-6, atol=1e-6, err_msg=f"C=1,W=2 mismatch on {k}")
        for tag, out_3 in (("1_2", out_1_2), ("2_1", out_2_1)):
            for k, arr_3 in out_3.items():
                self.assertEqual(arr_3.shape, (1, 3), f"C=1,W=3 ({tag}) must preserve (1, 3) shape for {k}")

    def test_v26_enforced_and_also_config_weighting_and_telemetry(self) -> None:
        gates_sq = tmr.evaluate_robot_gates(self.cfg_sq)
        gates_r85 = tmr.evaluate_robot_gates(self.cfg_r85)
        wi_adv = tmr.WorldInstance(
            self.catalog, "world-ccw-line-sq-adv-align", self.cfg_sq, gates_sq,
            seed=0, master_seed=20261260, obstacle_preset="single_plush",
        )
        wi_enf = tmr.WorldInstance(
            self.catalog, "world-ccw-line-sq-enf-align", self.cfg_sq, gates_sq,
            seed=0, master_seed=20261260, obstacle_preset="single_plush",
        )
        wi_r85 = tmr.WorldInstance(
            self.catalog, "world-ccw-line-sq-adv-align", self.cfg_r85, gates_r85,
            seed=0, master_seed=20261260, obstacle_preset="single_plush",
        )

        # 1. Exact fitness parity with train_modular_rl._score_candidate_regimes + config_weights
        # Order sensed_pico2 as (wi_enf, wi_adv) so caller-order is_enforced_orig_np [F, T, T, F]
        # is the bitwise complement of packed-order is_enforced [T, F, F, T].
        pw_sq = crt.PackedWorlds(
            [
                ("sensed_nom", True, False, 0.0, wi_adv),
                ("sensed_nom", True, False, 0.0, wi_enf),
                ("sensed_pico2", True, True, 0.0, wi_enf),
                ("sensed_pico2", True, True, 0.0, wi_adv),
            ],
            self.cfg_sq,
            self.xp,
            regime_weights={"sensed_nom": 1.0, "sensed_pico2": 2.0},
        )
        self.assertEqual(pw_sq.is_enforced_orig_np.tolist(), [False, True, True, False])
        self.assertEqual(np.asarray(pw_sq.is_enforced).tolist(), [True, False, False, True])
        roll_sq = {
            "reward": np.array([[10.0, 2.0, 15.0, 25.0]], dtype=np.float64),
            "completed": np.array([[0.0, 0.0, 0.0, 0.0]], dtype=np.float64),
            "finish_s": np.array([[130.0, 130.0, 130.0, 130.0]], dtype=np.float64),
        }
        w_zero = np.zeros((1, tmr.POLICY_WEIGHT_COUNT), dtype=np.float64)
        obj_w4 = tmr.TrainingObjectiveConfig(enforced_world_weight=4.0, worst_regime_weight=0.5)
        fit_sq = crt._aggregate_candidate_fitness(
            roll_sq, w_zero, pw_sq, nuisance_idxs=[], arch="linear", mix_regimes=True, objective=obj_w4,
        )
        # nom=(1*10+4*2)/5=3.6 (wt 1), p2=(4*15+1*25)/5=17.0 (wt 2), worst=min(3.6, 2.0, 17.0, 15.0)=2.0
        expected_sq = 2.0 * ((3.6 + 2.0 * 17.0) / 3.0 + 0.5 * 2.0)
        self.assertAlmostEqual(float(fit_sq[0]), expected_sq, places=9)

        # mix_regimes=False on single regime [adv=10, enf=2]
        pw_single = crt.PackedWorlds(
            [("single", True, False, 0.0, wi_adv), ("single", True, False, 0.0, wi_enf)],
            self.cfg_sq,
            self.xp,
        )
        roll_single = {"reward": np.array([[10.0, 2.0]], dtype=np.float64)}
        fit_s1 = crt._aggregate_candidate_fitness(
            roll_single, w_zero, pw_single, nuisance_idxs=[], arch="linear", mix_regimes=False,
            objective=tmr.TrainingObjectiveConfig(enforced_world_weight=1.0),
        )
        fit_s4 = crt._aggregate_candidate_fitness(
            roll_single, w_zero, pw_single, nuisance_idxs=[], arch="linear", mix_regimes=False,
            objective=tmr.TrainingObjectiveConfig(enforced_world_weight=4.0),
        )
        self.assertAlmostEqual(float(fit_s1[0]), 12.0, places=9)
        self.assertAlmostEqual(float(fit_s4[0]), 7.2, places=9)

        # Multi-config weighting (C=2):
        # - Candidate 0 worst regime is primary enforced world (2.0); secondary config has higher rewards (30.0)
        # - Candidate 1 worst regime is secondary config (-5.0), proving config_weights=(1.0, 0.4) preserves
        #   unweighted secondary worst_reg protection while down-weighting secondary mean_all
        # - Also checks mix_regimes=True with enforced_world_weight=1.0 (no enforced-only worst floor)
        #   and mix_regimes=False multi-config weighting.
        pw_r85 = crt.PackedWorlds(
            [("sensed_nom", True, False, 0.0, wi_r85), ("sensed_pico2", True, True, 0.0, wi_r85)],
            self.cfg_r85,
            self.xp,
        )
        roll_sq2 = {
            "reward": np.array([[10.0, 2.0, 15.0, 25.0], [10.0, 10.0, 8.0, 16.0]], dtype=np.float64),
            "completed": np.zeros((2, 4), dtype=np.float64),
            "finish_s": np.full((2, 4), 130.0, dtype=np.float64),
        }
        roll_r85_2 = {
            "reward": np.array([[30.0, 30.0], [-5.0, 20.0]], dtype=np.float64),
            "completed": np.zeros((2, 2), dtype=np.float64),
            "finish_s": np.full((2, 2), 130.0, dtype=np.float64),
        }
        w_zero2 = np.zeros((2, tmr.POLICY_WEIGHT_COUNT), dtype=np.float64)
        # eww=1.0 on mixed worlds must NOT inject enforced-only worst floor (nom mean=(10+2)/2=6.0, not 2.0)
        obj_w1 = tmr.TrainingObjectiveConfig(enforced_world_weight=1.0, worst_regime_weight=0.5)
        fit_sq_w1 = crt._aggregate_candidate_fitness(
            roll_sq2, w_zero2, pw_sq, nuisance_idxs=[], arch="linear", mix_regimes=True, objective=obj_w1,
        )
        self.assertAlmostEqual(float(fit_sq_w1[0]), 2.0 * ((1.0 * 6.0 + 2.0 * 20.0) / 3.0 + 0.5 * 6.0), places=9)

        fit_mc_eq = crt._aggregate_multi_config_fitness(
            [roll_sq2, roll_r85_2], w_zero2, [pw_sq, pw_r85],
            nuisance_idxs=[], arch="linear", mix_regimes=True, objective=obj_w4,
            config_weights=(1.0, 1.0),
        )
        fit_mc_40 = crt._aggregate_multi_config_fitness(
            [roll_sq2, roll_r85_2], w_zero2, [pw_sq, pw_r85],
            nuisance_idxs=[], arch="linear", mix_regimes=True, objective=obj_w4,
            config_weights=(1.0, 0.4),
        )
        self.assertLess(float(fit_mc_40[0]), float(fit_mc_eq[0]))
        expected_mean_40_c0 = (1.0 * 3.6 + 2.0 * 17.0 + 0.4 * 30.0 + 0.4 * 30.0) / (1.0 + 2.0 + 0.4 + 0.4)
        self.assertAlmostEqual(float(fit_mc_40[0]), 1.0 * (expected_mean_40_c0 + 0.5 * 2.0), places=9)
        # Cand 1: sq nom=10.0 (wt 1), sq p2=(4*8+1*16)/5=9.6 (wt 2), r85 nom=-5.0 (wt 0.4), r85 p2=20.0 (wt 0.4)
        expected_mean_40_c1 = (1.0 * 10.0 + 2.0 * 9.6 + 0.4 * (-5.0) + 0.4 * 20.0) / (1.0 + 2.0 + 0.4 + 0.4)
        # Secondary config worst (-5.0) remains unweighted in worst_reg!
        self.assertAlmostEqual(float(fit_mc_40[1]), 1.0 * (expected_mean_40_c1 + 0.5 * (-5.0)), places=9)

        # mix_regimes=False multi-config weighted mean
        fit_mc_single = crt._aggregate_multi_config_fitness(
            [roll_sq2, roll_r85_2], w_zero2, [pw_sq, pw_r85],
            nuisance_idxs=[], arch="linear", mix_regimes=False, objective=obj_w4,
            config_weights=(1.0, 0.4),
        )
        # sq caller-order weights: [1, 4, 4, 1] (sum 10), r85 weights: [0.4, 0.4] (sum 0.8), tot_w=10.8, tot_worlds=6
        expected_mc_s0 = 6.0 * (10.0 * 1.0 + 2.0 * 4.0 + 15.0 * 4.0 + 25.0 * 1.0 + 30.0 * 0.4 + 30.0 * 0.4) / 10.8
        self.assertAlmostEqual(float(fit_mc_single[0]), expected_mc_s0, places=9)

        # _summarize_training_telemetry uses caller-order is_enforced_orig_np (non-zero on idx 1,2; 0 on idx 0,3)
        roll_sq2["line_violations"] = np.array([[0.0, 2.0, 4.0, 0.0], [0.0, 0.0, 1.0, 0.0]], dtype=np.float64)
        roll_r85_2["line_violations"] = np.zeros((2, 2), dtype=np.float64)
        tags_mc = ["square_10in_202mm", "round_8_5in_190mm"]
        lv_c0, wv_c0, wl_c0 = crt._summarize_training_telemetry(
            [roll_sq2, roll_r85_2], [pw_sq, pw_r85], 0,
            mix_regimes=True, objective=obj_w4, cfg_tags=tags_mc,
        )
        self.assertIsNotNone(lv_c0)
        self.assertIsNotNone(wv_c0)
        assert lv_c0 is not None and wv_c0 is not None
        self.assertAlmostEqual(lv_c0, 3.0, places=9)
        self.assertAlmostEqual(wv_c0, 2.0, places=9)
        self.assertEqual(wl_c0, "square_10in_202mm:sensed_nom:enf")
        lv_c1, wv_c1, wl_c1 = crt._summarize_training_telemetry(
            [roll_sq2, roll_r85_2], [pw_sq, pw_r85], 1,
            mix_regimes=True, objective=obj_w4, cfg_tags=tags_mc,
        )
        self.assertIsNotNone(lv_c1)
        self.assertIsNotNone(wv_c1)
        assert lv_c1 is not None and wv_c1 is not None
        self.assertAlmostEqual(lv_c1, 0.5, places=9)
        self.assertAlmostEqual(wv_c1, -5.0, places=9)
        self.assertEqual(wl_c1, "round_8_5in_190mm:sensed_nom")
        _lv_w1, wv_w1, wl_w1 = crt._summarize_training_telemetry(
            [roll_sq2, roll_r85_2], [pw_sq, pw_r85], 0,
            mix_regimes=True, objective=obj_w1, cfg_tags=tags_mc,
        )
        self.assertIsNotNone(wv_w1)
        assert wv_w1 is not None
        self.assertAlmostEqual(wv_w1, 6.0, places=9)
        self.assertEqual(wl_w1, "square_10in_202mm:sensed_nom")
        lv_adv_only, _wv_adv, _wl_adv = crt._summarize_training_telemetry(
            [roll_r85_2], [pw_r85], 0, mix_regimes=False, objective=obj_w1, cfg_tags=["round_8_5in_190mm"],
        )
        self.assertIsNone(lv_adv_only)

        # 2. Batched mean_open_loop_turn_throttle matches scalar run_episode (normal & genuinely stalled episodes)
        w_const = _make_const_action_linear_weights(0.8, -0.6)
        pw_tt = crt.PackedWorlds(
            [("open_loop", True, False, 0.0, wi_adv), ("pico2", True, True, 0.0, wi_adv)],
            self.cfg_sq,
            self.xp,
        )
        b_tt = crt.run_batched_rollout(
            np.array([w_const], dtype=np.float64), pw_tt, max_steps=20, noise_seed=42,
            rigid_walls=True, arch="linear", hidden_dim=0,
        )
        s_tt = tmr.run_episode(
            w_const, wi_adv, self.cfg_sq, max_steps=20, noise_seed_offset=42,
            rigid_walls=True, arch="linear", hidden_dim=0, sensed_mode=True, pico2_loop=False,
        )
        self.assertAlmostEqual(float(b_tt["mean_open_loop_turn_throttle"][0, 0]), s_tt["mean_open_loop_turn_throttle"], places=9)
        self.assertAlmostEqual(float(b_tt["mean_open_loop_turn_throttle"][0, 1]), 0.0, places=9)

        # Batch stalled candidate alongside driving candidate so trailing inactive steps genuinely execute
        w_stall = _make_const_action_linear_weights(-0.8, 0.6)
        w_pair = np.array([w_stall, w_const], dtype=np.float64)
        b_stall_130 = crt.run_batched_rollout(
            w_pair, pw_tt, max_steps=130, noise_seed=42, rigid_walls=True, arch="linear", hidden_dim=0,
        )
        b_stall_160 = crt.run_batched_rollout(
            w_pair, pw_tt, max_steps=160, noise_seed=42, rigid_walls=True, arch="linear", hidden_dim=0,
        )
        b_stall_200 = crt.run_batched_rollout(
            w_pair, pw_tt, max_steps=200, noise_seed=42, rigid_walls=True, arch="linear", hidden_dim=0,
        )
        self.assertNotAlmostEqual(float(b_stall_130["reward"][0, 0]), float(b_stall_160["reward"][0, 0]), places=6)
        self.assertAlmostEqual(float(b_stall_160["reward"][0, 0]), float(b_stall_200["reward"][0, 0]), places=6)
        self.assertAlmostEqual(
            float(b_stall_200["mean_open_loop_turn_throttle"][0, 0]),
            abs(math.tanh(-0.8) * math.tanh(0.6)),
            places=6,
        )

        # 3-gen train_batched_stage warning check: warm-start emits negative-fitness + deduplicated
        # single collapse warning (with gen_fit & best_fit), while cold-start emits neither.
        buf_col = io.StringIO()
        with contextlib.redirect_stderr(buf_col):
            crt.train_batched_stage(
                self.catalog, ("world-ccw-line-sq-enf-align",), self.cfg_sq, self.xp,
                generations=3, population=2, master_seed=20261260, obstacle_preset="single_plush",
                max_steps=10, rigid_walls=True, train_seeds=(0,), ego_symmetric=True,
                antithetic=False, arch="linear", hidden_dim=0, sensed_mode=True,
                pico2_loop=False, g02_tolerance_in=0.0, pit_rail_height_mm=14.0,
                mix_regimes=False, init_weights=[0.0] * tmr.POLICY_WEIGHT_COUNT, init_std=0.001,
                elite_frac=0.5, elite_weighting="uniform", sigma_smooth=0.5, verbose=False,
            )
        col_err = buf_col.getvalue()
        self.assertIn("negative fitness", col_err)
        self.assertEqual(col_err.count("start-box collapse suspected"), 1, col_err)
        self.assertIn("gen_fit=", col_err)
        self.assertIn("best_fit=", col_err)

        buf_cold = io.StringIO()
        with contextlib.redirect_stderr(buf_cold):
            crt.train_batched_stage(
                self.catalog, ("world-ccw-line-sq-enf-align",), self.cfg_sq, self.xp,
                generations=2, population=2, master_seed=20261260, obstacle_preset="single_plush",
                max_steps=10, rigid_walls=True, train_seeds=(0,), ego_symmetric=True,
                antithetic=False, arch="linear", hidden_dim=0, sensed_mode=True,
                pico2_loop=False, g02_tolerance_in=0.0, pit_rail_height_mm=14.0,
                mix_regimes=False, init_weights=None, init_std=0.001,
                elite_frac=0.5, elite_weighting="uniform", sigma_smooth=0.5, verbose=False,
            )
        self.assertNotIn("negative fitness", buf_cold.getvalue())
        self.assertNotIn("start-box collapse suspected", buf_cold.getvalue())

        # Non-zero multi-config & multi-regime eval_summary["mean_enforced_line_violations"] check:
        # proves caller-order enforced-only masking across both primary & secondary configs (not diluted by advisory worlds).
        def _fake_lv_rollout(weights_batch: np.ndarray, pw: crt.PackedWorlds, **_kw: object) -> dict[str, np.ndarray]:
            c_n, w_n = int(weights_batch.shape[0]), pw.count
            lvs = np.zeros((c_n, w_n), dtype=np.float64)
            base_lv = 4.0 if pw.is_round else 2.0
            for wi_i in range(w_n):
                if pw.is_enforced_orig_np[wi_i]:
                    lvs[:, wi_i] = base_lv + (1.0 if pw.pico2_flag_orig_np[wi_i] else 0.0)
            return {
                "reward": np.full((c_n, w_n), 50.0, dtype=np.float64),
                "score": np.full((c_n, w_n), 100.0, dtype=np.float64),
                "laps": np.full((c_n, w_n), 2.0, dtype=np.float64),
                "progress_in": np.full((c_n, w_n), 120.0, dtype=np.float64),
                "completed": np.ones((c_n, w_n), dtype=np.float64),
                "finish_s": np.full((c_n, w_n), 90.0, dtype=np.float64),
                "wall_contacts": np.zeros((c_n, w_n), dtype=np.float64),
                "vehicle_contacts": np.zeros((c_n, w_n), dtype=np.float64),
                "line_violations": lvs,
                "mean_open_loop_turn_throttle": np.where(pw.pico2_flag_orig_np[None, :], 0.0, 0.25),
            }

        with mock.patch.object(crt, "run_batched_rollout", side_effect=_fake_lv_rollout):
            _w_lv, _c_lv, ev_lv = crt.train_batched_stage(
                self.catalog,
                ("world-ccw-line-sq-adv-align", "world-ccw-line-sq-enf-align"),
                self.cfg_sq,
                self.xp,
                generations=1, population=2, master_seed=20261260, obstacle_preset="single_plush",
                max_steps=10, rigid_walls=True, train_seeds=(0,),
                ego_symmetric=True, antithetic=False, arch="linear", hidden_dim=0,
                sensed_mode=True, pico2_loop=True, g02_tolerance_in=0.0, pit_rail_height_mm=14.0,
                mix_regimes=True, init_weights=None, init_std=0.2, elite_frac=0.5,
                elite_weighting="uniform", sigma_smooth=0.5, verbose=False,
                extra_robot_cfgs=(self.cfg_r85,),
                objective=tmr.TrainingObjectiveConfig(turn_throttle_penalty=0.05),
            )
        # Enforced-only mean across sq(nom=2, p2=3) and r85(nom=4, p2=5) is 3.5 (not 1.75 diluted over adv+enf)
        self.assertAlmostEqual(ev_lv["mean_enforced_line_violations"], 3.5, places=4)
        self.assertAlmostEqual(ev_lv["by_regime"]["square_10in_202mm:sensed_nom"]["mean_enforced_line_violations"], 2.0, places=4)
        self.assertAlmostEqual(ev_lv["by_regime"]["square_10in_202mm:sensed_pico2"]["mean_enforced_line_violations"], 3.0, places=4)
        self.assertAlmostEqual(ev_lv["by_regime"]["round_8_5in_190mm:sensed_nom"]["mean_enforced_line_violations"], 4.0, places=4)
        self.assertAlmostEqual(ev_lv["by_regime"]["round_8_5in_190mm:sensed_pico2"]["mean_enforced_line_violations"], 5.0, places=4)

        # 3. CLI determinism, metadata, L15/LV telemetry, warnings, fitness shifts, and bounds rejection
        with tempfile.TemporaryDirectory() as tmp_dir:
            tmp = pathlib.Path(tmp_dir)
            sq_path = tmp / "sq202.json"
            r85_path = tmp / "r85_190.json"
            sq_path.write_text(json.dumps(self.cfg_sq, indent=2), encoding="utf-8")
            r85_path.write_text(json.dumps(self.cfg_r85, indent=2), encoding="utf-8")

            base_cmd = [
                "--config", str(sq_path),
                "--also-configs", str(r85_path),
                "--world", "world-ccw-line-sq-adv-align",
                "--also-worlds", "world-ccw-line-sq-enf-align",
                "--obstacle-preset", "single_plush",
                "--train-seeds", "0",
                "--generations", "1",
                "--population", "4",
                "--max-steps", "30",
                "--ego-symmetric",
                "--mix-regimes",
                "--enforced-world-weight", "4.0",
                "--also-config-weight", "0.4",
                "--backend", "numpy",
                "--seed", "20261260",
                "--quiet",
            ]
            out_a = tmp / "v26_a.json"
            out_b = tmp / "v26_b.json"
            ra = _run_cli(base_cmd + ["--turn-throttle-penalty", "0.05", "--out", str(out_a)])
            rb = _run_cli(base_cmd + ["--turn-throttle-penalty", "0.05", "--out", str(out_b)])
            self.assertEqual(ra.returncode, 0, ra.stderr)
            self.assertEqual(rb.returncode, 0, rb.stderr)
            self.assertNotIn("WARNING:", ra.stderr)
            self.assertEqual(out_a.read_text(encoding="utf-8"), out_b.read_text(encoding="utf-8"))

            pol = json.loads(out_a.read_text(encoding="utf-8"))
            tmr.validate_policy_payload(pol)
            self.assertAlmostEqual(float(pol.get("enforced_world_weight", 0.0)), 4.0, places=4)
            self.assertAlmostEqual(float(pol.get("also_config_weight", 0.0)), 0.4, places=4)
            self.assertIn("mean_enforced_line_violations", pol["eval_summary"])
            by_reg = pol["eval_summary"]["by_regime"]
            self.assertIn("mean_open_loop_turn_throttle", by_reg["square_10in_202mm:sensed_nom"])
            self.assertIn("mean_open_loop_turn_throttle", by_reg["round_8_5in_190mm:sensed_nom"])
            self.assertIn("mean_enforced_line_violations", by_reg["square_10in_202mm:sensed_nom"])
            self.assertNotIn("mean_open_loop_turn_throttle", by_reg["square_10in_202mm:sensed_pico2"])
            self.assertNotIn("mean_open_loop_turn_throttle", by_reg["round_8_5in_190mm:sensed_pico2"])

            # Verify eval_summary mean_reward AND mean_open_loop_turn_throttle match exact EVAL_SEEDS rollout
            sq_ev_entries = [
                (
                    spec.label, spec.sensed_mode, spec.pico2_loop, spec.g02_tolerance_in,
                    tmr.WorldInstance(
                        self.catalog, wid, self.cfg_sq, gates_sq, seed=s,
                        master_seed=20261260 + w_i * 997, obstacle_preset="single_plush",
                        g02_tolerance_in=spec.g02_tolerance_in,
                    ),
                )
                for spec in tmr.build_weighted_regime_schedule(True, True, 0.0, True)
                for w_i, wid in enumerate(("world-ccw-line-sq-adv-align", "world-ccw-line-sq-enf-align"))
                for s in tmr.EVAL_SEEDS
            ]
            pw_sq_ev = crt.PackedWorlds(sq_ev_entries, self.cfg_sq, crt._ArrayOps("numpy", None, "cpu", dtype_name="float32"))
            ev_sq_check = crt.run_batched_rollout(
                np.array([pol["weights"]], dtype=np.float64), pw_sq_ev,
                max_steps=30, noise_seed=20261260 + 1000, rigid_walls=True,
                arch="linear", hidden_dim=0, turn_throttle_penalty=0.0,
            )
            nom_idx = pw_sq_ev.unique_regimes.index("sensed_nom")
            nom_mask = (pw_sq_ev.regime_idx_np == nom_idx)
            self.assertAlmostEqual(
                by_reg["square_10in_202mm:sensed_nom"]["mean_reward"],
                round(float(np.mean(ev_sq_check["reward"][0, nom_mask])), 4),
                places=4,
            )
            self.assertAlmostEqual(
                by_reg["square_10in_202mm:sensed_nom"]["mean_open_loop_turn_throttle"],
                round(float(np.mean(ev_sq_check["mean_open_loop_turn_throttle"][0, nom_mask])), 4),
                places=4,
            )
            enf_nom_mask = nom_mask & pw_sq_ev.is_enforced_orig_np
            self.assertAlmostEqual(
                by_reg["square_10in_202mm:sensed_nom"]["mean_enforced_line_violations"],
                round(float(np.mean(ev_sq_check["line_violations"][0, enf_nom_mask])), 4),
                places=4,
            )

            # Verify turn_throttle_penalty=0.0 omits mean_open_loop_turn_throttle everywhere
            out_t0 = tmp / "v26_t0.json"
            r_t0 = _run_cli(base_cmd + ["--turn-throttle-penalty", "0.0", "--out", str(out_t0)])
            self.assertEqual(r_t0.returncode, 0, r_t0.stderr)
            pol_t0 = json.loads(out_t0.read_text(encoding="utf-8"))
            for reg_v in pol_t0["eval_summary"]["by_regime"].values():
                self.assertNotIn("mean_open_loop_turn_throttle", reg_v)

            # Single-regime open-loop CLI emits top-level eval_summary.mean_open_loop_turn_throttle + verbose banner tokens
            out_sol = tmp / "v26_single_ol.json"
            r_sol = _run_cli([
                "--config", str(sq_path),
                "--world", "world-ccw-line-sq-adv-align",
                "--also-worlds", "world-ccw-line-sq-enf-align",
                "--obstacle-preset", "single_plush",
                "--train-seeds", "0",
                "--generations", "1",
                "--population", "4",
                "--max-steps", "20",
                "--ego-symmetric",
                "--turn-throttle-penalty", "0.05",
                "--enforced-world-weight", "3.0",
                "--backend", "numpy",
                "--seed", "20261260",
                "--out", str(out_sol),
            ])
            self.assertEqual(r_sol.returncode, 0, r_sol.stderr)
            self.assertIn("p2=0 nom=2", r_sol.stdout)
            self.assertIn("enforced_world_weight=3.0", r_sol.stdout)
            self.assertIn("lv_penalty=3.5", r_sol.stdout)
            self.assertIn("turn_throttle_penalty=0.05", r_sol.stdout)
            self.assertNotIn("also_config_weight=", r_sol.stdout)
            self.assertNotIn("worst_regime_weight=", r_sol.stdout)
            self.assertIn("enf_lv=", r_sol.stdout)
            pol_sol = json.loads(out_sol.read_text(encoding="utf-8"))
            self.assertNotIn("by_regime", pol_sol["eval_summary"])
            self.assertIn("mean_open_loop_turn_throttle", pol_sol["eval_summary"])
            self.assertIn("mean_enforced_line_violations", pol_sol["eval_summary"])

            # Fast end-to-end warm-start fitness shift for --also-config-weight and --enforced-world-weight
            bundled_lin = REPO_ROOT / "arena_sim" / "project" / "data" / "rl_single_plush_cem.json"
            shift_base = [
                "--config", str(sq_path),
                "--also-configs", str(r85_path),
                "--init-policy", str(bundled_lin),
                "--init-std", "0.01",
                "--world", "world-ccw-line-sq-adv-align",
                "--also-worlds", "world-ccw-line-sq-enf-align",
                "--obstacle-preset", "single_plush",
                "--train-seeds", "0",
                "--generations", "1",
                "--population", "2",
                "--max-steps", "40",
                "--ego-symmetric",
                "--mix-regimes",
                "--lv-margin-in", "2.0",
                "--lv-penalty", "20.0",
                "--backend", "numpy",
                "--seed", "20261261",
                "--quiet",
            ]
            out_s_base = tmp / "shift_base.json"
            out_s_acw = tmp / "shift_acw.json"
            out_s_eww = tmp / "shift_eww.json"
            r_sb = _run_cli(shift_base + ["--also-config-weight", "1.0", "--enforced-world-weight", "1.0", "--out", str(out_s_base)])
            r_sa = _run_cli(shift_base + ["--also-config-weight", "0.4", "--enforced-world-weight", "1.0", "--out", str(out_s_acw)])
            r_se = _run_cli(shift_base + ["--also-config-weight", "1.0", "--enforced-world-weight", "4.0", "--out", str(out_s_eww)])
            self.assertEqual(r_sb.returncode, 0, r_sb.stderr)
            self.assertEqual(r_sa.returncode, 0, r_sa.stderr)
            self.assertEqual(r_se.returncode, 0, r_se.stderr)
            f_base = json.loads(out_s_base.read_text(encoding="utf-8"))["training_curve"][0]["best_fitness"]
            f_acw = json.loads(out_s_acw.read_text(encoding="utf-8"))["training_curve"][0]["best_fitness"]
            f_eww = json.loads(out_s_eww.read_text(encoding="utf-8"))["training_curve"][0]["best_fitness"]
            self.assertNotAlmostEqual(f_base, f_acw, places=3, msg="--also-config-weight 0.4 must shift training fitness")
            self.assertNotAlmostEqual(f_base, f_eww, places=3, msg="--enforced-world-weight 4.0 must shift training fitness")

            # Inactive warnings & metadata omission: --also-config-weight without --also-configs,
            # and --enforced-world-weight on advisory-only & enforced-only worlds
            for tag, world_id in (("adv_only", "world-ccw-line-sq-adv-align"), ("enf_only", "world-ccw-line-sq-enf-align")):
                out_w = tmp / f"v26_{tag}.json"
                rw = _run_cli([
                    "--config", str(sq_path),
                    "--world", world_id,
                    "--obstacle-preset", "single_plush",
                    "--train-seeds", "0",
                    "--generations", "1",
                    "--population", "4",
                    "--max-steps", "20",
                    "--enforced-world-weight", "4.0",
                    "--also-config-weight", "0.5",
                    "--backend", "numpy",
                    "--seed", "20261260",
                    "--quiet",
                    "--out", str(out_w),
                ])
                self.assertEqual(rw.returncode, 0, rw.stderr)
                self.assertIn("--enforced-world-weight", rw.stderr)
                self.assertIn("--also-config-weight", rw.stderr)
                pol_w = json.loads(out_w.read_text(encoding="utf-8"))
                self.assertNotIn("enforced_world_weight", pol_w)
                self.assertNotIn("also_config_weight", pol_w)
                if tag == "adv_only":
                    self.assertNotIn("mean_enforced_line_violations", pol_w["eval_summary"])
                else:
                    self.assertIn("mean_enforced_line_violations", pol_w["eval_summary"])

            # Validation bounds & ordering (no WARNING before fatal ERROR)
            bad_out = tmp / "bad_v26.json"
            for flag, vals in (
                ("--also-config-weight", ("0.05", "2.5", "nan", "inf")),
                ("--enforced-world-weight", ("0.5", "12.0", "nan", "inf")),
            ):
                for bad_v in vals:
                    r_bad = _run_cli([
                        "--config", str(sq_path),
                        "--world", "world-ccw-line-sq-adv-align",
                        flag, bad_v,
                        "--backend", "numpy",
                        "--out", str(bad_out),
                    ])
                    self.assertNotEqual(r_bad.returncode, 0, f"Expected rejection for {flag} {bad_v}")
                    self.assertIn(flag, r_bad.stderr)
            r_ord = _run_cli([
                "--config", str(sq_path),
                "--world", "world-ccw-line-sq-adv-align",
                "--also-config-weight", "0.5",
                "--enforced-world-weight", "4.0",
                "--init-std", "9.9",
                "--backend", "numpy",
                "--out", str(bad_out),
            ])
            self.assertNotEqual(r_ord.returncode, 0)
            self.assertNotIn("WARNING:", r_ord.stderr)
            self.assertFalse(bad_out.exists())

    def test_v26_python_api_weight_validation(self) -> None:
        gates_sq = tmr.evaluate_robot_gates(self.cfg_sq)
        wi_adv = tmr.WorldInstance(
            self.catalog, "world-ccw-line-sq-adv-align", self.cfg_sq, gates_sq,
            seed=0, master_seed=20261260, obstacle_preset="single_plush",
        )
        entries = [("sensed_nom", True, False, 0.0, wi_adv)]

        for bad_rw in (0.0, -1.0, float("nan"), float("inf"), float("-inf"), True):
            with self.assertRaises(tmr.ValidationError, msg=f"PackedWorlds accepted regime_weight={bad_rw!r}"):
                crt.PackedWorlds(entries, self.cfg_sq, self.xp, regime_weights={"sensed_nom": bad_rw})  # type: ignore[dict-item]

        pw = crt.PackedWorlds(entries, self.cfg_sq, self.xp)
        roll = {
            "reward": np.array([[10.0]], dtype=np.float64),
            "completed": np.array([[0.0]], dtype=np.float64),
            "finish_s": np.array([[130.0]], dtype=np.float64),
        }
        w_zero = np.zeros((1, tmr.POLICY_WEIGHT_COUNT), dtype=np.float64)

        # Length mismatches, empty pws, and invalid config_weights must raise ValidationError
        with self.assertRaises(tmr.ValidationError):
            crt._aggregate_multi_config_fitness(
                [], w_zero, [], nuisance_idxs=[], arch="linear", mix_regimes=True,
            )
        with self.assertRaises(tmr.ValidationError):
            crt._aggregate_multi_config_fitness(
                [roll, roll], w_zero, [pw], nuisance_idxs=[], arch="linear", mix_regimes=True,
            )
        with self.assertRaises(tmr.ValidationError):
            crt._aggregate_multi_config_fitness(
                [roll], w_zero, [pw], nuisance_idxs=[], arch="linear", mix_regimes=True,
                config_weights=(1.0, 0.5),
            )
        with self.assertRaises(tmr.ValidationError):
            crt._aggregate_multi_config_fitness(
                [roll, roll], w_zero, [pw, pw], nuisance_idxs=[], arch="linear", mix_regimes=True,
                config_weights=(1.0,),
            )
        for bad_cw in (0.0, -0.5, float("nan"), float("inf"), True):
            with self.assertRaises(tmr.ValidationError, msg=f"_aggregate_multi_config_fitness(1) accepted {bad_cw!r}"):
                crt._aggregate_multi_config_fitness(
                    [roll], w_zero, [pw], nuisance_idxs=[], arch="linear", mix_regimes=True,
                    config_weights=(bad_cw,),  # type: ignore[arg-type]
                )
            with self.assertRaises(tmr.ValidationError, msg=f"_aggregate_multi_config_fitness(2) accepted {bad_cw!r}"):
                crt._aggregate_multi_config_fitness(
                    [roll, roll], w_zero, [pw, pw], nuisance_idxs=[], arch="linear", mix_regimes=True,
                    config_weights=(1.0, bad_cw),  # type: ignore[arg-type]
                )

        for bad_acw in (0.05, 2.5, float("nan"), float("inf"), float("-inf"), True):
            with self.assertRaises(tmr.ValidationError, msg=f"train_batched_stage accepted also_config_weight={bad_acw!r}"):
                crt.train_batched_stage(
                    self.catalog, ("world-ccw-line-sq-adv-align",), self.cfg_sq, self.xp,
                    generations=1, population=2, master_seed=1, obstacle_preset="single_plush",
                    max_steps=10, rigid_walls=True, train_seeds=(0,), ego_symmetric=True,
                    antithetic=False, arch="linear", hidden_dim=0, sensed_mode=True,
                    pico2_loop=False, g02_tolerance_in=0.0, pit_rail_height_mm=14.0,
                    mix_regimes=False, init_weights=None, init_std=0.2, elite_frac=0.5,
                    elite_weighting="uniform", sigma_smooth=0.5,
                    also_config_weight=bad_acw,  # type: ignore[arg-type]
                    verbose=False,
                )

        # Finite non-bool NumPy scalars (np.float32, np.int64) must be accepted cleanly
        pw_np32 = crt.PackedWorlds(entries, self.cfg_sq, self.xp, regime_weights={"sensed_nom": np.float32(1.5)})  # type: ignore[dict-item]
        self.assertAlmostEqual(float(pw_np32.regime_weights_np[0]), 1.5, places=6)
        fit_np32 = crt._aggregate_multi_config_fitness(
            [roll], w_zero, [pw_np32], nuisance_idxs=[], arch="linear", mix_regimes=True,
            objective=tmr.TrainingObjectiveConfig(enforced_world_weight=np.float32(2.0)),  # type: ignore[arg-type]
            config_weights=(np.float32(1.0),),  # type: ignore[arg-type]
        )
        self.assertEqual(fit_np32.shape, (1,))
        with self.assertRaises(tmr.ValidationError):
            crt.PackedWorlds(entries, self.cfg_sq, self.xp, regime_weights={"sensed_nom": np.bool_(True)})  # type: ignore[dict-item]


if __name__ == "__main__":
    unittest.main()
