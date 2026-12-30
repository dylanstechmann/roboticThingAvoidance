#!/usr/bin/env python3
"""Offline parity & determinism unit tests for arena_sim/tools/colab_rl_trainer.py.

Verifies that the vectorized NumPy/PyTorch batched rollout primitives match
train_modular_rl.py's physics, Pico 2 DriveShaper/PI loop, linear & MLP policy
evaluation, 2D SAT/circle OBB collisions, and OBB raycasts, and that the CLI
emits schema-valid deterministic rl-policy/1 & rl-policy/2 JSONs.
"""
from __future__ import annotations

import json
import math
import pathlib
import subprocess
import sys
import tempfile
import unittest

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
        # Wave v24: _torch_pico2_substeps_fn must delegate to a 1-substep helper
        # (_torch_pico2_one_substep_fn) compiled via get_compiled("pico2_one_substep", ...)
        # so PyTorch 2.14 Inductor does not stall compiling a 10x6 unrolled graph.
        import inspect

        self.assertTrue(
            hasattr(crt, "_torch_pico2_one_substep_fn"),
            "colab_rl_trainer must expose _torch_pico2_one_substep_fn for 1-substep Triton compilation",
        )
        sig = inspect.signature(crt._torch_pico2_substeps_fn)
        self.assertIn("step_fn", sig.parameters, "_torch_pico2_substeps_fn must accept optional step_fn")
        src = pathlib.Path(crt.__file__).read_text(encoding="utf-8")
        self.assertIn('xp.get_compiled("pico2_one_substep", _torch_pico2_one_substep_fn)', src)
        self.assertNotIn('xp.get_compiled("pico2_substeps", _torch_pico2_substeps_fn)', src)

    def test_v25_open_loop_g02_and_turn_throttle_parity(self) -> None:
        # Wave v25: verify run_batched_rollout forwards turn_throttle_penalty identically to scalar
        # train_modular_rl.run_episode (penalizing open-loop pico2_loop=False only, 0.0 delta on
        # pico2_loop=True), plus CLI --include-open-loop-g02 & --turn-throttle-penalty determinism/bounds.
        wi = tmr.WorldInstance(
            self.catalog, "world-ccw-line-sq-adv-align", self.cfg_r85, tmr.evaluate_robot_gates(self.cfg_r85),
            seed=0, master_seed=20261250, obstacle_preset="single_plush", g02_tolerance_in=1.0,
        )
        xp = crt._ArrayOps("numpy", None, "cpu", dtype_name="float64")
        pw = crt.PackedWorlds(
            [
                ("sensed_g02", False, False, 1.0, wi),
                ("sensed_pico2_g02", False, True, 1.0, wi),
            ],
            self.cfg_r85,
            xp,
        )
        bundled_mlp = json.loads(
            (REPO_ROOT / "arena_sim" / "project" / "data" / "rl_mlp_sensed_pico2_cem.json").read_text(encoding="utf-8")
        )
        w_arr = np.array([bundled_mlp["weights"]], dtype=np.float64)

        b_zero = crt.run_batched_rollout(
            w_arr, pw, max_steps=160, noise_seed=42, rigid_walls=True,
            arch="mlp", hidden_dim=6, turn_throttle_penalty=0.0,
        )
        b_pen_01 = crt.run_batched_rollout(
            w_arr, pw, max_steps=160, noise_seed=42, rigid_walls=True,
            arch="mlp", hidden_dim=6, turn_throttle_penalty=0.1,
        )
        b_pen = crt.run_batched_rollout(
            w_arr, pw, max_steps=160, noise_seed=42, rigid_walls=True,
            arch="mlp", hidden_dim=6, turn_throttle_penalty=0.5,
        )
        # World 0 is pico2_loop=False -> exact linear scaling and matches scalar delta within PRNG noise
        s_zero = tmr.run_episode(
            w_arr[0].tolist(), wi, self.cfg_r85, max_steps=160, noise_seed_offset=42,
            rigid_walls=True, arch="mlp", hidden_dim=6, sensed_mode=False, pico2_loop=False,
            turn_throttle_penalty=0.0,
        )
        s_pen = tmr.run_episode(
            w_arr[0].tolist(), wi, self.cfg_r85, max_steps=160, noise_seed_offset=42,
            rigid_walls=True, arch="mlp", hidden_dim=6, sensed_mode=False, pico2_loop=False,
            turn_throttle_penalty=0.5,
        )
        b_delta_01 = float(b_zero["reward"][0, 0] - b_pen_01["reward"][0, 0])
        b_delta_ol = float(b_zero["reward"][0, 0] - b_pen["reward"][0, 0])
        s_delta_ol = float(s_zero["reward"] - s_pen["reward"])
        self.assertGreater(b_delta_ol, 0.5, "run_batched_rollout must forward turn_throttle_penalty on open-loop worlds")
        self.assertAlmostEqual(b_delta_ol, 5.0 * b_delta_01, places=9, msg="turn_throttle_penalty must scale linearly in batched rollout")
        self.assertLess(abs(b_delta_ol - s_delta_ol), 0.05, msg="Batched vs scalar open-loop turn_throttle_penalty delta mismatch")

        # World 1 is pico2_loop=True -> strictly zero delta
        self.assertAlmostEqual(
            float(b_zero["reward"][0, 1] - b_pen["reward"][0, 1]),
            0.0,
            places=9,
            msg="turn_throttle_penalty must produce 0.0 delta when pico2_loop=True",
        )

        # CLI determinism, by_regime coverage, metadata emission, and bounds rejection
        with tempfile.TemporaryDirectory() as tmp_dir:
            tmp = pathlib.Path(tmp_dir)
            cfg_path = tmp / "r85.json"
            cfg_path.write_text(json.dumps(self.cfg_r85, indent=2), encoding="utf-8")
            out_a = tmp / "v25_a.json"
            out_b = tmp / "v25_b.json"
            cmd = [
                "--config", str(cfg_path),
                "--world", "world-ccw-line-sq-adv-align",
                "--obstacle-preset", "single_plush",
                "--train-seeds", "0",
                "--generations", "1",
                "--population", "4",
                "--max-steps", "80",
                "--ego-symmetric",
                "--mix-regimes",
                "--g02-tolerance-in", "1.0",
                "--include-open-loop-g02",
                "--turn-throttle-penalty", "0.05",
                "--backend", "numpy",
                "--seed", "20261250",
                "--quiet",
            ]
            ra = _run_cli(cmd + ["--out", str(out_a)])
            rb = _run_cli(cmd + ["--out", str(out_b)])
            self.assertEqual(ra.returncode, 0, ra.stderr)
            self.assertEqual(rb.returncode, 0, rb.stderr)
            self.assertEqual(out_a.read_text(encoding="utf-8"), out_b.read_text(encoding="utf-8"))
            pol = json.loads(out_a.read_text(encoding="utf-8"))
            tmr.validate_policy_payload(pol)
            self.assertTrue(pol.get("include_open_loop_g02"))
            self.assertAlmostEqual(float(pol.get("turn_throttle_penalty", 0.0)), 0.05, places=4)
            self.assertIn("sensed_g02", pol.get("eval_summary", {}).get("by_regime", {}))

            bad_out = tmp / "bad_ttp.json"
            for bad_v in ("-0.1", "2.5", "nan", "inf"):
                r_bad = _run_cli(cmd + ["--turn-throttle-penalty", bad_v, "--out", str(bad_out)])
                self.assertNotEqual(r_bad.returncode, 0, f"Expected rejection for --turn-throttle-penalty {bad_v}")
                self.assertIn("--turn-throttle-penalty", r_bad.stderr, f"Expected validation error for {bad_v}, got: {r_bad.stderr}")
            self.assertFalse(bad_out.exists())

            # --include-open-loop-g02 with --g02-tolerance-in 0.0 must not emit misleading include_open_loop_g02=True
            out_zero = tmp / "v25_g02_zero.json"
            r_zero = _run_cli(cmd + ["--g02-tolerance-in", "0.0", "--out", str(out_zero)])
            self.assertEqual(r_zero.returncode, 0, r_zero.stderr)
            pol_zero = json.loads(out_zero.read_text(encoding="utf-8"))
            self.assertNotIn("include_open_loop_g02", pol_zero)
            self.assertNotIn("sensed_g02", pol_zero.get("eval_summary", {}).get("by_regime", {}))


if __name__ == "__main__":
    unittest.main()
