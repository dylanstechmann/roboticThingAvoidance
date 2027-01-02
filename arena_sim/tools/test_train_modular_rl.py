"""Unit tests for arena_sim/tools/train_modular_rl.py (TDD: RED -> GREEN)."""
from __future__ import annotations

import argparse
import contextlib
import dataclasses
import fractions
import hashlib
import io
import json
import math
import pathlib
import subprocess
import sys
import tempfile
import unittest
from unittest import mock

import mujoco
import numpy as np

TOOLS_DIR = pathlib.Path(__file__).resolve().parent
ARENA_SIM_ROOT = TOOLS_DIR.parent
TRAINER_PATH = TOOLS_DIR / "train_modular_rl.py"
CATALOG_PATH = ARENA_SIM_ROOT / "project" / "data" / "arena-catalog.json"

FORBIDDEN_PATH_TOKENS = (
    "/" + "workspace/",
    "/" + "home/" + "vscode/",
    "/" + "Users/",
)


def _make_full_robot_config(
    catalog_sha256: str,
    *,
    chassis_id: str = "round_10in",
    motor_id: str = "high_speed_50to1",
    wheel_id: str = "90mm_wide",
    mechanism_id: str = "fork_and_54mm_gate",
    sensor_suite_id: str = "tof_5ray_plus_cam",
    track_mm: float = 205.0,
) -> dict:
    chassis_presets = {
        "square_10in": {
            "chassis_shape": "square",
            "chassis_width_in": 10.0,
            "chassis_length_in": 10.0,
            "deck_height_mm": 28.6,
            "chassis_mass_kg": 0.32,
        },
        "round_10in": {
            "chassis_shape": "round",
            "chassis_width_in": 10.0,
            "chassis_length_in": 10.0,
            "deck_height_mm": 28.6,
            "chassis_mass_kg": 0.29,
        },
        "round_8_5in": {
            "chassis_shape": "round",
            "chassis_width_in": 8.5,
            "chassis_length_in": 8.5,
            "deck_height_mm": 28.6,
            "chassis_mass_kg": 0.25,
        },
        "square_8_5in": {
            "chassis_shape": "square",
            "chassis_width_in": 8.5,
            "chassis_length_in": 8.5,
            "deck_height_mm": 28.6,
            "chassis_mass_kg": 0.27,
        },
    }
    motor_presets = {
        "pololu_4754_70to1": {
            "motor_voltage_v": 12.0,
            "motor_no_load_rpm": 150.0,
            "motor_stall_kg_cm": 27.0,
            "motor_stall_a": 5.5,
            "motor_no_load_a": 0.2,
            "motor_mass_g": 205.0,
            "motor_gear_ratio": 70.0,
            "motor_d_mm": 37.0,
            "motor_l_mm": 70.0,
            "motor_shaft_d_mm": 6.0,
            "motor_shaft_l_mm": 16.0,
            "motor_output_cpr": 4480,
        },
        "high_speed_50to1": {
            "motor_voltage_v": 12.0,
            "motor_no_load_rpm": 200.0,
            "motor_stall_kg_cm": 19.0,
            "motor_stall_a": 5.5,
            "motor_no_load_a": 0.2,
            "motor_mass_g": 200.0,
            "motor_gear_ratio": 50.0,
            "motor_d_mm": 37.0,
            "motor_l_mm": 68.0,
            "motor_shaft_d_mm": 6.0,
            "motor_shaft_l_mm": 16.0,
            "motor_output_cpr": 3200,
        },
        "high_torque_100to1": {
            "motor_voltage_v": 12.0,
            "motor_no_load_rpm": 100.0,
            "motor_stall_kg_cm": 38.0,
            "motor_stall_a": 5.5,
            "motor_no_load_a": 0.2,
            "motor_mass_g": 215.0,
            "motor_gear_ratio": 100.0,
            "motor_d_mm": 37.0,
            "motor_l_mm": 73.0,
            "motor_shaft_d_mm": 6.0,
            "motor_shaft_l_mm": 16.0,
            "motor_output_cpr": 6400,
        },
    }
    wheel_presets = {
        "80mm_rubber": {
            "wheel_diameter_mm": 80.0,
            "wheel_width_mm": 13.5,
            "wheel_mass_g": 36.0,
            "hub_offset_mm": 21.1,
            "surface_mu": 0.35,
        },
        "60mm_high_grip": {
            "wheel_diameter_mm": 60.0,
            "wheel_width_mm": 14.0,
            "wheel_mass_g": 28.0,
            "hub_offset_mm": 21.1,
            "surface_mu": 0.55,
        },
        "90mm_wide": {
            "wheel_diameter_mm": 90.0,
            "wheel_width_mm": 22.0,
            "wheel_mass_g": 52.0,
            "hub_offset_mm": 23.5,
            "surface_mu": 0.42,
        },
    }
    mech_presets = {
        "fork_and_54mm_gate": {
            "mechanism_mass_kg": 0.26,
            "mechanism_length_extra_in": 0.0,
            "mechanism_height_in": 8.2,
            "has_pickup": True,
            "gate_travel_mm": 54.0,
            "lift_max_force_n": 18.0,
            "intake_width_mm": 126.0,
            "mechanism_com_x_m": 0.032,
            "mechanism_com_y_m": 0.075,
        },
        "compliant_roller_scoop": {
            "mechanism_mass_kg": 0.32,
            "mechanism_length_extra_in": 0.0,
            "mechanism_height_in": 6.5,
            "has_pickup": True,
            "gate_travel_mm": 0.0,
            "lift_max_force_n": 20.0,
            "intake_width_mm": 152.0,
            "mechanism_com_x_m": 0.038,
            "mechanism_com_y_m": 0.060,
        },
        "none_race_only": {
            "mechanism_mass_kg": 0.0,
            "mechanism_length_extra_in": 0.0,
            "mechanism_height_in": 3.5,
            "has_pickup": False,
            "gate_travel_mm": 0.0,
            "lift_max_force_n": 0.0,
            "intake_width_mm": 0.0,
            "mechanism_com_x_m": 0.0,
            "mechanism_com_y_m": 0.0,
        },
    }
    sensor_presets = {
        "tof_5ray_plus_cam": {
            "sensor_mass_kg": 0.09,
            "tof_ray_count": 5,
            "has_camera": True,
            "has_reflectance": True,
            "sensor_height_in": 4.5,
        },
        "tof_9ray_wide_plus_cam": {
            "sensor_mass_kg": 0.13,
            "tof_ray_count": 9,
            "has_camera": True,
            "has_reflectance": True,
            "sensor_height_in": 4.8,
        },
    }

    cfg = {
        "schema": "robot-config/1",
        "catalog_sha256": catalog_sha256,
        "chassis_id": chassis_id,
        "motor_id": motor_id,
        "wheel_id": wheel_id,
        "mechanism_id": mechanism_id,
        "sensor_suite_id": sensor_suite_id,
        "electronics_mass_kg": 0.2,
        "source_voltage_v": 12.0,
        "source_resistance_ohm": 0.25,
        "driver_current_limit_a": 5.5,
        "track_mm": track_mm,
        "driven_weight_fraction": 0.8,
        "rolling_resistance_coeff": 0.03,
        "uturn_radius_in": 7.5,
    }
    cfg.update(chassis_presets[chassis_id])
    cfg.update(motor_presets[motor_id])
    cfg.update(wheel_presets[wheel_id])
    cfg.update(mech_presets[mechanism_id])
    cfg.update(sensor_presets[sensor_suite_id])
    return cfg


def _canonical_sha256(cfg: dict) -> str:
    canonical = json.dumps(cfg, separators=(",", ":"), sort_keys=True, ensure_ascii=True)
    return hashlib.sha256(canonical.encode("utf-8")).hexdigest()


def _run_cli(args: list[str]) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [sys.executable, "-B", str(TRAINER_PATH), *args],
        capture_output=True,
        text=True,
        check=False,
    )


class TrainModularRlTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.catalog_sha256 = hashlib.sha256(CATALOG_PATH.read_bytes()).hexdigest()

    def test_custom_config_training_determinism_disjoint_seeds_and_purity(self) -> None:
        cfg = _make_full_robot_config(
            self.catalog_sha256,
            chassis_id="round_10in",
            motor_id="high_speed_50to1",
            wheel_id="90mm_wide",
            track_mm=205.0,
        )
        expected_sha = _canonical_sha256(cfg)

        with tempfile.TemporaryDirectory() as tmp_dir:
            tmp = pathlib.Path(tmp_dir)
            cfg_path = tmp / "robot-config.json"
            cfg_path.write_text(json.dumps(cfg, indent=2), encoding="utf-8")

            out1 = tmp / "policy1.json"
            out2 = tmp / "policy2.json"
            xml1 = tmp / "robot1.xml"
            xml2 = tmp / "robot2.xml"

            common_args = [
                "--config",
                str(cfg_path),
                "--world",
                "world-ccw-line-rd-adv-align",
                "--generations",
                "4",
                "--seed",
                "20261204",
            ]
            res1 = _run_cli([*common_args, "--out", str(out1), "--emit-mjcf", str(xml1)])
            self.assertEqual(res1.returncode, 0, f"Run 1 failed: {res1.stderr}")
            res2 = _run_cli([*common_args, "--out", str(out2), "--emit-mjcf", str(xml2)])
            self.assertEqual(res2.returncode, 0, f"Run 2 failed: {res2.stderr}")

            # Byte-identical reproducibility
            bytes1 = out1.read_bytes()
            bytes2 = out2.read_bytes()
            self.assertEqual(bytes1, bytes2, "Policy JSON must be byte-identical across repeat runs")
            self.assertEqual(xml1.read_bytes(), xml2.read_bytes(), "Emitted MJCF must be byte-identical across repeat runs")

            raw_text = bytes1.decode("utf-8")
            xml_text = xml1.read_text(encoding="utf-8")
            for token in FORBIDDEN_PATH_TOKENS:
                self.assertNotIn(token, raw_text, f"Forbidden host path token {token!r} in policy JSON")
                self.assertNotIn(token, xml_text, f"Forbidden host path token {token!r} in MJCF XML")

            policy = json.loads(raw_text)
            self.assertEqual(policy.get("schema"), "rl-policy/1")
            self.assertEqual(policy.get("robot_config_sha256"), expected_sha)
            self.assertEqual(policy.get("world_id"), "world-ccw-line-rd-adv-align")
            self.assertEqual(policy.get("training_world_id"), "world-ccw-line-rd-adv-align")

            weights = policy.get("weights")
            self.assertIsInstance(weights, list)
            self.assertEqual(len(weights), 38)
            for idx, w in enumerate(weights):
                self.assertFalse(isinstance(w, bool), f"Weight[{idx}] must not be bool")
                self.assertIsInstance(w, (int, float), f"Weight[{idx}] must be numeric")
                self.assertTrue(math.isfinite(float(w)), f"Weight[{idx}] must be finite")

            # Strictly disjoint train/eval seeds
            train_seeds = policy.get("train_seeds")
            eval_seeds = policy.get("eval_seeds")
            self.assertIsInstance(train_seeds, list)
            self.assertIsInstance(eval_seeds, list)
            self.assertGreater(len(train_seeds), 0)
            self.assertGreater(len(eval_seeds), 0)
            self.assertTrue(set(train_seeds).isdisjoint(set(eval_seeds)), "train_seeds and eval_seeds must be strictly disjoint")

            # Explicit domain randomization coverage
            dr = policy.get("domain_randomization", {})
            self.assertIsInstance(dr, dict)
            self.assertAlmostEqual(float(dr.get("traction_mu_pct", 0.0)), 20.0, places=3)
            self.assertAlmostEqual(float(dr.get("motor_torque_pct", 0.0)), 15.0, places=3)
            self.assertAlmostEqual(float(dr.get("mass_pct", 0.0)), 10.0, places=3)
            self.assertGreater(float(dr.get("obstacle_yaw_jitter_rad", 0.0)), 0.0)
            self.assertGreater(float(dr.get("tof_noise_in", 0.0)), 0.0)
            self.assertGreater(float(dr.get("gyro_noise_rad_s", 0.0)), 0.0)

            # Eval summary finite & honest provenance disclaimer
            eval_summary = policy.get("eval_summary", {})
            self.assertIsInstance(eval_summary, dict)
            self.assertEqual(int(eval_summary.get("episode_count", 0)), len(eval_seeds))
            self.assertTrue(math.isfinite(float(eval_summary.get("mean_reward", math.nan))))
            self.assertTrue(math.isfinite(float(eval_summary.get("mean_score", math.nan))))
            self.assertGreater(float(eval_summary.get("mean_progress_in", 0.0)), 10.0)

            prov_str = json.dumps(policy.get("provenance", "")).lower()
            self.assertIn("simulation", prov_str)
            self.assertIn("not", prov_str)
            self.assertIn("calibrat", prov_str)

            # Policy produces forward start drive (non-reversing) at ENTER initial observation
            obs_enter_start = [
                19.479 / 96.0, 39.0 / 48.0, 0.0, 1.0, 0.0, 0.0,
                0.4, 0.002, 0.001, 25.0 / 200.0, 2.0 / 9.0, 0.0, 2.0 / 3.0,
                0.0, 0.65 / 180.0, 0.5, 1.0, 0.0,
            ]
            z_v = float(weights[18]) + sum(float(weights[i]) * obs_enter_start[i] for i in range(18))
            self.assertGreater(math.tanh(z_v), 0.1, f"Policy should command forward start motion (got v_cmd={math.tanh(z_v):.3f})")

            # Minimal preset-only robot-config/1 also works and matches canonical SHA-256
            minimal_cfg = {
                "schema": "robot-config/1",
                "chassis_id": "round_10in",
                "motor_id": "high_speed_50to1",
                "wheel_id": "90mm_wide",
                "mechanism_id": "fork_and_54mm_gate",
                "sensor_suite_id": "tof_5ray_plus_cam",
                "track_mm": 205.0,
            }
            min_cfg_path = tmp / "minimal-robot-config.json"
            min_out_path = tmp / "minimal-policy.json"
            min_cfg_path.write_text(json.dumps(minimal_cfg), encoding="utf-8")
            res_min = _run_cli([
                "--config", str(min_cfg_path),
                "--out", str(min_out_path),
                "--world", "world-ccw-line-rd-adv-align",
                "--generations", "4",
                "--seed", "20261204",
            ])
            self.assertEqual(res_min.returncode, 0, f"Minimal config failed: {res_min.stderr}")
            self.assertEqual(min_out_path.read_bytes(), bytes1, "Minimal config matching full preset expansion must produce identical output")

    def test_emit_mjcf_compiles_matches_parameters_and_steps_cleanly(self) -> None:
        configs = [
            _make_full_robot_config(
                self.catalog_sha256,
                chassis_id="round_10in",
                motor_id="high_speed_50to1",
                wheel_id="90mm_wide",
                mechanism_id="fork_and_54mm_gate",
                track_mm=210.0,
            ),
            _make_full_robot_config(
                self.catalog_sha256,
                chassis_id="square_10in",
                motor_id="high_torque_100to1",
                wheel_id="60mm_high_grip",
                mechanism_id="none_race_only",
                track_mm=195.0,
            ),
            {
                **_make_full_robot_config(
                    self.catalog_sha256,
                    chassis_id="square_10in",
                    motor_id="pololu_4754_70to1",
                    wheel_id="60mm_high_grip",
                    mechanism_id="fork_and_54mm_gate",
                    track_mm=60.0,
                ),
                "chassis_id": "custom",
                "chassis_shape": "square",
                "chassis_width_in": 3.0,
                "chassis_length_in": 3.0,
                "wheel_diameter_mm": 20.0,
            },
        ]

        with tempfile.TemporaryDirectory() as tmp_dir:
            tmp = pathlib.Path(tmp_dir)
            for idx, cfg in enumerate(configs):
                cfg_path = tmp / f"cfg_{idx}.json"
                out_path = tmp / f"policy_{idx}.json"
                xml_path = tmp / f"robot_{idx}.xml"
                cfg_path.write_text(json.dumps(cfg), encoding="utf-8")

                res = _run_cli([
                    "--config", str(cfg_path),
                    "--out", str(out_path),
                    "--emit-mjcf", str(xml_path),
                    "--generations", "2",
                    "--seed", str(42 + idx),
                ])
                self.assertEqual(res.returncode, 0, f"MJCF run {idx} failed: {res.stderr}")

                xml_text = xml_path.read_text(encoding="utf-8")
                self.assertTrue(xml_text.isascii())
                for token in FORBIDDEN_PATH_TOKENS:
                    self.assertNotIn(token, xml_text)

                model = mujoco.MjModel.from_xml_string(xml_text)
                model_file = mujoco.MjModel.from_xml_path(str(xml_path))
                self.assertEqual(model.nbody, model_file.nbody)
                self.assertEqual(model.ngeom, model_file.ngeom)

                data = mujoco.MjData(model)
                mujoco.mj_forward(model, data)
                self.assertEqual(int(data.ncon), 0, f"Config {idx} must have ncon == 0 at qpos0")

                # Parameterization checks
                expected_r_m = 0.5 * cfg["wheel_diameter_mm"] * 0.001
                expected_half_track_m = 0.5 * cfg["track_mm"] * 0.001
                lw_bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "left_drive_wheel")
                rw_bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "right_drive_wheel")
                self.assertGreater(lw_bid, 0)
                self.assertGreater(rw_bid, 0)
                self.assertAlmostEqual(float(model.body_pos[lw_bid][1]), expected_half_track_m, places=5)
                self.assertAlmostEqual(float(model.body_pos[rw_bid][1]), -expected_half_track_m, places=5)

                lw_gid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "left_wheel_col")
                self.assertGreaterEqual(lw_gid, 0)
                self.assertAlmostEqual(float(model.geom_size[lw_gid][0]), expected_r_m, places=5)
                self.assertAlmostEqual(float(model.geom_friction[lw_gid][0]), float(cfg["surface_mu"]), places=4)

                deck_gid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "chassis_deck_col")
                self.assertGreaterEqual(deck_gid, 0)
                expected_geom_type = (
                    int(mujoco.mjtGeom.mjGEOM_CYLINDER)
                    if cfg["chassis_shape"] == "round"
                    else int(mujoco.mjtGeom.mjGEOM_BOX)
                )
                self.assertEqual(int(model.geom_type[deck_gid]), expected_geom_type)

                gate_bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "front_retention_gate")
                if cfg["has_pickup"]:
                    self.assertGreater(gate_bid, 0, "Pickup config should emit front_retention_gate body")
                else:
                    self.assertEqual(gate_bid, -1, "none_race_only config should omit pickup gate body")

                # Sum of robot body masses matches RobotConfig total mass
                expected_mass = (
                    cfg["chassis_mass_kg"]
                    + cfg["electronics_mass_kg"]
                    + 2.0 * cfg["motor_mass_g"] * 0.001
                    + 2.0 * cfg["wheel_mass_g"] * 0.001
                    + cfg["mechanism_mass_kg"]
                    + cfg["sensor_mass_kg"]
                )
                root_bid = 1
                robot_mass = sum(
                    float(model.body_mass[b])
                    for b in range(2, int(model.nbody))
                    if int(model.body_rootid[b]) == root_bid or b >= 2
                )
                self.assertAlmostEqual(robot_mass, expected_mass, places=3)

                # Finite stepping under wheel torque
                x0 = float(data.body("robot_chassis").xpos[0])
                for _ in range(250):
                    data.actuator("left_wheel_motor").ctrl = 0.6
                    data.actuator("right_wheel_motor").ctrl = 0.6
                    mujoco.mj_step(model, data)
                    self.assertTrue(np.all(np.isfinite(data.qpos)))
                    self.assertTrue(np.all(np.isfinite(data.qvel)))
                x1 = float(data.body("robot_chassis").xpos[0])
                self.assertGreater(x1 - x0, 0.02, f"Config {idx} robot should roll forward cleanly")

    def test_rejects_corrupt_or_invalid_robot_configs_without_writing_outputs(self) -> None:
        base_cfg = _make_full_robot_config(self.catalog_sha256)

        bad_payloads: list[tuple[str, str, str]] = []
        # 1. Missing schema
        no_schema = dict(base_cfg)
        no_schema.pop("schema")
        bad_payloads.append(("missing_schema", json.dumps(no_schema), "schema"))

        # 2. Wrong schema
        bad_schema = dict(base_cfg)
        bad_schema["schema"] = "robot-config/99"
        bad_payloads.append(("wrong_schema", json.dumps(bad_schema), "schema"))

        # 3. Negative chassis mass
        neg_mass = dict(base_cfg)
        neg_mass["chassis_mass_kg"] = -0.5
        bad_payloads.append(("negative_mass", json.dumps(neg_mass), "chassis_mass_kg"))

        # 4. Zero chassis mass
        zero_mass = dict(base_cfg)
        zero_mass["chassis_mass_kg"] = 0.0
        bad_payloads.append(("zero_mass", json.dumps(zero_mass), "chassis_mass_kg"))

        # 5. Negative wheel diameter
        neg_wheel = dict(base_cfg)
        neg_wheel["wheel_diameter_mm"] = -80.0
        bad_payloads.append(("negative_wheel", json.dumps(neg_wheel), "wheel_diameter_mm"))

        # 6. NaN track_mm (bare JSON NaN)
        nan_raw = json.dumps(base_cfg).replace('"track_mm": 205.0', '"track_mm": NaN')
        bad_payloads.append(("nan_track", nan_raw, "finite"))

        # 7. Infinity surface_mu
        inf_raw = json.dumps(base_cfg).replace('"surface_mu": 0.42', '"surface_mu": Infinity')
        bad_payloads.append(("inf_mu", inf_raw, "finite"))

        # 8. Boolean disguised as numeric field
        bool_track = dict(base_cfg)
        bool_track["track_mm"] = True
        bad_payloads.append(("bool_track", json.dumps(bool_track), "track_mm"))

        # 9. Missing required preset key
        no_motor = dict(base_cfg)
        no_motor.pop("motor_id")
        bad_payloads.append(("missing_motor_id", json.dumps(no_motor), "motor_id"))

        # 10. Non-positive motor RPM
        zero_rpm = dict(base_cfg)
        zero_rpm["motor_no_load_rpm"] = 0.0
        bad_payloads.append(("zero_rpm", json.dumps(zero_rpm), "motor_no_load_rpm"))

        # 11. Malformed JSON
        bad_payloads.append(("malformed_json", "{not valid json", "json"))

        with tempfile.TemporaryDirectory() as tmp_dir:
            tmp = pathlib.Path(tmp_dir)
            for label, payload_text, err_token in bad_payloads:
                cfg_path = tmp / f"bad_{label}.json"
                out_path = tmp / f"out_{label}" / "policy.json"
                xml_path = tmp / f"xml_{label}" / "robot.xml"
                cfg_path.write_text(payload_text, encoding="utf-8")

                res = _run_cli([
                    "--config", str(cfg_path),
                    "--out", str(out_path),
                    "--emit-mjcf", str(xml_path),
                    "--generations", "2",
                ])
                self.assertNotEqual(res.returncode, 0, f"Case {label} must exit non-zero")
                self.assertIn(err_token.lower(), res.stderr.lower(), f"Case {label} stderr missing {err_token!r}: {res.stderr}")
                self.assertFalse(out_path.exists(), f"Case {label} must NOT write --out file")
                self.assertFalse(xml_path.exists(), f"Case {label} must NOT write --emit-mjcf file")
                self.assertFalse(out_path.parent.exists(), f"Case {label} must NOT create --out directory")

            # Also reject unknown --world cleanly without writing outputs
            good_cfg_path = tmp / "good.json"
            good_cfg_path.write_text(json.dumps(base_cfg), encoding="utf-8")
            bad_world_out = tmp / "bad_world" / "policy.json"
            bad_world_res = _run_cli([
                "--config", str(good_cfg_path),
                "--out", str(bad_world_out),
                "--world", "world-does-not-exist",
            ])
            self.assertNotEqual(bad_world_res.returncode, 0)
            self.assertIn("world", bad_world_res.stderr.lower())
            self.assertFalse(bad_world_out.exists())

            # Reject unknown --obstacle-preset and reserved eval seeds in --train-seeds
            bad_preset_out = tmp / "bad_preset" / "policy.json"
            bad_preset_res = _run_cli([
                "--config", str(good_cfg_path),
                "--out", str(bad_preset_out),
                "--obstacle-preset", "nonexistent_preset",
            ])
            self.assertNotEqual(bad_preset_res.returncode, 0)
            self.assertIn("obstacle-preset", bad_preset_res.stderr.lower())
            self.assertFalse(bad_preset_out.exists())

            bad_seeds_out = tmp / "bad_seeds" / "policy.json"
            bad_seeds_res = _run_cli([
                "--config", str(good_cfg_path),
                "--out", str(bad_seeds_out),
                "--train-seeds", "0,1,100",
            ])
            self.assertNotEqual(bad_seeds_res.returncode, 0)
            self.assertIn("evaluation split", bad_seeds_res.stderr.lower())
            self.assertFalse(bad_seeds_out.exists())

    def test_single_plush_preset_rigid_walls_and_bundled_policy_contract(self) -> None:
        cfg = _make_full_robot_config(
            self.catalog_sha256,
            chassis_id="square_10in",
            motor_id="pololu_4754_70to1",
            wheel_id="80mm_rubber",
            track_mm=190.0,
        )
        with tempfile.TemporaryDirectory() as tmp_dir:
            tmp = pathlib.Path(tmp_dir)
            cfg_path = tmp / "default-cfg.json"
            out_path = tmp / "sp-policy.json"
            cfg_path.write_text(json.dumps(cfg, indent=2), encoding="utf-8")
            res = _run_cli([
                "--config", str(cfg_path),
                "--out", str(out_path),
                "--world", "world-ccw-line-sq-adv-align",
                "--obstacle-preset", "single_plush",
                "--train-seeds", "0,1",
                "--generations", "2",
                "--population", "8",
                "--max-steps", "400",
                "--seed", "20261205",
            ])
            self.assertEqual(res.returncode, 0, f"single_plush training failed: {res.stderr}")
            pol = json.loads(out_path.read_text(encoding="utf-8"))
            self.assertEqual(pol.get("obstacle_preset"), "single_plush")
            self.assertTrue(pol.get("rigid_walls"))
            self.assertEqual(pol.get("train_seeds"), [0, 1])
            self.assertIn("appendix e", str(pol.get("provenance", {}).get("obstacle_preset_note", "")).lower())

        # Validate checked-in bundled single_plush CEM policy asset
        bundled_path = ARENA_SIM_ROOT / "project" / "data" / "rl_single_plush_cem.json"
        self.assertTrue(bundled_path.exists(), "Bundled rl_single_plush_cem.json must exist")
        bundled_text = bundled_path.read_text(encoding="utf-8")
        for token in FORBIDDEN_PATH_TOKENS:
            self.assertNotIn(token, bundled_text)
        bundled = json.loads(bundled_text)
        self.assertEqual(bundled.get("schema"), "rl-policy/1")
        self.assertEqual(bundled.get("obstacle_preset"), "single_plush")
        self.assertTrue(bundled.get("rigid_walls"))
        self.assertEqual(len(bundled.get("weights", [])), 38)
        self.assertTrue(set(bundled.get("train_seeds", [])).isdisjoint(set(bundled.get("eval_seeds", []))))
        self.assertIn(
            bundled.get("catalog_sha256"),
            {self.catalog_sha256, "6851f9024088e315bbe50f47b0e97411857c0537431c26b71946db5ee3456a96"},
        )

        # Validate checked-in bundled rl-policy/2 MLP-6 curriculum asset (Wave arena-sim-v16)
        from arena_sim.tools import train_modular_rl as tmr

        mlp_path = ARENA_SIM_ROOT / "project" / "data" / "rl_mlp_sensed_pico2_cem.json"
        self.assertTrue(mlp_path.exists(), "Bundled rl_mlp_sensed_pico2_cem.json must exist")
        mlp_text = mlp_path.read_text(encoding="utf-8")
        for token in FORBIDDEN_PATH_TOKENS:
            self.assertNotIn(token, mlp_text)
        mlp_pol = json.loads(mlp_text)
        tmr.validate_policy_payload(mlp_pol)
        self.assertEqual(mlp_pol.get("schema"), "rl-policy/2")
        self.assertEqual(mlp_pol.get("arch"), "mlp")
        self.assertEqual(mlp_pol.get("hidden_dim"), 6)
        self.assertEqual(len(mlp_pol.get("weights", [])), 128)
        self.assertTrue(set(mlp_pol.get("train_seeds", [])).isdisjoint(set(mlp_pol.get("eval_seeds", []))))
        self.assertEqual(mlp_pol.get("catalog_sha256"), self.catalog_sha256)

    def test_also_worlds_ego_symmetric_and_parallel_workers_determinism(self) -> None:
        cfg = _make_full_robot_config(
            self.catalog_sha256,
            chassis_id="square_10in",
            motor_id="pololu_4754_70to1",
            wheel_id="80mm_rubber",
            track_mm=190.0,
        )
        with tempfile.TemporaryDirectory() as tmp_dir:
            tmp = pathlib.Path(tmp_dir)
            cfg_path = tmp / "cfg.json"
            out_w1 = tmp / "pol_w1.json"
            out_w2 = tmp / "pol_w2.json"
            cfg_path.write_text(json.dumps(cfg, indent=2), encoding="utf-8")

            common = [
                "--config", str(cfg_path),
                "--world", "world-ccw-line-sq-adv-align",
                "--also-worlds", "world-cw-line-sq-adv-align",
                "--obstacle-preset", "single_plush",
                "--train-seeds", "0,1",
                "--ego-symmetric",
                "--generations", "2",
                "--population", "6",
                "--max-steps", "300",
                "--seed", "20261205",
            ]
            r1 = _run_cli([*common, "--workers", "1", "--out", str(out_w1)])
            self.assertEqual(r1.returncode, 0, f"workers=1 run failed: {r1.stderr}")
            r2 = _run_cli([*common, "--workers", "2", "--out", str(out_w2)])
            self.assertEqual(r2.returncode, 0, f"workers=2 run failed: {r2.stderr}")

            self.assertEqual(
                out_w1.read_bytes(),
                out_w2.read_bytes(),
                "Parallel --workers 2 must be byte-identical to sequential --workers 1",
            )
            pol = json.loads(out_w1.read_text(encoding="utf-8"))
            self.assertEqual(
                pol.get("training_world_ids"),
                ["world-ccw-line-sq-adv-align", "world-cw-line-sq-adv-align"],
            )
            self.assertTrue(pol.get("ego_symmetric"))
            self.assertEqual(int(pol.get("eval_summary", {}).get("episode_count", 0)), 8)

            # Verify strict mirror symmetry: non-primary nuisance/asymmetric weights are strictly 0.0
            active_idxs = {4, 6, 15, 17, 18, 19 + 5, 19 + 7, 19 + 8}
            weights = pol.get("weights", [])
            self.assertEqual(len(weights), 38)
            for idx, wv in enumerate(weights):
                if idx not in active_idxs:
                    self.assertEqual(float(wv), 0.0, f"ego-symmetric nuisance weight[{idx}] must be strictly 0.0")

            # Reject unknown --also-worlds id
            bad_also = _run_cli([*common, "--also-worlds", "no-such-world", "--out", str(tmp / "bad.json")])
            self.assertNotEqual(bad_also.returncode, 0)
            self.assertIn("also-worlds", bad_also.stderr.lower())

    def test_cw_surrogate_uses_tangential_routes_while_preserving_ccw(self) -> None:
        from arena_sim.tools import train_modular_rl as tmr

        catalog, catalog_sha = tmr.load_catalog(CATALOG_PATH)
        cfg = _make_full_robot_config(
            catalog_sha,
            chassis_id="square_10in",
            motor_id="pololu_4754_70to1",
            wheel_id="80mm_rubber",
            track_mm=190.0,
        )
        gates = tmr.evaluate_robot_gates(cfg)
        cw_w = tmr.WorldInstance(catalog, "world-cw-line-sq-adv-align", cfg, gates, 100, 20261205, "single_plush")
        ccw_w = tmr.WorldInstance(catalog, "world-ccw-line-sq-adv-align", cfg, gates, 100, 20261205, "single_plush")

        # CW tangential ENTER ends on high straight entry (42.5, 31.5), TO_PIT exits GATE north (y > 29), EXIT_PIT uses south doorway (y < 12)
        self.assertAlmostEqual(cw_w.routes["ENTER"].pts[-1][0], 42.5, places=2)
        self.assertAlmostEqual(cw_w.routes["ENTER"].pts[-1][1], 31.5, places=2)
        self.assertGreater(cw_w.routes["TO_PIT"].at(8.0)[1], 29.0)
        self.assertLess(min(p[1] for p in cw_w.routes["EXIT_PIT"].pts), 12.0)

        # CCW retains standard GATE entry and south TO_PIT / north EXIT_PIT
        self.assertAlmostEqual(ccw_w.routes["ENTER"].pts[-1][0], 36.5, places=2)
        self.assertAlmostEqual(ccw_w.routes["ENTER"].pts[-1][1], 24.0, places=2)
        self.assertLess(ccw_w.routes["TO_PIT"].at(8.0)[1], 19.0)

    def test_mlp_rl_policy_v2_and_compact_round_8_5in_mjcf(self) -> None:
        from arena_sim.tools import train_modular_rl as tmr

        with tempfile.TemporaryDirectory() as tmp_dir:
            tmp = pathlib.Path(tmp_dir)
            cfg = _make_full_robot_config(
                self.catalog_sha256,
                chassis_id="round_8_5in",
                motor_id="pololu_4754_70to1",
                wheel_id="80mm_rubber",
                mechanism_id="compliant_roller_scoop",
                track_mm=202.0,
            )
            cfg_path = tmp / "compact85.json"
            out1 = tmp / "mlp_1.json"
            out2 = tmp / "mlp_2.json"
            xml_path = tmp / "compact85.xml"
            cfg_path.write_text(json.dumps(cfg, indent=2), encoding="utf-8")

            common = [
                "--config", str(cfg_path),
                "--world", "world-ccw-line-sq-adv-align",
                "--obstacle-preset", "single_plush",
                "--arch", "mlp",
                "--hidden-dim", "6",
                "--train-seeds", "0,1",
                "--generations", "2",
                "--population", "6",
                "--max-steps", "240",
                "--seed", "20261206",
            ]
            r1 = _run_cli([*common, "--out", str(out1), "--emit-mjcf", str(xml_path)])
            self.assertEqual(r1.returncode, 0, f"MLP-6 compact85 run failed: {r1.stderr}")
            r2 = _run_cli([*common, "--out", str(out2)])
            self.assertEqual(r2.returncode, 0, f"MLP-6 repeat run failed: {r2.stderr}")
            self.assertEqual(out1.read_bytes(), out2.read_bytes(), "MLP-6 training must be deterministic")

            pol = json.loads(out1.read_text(encoding="utf-8"))
            self.assertEqual(pol.get("schema"), "rl-policy/2")
            self.assertEqual(pol.get("arch"), "mlp")
            self.assertEqual(int(pol.get("hidden_dim", 0)), 6)
            self.assertEqual(len(pol.get("weights", [])), 6 * (18 + 3) + 2)
            v_out, w_out = tmr.eval_mlp_policy(pol["weights"], [0.1] * 18, 6)
            self.assertTrue(-1.0 <= v_out <= 1.0 and -1.0 <= w_out <= 1.0)

            model = mujoco.MjModel.from_xml_path(str(xml_path))
            data = mujoco.MjData(model)
            mujoco.mj_forward(model, data)
            self.assertEqual(int(data.ncon), 0, "round_8_5in MJCF spawns cleanly with ncon == 0")
            gates = tmr.evaluate_robot_gates(cfg)
            self.assertTrue(gates["sizing_box_pass"])
            self.assertTrue(gates["motor_gap_pass"])
            self.assertAlmostEqual(gates["overall_width_in"], 8.5, places=3)

    def test_compact_18_4_2_mlp_default_and_policy_validation(self) -> None:
        from arena_sim.tools import train_modular_rl as tmr

        cfg = _make_full_robot_config(
            self.catalog_sha256,
            chassis_id="square_10in",
            motor_id="pololu_4754_70to1",
            wheel_id="80mm_rubber",
            track_mm=190.0,
        )
        with tempfile.TemporaryDirectory() as tmp_dir:
            tmp = pathlib.Path(tmp_dir)
            cfg_path = tmp / "cfg.json"
            out_path = tmp / "mlp4.json"
            cfg_path.write_text(json.dumps(cfg, indent=2), encoding="utf-8")

            res = _run_cli([
                "--config", str(cfg_path),
                "--out", str(out_path),
                "--world", "world-ccw-line-sq-adv-align",
                "--bidirectional",
                "--ego-symmetric",
                "--obstacle-preset", "single_plush",
                "--arch", "mlp",
                "--train-seeds", "0,1",
                "--generations", "2",
                "--population", "6",
                "--max-steps", "200",
                "--seed", "20261208",
            ])
            self.assertEqual(res.returncode, 0, f"Default MLP-4 run failed: {res.stderr}")
            pol = json.loads(out_path.read_text(encoding="utf-8"))
            self.assertEqual(pol.get("schema"), "rl-policy/2")
            self.assertEqual(pol.get("arch"), "mlp")
            self.assertEqual(int(pol.get("hidden_dim", 0)), 4)
            self.assertEqual(len(pol.get("weights", [])), 86)
            self.assertEqual(int(pol.get("weight_count", 0)), 86)
            self.assertTrue(pol.get("bidirectional"))
            self.assertTrue(pol.get("ego_symmetric"))
            self.assertTrue(pol.get("antithetic"))
            self.assertEqual(
                pol.get("training_world_ids"),
                ["world-ccw-line-sq-adv-align", "world-cw-line-sq-adv-align"],
            )
            # In ego_symmetric MLP mode, bias_w (last weight) and non-ego W1 weights stay 0.0
            weights = pol["weights"]
            self.assertEqual(float(weights[-1]), 0.0)
            v_out, w_out = tmr.eval_mlp_policy(weights, [0.1] * 18, 4)
            self.assertTrue(-1.0 <= v_out <= 1.0 and -1.0 <= w_out <= 1.0)

            validated = tmr.validate_policy_payload(pol)
            self.assertEqual(validated["schema"], "rl-policy/2")
            self.assertEqual(validated["hidden_dim"], 4)
            self.assertEqual(validated["weight_count"], 86)

            # Policy validator rejects invalid payloads
            valid_lin = {"schema": "rl-policy/1", "weights": [0.0] * 38}
            self.assertEqual(tmr.validate_policy_payload(valid_lin)["weight_count"], 38)
            for bad_payload in (
                {"schema": "rl-policy/99", "weights": [0.0] * 38},
                {"schema": "rl-policy/1", "weights": [0.0] * 10},
                {"schema": "rl-policy/1", "weights": [True] + [0.0] * 37},
                {"schema": "rl-policy/1", "weights": [float("nan")] + [0.0] * 37},
                {"schema": "rl-policy/2", "arch": "mlp", "hidden_dim": 1, "weights": [0.0] * 23},
                {"schema": "rl-policy/2", "arch": "mlp", "hidden_dim": 4, "weights": [0.0] * 10},
            ):
                with self.assertRaises(tmr.ValidationError):
                    tmr.validate_policy_payload(bad_payload)

    def test_mirror_symmetric_8_weight_subspace_and_antithetic_option(self) -> None:
        cfg = _make_full_robot_config(
            self.catalog_sha256,
            chassis_id="square_10in",
            motor_id="pololu_4754_70to1",
            wheel_id="80mm_rubber",
            track_mm=190.0,
        )
        with tempfile.TemporaryDirectory() as tmp_dir:
            tmp = pathlib.Path(tmp_dir)
            cfg_path = tmp / "cfg.json"
            out_std = tmp / "std.json"
            out_anti = tmp / "anti.json"
            cfg_path.write_text(json.dumps(cfg, indent=2), encoding="utf-8")

            base = [
                "--config", str(cfg_path),
                "--world", "world-ccw-line-sq-adv-align",
                "--bidirectional",
                "--ego-symmetric",
                "--obstacle-preset", "single_plush",
                "--train-seeds", "0,1",
                "--generations", "2",
                "--population", "6",
                "--max-steps", "200",
                "--seed", "20261208",
            ]
            r_anti = _run_cli([*base, "--out", str(out_anti)])
            self.assertEqual(r_anti.returncode, 0, f"antithetic run failed: {r_anti.stderr}")
            r_std = _run_cli([*base, "--no-antithetic", "--out", str(out_std)])
            self.assertEqual(r_std.returncode, 0, f"no-antithetic run failed: {r_std.stderr}")

            pol_anti = json.loads(out_anti.read_text(encoding="utf-8"))
            pol_std = json.loads(out_std.read_text(encoding="utf-8"))
            self.assertEqual(pol_anti.get("schema"), "rl-policy/1")
            self.assertTrue(pol_anti.get("antithetic"))
            self.assertFalse(pol_std.get("antithetic"))
            self.assertEqual(int(pol_anti.get("active_weight_count", 0)), 8)
            self.assertEqual(int(pol_std.get("active_weight_count", 0)), 8)

            active_idxs = {4, 6, 15, 17, 18, 19 + 5, 19 + 7, 19 + 8}
            for pol in (pol_anti, pol_std):
                w = pol.get("weights", [])
                self.assertEqual(len(w), 38)
                self.assertEqual(float(w[37]), 0.0, "bias_w must be strictly 0.0")
                for idx, val in enumerate(w):
                    if idx not in active_idxs:
                        self.assertEqual(float(val), 0.0, f"non-subspace weight[{idx}] must be 0.0")

    def test_stock_motor_preset_resets_asymmetric_fields_and_mujoco_setconst(self) -> None:
        if str(TOOLS_DIR) not in sys.path:
            sys.path.insert(0, str(TOOLS_DIR))
        import train_modular_rl as tmr  # noqa: E402

        # Verify stock MOTOR_PRESETS reset all 6 asymmetric L/R fields to 0.0 (matching robot_config.gd)
        for preset_name in ("pololu_4754_70to1", "high_speed_50to1", "high_torque_100to1"):
            preset = tmr.MOTOR_PRESETS[preset_name]
            for k in (
                "k_rpm_per_duty_l",
                "k_rpm_per_duty_r",
                "deadband_duty_l",
                "deadband_duty_r",
                "tau_s_l",
                "tau_s_r",
            ):
                self.assertIn(k, preset, f"{preset_name} must explicitly reset {k}")
                self.assertEqual(float(preset[k]), 0.0)

        # Verify native MuJoCo 4.1.0 BenchRuntime refreshes derived body_invweight0/subtreemass via mj_setConst
        soft_dir = str(ARENA_SIM_ROOT / "soft_contact")
        if soft_dir not in sys.path:
            sys.path.insert(0, soft_dir)
        import mujoco_sidecar  # noqa: E402

        benches = json.loads((ARENA_SIM_ROOT / "project" / "data" / "soft-contact-benches.json").read_text(encoding="utf-8"))["benches"]
        flat_spec = next(b for b in benches if b["id"] == "flat_floor_tire_acquisition_bench")
        rt = mujoco_sidecar.BenchRuntime(flat_spec)
        bid = mujoco.mj_name2id(rt.model, mujoco.mjtObj.mjOBJ_BODY, "spare_tire")
        base_invw0 = float(rt.model.body_invweight0[bid][0])
        base_sub = float(rt.model.body_subtreemass[bid])
        # Step a few ticks, then apply 2x tire mass mid-episode without clobbering qpos or leaving invweight0 stale
        rt.step({}, substeps=15)
        qpos_before = rt.data.qpos.copy()
        rt.step({}, substeps=1, robot_params={"tire_mass_g": 156.0, "tire_ground_mu": 0.85}, reset_first=False)
        self.assertAlmostEqual(float(rt.model.body_mass[bid]), 0.156, places=4)
        self.assertAlmostEqual(float(rt.model.body_subtreemass[bid]), 0.156, places=4)
        self.assertLess(float(rt.model.body_invweight0[bid][0]), base_invw0 * 0.65)
        self.assertGreater(base_sub, 0.05)
        # Ensure _refresh_model_constants did not snap time back to 0
        self.assertGreater(float(rt.data.time), 0.02)
        self.assertEqual(qpos_before.shape, rt.data.qpos.shape)
        # Verify tire_ground_mu applied only to _col geoms, not _vis geoms
        for g in range(int(rt.model.ngeom)):
            gname = rt.model.geom(g).name
            if gname == "bare_floor_plinth_col" or (gname.startswith("spare_tire_seg_") and gname.endswith("_col")):
                self.assertAlmostEqual(float(rt.model.geom_friction[g][0]), 0.85, places=4)

    def test_sensed_pico2_g02_rl_training_determinism_and_models(self) -> None:
        if str(TOOLS_DIR) not in sys.path:
            sys.path.insert(0, str(TOOLS_DIR))
        import train_modular_rl as tmr  # noqa: E402

        cfg = _make_full_robot_config(
            self.catalog_sha256,
            chassis_id="square_10in",
            motor_id="pololu_4754_70to1",
            wheel_id="80mm_rubber",
            track_mm=202.0,
        )
        # 1. Verify Pico2LoopModel slew-limits step commands & quantizes 16-bit PWM
        gates = tmr.evaluate_robot_gates(cfg)
        p2 = tmr.Pico2LoopModel(cfg, 24.0, 3.0)
        ov0, ow0 = p2.step_tick(1.0, 0.0, 0.0, 0.0, tmr.PICO2_DT_S)
        self.assertGreater(ov0, 0.0)
        self.assertLess(ov0, 0.05, "200 Hz DriveShaper + 4/s slew limit must ramp step command gradually")
        self.assertAlmostEqual(ow0, 0.0, places=6)
        self.assertAlmostEqual(p2.last_duty_l * 65535.0, round(p2.last_duty_l * 65535.0), places=9)

        # 2. Verify G02 shifts physical dividers while keeping nominal_barriers unshifted
        catalog, _ = tmr.load_catalog(CATALOG_PATH)
        wi_nom = tmr.WorldInstance(
            catalog, "world-ccw-line-sq-adv-align", cfg, gates, seed=101, master_seed=20261214, obstacle_preset="single_plush", g02_tolerance_in=0.0
        )
        wi_g02 = tmr.WorldInstance(
            catalog, "world-ccw-line-sq-adv-align", cfg, gates, seed=101, master_seed=20261214, obstacle_preset="single_plush", g02_tolerance_in=1.0, pit_rail_height_mm=0.0
        )
        self.assertEqual(wi_g02.nominal_barriers[4][0], wi_nom.nominal_barriers[4][0])
        self.assertNotEqual(wi_g02.barriers[4][0], wi_g02.nominal_barriers[4][0], "G02 tol=1.0 must perturb physical center divider")
        self.assertNotEqual(wi_g02.barriers[5][0], wi_g02.nominal_barriers[5][0], "G02 tol=1.0 must perturb physical pit divider")

        # 3. Verify SensedPipelineModel VehicleMap withholds out-of-range obstacles at t=0
        pipe = tmr.SensedPipelineModel((wi_g02.start_center[0], wi_g02.start_center[1], 0.0), cfg, 0.005)
        self.assertEqual(pipe.nearest_confirmed_obstacle_dist(0.65), 96.0)
        d0 = pipe.step_sense(
            wi_g02.start_center[0], wi_g02.start_center[1], 0.0,
            0.0, 0.0, 0.0, False, tmr.SIM_DT, 0.70,
            wi_g02.phys_aabbs, wi_g02.phys_rot_polys, wi_g02.nominal_barrier_aabbs, wi_g02.obs_colliders,
            __import__("random").Random(42),
        )
        self.assertEqual(d0, 96.0, "At start box (x=8.6), out-of-range track obstacles (>28 in) must not leak into obs[15]")

        # Verify sensed_route_idx resets properly across Lap 1 -> Lap 2 (reaching laps >= 2 with bundled policy)
        bundled_c85 = json.loads((ARENA_SIM_ROOT / "project" / "data" / "rl_compact_8_5_cem.json").read_text(encoding="utf-8"))
        r85_cfg = _make_full_robot_config(
            self.catalog_sha256,
            chassis_id="round_8_5in",
            motor_id="pololu_4754_70to1",
            wheel_id="80mm_rubber",
            mechanism_id="compliant_roller_scoop",
            track_mm=190.0,
        )
        wi_r85 = tmr.WorldInstance(
            catalog, "world-ccw-line-sq-adv-align", r85_cfg, tmr.evaluate_robot_gates(r85_cfg),
            seed=100, master_seed=20261206, obstacle_preset="single_plush",
        )
        ep_sensed = tmr.run_episode(
            bundled_c85["weights"], wi_r85, r85_cfg, max_steps=2200, noise_seed_offset=20261206, sensed_mode=True
        )
        self.assertGreaterEqual(ep_sensed["laps"], 2.0, "Sensed mode must reset sensed_route_idx across Lap 1 -> Lap 2")

        # 4. End-to-end deterministic CLI training (--sensed-mode --pico2-loop --g02-tolerance-in 1.0 --pit-rail-height-mm 0.0)
        with tempfile.TemporaryDirectory() as tmp_dir:
            tmp = pathlib.Path(tmp_dir)
            cfg_path = tmp / "cfg.json"
            cfg_path.write_text(json.dumps(cfg, indent=2), encoding="utf-8")
            out_a = tmp / "pol_a.json"
            out_b = tmp / "pol_b.json"
            out_w2 = tmp / "pol_w2.json"
            out_mlp = tmp / "pol_mlp.json"

            common = [
                "--config", str(cfg_path),
                "--world", "world-ccw-line-sq-adv-align",
                "--obstacle-preset", "single_plush",
                "--train-seeds", "0,1",
                "--generations", "2",
                "--population", "6",
                "--max-steps", "240",
                "--ego-symmetric",
                "--bidirectional",
                "--sensed-mode",
                "--pico2-loop",
                "--g02-tolerance-in", "1.0",
                "--pit-rail-height-mm", "0.0",
                "--seed", "20261214",
            ]
            r_a = _run_cli(common + ["--out", str(out_a), "--workers", "1"])
            r_b = _run_cli(common + ["--out", str(out_b), "--workers", "1"])
            r_w2 = _run_cli(common + ["--out", str(out_w2), "--workers", "2"])
            self.assertEqual(r_a.returncode, 0, f"Track 4 linear CLI failed: {r_a.stderr}")
            self.assertEqual(r_b.returncode, 0, f"Track 4 repeat CLI failed: {r_b.stderr}")
            self.assertEqual(r_w2.returncode, 0, f"Track 4 workers=2 CLI failed: {r_w2.stderr}")

            txt_a = out_a.read_text(encoding="utf-8")
            self.assertEqual(txt_a, out_b.read_text(encoding="utf-8"), "Track 4 CLI training must be bit-for-bit deterministic")
            self.assertEqual(txt_a, out_w2.read_text(encoding="utf-8"), "Track 4 workers=2 must match workers=1 bit-for-bit")
            for tok in FORBIDDEN_PATH_TOKENS:
                self.assertNotIn(tok, txt_a)
            pol = json.loads(txt_a)
            self.assertEqual(pol["schema"], "rl-policy/1")
            self.assertTrue(pol["sensed_mode"])
            self.assertTrue(pol["pico2_loop"])
            self.assertAlmostEqual(float(pol["g02_tolerance_in"]), 1.0, places=4)
            self.assertAlmostEqual(float(pol["pit_rail_height_mm"]), 0.0, places=3)
            self.assertTrue(pol["domain_randomization"]["sensed_mode"])
            self.assertTrue(pol["domain_randomization"]["pico2_loop"])
            self.assertAlmostEqual(float(pol["domain_randomization"]["g02_tolerance_in"]), 1.0, places=4)

            # MLP rl-policy/2 also trains cleanly under --sensed-mode --pico2-loop --g02-tolerance-in 1.0
            r_mlp = _run_cli(common + ["--arch", "mlp", "--hidden-dim", "4", "--out", str(out_mlp)])
            self.assertEqual(r_mlp.returncode, 0, f"Track 4 MLP CLI failed: {r_mlp.stderr}")
            pol_mlp = json.loads(out_mlp.read_text(encoding="utf-8"))
            self.assertEqual(pol_mlp["schema"], "rl-policy/2")
            self.assertEqual(pol_mlp["arch"], "mlp")
            self.assertEqual(len(pol_mlp["weights"]), tmr.mlp_weight_count(4))
            self.assertTrue(pol_mlp["sensed_mode"])
            self.assertTrue(pol_mlp["pico2_loop"])

            # Invalid --g02-tolerance-in / --pit-rail-height-mm rejected without writing outputs
            bad_g02_out = tmp / "bad_g02" / "pol.json"
            r_bad_g02 = _run_cli(["--config", str(cfg_path), "--out", str(bad_g02_out), "--g02-tolerance-in", "3.5"])
            self.assertNotEqual(r_bad_g02.returncode, 0)
            self.assertFalse(bad_g02_out.exists())
            bad_rail_out = tmp / "bad_rail" / "pol.json"
            r_bad_rail = _run_cli(["--config", str(cfg_path), "--out", str(bad_rail_out), "--pit-rail-height-mm", "-1.0"])
            self.assertNotEqual(r_bad_rail.returncode, 0)
            self.assertFalse(bad_rail_out.exists())

    def test_v16_warm_start_mix_regimes_and_curriculum_determinism(self) -> None:
        from arena_sim.tools import train_modular_rl as tmr

        cfg = _make_full_robot_config(
            self.catalog_sha256,
            chassis_id="square_10in",
            motor_id="pololu_4754_70to1",
            wheel_id="80mm_rubber",
            track_mm=202.0,
        )
        bundled_sp = ARENA_SIM_ROOT / "project" / "data" / "rl_single_plush_cem.json"
        with tempfile.TemporaryDirectory() as tmp_dir:
            tmp = pathlib.Path(tmp_dir)
            cfg_path = tmp / "cfg.json"
            cfg_path.write_text(json.dumps(cfg, indent=2), encoding="utf-8")

            # 1. Warm-start + --mix-regimes determinism across workers=1 vs workers=2
            out_m1 = tmp / "mix_w1.json"
            out_m2 = tmp / "mix_w2.json"
            common_mix = [
                "--config", str(cfg_path),
                "--world", "world-ccw-line-sq-adv-align",
                "--obstacle-preset", "single_plush",
                "--train-seeds", "0,1",
                "--generations", "2",
                "--population", "4",
                "--max-steps", "180",
                "--ego-symmetric",
                "--mix-regimes",
                "--g02-tolerance-in", "1.0",
                "--init-policy", str(bundled_sp),
                "--init-std", "0.25",
                "--seed", "20261215",
            ]
            r1 = _run_cli(common_mix + ["--workers", "1", "--out", str(out_m1)])
            r2 = _run_cli(common_mix + ["--workers", "2", "--out", str(out_m2)])
            self.assertEqual(r1.returncode, 0, f"mix-regimes w1 failed: {r1.stderr}")
            self.assertEqual(r2.returncode, 0, f"mix-regimes w2 failed: {r2.stderr}")
            txt_m1 = out_m1.read_text(encoding="utf-8")
            self.assertEqual(txt_m1, out_m2.read_text(encoding="utf-8"), "--mix-regimes workers=2 must match workers=1 bit-for-bit")
            for tok in FORBIDDEN_PATH_TOKENS:
                self.assertNotIn(tok, txt_m1)
            pol_m = json.loads(txt_m1)
            self.assertTrue(pol_m["mix_regimes"])
            self.assertFalse(pol_m["curriculum"])
            self.assertIn("init_policy_sha256", pol_m)
            self.assertIn("by_regime", pol_m["eval_summary"])
            self.assertEqual(
                set(pol_m["eval_summary"]["by_regime"].keys()),
                {"sensed_nom", "sensed_pico2", "sensed_pico2_g02"},
            )

            # 2. 3-stage --curriculum linear & MLP
            out_c1 = tmp / "curr_lin.json"
            out_c2 = tmp / "curr_lin_rep.json"
            common_curr = [
                "--config", str(cfg_path),
                "--world", "world-ccw-line-sq-adv-align",
                "--obstacle-preset", "single_plush",
                "--train-seeds", "0",
                "--generations", "3",
                "--population", "4",
                "--max-steps", "160",
                "--ego-symmetric",
                "--curriculum",
                "--seed", "20261215",
            ]
            rc1 = _run_cli(common_curr + ["--out", str(out_c1)])
            rc2 = _run_cli(common_curr + ["--out", str(out_c2)])
            self.assertEqual(rc1.returncode, 0, f"curriculum linear failed: {rc1.stderr}")
            self.assertEqual(rc2.returncode, 0, f"curriculum repeat failed: {rc2.stderr}")
            self.assertEqual(out_c1.read_text(encoding="utf-8"), out_c2.read_text(encoding="utf-8"))
            pol_c = json.loads(out_c1.read_text(encoding="utf-8"))
            self.assertTrue(pol_c["curriculum"])
            self.assertEqual(len(pol_c["curriculum_stages"]), 3)
            self.assertEqual([pt["generation"] for pt in pol_c["training_curve"]], [0, 1, 2])
            tmr.validate_policy_payload(pol_c)

            out_cmlp = tmp / "curr_mlp.json"
            rcm = _run_cli(common_curr + ["--arch", "mlp", "--hidden-dim", "4", "--out", str(out_cmlp)])
            self.assertEqual(rcm.returncode, 0, f"curriculum MLP failed: {rcm.stderr}")
            pol_cm = json.loads(out_cmlp.read_text(encoding="utf-8"))
            self.assertEqual(pol_cm["schema"], "rl-policy/2")
            self.assertEqual(len(pol_cm["curriculum_stages"]), 3)
            tmr.validate_policy_payload(pol_cm)

            # 3. Reject mismatched --init-policy (linear file passed to --arch mlp) and invalid --init-std
            bad_init = tmp / "bad_init.json"
            r_bad_arch = _run_cli([
                "--config", str(cfg_path),
                "--out", str(bad_init),
                "--arch", "mlp",
                "--hidden-dim", "4",
                "--init-policy", str(bundled_sp),
            ])
            self.assertNotEqual(r_bad_arch.returncode, 0)
            self.assertFalse(bad_init.exists())
            r_bad_std = _run_cli([
                "--config", str(cfg_path),
                "--out", str(bad_init),
                "--init-std", "0.0",
            ])
            self.assertNotEqual(r_bad_std.returncode, 0)
            self.assertFalse(bad_init.exists())

            # 4. Wave v21: --lv-margin-in validation & deterministic metadata emission
            out_lvm = tmp / "lvm_ok.json"
            r_lvm = _run_cli([
                "--config", str(cfg_path),
                "--world", "world-ccw-line-sq-enf-align",
                "--obstacle-preset", "single_plush",
                "--train-seeds", "0",
                "--generations", "1",
                "--population", "4",
                "--max-steps", "80",
                "--ego-symmetric",
                "--lv-penalty", "20.0",
                "--lv-margin-in", "0.6",
                "--seed", "20261221",
                "--out", str(out_lvm),
            ])
            self.assertEqual(r_lvm.returncode, 0, r_lvm.stderr)
            pol_lvm = json.loads(out_lvm.read_text(encoding="utf-8"))
            self.assertAlmostEqual(float(pol_lvm.get("lv_margin_in", 0.0)), 0.6, places=4)
            r_bad_lvm = _run_cli([
                "--config", str(cfg_path),
                "--out", str(bad_init),
                "--lv-margin-in", "4.0",
            ])
            self.assertNotEqual(r_bad_lvm.returncode, 0)
            self.assertFalse(bad_init.exists())

    def test_v25_open_loop_g02_schedule_and_turn_throttle_penalty(self) -> None:
        from arena_sim.tools import train_modular_rl as tmr

        # 1. _build_regime_schedule: opt-in include_open_loop_g02 adds sensed_g02 only when g02 > 0
        sched_default = tmr._build_regime_schedule(True, True, 1.0, True)
        self.assertEqual([s[0] for s in sched_default], ["sensed_nom", "sensed_pico2", "sensed_pico2_g02"])
        sched_open = tmr._build_regime_schedule(True, True, 1.0, True, include_open_loop_g02=True)
        self.assertEqual(
            sched_open,
            [
                ("sensed_nom", True, False, 0.0),
                ("sensed_g02", True, False, 1.0),
                ("sensed_pico2", True, True, 0.0),
                ("sensed_pico2_g02", True, True, 1.0),
            ],
        )
        sched_zero = tmr._build_regime_schedule(True, True, 0.0, True, include_open_loop_g02=True)
        self.assertEqual(
            sched_zero,
            [("sensed_nom", True, False, 0.0), ("sensed_pico2", True, True, 0.0)],
            "include_open_loop_g02 with g02=0.0 must not append a duplicate 0.0 regime",
        )

        # 2. Exact analytical turn_throttle_penalty verification with constant-action linear fixtures
        catalog, catalog_sha = tmr.load_catalog(CATALOG_PATH)
        cfg = _make_full_robot_config(
            catalog_sha,
            chassis_id="round_8_5in",
            motor_id="pololu_4754_70to1",
            wheel_id="80mm_rubber",
            mechanism_id="compliant_roller_scoop",
            track_mm=190.0,
        )
        gates = tmr.evaluate_robot_gates(cfg)
        wi = tmr.WorldInstance(
            catalog, "world-ccw-line-sq-adv-align", cfg, gates,
            seed=0, master_seed=20261250, obstacle_preset="single_plush", g02_tolerance_in=1.0,
        )

        def _const_linear(vb: float, wb: float) -> list[float]:
            w_out = [0.0] * tmr.POLICY_WEIGHT_COUNT
            w_out[tmr.OBS_LEN] = float(vb)
            w_out[2 * tmr.OBS_LEN + 1] = float(wb)
            return w_out

        steps = 20
        ttp = 0.5
        for label, vb, wb in (
            ("pos_pos", 0.8, 0.6),
            ("pos_neg", 0.8, -0.6),
            ("neg_pos", -0.8, 0.6),
            ("straight_only", 0.8, 0.0),
            ("spin_only", 0.0, 0.6),
        ):
            w = _const_linear(vb, wb)
            expected_delta = steps * ttp * abs(math.tanh(vb) * math.tanh(wb))
            ol_zero = tmr.run_episode(
                w, wi, cfg, max_steps=steps, noise_seed_offset=42, rigid_walls=True,
                arch="linear", hidden_dim=0, sensed_mode=True, pico2_loop=False, turn_throttle_penalty=0.0,
            )
            ol_pen = tmr.run_episode(
                w, wi, cfg, max_steps=steps, noise_seed_offset=42, rigid_walls=True,
                arch="linear", hidden_dim=0, sensed_mode=True, pico2_loop=False, turn_throttle_penalty=ttp,
            )
            self.assertAlmostEqual(
                ol_zero["reward"] - ol_pen["reward"],
                expected_delta,
                places=9,
                msg=f"{label}: open-loop turn_throttle_penalty delta mismatch",
            )
            p2_zero = tmr.run_episode(
                w, wi, cfg, max_steps=steps, noise_seed_offset=42, rigid_walls=True,
                arch="linear", hidden_dim=0, sensed_mode=True, pico2_loop=True, turn_throttle_penalty=0.0,
            )
            p2_pen = tmr.run_episode(
                w, wi, cfg, max_steps=steps, noise_seed_offset=42, rigid_walls=True,
                arch="linear", hidden_dim=0, sensed_mode=True, pico2_loop=True, turn_throttle_penalty=ttp,
            )
            self.assertAlmostEqual(
                p2_pen["reward"],
                p2_zero["reward"],
                places=9,
                msg=f"{label}: turn_throttle_penalty must be strictly 0.0 when pico2_loop=True",
            )

        # Verify resolve_objective defaults, legacy overrides, and conflict detection,
        # helper curriculum g02 normalization, has_enforced_world gating, and
        # _score_candidate_regimes(..., mix_regimes=False) forwarding.
        self.assertTrue(hasattr(tmr, "TrainingObjectiveConfig"))
        self.assertTrue(hasattr(tmr, "resolve_objective"))
        self.assertEqual(tmr.resolve_objective(), tmr.TrainingObjectiveConfig())
        self.assertEqual(
            tmr.resolve_objective(
                None,
                speed_bonus_scale=0.5,
                lv_penalty=12.0,
                lv_margin_in=0.4,
                worst_regime_weight=0.8,
                include_open_loop_g02=True,
                turn_throttle_penalty=0.05,
            ),
            tmr.TrainingObjectiveConfig(
                speed_bonus_scale=0.5,
                lv_penalty=12.0,
                lv_margin_in=0.4,
                worst_regime_weight=0.8,
                include_open_loop_g02=True,
                turn_throttle_penalty=0.05,
            ),
        )
        with self.assertRaises(tmr.ValidationError):
            tmr.resolve_objective(tmr.TrainingObjectiveConfig(), lv_penalty=20.0)
        buf_curr = io.StringIO()
        curr_obj = tmr.TrainingObjectiveConfig(include_open_loop_g02=True, lv_margin_in=0.6)
        warns_curr = tmr.warn_inactive_objective_flags(
            curr_obj, mix_regimes=False, curriculum=True, pico2_loop=True,
            g02_tolerance_in=0.0, has_enforced_world=False, stream=buf_curr,
        )
        self.assertEqual(len(warns_curr), 1)
        self.assertIn("--lv-margin-in", warns_curr[0])
        self.assertNotIn("--include-open-loop-g02", buf_curr.getvalue())
        meta_curr: dict = {}
        tmr.apply_objective_metadata(
            meta_curr, curr_obj, mix_regimes=False, curriculum=True, pico2_loop=True,
            g02_tolerance_in=0.0, has_enforced_world=False,
        )
        self.assertTrue(meta_curr.get("include_open_loop_g02"))
        self.assertNotIn("lv_margin_in", meta_curr)

        w_turn = _const_linear(0.8, -0.6)
        specs_single = [("single", False, False, 1.0, [wi])]
        expected_turn_delta = steps * ttp * abs(math.tanh(0.8) * math.tanh(-0.6))
        fit_single_0 = tmr._score_candidate_regimes(
            w_turn, specs_single, cfg, max_steps=steps, master_seed=42, rigid_walls=True,
            nuisance_weight_idxs=[], arch="linear", hidden_dim=0, mix_regimes=False,
            objective=tmr.TrainingObjectiveConfig(turn_throttle_penalty=0.0),
        )
        fit_single_5 = tmr._score_candidate_regimes(
            w_turn, specs_single, cfg, max_steps=steps, master_seed=42, rigid_walls=True,
            nuisance_weight_idxs=[], arch="linear", hidden_dim=0, mix_regimes=False,
            objective=tmr.TrainingObjectiveConfig(turn_throttle_penalty=ttp),
        )
        self.assertAlmostEqual(fit_single_0 - fit_single_5, expected_turn_delta, places=9)

        # Verify train_cem post-training eval_runs forwards lv_penalty on enforced-lane worlds
        cfg_sq = _make_full_robot_config(
            catalog_sha,
            chassis_id="square_10in",
            motor_id="pololu_4754_70to1",
            wheel_id="80mm_rubber",
            mechanism_id="fork_and_54mm_gate",
            track_mm=202.0,
        )
        bundled_sp = json.loads(
            (ARENA_SIM_ROOT / "project" / "data" / "rl_single_plush_cem.json").read_text(encoding="utf-8")
        )
        w_lv = list(bundled_sp["weights"])
        w_lv[2 * tmr.OBS_LEN + 1] += 0.25
        with mock.patch.object(tmr, "EVAL_SEEDS", (0,)):
            ev_weights, _, ev_sum = tmr.train_cem(
                catalog,
                "world-ccw-line-sq-enf-align",
                cfg_sq,
                generations=1,
                population=2,
                master_seed=20261221,
                obstacle_preset="single_plush",
                max_steps=600,
                rigid_walls=True,
                train_seeds=(0,),
                init_weights=w_lv,
                init_std=1e-4,
                objective=tmr.TrainingObjectiveConfig(lv_penalty=20.0, lv_margin_in=2.0),
            )
        wi_enf_check = tmr.WorldInstance(
            catalog, "world-ccw-line-sq-enf-align", cfg_sq, tmr.evaluate_robot_gates(cfg_sq),
            seed=0, master_seed=20261221, obstacle_preset="single_plush",
        )
        ref_ep_20 = tmr.run_episode(
            ev_weights, wi_enf_check, cfg_sq, max_steps=600, noise_seed_offset=20261221 + 1000,
            rigid_walls=True, arch="linear", hidden_dim=0, sensed_mode=False, pico2_loop=False,
            lv_penalty=20.0,
        )
        ref_ep_35 = tmr.run_episode(
            ev_weights, wi_enf_check, cfg_sq, max_steps=600, noise_seed_offset=20261221 + 1000,
            rigid_walls=True, arch="linear", hidden_dim=0, sensed_mode=False, pico2_loop=False,
            lv_penalty=3.5,
        )
        self.assertGreater(ref_ep_20["line_violations"], 0.0, "Fixture must incur LV to test eval lv_penalty forwarding")
        self.assertAlmostEqual(ev_sum["mean_reward"], round(ref_ep_20["reward"], 4), places=4)
        self.assertNotAlmostEqual(ev_sum["mean_reward"], round(ref_ep_35["reward"], 4), places=2)

        # Verify --help documents --g02-tolerance-in > 0, per-step scale, and enforced-lane requirement
        r_help = _run_cli(["--help"])
        self.assertEqual(r_help.returncode, 0, r_help.stderr)
        self.assertIn("--g02-tolerance-in > 0", r_help.stdout)
        self.assertIn("0.03-0.06", r_help.stdout)
        self.assertIn("world-ccw-line-sq-enf-align", r_help.stdout)

        # 3. CLI determinism, warm-start fitness drop, --workers 2 parity, --curriculum, warnings, bounds
        with tempfile.TemporaryDirectory() as tmp_dir:
            tmp = pathlib.Path(tmp_dir)
            cfg_path = tmp / "r85.json"
            cfg_path.write_text(json.dumps(cfg, indent=2), encoding="utf-8")
            base_cmd = [
                "--config", str(cfg_path),
                "--world", "world-ccw-line-sq-adv-align",
                "--obstacle-preset", "single_plush",
                "--train-seeds", "0",
                "--generations", "1",
                "--population", "4",
                "--max-steps", "40",
                "--seed", "20261250",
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

            # Warm-started CEM fitness drop (0.0 vs 0.5), unpenalized eval_summary, & --workers 1 vs 2 parity
            init_pol = dict(pol)
            init_pol["weights"] = w_turn
            init_path = tmp / "init_const.json"
            init_path.write_text(json.dumps(init_pol, indent=2), encoding="utf-8")
            warm_cmd = base_cmd + [
                "--mix-regimes",
                "--g02-tolerance-in", "1.0",
                "--include-open-loop-g02",
                "--init-policy", str(init_path),
                "--init-std", "0.02",
            ]
            out_f0 = tmp / "fit_0.json"
            out_f5_w1 = tmp / "fit_5_w1.json"
            out_f5_w2 = tmp / "fit_5_w2.json"
            rf0 = _run_cli(warm_cmd + ["--turn-throttle-penalty", "0.0", "--workers", "1", "--out", str(out_f0)])
            rf5_w1 = _run_cli(warm_cmd + ["--turn-throttle-penalty", "0.5", "--workers", "1", "--out", str(out_f5_w1)])
            rf5_w2 = _run_cli(warm_cmd + ["--turn-throttle-penalty", "0.5", "--workers", "2", "--out", str(out_f5_w2)])
            self.assertEqual(rf0.returncode, 0, rf0.stderr)
            self.assertEqual(rf5_w1.returncode, 0, rf5_w1.stderr)
            self.assertEqual(rf5_w2.returncode, 0, rf5_w2.stderr)
            self.assertEqual(
                out_f5_w1.read_text(encoding="utf-8"),
                out_f5_w2.read_text(encoding="utf-8"),
                "--workers 2 must match --workers 1 byte-for-byte with turn_throttle_penalty",
            )
            p_f0 = json.loads(out_f0.read_text(encoding="utf-8"))
            p_f5 = json.loads(out_f5_w1.read_text(encoding="utf-8"))
            self.assertLess(
                p_f5["training_curve"][0]["best_fitness"],
                p_f0["training_curve"][0]["best_fitness"] - 1.0,
            )
            self.assertLess(
                p_f5["training_curve"][0]["mean_elite_fitness"],
                p_f0["training_curve"][0]["mean_elite_fitness"] - 1.0,
            )
            # Confirm post-training eval_summary excludes training-only turn_throttle_penalty
            ev_g02_rewards = [
                tmr.run_episode(
                    p_f5["weights"],
                    tmr.WorldInstance(
                        catalog, "world-ccw-line-sq-adv-align", cfg, gates,
                        seed=s, master_seed=20261250, obstacle_preset="single_plush",
                        g02_tolerance_in=1.0,
                    ),
                    cfg, max_steps=40, noise_seed_offset=20261250 + 1000 + 131 + idx,
                    rigid_walls=True, arch="linear", hidden_dim=0,
                    sensed_mode=True, pico2_loop=False, turn_throttle_penalty=0.0,
                )["reward"]
                for idx, s in enumerate(tmr.EVAL_SEEDS)
            ]
            self.assertAlmostEqual(
                p_f5["eval_summary"]["by_regime"]["sensed_g02"]["mean_reward"],
                round(sum(ev_g02_rewards) / len(ev_g02_rewards), 4),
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

            # Bounds rejection and validation ordering (no WARNING emitted before fatal ERROR)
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

    def test_v26_weighted_regimes_enforced_weight_and_turn_throttle_telemetry(self) -> None:
        from arena_sim.tools import train_modular_rl as tmr

        # 1. Frozen RegimeSpec & build_weighted_regime_schedule (keeping _build_regime_schedule 4-tuples)
        sched_weighted = tmr.build_weighted_regime_schedule(
            True, True, 1.0, True,
            include_open_loop_g02=True,
            regime_weights={"sensed_g02": 1.5},
        )
        self.assertEqual(len(sched_weighted), 4)
        self.assertTrue(all(isinstance(r, tmr.RegimeSpec) for r in sched_weighted))
        self.assertEqual([r.label for r in sched_weighted], ["sensed_nom", "sensed_g02", "sensed_pico2", "sensed_pico2_g02"])
        self.assertAlmostEqual(sched_weighted[0].weight, 1.0, places=9)
        self.assertAlmostEqual(sched_weighted[1].weight, 1.5, places=9)
        with self.assertRaises(dataclasses.FrozenInstanceError):
            sched_weighted[0].weight = 2.0  # type: ignore[misc]

        sched_legacy = tmr._build_regime_schedule(True, True, 1.0, True, include_open_loop_g02=True)
        self.assertTrue(all(isinstance(r, tuple) and len(r) == 4 for r in sched_legacy))
        for bad_w in (0.0, -1.0, float("nan"), float("inf")):
            with self.assertRaises(tmr.ValidationError):
                tmr.build_weighted_regime_schedule(
                    True, True, 1.0, True, regime_weights={"sensed_nom": bad_w},
                )

        # 2. resolve_objective enforced_world_weight override & conflict detection
        self.assertAlmostEqual(tmr.resolve_objective(None, enforced_world_weight=4.0).enforced_world_weight, 4.0, places=9)
        self.assertAlmostEqual(tmr.resolve_objective().enforced_world_weight, 1.0, places=9)
        with self.assertRaises(tmr.ValidationError):
            tmr.resolve_objective(tmr.TrainingObjectiveConfig(), enforced_world_weight=2.0)

        # 3. Analytical _score_candidate_regimes verification on mixed [adv, enf] worlds
        fake_adv = mock.MagicMock(lane_rule="advisory")
        fake_enf = mock.MagicMock(lane_rule="enforced")
        spec_nom = tmr.RegimeSpec("sensed_nom", True, False, 0.0, weight=1.0)
        spec_p2 = tmr.RegimeSpec("sensed_pico2", True, True, 0.0, weight=2.0)

        def _fake_run_ep(_weights, wi, _cfg, **kwargs):
            if kwargs["pico2_loop"]:
                r = 20.0
            else:
                r = 2.0 if wi.lane_rule == "enforced" else 10.0
            return {
                "reward": r, "score": 0.0, "laps": 0.0, "progress_in": 0.0,
                "completed": 0.0, "finish_s": 130.0, "wall_contacts": 0.0,
                "vehicle_contacts": 0.0, "line_violations": 0.0,
                "mean_open_loop_turn_throttle": 0.0,
            }

        with mock.patch.object(tmr, "run_episode", side_effect=_fake_run_ep):
            # Equal weights & enforced_world_weight=1.0 matches unweighted formula
            spec_p2_eq = tmr.RegimeSpec("sensed_pico2", True, True, 0.0, weight=1.0)
            fit_unw = tmr._score_candidate_regimes(
                [0.0] * tmr.POLICY_WEIGHT_COUNT,
                [(spec_nom, [fake_adv, fake_enf]), (spec_p2_eq, [fake_adv, fake_enf])],
                {}, max_steps=10, master_seed=0, rigid_walls=True,
                nuisance_weight_idxs=[], arch="linear", hidden_dim=0, mix_regimes=True,
                objective=tmr.TrainingObjectiveConfig(enforced_world_weight=1.0, worst_regime_weight=0.5),
            )
            # reg_means: nom=6.0, p2=20.0 -> mean_all=13.0, worst=6.0 -> 2 * (13.0 + 0.5 * 6.0) = 32.0
            self.assertAlmostEqual(fit_unw, 32.0, places=9)

            # Weighted regime + enforced_world_weight=4.0 + enforced-only worst_reg floor
            fit_w = tmr._score_candidate_regimes(
                [0.0] * tmr.POLICY_WEIGHT_COUNT,
                [(spec_nom, [fake_adv, fake_enf]), (spec_p2, [fake_adv, fake_enf])],
                {}, max_steps=10, master_seed=0, rigid_walls=True,
                nuisance_weight_idxs=[], arch="linear", hidden_dim=0, mix_regimes=True,
                objective=tmr.TrainingObjectiveConfig(enforced_world_weight=4.0, worst_regime_weight=0.5),
            )
            # nom_mean = (10 + 4*2)/5 = 3.6, p2_mean = 20.0
            # mean_all = (1*3.6 + 2*20.0)/3 = 43.6/3, worst_reg = min(3.6, 20.0, 2.0) = 2.0
            expected_fit_w = 2.0 * ((3.6 + 2.0 * 20.0) / 3.0 + 0.5 * 2.0)
            self.assertAlmostEqual(fit_w, expected_fit_w, places=9)

            # mix_regimes=False weighted world mean scaled by len(worlds)
            fit_s1 = tmr._score_candidate_regimes(
                [0.0] * tmr.POLICY_WEIGHT_COUNT,
                [(spec_nom, [fake_adv, fake_enf])],
                {}, max_steps=10, master_seed=0, rigid_walls=True,
                nuisance_weight_idxs=[], arch="linear", hidden_dim=0, mix_regimes=False,
                objective=tmr.TrainingObjectiveConfig(enforced_world_weight=1.0),
            )
            fit_s4 = tmr._score_candidate_regimes(
                [0.0] * tmr.POLICY_WEIGHT_COUNT,
                [(spec_nom, [fake_adv, fake_enf])],
                {}, max_steps=10, master_seed=0, rigid_walls=True,
                nuisance_weight_idxs=[], arch="linear", hidden_dim=0, mix_regimes=False,
                objective=tmr.TrainingObjectiveConfig(enforced_world_weight=4.0),
            )
            self.assertAlmostEqual(fit_s1, 12.0, places=9)
            self.assertAlmostEqual(fit_s4, 7.2, places=9)

        # 4. run_episode mean_open_loop_turn_throttle analytical verification
        catalog, catalog_sha = tmr.load_catalog(CATALOG_PATH)
        cfg_sq = _make_full_robot_config(
            catalog_sha,
            chassis_id="square_10in",
            motor_id="pololu_4754_70to1",
            wheel_id="80mm_rubber",
            mechanism_id="fork_and_54mm_gate",
            track_mm=202.0,
        )
        gates = tmr.evaluate_robot_gates(cfg_sq)
        wi = tmr.WorldInstance(
            catalog, "world-ccw-line-sq-adv-align", cfg_sq, gates,
            seed=0, master_seed=20261260, obstacle_preset="single_plush",
        )
        w_const = [0.0] * tmr.POLICY_WEIGHT_COUNT
        w_const[tmr.OBS_LEN] = 0.8
        w_const[2 * tmr.OBS_LEN + 1] = -0.6
        ep_ol = tmr.run_episode(
            w_const, wi, cfg_sq, max_steps=20, noise_seed_offset=42,
            rigid_walls=True, arch="linear", hidden_dim=0, sensed_mode=True, pico2_loop=False,
        )
        ep_p2 = tmr.run_episode(
            w_const, wi, cfg_sq, max_steps=20, noise_seed_offset=42,
            rigid_walls=True, arch="linear", hidden_dim=0, sensed_mode=True, pico2_loop=True,
        )
        self.assertAlmostEqual(
            ep_ol["mean_open_loop_turn_throttle"],
            abs(math.tanh(0.8) * math.tanh(-0.6)),
            places=9,
        )
        self.assertAlmostEqual(ep_p2["mean_open_loop_turn_throttle"], 0.0, places=9)

        # 5. CLI checks on mixed adv + enf worlds, workers=1 vs 2 determinism, telemetry, warnings, and bounds
        with tempfile.TemporaryDirectory() as tmp_dir:
            tmp = pathlib.Path(tmp_dir)
            cfg_path = tmp / "sq202.json"
            cfg_path.write_text(json.dumps(cfg_sq, indent=2), encoding="utf-8")
            base_cmd = [
                "--config", str(cfg_path),
                "--world", "world-ccw-line-sq-adv-align",
                "--also-worlds", "world-ccw-line-sq-enf-align",
                "--obstacle-preset", "single_plush",
                "--train-seeds", "0",
                "--generations", "1",
                "--population", "4",
                "--max-steps", "30",
                "--ego-symmetric",
                "--mix-regimes",
                "--seed", "20261260",
            ]
            out_w1 = tmp / "v26_w1.json"
            out_w2 = tmp / "v26_w2.json"
            out_ttp0 = tmp / "v26_ttp0.json"
            r1 = _run_cli(base_cmd + ["--enforced-world-weight", "4.0", "--turn-throttle-penalty", "0.05", "--workers", "1", "--out", str(out_w1)])
            r2 = _run_cli(base_cmd + ["--enforced-world-weight", "4.0", "--turn-throttle-penalty", "0.05", "--workers", "2", "--out", str(out_w2)])
            r0 = _run_cli(base_cmd + ["--enforced-world-weight", "4.0", "--turn-throttle-penalty", "0.0", "--workers", "1", "--out", str(out_ttp0)])
            self.assertEqual(r1.returncode, 0, r1.stderr)
            self.assertEqual(r2.returncode, 0, r2.stderr)
            self.assertEqual(r0.returncode, 0, r0.stderr)
            self.assertNotIn("WARNING:", r1.stderr)
            self.assertEqual(out_w1.read_text(encoding="utf-8"), out_w2.read_text(encoding="utf-8"))

            pol1 = json.loads(out_w1.read_text(encoding="utf-8"))
            tmr.validate_policy_payload(pol1)
            self.assertAlmostEqual(float(pol1.get("enforced_world_weight", 0.0)), 4.0, places=4)
            by_reg = pol1["eval_summary"]["by_regime"]
            self.assertIn("mean_open_loop_turn_throttle", by_reg["sensed_nom"])
            self.assertGreaterEqual(float(by_reg["sensed_nom"]["mean_open_loop_turn_throttle"]), 0.0)
            self.assertNotIn("mean_open_loop_turn_throttle", by_reg["sensed_pico2"])

            # Verify eval_summary mean_reward on sensed_nom remains unpenalized (turn_throttle_penalty=0.0)
            ev_nom_rewards = [
                tmr.run_episode(
                    pol1["weights"],
                    tmr.WorldInstance(
                        catalog, wid, cfg_sq, gates, seed=s,
                        master_seed=20261260 + w_i * 997, obstacle_preset="single_plush",
                    ),
                    cfg_sq, max_steps=30,
                    noise_seed_offset=20261260 + 1000 + (w_i * len(tmr.EVAL_SEEDS) + s_i),
                    rigid_walls=True, arch="linear", hidden_dim=0,
                    sensed_mode=True, pico2_loop=False, turn_throttle_penalty=0.0,
                )["reward"]
                for w_i, wid in enumerate(("world-ccw-line-sq-adv-align", "world-ccw-line-sq-enf-align"))
                for s_i, s in enumerate(tmr.EVAL_SEEDS)
            ]
            self.assertAlmostEqual(
                by_reg["sensed_nom"]["mean_reward"],
                round(sum(ev_nom_rewards) / len(ev_nom_rewards), 4),
                places=4,
            )

            # turn_throttle_penalty=0.0 omits mean_open_loop_turn_throttle everywhere
            pol0 = json.loads(out_ttp0.read_text(encoding="utf-8"))
            for reg_entry in pol0["eval_summary"]["by_regime"].values():
                self.assertNotIn("mean_open_loop_turn_throttle", reg_entry)

            # Advisory-only AND enforced-only runs emit WARNING and omit enforced_world_weight metadata
            for tag, world_id in (("adv_only", "world-ccw-line-sq-adv-align"), ("enf_only", "world-ccw-line-sq-enf-align")):
                out_w = tmp / f"v26_{tag}.json"
                rw = _run_cli([
                    "--config", str(cfg_path),
                    "--world", world_id,
                    "--obstacle-preset", "single_plush",
                    "--train-seeds", "0",
                    "--generations", "1",
                    "--population", "4",
                    "--max-steps", "20",
                    "--enforced-world-weight", "4.0",
                    "--seed", "20261260",
                    "--out", str(out_w),
                ])
                self.assertEqual(rw.returncode, 0, rw.stderr)
                self.assertIn("WARNING:", rw.stderr, f"Expected inactive warning for {tag}")
                self.assertIn("--enforced-world-weight", rw.stderr)
                pw_pol = json.loads(out_w.read_text(encoding="utf-8"))
                self.assertNotIn("enforced_world_weight", pw_pol)
                if tag == "adv_only":
                    self.assertNotIn("mean_enforced_line_violations", pw_pol["eval_summary"])
                else:
                    self.assertIn("mean_enforced_line_violations", pw_pol["eval_summary"])

            # Out-of-range / non-finite bounds & validation ordering (no WARNING before fatal ERROR)
            bad_out = tmp / "bad_eww.json"
            for bad_v in ("0.5", "12.0", "nan", "inf"):
                r_bad = _run_cli(base_cmd + ["--enforced-world-weight", bad_v, "--out", str(bad_out)])
                self.assertNotEqual(r_bad.returncode, 0, f"Expected rejection for --enforced-world-weight {bad_v}")
                self.assertIn("--enforced-world-weight", r_bad.stderr)
            r_ord = _run_cli([
                "--config", str(cfg_path),
                "--world", "world-ccw-line-sq-adv-align",
                "--enforced-world-weight", "4.0",
                "--init-std", "9.9",
                "--out", str(bad_out),
            ])
            self.assertNotEqual(r_ord.returncode, 0)
            self.assertNotIn("WARNING:", r_ord.stderr)
            self.assertFalse(bad_out.exists())

    def test_v26_python_api_weight_validation(self) -> None:
        from arena_sim.tools import train_modular_rl as tmr

        # All 6 numeric fields of TrainingObjectiveConfig enforce finite bounds & reject bool
        bad_by_field = {
            "speed_bonus_scale": (-0.1, 5.5, float("nan"), float("inf"), True),
            "lv_penalty": (-1.0, 55.0, float("nan"), float("inf"), True),
            "lv_margin_in": (-0.1, 3.5, float("nan"), float("inf"), True),
            "worst_regime_weight": (-0.1, 2.5, float("nan"), float("inf"), True),
            "turn_throttle_penalty": (-0.1, 2.5, float("nan"), float("inf"), True),
            "enforced_world_weight": (0.5, 10.5, float("nan"), float("inf"), float("-inf"), True),
        }
        for field_name, bad_vals in bad_by_field.items():
            for bad_v in bad_vals:
                with self.assertRaises(tmr.ValidationError, msg=f"TrainingObjectiveConfig accepted {field_name}={bad_v!r}"):
                    tmr.TrainingObjectiveConfig(**{field_name: bad_v})  # type: ignore[arg-type]
                with self.assertRaises(tmr.ValidationError, msg=f"resolve_objective accepted {field_name}={bad_v!r}"):
                    tmr.resolve_objective(None, **{field_name: bad_v})  # type: ignore[arg-type]

        # parse_objective_config rejects np.bool_ and None with ValidationError (not TypeError/ValueError)
        for bad_cli_val in (np.bool_(True), None):
            ns = argparse.Namespace(
                speed_bonus_scale=0.25, lv_penalty=3.5, lv_margin_in=0.0,
                worst_regime_weight=0.35, include_open_loop_g02=False,
                turn_throttle_penalty=0.0, enforced_world_weight=bad_cli_val,
            )
            with self.assertRaises(tmr.ValidationError):
                tmr.parse_objective_config(ns)

        # numbers.Real scalars (non-bool) are accepted and normalized to float
        obj_frac = tmr.TrainingObjectiveConfig(enforced_world_weight=fractions.Fraction(5, 2))  # type: ignore[arg-type]
        self.assertIs(type(obj_frac.enforced_world_weight), float)
        self.assertAlmostEqual(obj_frac.enforced_world_weight, 2.5, places=9)

        for bad_rw in (0.0, -0.5, float("nan"), float("inf"), float("-inf"), True):
            with self.assertRaises(tmr.ValidationError, msg=f"RegimeSpec accepted {bad_rw!r}"):
                tmr.RegimeSpec("sensed_nom", True, False, 0.0, weight=bad_rw)  # type: ignore[arg-type]
            with self.assertRaises(tmr.ValidationError, msg=f"build_weighted_regime_schedule accepted {bad_rw!r}"):
                tmr.build_weighted_regime_schedule(True, True, 1.0, True, regime_weights={"sensed_nom": bad_rw})  # type: ignore[dict-item]
            # Inactive/unmatched regime_weights entries must also fail fast upfront
            with self.assertRaises(tmr.ValidationError, msg=f"build_weighted_regime_schedule ignored inactive {bad_rw!r}"):
                tmr.build_weighted_regime_schedule(
                    True, True, 0.0, False, regime_weights={"sensed_g02": bad_rw},  # type: ignore[dict-item]
                )

        # Inactive --enforced-world-weight hints give concrete non-contradictory flags
        buf_adv = io.StringIO()
        tmr.warn_inactive_objective_flags(
            tmr.TrainingObjectiveConfig(enforced_world_weight=3.0),
            mix_regimes=False, curriculum=False, pico2_loop=False, g02_tolerance_in=0.0,
            has_enforced_world=False, has_advisory_world=True, stream=buf_adv,
        )
        self.assertIn("--also-worlds world-ccw-line-sq-enf-align", buf_adv.getvalue())
        self.assertNotIn("--world or --also-worlds", buf_adv.getvalue())

        buf_enf = io.StringIO()
        tmr.warn_inactive_objective_flags(
            tmr.TrainingObjectiveConfig(enforced_world_weight=3.0),
            mix_regimes=False, curriculum=False, pico2_loop=False, g02_tolerance_in=0.0,
            has_enforced_world=True, has_advisory_world=False, stream=buf_enf,
        )
        self.assertIn("--also-worlds world-ccw-line-sq-adv-align", buf_enf.getvalue())

        # apply_objective_metadata emits non-default lv_penalty/worst_regime_weight/speed_bonus_scale
        # only when active, and keeps default payloads unchanged
        p_def: dict[str, object] = {}
        tmr.apply_objective_metadata(
            p_def, tmr.TrainingObjectiveConfig(),
            mix_regimes=True, curriculum=False, pico2_loop=True, g02_tolerance_in=1.0,
            has_enforced_world=True, has_advisory_world=True,
        )
        self.assertEqual(p_def, {})

        cal_obj = tmr.TrainingObjectiveConfig(
            lv_penalty=10.0, worst_regime_weight=0.7, speed_bonus_scale=0.3, enforced_world_weight=3,
        )
        p_cal: dict[str, object] = {}
        tmr.apply_objective_metadata(
            p_cal, cal_obj,
            mix_regimes=True, curriculum=False, pico2_loop=True, g02_tolerance_in=1.0,
            has_enforced_world=True, has_advisory_world=True,
        )
        self.assertEqual(p_cal["lv_penalty"], 10.0)
        self.assertEqual(p_cal["worst_regime_weight"], 0.7)
        self.assertEqual(p_cal["speed_bonus_scale"], 0.3)
        self.assertEqual(p_cal["enforced_world_weight"], 3.0)
        self.assertIs(type(p_cal["enforced_world_weight"]), float)

        # Negative metadata gating: omit lv_penalty on advisory-only and wrw/speed_bonus on single-regime
        p_adv_single: dict[str, object] = {}
        tmr.apply_objective_metadata(
            p_adv_single, cal_obj,
            mix_regimes=False, curriculum=False, pico2_loop=False, g02_tolerance_in=0.0,
            has_enforced_world=False, has_advisory_world=True,
        )
        self.assertEqual(p_adv_single, {})

    def test_v26_turn_throttle_stall_and_enforced_weight_cli_observability(self) -> None:
        from arena_sim.tools import train_modular_rl as tmr

        catalog, catalog_sha = tmr.load_catalog(CATALOG_PATH)
        cfg_sq = _make_full_robot_config(
            catalog_sha,
            chassis_id="square_10in",
            motor_id="pololu_4754_70to1",
            wheel_id="80mm_rubber",
            mechanism_id="fork_and_54mm_gate",
            track_mm=202.0,
        )
        gates = tmr.evaluate_robot_gates(cfg_sq)
        wi_adv = tmr.WorldInstance(
            catalog, "world-ccw-line-sq-adv-align", cfg_sq, gates,
            seed=0, master_seed=20261260, obstacle_preset="single_plush",
        )

        # 1. Stalled open-loop episode actually triggers stall (<200 steps) and does not dilute turn throttle
        w_stall = [0.0] * tmr.POLICY_WEIGHT_COUNT
        w_stall[tmr.OBS_LEN] = -0.8
        w_stall[2 * tmr.OBS_LEN + 1] = 0.6
        ep_160 = tmr.run_episode(
            w_stall, wi_adv, cfg_sq, max_steps=160, noise_seed_offset=42,
            rigid_walls=True, arch="linear", hidden_dim=0, sensed_mode=True, pico2_loop=False,
        )
        ep_200 = tmr.run_episode(
            w_stall, wi_adv, cfg_sq, max_steps=200, noise_seed_offset=42,
            rigid_walls=True, arch="linear", hidden_dim=0, sensed_mode=True, pico2_loop=False,
        )
        ep_250 = tmr.run_episode(
            w_stall, wi_adv, cfg_sq, max_steps=250, noise_seed_offset=42,
            rigid_walls=True, arch="linear", hidden_dim=0, sensed_mode=True, pico2_loop=False,
        )
        self.assertNotAlmostEqual(ep_160["reward"], ep_200["reward"], places=6)
        self.assertAlmostEqual(ep_200["reward"], ep_250["reward"], places=6)
        self.assertAlmostEqual(
            ep_250["mean_open_loop_turn_throttle"],
            abs(math.tanh(-0.8) * math.tanh(0.6)),
            places=6,
        )

        # 2. train_cem emits stderr WARNING when warm-start weights evaluate to negative fitness
        buf_neg = io.StringIO()
        with contextlib.redirect_stderr(buf_neg):
            tmr.train_cem(
                catalog, "world-ccw-line-sq-enf-align", cfg_sq,
                generations=1, population=2, master_seed=20261260,
                obstacle_preset="single_plush", max_steps=40, rigid_walls=True,
                train_seeds=(0,), init_weights=w_stall, init_std=0.05,
                objective=tmr.TrainingObjectiveConfig(lv_penalty=20.0),
            )
        self.assertIn("WARNING:", buf_neg.getvalue())
        self.assertIn("negative fitness", buf_neg.getvalue())

        with tempfile.TemporaryDirectory() as tmp_dir:
            tmp = pathlib.Path(tmp_dir)
            cfg_path = tmp / "sq202.json"
            cfg_path.write_text(json.dumps(cfg_sq, indent=2), encoding="utf-8")

            # 3. Single-regime open-loop CLI emits top-level mean_open_loop_turn_throttle + mean_enforced_line_violations
            out_single = tmp / "single_ol.json"
            r_single = _run_cli([
                "--config", str(cfg_path),
                "--world", "world-ccw-line-sq-adv-align",
                "--also-worlds", "world-ccw-line-sq-enf-align",
                "--obstacle-preset", "single_plush",
                "--train-seeds", "0",
                "--generations", "1",
                "--population", "4",
                "--max-steps", "25",
                "--ego-symmetric",
                "--turn-throttle-penalty", "0.05",
                "--seed", "20261260",
                "--out", str(out_single),
            ])
            self.assertEqual(r_single.returncode, 0, r_single.stderr)
            pol_single = json.loads(out_single.read_text(encoding="utf-8"))
            self.assertNotIn("by_regime", pol_single["eval_summary"])
            self.assertIn("mean_open_loop_turn_throttle", pol_single["eval_summary"])
            self.assertIn("mean_enforced_line_violations", pol_single["eval_summary"])

            # 4. End-to-end warm-start CLI proves --enforced-world-weight shifts training_curve[0].best_fitness
            #    and by_regime mean_open_loop_turn_throttle / mean_enforced_line_violations match EVAL_SEEDS exactly
            bundled_lin = ARENA_SIM_ROOT / "project" / "data" / "rl_single_plush_cem.json"
            common_enf = [
                "--config", str(cfg_path),
                "--init-policy", str(bundled_lin),
                "--init-std", "0.01",
                "--world", "world-ccw-line-sq-adv-align",
                "--also-worlds", "world-ccw-line-sq-enf-align",
                "--obstacle-preset", "single_plush",
                "--train-seeds", "0",
                "--generations", "1",
                "--population", "4",
                "--max-steps", "180",
                "--ego-symmetric",
                "--mix-regimes",
                "--lv-margin-in", "2.0",
                "--lv-penalty", "20.0",
                "--turn-throttle-penalty", "0.05",
                "--seed", "20261261",
            ]
            out_e1 = tmp / "eww1.json"
            out_e4 = tmp / "eww4.json"
            re1 = _run_cli(common_enf + ["--enforced-world-weight", "1.0", "--out", str(out_e1)])
            re4 = _run_cli(common_enf + ["--enforced-world-weight", "4.0", "--out", str(out_e4)])
            self.assertEqual(re1.returncode, 0, re1.stderr)
            self.assertEqual(re4.returncode, 0, re4.stderr)
            p_e1 = json.loads(out_e1.read_text(encoding="utf-8"))
            p_e4 = json.loads(out_e4.read_text(encoding="utf-8"))
            self.assertNotAlmostEqual(
                p_e1["training_curve"][0]["best_fitness"],
                p_e4["training_curve"][0]["best_fitness"],
                places=3,
            )
            self.assertEqual(p_e4["lv_penalty"], 20.0)
            self.assertIn("mean_enforced_line_violations", p_e4["eval_summary"])
            self.assertIn("mean_enforced_line_violations", p_e4["eval_summary"]["by_regime"]["sensed_nom"])

            # Verify exact numeric mean_open_loop_turn_throttle AND enforced-only LV mean in sensed_nom
            ev_nom_runs = [
                (
                    wid,
                    tmr.run_episode(
                        p_e4["weights"],
                        tmr.WorldInstance(
                            catalog, wid, cfg_sq, gates, seed=s,
                            master_seed=20261261 + w_i * 997, obstacle_preset="single_plush",
                        ),
                        cfg_sq, max_steps=180,
                        noise_seed_offset=20261261 + 1000 + (w_i * len(tmr.EVAL_SEEDS) + s_i),
                        rigid_walls=True, arch="linear", hidden_dim=0,
                        sensed_mode=True, pico2_loop=False, lv_penalty=20.0, turn_throttle_penalty=0.0,
                    ),
                )
                for w_i, wid in enumerate(("world-ccw-line-sq-adv-align", "world-ccw-line-sq-enf-align"))
                for s_i, s in enumerate(tmr.EVAL_SEEDS)
            ]
            self.assertAlmostEqual(
                p_e4["eval_summary"]["by_regime"]["sensed_nom"]["mean_open_loop_turn_throttle"],
                round(sum(r["mean_open_loop_turn_throttle"] for _wid, r in ev_nom_runs) / len(ev_nom_runs), 4),
                places=4,
            )
            enf_nom_lvs = [r["line_violations"] for wid, r in ev_nom_runs if wid == "world-ccw-line-sq-enf-align"]
            self.assertAlmostEqual(
                p_e4["eval_summary"]["by_regime"]["sensed_nom"]["mean_enforced_line_violations"],
                round(sum(enf_nom_lvs) / len(enf_nom_lvs), 4),
                places=4,
            )


if __name__ == "__main__":
    unittest.main()
