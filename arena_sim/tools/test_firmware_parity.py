#!/usr/bin/env python3
"""Read-only parity tests verifying arena_sim Pico 2 firmware parameter export,
byte-exact RT10 route packing, field_tables_sim_export.py, Pico 2 Flash Bundle ZIP,
asymmetric L/R motor-calibration/v1 parsing, and Virtual E02/E03 telemetry-v1.json
against read-only firmware/pico2/*, software/stockcar/*, schemas/telemetry-v1.json,
and tools/bench/fit_motor.py (never mutates firmware/, software/, schemas/, or root tools/).
"""

from __future__ import annotations

import ast
import importlib.util
import json
import math
import pathlib
import random
import re
import struct
import subprocess
import sys
import tempfile
import unittest
import zipfile


REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
PROJECT_DIR = REPO_ROOT / "arena_sim" / "project"
INSTALL_GODOT = REPO_ROOT / "arena_sim" / "tools" / "install_godot.sh"
FIRMWARE_DIR = REPO_ROOT / "firmware" / "pico2"
FIRMWARE_CONFIG_PATH = FIRMWARE_DIR / "config.py"
FIRMWARE_ROUTE_STORE_PATH = FIRMWARE_DIR / "route_store.py"
FIRMWARE_MISSION_DRIVER_PATH = FIRMWARE_DIR / "mission_driver.py"
FIRMWARE_ESTIMATOR_PATH = FIRMWARE_DIR / "estimator.py"
FIRMWARE_ESTIMATOR_V2_PATH = FIRMWARE_DIR / "estimator_v2.py"
FIRMWARE_RUNNER_CAL_PATH = FIRMWARE_DIR / "runner_cal.py"
FIRMWARE_MISSION_V2_PATH = FIRMWARE_DIR / "mission_v2.py"
FIRMWARE_GEOM_PATH = FIRMWARE_DIR / "geom.py"
FIT_MOTOR_PATH = REPO_ROOT / "tools" / "bench" / "fit_motor.py"
TELEMETRY_SCHEMA_PATH = REPO_ROOT / "tools" / "telemetry_schema.py"
TELEMETRY_JSON_SCHEMA_PATH = REPO_ROOT / "schemas" / "telemetry-v1.json"
HARDWARE_BRIDGE_GD = REPO_ROOT / "arena_sim" / "project" / "sim_core" / "hardware_bridge.gd"
CATALOG_JSON = REPO_ROOT / "arena_sim" / "project" / "data" / "arena-catalog.json"


def _resolve_godot_bin() -> str:
    out = subprocess.check_output(["bash", str(INSTALL_GODOT), "--print-bin"], text=True).strip()
    if not out or not pathlib.Path(out).is_file():
        raise RuntimeError(f"Godot binary unavailable from {INSTALL_GODOT}: {out!r}")
    return out


def _load_module(name: str, path: pathlib.Path):
    spec = importlib.util.spec_from_file_location(name, path)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _load_firmware_config():
    return _load_module("pico2_config_readonly", FIRMWARE_CONFIG_PATH)


def _load_fit_motor():
    return _load_module("fit_motor_readonly", FIT_MOTOR_PATH)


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


class TestLiveFirmwareParity(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls._tmp = tempfile.TemporaryDirectory(prefix="arena_sim_fw_parity_")
        cls.tmp_dir = pathlib.Path(cls._tmp.name)
        cls.custom_rt_path = cls.tmp_dir / "custom_route.rt"
        cls.field_tables_path = cls.tmp_dir / "field_tables_sim_export.py"
        cls.config_nom_path = cls.tmp_dir / "config_sim_export.py"
        cls.config_asym_path = cls.tmp_dir / "config_lr_asym.py"
        cls.flash_zip_path = cls.tmp_dir / "pico2_flash_bundle.zip"
        cls.fab_zip_path = cls.tmp_dir / "fab_pack_preserved.zip"
        cls.lr_parse_json_path = cls.tmp_dir / "lr_parse_results.json"
        cls.e02_nom_path = cls.tmp_dir / "e02_nominal.jsonl"
        cls.e03_str_path = cls.tmp_dir / "e03_straight.jsonl"
        cls.e03_spn_path = cls.tmp_dir / "e03_spin.jsonl"
        cls.e03_comb_path = cls.tmp_dir / "e03_combined.jsonl"
        cls.e02_asym_path = cls.tmp_dir / "e02_asym.jsonl"
        cls.e02_in_app_fit_path = cls.tmp_dir / "e02_in_app_fit.json"
        cls.config_persisted_lr_path = cls.tmp_dir / "config_persisted_lr.py"
        cls.rt_slow_cfg_path = cls.tmp_dir / "route_slow_cfg.rt"
        cls.rt_fast_cfg_path = cls.tmp_dir / "route_fast_cfg.rt"
        cls.bench_summary_path = cls.tmp_dir / "bench_summary.json"
        cls.pico2_loop_parity_path = cls.tmp_dir / "pico2_loop_parity.json"
        cls.ekf_v2_parity_path = cls.tmp_dir / "ekf_v2_parity.json"
        cls.flash_extract_dir = cls.tmp_dir / "flash_extracted"

        dump_script = cls.tmp_dir / "dump_fw_parity.gd"
        dump_script.write_text(
            f"""extends SceneTree
func _init() -> void:
\tvar cat := ArenaCatalog.load_default()
\tvar w := RulesetWorld.build(cat, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100, "single_plush")
\tvar cfg := RobotConfig.default_config(cat)
\tcfg.apply_patch({{"chassis_id": "square_10in", "track_mm": 202.0}})
\tvar lay := ArenaLayoutModel.from_world(w)
\tvar mc := MissionController.new()
\tmc.reset(w, cfg, lay, {{"controller_mode": "classical", "contact_aware_lanes": false, "pit_align_entry": false, "catalog": cat}})

\tvar custom_pts := PackedVector2Array([Vector2(10.0, 10.0), Vector2(30.0, 10.0), Vector2(30.0, 25.0)])
\tvar rt_bytes := HardwareBridge.build_rt10_route_bytes(custom_pts, 0.5, 11.0)
\tvar f_rt := FileAccess.open("{cls.custom_rt_path.as_posix()}", FileAccess.WRITE)
\tf_rt.store_buffer(rt_bytes)
\tf_rt.close()

\tvar ft_py := HardwareBridge.format_pico2_field_tables_py(w, cfg)
\tvar f_ft := FileAccess.open("{cls.field_tables_path.as_posix()}", FileAccess.WRITE)
\tf_ft.store_string(ft_py)
\tf_ft.close()

\tvar cfg_py := HardwareBridge.format_pico2_config_py(cfg, "nominal", cat.get_catalog_sha256())
\tvar f_cn := FileAccess.open("{cls.config_nom_path.as_posix()}", FileAccess.WRITE)
\tf_cn.store_string(cfg_py)
\tf_cn.close()

\tvar flash_zip := HardwareBridge.build_pico2_flash_bundle_zip_bytes(w, cfg, mc, "nominal", cat.get_catalog_sha256())
\tvar f_fz := FileAccess.open("{cls.flash_zip_path.as_posix()}", FileAccess.WRITE)
\tf_fz.store_buffer(flash_zip)
\tf_fz.close()

\tvar fab_zip := HardwareBridge.build_fabrication_zip_bytes(cfg, "nominal", cat.get_catalog_sha256())
\tvar f_fab := FileAccess.open("{cls.fab_zip_path.as_posix()}", FileAccess.WRITE)
\tf_fab.store_buffer(fab_zip)
\tf_fab.close()

\tvar single_json := JSON.stringify({{
\t\t"schema": "motor-calibration/v1",
\t\t"side": "left",
\t\t"k_rpm_per_duty": 162.5,
\t\t"deadband_duty": 0.042,
\t\t"tau_s": 0.038,
\t\t"rms_residual_rpm": 1.15,
\t\t"bus_voltage_v": 11.7
\t}})
\tvar paired_arr_json := JSON.stringify([
\t\t{{"schema": "motor-calibration/v1", "side": "left", "k_rpm_per_duty": 168.0, "deadband_duty": 0.04, "tau_s": 0.035, "rms_residual_rpm": 1.1}},
\t\t{{"schema": "motor-calibration/v1", "side": "right", "k_rpm_per_duty": 132.0, "deadband_duty": 0.08, "tau_s": 0.075, "rms_residual_rpm": 1.8}}
\t])
\tvar paired_dict_json := JSON.stringify({{
\t\t"schema": "motor-calibration/v1",
\t\t"left": {{"k_rpm_per_duty": 164.0, "deadband_duty": 0.03, "tau_s": 0.04, "rms_residual_rpm": 0.9}},
\t\t"right": {{"k_rpm_per_duty": 138.0, "deadband_duty": 0.07, "tau_s": 0.065, "rms_residual_rpm": 1.4}}
\t}})
\tvar caliper_paired_json := JSON.stringify({{
\t\t"schema": "caliper-bench/1",
\t\t"robot": {{"track_mm": 204.0}},
\t\t"motor_calibration": {{
\t\t\t"left": {{"k_rpm_per_duty": 160.0, "deadband_duty": 0.035, "tau_s": 0.042, "rms_residual_rpm": 1.0}},
\t\t\t"right": {{"k_rpm_per_duty": 140.0, "deadband_duty": 0.065, "tau_s": 0.068, "rms_residual_rpm": 1.5}}
\t\t}}
\t}})
\tvar bad_json := JSON.stringify({{"schema": "motor-calibration/v1", "k_rpm_per_duty": 99999.0}})

\tvar p_single := HardwareBridge.parse_caliper_or_bench_json(single_json, cfg)
\tvar p_arr := HardwareBridge.parse_caliper_or_bench_json(paired_arr_json, cfg)
\tvar p_dict := HardwareBridge.parse_caliper_or_bench_json(paired_dict_json, cfg)
\tvar p_cal := HardwareBridge.parse_caliper_or_bench_json(caliper_paired_json, cfg)
\tvar p_bad := HardwareBridge.parse_caliper_or_bench_json(bad_json, cfg)

\tvar cfg_asym_py := HardwareBridge.format_pico2_config_py(cfg, "nominal", cat.get_catalog_sha256(), p_arr.get("motor_calibration", {{}}))
\tvar f_ca := FileAccess.open("{cls.config_asym_path.as_posix()}", FileAccess.WRITE)
\tf_ca.store_string(cfg_asym_py)
\tf_ca.close()

\tvar f_lr := FileAccess.open("{cls.lr_parse_json_path.as_posix()}", FileAccess.WRITE)
\tf_lr.store_string(JSON.stringify({{
\t\t"single": p_single,
\t\t"paired_array": p_arr,
\t\t"paired_dict": p_dict,
\t\t"caliper_paired": p_cal,
\t\t"invalid": p_bad
\t}}, "  "))
\tf_lr.close()

\tvar bench_nom := HardwareBridge.run_virtual_e02_e03_bench(cfg)
\tvar f_e02n := FileAccess.open("{cls.e02_nom_path.as_posix()}", FileAccess.WRITE)
\tf_e02n.store_string(str(bench_nom.get("e02_jsonl", "")))
\tf_e02n.close()
\tvar f_e03s := FileAccess.open("{cls.e03_str_path.as_posix()}", FileAccess.WRITE)
\tf_e03s.store_string(str(bench_nom.get("e03_straight_jsonl", "")))
\tf_e03s.close()
\tvar f_e03p := FileAccess.open("{cls.e03_spn_path.as_posix()}", FileAccess.WRITE)
\tf_e03p.store_string(str(bench_nom.get("e03_spin_jsonl", "")))
\tf_e03p.close()
\tvar f_e03c := FileAccess.open("{cls.e03_comb_path.as_posix()}", FileAccess.WRITE)
\tf_e03c.store_string(str(bench_nom.get("e03_jsonl", "")))
\tf_e03c.close()

\tvar bench_asym := HardwareBridge.run_virtual_e02_e03_bench(cfg, {{"motor_calibration": p_arr.get("motor_calibration", {{}})}})
\tvar f_e02a := FileAccess.open("{cls.e02_asym_path.as_posix()}", FileAccess.WRITE)
\tf_e02a.store_string(str(bench_asym.get("e02_jsonl", "")))
\tf_e02a.close()

\tvar in_app_fit := HardwareBridge.fit_motor_calibration_from_jsonl(str(bench_asym.get("e02_jsonl", "")))
\tvar f_iaf := FileAccess.open("{cls.e02_in_app_fit_path.as_posix()}", FileAccess.WRITE)
\tf_iaf.store_string(JSON.stringify(in_app_fit, "  "))
\tf_iaf.close()

\t# Verify persisted asymmetric L/R calibration on RobotConfig exports automatically without extra motor_cal arg
\tvar cfg_lr := cfg.clone()
\tcfg_lr.apply_patch({{
\t\t"motor_id": "custom",
\t\t"k_rpm_per_duty_l": 166.0,
\t\t"k_rpm_per_duty_r": 134.0,
\t\t"deadband_duty_l": 0.036,
\t\t"deadband_duty_r": 0.072,
\t\t"tau_s_l": 0.034,
\t\t"tau_s_r": 0.071,
\t}})
\tvar f_cpl := FileAccess.open("{cls.config_persisted_lr_path.as_posix()}", FileAccess.WRITE)
\tf_cpl.store_string(HardwareBridge.format_pico2_config_py(cfg_lr, "nominal", cat.get_catalog_sha256()))
\tf_cpl.close()

\t# Verify RobotConfig-aware RT10 route packing scales speed profile with motor/wheel/surface_mu
\tvar cfg_slow := cfg.clone()
\tcfg_slow.apply_patch({{"motor_id": "high_torque_100to1", "wheel_id": "60mm_high_grip", "surface_mu": 0.25}})
\tvar cfg_fast := cfg.clone()
\tcfg_fast.apply_patch({{"motor_id": "high_speed_50to1", "wheel_id": "90mm_wide", "surface_mu": 0.60}})
\tvar turn_pts := PackedVector2Array([Vector2(44.0, 12.0), Vector2(78.0, 12.0), Vector2(86.0, 24.0), Vector2(78.0, 36.0), Vector2(44.0, 36.0)])
\tvar f_rs := FileAccess.open("{cls.rt_slow_cfg_path.as_posix()}", FileAccess.WRITE)
\tf_rs.store_buffer(HardwareBridge.build_rt10_route_bytes(turn_pts, 0.5, 24.0, cfg_slow))
\tf_rs.close()
\tvar f_rf := FileAccess.open("{cls.rt_fast_cfg_path.as_posix()}", FileAccess.WRITE)
\tf_rf.store_buffer(HardwareBridge.build_rt10_route_bytes(turn_pts, 0.5, 24.0, cfg_fast))
\tf_rf.close()

\tvar f_sum := FileAccess.open("{cls.bench_summary_path.as_posix()}", FileAccess.WRITE)
\tf_sum.store_string(JSON.stringify({{
\t\t"nom": {{
\t\t\t"e02_record_count": bench_nom.get("e02_record_count", 0),
\t\t\t"e03_record_count": bench_nom.get("e03_record_count", 0),
\t\t\t"e03_straight_distance_m": bench_nom.get("e03_straight_distance_m", 0.0),
\t\t\t"e03_straight_yaw_deg": bench_nom.get("e03_straight_yaw_deg", 0.0),
\t\t\t"e03_spin_yaw_deg": bench_nom.get("e03_spin_yaw_deg", 0.0),
\t\t\t"energy_mwh": bench_nom.get("energy_mwh", 0.0),
\t\t\t"thermal_delta_t_c": bench_nom.get("thermal_delta_t_c", 0.0)
\t\t}},
\t\t"asym": {{
\t\t\t"e02_record_count": bench_asym.get("e02_record_count", 0)
\t\t}}
\t}}, "  "))
\tf_sum.close()

\t# Track 3C live Godot <-> MicroPython parity traces:
\t# 1) MissionController._step_pico2_firmware_loop() on nominal & asymmetric persisted L/R configs
\tvar loop_traces := {{}}
\tfor label_cfg in [["nominal", cfg], ["asym_lr", cfg_lr]]:
\t\tvar l_name: String = label_cfg[0]
\t\tvar l_cfg: RobotConfig = label_cfg[1]
\t\tvar mc_p := MissionController.new()
\t\tmc_p.reset(w, l_cfg, lay, {{"controller_mode": "classical", "pico2_firmware_loop_enabled": true, "catalog": cat}})
\t\tvar v_max_m := mc_p._v_max_in_s * RobotConfig.IN_TO_M
\t\tvar w_max_r := mc_p._w_max_rad_s
\t\tvar steps_arr: Array = []
\t\tfor ti in range(40):
\t\t\tvar req_v := 0.24 if ti < 25 else 0.12
\t\t\tvar req_w := 0.0 if ti < 10 else 0.55
\t\t\tvar v_cmd := clampf(req_v / maxf(1e-6, v_max_m), -1.0, 1.0)
\t\t\tvar w_cmd := clampf(req_w / maxf(1e-6, w_max_r), -1.0, 1.0)
\t\t\tvar dc_l := float(int(ti / 4))
\t\t\tvar dc_r := float(int((ti + 2) / 4))
\t\t\tmc_p._step_pico2_firmware_loop(v_cmd, w_cmd, 0.0, 0.0, 0.005, Vector2(dc_l, dc_r))
\t\t\tsteps_arr.append({{
\t\t\t\t"req_v_m_s": v_cmd * v_max_m,
\t\t\t\t"req_w_rad_s": w_cmd * w_max_r,
\t\t\t\t"dc_l": int(dc_l),
\t\t\t\t"dc_r": int(dc_r),
\t\t\t\t"target_rpm_l": mc_p._pico2_last_target_rpm_l,
\t\t\t\t"target_rpm_r": mc_p._pico2_last_target_rpm_r,
\t\t\t\t"duty_l": mc_p._pico2_last_duty_l,
\t\t\t\t"duty_r": mc_p._pico2_last_duty_r,
\t\t\t}})
\t\tloop_traces[l_name] = steps_arr
\tvar f_plp := FileAccess.open("{cls.pico2_loop_parity_path.as_posix()}", FileAccess.WRITE)
\tf_plp.store_string(JSON.stringify(loop_traces, "  "))
\tf_plp.close()

\t# 2) EkfEstimator analytic Jacobians, Joseph covariance, stillness, contact inflation, FOV cone & heading immunity
\tvar ekf_gd := EkfEstimator.new()
\tvar start_p := Vector3(25.0, 39.0, 0.0)
\tekf_gd.init_pose(start_p)
\tvar wall_rays := SensorSuite.get_ekf_wall_rays(cfg.chassis_length_in, cfg.chassis_width_in, cfg.chassis_shape)
\tvar refl_offs := SensorSuite.get_reflectance_offsets(cfg.chassis_length_in, cfg.chassis_width_in, cfg.chassis_shape)
\tvar band_rings := SensorSuite.band_rings_from_catalog(cat)
\tvar band_outer: PackedVector2Array = band_rings.get("outer", PackedVector2Array())
\tvar band_inner: PackedVector2Array = band_rings.get("inner", PackedVector2Array())
\tvar prev_white := SensorSuite.reflectance_read(start_p, band_outer, band_inner, cfg.chassis_length_in, cfg.chassis_width_in, cfg.chassis_shape)
\tvar tp := start_p
\tvar ekf_dt := 0.05
\tvar per_c := TAU * ekf_gd.wheel_radius_in / float(ekf_gd.counts_per_rev)
\tvar ekf_trace: Array = []
\tfor si in range(95):
\t\tvar is_still := (si == 5 or si == 6)
\t\tvar v_in := 0.0 if is_still else 12.0
\t\tvar w_rad := 0.0 if (is_still or si < 40) else -0.25
\t\tvar gyro_meas := w_rad + 0.015
\t\tvar enc_cnt := (v_in * ekf_dt) / per_c
\t\ttp = Vector3(
\t\t\ttp.x + v_in * cos(tp.z + 0.5 * w_rad * ekf_dt) * ekf_dt,
\t\t\ttp.y + v_in * sin(tp.z + 0.5 * w_rad * ekf_dt) * ekf_dt,
\t\t\tSensorSuite.wrap_angle(tp.z + w_rad * ekf_dt)
\t\t)
\t\tekf_gd.predict(Vector2(enc_cnt, enc_cnt), gyro_meas, ekf_dt)
\t\tvar did_inflate := (si == 20)
\t\tif did_inflate:
\t\t\tekf_gd.inflate_contact_uncertainty(ekf_dt)
\t\tif is_still:
\t\t\tekf_gd.update_stillness(gyro_meas)
\t\tvar suppress_h := (si >= 20 and si <= 28)
\t\tvar use_cone := (si >= 30 and si <= 38)
\t\tvar ray_meas: Array = []
\t\tfor ri in range(wall_rays.size()):
\t\t\tvar wr: Dictionary = wall_rays[ri]
\t\t\tvar ol := Vector2(float(wr["forward_in"]), float(wr["lateral_in"]))
\t\t\tvar al := float(wr["angle_rad"])
\t\t\tvar wo := SensorSuite.to_world(tp, ol)
\t\t\tvar md := ekf_gd._ray_cast_barriers_fast(wo, tp.z + al, w.barriers_in, SensorSuite.MAX_RANGE_IN)
\t\t\tif md >= 0.0:
\t\t\t\tvar ok_r := ekf_gd.update_range_wall(
\t\t\t\t\tol, al, md, w.barriers_in, EkfEstimator.TOF_RANGE_NOISE_IN, EkfEstimator.TOF_GATE_SIGMA,
\t\t\t\t\tSensorSuite.MAX_RANGE_IN, 20.0 if use_cone else 0.0, 5 if use_cone else 1, 400.0, suppress_h
\t\t\t\t)
\t\t\t\tray_meas.append({{"ri": ri, "meas": md, "ok": ok_r}})
\t\tvar cur_white := SensorSuite.reflectance_read(tp, band_outer, band_inner, cfg.chassis_length_in, cfg.chassis_width_in, cfg.chassis_shape)
\t\tvar line_evs: Array = []
\t\tfor ki in range(cur_white.size()):
\t\t\tif cur_white[ki] != prev_white[ki]:
\t\t\t\tvar ok_l := ekf_gd.update_line_crossing(refl_offs[ki], cur_white[ki], band_outer, band_inner, 1.0, suppress_h)
\t\t\t\tline_evs.append({{"k": ki, "white": cur_white[ki], "ok": ok_l}})
\t\tprev_white = cur_white
\t\tvar ep := ekf_gd.get_pose_in()
\t\tekf_trace.append({{
\t\t\t"si": si,
\t\t\t"enc": enc_cnt,
\t\t\t"gyro": gyro_meas,
\t\t\t"is_still": is_still,
\t\t\t"inflate": did_inflate,
\t\t\t"suppress_h": suppress_h,
\t\t\t"use_cone": use_cone,
\t\t\t"rays": ray_meas,
\t\t\t"lines": line_evs,
\t\t\t"pose": [ep.x, ep.y, ep.z],
\t\t\t"bias": ekf_gd.get_gyro_bias_rad_s(),
\t\t\t"cov_xy_trace": ekf_gd.get_covariance_xy_trace(),
\t\t\t"counts": [ekf_gd.range_updates, ekf_gd.range_rejected, ekf_gd.line_updates, ekf_gd.line_skipped, ekf_gd.bias_updates],
\t\t}})
\tvar f_ekf := FileAccess.open("{cls.ekf_v2_parity_path.as_posix()}", FileAccess.WRITE)
\tf_ekf.store_string(JSON.stringify({{"start": [start_p.x, start_p.y, start_p.z], "dt": ekf_dt, "steps": ekf_trace}}, "  "))
\tf_ekf.close()
\tquit(0)
""",
            encoding="utf-8",
        )
        godot_bin = _resolve_godot_bin()
        proc = subprocess.run(
            [godot_bin, "--headless", "--path", str(PROJECT_DIR), "--script", str(dump_script)],
            capture_output=True,
            text=True,
            timeout=90,
        )
        if proc.returncode != 0 or "SCRIPT ERROR:" in proc.stderr:
            raise RuntimeError(f"Godot firmware parity dump failed (rc={proc.returncode}):\n{proc.stdout}\n{proc.stderr}")

        cls.flash_extract_dir.mkdir(parents=True, exist_ok=True)
        with zipfile.ZipFile(cls.flash_zip_path, "r") as zf:
            zf.extractall(cls.flash_extract_dir)

    @classmethod
    def tearDownClass(cls) -> None:
        cls._tmp.cleanup()

    def test_pico2_flash_bundle_zip_contents_and_9_file_fab_preserved(self) -> None:
        expected_fab = {
            "deck.stl",
            "rear_caster_riser.stl",
            "scoop_mount_bracket.stl",
            "deck_drill_template.svg",
            "pico2_wiring_pinout.svg",
            "deck_2d.dxf",
            "compact_deck_fit_report.json",
            "config_sim_export.py",
            "pico2_bench_checklist.md",
        }
        with zipfile.ZipFile(self.fab_zip_path, "r") as zf:
            self.assertIsNone(zf.testzip())
            self.assertEqual(set(zf.namelist()), expected_fab)

        expected_flash = {
            "routes/enter.rt",
            "routes/lap.rt",
            "routes/to_pit_1.rt",
            "routes/to_pit_2.rt",
            "routes/to_pit_3.rt",
            "routes/exit_pit_1.rt",
            "routes/exit_pit_2.rt",
            "routes/exit_pit_3.rt",
            "field_tables_sim_export.py",
            "config_sim_export.py",
        }
        with zipfile.ZipFile(self.flash_zip_path, "r") as zf:
            self.assertIsNone(zf.testzip())
            self.assertEqual(set(zf.namelist()), expected_flash)

    def test_rt10_routes_load_with_firmware_route_store(self) -> None:
        rs = _load_module("pico2_route_store_readonly", FIRMWARE_ROUTE_STORE_PATH)
        rt_paths = [self.custom_rt_path] + sorted((self.flash_extract_dir / "routes").glob("*.rt"))
        self.assertGreaterEqual(len(rt_paths), 9)
        for p in rt_paths:
            raw = p.read_bytes()
            self.assertTrue(raw.startswith(b"RT10"), f"{p.name} missing RT10 magic")
            count, step_in = struct.unpack_from("<If", raw, 4)
            self.assertGreater(count, 2, f"{p.name} count too small")
            self.assertGreater(step_in, 0.05)
            self.assertEqual(len(raw), 12 + 20 * count, f"{p.name} byte size != 12 + 20 * count")

            table = rs.load(str(p))
            self.assertAlmostEqual(table["step_in"], step_in, places=5)
            for col in rs.COLUMNS:
                self.assertEqual(len(table[col]), count, f"{p.name} column {col} length mismatch")
                self.assertTrue(all(math.isfinite(float(v)) for v in table[col]), f"{p.name} {col} non-finite")
            self.assertGreater(max(table["speed"]), 3.0, f"{p.name} expected positive cruise speed")

    def test_field_tables_sim_export_runs_in_firmware_estimator(self) -> None:
        ft_src = self.field_tables_path.read_text(encoding="utf-8")
        ast.parse(ft_src)
        ft_mod = _load_module("field_tables_sim_export_test", self.field_tables_path)

        required_11 = (
            "COUNTS_PER_REV",
            "WHEEL_RADIUS_IN",
            "TOF_MAX_IN",
            "GYRO_NOISE_RAD_S",
            "LINE_NOISE_IN",
            "SHALLOWEST_CROSSING",
            "REFLECTANCE_OFFSETS",
            "TOF_SENSORS",
            "BARRIERS",
            "BAND_OUTER",
            "BAND_INNER",
        )
        for name in required_11:
            self.assertTrue(hasattr(ft_mod, name), f"field_tables_sim_export.py missing {name}")
        for extra in ("BOX_GOALS", "TAG_POSE_IN", "DIVIDER_RECT"):
            self.assertTrue(hasattr(ft_mod, extra), f"field_tables_sim_export.py missing {extra}")

        self.assertEqual(ft_mod.COUNTS_PER_REV, 1120)
        self.assertAlmostEqual(ft_mod.WHEEL_RADIUS_IN, 40.0 / 25.4, places=6)
        self.assertEqual(len(ft_mod.REFLECTANCE_OFFSETS), 8)
        self.assertEqual(len(ft_mod.TOF_SENSORS), 4)
        self.assertEqual(len(ft_mod.BARRIERS), 6)
        self.assertEqual(set(ft_mod.BOX_GOALS.keys()), {1, 2, 3})

        # Import firmware/pico2/estimator.py using exported field_tables_sim_export.py directly
        saved_modules = {k: sys.modules.get(k) for k in ("field_tables", "geom", "estimator_sim_test")}
        saved_path = list(sys.path)
        try:
            sys.path.insert(0, str(REPO_ROOT / "software"))
            sys.modules["field_tables"] = ft_mod
            geom_mod = _load_module("geom", FIRMWARE_GEOM_PATH)
            sys.modules["geom"] = geom_mod
            est_mod = _load_module("estimator_sim_test", FIRMWARE_ESTIMATOR_PATH)

            from stockcar.field import Field  # noqa: E402
            from stockcar.sensors import Band as HostBand, SensorSuite as HostSensors  # noqa: E402

            field = Field()
            suite = HostSensors(random.Random(17), field, field.barriers(), [])
            est = est_mod.EstimatorBoard((25.0, 39.0, 0.0))
            x, y, th = 25.0, 39.0, 0.0
            dt = 0.05
            for i in range(240):
                w = 0.0 if i < 60 else -0.25
                meas = suite.measure((x, y, th), 12.0, w, dt)
                est.predict(meas["encoder_delta"], meas["gyro"], dt)
                est.correct(meas)
                th_mid = th + 0.5 * w * dt
                x += 12.0 * math.cos(th_mid) * dt
                y += 12.0 * math.sin(th_mid) * dt
                th = (th + w * dt) % (2.0 * math.pi)
            px, py, pth = est.pose()
            self.assertTrue(all(math.isfinite(v) for v in (px, py, pth)))
            self.assertGreater(est.range_updates, 20)
            self.assertGreater(est.line_updates, 0)
            self.assertLess(math.hypot(px - x, py - y), 1.0)
            _ = HostBand(field)
        finally:
            sys.path[:] = saved_path
            for k, old in saved_modules.items():
                if old is None:
                    sys.modules.pop(k, None)
                else:
                    sys.modules[k] = old

    def test_mission_driver_executes_exported_flash_bundle_routes(self) -> None:
        rs = _load_module("pico2_route_store_driver_test", FIRMWARE_ROUTE_STORE_PATH)
        md_mod = _load_module("pico2_mission_driver_test", FIRMWARE_MISSION_DRIVER_PATH)
        routes_dir = self.flash_extract_dir / "routes"

        saved_path = list(sys.path)
        try:
            sys.path.insert(0, str(REPO_ROOT / "software"))
            from stockcar.supervisor import Supervisor  # noqa: E402
            from stockcar.tracker import Tracker  # noqa: E402

            def load_route(name: str):
                return rs.load(str(routes_dir / f"{name}.rt"))

            enter = load_route("enter")
            lap = load_route("lap")
            in_to_m = 0.0254
            lap_len_m = (len(lap["x"]) - 1) * lap["step_in"] * in_to_m
            sup = Supervisor("aggressive", lap_length_m=lap_len_m, stop_at_s=178.0, pit_after_lap=2)
            drv = md_mod.MissionDriver(sup, load_route, Tracker, "lap", in_box=lambda pose, box: True)

            pose = [float(enter["x"][0]), float(enter["y"][0]), float(enter["heading"][0])]
            odo_m = 0.0
            dt = 0.05
            t_s = 0.0
            exchange_t0 = None
            loaded_legs = set()

            for step_i in range(3200):
                t_s = step_i * dt
                obs = {"flag_up": t_s >= 0.7, "tag_id": 2}
                if drv.out is not None and drv.out["state"] == "EXCHANGE":
                    if exchange_t0 is None:
                        exchange_t0 = t_s
                    if t_s - exchange_t0 >= 8.0:
                        obs["exchange_done"] = True
                        exchange_t0 = None
                spd, rate = drv.step(t_s, tuple(pose), odo_m, obs)
                if drv.leg is not None:
                    loaded_legs.add(drv.leg)
                self.assertTrue(math.isfinite(spd) and math.isfinite(rate))
                if drv.out["state"] in ("DONE", "STOPPED"):
                    break
                th_mid = pose[2] + 0.5 * rate * dt
                pose[0] += spd * math.cos(th_mid) * dt
                pose[1] += spd * math.sin(th_mid) * dt
                pose[2] = (pose[2] + rate * dt + math.pi) % (2.0 * math.pi) - math.pi
                odo_m += abs(spd) * dt

            self.assertEqual(drv.out["state"], "DONE", f"MissionDriver ended in {drv.out}")
            self.assertEqual(drv.out["laps"], 3)
            self.assertEqual(loaded_legs, {"enter", "lap", "to_pit_2", "exit_pit_2"})
        finally:
            sys.path[:] = saved_path

    def test_asymmetric_lr_motor_calibration_parsing_and_config_export(self) -> None:
        parsed = json.loads(self.lr_parse_json_path.read_text(encoding="utf-8"))

        self.assertTrue(parsed["single"]["ok"])
        self.assertEqual(parsed["single"]["motor_calibration"]["sides"]["left"]["k_rpm_per_duty"], 162.5)
        self.assertAlmostEqual(parsed["single"]["motor_calibration"]["tau_s_l"], 0.038, places=4)
        self.assertAlmostEqual(parsed["single"]["motor_calibration"]["rms_residual_rpm_l"], 1.15, places=3)

        for key in ("paired_array", "paired_dict", "caliper_paired"):
            res = parsed[key]
            self.assertTrue(res["ok"], f"{key} failed: {res}")
            mc = res["motor_calibration"]
            self.assertTrue(mc["paired"])
            self.assertGreater(mc["k_rpm_per_duty_l"], mc["k_rpm_per_duty_r"])
            self.assertGreater(mc["deadband_duty_r"], mc["deadband_duty_l"])
            self.assertGreater(mc["tau_s_r"], mc["tau_s_l"])
            self.assertGreater(mc["rms_residual_rpm_r"], mc["rms_residual_rpm_l"])
            self.assertIn("motor_no_load_rpm", res["robot_patch"])
            self.assertNotIn("k_rpm_per_duty_l", res["robot_patch"])

        self.assertFalse(parsed["invalid"]["ok"])

        cfg_asym_src = self.config_asym_path.read_text(encoding="utf-8")
        ast.parse(cfg_asym_src)
        asym_mod = _load_module("config_lr_asym_test", self.config_asym_path)
        self.assertAlmostEqual(asym_mod.LEFT_K_RPM_PER_DUTY, 168.0, places=3)
        self.assertAlmostEqual(asym_mod.RIGHT_K_RPM_PER_DUTY, 132.0, places=3)
        self.assertAlmostEqual(asym_mod.LEFT_DEADBAND_DUTY, 0.04, places=4)
        self.assertAlmostEqual(asym_mod.RIGHT_DEADBAND_DUTY, 0.08, places=4)
        self.assertAlmostEqual(asym_mod.LEFT_TAU_S, 0.035, places=4)
        self.assertAlmostEqual(asym_mod.RIGHT_TAU_S, 0.075, places=4)
        self.assertAlmostEqual(asym_mod.LEFT_RMS_RESIDUAL_RPM, 1.1, places=3)
        self.assertAlmostEqual(asym_mod.RIGHT_RMS_RESIDUAL_RPM, 1.8, places=3)

    def test_virtual_e02_e03_telemetry_schema_and_fit_motor_roundtrip(self) -> None:
        t_schema_mod = _load_module("telemetry_schema_readonly", TELEMETRY_SCHEMA_PATH)
        fit_mod = _load_fit_motor()
        json_schema = json.loads(TELEMETRY_JSON_SCHEMA_PATH.read_text(encoding="utf-8"))
        required_keys = set(json_schema["required"])
        self.assertFalse(json_schema.get("additionalProperties", True))

        for path, expected_mode in (
            (self.e02_nom_path, "BENCH"),
            (self.e02_asym_path, "BENCH"),
            (self.e03_str_path, "DRIVE"),
            (self.e03_spn_path, "DRIVE"),
            (self.e03_comb_path, "DRIVE"),
        ):
            lines = [ln for ln in path.read_text(encoding="utf-8").splitlines() if ln.strip()]
            self.assertGreater(len(lines), 10, f"{path.name} too short")
            problems = t_schema_mod.validate_lines(lines)
            self.assertEqual(problems, [], f"{path.name} schema problems: {problems[:5]}")
            prev_seq = -1
            prev_t = -1
            for ln in lines:
                rec = json.loads(ln)
                self.assertEqual(set(rec.keys()), required_keys)
                self.assertEqual(rec["mode"], expected_mode)
                self.assertGreater(rec["seq"], prev_seq)
                self.assertGreaterEqual(rec["t_ms"], prev_t)
                prev_seq = rec["seq"]
                prev_t = rec["t_ms"]

        # Fit nominal E02 through fit_motor.py (both in-process and CLI)
        nom_records = fit_mod.load([str(self.e02_nom_path)])
        segs_l = fit_mod.segments(nom_records, "left")
        self.assertGreaterEqual(len(segs_l), 2)
        self.assertTrue(all(len(s["records"]) >= 4 for s in segs_l))
        fit_nom_l = fit_mod.fit(nom_records, "left")
        fit_nom_r = fit_mod.fit(nom_records, "right")
        self.assertGreater(fit_nom_l["k_rpm_per_duty"], 100.0)
        self.assertGreater(fit_nom_r["k_rpm_per_duty"], 100.0)
        self.assertIsNotNone(fit_nom_l["tau_s"])
        self.assertGreater(fit_nom_l["tau_s"], 0.0)

        cli_out = self.tmp_dir / "fit_cli_left.json"
        cli_proc = subprocess.run(
            [sys.executable, "-I", str(FIT_MOTOR_PATH), "--side", "left", "--output", str(cli_out), str(self.e02_nom_path)],
            capture_output=True,
            text=True,
            timeout=30,
        )
        self.assertEqual(cli_proc.returncode, 0, f"fit_motor.py CLI failed:\n{cli_proc.stdout}\n{cli_proc.stderr}")
        cli_payload = json.loads(cli_out.read_text(encoding="utf-8"))
        self.assertEqual(cli_payload["schema"], "motor-calibration/v1")

        # Asymmetric L/R E02 -> fit_motor.py preserves L/R differences
        asym_records = fit_mod.load([str(self.e02_asym_path)])
        fit_asym_l = fit_mod.fit(asym_records, "left")
        fit_asym_r = fit_mod.fit(asym_records, "right")
        self.assertGreater(fit_asym_l["k_rpm_per_duty"], fit_asym_r["k_rpm_per_duty"] + 15.0)
        self.assertGreater(fit_asym_r["deadband_duty"], fit_asym_l["deadband_duty"] + 0.015)

        summary = json.loads(self.bench_summary_path.read_text(encoding="utf-8"))["nom"]
        self.assertAlmostEqual(summary["e03_straight_distance_m"], 1.0, delta=0.15)
        self.assertAlmostEqual(summary["e03_straight_yaw_deg"], 0.0, delta=5.0)
        self.assertAlmostEqual(summary["e03_spin_yaw_deg"], 360.0, delta=35.0)
        self.assertGreater(summary["energy_mwh"], 0.0)

    def test_wave4_in_app_fit_motor_parity_persisted_lr_and_cfg_aware_rt10(self) -> None:
        fit_mod = _load_fit_motor()
        asym_records = fit_mod.load([str(self.e02_asym_path)])
        ref_l = fit_mod.fit(asym_records, "left")
        ref_r = fit_mod.fit(asym_records, "right")

        in_app = json.loads(self.e02_in_app_fit_path.read_text(encoding="utf-8"))
        self.assertTrue(in_app["ok"], f"In-app E02 fit failed: {in_app}")
        self.assertAlmostEqual(in_app["left"]["k_rpm_per_duty"], ref_l["k_rpm_per_duty"], places=2)
        self.assertAlmostEqual(in_app["right"]["k_rpm_per_duty"], ref_r["k_rpm_per_duty"], places=2)
        self.assertAlmostEqual(in_app["left"]["deadband_duty"], ref_l["deadband_duty"], places=3)
        self.assertAlmostEqual(in_app["right"]["deadband_duty"], ref_r["deadband_duty"], places=3)
        self.assertAlmostEqual(in_app["left"]["rms_residual_rpm"], ref_l["rms_residual_rpm"], places=2)
        self.assertAlmostEqual(in_app["right"]["rms_residual_rpm"], ref_r["rms_residual_rpm"], places=2)
        if ref_l["tau_s"] is not None:
            self.assertAlmostEqual(in_app["left"]["tau_s"], ref_l["tau_s"], places=3)
        if ref_r["tau_s"] is not None:
            self.assertAlmostEqual(in_app["right"]["tau_s"], ref_r["tau_s"], places=3)

        # Persisted asymmetric L/R calibration exports directly from RobotConfig
        persisted_mod = _load_module("config_persisted_lr_test", self.config_persisted_lr_path)
        self.assertAlmostEqual(persisted_mod.LEFT_K_RPM_PER_DUTY, 166.0, places=3)
        self.assertAlmostEqual(persisted_mod.RIGHT_K_RPM_PER_DUTY, 134.0, places=3)
        self.assertAlmostEqual(persisted_mod.LEFT_DEADBAND_DUTY, 0.036, places=4)
        self.assertAlmostEqual(persisted_mod.RIGHT_DEADBAND_DUTY, 0.072, places=4)
        self.assertAlmostEqual(persisted_mod.LEFT_TAU_S, 0.034, places=4)
        self.assertAlmostEqual(persisted_mod.RIGHT_TAU_S, 0.071, places=4)

        # RobotConfig-aware RT10 routes load cleanly through firmware/pico2/route_store.py and reflect robot limits
        rs_mod = _load_module("route_store_wave4", FIRMWARE_ROUTE_STORE_PATH)
        r_slow = rs_mod.load(str(self.rt_slow_cfg_path))
        r_fast = rs_mod.load(str(self.rt_fast_cfg_path))
        self.assertEqual(len(r_slow["speed"]), len(r_fast["speed"]))
        self.assertGreater(max(r_fast["speed"]), max(r_slow["speed"]) + 2.0)

    def test_runner_cal_matches_godot_pico2_firmware_loop_and_exported_config(self) -> None:
        traces = json.loads(self.pico2_loop_parity_path.read_text(encoding="utf-8"))
        saved_path = list(sys.path)
        try:
            if str(FIRMWARE_DIR) not in sys.path:
                sys.path.insert(0, str(FIRMWARE_DIR))
            rc_mod = _load_module("pico2_runner_cal_parity", FIRMWARE_RUNNER_CAL_PATH)

            class _StepHal:
                def __init__(self) -> None:
                    self.t_us = 0
                    self.counts = [0, 0]
                    self.duty = (0.0, 0.0)
                    self.enabled = False

                def ticks_us(self) -> int:
                    self.t_us += 50
                    return self.t_us

                def ticks_ms(self) -> int:
                    return self.t_us // 1000

                def ticks_diff(self, a: int, b: int) -> int:
                    return a - b

                def poll_encoders(self) -> tuple[int, int]:
                    return (self.counts[0], self.counts[1])

                def set_enabled(self, on: bool) -> None:
                    self.enabled = bool(on)

                def set_duty(self, left: float, right: float) -> None:
                    self.duty = (left, right)

                def estop_active(self) -> bool:
                    return False

                def driver_fault(self) -> bool:
                    return False

                def currents(self):
                    return None

                def battery_v(self):
                    return None

            for label, cfg_path in (("nominal", self.config_nom_path), ("asym_lr", self.config_persisted_lr_path)):
                cfg_mod = _load_module(f"cfg_export_parity_{label}", cfg_path)
                hal = _StepHal()
                runner = rc_mod.CalibratedRunner(
                    hal, mode="DRIVE", telemetry_capacity=128, cfg=cfg_mod, quantize_pwm_16bit=True
                )
                self.assertTrue(runner.arm())
                if label == "asym_lr":
                    self.assertTrue(runner.calibration["calibrated"])
                    self.assertAlmostEqual(runner.calibration["k_rpm_per_duty_l"], 166.0, places=3)
                    self.assertAlmostEqual(runner.calibration["k_rpm_per_duty_r"], 134.0, places=3)

                for step_i, rec in enumerate(traces[label]):
                    hal.counts[0] += int(rec["dc_l"])
                    hal.counts[1] += int(rec["dc_r"])
                    runner.drive(float(rec["req_v_m_s"]), float(rec["req_w_rad_s"]))
                    self.assertAlmostEqual(
                        runner.applied[0], float(rec["duty_l"]), delta=1e-4,
                        msg=f"{label} step {step_i} left duty mismatch: py={runner.applied[0]} gd={rec['duty_l']}",
                    )
                    self.assertAlmostEqual(
                        runner.applied[1], float(rec["duty_r"]), delta=1e-4,
                        msg=f"{label} step {step_i} right duty mismatch: py={runner.applied[1]} gd={rec['duty_r']}",
                    )
        finally:
            sys.path[:] = saved_path

    def test_estimator_v2_matches_godot_ekf_with_exported_field_tables(self) -> None:
        trace = json.loads(self.ekf_v2_parity_path.read_text(encoding="utf-8"))
        ft_mod = _load_module("field_tables_sim_export_v2_parity", self.field_tables_path)
        saved_path = list(sys.path)
        try:
            if str(FIRMWARE_DIR) not in sys.path:
                sys.path.insert(0, str(FIRMWARE_DIR))
            est_v2_mod = _load_module("pico2_estimator_v2_parity", FIRMWARE_ESTIMATOR_V2_PATH)
            ekf = est_v2_mod.EstimatorBoardV2(tuple(trace["start"]), tables=ft_mod)
            dt = float(trace["dt"])
            max_pose_err = 0.0
            max_bias_err = 0.0
            max_cov_err = 0.0

            for rec in trace["steps"]:
                enc = float(rec["enc"])
                gyro = float(rec["gyro"])
                ekf.predict((enc, enc), gyro, dt)
                if rec["inflate"]:
                    ekf.inflate_contact_uncertainty(dt)
                if rec["is_still"]:
                    ekf.update_stillness(gyro)
                suppress_h = bool(rec["suppress_h"])
                use_cone = bool(rec["use_cone"])
                for r in rec["rays"]:
                    fx, fy, ang = ft_mod.TOF_SENSORS[int(r["ri"])]
                    ok_r = ekf.update_range_wall(
                        (fx, fy),
                        ang,
                        float(r["meas"]),
                        fov_cone_deg=20.0 if use_cone else 0.0,
                        subray_count=5 if use_cone else 1,
                        suppress_heading_update=suppress_h,
                    )
                    self.assertEqual(ok_r, bool(r["ok"]), f"Range gate mismatch step={rec['si']} ri={r['ri']}")
                for lev in rec["lines"]:
                    k_idx = int(lev["k"])
                    ok_l = ekf.update_line_crossing(
                        ft_mod.REFLECTANCE_OFFSETS[k_idx],
                        bool(lev["white"]),
                        noise_scale=1.0,
                        suppress_heading_update=suppress_h,
                    )
                    self.assertEqual(ok_l, bool(lev["ok"]), f"Line gate mismatch step={rec['si']} k={k_idx}")

                px, py, pth = ekf.pose()
                gx, gy, gth = rec["pose"]
                dth = (pth - gth + math.pi) % (2.0 * math.pi) - math.pi
                max_pose_err = max(max_pose_err, math.hypot(px - gx, py - gy), abs(dth))
                max_bias_err = max(max_bias_err, abs(ekf.get_gyro_bias_rad_s() - float(rec["bias"])))
                max_cov_err = max(max_cov_err, abs(ekf.get_covariance_xy_trace() - float(rec["cov_xy_trace"])))
                self.assertEqual(
                    [ekf.range_updates, ekf.range_rejected, ekf.line_updates, ekf.line_skipped, ekf.bias_updates],
                    list(rec["counts"]),
                    f"EKF counter mismatch at step={rec['si']}",
                )

            self.assertLess(max_pose_err, 1e-4, f"Godot vs EstimatorBoardV2 pose err {max_pose_err:.6g}")
            self.assertLess(max_bias_err, 1e-5, f"Godot vs EstimatorBoardV2 bias err {max_bias_err:.6g}")
            self.assertLess(max_cov_err, 1e-4, f"Godot vs EstimatorBoardV2 cov trace err {max_cov_err:.6g}")
            self.assertGreater(ekf.range_updates, 100)
            self.assertGreater(ekf.line_updates, 0)
            self.assertGreater(ekf.bias_updates, 0)
        finally:
            sys.path[:] = saved_path

    def test_godot_flash_bundle_runs_end_to_end_in_mission_v2(self) -> None:
        """Unpack live Godot-exported Pico 2 Flash Bundle ZIP and execute a full mission in mission_v2.py."""
        extract_dir = self.tmp_dir / "mission_v2_bundle"
        extract_dir.mkdir(parents=True, exist_ok=True)
        with zipfile.ZipFile(self.flash_zip_path, "r") as zf:
            zf.extractall(extract_dir)

        cfg_mod = _load_module("bundle_config_sim_export_v2", extract_dir / "config_sim_export.py")
        ft_mod = _load_module("bundle_field_tables_sim_export_v2", extract_dir / "field_tables_sim_export.py")
        telem_schema_mod = _load_module("telemetry_schema_readonly_v2", TELEMETRY_SCHEMA_PATH)
        mlog_schema = json.loads((REPO_ROOT / "schemas" / "mission-log-v1.json").read_text(encoding="utf-8"))

        saved_path = list(sys.path)
        try:
            if str(FIRMWARE_DIR) not in sys.path:
                sys.path.insert(0, str(FIRMWARE_DIR))
            if str(REPO_ROOT / "firmware") not in sys.path:
                sys.path.insert(0, str(REPO_ROOT / "firmware"))
            from host_tests.fakes import FakeHal, SimMotor  # type: ignore[import-not-found]
            mission_v2_mod = _load_module("pico2_mission_v2_parity", FIRMWARE_MISSION_V2_PATH)
            rt_enter = _load_module("pico2_route_store_v2_check", FIRMWARE_ROUTE_STORE_PATH).load(
                str(extract_dir / "routes" / "enter.rt")
            )
            start_pose = (float(rt_enter["x"][0]), float(rt_enter["y"][0]), float(rt_enter["heading"][0]))

            hal = FakeHal(step_us=10)
            hal.left = SimMotor(rpm_per_duty=float(cfg_mod.LEFT_K_RPM_PER_DUTY), tau_s=0.04, deadband=0.03)
            hal.right = SimMotor(rpm_per_duty=float(cfg_mod.RIGHT_K_RPM_PER_DUTY), tau_s=0.04, deadband=0.03)

            sess = mission_v2_mod.MissionSessionV2(
                hal,
                str(extract_dir / "routes"),
                start_pose=start_pose,
                cfg=cfg_mod,
                tables=ft_mod,
                default_box=1,
                has_pickup=True,
                quantize_pwm_16bit=True,
                telemetry_capacity=4000,
                mission_log_capacity=3000,
            )
            sess.arm()

            wr = float(cfg_mod.WHEEL_RADIUS_M)
            ht = float(cfg_mod.HALF_TRACK_M)
            dt_s = 1.0 / float(cfg_mod.CONTROL_HZ)
            out = None
            phases_seen: set[str] = set()
            for tick in range(32000):
                wl = hal.left.rpm * (2.0 * math.pi / 60.0)
                wr_rad = hal.right.rpm * (2.0 * math.pi / 60.0)
                gyro_true = (wr_rad - wl) * wr / (2.0 * ht)
                out = sess.step_tick(
                    gyro_rad_s=gyro_true,
                    observations={"start_signal": tick >= 10, "apriltag_box": 1},
                )
                phases_seen.add(out["state"])
                hal.t_us += int(round(dt_s * 1e6))
                if out["state"] in ("DONE", "STOPPED"):
                    break

            self.assertIsNotNone(out)
            self.assertEqual(out["state"], "DONE", f"Godot Flash Bundle mission_v2 ended in {out}, phases={phases_seen}")
            self.assertEqual(out["laps"], 3)
            self.assertTrue(sess.supervisor.exchange_done)
            self.assertTrue({"ENTER", "LAP", "TO_PIT", "EXCHANGE", "EXIT_PIT", "PARK", "DONE"}.issubset(phases_seen))

            # Validate emitted telemetry-v1.json lines
            t_lines: list[str] = []
            sess.runner.log.dump(t_lines.append, json.dumps)
            self.assertGreater(len(t_lines), 100)
            for line in t_lines[:30]:
                self.assertEqual(telem_schema_mod.validate(json.loads(line)), [])

            # Validate emitted mission-log-v1.json lines & verify Godot MatchReplay parses them cleanly
            m_lines: list[str] = []
            sess.mission_log.dump(m_lines.append, json.dumps)
            self.assertGreater(len(m_lines), 60)
            hdr_req = set(mlog_schema["$defs"]["header"]["required"])
            rec_req = set(mlog_schema["$defs"]["record"]["required"])
            self.assertEqual(set(json.loads(m_lines[0]).keys()), hdr_req)
            for raw in m_lines[1:30]:
                self.assertEqual(set(json.loads(raw).keys()), rec_req)

            mlog_path = self.tmp_dir / "mission_v2_bundle_out.jsonl"
            mlog_path.write_text("\n".join(m_lines) + "\n", encoding="utf-8")
            check_gd = self.tmp_dir / "check_mlog_import.gd"
            check_gd.write_text(
                f"""extends SceneTree
func _init() -> void:
\tvar txt := FileAccess.get_file_as_string("{mlog_path.as_posix()}")
\tvar mr := MatchReplay.new()
\tvar parsed := mr.import_mission_log_jsonl(txt)
\tparsed["frames"] = mr.get_frame_count()
\tprint("MLOG=", JSON.stringify(parsed))
\tquit(0)
""",
                encoding="utf-8",
            )
            godot_bin = _resolve_godot_bin()
            res = subprocess.run(
                [godot_bin, "--headless", "--path", str(PROJECT_DIR), "--script", str(check_gd)],
                capture_output=True,
                text=True,
                timeout=60,
                check=False,
            )
            self.assertEqual(res.returncode, 0, f"Godot MatchReplay import failed: {res.stdout}\n{res.stderr}")
            self.assertNotIn("SCRIPT ERROR:", res.stderr)
            replay = json.loads(res.stdout.split("MLOG=", 1)[1].splitlines()[0])
            self.assertTrue(replay["ok"], replay.get("error"))
            self.assertEqual(replay["frames"], len(m_lines) - 1)
            # The replay must end where the robot's own estimate ended.
            self.assertEqual((replay["final_phase"], replay["laps"]), ("DONE", 3))
            for got, logged in zip(replay["final_pose_in"], json.loads(m_lines[-1])["pose"], strict=True):
                self.assertAlmostEqual(got, logged, delta=0.02)
        finally:
            sys.path[:] = saved_path

    def test_exported_rl_policy_py_matches_godot_mlp_and_runs_in_mission_v2(self) -> None:
        """Wave v17: Godot opt-in rl_policy_sim_export.py passes MicroPython lint and matches _eval_mlp_policy to < 1e-6."""
        godot_bin = _resolve_godot_bin()
        rl_zip = self.tmp_dir / "pico2_flash_bundle_with_rl.zip"
        ref_json = self.tmp_dir / "godot_mlp_ref.json"
        probe_gd = self.tmp_dir / "export_rl_bundle.gd"
        probe_gd.write_text(
            f"""extends SceneTree
func _init() -> void:
\tvar cat := ArenaCatalog.load_default()
\tvar cfg := RobotConfig.default_config(cat)
\tvar w := RulesetWorld.build(cat, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100, "single_plush")
\tvar lay := ArenaLayoutModel.from_world(w)
\tvar mc := MissionController.new()
\tmc.reset(w, cfg, lay, {{"controller_mode": "rl_mlp_sensed_pico2_policy", "sensed_rl": true, "pico2_loop": true, "catalog": cat}})
\tvar zb := HardwareBridge.build_pico2_flash_bundle_zip_bytes(w, cfg, mc, "nominal", cat.get_catalog_sha256(), true)
\tvar f := FileAccess.open("{rl_zip.as_posix()}", FileAccess.WRITE)
\tf.store_buffer(zb)
\tf.close()
\tvar spec := mc.get_active_rl_policy_spec()
\tvar weights: Array[float] = spec["weights"]
\tvar hdim := int(spec["hidden_dim"])
\tvar cases: Array = []
\tfor k in range(10):
\t\tvar obs: Array[float] = []
\t\tfor i in range(MissionController.OBS_LEN):
\t\t\tobs.append(sin(float((k + 1) * (i + 3)) * 0.73) * 0.85)
\t\tvar act := MissionController._eval_mlp_policy(weights, obs, hdim)
\t\tcases.append({{"obs": obs, "v": act.x, "w": act.y}})
\tvar jf := FileAccess.open("{ref_json.as_posix()}", FileAccess.WRITE)
\tjf.store_string(JSON.stringify({{"policy_id": spec["policy_id"], "arch": spec["arch"], "hidden_dim": hdim, "cases": cases}}))
\tjf.close()
\tquit(0)
""",
            encoding="utf-8",
        )
        res = subprocess.run(
            [godot_bin, "--headless", "--path", str(PROJECT_DIR), "--script", str(probe_gd)],
            capture_output=True, text=True, timeout=60, check=False,
        )
        self.assertEqual(res.returncode, 0, f"Godot RL Flash Bundle export failed: {res.stdout}\n{res.stderr}")
        self.assertNotIn("SCRIPT ERROR:", res.stderr)
        self.assertTrue(rl_zip.is_file())

        extract_dir = self.tmp_dir / "rl_bundle_unpacked"
        extract_dir.mkdir(parents=True, exist_ok=True)
        with zipfile.ZipFile(rl_zip, "r") as zf:
            self.assertIsNone(zf.testzip())
            names = set(zf.namelist())
            self.assertEqual(len(names), 11, f"Expected 10 base entries + rl_policy_sim_export.py, got {sorted(names)}")
            self.assertIn("rl_policy_sim_export.py", names)
            zf.extractall(extract_dir)

        exp_py = extract_dir / "rl_policy_sim_export.py"
        lint_res = subprocess.run(
            [sys.executable, "-I", str(REPO_ROOT / "tools" / "micropython_lint.py"), str(exp_py)],
            capture_output=True, text=True, check=False,
        )
        self.assertEqual(lint_res.returncode, 0, f"Exported rl_policy_sim_export.py failed MicroPython lint: {lint_res.stdout}\n{lint_res.stderr}")

        rl_mod = _load_module("rl_policy_sim_export_parity", exp_py)
        pol = rl_mod.POLICY
        ref = json.loads(ref_json.read_text(encoding="utf-8"))
        self.assertEqual(pol["arch"], "mlp")
        self.assertEqual(pol["hidden_dim"], 6)
        self.assertEqual(len(pol["weights"]), 128)
        self.assertEqual(pol["policy_id"], ref["policy_id"])

        saved_path = list(sys.path)
        try:
            sys.path.insert(0, str(FIRMWARE_DIR))
            mission_v2 = _load_module("mission_v2_rl_parity", FIRMWARE_MISSION_V2_PATH)
            preflight_v2 = _load_module("preflight_v2_rl_parity", FIRMWARE_DIR / "preflight_v2.py")
            cfg_mod = _load_module("cfg_sim_export_rl_parity", extract_dir / "config_sim_export.py")
            tables_mod = _load_module("field_tables_sim_export_rl_parity", extract_dir / "field_tables_sim_export.py")
            for idx, case in enumerate(ref["cases"]):
                v_py, w_py = mission_v2.eval_rl_policy_v2(
                    pol["weights"], case["obs"], arch=pol["arch"], hidden_dim=pol["hidden_dim"]
                )
                self.assertAlmostEqual(v_py, float(case["v"]), delta=1e-6, msg=f"case {idx} v mismatch")
                self.assertAlmostEqual(w_py, float(case["w"]), delta=1e-6, msg=f"case {idx} w mismatch")

            # Wave v18: Run preflight_v2 + closed-loop MissionSessionV2(rl_policy=POLICY) on live 11-entry Flash Bundle
            class _PreflightHal:
                def __init__(self) -> None:
                    self.duty_l = 0.0
                    self.duty_r = 0.0
                    self.acc_l = 0.0
                    self.acc_r = 0.0
                def read_bus_voltage_v(self) -> float: return 12.0
                def estop_pressed(self) -> bool: return False
                def driver_fault(self) -> bool: return False
                def set_duty(self, l: float, r: float) -> None:
                    self.duty_l, self.duty_r = float(l), float(r)
                def stop(self) -> None:
                    self.duty_l, self.duty_r = 0.0, 0.0
                def step(self, dt_s: float) -> None:
                    self.acc_l += self.duty_l * 640.0 * dt_s
                    self.acc_r += self.duty_r * 640.0 * dt_s
                def read_encoders(self) -> tuple[int, int]:
                    return int(self.acc_l), int(self.acc_r)
                def read_tof_rays(self) -> list[float]:
                    return [18.0, 22.0, 12.0, 12.0]

            pf_rep = preflight_v2.run_bench_preflight(
                _PreflightHal(), route_dir=str(extract_dir / "routes"), rl_policy=pol
            )
            self.assertTrue(pf_rep["ok"], f"Live RL bundle preflight_v2 failed: {pf_rep}")
            self.assertEqual(len(pf_rep["passed"]), 6)

            fake_hal_mod = _load_module("fake_hal_rl_v18", REPO_ROOT / "firmware" / "host_tests" / "fakes.py")
            hal = fake_hal_mod.FakeHal(step_us=10)
            sess = mission_v2.MissionSessionV2(
                hal,
                str(extract_dir / "routes"),
                start_pose=(8.6, 31.5, 0.0),
                cfg=cfg_mod,
                tables=tables_mod,
                rl_policy=pol,
                default_box=1,
            )
            sess.arm()
            for tick in range(500):
                wl = hal.left.rpm / 60.0 * math.tau * float(cfg_mod.WHEEL_RADIUS_M)
                wr = hal.right.rpm / 60.0 * math.tau * float(cfg_mod.WHEEL_RADIUS_M)
                gyro = (wr - wl) / (2.0 * float(cfg_mod.HALF_TRACK_M))
                sess.step_tick(
                    gyro_rad_s=gyro,
                    tof_readings=[20.0, 22.0, 14.0, 14.0],
                    observations={"start_signal": True} if tick < 10 else {},
                )
                hal.t_us += 5000
            self.assertGreater(sess._odometry_m, 0.15, "Live RL Flash Bundle closed-loop session must advance")
            telem_schema = _load_module("telemetry_schema_rl_v18", TELEMETRY_SCHEMA_PATH)
            t_lines: list[str] = []
            sess.runner.log.dump(t_lines.append, json.dumps)
            self.assertGreater(len(t_lines), 10)
            self.assertEqual(telem_schema.validate_lines(t_lines), [])
            mlog_lines: list[str] = []
            sess.mission_log.dump(mlog_lines.append, json.dumps)
            mlog_path = self.tmp_dir / "rl_mission_v2_log.jsonl"
            mlog_path.write_text("\n".join(mlog_lines) + "\n", encoding="utf-8")

            # Verify Godot MatchReplay imports the closed-loop RL mission-log-v1 cleanly + virtual preflight passes
            replay_gd = self.tmp_dir / "verify_rl_v18_roundtrip.gd"
            replay_gd.write_text(
                f"""extends SceneTree
func _init() -> void:
\tvar cat := ArenaCatalog.load_default()
\tvar cfg := RobotConfig.default_config(cat)
\tvar w := RulesetWorld.build(cat, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100, "single_plush")
\tvar lay := ArenaLayoutModel.from_world(w)
\tvar mc := MissionController.new()
\tmc.reset(w, cfg, lay, {{"controller_mode": "rl_mlp_sensed_pico2_policy", "sensed_rl": true, "pico2_loop": true, "catalog": cat}})
\tvar pf_ok := HardwareBridge.run_virtual_bench_preflight(w, cfg, mc, {{}})
\tif not bool(pf_ok.get("ok", false)) or (pf_ok.get("passed", []) as Array).size() != 6:
\t\tpush_error("Virtual preflight nominal failed: " + str(pf_ok))
\t\tquit(2)
\t\treturn
\tvar pf_estop := HardwareBridge.run_virtual_bench_preflight(w, cfg, mc, {{"estop": true}})
\tif bool(pf_estop.get("ok", true)):
\t\tpush_error("Virtual preflight must fail on estop")
\t\tquit(3)
\t\treturn
\tvar raw := FileAccess.get_file_as_string("{mlog_path.as_posix()}")
\tvar rep := MatchReplay.new()
\tvar res := rep.import_mission_log_jsonl(raw, cfg, w)
\tif not bool(res.get("ok", false)) or rep.get_frame_count() < 10:
\t\tpush_error("MatchReplay RL mission_v2 import failed: " + str(res))
\t\tquit(4)
\t\treturn
\tprint("RL_V18_ROUNDTRIP_OK frames=", rep.get_frame_count())
\tquit(0)
""",
                encoding="utf-8",
            )
            r_res = subprocess.run(
                [godot_bin, "--headless", "--path", str(PROJECT_DIR), "--script", str(replay_gd)],
                capture_output=True, text=True, timeout=60, check=False,
            )
            self.assertEqual(r_res.returncode, 0, f"Godot v18 RL round-trip failed: {r_res.stdout}\n{r_res.stderr}")
            self.assertIn("RL_V18_ROUNDTRIP_OK", r_res.stdout)
            self.assertNotIn("SCRIPT ERROR:", r_res.stderr)
        finally:
            sys.path[:] = saved_path


if __name__ == "__main__":
    unittest.main()
