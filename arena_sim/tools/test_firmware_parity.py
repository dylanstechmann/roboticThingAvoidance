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
        if proc.returncode != 0:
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


if __name__ == "__main__":
    unittest.main()
