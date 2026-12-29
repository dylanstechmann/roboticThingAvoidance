#!/usr/bin/env python3
"""Unit & Godot round-trip tests for arena_sim/tools/compare_bench_telemetry.py."""
from __future__ import annotations

import json
import math
import pathlib
import subprocess
import sys
import tempfile
import unittest

REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
ARENA_SIM_ROOT = REPO_ROOT / "arena_sim"
PROJECT_DIR = ARENA_SIM_ROOT / "project"
CATALOG_PATH = PROJECT_DIR / "data" / "arena-catalog.json"
CLI_SCRIPT = ARENA_SIM_ROOT / "tools" / "compare_bench_telemetry.py"
INSTALL_GODOT = ARENA_SIM_ROOT / "tools" / "install_godot.sh"

if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from arena_sim.tools import compare_bench_telemetry as cbt
from arena_sim.tools import train_modular_rl as tmr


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


def _synth_e02_jsonl(k_l: float, db_l: float, tau_l: float, k_r: float, db_r: float, tau_r: float) -> str:
    lines: list[str] = []
    seq = 0
    t_ms = 0
    enc_l = 0.0
    enc_r = 0.0
    rpm_l = 0.0
    rpm_r = 0.0
    dt_s = 0.02
    cpr = 1120.0
    steps = [
        (0.35, 0.0, 20), (0.60, 0.0, 20), (0.85, 0.0, 20), (0.0, 0.0, 10),
        (0.0, 0.35, 20), (0.0, 0.60, 20), (0.0, 0.85, 20), (0.0, 0.0, 10),
    ]
    for dl, dr, n_ticks in steps:
        for _ in range(n_ticks):
            tgt_l = 0.0 if abs(dl) <= db_l else math.copysign(k_l * (abs(dl) - db_l), dl)
            tgt_r = 0.0 if abs(dr) <= db_r else math.copysign(k_r * (abs(dr) - db_r), dr)
            rpm_l += (tgt_l - rpm_l) * min(1.0, dt_s / tau_l)
            rpm_r += (tgt_r - rpm_r) * min(1.0, dt_s / tau_r)
            enc_l += (rpm_l / 60.0) * dt_s * cpr
            enc_r += (rpm_r / 60.0) * dt_s * cpr
            rec = {
                "v": 1, "seq": seq, "t_ms": t_ms, "mode": "BENCH",
                "enc": [int(round(enc_l)), int(round(enc_r))],
                "cmd": [dl, dr], "pwm": [dl, dr],
                "rpm": [round(rpm_l, 4), round(rpm_r, 4)],
                "i_a": [0.4, 0.4], "vbat": 12.0,
                "estop": False, "stop_reason": None, "loop_us": 420,
            }
            lines.append(json.dumps(rec))
            seq += 1
            t_ms += 20
    return "\n".join(lines) + "\n"


def _synth_e03_drive_jsonl(wheel_d_mm: float = 80.0, track_mm: float = 202.0) -> str:
    lines: list[str] = []
    wheel_r_m = 0.5 * wheel_d_mm * 0.001
    cpr = 1120.0
    m_per_cnt = (math.tau * wheel_r_m) / cpr
    # Drive straight 1.0 m at constant 100 RPM over 50 ticks (1.0 s)
    enc_l = 0.0
    enc_r = 0.0
    target_cnt_per_tick = (1.0 / 50.0) / m_per_cnt
    rpm = (target_cnt_per_tick / cpr / 0.02) * 60.0
    for seq in range(51):
        rec = {
            "v": 1, "seq": seq, "t_ms": seq * 20, "mode": "DRIVE",
            "enc": [int(round(enc_l)), int(round(enc_r))],
            "cmd": [round(rpm, 3), round(rpm, 3)],
            "pwm": [0.55, 0.56],
            "rpm": [round(rpm - 1.2, 3), round(rpm + 0.8, 3)],
            "i_a": [0.8, 0.85], "vbat": 11.8,
            "estop": False, "stop_reason": None, "loop_us": 510,
        }
        lines.append(json.dumps(rec))
        enc_l += target_cnt_per_tick
        enc_r += target_cnt_per_tick
    return "\n".join(lines) + "\n"


def _synth_e03_straight_spin_records(cfg: dict) -> tuple[list[dict], list[dict]]:
    wheel_r_m = 0.5 * float(cfg["wheel_diameter_mm"]) * 0.001
    track_m = float(cfg["track_mm"]) * 0.001
    cpr_x1 = int(round(float(cfg["motor_output_cpr"]) * 0.25))
    m_per_count = (math.tau * wheel_r_m) / float(cpr_x1)

    recs: list[dict] = []
    recs_with_gyro: list[dict] = []
    seq = 0
    t_ms = 0
    acc_l = 0.0
    acc_r = 0.0
    dt_s = 0.02
    # Phase 1: 1.0 m straight with slight rightward wheel-diameter drift (+1.5 deg CCW)
    n_straight = 100
    ds_step = 1.0 / n_straight
    dth_straight = math.radians(1.5) / n_straight
    for _ in range(n_straight):
        dl = ds_step - 0.5 * track_m * dth_straight
        dr = ds_step + 0.5 * track_m * dth_straight
        acc_l += dl / m_per_count
        acc_r += dr / m_per_count
        rec = {
            "v": 1, "seq": seq, "t_ms": t_ms, "mode": "DRIVE",
            "cmd": [0.4, 0.4],
            "pwm": [0.4, 0.4],
            "enc": [int(round(acc_l)), int(round(acc_r))],
            "rpm": [60.0, 60.5],
            "i_a": [0.6, 0.6], "vbat": 11.9, "loop_us": 480,
            "estop": False, "stop_reason": None,
        }
        recs.append(rec)
        recs_with_gyro.append({**rec, "gyro_z": dth_straight / dt_s})
        seq += 1
        t_ms += 20

    # Phase 2: 360 deg spin in place (simulated 355 deg encoder vs 352 deg gyro -> 3 deg discrepancy)
    n_spin = 120
    dth_spin = math.radians(355.0) / n_spin
    gyro_spin = math.radians(352.0) / n_spin
    for _ in range(n_spin):
        dl = -0.5 * track_m * dth_spin
        dr = +0.5 * track_m * dth_spin
        acc_l += dl / m_per_count
        acc_r += dr / m_per_count
        rec = {
            "v": 1, "seq": seq, "t_ms": t_ms, "mode": "DRIVE",
            "cmd": [-0.35, 0.35],
            "pwm": [-0.35, 0.35],
            "enc": [int(round(acc_l)), int(round(acc_r))],
            "rpm": [-45.0, 45.0],
            "i_a": [0.7, 0.7], "vbat": 11.9, "loop_us": 480,
            "estop": False, "stop_reason": None,
        }
        recs.append(rec)
        recs_with_gyro.append({**rec, "gyro_z": gyro_spin / dt_s})
        seq += 1
        t_ms += 20
    return recs, recs_with_gyro


class TestCompareBenchTelemetry(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.catalog, cls.catalog_sha256 = tmr.load_catalog(CATALOG_PATH)
        cls.cfg = _make_full_robot_config(cls.catalog_sha256, chassis_id="square_10in", track_mm=202.0)

    def test_e02_asymmetric_fit_residual_reduction_and_godot_caliper_import(self) -> None:
        with tempfile.TemporaryDirectory(prefix="bench_cmp_") as tmp_dir:
            tmp = pathlib.Path(tmp_dir)
            cfg_path = tmp / "cfg.json"
            e02_path = tmp / "e02_asym.jsonl"
            e03_path = tmp / "e03_straight.jsonl"
            rep_path = tmp / "report.json"
            cal_path = tmp / "caliper.json"

            cfg_path.write_text(json.dumps(self.cfg, indent=2), encoding="utf-8")
            e02_path.write_text(_synth_e02_jsonl(170.0, 0.04, 0.035, 128.0, 0.075, 0.055), encoding="utf-8")
            e03_path.write_text(_synth_e03_drive_jsonl(80.0, 202.0), encoding="utf-8")

            res = _run_cli([
                "--telemetry", str(e02_path), str(e03_path),
                "--config", str(cfg_path),
                "--source-kind", "synthetic_virtual_bench",
                "--out-report", str(rep_path),
                "--out-caliper", str(cal_path),
            ])
            self.assertEqual(res.returncode, 0, f"compare_bench_telemetry failed: {res.stderr}")
            rep_txt = rep_path.read_text(encoding="utf-8")
            cal_txt = cal_path.read_text(encoding="utf-8")
            for tok in tmr.FORBIDDEN_PATH_TOKENS:
                self.assertNotIn(tok, rep_txt)
                self.assertNotIn(tok, cal_txt)

            rep = json.loads(rep_txt)
            self.assertEqual(rep["schema"], cbt.COMPARE_SCHEMA)
            self.assertEqual(rep["record_counts"]["bench"], 140)
            self.assertEqual(rep["record_counts"]["drive"], 51)
            self.assertAlmostEqual(rep["motor_calibration"]["left"]["k_rpm_per_duty"], 170.0, delta=3.0)
            self.assertAlmostEqual(rep["motor_calibration"]["right"]["k_rpm_per_duty"], 128.0, delta=3.0)
            self.assertGreater(rep["lr_asymmetry"]["k_asymmetry_pct"], 20.0)
            self.assertGreater(rep["e02_replay_residuals"]["left"]["rms_error_reduction_pct"], 25.0)
            self.assertGreater(rep["e02_replay_residuals"]["right"]["rms_error_reduction_pct"], 50.0)
            self.assertGreater(rep["e02_replay_residuals"]["left"]["steady_state_reduction_pct"], 80.0)
            self.assertGreater(rep["e02_replay_residuals"]["right"]["steady_state_reduction_pct"], 80.0)
            self.assertAlmostEqual(rep["e03_drive_odometry"]["distance_m"], 1.0, delta=0.02)
            self.assertAlmostEqual(rep["e03_drive_odometry"]["net_yaw_deg"], 0.0, delta=0.5)

            # Verify emitted caliper-bench/1 JSON imports cleanly in live Godot HardwareBridge
            godot_bin = subprocess.check_output(["bash", str(INSTALL_GODOT), "--print-bin"], text=True).strip()
            check_gd = tmp / "check_caliper.gd"
            check_gd.write_text(
                f"""extends SceneTree
func _init() -> void:
\tvar cat := ArenaCatalog.load_default()
\tvar cfg := RobotConfig.default_config(cat)
\tvar txt := FileAccess.get_file_as_string("{cal_path.as_posix()}")
\tvar parsed := HardwareBridge.parse_caliper_or_bench_json(txt, cfg)
\tvar mc: Dictionary = parsed.get("motor_calibration", {{}}) as Dictionary
\tprint("CAL_OK=", bool(parsed.get("ok", false)), " KL=", float(mc.get("k_rpm_per_duty_l", 0.0)), " KR=", float(mc.get("k_rpm_per_duty_r", 0.0)))
\tif not bool(parsed.get("ok", false)):
\t\tpush_error(str(parsed.get("error", "parse failed")))
\t\tquit(1)
\t\treturn
\tif absf(float(mc.get("k_rpm_per_duty_l", 0.0)) - 170.0) > 4.0 or absf(float(mc.get("k_rpm_per_duty_r", 0.0)) - 128.0) > 4.0:
\t\tpush_error("Fitted L/R k_rpm_per_duty not preserved by HardwareBridge")
\t\tquit(1)
\t\treturn
\tquit(0)
""",
                encoding="utf-8",
            )
            gd_res = subprocess.run(
                [godot_bin, "--headless", "--path", str(PROJECT_DIR), "--script", str(check_gd)],
                capture_output=True, text=True, timeout=60, check=False,
            )
            self.assertEqual(gd_res.returncode, 0, f"Godot HardwareBridge caliper import failed: {gd_res.stdout}\n{gd_res.stderr}")
            self.assertIn("CAL_OK=true", gd_res.stdout)
            self.assertNotIn("SCRIPT ERROR:", gd_res.stderr)

    def test_e03_straight_and_spin_yaw_drift_diagnostics(self) -> None:
        cpr_x1 = int(round(float(self.cfg["motor_output_cpr"]) * 0.25))
        recs, recs_with_gyro = _synth_e03_straight_spin_records(self.cfg)

        with tempfile.TemporaryDirectory(prefix="bench_cmp_e03_") as tmp_dir:
            tmp = pathlib.Path(tmp_dir)
            cfg_path = tmp / "cfg.json"
            e03_path = tmp / "e03_straight_spin.jsonl"
            rep_path = tmp / "rep_e03.json"
            cfg_path.write_text(json.dumps(self.cfg, indent=2), encoding="utf-8")
            e03_path.write_text("\n".join(json.dumps(r) for r in recs) + "\n", encoding="utf-8")

            # Strict telemetry-v1 CLI with optional --reference-yaw-deg (1.5 + 352.0 = 353.5 deg; != 355.0 spin yaw)
            res = _run_cli([
                "--telemetry", str(e03_path),
                "--config", str(cfg_path),
                "--reference-yaw-deg", "353.5",
                "--out-report", str(rep_path),
            ])
            self.assertEqual(res.returncode, 0, f"E03 CLI failed: {res.stdout}\n{res.stderr}")
            rep = json.loads(rep_path.read_text(encoding="utf-8"))
            odo = rep["e03_drive_odometry"]
            self.assertAlmostEqual(odo["straight_distance_m"], 0.99, delta=0.03)
            self.assertAlmostEqual(odo["straight_heading_drift_deg"], 1.5, delta=0.4)
            self.assertAlmostEqual(odo["spin_net_yaw_deg"], 355.0, delta=1.5)
            self.assertAlmostEqual(odo["spin_yaw_error_vs_360_deg"], 5.0, delta=1.5)
            self.assertAlmostEqual(odo["encoder_vs_reference_yaw_diff_deg"], 3.0, delta=1.2)
            self.assertIn("suggested_track_mm", odo)
            self.assertNotAlmostEqual(odo["suggested_track_mm"], float(self.cfg["track_mm"]), delta=0.2)
            self.assertAlmostEqual(
                odo["suggested_track_mm"],
                round(float(self.cfg["track_mm"]) * (odo["spin_net_yaw_deg"] / 353.5), 2),
                delta=0.02,
            )

        # Direct helper check when future IMU records provide optional gyro_z
        odo_gyro = cbt._integrate_drive_odometry(
            recs_with_gyro,
            float(self.cfg["wheel_diameter_mm"]),
            float(self.cfg["track_mm"]),
            cpr_x1,
        )
        self.assertIn("gyro_integrated_yaw_deg", odo_gyro)
        self.assertAlmostEqual(odo_gyro["encoder_vs_gyro_yaw_diff_deg"], 3.0, delta=1.2)

    def test_godot_e03_analyze_parity(self) -> None:
        recs, recs_with_gyro = _synth_e03_straight_spin_records(self.cfg)
        straight_txt = _synth_e03_drive_jsonl(float(self.cfg["wheel_diameter_mm"]), float(self.cfg["track_mm"]))
        straight_recs = [json.loads(ln) for ln in straight_txt.splitlines() if ln.strip()]

        rep_spin, _ = cbt.analyze_bench_telemetry(
            recs,
            self.cfg,
            sources=[{"filename": "e03_straight_spin.jsonl", "sha256": "0" * 64, "record_count": str(len(recs))}],
            robot_config_sha256=self.catalog_sha256,
            reference_yaw_deg=353.5,
        )
        rep_gyro, _ = cbt.analyze_bench_telemetry(
            recs_with_gyro,
            self.cfg,
            sources=[{"filename": "e03_gyro.jsonl", "sha256": "0" * 64, "record_count": str(len(recs_with_gyro))}],
            robot_config_sha256=self.catalog_sha256,
        )
        rep_straight, _ = cbt.analyze_bench_telemetry(
            straight_recs,
            self.cfg,
            sources=[{"filename": "e03_straight.jsonl", "sha256": "0" * 64, "record_count": str(len(straight_recs))}],
            robot_config_sha256=self.catalog_sha256,
            reference_yaw_deg=353.5,
        )
        self.assertNotIn("suggested_track_mm", rep_straight["e03_drive_odometry"])

        # Opposite-sign reference yaw (-353.5 vs +355.0 spin) must NOT emit negative suggested_track_mm
        rep_opp, _ = cbt.analyze_bench_telemetry(
            recs,
            self.cfg,
            sources=[{"filename": "e03_opp.jsonl", "sha256": "0" * 64, "record_count": str(len(recs))}],
            robot_config_sha256=self.catalog_sha256,
            reference_yaw_deg=-353.5,
        )
        self.assertNotIn("suggested_track_mm", rep_opp["e03_drive_odometry"])

        # Mixed IDLE/DRIVE log with seq gap (0, 1, 2, 4 -> 1 gap) and ESTOP fault
        fault_recs = [
            {
                "v": 1, "seq": 0, "t_ms": 0, "mode": "IDLE",
                "enc": [0, 0], "cmd": [0.0, 0.0], "pwm": [0.0, 0.0],
                "rpm": [0.0, 0.0], "i_a": [0.1, 0.1], "vbat": 12.0,
                "estop": False, "stop_reason": "  ", "loop_us": 400,
            },
            {**straight_recs[0], "seq": 1, "t_ms": 20},
            {**straight_recs[1], "seq": 2, "t_ms": 40},
            {**straight_recs[2], "seq": 4, "t_ms": 80, "estop": True, "stop_reason": "ESTOP_PRESSED"},
        ]
        rep_fault, _ = cbt.analyze_bench_telemetry(
            fault_recs,
            self.cfg,
            sources=[{"filename": "e03_fault.jsonl", "sha256": "0" * 64, "record_count": str(len(fault_recs))}],
            robot_config_sha256=self.catalog_sha256,
        )
        self.assertEqual(rep_fault["safety"]["seq_gaps"], 1)
        self.assertTrue(rep_fault["safety"]["estop_triggered"])
        self.assertEqual(rep_fault["safety"]["stop_reasons"], ["ESTOP_PRESSED"])

        head_recs = straight_recs[3:]
        rep_head, _ = cbt.analyze_bench_telemetry(
            head_recs,
            self.cfg,
            sources=[{"filename": "e03_head.jsonl", "sha256": "0" * 64, "record_count": str(len(head_recs))}],
            robot_config_sha256=self.catalog_sha256,
        )
        self.assertEqual(rep_head["safety"]["seq_gaps"], 1)

        godot_bin = subprocess.check_output(["bash", str(INSTALL_GODOT), "--print-bin"], text=True).strip()
        with tempfile.TemporaryDirectory(prefix="bench_e03_parity_") as tmp_dir:
            tmp = pathlib.Path(tmp_dir)
            cfg_path = tmp / "cfg.json"
            spin_path = tmp / "e03_straight_spin.jsonl"
            gyro_path = tmp / "e03_gyro.jsonl"
            straight_path = tmp / "e03_straight.jsonl"
            fault_path = tmp / "e03_fault.jsonl"
            head_path = tmp / "e03_head.jsonl"
            check_gd = tmp / "check_e03_parity.gd"

            cfg_path.write_text(json.dumps(self.cfg), encoding="utf-8")
            spin_path.write_text("\n".join(json.dumps(r) for r in recs) + "\n", encoding="utf-8")
            gyro_path.write_text("\n".join(json.dumps(r) for r in recs_with_gyro) + "\n", encoding="utf-8")
            straight_path.write_text(straight_txt, encoding="utf-8")
            fault_path.write_text("\n".join(json.dumps(r) for r in fault_recs) + "\n", encoding="utf-8")
            head_path.write_text("\n".join(json.dumps(r) for r in head_recs) + "\n", encoding="utf-8")

            check_gd.write_text(
                f"""extends SceneTree
func _init() -> void:
\tvar cat := ArenaCatalog.load_default()
\tvar cfg_raw: Variant = JSON.parse_string(FileAccess.get_file_as_string("{cfg_path.as_posix()}"))
\tvar cfg_res := RobotConfig.from_dict(cfg_raw as Dictionary, cat)
\tif not bool(cfg_res.get("ok", false)):
\t\tpush_error(str(cfg_res.get("error", "RobotConfig.from_dict failed")))
\t\tquit(1)
\t\treturn
\tvar cfg := cfg_res["config"] as RobotConfig
\tvar r_spin := HardwareBridge.analyze_e03_drive_jsonl(FileAccess.get_file_as_string("{spin_path.as_posix()}"), cfg, {{"reference_yaw_deg": 353.5}})
\tvar r_opp := HardwareBridge.analyze_e03_drive_jsonl(FileAccess.get_file_as_string("{spin_path.as_posix()}"), cfg, {{"reference_yaw_deg": -353.5}})
\tvar r_gyro := HardwareBridge.analyze_e03_drive_jsonl(FileAccess.get_file_as_string("{gyro_path.as_posix()}"), cfg, {{}})
\tvar r_straight := HardwareBridge.analyze_e03_drive_jsonl(FileAccess.get_file_as_string("{straight_path.as_posix()}"), cfg, {{"reference_yaw_deg": 353.5}})
\tvar r_fault := HardwareBridge.analyze_e03_drive_jsonl(FileAccess.get_file_as_string("{fault_path.as_posix()}"), cfg, {{}})
\tvar r_head := HardwareBridge.analyze_e03_drive_jsonl(FileAccess.get_file_as_string("{head_path.as_posix()}"), cfg, {{}})
\tprint("E03_PARITY_JSON:" + JSON.stringify({{"spin": r_spin, "opp": r_opp, "gyro": r_gyro, "straight": r_straight, "fault": r_fault, "head": r_head}}))
\tquit(0 if (bool(r_spin.get("ok", false)) and bool(r_opp.get("ok", false)) and bool(r_gyro.get("ok", false)) and bool(r_straight.get("ok", false)) and bool(r_fault.get("ok", false))) else 1)
""",
                encoding="utf-8",
            )
            gd_res = subprocess.run(
                [godot_bin, "--headless", "--path", str(PROJECT_DIR), "--script", str(check_gd)],
                capture_output=True,
                text=True,
                timeout=60,
                check=False,
            )
            self.assertEqual(
                gd_res.returncode,
                0,
                f"Godot HardwareBridge.analyze_e03_drive_jsonl parity failed:\n{gd_res.stdout}\n{gd_res.stderr}",
            )
            self.assertNotIn("SCRIPT ERROR:", gd_res.stderr)
            marker = next(
                (ln[len("E03_PARITY_JSON:"):] for ln in gd_res.stdout.splitlines() if ln.startswith("E03_PARITY_JSON:")),
                "",
            )
            self.assertTrue(marker, "Missing E03_PARITY_JSON output from Godot")
            gd_all = json.loads(marker)

            # 1) Straight + spin with reference_yaw_deg=353.5
            gd_spin = gd_all["spin"]
            py_spin = rep_spin["e03_drive_odometry"]
            self.assertTrue(gd_spin["ok"])
            self.assertEqual(int(gd_spin["drive_records"]), int(py_spin["drive_records"]))
            for key in ("distance_m", "end_x_m", "end_y_m", "straight_distance_m"):
                self.assertAlmostEqual(float(gd_spin[key]), float(py_spin[key]), delta=1e-3, msg=key)
            for key in (
                "net_yaw_deg",
                "straight_heading_drift_deg",
                "spin_net_yaw_deg",
                "spin_yaw_error_vs_360_deg",
                "cmd_vs_meas_rms_rpm_l",
                "cmd_vs_meas_rms_rpm_r",
                "reference_yaw_deg",
                "encoder_vs_reference_yaw_diff_deg",
            ):
                self.assertAlmostEqual(float(gd_spin[key]), float(py_spin[key]), delta=0.01, msg=key)
            self.assertIn("suggested_track_mm", gd_spin)
            self.assertAlmostEqual(float(gd_spin["suggested_track_mm"]), float(py_spin["suggested_track_mm"]), delta=0.02)
            self.assertEqual(gd_spin["safety"]["estop_triggered"], rep_spin["safety"]["estop_triggered"])
            self.assertEqual(gd_spin["safety"]["stop_reasons"], rep_spin["safety"]["stop_reasons"])

            # 2) Opposite-sign reference_yaw_deg=-353.5 parity (both omit suggested_track_mm)
            gd_opp = gd_all["opp"]
            py_opp = rep_opp["e03_drive_odometry"]
            self.assertTrue(gd_opp["ok"])
            self.assertAlmostEqual(float(gd_opp["reference_yaw_deg"]), float(py_opp["reference_yaw_deg"]), delta=0.01)
            self.assertNotIn("suggested_track_mm", gd_opp)

            # 3) Gyro-augmented E03 log
            gd_gyro = gd_all["gyro"]
            py_gyro = rep_gyro["e03_drive_odometry"]
            self.assertTrue(gd_gyro["ok"])
            for key in ("gyro_integrated_yaw_deg", "encoder_vs_gyro_yaw_diff_deg"):
                self.assertIn(key, gd_gyro)
                self.assertAlmostEqual(float(gd_gyro[key]), float(py_gyro[key]), delta=0.01, msg=key)

            # 4) Straight-only E03 log omits suggested_track_mm even when reference_yaw_deg is supplied
            gd_straight = gd_all["straight"]
            self.assertTrue(gd_straight["ok"])
            self.assertNotIn("suggested_track_mm", gd_straight)

            # 5) Fault-bearing mixed IDLE/DRIVE parity
            gd_fault = gd_all["fault"]
            py_fault = rep_fault["e03_drive_odometry"]
            self.assertTrue(gd_fault["ok"])
            self.assertEqual(int(gd_fault["drive_records"]), int(py_fault["drive_records"]))
            self.assertAlmostEqual(float(gd_fault["distance_m"]), float(py_fault["distance_m"]), delta=1e-3)
            self.assertAlmostEqual(float(gd_fault["net_yaw_deg"]), float(py_fault["net_yaw_deg"]), delta=0.01)
            self.assertEqual(int(gd_fault["seq_gaps"]), int(rep_fault["safety"]["seq_gaps"]))
            self.assertEqual(gd_fault["safety"]["estop_triggered"], rep_fault["safety"]["estop_triggered"])
            self.assertEqual(gd_fault["safety"]["stop_reasons"], rep_fault["safety"]["stop_reasons"])

            # 6) Missing-head (ring-buffer overflow) parity
            self.assertEqual(int(gd_all["head"]["seq_gaps"]), int(rep_head["safety"]["seq_gaps"]))

    def test_rejects_corrupt_telemetry_without_writing_outputs(self) -> None:
        with tempfile.TemporaryDirectory(prefix="bench_cmp_bad_") as tmp_dir:
            tmp = pathlib.Path(tmp_dir)
            cfg_path = tmp / "cfg.json"
            bad_path = tmp / "bad.jsonl"
            valid_path = tmp / "valid.jsonl"
            out_r = tmp / "rep.json"
            out_c = tmp / "cal.json"
            cfg_path.write_text(json.dumps(self.cfg, indent=2), encoding="utf-8")
            bad_path.write_text('{"v": 99, "bad": true}\n', encoding="utf-8")
            valid_path.write_text(_synth_e03_drive_jsonl(80.0, 202.0), encoding="utf-8")
            res = _run_cli(["--telemetry", str(bad_path), "--config", str(cfg_path), "--out-report", str(out_r), "--out-caliper", str(out_c)])
            self.assertNotEqual(res.returncode, 0)
            self.assertFalse(out_r.exists())
            self.assertFalse(out_c.exists())

            res_nan = _run_cli([
                "--telemetry", str(valid_path),
                "--config", str(cfg_path),
                "--reference-yaw-deg", "nan",
                "--out-report", str(out_r),
                "--out-caliper", str(out_c),
            ])
            self.assertEqual(res_nan.returncode, 2)
            self.assertFalse(out_r.exists())
            self.assertFalse(out_c.exists())

            # Schema-valid null items in cmd/rpm/pwm pairs and non-standard JSON NaN/Infinity must fail with ValidationError (rc=2)
            base_rec = {
                "v": 1, "seq": 0, "t_ms": 0, "mode": "DRIVE",
                "enc": [0, 0], "cmd": [0.4, 0.4], "pwm": [0.4, 0.4],
                "rpm": [60.0, 60.0], "i_a": [0.4, 0.4], "vbat": 12.0,
                "estop": False, "stop_reason": None, "loop_us": 420,
            }
            rec2 = {**base_rec, "seq": 1, "t_ms": 20, "enc": [10, 10]}

            for case_name, bad_jsonl in (
                ("null_cmd", json.dumps({**base_rec, "cmd": [None, 0.4]}) + "\n" + json.dumps(rec2) + "\n"),
                ("null_rpm", json.dumps({**base_rec, "rpm": [60.0, None]}) + "\n" + json.dumps(rec2) + "\n"),
                ("null_pwm", json.dumps({**base_rec, "pwm": [None, 0.4]}) + "\n" + json.dumps(rec2) + "\n"),
                ("json_nan_cmd", json.dumps(base_rec).replace('"cmd": [0.4, 0.4]', '"cmd": [NaN, 0.4]') + "\n" + json.dumps(rec2) + "\n"),
                ("json_inf_rpm", json.dumps(base_rec).replace('"rpm": [60.0, 60.0]', '"rpm": [Infinity, 60.0]') + "\n" + json.dumps(rec2) + "\n"),
                ("json_neginf_vbat", json.dumps(base_rec).replace('"vbat": 12.0', '"vbat": -Infinity') + "\n" + json.dumps(rec2) + "\n"),
            ):
                p = tmp / f"{case_name}.jsonl"
                p.write_text(bad_jsonl, encoding="utf-8")
                with self.assertRaises(tmr.ValidationError, msg=case_name):
                    cbt.load_validated_telemetry([p])
                cli_res = _run_cli([
                    "--telemetry", str(p),
                    "--config", str(cfg_path),
                    "--out-report", str(out_r),
                    "--out-caliper", str(out_c),
                ])
                self.assertEqual(cli_res.returncode, 2, f"{case_name}: {cli_res.stderr}")
                self.assertFalse(out_r.exists(), f"{case_name} wrote --out-report")
                self.assertFalse(out_c.exists(), f"{case_name} wrote --out-caliper")

            # Direct Python API call with null cmd item must also raise ValidationError rather than TypeError
            with self.assertRaises(tmr.ValidationError):
                cbt.analyze_bench_telemetry(
                    [{**base_rec, "cmd": [None, 0.4]}, rec2],
                    self.cfg,
                    sources=[{"filename": "mem.jsonl", "sha256": "0" * 64, "record_count": "2"}],
                    robot_config_sha256=self.catalog_sha256,
                )

            # Invalid UTF-8 bytes must raise ValidationError (rc=2) without writing outputs
            bad_utf8 = tmp / "bad_utf8.jsonl"
            bad_utf8.write_bytes(b"\xff\xfe\x80\x81invalid-utf8\n")
            with self.assertRaises(tmr.ValidationError):
                cbt.load_validated_telemetry([bad_utf8])
            res_utf8 = _run_cli([
                "--telemetry", str(bad_utf8),
                "--config", str(cfg_path),
                "--out-report", str(out_r),
                "--out-caliper", str(out_c),
            ])
            self.assertEqual(res_utf8.returncode, 2, res_utf8.stderr)
            self.assertFalse(out_r.exists())
            self.assertFalse(out_c.exists())

            # Blank separator lines must preserve physical 1-based line numbers in validation errors
            blank_bad = tmp / "blank_bad.jsonl"
            blank_bad.write_text("\n\n" + json.dumps(base_rec) + "\n\n{bad_json\n", encoding="utf-8")
            with self.assertRaisesRegex(tmr.ValidationError, "line 5"):
                cbt.load_validated_telemetry([blank_bad])

            # Files exceeding MAX_TELEMETRY_BYTES (10 MiB) must raise ValidationError (rc=2) without writing outputs
            huge_path = tmp / "huge.jsonl"
            with huge_path.open("wb") as fh:
                fh.truncate(cbt.MAX_TELEMETRY_BYTES + 1)
            with self.assertRaisesRegex(tmr.ValidationError, "10 MiB"):
                cbt.load_validated_telemetry([huge_path])
            res_huge = _run_cli([
                "--telemetry", str(huge_path),
                "--config", str(cfg_path),
                "--out-report", str(out_r),
                "--out-caliper", str(out_c),
            ])
            self.assertEqual(res_huge.returncode, 2, res_huge.stderr)
            self.assertFalse(out_r.exists())
            self.assertFalse(out_c.exists())

            # Aggregate files exceeding MAX_TELEMETRY_TOTAL_BYTES (50 MiB) must fail (rc=2) without writing outputs
            total_cap_files = []
            for idx_t in range(6):
                p_t = tmp / f"part_{idx_t}.jsonl"
                with p_t.open("wb") as fh:
                    fh.truncate(9 * 1024 * 1024)
                total_cap_files.append(p_t)
            with self.assertRaisesRegex(tmr.ValidationError, "50 MiB"):
                cbt.load_validated_telemetry(total_cap_files)
            res_total = _run_cli([
                "--telemetry", *[str(p) for p in total_cap_files],
                "--config", str(cfg_path),
                "--out-report", str(out_r),
                "--out-caliper", str(out_c),
            ])
            self.assertEqual(res_total.returncode, 2, res_total.stderr)
            self.assertFalse(out_r.exists())
            self.assertFalse(out_c.exists())

            # Zero-variance / constant-RPM E02 bench logs must skip unfittable sides cleanly (no ZeroDivisionError)
            const_duty_recs = []
            for idx_c in range(20):
                duty_c = 0.4 if (idx_c < 8 or idx_c >= 12) else 0.0
                rpm_c = 60.0 if duty_c > 0.0 else 0.0
                const_duty_recs.append({
                    **base_rec,
                    "seq": idx_c,
                    "t_ms": idx_c * 20,
                    "mode": "BENCH",
                    "cmd": [duty_c, duty_c],
                    "pwm": [duty_c, duty_c],
                    "rpm": [rpm_c, rpm_c],
                })
            rep_const, _ = cbt.analyze_bench_telemetry(
                const_duty_recs,
                self.cfg,
                sources=[{"filename": "const.jsonl", "sha256": "0" * 64, "record_count": str(len(const_duty_recs))}],
                robot_config_sha256=self.catalog_sha256,
            )
            self.assertEqual(rep_const["motor_calibration"], {})
            self.assertIn("motor_fit_skipped", rep_const)
            self.assertEqual(sorted(rep_const["motor_fit_skipped"].keys()), ["left", "right"])

    def test_multi_file_seq_boundaries_do_not_report_false_gaps(self) -> None:
        with tempfile.TemporaryDirectory(prefix="bench_cmp_multi_") as tmp_dir:
            tmp = pathlib.Path(tmp_dir)
            file_a = tmp / "run_a.jsonl"
            file_b = tmp / "run_b.jsonl"
            file_spin = tmp / "run_spin.jsonl"
            file_gap = tmp / "run_gap.jsonl"

            raw_a = _synth_e03_drive_jsonl(80.0, 202.0)
            raw_b = _synth_e03_drive_jsonl(80.0, 202.0)
            file_a.write_text(raw_a, encoding="utf-8")
            file_b.write_text(raw_b, encoding="utf-8")

            # Single-file baseline vs paired 2-file straight runs (must sum to ~2x distance, NOT ~3x)
            recs_single, srcs_single = cbt.load_validated_telemetry([file_a])
            rep_single, _ = cbt.analyze_bench_telemetry(
                recs_single, self.cfg, sources=srcs_single, robot_config_sha256=self.catalog_sha256
            )
            records, sources = cbt.load_validated_telemetry([file_a, file_b])
            rep_clean, _ = cbt.analyze_bench_telemetry(
                records,
                self.cfg,
                sources=sources,
                robot_config_sha256=self.catalog_sha256,
            )
            self.assertEqual(rep_clean["safety"]["seq_gaps"], 0)
            od_single = rep_single["e03_drive_odometry"]
            od_pair = rep_clean["e03_drive_odometry"]
            self.assertAlmostEqual(
                float(od_pair["distance_m"]), 2.0 * float(od_single["distance_m"]), delta=0.01
            )
            self.assertAlmostEqual(
                float(od_pair["straight_distance_m"]), 2.0 * float(od_single["straight_distance_m"]), delta=0.01
            )
            self.assertAlmostEqual(
                float(od_pair["straight_heading_drift_deg"]),
                2.0 * float(od_single["straight_heading_drift_deg"]),
                delta=0.05,
            )

            # Separate spin log followed by separate straight log must NOT inject -spin into straight drift
            recs_full, _ = _synth_e03_straight_spin_records(self.cfg)
            spin_only_recs = [
                dict(r) for r in recs_full
                if float(r["cmd"][0]) * float(r["cmd"][1]) < -1e-6
            ]
            for idx_s, r_s in enumerate(spin_only_recs):
                r_s["seq"] = idx_s
            file_spin.write_text("\n".join(json.dumps(r) for r in spin_only_recs) + "\n", encoding="utf-8")
            recs_ss, srcs_ss = cbt.load_validated_telemetry([file_spin, file_a])
            rep_ss, _ = cbt.analyze_bench_telemetry(
                recs_ss, self.cfg, sources=srcs_ss, robot_config_sha256=self.catalog_sha256
            )
            self.assertEqual(rep_ss["safety"]["seq_gaps"], 0)
            self.assertAlmostEqual(
                float(rep_ss["e03_drive_odometry"]["straight_heading_drift_deg"]),
                float(od_single["straight_heading_drift_deg"]),
                delta=0.05,
            )
            self.assertGreater(abs(float(rep_ss["e03_drive_odometry"]["net_yaw_deg"])), 180.0)

            # A genuine intra-file seq jump in the second file must still be detected and printed in CLI stdout
            b_lines = [json.loads(ln) for ln in raw_b.splitlines() if ln.strip()]
            b_lines[3]["seq"] = int(b_lines[2]["seq"]) + 5
            for idx in range(4, len(b_lines)):
                b_lines[idx]["seq"] = int(b_lines[idx - 1]["seq"]) + 1
            file_gap.write_text("\n".join(json.dumps(r) for r in b_lines) + "\n", encoding="utf-8")
            recs_gap, srcs_gap = cbt.load_validated_telemetry([file_a, file_gap])
            rep_gap, _ = cbt.analyze_bench_telemetry(
                recs_gap,
                self.cfg,
                sources=srcs_gap,
                robot_config_sha256=self.catalog_sha256,
            )
            self.assertEqual(rep_gap["safety"]["seq_gaps"], 1)

            # A file that starts above seq 0 lost its beginning (firmware ring-buffer overflow)
            file_gap.write_text("\n".join(raw_b.splitlines()[3:]) + "\n", encoding="utf-8")
            recs_head, srcs_head = cbt.load_validated_telemetry([file_a, file_gap])
            rep_head, _ = cbt.analyze_bench_telemetry(
                recs_head,
                self.cfg,
                sources=srcs_head,
                robot_config_sha256=self.catalog_sha256,
            )
            self.assertEqual(rep_head["safety"]["seq_gaps"], 1)

            cfg_path = tmp / "cfg.json"
            cfg_path.write_text(json.dumps(self.cfg), encoding="utf-8")
            cli_gap = _run_cli(["--telemetry", str(file_a), str(file_gap), "--config", str(cfg_path)])
            self.assertEqual(cli_gap.returncode, 0, cli_gap.stderr)
            self.assertIn("seq_gaps=1", cli_gap.stdout)
            self.assertIn("estop=False", cli_gap.stdout)

            # Multi-file E02 BENCH boundary resets: tau > dt_s (0.08/0.09s) with file 1 ending mid-step on right
            # at >50 RPM and file 2 starting immediately with right-motor steps from rest at t_ms=0
            raw_e02_full = _synth_e02_jsonl(125.0, 0.05, 0.08, 118.0, 0.06, 0.09)
            e02_rows_all = [json.loads(ln) for ln in raw_e02_full.splitlines() if ln.strip()]
            e02_rows_a = [dict(r) for r in e02_rows_all]
            while (
                e02_rows_a
                and abs(float(e02_rows_a[-1]["cmd"][0])) < 1e-6
                and abs(float(e02_rows_a[-1]["cmd"][1])) < 1e-6
            ):
                e02_rows_a.pop()
            self.assertGreater(abs(float(e02_rows_a[-1]["rpm"][1])), 50.0)
            # Reorder e02_b so the right-motor half (starting from rest) runs first at t_ms=0, seq=0
            first_right_idx = next(i for i, r in enumerate(e02_rows_all) if abs(float(r["cmd"][1])) > 1e-6)
            e02_rows_b = [dict(r) for r in (e02_rows_all[first_right_idx:] + e02_rows_all[:first_right_idx])]
            for idx_b, row_b in enumerate(e02_rows_b):
                row_b["seq"] = idx_b
                row_b["t_ms"] = idx_b * 20
            e02_a = tmp / "e02_a.jsonl"
            e02_b = tmp / "e02_b.jsonl"
            e02_a.write_text("\n".join(json.dumps(r) for r in e02_rows_a) + "\n", encoding="utf-8")
            e02_b.write_text("\n".join(json.dumps(r) for r in e02_rows_b) + "\n", encoding="utf-8")
            recs_e1, srcs_e1 = cbt.load_validated_telemetry([e02_a])
            rep_e1, _ = cbt.analyze_bench_telemetry(
                recs_e1, self.cfg, sources=srcs_e1, robot_config_sha256=self.catalog_sha256
            )
            recs_eb1, srcs_eb1 = cbt.load_validated_telemetry([e02_b])
            rep_eb1, _ = cbt.analyze_bench_telemetry(
                recs_eb1, self.cfg, sources=srcs_eb1, robot_config_sha256=self.catalog_sha256
            )
            recs_e2, srcs_e2 = cbt.load_validated_telemetry([e02_a, e02_b])
            rep_e2, _ = cbt.analyze_bench_telemetry(
                recs_e2, self.cfg, sources=srcs_e2, robot_config_sha256=self.catalog_sha256
            )
            self.assertEqual(rep_e2["safety"]["seq_gaps"], 0)
            self.assertGreater(float(rep_e2["motor_calibration"]["right"]["tau_s"]), 0.025)
            for side_k in ("left", "right"):
                for metric_k in ("rms_err_calibrated_rpm", "rms_err_nominal_rpm"):
                    expected_rms = max(
                        float(rep_e1["e02_replay_residuals"][side_k][metric_k]),
                        float(rep_eb1["e02_replay_residuals"][side_k][metric_k]),
                    )
                    self.assertAlmostEqual(
                        float(rep_e2["e02_replay_residuals"][side_k][metric_k]),
                        expected_rms,
                        delta=0.15,
                    )


if __name__ == "__main__":
    unittest.main()
