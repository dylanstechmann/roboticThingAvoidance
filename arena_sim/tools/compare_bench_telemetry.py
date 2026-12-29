#!/usr/bin/env python3
"""Bench telemetry sim-vs-real comparator & Arena Sim caliper-bench/1 exporter.

Ingests Pico 2 ``telemetry-v1.json`` JSONL logs (either Virtual E02/E03 logs
from Arena Sim or physical bench logs once hardware exists) alongside a
``robot-config/1`` JSON, validates every record against ``tools/telemetry_schema.py``
(enforcing <=10 MiB/file, <=50 MiB total, valid UTF-8, and strict finite JSON
numbers without NaN/Infinity), fits per-side L/R motor models using
``tools/bench/fit_motor.py``, replays commanded profiles against nominal vs
fitted dynamics, and optionally emits an Arena Sim-ready ``caliper-bench/1`` JSON.

Example::

    python3 -B arena_sim/tools/compare_bench_telemetry.py \\
        --telemetry e02.jsonl e03.jsonl --config robot-config.json \\
        --out-report report.json --out-caliper caliper.json

Exit codes: ``0`` on success, ``2`` on input/schema/validation error, ``1`` on
unexpected runtime failure. Note that ``bench-telemetry-compare/1`` reports
per-file sequence gaps at ``report["safety"]["seq_gaps"]``, whereas Godot's
``arena-sim/e03-analysis/1`` exposes ``seq_gaps`` at the top level.
"""
from __future__ import annotations

import argparse
import hashlib
import importlib.util
import json
import math
import pathlib
import sys
from typing import Any

sys.dont_write_bytecode = True

REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
ARENA_SIM_ROOT = REPO_ROOT / "arena_sim"
DEFAULT_CATALOG_PATH = ARENA_SIM_ROOT / "project" / "data" / "arena-catalog.json"
TELEMETRY_SCHEMA_PATH = REPO_ROOT / "tools" / "telemetry_schema.py"
FIT_MOTOR_PATH = REPO_ROOT / "tools" / "bench" / "fit_motor.py"

COMPARE_SCHEMA = "bench-telemetry-compare/1"
CALIPER_SCHEMA = "caliper-bench/1"
MAX_TELEMETRY_BYTES = 10 * 1024 * 1024
MAX_TELEMETRY_TOTAL_BYTES = 50 * 1024 * 1024

try:
    from arena_sim.tools import train_modular_rl as tmr
except ImportError:
    if str(REPO_ROOT) not in sys.path:
        sys.path.insert(0, str(REPO_ROOT))
    from arena_sim.tools import train_modular_rl as tmr


def _load_mod(name: str, path: pathlib.Path) -> Any:
    spec = importlib.util.spec_from_file_location(name, path)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _reject_json_constant(token: str) -> Any:
    raise ValueError(f"Non-standard JSON constant {token!r} is not permitted")


def _is_finite_number(val: Any) -> bool:
    return isinstance(val, (int, float)) and not isinstance(val, bool) and math.isfinite(float(val))


def _require_finite_pair(rec: dict[str, Any], key: str, ctx: str) -> tuple[float, float]:
    pair = rec.get(key)
    if not isinstance(pair, (list, tuple)) or len(pair) < 2:
        raise tmr.ValidationError(f"Invalid telemetry-v1 record ({ctx}): missing 2-element '{key}' array")
    if not _is_finite_number(pair[0]) or not _is_finite_number(pair[1]):
        raise tmr.ValidationError(f"Invalid telemetry-v1 record ({ctx}): '{key}' entries must be finite numbers")
    return float(pair[0]), float(pair[1])


def _validate_record_numbers(rec: dict[str, Any], ctx: str, *, require_pwm: bool = True) -> None:
    if not isinstance(rec, dict):
        raise tmr.ValidationError(f"Invalid telemetry-v1 record ({ctx}): expected JSON object")
    if not _is_finite_number(rec.get("t_ms")):
        raise tmr.ValidationError(f"Invalid telemetry-v1 record ({ctx}): 't_ms' must be a finite number")
    _require_finite_pair(rec, "enc", ctx)
    _require_finite_pair(rec, "cmd", ctx)
    _require_finite_pair(rec, "rpm", ctx)
    if require_pwm or "pwm" in rec:
        _require_finite_pair(rec, "pwm", ctx)
    if rec.get("gyro_z") is not None and not _is_finite_number(rec["gyro_z"]):
        raise tmr.ValidationError(f"Invalid telemetry-v1 record ({ctx}): 'gyro_z' must be a finite number")
    if rec.get("vbat") is not None and not _is_finite_number(rec["vbat"]):
        raise tmr.ValidationError(f"Invalid telemetry-v1 record ({ctx}): 'vbat' must be a finite number")


def load_validated_telemetry(paths: list[pathlib.Path]) -> tuple[list[dict[str, Any]], list[dict[str, str]]]:
    telem_schema = _load_mod("telemetry_schema_cmp", TELEMETRY_SCHEMA_PATH)
    records: list[dict[str, Any]] = []
    sources: list[dict[str, str]] = []
    declared_total = 0
    for p in paths:
        if not p.is_file():
            raise tmr.ValidationError(f"Telemetry file not found: {p}")
        file_size = p.stat().st_size
        if file_size > MAX_TELEMETRY_BYTES:
            raise tmr.ValidationError(f"Telemetry file exceeds 10 MiB safety limit: {p.name}")
        declared_total += file_size
        if declared_total > MAX_TELEMETRY_TOTAL_BYTES:
            raise tmr.ValidationError(
                f"Combined telemetry inputs exceed {MAX_TELEMETRY_TOTAL_BYTES // (1024 * 1024)} MiB safety limit"
            )
    total_bytes = 0
    for p in paths:
        hasher = hashlib.sha256()
        file_bytes = 0
        file_records: list[dict[str, Any]] = []
        with p.open("rb") as fh:
            for line_no, raw_line in enumerate(fh, start=1):
                file_bytes += len(raw_line)
                total_bytes += len(raw_line)
                if file_bytes > MAX_TELEMETRY_BYTES:
                    raise tmr.ValidationError(f"Telemetry file exceeds 10 MiB safety limit: {p.name}")
                if total_bytes > MAX_TELEMETRY_TOTAL_BYTES:
                    raise tmr.ValidationError(
                        f"Combined telemetry inputs exceed {MAX_TELEMETRY_TOTAL_BYTES // (1024 * 1024)} MiB safety limit"
                    )
                hasher.update(raw_line)
                try:
                    ln = raw_line.decode("utf-8")
                except UnicodeDecodeError as exc:
                    raise tmr.ValidationError(f"Invalid UTF-8 in telemetry file {p.name} line {line_no}: {exc}") from exc
                if not ln.strip():
                    continue
                try:
                    rec = json.loads(ln, parse_constant=_reject_json_constant)
                except ValueError as exc:
                    raise tmr.ValidationError(f"Invalid JSON in {p.name} line {line_no}: {exc}") from exc
                if not isinstance(rec, dict):
                    raise tmr.ValidationError(f"Invalid telemetry-v1 record in {p.name}: line {line_no}: expected object")
                probs = telem_schema.validate(rec)
                if probs:
                    raise tmr.ValidationError(f"Invalid telemetry-v1 record in {p.name}: line {line_no}: {probs[0]}")
                _validate_record_numbers(rec, f"{p.name} line {line_no}", require_pwm=True)
                file_records.append(rec)
        if not file_records:
            raise tmr.ValidationError(f"Telemetry file is empty: {p.name}")
        records.extend(file_records)
        sources.append({
            "filename": p.name,
            "sha256": hasher.hexdigest(),
            "record_count": str(len(file_records)),
        })
    return records, sources


def _simulate_first_order_rpm(
    records: list[dict[str, Any]],
    side_idx: int,
    k_rpm: float,
    deadband: float,
    tau_s: float,
    *,
    reset_indices: set[int] | None = None,
) -> list[float]:
    eff_tau = max(0.005, float(tau_s))
    db = max(0.0, min(0.9, float(deadband)))
    rpm = 0.0
    out: list[float] = []
    prev_t: float | None = None
    for idx, rec in enumerate(records):
        if reset_indices and idx in reset_indices:
            rpm = 0.0
            prev_t = None
        t_ms = float(rec["t_ms"])
        dt_s = 0.02 if prev_t is None else max(0.001, min(0.25, (t_ms - prev_t) * 0.001))
        prev_t = t_ms
        duty = float(rec["cmd"][side_idx])
        if abs(duty) <= db:
            target = 0.0
        else:
            sign = 1.0 if duty > 0.0 else -1.0
            target = sign * k_rpm * (abs(duty) - db)
        alpha = min(1.0, dt_s / eff_tau)
        rpm += (target - rpm) * alpha
        out.append(rpm)
    return out


def _rms_err(actual: list[float], predicted: list[float]) -> float:
    if not actual:
        return 0.0
    sq = sum((a - b) * (a - b) for a, b in zip(actual, predicted))
    return math.sqrt(sq / len(actual))


def _integrate_drive_odometry(
    records: list[dict[str, Any]],
    wheel_diameter_mm: float,
    track_mm: float,
    counts_per_rev_x1: int,
    *,
    reset_indices: set[int] | None = None,
    validate: bool = True,
) -> dict[str, float]:
    if validate:
        for idx, rec in enumerate(records, start=1):
            _validate_record_numbers(rec, f"drive record #{idx}", require_pwm=False)
    if len(records) < 2:
        return {"distance_m": 0.0, "net_yaw_deg": 0.0, "end_x_m": 0.0, "end_y_m": 0.0, "drive_records": float(len(records))}
    wheel_r_m = 0.5 * wheel_diameter_mm * 0.001
    track_m = max(0.05, track_mm * 0.001)
    m_per_count = (math.tau * wheel_r_m) / max(1.0, float(counts_per_rev_x1))
    x = 0.0
    y = 0.0
    th = 0.0
    dist = 0.0
    straight_dist = 0.0
    straight_yaw_rad = 0.0
    spin_yaw_rad = 0.0
    gyro_yaw_rad = 0.0
    has_gyro = False
    has_prev = False
    prev_l = 0
    prev_r = 0
    prev_t_ms = 0.0
    for idx, rec in enumerate(records):
        if reset_indices and idx in reset_indices:
            has_prev = False
        cl = int(rec["enc"][0])
        cr = int(rec["enc"][1])
        t_ms = float(rec["t_ms"])
        if not has_prev:
            prev_l, prev_r = cl, cr
            prev_t_ms = t_ms
            has_prev = True
            continue
        dt_s = max(0.0, min(0.25, (t_ms - prev_t_ms) * 0.001))
        prev_t_ms = t_ms
        dl = (cl - prev_l) * m_per_count
        dr = (cr - prev_r) * m_per_count
        prev_l, prev_r = cl, cr
        ds = 0.5 * (dl + dr)
        dth = (dr - dl) / track_m
        mid = th + 0.5 * dth
        x += ds * math.cos(mid)
        y += ds * math.sin(mid)
        th += dth
        dist += abs(ds)
        cmd = rec.get("cmd", [0.0, 0.0])
        cl_cmd = float(cmd[0]) if len(cmd) >= 2 else 0.0
        cr_cmd = float(cmd[1]) if len(cmd) >= 2 else 0.0
        if cl_cmd * cr_cmd > 1e-6:
            straight_dist += abs(ds)
            straight_yaw_rad += dth
        elif cl_cmd * cr_cmd < -1e-6:
            spin_yaw_rad += dth
        if "gyro_z" in rec and rec["gyro_z"] is not None:
            has_gyro = True
            gyro_yaw_rad += float(rec["gyro_z"]) * dt_s
    out = {
        "distance_m": round(dist, 4),
        "net_yaw_deg": round(math.degrees(th), 3),
        "end_x_m": round(x, 4),
        "end_y_m": round(y, 4),
        "straight_distance_m": round(straight_dist, 4),
        "straight_heading_drift_deg": round(math.degrees(straight_yaw_rad), 3),
        "spin_net_yaw_deg": round(math.degrees(spin_yaw_rad), 3),
        "spin_yaw_error_vs_360_deg": round(abs(abs(math.degrees(spin_yaw_rad)) - 360.0), 3) if abs(spin_yaw_rad) > 0.25 else 0.0,
        "drive_records": float(len(records)),
    }
    if has_gyro:
        out["gyro_integrated_yaw_deg"] = round(math.degrees(gyro_yaw_rad), 3)
        out["encoder_vs_gyro_yaw_diff_deg"] = round(math.degrees(th - gyro_yaw_rad), 3)
    return out


def analyze_bench_telemetry(
    records: list[dict[str, Any]],
    robot_cfg: dict[str, Any],
    *,
    sources: list[dict[str, str]],
    robot_config_sha256: str,
    source_kind: str = "synthetic_virtual_bench",
    reference_yaw_deg: float | None = None,
) -> tuple[dict[str, Any], dict[str, Any]]:
    for idx, rec in enumerate(records, start=1):
        _validate_record_numbers(rec, f"record #{idx}", require_pwm=False)
    if reference_yaw_deg is not None and not _is_finite_number(reference_yaw_deg):
        raise tmr.ValidationError(f"reference_yaw_deg must be finite (got {reference_yaw_deg!r})")
    fit_motor = _load_mod("fit_motor_cmp", FIT_MOTOR_PATH)

    boundary_indices: set[int] = set()
    if sources:
        counts: list[int] = []
        valid_counts = True
        for src in sources:
            try:
                cnt = int(src.get("record_count", ""))
            except (TypeError, ValueError):
                valid_counts = False
                break
            if cnt < 0:
                valid_counts = False
                break
            counts.append(cnt)
        if valid_counts and sum(counts) == len(records):
            offset = 0
            for cnt in counts[:-1]:
                offset += cnt
                boundary_indices.add(offset)

    bench_recs: list[dict[str, Any]] = []
    drive_recs: list[dict[str, Any]] = []
    bench_resets: set[int] = set()
    drive_resets: set[int] = set()
    need_bench_reset = False
    need_drive_reset = False
    for rec_idx, r in enumerate(records):
        if rec_idx in boundary_indices:
            need_bench_reset = True
            need_drive_reset = True
        mode_val = r.get("mode")
        if mode_val == "BENCH":
            if need_bench_reset and bench_recs:
                bench_resets.add(len(bench_recs))
            need_bench_reset = False
            bench_recs.append(r)
        elif mode_val == "DRIVE":
            if need_drive_reset and drive_recs:
                drive_resets.add(len(drive_recs))
            need_drive_reset = False
            drive_recs.append(r)

    nom_k = float(robot_cfg["motor_no_load_rpm"])
    nom_tau = 0.05
    wheel_d_mm = float(robot_cfg["wheel_diameter_mm"])
    track_mm = float(robot_cfg["track_mm"])
    cpr_x1 = max(1, int(round(float(robot_cfg["motor_output_cpr"]) * 0.25)))

    motor_cal_sides: dict[str, dict[str, Any]] = {}
    motor_fit_skipped: dict[str, str] = {}
    replay_metrics: dict[str, dict[str, float]] = {}

    for side_idx, side_name in ((0, "left"), (1, "right")):
        if not bench_recs:
            continue
        try:
            fitted = fit_motor.fit(bench_recs, side_name)
        except (ValueError, ZeroDivisionError) as exc:
            motor_fit_skipped[side_name] = f"{type(exc).__name__}: {exc}"
            continue
        k_fit = float(fitted["k_rpm_per_duty"])
        db_fit = max(0.0, float(fitted["deadband_duty"]))
        tau_fit = float(fitted["tau_s"]) if fitted.get("tau_s") is not None else nom_tau
        rms_fit_raw = float(fitted["rms_residual_rpm"])
        if not (_is_finite_number(k_fit) and _is_finite_number(db_fit) and _is_finite_number(tau_fit) and _is_finite_number(rms_fit_raw)):
            motor_fit_skipped[side_name] = "non-finite motor calibration fit parameter"
            continue

        motor_cal_sides[side_name] = {
            "schema": "motor-calibration/v1",
            "side": side_name,
            "k_rpm_per_duty": round(k_fit, 3),
            "deadband_duty": round(db_fit, 4),
            "tau_s": round(tau_fit, 4),
            "rms_residual_rpm": round(rms_fit_raw, 3),
        }

        # Compare logged RPM against nominal uncalibrated vs fitted first-order replay over active steps
        active_indices = [i for i, r in enumerate(bench_recs) if abs(float(r["cmd"][side_idx])) > 1e-6]
        if active_indices:
            sim_nom = _simulate_first_order_rpm(
                bench_recs, side_idx, nom_k, 0.0, nom_tau, reset_indices=bench_resets
            )
            sim_fit = _simulate_first_order_rpm(
                bench_recs, side_idx, k_fit, db_fit, tau_fit, reset_indices=bench_resets
            )
            actual = [float(bench_recs[i]["rpm"][side_idx]) for i in active_indices]
            nom_sub = [sim_nom[i] for i in active_indices]
            fit_sub = [sim_fit[i] for i in active_indices]
            err_nom = _rms_err(actual, nom_sub)
            err_fit = _rms_err(actual, fit_sub)
            reduction_pct = ((err_nom - err_fit) / err_nom * 100.0) if err_nom > 1e-6 else 0.0

            # Also compute steady-state residual directly across fit_motor segments
            segs = fit_motor.segments(bench_recs, side_name)
            ss_actual: list[float] = []
            ss_nom: list[float] = []
            ss_fit: list[float] = []
            for seg in segs:
                d_val = float(seg["duty"])
                ss_actual.append(float(fit_motor.steady_rpm(seg, side_name)))
                ss_nom.append(nom_k * d_val)
                ss_fit.append(
                    0.0 if abs(d_val) <= db_fit else math.copysign(k_fit * (abs(d_val) - db_fit), d_val)
                )
            ss_err_nom = _rms_err(ss_actual, ss_nom)
            ss_err_fit = _rms_err(ss_actual, ss_fit)
            ss_red_pct = ((ss_err_nom - ss_err_fit) / ss_err_nom * 100.0) if ss_err_nom > 1e-6 else 0.0
            replay_metrics[side_name] = {
                "active_samples": float(len(active_indices)),
                "rms_err_nominal_rpm": round(err_nom, 3),
                "rms_err_calibrated_rpm": round(err_fit, 3),
                "rms_error_reduction_pct": round(reduction_pct, 2),
                "steady_state_rms_nominal_rpm": round(ss_err_nom, 3),
                "steady_state_rms_calibrated_rpm": round(ss_err_fit, 3),
                "steady_state_reduction_pct": round(ss_red_pct, 2),
            }

    asymmetry: dict[str, float] = {}
    if "left" in motor_cal_sides and "right" in motor_cal_sides:
        kl = float(motor_cal_sides["left"]["k_rpm_per_duty"])
        kr = float(motor_cal_sides["right"]["k_rpm_per_duty"])
        dbl = float(motor_cal_sides["left"]["deadband_duty"])
        dbr = float(motor_cal_sides["right"]["deadband_duty"])
        mean_k = 0.5 * (kl + kr)
        asymmetry = {
            "k_delta_rpm_per_duty": round(kl - kr, 3),
            "k_asymmetry_pct": round(abs(kl - kr) / max(1e-6, mean_k) * 100.0, 2),
            "deadband_delta_duty": round(dbl - dbr, 4),
        }

    drive_summary = (
        _integrate_drive_odometry(
            drive_recs,
            wheel_d_mm,
            track_mm,
            cpr_x1,
            reset_indices=drive_resets,
            validate=False,
        )
        if drive_recs
        else None
    )
    if drive_recs:
        l_err = _rms_err([float(r["rpm"][0]) for r in drive_recs], [float(r["cmd"][0]) for r in drive_recs])
        r_err = _rms_err([float(r["rpm"][1]) for r in drive_recs], [float(r["cmd"][1]) for r in drive_recs])
        assert drive_summary is not None
        drive_summary["cmd_vs_meas_rms_rpm_l"] = round(l_err, 3)
        drive_summary["cmd_vs_meas_rms_rpm_r"] = round(r_err, 3)
        if reference_yaw_deg is not None:
            ref_deg = float(reference_yaw_deg)
            drive_summary["reference_yaw_deg"] = round(ref_deg, 3)
            drive_summary["encoder_vs_reference_yaw_diff_deg"] = round(
                float(drive_summary["net_yaw_deg"]) - ref_deg, 3
            )
            spin_deg = float(drive_summary.get("spin_net_yaw_deg", 0.0))
            if abs(spin_deg) > 45.0 and abs(ref_deg) > 45.0 and (spin_deg * ref_deg > 0.0):
                drive_summary["suggested_track_mm"] = round(track_mm * (spin_deg / ref_deg), 2)

    stop_reason_set: set[str] = set()
    estop_triggered = False
    seq_gaps = 0
    # Each file starts at seq 0. The firmware ring buffer drops its oldest records first, so a
    # file that starts higher has lost its beginning and counts as a gap.
    next_seq = 0
    for rec_idx, r in enumerate(records):
        if rec_idx in boundary_indices:
            next_seq = 0
        if bool(r.get("estop", False)):
            estop_triggered = True
        sr_val = r.get("stop_reason")
        if isinstance(sr_val, str):
            sr_clean = sr_val.strip()
            if sr_clean:
                stop_reason_set.add(sr_clean)
        seq_val = r.get("seq")
        if _is_finite_number(seq_val):
            cur_seq = int(round(float(seq_val)))
            if cur_seq != next_seq:
                seq_gaps += 1
            next_seq = cur_seq + 1
    stop_reasons = sorted(stop_reason_set)

    disclaimer = (
        "Synthetic virtual-bench comparison — not physical Pico 2 hardware validation."
        if source_kind == "synthetic_virtual_bench"
        else "User-supplied bench telemetry comparison; verify bus voltage, temperature, and floor surface before competition."
    )

    report: dict[str, Any] = {
        "schema": COMPARE_SCHEMA,
        "source_kind": source_kind,
        "disclaimer": disclaimer,
        "robot_config_sha256": robot_config_sha256,
        "sources": sources,
        "record_counts": {
            "total": len(records),
            "bench": len(bench_recs),
            "drive": len(drive_recs),
        },
        "safety": {
            "estop_triggered": estop_triggered,
            "stop_reasons": stop_reasons,
            "seq_gaps": seq_gaps,
        },
        "motor_calibration": motor_cal_sides,
        "lr_asymmetry": asymmetry,
        "e02_replay_residuals": replay_metrics,
        "e03_drive_odometry": drive_summary,
    }
    if motor_fit_skipped:
        report["motor_fit_skipped"] = motor_fit_skipped

    caliper_payload: dict[str, Any] = {
        "schema": CALIPER_SCHEMA,
        "robot": {
            "track_mm": round(track_mm, 2),
            "wheel_diameter_mm": round(wheel_d_mm, 2),
            "surface_mu": round(float(robot_cfg["surface_mu"]), 3),
        },
        "motor_calibration": {
            side: {
                "k_rpm_per_duty": vals["k_rpm_per_duty"],
                "deadband_duty": vals["deadband_duty"],
                "tau_s": vals["tau_s"],
                "rms_residual_rpm": vals["rms_residual_rpm"],
            }
            for side, vals in motor_cal_sides.items()
        },
        "provenance": {
            "source_kind": source_kind,
            "disclaimer": disclaimer,
            "source_sha256": [s["sha256"] for s in sources],
        },
    }
    return report, caliper_payload


def _parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        formatter_class=argparse.RawDescriptionHelpFormatter,
        description=(
            "Compare Pico 2 E02/E03 telemetry-v1 JSONL logs (<=10 MiB/file, <=50 MiB total, "
            "strict finite UTF-8 JSON) against nominal vs fitted simulation models."
        ),
        epilog=(
            "Example:\n"
            "  python3 -B arena_sim/tools/compare_bench_telemetry.py "
            "--telemetry e02.jsonl e03.jsonl --config robot-config.json "
            "--out-report report.json --out-caliper caliper.json\n\n"
            "Exit codes: 0=ok, 2=validation/schema error, 1=unexpected error.\n"
            "Per-file sequence gaps are reported at report['safety']['seq_gaps'] "
            "(vs top-level seq_gaps in Godot's arena-sim/e03-analysis/1)."
        ),
    )
    parser.add_argument("--telemetry", nargs="+", required=True, help="One or more telemetry-v1.json JSONL log paths.")
    parser.add_argument("--config", required=True, help="Path to robot-config/1 JSON file.")
    parser.add_argument("--catalog", default=str(DEFAULT_CATALOG_PATH), help="Path to arena-catalog.json.")
    parser.add_argument(
        "--source-kind",
        default="synthetic_virtual_bench",
        choices=["synthetic_virtual_bench", "physical_bench_hardware"],
        help="Honest provenance tag for input telemetry logs.",
    )
    parser.add_argument("--out-report", default=None, help="Optional JSON path for bench-telemetry-compare/1 report.")
    parser.add_argument("--out-caliper", default=None, help="Optional JSON path for Arena Sim caliper-bench/1 import.")
    parser.add_argument(
        "--reference-yaw-deg",
        type=float,
        default=None,
        help=(
            "Optional externally measured net yaw (deg, e.g. gyro/protractor) for E03 "
            "encoder-vs-reference yaw diff and suggested_track_mm in --out-report only "
            "(not written to --out-caliper; suggested_track_mm requires |spin_net_yaw_deg| > 45 deg, "
            "|reference_yaw_deg| > 45 deg, and matching signs)."
        ),
    )
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    try:
        args = _parse_args(argv)
        if args.reference_yaw_deg is not None and not _is_finite_number(args.reference_yaw_deg):
            raise tmr.ValidationError(f"--reference-yaw-deg must be finite (got {args.reference_yaw_deg!r})")
        catalog, cat_sha = tmr.load_catalog(pathlib.Path(args.catalog))
        robot_cfg, cfg_sha = tmr.load_and_validate_robot_config(pathlib.Path(args.config), catalog, cat_sha)
        records, sources = load_validated_telemetry([pathlib.Path(p) for p in args.telemetry])
        report, caliper = analyze_bench_telemetry(
            records,
            robot_cfg,
            sources=sources,
            robot_config_sha256=cfg_sha,
            source_kind=args.source_kind,
            reference_yaw_deg=args.reference_yaw_deg,
        )

        rep_text = json.dumps(report, indent=2, sort_keys=True, ensure_ascii=True, allow_nan=False) + "\n"
        tmr._assert_no_forbidden_tokens(rep_text, "bench comparison report")
        if args.out_report:
            out_r = pathlib.Path(args.out_report)
            out_r.parent.mkdir(parents=True, exist_ok=True)
            out_r.write_text(rep_text, encoding="utf-8")

        if args.out_caliper:
            cal_text = json.dumps(caliper, indent=2, sort_keys=True, ensure_ascii=True, allow_nan=False) + "\n"
            tmr._assert_no_forbidden_tokens(cal_text, "caliper-bench/1 JSON")
            out_c = pathlib.Path(args.out_caliper)
            out_c.parent.mkdir(parents=True, exist_ok=True)
            out_c.write_text(cal_text, encoding="utf-8")

        safety = report["safety"]
        stops_suffix = f" stop_reasons={safety['stop_reasons']}" if safety["stop_reasons"] else ""
        skipped_sides = report.get("motor_fit_skipped", {})
        skipped_suffix = f" skipped_sides={sorted(skipped_sides.keys())}" if skipped_sides else ""
        print(
            f"COMPARED: total={report['record_counts']['total']} bench={report['record_counts']['bench']} "
            f"drive={report['record_counts']['drive']} fitted_sides={sorted(report['motor_calibration'].keys())} "
            f"estop={safety['estop_triggered']} seq_gaps={safety['seq_gaps']}{stops_suffix}{skipped_suffix}",
            flush=True,
        )
        return 0
    except tmr.ValidationError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2
    except Exception as exc:
        print(f"ERROR: Unexpected failure: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
