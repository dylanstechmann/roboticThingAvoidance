#!/usr/bin/env python3
"""Parallel headless 120 Hz Jolt benchmark runner & CRN comparator for arena_sim.

Executes arena_sim/tools/live_mission_sweep.gd across configurable worlds,
obstacle presets, robot configurations, controllers, custom RL policies, and
evaluation seeds, then aggregates exact GM2 V3.1 synthetic metrics, contact
hotspot clusters, and paired Common-Random-Numbers (CRN) diffs.

All outputs are explicitly labeled as synthetic 120 Hz Jolt simulation results
for a personal hobby/learning project — not physically measured or
competition-qualified hardware performance.
"""

from __future__ import annotations

import argparse
import concurrent.futures
import csv
import io
import json
import os
import re
import statistics
import subprocess
import sys
import tempfile
from collections import Counter
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any, Callable, Sequence

REPO_ROOT = Path(__file__).resolve().parents[2]
PROJECT_DIR = REPO_ROOT / "arena_sim" / "project"
SWEEP_SCRIPT = REPO_ROOT / "arena_sim" / "tools" / "live_mission_sweep.gd"
INSTALL_GODOT = REPO_ROOT / "arena_sim" / "tools" / "install_godot.sh"

PROVENANCE_META: dict[str, str] = {
    "schema": "arena-sim/benchmark-report/1",
    "kind": "synthetic_jolt_120hz_headless_sweep",
    "engine": "Godot 4.7.2-stable + Jolt Physics (120 Hz fixed step)",
    "project_framing": (
        "AI-assisted digital simulation for personal hobby/learning project — "
        "not a physically measured or competition-qualified robot."
    ),
    "obstacle_preset_note": (
        "single_plush (~5.0 x 4.2 x 4.0 in) is estimated from the GM2 Appendix E "
        "field photo and Melissa & Doug #9168 4-pack ASIN B00EX5K1GG (not caliper-measured)."
    ),
}

_RESULT_RE = re.compile(
    r"^RESULT\s+"
    r"seed=(?P<seed>-?\d+)\s+"
    r"t=(?P<t>[0-9.]+)\s+"
    r"phase=(?P<phase>\S+)\s+"
    r"stop=(?P<stop>.*?)\s+"
    r"laps=(?P<laps>-?\d+)\s+"
    r"exch=(?P<exch>.*?)\s+"
    r"parked=(?P<parked>true|false)\s+"
    r"(?:park_ov=(?P<park_ov>-?\d+)%\s+)?"
    r"recoveries=(?P<recoveries>-?\d+)\s+"
    r"longest_still_s=(?P<longest_still_s>[0-9.]+)\s+"
    r"lv=(?P<lv>-?\d+)\s+"
    r"pts=(?P<pts>-?\d+)/390\s+"
    r"wc=\[(?P<wc>[^\]]*)\]\s+"
    r"vc=\[(?P<vc>[^\]]*)\]\s+"
    r"preset=(?P<preset>\S*)"
)

_HOTSPOT_RE = re.compile(
    r"^HOTSPOT\s+"
    r"seed=(?P<seed>-?\d+)\s+"
    r"kind=(?P<kind>wall|vehicle)\s+"
    r"t=(?P<t>[0-9.]+)\s+"
    r"lap=(?P<lap>-?\d+)\s+"
    r"phase=(?P<phase>\S+)\s+"
    r"x=(?P<x>-?[0-9.]+)\s+"
    r"y=(?P<y>-?[0-9.]+)\s+"
    r"yaw_deg=(?P<yaw_deg>-?[0-9.]+)"
)


@dataclass(frozen=True)
class SuiteSpec:
    label: str
    world_id: str
    obstacle_preset: str
    seeds: tuple[int, ...]
    mode: str = "classical"
    policy_path: str = ""
    chassis_id: str = ""
    mechanism_id: str = ""
    motor_id: str = ""
    wheel_id: str = ""
    sensor_suite_id: str = ""
    track_mm: float = -1.0
    divider_variant: str = ""
    wall_thickness_in: float = -1.0
    noise_profile: str = ""
    trace_contacts: bool = False


@dataclass
class HotspotEvent:
    seed: int
    kind: str
    t_s: float
    lap: int
    phase: str
    x_in: float
    y_in: float
    yaw_deg: float
    zone: str


@dataclass
class EpisodeResult:
    seed: int
    sim_time_s: float
    phase: str
    stop_reason: str
    laps: int
    exchange_result: str
    parked: bool
    park_overlap_pct: int
    recoveries: int
    longest_still_s: float
    line_violations: int
    total_pts: int
    wall_contacts: list[int]
    vehicle_contacts: list[int]
    obstacle_preset: str
    hotspots: list[HotspotEvent] = field(default_factory=list)


def parse_seeds(expr: str) -> list[int]:
    """Parse a seed specification like '100-119' or '100-104,108,112'."""
    text = expr.strip()
    if not text:
        raise ValueError("Seed list cannot be empty")
    seeds: list[int] = []
    seen: set[int] = set()
    for part in text.split(","):
        tok = part.strip()
        if not tok:
            raise ValueError(f"Empty token in seed specification: {expr!r}")
        if "-" in tok:
            bounds = tok.split("-")
            if len(bounds) != 2 or not bounds[0].strip().isdigit() or not bounds[1].strip().isdigit():
                raise ValueError(f"Invalid seed range token: {tok!r}")
            lo, hi = int(bounds[0].strip()), int(bounds[1].strip())
            if lo < 0 or hi < lo:
                raise ValueError(f"Seed range must satisfy 0 <= lo <= hi, got {tok!r}")
            for val in range(lo, hi + 1):
                if val not in seen:
                    seen.add(val)
                    seeds.append(val)
        else:
            if not tok.isdigit():
                raise ValueError(f"Invalid seed integer token: {tok!r}")
            val = int(tok)
            if val not in seen:
                seen.add(val)
                seeds.append(val)
    if not seeds:
        raise ValueError(f"No seeds parsed from {expr!r}")
    return seeds


def classify_arena_zone(x_in: float, y_in: float, phase: str = "") -> str:
    """Classify an (x, y) arena coordinate in inches into a GM2 V3.1 field zone."""
    if phase in ("TO_PIT", "EXCHANGE", "EXIT_PIT", "PARK") and x_in < 24.0:
        return "pit_lane_boxes"
    if x_in < 24.0:
        return "pit_lane_boxes"
    if x_in < 36.0:
        return "west_channel_doorways"
    if x_in < 44.0:
        return "west_hairpin"
    if x_in > 80.0:
        return "east_hairpin"
    if y_in < 24.0:
        if y_in <= 8.2:
            return "low_straight_south_wall"
        if y_in >= 17.4:
            return "low_straight_center_divider"
        return "low_straight_mid"
    if y_in >= 39.8:
        return "high_straight_north_wall"
    if y_in <= 30.6:
        return "high_straight_center_divider"
    return "high_straight_mid"


def _parse_int_list(raw: str) -> list[int]:
    txt = raw.strip()
    if not txt:
        return []
    return [int(item.strip()) for item in txt.split(",") if item.strip()]


def parse_sweep_output(stdout_text: str) -> EpisodeResult:
    """Parse RESULT and optional HOTSPOT lines from live_mission_sweep.gd output."""
    hotspots: list[HotspotEvent] = []
    result_match: re.Match[str] | None = None
    for raw_line in stdout_text.splitlines():
        line = raw_line.strip()
        if line.startswith("HOTSPOT "):
            hm = _HOTSPOT_RE.match(line)
            if hm:
                x_v = float(hm.group("x"))
                y_v = float(hm.group("y"))
                ph = hm.group("phase")
                hotspots.append(
                    HotspotEvent(
                        seed=int(hm.group("seed")),
                        kind=hm.group("kind"),
                        t_s=float(hm.group("t")),
                        lap=int(hm.group("lap")),
                        phase=ph,
                        x_in=x_v,
                        y_in=y_v,
                        yaw_deg=float(hm.group("yaw_deg")),
                        zone=classify_arena_zone(x_v, y_v, ph),
                    )
                )
        elif line.startswith("RESULT "):
            rm = _RESULT_RE.match(line)
            if rm:
                result_match = rm
    if result_match is None:
        raise ValueError("No valid RESULT line found in live_mission_sweep.gd output")
    park_ov_str = result_match.group("park_ov")
    return EpisodeResult(
        seed=int(result_match.group("seed")),
        sim_time_s=float(result_match.group("t")),
        phase=result_match.group("phase"),
        stop_reason=result_match.group("stop"),
        laps=int(result_match.group("laps")),
        exchange_result=result_match.group("exch"),
        parked=(result_match.group("parked") == "true"),
        park_overlap_pct=int(park_ov_str) if park_ov_str is not None else 0,
        recoveries=int(result_match.group("recoveries")),
        longest_still_s=float(result_match.group("longest_still_s")),
        line_violations=int(result_match.group("lv")),
        total_pts=int(result_match.group("pts")),
        wall_contacts=_parse_int_list(result_match.group("wc")),
        vehicle_contacts=_parse_int_list(result_match.group("vc")),
        obstacle_preset=result_match.group("preset"),
        hotspots=hotspots,
    )


def aggregate_suite(spec: SuiteSpec, episodes: Sequence[EpisodeResult]) -> dict[str, Any]:
    """Compute summary metrics and hotspot clusters for a completed suite."""
    ordered = sorted(episodes, key=lambda ep: ep.seed)
    n = len(ordered)
    if n == 0:
        raise ValueError(f"Suite {spec.label!r} produced zero episode results")

    pts_list = [ep.total_pts for ep in ordered]
    done_eps = [ep for ep in ordered if ep.phase == "DONE"]
    exch_done = sum(1 for ep in ordered if ep.exchange_result == "done")
    parked_cnt = sum(1 for ep in ordered if ep.parked)
    zero_rec = sum(1 for ep in ordered if ep.recoveries == 0)
    zero_wc = sum(1 for ep in ordered if sum(ep.wall_contacts) == 0)
    zero_vc = sum(1 for ep in ordered if sum(ep.vehicle_contacts) == 0)
    perfect_390 = sum(1 for ep in ordered if ep.total_pts == 390)
    total_lv = sum(ep.line_violations for ep in ordered)
    zero_lv = sum(1 for ep in ordered if ep.line_violations == 0)

    wall_zones: Counter[str] = Counter()
    veh_zones: Counter[str] = Counter()
    for ep in ordered:
        for hs in ep.hotspots:
            key = f"{hs.zone} ({hs.phase})"
            if hs.kind == "wall":
                wall_zones[key] += 1
            else:
                veh_zones[key] += 1

    return {
        "label": spec.label,
        "spec": asdict(spec),
        "n": n,
        "done": len(done_eps),
        "exch_done": exch_done,
        "parked": parked_cnt,
        "zero_recoveries": zero_rec,
        "zero_wall_contacts": zero_wc,
        "zero_vehicle_contacts": zero_vc,
        "perfect_390": perfect_390,
        "mean_score": round(statistics.fmean(pts_list), 2),
        "median_score": round(float(statistics.median(pts_list)), 2),
        "min_score": min(pts_list),
        "max_score": max(pts_list),
        "mean_done_time_s": round(statistics.fmean([ep.sim_time_s for ep in done_eps]), 2) if done_eps else None,
        "total_line_violations": total_lv,
        "zero_line_violations": zero_lv,
        "top_wall_hotspots": [{"zone_phase": k, "count": v} for k, v in wall_zones.most_common(6)],
        "top_vehicle_hotspots": [{"zone_phase": k, "count": v} for k, v in veh_zones.most_common(6)],
        "episodes": [asdict(ep) for ep in ordered],
    }


def compare_reports(baseline: dict[str, Any], candidate: dict[str, Any]) -> list[dict[str, Any]]:
    """Compute paired Common-Random-Numbers (CRN) deltas between two benchmark reports."""
    base_by_label = {str(s["label"]): s for s in baseline.get("suites", [])}
    rows: list[dict[str, Any]] = []
    for cand_s in candidate.get("suites", []):
        label = str(cand_s["label"])
        base_s = base_by_label.get(label)
        if base_s is None:
            continue
        base_eps = {int(ep["seed"]): ep for ep in base_s.get("episodes", [])}
        cand_eps = {int(ep["seed"]): ep for ep in cand_s.get("episodes", [])}
        shared_seeds = sorted(set(base_eps.keys()) & set(cand_eps.keys()))
        if not shared_seeds:
            continue
        deltas = [int(cand_eps[s]["total_pts"]) - int(base_eps[s]["total_pts"]) for s in shared_seeds]
        wins = sum(1 for d in deltas if d > 0)
        ties = sum(1 for d in deltas if d == 0)
        losses = sum(1 for d in deltas if d < 0)
        base_done = sum(1 for s in shared_seeds if base_eps[s]["phase"] == "DONE")
        cand_done = sum(1 for s in shared_seeds if cand_eps[s]["phase"] == "DONE")
        base_wc0 = sum(1 for s in shared_seeds if sum(base_eps[s]["wall_contacts"]) == 0)
        cand_wc0 = sum(1 for s in shared_seeds if sum(cand_eps[s]["wall_contacts"]) == 0)
        rows.append(
            {
                "label": label,
                "paired_seeds": len(shared_seeds),
                "baseline_mean": round(statistics.fmean([int(base_eps[s]["total_pts"]) for s in shared_seeds]), 2),
                "candidate_mean": round(statistics.fmean([int(cand_eps[s]["total_pts"]) for s in shared_seeds]), 2),
                "mean_delta": round(statistics.fmean(deltas), 2),
                "done_delta": cand_done - base_done,
                "wc0_delta": cand_wc0 - base_wc0,
                "wins": wins,
                "ties": ties,
                "losses": losses,
                "max_gain": max(deltas),
                "max_drop": min(deltas),
                "regressed_seeds": [s for s, d in zip(shared_seeds, deltas) if d < 0],
            }
        )
    return rows


def build_preset_suites(preset_name: str, trace_contacts: bool = False) -> list[SuiteSpec]:
    """Return built-in multi-world live-physics benchmark suites."""
    clean = preset_name.strip().lower()
    if clean == "quick":
        return [
            SuiteSpec("ccw_cls", "world-ccw-line-sq-adv-align", "single_plush", (100, 101, 102, 103), "classical", trace_contacts=trace_contacts),
            SuiteSpec("ccw_rl", "world-ccw-line-sq-adv-align", "single_plush", (100, 101, 102, 103), "rl_single_plush_policy", trace_contacts=trace_contacts),
        ]
    if clean == "core":
        s20 = tuple(range(100, 120))
        s10 = tuple(range(100, 110))
        return [
            SuiteSpec("ccw_cls", "world-ccw-line-sq-adv-align", "single_plush", s20, "classical", trace_contacts=trace_contacts),
            SuiteSpec("ccw_rl", "world-ccw-line-sq-adv-align", "single_plush", s20, "rl_single_plush_policy", trace_contacts=trace_contacts),
            SuiteSpec("sensed", "world-ccw-line-sq-adv-align", "single_plush", s10, "sensed_recovery", trace_contacts=trace_contacts),
            SuiteSpec("cw_cls", "world-cw-line-sq-adv-align", "single_plush", s10, "classical", trace_contacts=trace_contacts),
            SuiteSpec("cw_rl", "world-cw-line-sq-adv-align", "single_plush", s10, "rl_single_plush_policy", trace_contacts=trace_contacts),
        ]
    if clean == "all8":
        s5 = tuple(range(100, 105))
        return [
            SuiteSpec("ccw-line-sq", "world-ccw-line-sq-adv-align", "single_plush", s5, "classical", trace_contacts=trace_contacts),
            SuiteSpec("ccw-gate-sq", "world-ccw-gate-sq-adv-align", "single_plush", s5, "classical", trace_contacts=trace_contacts),
            SuiteSpec("ccw-line-rd", "world-ccw-line-rd-adv-align", "single_plush", s5, "classical", chassis_id="round_10in", trace_contacts=trace_contacts),
            SuiteSpec("ccw-gate-rd", "world-ccw-gate-rd-adv-align", "single_plush", s5, "classical", chassis_id="round_10in", trace_contacts=trace_contacts),
            SuiteSpec("ccw-yaw", "world-ccw-line-sq-adv-yaw", "single_plush", s5, "classical", trace_contacts=trace_contacts),
            SuiteSpec("cw-line-sq", "world-cw-line-sq-adv-align", "single_plush", s5, "classical", trace_contacts=trace_contacts),
            SuiteSpec("ccw-enf", "world-ccw-line-sq-enf-align", "single_plush", s5, "classical", trace_contacts=trace_contacts),
            SuiteSpec("ccw-small", "world-ccw-line-sq-adv-small", "world_default", s5, "classical", trace_contacts=trace_contacts),
        ]
    if clean == "showcase":
        s5 = tuple(range(100, 105))
        return [
            SuiteSpec("demo_rl_cem", "world-ccw-line-sq-adv-align", "single_plush", s5, "rl_single_plush_policy", trace_contacts=trace_contacts),
            SuiteSpec("demo_sensed", "world-ccw-line-sq-adv-align", "single_plush", s5, "sensed_recovery", trace_contacts=trace_contacts),
            SuiteSpec("demo_cw", "world-cw-line-sq-adv-align", "single_plush", s5, "classical", trace_contacts=trace_contacts),
            SuiteSpec(
                "demo_round_scoop",
                "world-ccw-line-sq-adv-align",
                "single_plush",
                s5,
                "rl_single_plush_policy",
                chassis_id="round_10in",
                mechanism_id="compliant_roller_scoop",
                track_mm=202.0,
                trace_contacts=trace_contacts,
            ),
            SuiteSpec("demo_4pack", "world-ccw-line-sq-adv-align", "guide_4pack", s5, "classical", trace_contacts=trace_contacts),
        ]
    if clean == "noise_audit":
        s10 = tuple(range(100, 110))
        return [
            SuiteSpec("r85_cls_nom", "world-ccw-line-sq-adv-align", "single_plush", s10, "classical", chassis_id="round_8_5in", mechanism_id="compliant_roller_scoop", track_mm=202.0, noise_profile="nominal", trace_contacts=trace_contacts),
            SuiteSpec("r85_cls_bench", "world-ccw-line-sq-adv-align", "single_plush", s10, "classical", chassis_id="round_8_5in", mechanism_id="compliant_roller_scoop", track_mm=202.0, noise_profile="bench_conservative", trace_contacts=trace_contacts),
            SuiteSpec("r85_cls_harsh", "world-ccw-line-sq-adv-align", "single_plush", s10, "classical", chassis_id="round_8_5in", mechanism_id="compliant_roller_scoop", track_mm=202.0, noise_profile="harsh_floor", trace_contacts=trace_contacts),
            SuiteSpec("sensed_bench", "world-ccw-line-sq-adv-align", "single_plush", s10, "sensed_recovery", chassis_id="round_8_5in", mechanism_id="compliant_roller_scoop", track_mm=202.0, noise_profile="bench_conservative", trace_contacts=trace_contacts),
        ]
    if clean == "compact_audit":
        s10 = tuple(range(100, 110))
        return [
            SuiteSpec("r85_cw_cls", "world-cw-line-sq-adv-align", "single_plush", s10, "classical", chassis_id="round_8_5in", mechanism_id="compliant_roller_scoop", track_mm=202.0, trace_contacts=trace_contacts),
            SuiteSpec("r85_cw_rl", "world-cw-line-sq-adv-align", "single_plush", s10, "rl_compact_8_5_policy", chassis_id="round_8_5in", mechanism_id="compliant_roller_scoop", track_mm=202.0, trace_contacts=trace_contacts),
            SuiteSpec("r85_cw_sensed", "world-cw-line-sq-adv-align", "single_plush", s10, "sensed_recovery", chassis_id="round_8_5in", mechanism_id="compliant_roller_scoop", track_mm=202.0, trace_contacts=trace_contacts),
            SuiteSpec("r85_yaw_cls", "world-ccw-line-sq-adv-yaw", "single_plush", s10, "classical", chassis_id="round_8_5in", mechanism_id="compliant_roller_scoop", track_mm=202.0, trace_contacts=trace_contacts),
            SuiteSpec("r85_yaw_rl", "world-ccw-line-sq-adv-yaw", "single_plush", s10, "rl_compact_8_5_policy", chassis_id="round_8_5in", mechanism_id="compliant_roller_scoop", track_mm=202.0, trace_contacts=trace_contacts),
            SuiteSpec("r85_enf_cls", "world-ccw-line-sq-enf-align", "single_plush", s10, "classical", chassis_id="round_8_5in", mechanism_id="compliant_roller_scoop", track_mm=202.0, trace_contacts=trace_contacts),
            SuiteSpec("r85_4pack_cls", "world-ccw-line-sq-adv-align", "guide_4pack", s10, "classical", chassis_id="round_8_5in", mechanism_id="compliant_roller_scoop", track_mm=202.0, trace_contacts=trace_contacts),
        ]
    raise ValueError(f"Unknown preset {preset_name!r}; expected one of: quick, core, all8, showcase, noise_audit, compact_audit")


def resolve_godot_bin(explicit: str = "") -> str:
    if explicit.strip():
        return explicit.strip()
    cache_dir = Path.home() / ".cache" / "godot"
    proc = subprocess.run(
        ["bash", str(INSTALL_GODOT), "--check", "--cache-dir", str(cache_dir)],
        capture_output=True,
        text=True,
        check=False,
    )
    if proc.returncode == 0 and proc.stdout.strip():
        return proc.stdout.strip().splitlines()[-1].strip()
    proc_print = subprocess.run(
        ["bash", str(INSTALL_GODOT), "--print-bin"],
        capture_output=True,
        text=True,
        check=True,
    )
    return proc_print.stdout.strip().splitlines()[-1].strip()


def build_sweep_cmd(godot_bin: str, spec: SuiteSpec, seed: int) -> list[str]:
    cmd = [
        godot_bin,
        "--headless",
        "--fixed-fps",
        "120",
        "--path",
        str(PROJECT_DIR),
        "--script",
        str(SWEEP_SCRIPT),
        "--",
        f"--seed={seed}",
        f"--world={spec.world_id}",
    ]
    if spec.obstacle_preset:
        cmd.append(f"--obstacle-preset={spec.obstacle_preset}")
    if spec.policy_path:
        cmd.append(f"--policy={spec.policy_path}")
    elif spec.mode:
        cmd.append(f"--mode={spec.mode}")
    if spec.chassis_id:
        cmd.append(f"--chassis={spec.chassis_id}")
    if spec.mechanism_id:
        cmd.append(f"--mechanism={spec.mechanism_id}")
    if spec.motor_id:
        cmd.append(f"--motor={spec.motor_id}")
    if spec.wheel_id:
        cmd.append(f"--wheel={spec.wheel_id}")
    if spec.sensor_suite_id:
        cmd.append(f"--sensor-suite={spec.sensor_suite_id}")
    if spec.track_mm > 0.0:
        cmd.append(f"--track-mm={spec.track_mm:.3f}")
    if spec.divider_variant:
        cmd.append(f"--divider={spec.divider_variant}")
    if spec.wall_thickness_in > 0.0:
        cmd.append(f"--wall-in={spec.wall_thickness_in:.3f}")
    if spec.noise_profile:
        cmd.append(f"--noise-profile={spec.noise_profile}")
    if spec.trace_contacts:
        cmd.append("--trace-contacts")
    return cmd


def _run_one_godot_episode(godot_bin: str, spec: SuiteSpec, seed: int, timeout_s: float) -> EpisodeResult:
    cmd = build_sweep_cmd(godot_bin, spec, seed)
    proc = subprocess.run(
        cmd,
        cwd=str(REPO_ROOT),
        capture_output=True,
        text=True,
        timeout=timeout_s,
        check=False,
    )
    combined = (proc.stdout or "") + "\n" + (proc.stderr or "")
    if proc.returncode != 0:
        tail = "\n".join(combined.strip().splitlines()[-10:])
        raise RuntimeError(f"Sweep failed for {spec.label} seed={seed} (rc={proc.returncode}):\n{tail}")
    try:
        return parse_sweep_output(combined)
    except ValueError as exc:
        tail = "\n".join(combined.strip().splitlines()[-10:])
        raise ValueError(f"{exc} (suite={spec.label}, seed={seed}):\n{tail}") from exc


def run_suites(
    suites: Sequence[SuiteSpec],
    workers: int = 4,
    godot_bin: str = "",
    timeout_s: float = 240.0,
    episode_runner: Callable[[SuiteSpec, int], EpisodeResult] | None = None,
) -> dict[str, Any]:
    """Execute one or more SuiteSpecs in parallel and assemble a benchmark report."""
    max_workers = max(1, int(workers))
    resolved_bin = "" if episode_runner is not None else resolve_godot_bin(godot_bin)

    def _exec(spec: SuiteSpec, seed: int) -> EpisodeResult:
        if episode_runner is not None:
            return episode_runner(spec, seed)
        return _run_one_godot_episode(resolved_bin, spec, seed, timeout_s)

    suite_reports: list[dict[str, Any]] = []
    for spec in suites:
        results: list[EpisodeResult] = []
        if max_workers == 1 or len(spec.seeds) <= 1:
            for s in spec.seeds:
                results.append(_exec(spec, s))
        else:
            with concurrent.futures.ThreadPoolExecutor(max_workers=min(max_workers, len(spec.seeds))) as pool:
                fut_map = {pool.submit(_exec, spec, s): s for s in spec.seeds}
                for fut in concurrent.futures.as_completed(fut_map):
                    results.append(fut.result())
        suite_reports.append(aggregate_suite(spec, results))

    return {
        "provenance": dict(PROVENANCE_META),
        "suites": suite_reports,
    }


def format_markdown_report(
    report: dict[str, Any],
    crn_rows: Sequence[dict[str, Any]] | None = None,
) -> str:
    """Format a benchmark report (and optional CRN diff) as clean Markdown."""
    lines: list[str] = [
        "### Synthetic 120 Hz Jolt Benchmark Summary (Not Physical Hardware)",
        "",
        "| Suite | Seeds | DONE | Exch | Rec=0 | wc=0 | 390/390 | Mean | Median | Avg t(DONE) | LV |",
        "| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
    ]
    for s in report.get("suites", []):
        n = int(s["n"])
        t_str = f"{s['mean_done_time_s']:.1f}s" if s["mean_done_time_s"] is not None else "—"
        lines.append(
            f"| `{s['label']}` | {n} | {s['done']}/{n} | {s['exch_done']}/{n} | "
            f"{s['zero_recoveries']}/{n} | {s['zero_wall_contacts']}/{n} | {s['perfect_390']}/{n} | "
            f"{s['mean_score']:.1f}/390 | {s['median_score']:.1f} | {t_str} | {s['total_line_violations']} |"
        )

    hotspot_lines: list[str] = []
    for s in report.get("suites", []):
        top_w = s.get("top_wall_hotspots") or []
        if top_w:
            summary = ", ".join(f"{h['zone_phase']}×{h['count']}" for h in top_w[:4])
            hotspot_lines.append(f"- `{s['label']}` wall hotspots: {summary}")
    if hotspot_lines:
        lines.append("")
        lines.append("#### Wall-Contact Hotspots (`--trace-contacts`)")
        lines.extend(hotspot_lines)

    if crn_rows:
        lines.extend(
            [
                "",
                "#### Paired CRN Comparison vs Baseline",
                "",
                "| Suite | Paired | Base Mean | Cand Mean | Δ Mean | Δ DONE | Δ wc=0 | W/T/L | Regressed Seeds |",
                "| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |",
            ]
        )
        for row in crn_rows:
            reg = ",".join(str(x) for x in row["regressed_seeds"]) if row["regressed_seeds"] else "none"
            lines.append(
                f"| `{row['label']}` | {row['paired_seeds']} | {row['baseline_mean']:.1f} | "
                f"{row['candidate_mean']:.1f} | {row['mean_delta']:+.1f} | {row['done_delta']:+d} | "
                f"{row['wc0_delta']:+d} | {row['wins']}/{row['ties']}/{row['losses']} | {reg} |"
            )

    return "\n".join(lines)


def format_csv_report(report: dict[str, Any]) -> str:
    """Format per-episode benchmark outcomes as RFC 4180 CSV aligned with the HUD Run Ledger."""
    buf = io.StringIO()
    writer = csv.writer(buf, lineterminator="\n")
    writer.writerow(
        [
            "suite",
            "seed",
            "world_id",
            "obstacle_preset",
            "controller_mode",
            "chassis_id",
            "mechanism_id",
            "track_mm",
            "phase",
            "stop_reason",
            "sim_time_s",
            "laps",
            "total_pts",
            "park_overlap_pct",
            "exchange_result",
            "wall_contact_laps",
            "vehicle_contact_laps",
            "line_violations",
            "stall_recoveries",
            "longest_still_s",
            "provenance",
        ]
    )
    for suite in report.get("suites", []):
        spec = suite.get("spec", {})
        label = str(suite.get("label", ""))
        world_id = str(spec.get("world_id", ""))
        preset = str(spec.get("obstacle_preset", ""))
        ctrl = str(spec.get("policy_path", "") or spec.get("mode", ""))
        chassis = str(spec.get("chassis_id", "") or "square_10in")
        mech = str(spec.get("mechanism_id", "") or "fork_and_54mm_gate")
        track_mm = float(spec.get("track_mm", -1.0))
        track_str = f"{track_mm:.1f}" if track_mm > 0.0 else "190.0"
        for ep in suite.get("episodes", []):
            wc_laps = sum(1 for c in ep.get("wall_contacts", []) if int(c) > 0)
            vc_laps = sum(1 for c in ep.get("vehicle_contacts", []) if int(c) > 0)
            writer.writerow(
                [
                    label,
                    int(ep.get("seed", 0)),
                    world_id,
                    str(ep.get("obstacle_preset", "") or preset),
                    ctrl,
                    chassis,
                    mech,
                    track_str,
                    str(ep.get("phase", "")),
                    str(ep.get("stop_reason", "")),
                    f"{float(ep.get('sim_time_s', 0.0)):.1f}",
                    int(ep.get("laps", 0)),
                    int(ep.get("total_pts", 0)),
                    int(ep.get("park_overlap_pct", 0)),
                    str(ep.get("exchange_result", "")),
                    wc_laps,
                    vc_laps,
                    int(ep.get("line_violations", 0)),
                    int(ep.get("recoveries", 0)),
                    f"{float(ep.get('longest_still_s', 0.0)):.1f}",
                    "synthetic_120hz_jolt_not_hardware",
                ]
            )
    return buf.getvalue()


def write_csv_atomic(path: Path, report: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp_name = tempfile.mkstemp(prefix=".bench_", suffix=".csv.tmp", dir=str(path.parent))
    try:
        with os.fdopen(fd, "w", encoding="utf-8", newline="") as fh:
            fh.write(format_csv_report(report))
        os.replace(tmp_name, path)
    except Exception:
        if os.path.exists(tmp_name):
            os.unlink(tmp_name)
        raise


def write_text_atomic(path: Path, text: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp_name = tempfile.mkstemp(prefix=".bench_md_", suffix=".tmp", dir=str(path.parent))
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as fh:
            fh.write(text)
            if not text.endswith("\n"):
                fh.write("\n")
        os.replace(tmp_name, path)
    except Exception:
        if os.path.exists(tmp_name):
            os.unlink(tmp_name)
        raise


def write_json_atomic(path: Path, payload: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp_name = tempfile.mkstemp(prefix=".bench_", suffix=".tmp", dir=str(path.parent))
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as fh:
            json.dump(payload, fh, indent=2, sort_keys=True)
            fh.write("\n")
        os.replace(tmp_name, path)
    except Exception:
        if os.path.exists(tmp_name):
            os.unlink(tmp_name)
        raise


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="Parallel headless 120 Hz Jolt benchmark runner & CRN comparator for arena_sim."
    )
    p.add_argument("--preset", choices=["quick", "core", "all8", "showcase", "noise_audit", "compact_audit"], default="", help="Named multi-suite preset")
    p.add_argument("--label", default="", help="Custom suite label (when not using --preset)")
    p.add_argument("--world", default="world-ccw-line-sq-adv-align", help="Ruleset world ID")
    p.add_argument("--obstacle-preset", default="single_plush", choices=["single_plush", "guide_4pack", "world_default"])
    p.add_argument("--mode", default="classical", help="Controller mode (ignored if --policy is set)")
    p.add_argument("--policy", default="", help="Optional custom rl-policy/1 JSON path")
    p.add_argument("--seeds", default="100-104", help="Seed range/list, e.g. '100-119' or '100,102,108'")
    p.add_argument("--chassis", default="", help="Optional chassis_id override (square_10in, round_10in)")
    p.add_argument("--mechanism", default="", help="Optional mechanism_id override")
    p.add_argument("--motor", default="", help="Optional motor_id override")
    p.add_argument("--wheel", default="", help="Optional wheel_id override")
    p.add_argument("--sensor-suite", default="", help="Optional sensor_suite_id override (tof_5ray_plus_cam, tof_9ray_wide_plus_cam)")
    p.add_argument("--track-mm", type=float, default=-1.0, help="Optional track width override in mm (e.g. 202.0)")
    p.add_argument("--divider", default="", help="Optional center divider variant override")
    p.add_argument("--wall-in", type=float, default=-1.0, help="Optional outer wall thickness override in inches")
    p.add_argument("--noise-profile", default="", choices=["", "nominal", "bench_conservative", "harsh_floor"], help="Optional sim-to-real hardware noise profile")
    p.add_argument("--trace-contacts", action="store_true", help="Record rising-edge wall & vehicle contact hotspots")
    p.add_argument("--workers", type=int, default=4, help="Parallel headless Godot workers (default: 4)")
    p.add_argument("--timeout-s", type=float, default=240.0, help="Per-seed timeout in seconds")
    p.add_argument("--godot-bin", default="", help="Explicit path to Godot 4.7.2-stable binary")
    p.add_argument("--json-out", default="", help="Optional path to write full JSON benchmark report")
    p.add_argument("--csv-out", default="", help="Optional path to write per-episode RFC 4180 CSV report")
    p.add_argument("--md-out", default="", help="Optional path to write Markdown summary & CRN diff report")
    p.add_argument("--compare", default="", help="Optional baseline JSON report for paired CRN comparison")
    return p


def main(argv: Sequence[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)
    if args.preset:
        suites = build_preset_suites(args.preset, trace_contacts=args.trace_contacts)
    else:
        seeds = tuple(parse_seeds(args.seeds))
        lbl = args.label.strip() or f"{args.world.removeprefix('world-')}:{args.obstacle_preset}:{args.mode}"
        suites = [
            SuiteSpec(
                label=lbl,
                world_id=args.world,
                obstacle_preset=args.obstacle_preset,
                seeds=seeds,
                mode=args.mode,
                policy_path=args.policy,
                chassis_id=args.chassis,
                mechanism_id=args.mechanism,
                motor_id=args.motor,
                wheel_id=args.wheel,
                sensor_suite_id=args.sensor_suite,
                track_mm=args.track_mm,
                divider_variant=args.divider,
                wall_thickness_in=args.wall_in,
                noise_profile=args.noise_profile,
                trace_contacts=args.trace_contacts,
            )
        ]

    report = run_suites(
        suites,
        workers=args.workers,
        godot_bin=args.godot_bin,
        timeout_s=args.timeout_s,
    )

    crn_rows: list[dict[str, Any]] | None = None
    if args.compare:
        baseline = json.loads(Path(args.compare).read_text(encoding="utf-8"))
        crn_rows = compare_reports(baseline, report)
        report["crn_comparison"] = crn_rows

    md_text = format_markdown_report(report, crn_rows=crn_rows)
    if args.json_out:
        write_json_atomic(Path(args.json_out), report)
    if args.csv_out:
        write_csv_atomic(Path(args.csv_out), report)
    if args.md_out:
        write_text_atomic(Path(args.md_out), md_text)

    print(md_text)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
