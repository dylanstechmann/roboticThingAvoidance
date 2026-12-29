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
import queue
import re
import shutil
import statistics
import subprocess
import sys
import tempfile
from collections import Counter
from dataclasses import asdict, dataclass, field, replace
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

_E04_RESULT_RE = re.compile(
    r"^E04_RESULT\s+"
    r"concept=(?P<concept>\S+)\s+"
    r"cell=(?P<cell>\S+)\s+"
    r"lat_mm=(?P<lat_mm>-?[0-9.]+)\s+"
    r"lon_mm=(?P<lon_mm>-?[0-9.]+)\s+"
    r"yaw_deg=(?P<yaw_deg>-?[0-9.]+)\s+"
    r"repeat=(?P<repeat>\d+)\s+"
    r"acquired=(?P<acquired>true|false)\s+"
    r"retained=(?P<retained>true|false)\s+"
    r"released=(?P<released>true|false)\s+"
    r"bailout_clean=(?P<bailout_clean>true|false)\s+"
    r"cycle_time_s=(?P<cycle_time_s>[0-9.]+)"
)

E04_CSV_COLUMNS: tuple[str, ...] = (
    "run_id",
    "concept",
    "cell",
    "lateral_offset_mm",
    "longitudinal_offset_mm",
    "approach_yaw_deg",
    "repeat",
    "acquired",
    "retained_after_shake",
    "released_in_box",
    "bailout_clean",
    "cycle_time_s",
    "tire_id",
    "tire_mass_g",
    "operator_id",
    "recorded_at",
    "notes",
)

# Exact 10-cell L9 + nominal DOE matrix matching derived/tire-fixture-v10/doe-round1.csv (50 runs/concept)
E04_DOE_CELLS: tuple[tuple[str, float, float, float, tuple[int, ...]], ...] = (
    ("L9-1", -12.7, -12.7, -10.0, (1, 2, 3, 4, 5)),
    ("L9-2", -12.7, 0.0, 0.0, (1, 2, 3, 4, 5)),
    ("L9-3", -12.7, 12.7, 10.0, (1, 2, 3, 4, 5)),
    ("L9-4", 0.0, -12.7, 0.0, (1, 2, 3, 4, 5)),
    ("L9-5", 0.0, 0.0, 10.0, (1, 2, 3, 4, 5)),
    ("L9-6", 0.0, 12.7, -10.0, (1, 2, 3, 4, 5)),
    ("L9-7", 12.7, -12.7, 10.0, (1, 2, 3, 4, 5)),
    ("L9-8", 12.7, 0.0, -10.0, (1, 2, 3, 4, 5)),
    ("L9-9", 12.7, 12.7, 0.0, (1, 2, 3, 4, 5)),
    ("nominal", 0.0, 0.0, 0.0, (6, 7, 8, 9, 10)),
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
    pit_fixture_enabled: bool | None = None
    tire_mass_g: float = -1.0
    tire_ground_mu: float = -1.0
    g02_tolerance_in: float = -1.0
    quadrant_reading_mode: str = ""
    apriltag_mount_variant: str = ""
    realistic_i2c_tof: bool = False
    reflectance_scuff: bool = False
    sensed_rl: bool = False
    start_trigger_mode: str = ""
    pico2_loop: bool = False
    pocket_sensor: bool = False
    trace_exchange: bool = False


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
    exchange_trace: list[dict[str, Any]] = field(default_factory=list)


@dataclass(frozen=True)
class E04ConceptSpec:
    concept: str
    mechanism_id: str
    pit_fixture_enabled: bool
    chassis_id: str = "square_10in"
    motor_id: str = ""
    wheel_id: str = ""
    track_mm: float = -1.0
    tire_mass_g: float = 78.0
    tire_ground_mu: float = 0.65


@dataclass
class E04TrialResult:
    run_id: str
    concept: str
    cell: str
    lateral_offset_mm: float
    longitudinal_offset_mm: float
    approach_yaw_deg: float
    repeat: int
    acquired: bool
    retained_after_shake: bool
    released_in_box: bool
    bailout_clean: bool
    cycle_time_s: float
    tire_id: str = "hollow_annulus_68x40x28mm"
    tire_mass_g: float = 78.0
    operator_id: str = "virtual_jolt_120hz"
    recorded_at: str = "2026-12-10"
    notes: str = "synthetic_120hz_jolt_not_hardware"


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
    """Parse the final RESULT and its optional trace records."""
    return parse_multi_seed_sweep_output(stdout_text)[-1]


def parse_multi_seed_sweep_output(stdout_text: str) -> list[EpisodeResult]:
    """Parse multiple RESULT lines from warm-process --seeds sweep output, grouping HOTSPOT events by seed."""
    hotspots_by_seed: dict[int, list[HotspotEvent]] = {}
    episodes: list[EpisodeResult] = []
    exchange_by_seed: dict[int, list[dict[str, Any]]] = {}
    for raw_line in stdout_text.splitlines():
        line = raw_line.strip()
        if line.startswith("HOTSPOT "):
            hm = _HOTSPOT_RE.match(line)
            if hm:
                seed_val = int(hm.group("seed"))
                x_v = float(hm.group("x"))
                y_v = float(hm.group("y"))
                ph = hm.group("phase")
                hotspots_by_seed.setdefault(seed_val, []).append(
                    HotspotEvent(
                        seed=seed_val,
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
        elif line.startswith("EXCH_JSON "):
            record = json.loads(line.removeprefix("EXCH_JSON "))
            if (
                not isinstance(record, dict)
                or type(record.get("seed")) is not int
                or not isinstance(record.get("event"), str)
            ):
                raise ValueError(f"Invalid exchange trace record: {line}")
            exchange_by_seed.setdefault(record["seed"], []).append(record)
        elif line.startswith("RESULT "):
            rm = _RESULT_RE.match(line)
            if rm:
                seed_val = int(rm.group("seed"))
                park_ov_str = rm.group("park_ov")
                episodes.append(
                    EpisodeResult(
                        seed=seed_val,
                        sim_time_s=float(rm.group("t")),
                        phase=rm.group("phase"),
                        stop_reason=rm.group("stop"),
                        laps=int(rm.group("laps")),
                        exchange_result=rm.group("exch"),
                        parked=(rm.group("parked") == "true"),
                        park_overlap_pct=int(park_ov_str) if park_ov_str is not None else 0,
                        recoveries=int(rm.group("recoveries")),
                        longest_still_s=float(rm.group("longest_still_s")),
                        line_violations=int(rm.group("lv")),
                        total_pts=int(rm.group("pts")),
                        wall_contacts=_parse_int_list(rm.group("wc")),
                        vehicle_contacts=_parse_int_list(rm.group("vc")),
                        obstacle_preset=rm.group("preset"),
                        hotspots=list(hotspots_by_seed.get(seed_val, [])),
                        exchange_trace=exchange_by_seed.pop(seed_val, []),
                    )
                )
    if not episodes:
        raise ValueError("No valid RESULT line found in live_mission_sweep.gd output")
    if exchange_by_seed:
        raise ValueError(f"Exchange trace without RESULT for seeds {sorted(exchange_by_seed)}")
    return episodes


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

    report = {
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

    if spec.trace_exchange:
        support: dict[str, dict[str, int]] = {}
        failed_seeds: dict[str, list[int]] = {}
        events: Counter[str] = Counter()
        false_parks = []
        tips = []
        for episode in ordered:
            terminal = episode.exchange_trace[-1] if episode.exchange_trace else {}
            if (
                terminal.get("event") != "result"
                or not isinstance(terminal.get("rail_support"), str)
                or not isinstance(terminal.get("failure_class"), str)
                or any(type(terminal.get(key)) is not bool for key in ("physical_pickup", "false_park", "tipped"))
            ):
                raise ValueError(f"Invalid exchange trace result for seed {episode.seed} in suite {spec.label}")
            support_class = terminal["rail_support"]
            counts = support.setdefault(support_class, {"n": 0, "done": 0, "physical_pickup": 0})
            counts["n"] += 1
            counts["done"] += int(episode.phase == "DONE")
            counts["physical_pickup"] += int(terminal["physical_pickup"])
            if not terminal["physical_pickup"]:
                failed_seeds.setdefault(terminal["failure_class"], []).append(episode.seed)
            if terminal["false_park"]:
                false_parks.append(episode.seed)
            if terminal["tipped"]:
                tips.append(episode.seed)
            events.update(r["event"] for r in episode.exchange_trace if r["event"] != "sample")
        report["exchange_diagnostics"] = {
            "physical_pickup": sum(c["physical_pickup"] for c in support.values()),
            "by_rail_support": support,
            "failed_seeds_by_class": failed_seeds,
            "events": dict(events),
            "false_park_seeds": false_parks,
            "tipped_seeds": tips,
        }
    return report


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
    return build_multi_seed_sweep_cmd(godot_bin, spec, (seed,))


def build_multi_seed_sweep_cmd(godot_bin: str, spec: SuiteSpec, seeds: Sequence[int]) -> list[str]:
    if not seeds:
        raise ValueError("seeds cannot be empty")
    seed_arg = f"--seed={seeds[0]}" if len(seeds) == 1 else f"--seeds={','.join(str(s) for s in seeds)}"
    cmd = [
        godot_bin,
        "--headless",
        "--fixed-fps",
        "2",
        "--path",
        str(PROJECT_DIR),
        "--script",
        str(SWEEP_SCRIPT),
        "--",
        seed_arg,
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
    if spec.pit_fixture_enabled is not None:
        cmd.append(f"--pit-fixture={'true' if spec.pit_fixture_enabled else 'false'}")
    if spec.tire_mass_g > 0.0:
        cmd.append(f"--tire-mass-g={spec.tire_mass_g:.3f}")
    if spec.tire_ground_mu > 0.0:
        cmd.append(f"--tire-mu={spec.tire_ground_mu:.3f}")
    if spec.g02_tolerance_in >= 0.0:
        cmd.append(f"--g02-tol={spec.g02_tolerance_in:.3f}")
    if spec.quadrant_reading_mode:
        cmd.append(f"--quadrant={spec.quadrant_reading_mode}")
    if spec.apriltag_mount_variant:
        cmd.append(f"--tag-mount={spec.apriltag_mount_variant}")
    if spec.realistic_i2c_tof:
        cmd.append("--realistic-i2c-tof=true")
    if spec.reflectance_scuff:
        cmd.append("--reflectance-scuff=true")
    if spec.sensed_rl:
        cmd.append("--sensed-rl=true")
    if spec.start_trigger_mode:
        cmd.append(f"--start-trigger={spec.start_trigger_mode}")
    if spec.pico2_loop:
        cmd.append("--pico2-loop=true")
    if spec.pocket_sensor:
        cmd.append("--pocket-sensor=true")
    if spec.trace_contacts:
        cmd.append("--trace-contacts")
    if spec.trace_exchange:
        cmd.append("--trace-exchange")
    return cmd


def _partition_seeds(seeds: Sequence[int], num_chunks: int) -> list[tuple[int, ...]]:
    n = len(seeds)
    k = max(1, min(num_chunks, n))
    base, rem = divmod(n, k)
    chunks: list[tuple[int, ...]] = []
    idx = 0
    for i in range(k):
        sz = base + (1 if i < rem else 0)
        chunks.append(tuple(seeds[idx : idx + sz]))
        idx += sz
    return chunks


def _get_available_cpus() -> list[int]:
    if hasattr(os, "sched_getaffinity"):
        try:
            cpus = sorted(int(c) for c in os.sched_getaffinity(0))
            if cpus:
                return cpus
        except OSError:
            pass
    return list(range(max(1, int(os.cpu_count() or 1))))


def parse_cpu_spec(spec: str) -> list[int]:
    """Parse a CPU list/range specification like '0-7' or '0,2,4-5'."""
    text = spec.strip()
    if not text:
        raise ValueError("CPU specification cannot be empty")
    cpus: list[int] = []
    seen: set[int] = set()
    for part in text.split(","):
        tok = part.strip()
        if not tok:
            raise ValueError(f"Empty token in CPU specification: {spec!r}")
        if "-" in tok:
            bounds = tok.split("-")
            if len(bounds) != 2 or not bounds[0].strip().isdigit() or not bounds[1].strip().isdigit():
                raise ValueError(f"Invalid CPU range token: {tok!r}")
            lo, hi = int(bounds[0].strip()), int(bounds[1].strip())
            if lo < 0 or hi < lo:
                raise ValueError(f"CPU range must satisfy 0 <= lo <= hi, got {tok!r}")
            for c in range(lo, hi + 1):
                if c not in seen:
                    seen.add(c)
                    cpus.append(c)
        else:
            if not tok.isdigit():
                raise ValueError(f"Invalid CPU integer token: {tok!r}")
            c = int(tok)
            if c not in seen:
                seen.add(c)
                cpus.append(c)
    if not cpus:
        raise ValueError(f"No CPUs parsed from {spec!r}")
    return cpus


def format_cpu_list(cpus: Sequence[int]) -> str:
    """Compact sorted CPU IDs into taskset -c notation (e.g. [0,1,2,3] -> '0-3')."""
    ordered = sorted({int(c) for c in cpus})
    if not ordered:
        return ""
    ranges: list[str] = []
    start = ordered[0]
    prev = ordered[0]
    for c in ordered[1:]:
        if c == prev + 1:
            prev = c
        else:
            ranges.append(f"{start}" if start == prev else f"{start}-{prev}")
            start = prev = c
    ranges.append(f"{start}" if start == prev else f"{start}-{prev}")
    return ",".join(ranges)


def resolve_worker_core_slices(
    workers: int,
    pin_cores: str = "single",
    available_cpus: Sequence[int] | None = None,
) -> list[tuple[int, ...]]:
    """Partition CPUs into disjoint worker core slices to avoid parallel Jolt thread contention.

    Modes:
      - 'single' / '1-per-worker' (default): assign exactly 1 distinct CPU core per worker
        (pairs cleanly with project.godot [threading] worker_pool/max_threads=1).
      - 'auto': partition all available CPUs across workers when workers > 1.
      - 'off' / 'none' / 'false' / '0' / '': disable taskset CPU pinning.
      - explicit CPU list (e.g. '0-7', '0,2,4,6'): partition those CPUs across workers
        (prefix with 'single:' or '1-per-worker:' to pin 1 CPU per worker from that pool).
    """
    mode = (pin_cores or "").strip().lower()
    if mode in ("", "off", "none", "false", "0"):
        return []
    n_workers = max(1, int(workers))
    single_per_worker = False
    if mode in ("single", "1-per-worker"):
        single_per_worker = True
        pool_cpus = sorted(int(c) for c in (available_cpus if available_cpus is not None else _get_available_cpus()))
    elif mode.startswith("single:") or mode.startswith("1-per-worker:"):
        single_per_worker = True
        pool_cpus = parse_cpu_spec(pin_cores.split(":", 1)[1])
    elif mode == "auto":
        if n_workers <= 1:
            return []
        pool_cpus = sorted(int(c) for c in (available_cpus if available_cpus is not None else _get_available_cpus()))
    else:
        pool_cpus = parse_cpu_spec(pin_cores)
    if not pool_cpus:
        return []
    slots = min(n_workers, len(pool_cpus))
    if single_per_worker:
        return [(pool_cpus[i],) for i in range(slots)]
    return _partition_seeds(pool_cpus, slots)


def wrap_cmd_with_core_affinity(
    cmd: Sequence[str],
    cpus: Sequence[int] | None,
    taskset_bin: str | None = None,
) -> list[str]:
    base_cmd = list(cmd)
    if not cpus:
        return base_cmd
    ts = taskset_bin if taskset_bin is not None else shutil.which("taskset")
    if not ts:
        return base_cmd
    cpu_expr = format_cpu_list(cpus)
    if not cpu_expr:
        return base_cmd
    return [ts, "-c", cpu_expr, *base_cmd]


def _checked_godot_output(proc: subprocess.CompletedProcess[str], what: str) -> str:
    """Combined output of a finished Godot run; raises if it failed or any script crashed.

    A GDScript runtime error ends only the function it happens in. The episode carries on and still
    prints a RESULT line, so the exit code alone would let a broken run be scored as a normal one.
    """
    combined = (proc.stdout or "") + "\n" + (proc.stderr or "")
    lines = combined.strip().splitlines()
    crash = next((i for i, line in enumerate(lines) if line.lstrip().startswith("SCRIPT ERROR:")), None)
    if crash is not None:
        excerpt = "\n".join(lines[crash : crash + 10])
        raise RuntimeError(f"{what} hit a script error, so its results are not usable:\n{excerpt}")
    if proc.returncode != 0:
        tail = "\n".join(lines[-10:])
        raise RuntimeError(f"{what} failed (rc={proc.returncode}):\n{tail}")
    return combined


def _run_godot_seed_batch(
    godot_bin: str,
    spec: SuiteSpec,
    seeds: Sequence[int],
    timeout_s: float,
    core_slice: Sequence[int] | None = None,
) -> list[EpisodeResult]:
    cmd = wrap_cmd_with_core_affinity(build_multi_seed_sweep_cmd(godot_bin, spec, seeds), core_slice)
    batch_timeout = max(float(timeout_s), float(timeout_s) * len(seeds))
    proc = subprocess.run(
        cmd,
        cwd=str(REPO_ROOT),
        capture_output=True,
        text=True,
        timeout=batch_timeout,
        check=False,
    )
    seed_desc = str(seeds[0]) if len(seeds) == 1 else f"{seeds[0]}..{seeds[-1]} (n={len(seeds)})"
    combined = _checked_godot_output(proc, f"Sweep for {spec.label} seeds={seed_desc}")
    try:
        episodes = parse_multi_seed_sweep_output(combined)
    except ValueError as exc:
        tail = "\n".join(combined.strip().splitlines()[-10:])
        raise ValueError(f"{exc} (suite={spec.label}, seeds={seed_desc}):\n{tail}") from exc
    got_seeds = {ep.seed for ep in episodes}
    missing = [s for s in seeds if s not in got_seeds]
    if missing:
        raise ValueError(f"Missing RESULT lines for seeds {missing} in suite {spec.label}")
    return episodes


def _run_one_godot_episode(godot_bin: str, spec: SuiteSpec, seed: int, timeout_s: float) -> EpisodeResult:
    return _run_godot_seed_batch(godot_bin, spec, (seed,), timeout_s)[0]


def run_suites(
    suites: Sequence[SuiteSpec],
    workers: int = 4,
    godot_bin: str = "",
    timeout_s: float = 240.0,
    episode_runner: Callable[[SuiteSpec, int], EpisodeResult] | None = None,
    pin_cores: str = "single",
) -> dict[str, Any]:
    """Execute one or more SuiteSpecs across one global worker pool with warm-process seed batching."""
    max_workers = max(1, int(workers))
    resolved_bin = "" if episode_runner is not None else resolve_godot_bin(godot_bin)
    results_by_suite: list[list[EpisodeResult]] = [[] for _ in suites]

    if episode_runner is not None:
        tasks: list[tuple[int, SuiteSpec, int]] = []
        for idx, spec in enumerate(suites):
            for s in spec.seeds:
                tasks.append((idx, spec, s))
        if max_workers == 1 or len(tasks) <= 1:
            for idx, spec, s in tasks:
                results_by_suite[idx].append(episode_runner(spec, s))
        else:
            with concurrent.futures.ThreadPoolExecutor(max_workers=min(max_workers, len(tasks))) as pool:
                fut_map = {pool.submit(episode_runner, spec, s): idx for idx, spec, s in tasks}
                for fut in concurrent.futures.as_completed(fut_map):
                    results_by_suite[fut_map[fut]].append(fut.result())
    else:
        total_seeds = sum(len(spec.seeds) for spec in suites)
        ideal_chunk = max(1, (total_seeds + max_workers - 1) // max_workers) if total_seeds > 0 else 1
        batch_tasks: list[tuple[int, SuiteSpec, tuple[int, ...]]] = []
        for idx, spec in enumerate(suites):
            n_s = len(spec.seeds)
            if n_s == 0:
                continue
            if max_workers == 1:
                num_chunks = 1
            elif len(suites) == 1:
                num_chunks = min(max_workers, n_s)
            else:
                num_chunks = min(n_s, max(1, (n_s + ideal_chunk - 1) // ideal_chunk))
            for chunk in _partition_seeds(spec.seeds, num_chunks):
                batch_tasks.append((idx, spec, chunk))

        active_workers = min(max_workers, max(1, len(batch_tasks)))
        core_slices = resolve_worker_core_slices(active_workers, pin_cores)
        if active_workers == 1 or len(batch_tasks) <= 1:
            single_slice = core_slices[0] if core_slices else None
            for idx, spec, chunk in batch_tasks:
                results_by_suite[idx].extend(_run_godot_seed_batch(resolved_bin, spec, chunk, timeout_s, single_slice))
        else:
            slice_q: queue.Queue[tuple[int, ...] | None] = queue.Queue()
            for wi in range(active_workers):
                slice_q.put(core_slices[wi % len(core_slices)] if core_slices else None)

            def _exec_batch(spec_a: SuiteSpec, chunk_a: tuple[int, ...]) -> list[EpisodeResult]:
                c_slice = slice_q.get()
                try:
                    return _run_godot_seed_batch(resolved_bin, spec_a, chunk_a, timeout_s, c_slice)
                finally:
                    slice_q.put(c_slice)

            with concurrent.futures.ThreadPoolExecutor(max_workers=active_workers) as pool:
                fut_map = {
                    pool.submit(_exec_batch, spec, chunk): idx
                    for idx, spec, chunk in batch_tasks
                }
                for fut in concurrent.futures.as_completed(fut_map):
                    results_by_suite[fut_map[fut]].extend(fut.result())

    suite_reports = [aggregate_suite(spec, results_by_suite[idx]) for idx, spec in enumerate(suites)]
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


def build_default_e04_concepts(
    tire_mass_g: float = 78.0,
    tire_ground_mu: float = 0.65,
) -> list[E04ConceptSpec]:
    """Return default Virtual E04 concepts covering 14 mm Pit Rails vs 0 mm Bare Floor."""
    return [
        E04ConceptSpec(
            concept="fork_and_54mm_gate_rails_14mm",
            mechanism_id="fork_and_54mm_gate",
            pit_fixture_enabled=True,
            tire_mass_g=tire_mass_g,
            tire_ground_mu=tire_ground_mu,
        ),
        E04ConceptSpec(
            concept="beveled_wedge_roller_scoop_bare_0mm",
            mechanism_id="beveled_wedge_roller_scoop",
            pit_fixture_enabled=False,
            tire_mass_g=tire_mass_g,
            tire_ground_mu=tire_ground_mu,
        ),
        E04ConceptSpec(
            concept="bore_mandrel_fork_bare_0mm",
            mechanism_id="bore_mandrel_fork",
            pit_fixture_enabled=False,
            tire_mass_g=tire_mass_g,
            tire_ground_mu=tire_ground_mu,
        ),
        E04ConceptSpec(
            concept="fork_and_54mm_gate_bare_0mm",
            mechanism_id="fork_and_54mm_gate",
            pit_fixture_enabled=False,
            tire_mass_g=tire_mass_g,
            tire_ground_mu=tire_ground_mu,
        ),
    ]


def build_e04_doe_cmd(godot_bin: str, concept: E04ConceptSpec) -> list[str]:
    cmd = [
        godot_bin,
        "--headless",
        "--fixed-fps",
        "2",
        "--path",
        str(PROJECT_DIR),
        "--script",
        str(SWEEP_SCRIPT),
        "--",
        "--e04-doe",
        f"--e04-concept={concept.concept}",
        f"--e04-pit-fixture={'true' if concept.pit_fixture_enabled else 'false'}",
        f"--e04-tire-mass-g={concept.tire_mass_g:.3f}",
        f"--e04-tire-mu={concept.tire_ground_mu:.3f}",
        f"--chassis={concept.chassis_id}",
        f"--mechanism={concept.mechanism_id}",
    ]
    if concept.motor_id:
        cmd.append(f"--motor={concept.motor_id}")
    if concept.wheel_id:
        cmd.append(f"--wheel={concept.wheel_id}")
    if concept.track_mm > 0.0:
        cmd.append(f"--track-mm={concept.track_mm:.3f}")
    return cmd


def parse_e04_output(
    stdout_text: str,
    concept_spec: E04ConceptSpec,
) -> list[E04TrialResult]:
    """Parse E04_RESULT lines emitted by live_mission_sweep.gd --e04-doe."""
    trials: list[E04TrialResult] = []
    idx = 0
    for raw_line in stdout_text.splitlines():
        line = raw_line.strip()
        if not line.startswith("E04_RESULT "):
            continue
        m = _E04_RESULT_RE.match(line)
        if not m:
            continue
        idx += 1
        concept_name = m.group("concept") or concept_spec.concept
        pit_str = "true" if concept_spec.pit_fixture_enabled else "false"
        trials.append(
            E04TrialResult(
                run_id=f"{concept_name}-{idx:02d}",
                concept=concept_name,
                cell=m.group("cell"),
                lateral_offset_mm=float(m.group("lat_mm")),
                longitudinal_offset_mm=float(m.group("lon_mm")),
                approach_yaw_deg=float(m.group("yaw_deg")),
                repeat=int(m.group("repeat")),
                acquired=(m.group("acquired") == "true"),
                retained_after_shake=(m.group("retained") == "true"),
                released_in_box=(m.group("released") == "true"),
                bailout_clean=(m.group("bailout_clean") == "true"),
                cycle_time_s=float(m.group("cycle_time_s")),
                tire_mass_g=concept_spec.tire_mass_g,
                notes=f"pit_fixture={pit_str};mech={concept_spec.mechanism_id};synthetic_120hz_jolt_not_hardware",
            )
        )
    if not trials:
        raise ValueError(f"No valid E04_RESULT lines found for concept {concept_spec.concept!r}")
    return trials


def _fmt_e04_num(val: float) -> str:
    if abs(val) < 1e-9:
        return "0"
    if abs(val - round(val)) < 1e-6:
        return str(int(round(val)))
    return f"{val:.1f}"


def format_e04_doe_csv(trials: Sequence[E04TrialResult]) -> str:
    """Format E04 DOE trials as CSV directly consumable by tools/analyze_e04_v10.py."""
    buf = io.StringIO()
    writer = csv.writer(buf, lineterminator="\n")
    writer.writerow(list(E04_CSV_COLUMNS))
    for tr in trials:
        writer.writerow(
            [
                tr.run_id,
                tr.concept,
                tr.cell,
                _fmt_e04_num(tr.lateral_offset_mm),
                _fmt_e04_num(tr.longitudinal_offset_mm),
                _fmt_e04_num(tr.approach_yaw_deg),
                int(tr.repeat),
                "true" if tr.acquired else "false",
                "true" if tr.retained_after_shake else "false",
                "true" if tr.released_in_box else "false",
                "true" if tr.bailout_clean else "false",
                f"{tr.cycle_time_s:.2f}",
                tr.tire_id,
                f"{tr.tire_mass_g:.1f}",
                tr.operator_id,
                tr.recorded_at,
                tr.notes,
            ]
        )
    return buf.getvalue()


def _run_e04_concept_godot(
    godot_bin: str,
    concept_spec: E04ConceptSpec,
    timeout_s: float,
    core_slice: Sequence[int] | None = None,
) -> list[E04TrialResult]:
    cmd = wrap_cmd_with_core_affinity(build_e04_doe_cmd(godot_bin, concept_spec), core_slice)
    proc = subprocess.run(
        cmd,
        cwd=str(REPO_ROOT),
        capture_output=True,
        text=True,
        timeout=max(float(timeout_s), 180.0),
        check=False,
    )
    return parse_e04_output(_checked_godot_output(proc, f"E04 DOE for {concept_spec.concept}"), concept_spec)


def run_e04_doe(
    concepts: Sequence[E04ConceptSpec] | None = None,
    workers: int = 4,
    godot_bin: str = "",
    timeout_s: float = 240.0,
    concept_runner: Callable[[E04ConceptSpec], list[E04TrialResult]] | None = None,
    pin_cores: str = "single",
) -> dict[str, Any]:
    """Run 50-trial-per-concept Virtual E04 Tire-Handling DOE across 14 mm rails & 0 mm bare floor."""
    active_concepts = list(concepts) if concepts is not None else build_default_e04_concepts()
    max_workers = max(1, int(workers))
    resolved_bin = "" if concept_runner is not None else resolve_godot_bin(godot_bin)
    active_workers = min(max_workers, max(1, len(active_concepts)))
    core_slices = resolve_worker_core_slices(active_workers, pin_cores) if concept_runner is None else []
    slice_q: queue.Queue[tuple[int, ...] | None] = queue.Queue()
    for wi in range(active_workers):
        slice_q.put(core_slices[wi % len(core_slices)] if core_slices else None)

    def _exec_concept(spec: E04ConceptSpec) -> list[E04TrialResult]:
        if concept_runner is not None:
            return concept_runner(spec)
        c_slice = slice_q.get()
        try:
            return _run_e04_concept_godot(resolved_bin, spec, timeout_s, c_slice)
        finally:
            slice_q.put(c_slice)

    trials_by_idx: list[list[E04TrialResult]] = [[] for _ in active_concepts]
    if max_workers == 1 or len(active_concepts) <= 1:
        for idx, spec in enumerate(active_concepts):
            trials_by_idx[idx] = _exec_concept(spec)
    else:
        with concurrent.futures.ThreadPoolExecutor(max_workers=min(max_workers, len(active_concepts))) as pool:
            fut_map = {pool.submit(_exec_concept, spec): idx for idx, spec in enumerate(active_concepts)}
            for fut in concurrent.futures.as_completed(fut_map):
                trials_by_idx[fut_map[fut]] = fut.result()

    all_trials: list[E04TrialResult] = []
    summaries: list[dict[str, Any]] = []
    for spec, trials in zip(active_concepts, trials_by_idx):
        all_trials.extend(trials)
        acq_rows = [t for t in trials if t.acquired]
        n = len(trials)
        n_acq = len(acq_rows)
        n_ret = sum(1 for t in acq_rows if t.retained_after_shake)
        n_rel = sum(1 for t in acq_rows if t.released_in_box)
        n_bail = sum(1 for t in trials if t.bailout_clean)
        by_cell: dict[str, list[E04TrialResult]] = {}
        for t in trials:
            by_cell.setdefault(t.cell, []).append(t)
        cell_pass = bool(by_cell) and all(
            len(rows) >= 5 and sum(1 for r in rows if r.acquired) >= 0.8 * len(rows)
            for rows in by_cell.values()
        )
        e04_pass = (
            n >= 50
            and n_acq >= 48 * n / 50
            and cell_pass
            and n_acq >= 20
            and n_ret == n_acq
            and n_rel == n_acq
        )
        summaries.append(
            {
                "concept": spec.concept,
                "mechanism_id": spec.mechanism_id,
                "pit_fixture_enabled": spec.pit_fixture_enabled,
                "runs": n,
                "acquired": n_acq,
                "retained": n_ret,
                "released": n_rel,
                "bailout_clean": n_bail,
                "every_cell_4_of_5": cell_pass,
                "e04_pass": e04_pass,
            }
        )

    return {
        "provenance": dict(PROVENANCE_META),
        "concepts": summaries,
        "trials": [asdict(t) for t in all_trials],
        "csv": format_e04_doe_csv(all_trials),
    }


def format_e04_markdown(e04_report: dict[str, Any]) -> str:
    lines: list[str] = [
        "### Virtual E04 50-Run Tire-Handling DOE Summary (Synthetic 120 Hz Jolt — Not Physical Hardware)",
        "",
        "| Concept | Pit Fixture | Runs | Acquired | Retained | Released | Bailout Clean | Cell >=4/5 | E04 Pass |",
        "| --- | --- | ---: | ---: | ---: | ---: | ---: | --- | --- |",
    ]
    for c in e04_report.get("concepts", []):
        fix = "14 mm Rails" if c.get("pit_fixture_enabled") else "0 mm Bare Floor"
        acq = int(c.get("acquired", 0))
        lines.append(
            f"| `{c['concept']}` | {fix} | {c['runs']} | {acq}/{c['runs']} | "
            f"{c['retained']}/{acq} | {c['released']}/{acq} | {c['bailout_clean']}/{c['runs']} | "
            f"{'YES' if c.get('every_cell_4_of_5') else 'NO'} | {'PASS' if c.get('e04_pass') else 'FAIL'} |"
        )
    return "\n".join(lines)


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
    p.add_argument("--chassis", default="", help="Optional chassis_id override (square_10in, round_10in, round_8_5in, square_8_5in)")
    p.add_argument("--mechanism", default="", help="Optional mechanism_id override")
    p.add_argument("--motor", default="", help="Optional motor_id override")
    p.add_argument("--wheel", default="", help="Optional wheel_id override")
    p.add_argument("--sensor-suite", default="", help="Optional sensor_suite_id override (tof_5ray_plus_cam, tof_9ray_wide_plus_cam)")
    p.add_argument("--track-mm", type=float, default=-1.0, help="Optional track width override in mm (e.g. 202.0)")
    p.add_argument("--divider", default="", help="Optional center divider variant override")
    p.add_argument("--wall-in", type=float, default=-1.0, help="Optional outer wall thickness override in inches")
    p.add_argument("--noise-profile", default="", choices=["", "nominal", "bench_conservative", "harsh_floor"], help="Optional sim-to-real hardware noise profile")
    p.add_argument("--pit-fixture", default="", choices=["", "true", "false"], help="Optional pit rail fixture override ('true'=14 mm rails, 'false'=0 mm bare floor)")
    p.add_argument("--tire-mass-g", type=float, default=-1.0, help="Optional spare tire mass override in grams (60-160)")
    p.add_argument("--tire-mu", type=float, default=-1.0, help="Optional spare tire-floor friction override (0.35-0.90)")
    p.add_argument("--g02-tol", type=float, default=-1.0, help="Optional G02/QA09 field construction tolerance in inches (0.0-1.0)")
    p.add_argument("--quadrant", default="", choices=["", "offsets", "sixteen_from_wall", "sixteen_from_divider"], help="Optional QA03 quadrant reading mode")
    p.add_argument("--tag-mount", default="", choices=["", "pit_post", "east_divider", "west_wall"], help="Optional QA02 AprilTag mount variant")
    p.add_argument("--realistic-i2c-tof", action="store_true", help="Enable 25 Hz 20 deg cone realistic I2C ToF model")
    p.add_argument("--reflectance-scuff", action="store_true", help="Enable 120 Hz reflectance edge jitter & scuff dropouts")
    p.add_argument("--sensed-rl", action="store_true", help="Enable zero-oracle EKF + ToF VehicleMap sensing for RL policies")
    p.add_argument("--start-trigger", default="", choices=["", "flag_raise", "flag_lower", "switch_hold_5s"], help="Optional QA08 start trigger mode")
    p.add_argument("--pico2-loop", action="store_true", help="Enable 200 Hz Pico 2 DriveShaper + wheel PI loop")
    p.add_argument("--pocket-sensor", action="store_true", help="Enable opt-in physical VL53L4CD fork-throat pocket sensor")
    p.add_argument("--trace-exchange", action="store_true", help="Include live exchange diagnostics in episode JSON")
    p.add_argument("--trace-contacts", action="store_true", help="Record rising-edge wall & vehicle contact hotspots")
    p.add_argument("--workers", type=int, default=4, help="Parallel headless Godot workers (default: 4)")
    p.add_argument(
        "--pin-cores",
        default="single",
        help="Worker CPU core affinity ('single'/'1-per-worker' [default, 1 CPU/worker], 'auto', 'off', or CPU list e.g. '0-7' / 'single:0-7')",
    )
    p.add_argument("--timeout-s", type=float, default=240.0, help="Per-seed timeout in seconds")
    p.add_argument("--godot-bin", default="", help="Explicit path to Godot 4.7.2-stable binary")
    p.add_argument("--json-out", default="", help="Optional path to write full JSON benchmark report")
    p.add_argument("--csv-out", default="", help="Optional path to write per-episode RFC 4180 CSV report")
    p.add_argument("--md-out", default="", help="Optional path to write Markdown summary & CRN diff report")
    p.add_argument("--compare", default="", help="Optional baseline JSON report for paired CRN comparison")
    p.add_argument("--e04-doe", action="store_true", help="Run Virtual E04 50-run tire-handling DOE across 14 mm rails and 0 mm bare floor")
    p.add_argument("--e04-csv-out", default="", help="Optional path to write E04 DOE CSV (compatible with tools/analyze_e04_v10.py)")
    p.add_argument("--e04-concepts", default="", help="Optional comma-separated subset of E04 concepts")
    p.add_argument("--e04-tire-mass-g", type=float, default=78.0, help="E04 spare tire mass in grams (default: 78.0)")
    p.add_argument("--e04-tire-mu", type=float, default=0.65, help="E04 tire-floor friction coefficient (default: 0.65)")
    return p


def main(argv: Sequence[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)
    if args.e04_doe or args.e04_csv_out:
        concepts = build_default_e04_concepts(
            tire_mass_g=args.e04_tire_mass_g,
            tire_ground_mu=args.e04_tire_mu,
        )
        if args.e04_concepts.strip():
            wanted = {c.strip() for c in args.e04_concepts.split(",") if c.strip()}
            concepts = [c for c in concepts if c.concept in wanted]
            if not concepts:
                raise SystemExit(f"No matching E04 concepts for {args.e04_concepts!r}")
        e04_report = run_e04_doe(
            concepts=concepts,
            workers=args.workers,
            godot_bin=args.godot_bin,
            timeout_s=args.timeout_s,
            pin_cores=args.pin_cores,
        )
        md_text = format_e04_markdown(e04_report)
        if args.e04_csv_out:
            write_text_atomic(Path(args.e04_csv_out), e04_report["csv"])
        if args.json_out:
            write_json_atomic(Path(args.json_out), e04_report)
        if args.md_out:
            write_text_atomic(Path(args.md_out), md_text)
        print(md_text)
        return 0

    if args.preset:
        suites = [
            replace(spec, trace_exchange=args.trace_exchange)
            for spec in build_preset_suites(args.preset, trace_contacts=args.trace_contacts)
        ]
    else:
        seeds = tuple(parse_seeds(args.seeds))
        lbl = args.label.strip() or f"{args.world.removeprefix('world-')}:{args.obstacle_preset}:{args.mode}"
        pit_fix_opt: bool | None = None
        if args.pit_fixture == "true":
            pit_fix_opt = True
        elif args.pit_fixture == "false":
            pit_fix_opt = False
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
                trace_exchange=args.trace_exchange,
                pit_fixture_enabled=pit_fix_opt,
                tire_mass_g=args.tire_mass_g,
                tire_ground_mu=args.tire_mu,
                g02_tolerance_in=args.g02_tol,
                quadrant_reading_mode=args.quadrant,
                apriltag_mount_variant=args.tag_mount,
                realistic_i2c_tof=args.realistic_i2c_tof,
                reflectance_scuff=args.reflectance_scuff,
                sensed_rl=args.sensed_rl,
                start_trigger_mode=args.start_trigger,
                pico2_loop=args.pico2_loop,
                pocket_sensor=args.pocket_sensor,
            )
        ]

    report = run_suites(
        suites,
        workers=args.workers,
        godot_bin=args.godot_bin,
        timeout_s=args.timeout_s,
        pin_cores=args.pin_cores,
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
