#!/usr/bin/env python3
"""Verify the G02 fork evidence from its compressed reports and source hashes."""

from __future__ import annotations

import argparse
from collections import Counter, defaultdict
import gzip
import hashlib
import json
from pathlib import Path
import subprocess

ROOT = Path(__file__).resolve().parent


def read_json(path: Path):
    if path.suffix == ".gz":
        with gzip.open(path, "rt", encoding="utf-8") as report:
            return json.load(report)
    return json.loads(path.read_text(encoding="utf-8"))


def acquisition_counts(rows, success_field):
    return {
        "cases": len(rows),
        "acquired": sum(int(row[success_field]) for row in rows),
    }


def check_gates(frames) -> list[dict]:
    """Check the measured quantities independently of the GDScript predicates."""
    violations = []
    for frame in frames:
        guard = ""
        if frame["exchange_attempt"] > 2 or frame["retry"] > 1:
            guard = "attempt_cap"
        elif frame["nominal_fallback"]:
            guard = "nominal_fallback"
        elif frame["event"] in ("align_blue_entry", "stage_skew", "close_gate_entry", "premature_close"):
            age = frame["estimate_age_s"]
            if age is None or not 0.0 <= age <= 0.600001:
                guard = "fresh_estimate"
            elif frame["subphase"] == "align_blue":
                x = frame["sensed_pose_in_rad"][0]
                unsafe_x = not frame["safe_stage_x"] or (frame["retry"] == 0 and not 14.7 <= x <= 18.5)
                if frame["heading_error_deg"] > 2.00001 or frame["lateral_error_in"] > 0.200001 or unsafe_x:
                    guard = "stage_alignment"
            elif frame["subphase"] == "close_gate":
                dx, dy = frame["local_pocket_error_in"]
                if not -0.450001 <= dx <= 0.122001 or abs(dy) > 1.350001 or frame["gate_touch"]:
                    guard = "pocket_close"
                tx, ty = frame["true_local_pocket_error_in"]
                outside = tx < -0.45 or tx > 0.30 or abs(ty) > 1.35
                assert frame["true_pocket_miss"] == outside, frame
        if guard:
            violations.append({
                "guard": guard, "seed": frame["seed"], "case": frame.get("case"), "t_s": frame["t_s"],
            })
    return violations


def expected_row(name: str) -> tuple[list[int], str, bool, float]:
    mechanism, rails, tolerance = "fork_and_54mm_gate", True, 1.0
    seeds = list(range(120, 125))
    if name == "baseline-101":
        seeds = [101]
    elif name.startswith("baseline-reserved-"):
        seeds = list(range(100, 105))
    elif name == "final-reserved":
        seeds = list(range(100, 120))
    elif name in ("final-development-full", "final-development-half"):
        seeds = list(range(120, 160))
        tolerance = 0.5 if name.endswith("-half") else 1.0
    elif name.endswith("-rail-wedge"):
        mechanism = "beveled_wedge_roller_scoop"
    elif name.endswith("-floor-mandrel"):
        mechanism, rails = "bore_mandrel_fork", False
    elif name.endswith("-nominal-fork"):
        tolerance = 0.0
    return seeds, mechanism, rails, tolerance


def rail_class(record: dict) -> str:
    if "rail_probe_frames_by_count" in record:
        none, one, both = record["rail_probe_frames_by_count"]
        total = none + one + both
        if total < 3:
            return "unknown"
        if 2 * both > total:
            return "both_rails"
        return "one_rail" if 2 * (one + both) > total else "no_rails"
    none, one, both = record["rail_support_frames_by_count"]
    if both >= 6:
        return "both_rails"
    if one + both >= 6:
        return "one_rail"
    return "no_rails" if none >= 6 else "unknown"


def summarize(root: Path, config: dict) -> dict:
    runs = {}
    seed_hashes = defaultdict(lambda: defaultdict(set))
    for name in config["mission_runs"]:
        suite, = read_json(root / "reports" / f"{name}.json.gz")["suites"]
        spec = suite["spec"]
        episodes = suite["episodes"]
        seeds, mechanism, rails, tol = expected_row(name)
        assert [episode["seed"] for episode in episodes] == spec["seeds"] == seeds, name
        assert suite["label"] == name and spec["mechanism_id"] == mechanism, name
        assert spec["pit_fixture_enabled"] == rails and spec["g02_tolerance_in"] == tol, name
        assert spec["world_id"] == config["world"] and spec["obstacle_preset"] == config["obstacles"], name
        assert spec["track_mm"] == config["track_mm"] and spec["mode"] == config["controller"], name
        support = defaultdict(list)
        failures = defaultdict(list)
        observed_exceptions = Counter()
        zero_oracle = True
        max_attempts = 0
        physical_pocket_misses = 0
        gate_violations = []
        unfinished_exchange = []
        pickup_credit_only = []
        final_fork_run = name.startswith("final-") and spec["mechanism_id"] == "fork_and_54mm_gate"
        for episode in episodes:
            seed = episode["seed"]
            frames = episode["exchange_trace"]
            result = frames[-1]
            assert all(frame["seed"] == seed for frame in frames), (name, seed)
            assert result["event"] == "result", (name, seed)
            assert episode["exchange_result"] == result["exchange_result"], (name, seed)
            measured_support = rail_class(result)
            assert measured_support == result["rail_support"], (name, seed)
            completed_exchange = result["physical_pickup"] and episode["exchange_result"] == "done"
            support[measured_support].append({**result, "completed_exchange": completed_exchange})
            if not completed_exchange:
                unfinished_exchange.append(seed)
                if result["physical_pickup"]:
                    pickup_credit_only.append(seed)
            if not result["physical_pickup"]:
                failures[result["failure_class"]].append(seed)
            audit = result["zero_oracle_audit"]
            zero_oracle &= audit["oracle_free"] and audit["oracle_reads_count"] == 0
            source = (spec["world_id"], mechanism, rails, tol, seed)
            version = name.split("-", 1)[0]
            seed_hashes[source][version].add(result["physical_perturbations_variant_hex_sha256"])
            observed_exceptions.update(
                frame["event"] for frame in frames if frame["event"] in ("stage_skew", "premature_close")
            )
            physical_pocket_misses += sum(bool(frame.get("true_pocket_miss", False)) for frame in frames)
            if final_fork_run:
                gate_violations.extend(check_gates(frames[:-1]))
            max_attempts = max(max_attempts, max(
                (max(1 + frame["retry"], frame["exchange_attempt"]) for frame in frames[:-1]),
                default=0,
            ))
        terminal = [episode["exchange_trace"][-1] for episode in episodes]
        runs[name] = {
            **acquisition_counts(terminal, "physical_pickup"),
            "completed_exchange": len(episodes) - len(unfinished_exchange),
            "failed_exchange_seeds": unfinished_exchange,
            "pickup_credit_only_seeds": pickup_credit_only,
            "done": sum(episode["phase"] == "DONE" for episode in episodes),
            "bailouts": sum(episode["exchange_result"] == "bailed out" for episode in episodes),
            "mean_score": round(sum(episode["total_pts"] for episode in episodes) / len(episodes), 2),
            "line_violations": sum(episode["line_violations"] for episode in episodes),
            "false_parks": [row["seed"] for row in terminal if row["false_park"]],
            "tips": [row["seed"] for row in terminal if row["tipped"]],
            "rail_support": {
                key: {
                    **acquisition_counts(rows, "physical_pickup"),
                    "completed_exchange": sum(row["completed_exchange"] for row in rows),
                    "failed_seeds": [row["seed"] for row in rows if not row["physical_pickup"]],
                }
                for key, rows in support.items()
            },
            "retry_reason_counts": dict(Counter(row["retry_reason"] for row in terminal if row.get("retry_reason"))),
            "failed_seeds_by_class": dict(failures),
            "stage_skew": observed_exceptions["stage_skew"],
            "premature_close": observed_exceptions["premature_close"],
            "max_attempts": max_attempts,
            "physical_pocket_misses": physical_pocket_misses if final_fork_run else None,
            "gate_violations": gate_violations,
            "zero_oracle": zero_oracle,
        }

    with gzip.open(root / "reports/grid.log.gz", "rt", encoding="utf-8") as report:
        grid_frames = []
        grid_rows = []
        for line in report:
            if line.startswith("FORK_GRID "):
                grid_rows.append(json.loads(line.removeprefix("FORK_GRID ")))
            elif line.startswith("EXCH_JSON "):
                grid_frames.append(json.loads(line.removeprefix("EXCH_JSON ")))
    assert [row["case"] for row in grid_rows] == list(range(34))
    grid_violations = check_gates(grid_frames)
    assert set(frame["case"] for frame in grid_frames) == set(range(34))
    assert {(row["dy_mm"], row["yaw_deg"]) for row in grid_rows[:27]} == {
        (dy, yaw) for dy in (0, -6.5, 6.5, -10, 10, -19, 19, -25.4, 25.4) for yaw in (0, -10, 10)
    }
    assert all(row["dx_mm"] == 0 and row["rails"] for row in grid_rows[:27])
    assert all(row["dx_mm"] == 92 and row["rails"] for row in grid_rows[27:33])
    assert not grid_rows[-1]["rails"]
    assert all(sum(row["rail_probe_frames_by_count"]) == 9 for row in grid_rows)
    assert all(rail_class(row) == row["rail_support"] for row in grid_rows)
    assert all(row["zero_oracle_audit"]["oracle_reads_count"] == 0 for row in grid_rows)
    grid_support = {
        key: acquisition_counts(
            [row for row in grid_rows if row["rails"] and row["rail_support"] == key], "acquired"
        )
        for key in ("both_rails", "one_rail", "no_rails")
    }
    grid = {
        "rail_support": grid_support,
        "lateral_grid_acquired": sum(row["acquired"] for row in grid_rows[:27]),
        "off_end_acquired": sum(row["acquired"] for row in grid_rows[27:33]),
        "bare_floor_acquired": grid_rows[-1]["acquired"],
        "failed_cases": [row["case"] for row in grid_rows if not row["acquired"]],
        "stage_skew": sum(row["event"] == "stage_skew" for row in grid_frames),
        "premature_close": sum(row["event"] == "premature_close" for row in grid_frames),
        "physical_pocket_misses": sum(row["true_pocket_miss"] for row in grid_frames),
        "gate_violations": grid_violations,
    }

    e04 = {}
    for version in ("baseline", "final"):
        report = read_json(root / "reports" / f"{version}-e04.json.gz")
        concepts = {}
        for concept in report["concepts"]:
            rows = [r for r in report["trials"] if r["concept"] == concept["concept"]]
            acquired = [r for r in rows if r["acquired"]]
            retained = sum(r["retained_after_shake"] for r in acquired)
            released = sum(r["released_in_box"] for r in acquired)
            by_cell = Counter(r["cell"] for r in acquired)
            cell_sizes = Counter(r["cell"] for r in rows)
            every_cell = bool(rows) and all(
                count >= 5 and 5 * by_cell[cell] >= 4 * count
                for cell, count in cell_sizes.items()
            )
            assert len(rows) == concept["runs"] == 50
            assert len(acquired) == concept["acquired"] and retained == concept["retained"]
            assert released == concept["released"] and every_cell == concept["every_cell_4_of_5"]
            assert concept["e04_pass"] == (
                len(acquired) >= 48 and every_cell and retained == released == len(acquired)
            )
            concepts[concept["concept"]] = concept
        e04[version] = concepts

    controls = {}
    control_score_deltas = {}
    for name in ("nominal-fork", "rail-wedge", "floor-mandrel"):
        before, after = (runs[f"{version}-{name}"] for version in ("baseline", "final"))
        controls[name] = (
            after["done"] >= before["done"] and after["acquired"] >= before["acquired"]
            and after["completed_exchange"] >= before["completed_exchange"]
            and after["bailouts"] <= before["bailouts"] and after["line_violations"] == 0
            and not after["false_parks"] and not after["tips"]
        )
        control_score_deltas[name] = round(after["mean_score"] - before["mean_score"], 2)
    full, reserved = runs["final-development-full"], runs["final-reserved"]
    assert full["cases"] == 40 and reserved["cases"] == 20
    final_fork = [
        row for name, row in runs.items() if name.startswith("final-")
        and name not in ("final-rail-wedge", "final-floor-mandrel")
    ]
    paired = [by_version for by_version in seed_hashes.values() if set(by_version) == {"baseline", "final"}]
    matching_pairs = sum(len(item["baseline"] | item["final"]) == 1 for item in paired)
    perturbations = {"paired_seed_configurations": len(paired), "matching_pairs": matching_pairs}
    gates = {
        "same_physical_perturbations": matching_pairs == len(paired) == 25,
        "zero_oracle": all(row["zero_oracle"] for row in final_fork),
        "control_success_and_safety": all(controls.values()),
        "control_score_no_regression": all(delta >= 0 for delta in control_score_deltas.values()),
        "e04_no_regression": all(
            all(e04["final"][name][metric] >= before[metric]
                for metric in ("acquired", "retained", "released", "e04_pass"))
            for name, before in e04["baseline"].items()
        ),
        "stage_and_pocket_guards": all(
            row["stage_skew"] == 0 and row["premature_close"] == 0 and row["max_attempts"] <= 2
            and not row["gate_violations"]
            for row in final_fork
        ) and grid["stage_skew"] == 0 and grid["premature_close"] == 0 and not grid["gate_violations"],
        "physical_pocket_seating": not any(row["physical_pocket_misses"] for row in final_fork)
        and grid["physical_pocket_misses"] == 0,
        "static_grid": all(
            group["cases"] > 0 and group["acquired"] >= threshold * group["cases"]
            for group, threshold in zip(grid_support.values(), (1.0, 0.8, 0.5))
        ) and not grid["bare_floor_acquired"],
        "development": (
            full["completed_exchange"] >= 20 and full["done"] >= 39
            and not full["false_parks"] and not full["tips"] and full["line_violations"] == 0
            and all(2 * group["completed_exchange"] >= group["cases"] for group in full["rail_support"].values())
        ),
        "reserved": (
            reserved["completed_exchange"] >= 10 and reserved["done"] >= 19
            and reserved["line_violations"] == 0 and not reserved["false_parks"] and not reserved["tips"]
        ),
    }
    return {
        "runs": runs, "grid": grid, "e04": e04, "controls": controls,
        "control_score_deltas": control_score_deltas, "perturbations": perturbations,
        "gates": gates, "accepted": all(gates.values()),
    }


def verify(root: Path) -> dict:
    manifest = read_json(root / "manifest.json")
    for file, digest in manifest["output_hashes"].items():
        assert hashlib.sha256((root / file).read_bytes()).hexdigest() == digest, file
    config = read_json(root / "configuration.json")
    for revision, hashes in manifest["input_hashes"].items():
        for file, digest in hashes.items():
            source = subprocess.check_output(["git", "show", f"{revision}:{file}"], cwd=root)
            assert hashlib.sha256(source).hexdigest() == digest, (revision, file)
    actual = summarize(root, config)
    assert actual == read_json(root / "summary.json")
    return actual


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--directory", type=Path, default=ROOT)
    args = parser.parse_args()
    results = verify(args.directory.resolve())
    print(f"G02 fork evidence verified. Acceptance {'passed' if results['accepted'] else 'failed'}.")
