#!/usr/bin/env python3
"""Read-only repo data sync for arena_sim/project/data/arena-catalog.json.

Consumes checked-out working-tree geometry, ruleset, obstacle, sensor, scoring,
published Pololu #4754 motor spec, and RL policy weights without modifying any
source file or importing vendor CAD files.
"""
from __future__ import annotations

import argparse
import hashlib
import importlib
import json
import math
import pathlib
import re
import sys
from typing import Any

sys.dont_write_bytecode = True

SCHEMA_VERSION = "arena-sim/catalog/1"
DEFAULT_OUTPUT_REL = pathlib.Path("arena_sim/project/data/arena-catalog.json")

EXPERIMENTAL_PLACEHOLDER_REASONS = {
    "world-ccw-line-sq-enf-align": (
        "Enforced white-line lane rule (QA04) — experimental placeholder, not an organizer ruling"
    ),
    "world-ccw-line-sq-adv-small": (
        "Smaller 8.0 x 4.0 in placeholder toy (QA03) — experimental placeholder, not an organizer ruling"
    ),
}

SOURCE_FILES_REL = (
    "derived/organizer-cad-v10/field-v10.json",
    "software/stockcar/ruleset.py",
    "software/stockcar/obstacles.py",
    "software/stockcar/humans.py",
    "software/stockcar/sensors_camera.py",
    "software/stockcar/sensors_vehicle.py",
    "software/stockcar/lapmodel.py",
    "software/stockcar/field.py",
    "software/stockcar/DEFAULT_WORLD",
    "software/stockcar/worlds.json",
    "derived/rl-v2/trained-weights.json",
    "derived/rl-v3/world-ccw-line-sq-adv-align/trained-weights.json",
    "docs/motor-dimensions-published.md",
)


def _sha256_file(path: pathlib.Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _json_safe(value: Any) -> Any:
    if isinstance(value, tuple):
        return [_json_safe(v) for v in value]
    if isinstance(value, list):
        return [_json_safe(v) for v in value]
    if isinstance(value, dict):
        return {str(k): _json_safe(v) for k, v in value.items()}
    if isinstance(value, float) and not math.isfinite(value):
        raise ValueError(f"Non-finite float encountered in catalog: {value!r}")
    return value


def _parse_motor_published(markdown_text: str) -> dict[str, Any]:
    def _match(pattern: str, label: str) -> re.Match[str]:
        found = re.search(pattern, markdown_text, flags=re.MULTILINE)
        if found is None:
            raise ValueError(f"Could not parse {label} from docs/motor-dimensions-published.md")
        return found

    product_m = _match(r"^\|\s*Product\s*\|\s*(.+?)\s*\|$", "Product")
    size_m = _match(
        r"^\|\s*Size \(gearbox\)\s*\|\s*(\d+(?:\.\d+)?)D\s*[×x]\s*(\d+(?:\.\d+)?)L\s*mm\s*\|$",
        "Size (gearbox)",
    )
    weight_m = _match(r"^\|\s*Weight\s*\|\s*(\d+(?:\.\d+)?)\s*g\s*\|$", "Weight")
    shaft_m = _match(
        r"^\|\s*Output shaft\s*\|\s*(\d+(?:\.\d+)?)\s*mm diameter D-shaft,\s*(\d+(?:\.\d+)?)\s*mm long\s*\|$",
        "Output shaft",
    )
    ratio_m = _match(r"^\|\s*Gear ratio\s*\|\s*(\d+(?:\.\d+)?):1\s*\|$", "Gear ratio")
    voltage_m = _match(r"^\|\s*Motor voltage\s*\|\s*(\d+(?:\.\d+)?)\s*V\s*\|$", "Motor voltage")
    noload_m = _match(
        r"^\|\s*No-load\s*\|\s*(\d+(?:\.\d+)?)\s*RPM,\s*(\d+(?:\.\d+)?)\s*mA\s*\|$",
        "No-load",
    )
    stall_m = _match(
        r"^\|\s*Stall extrapolation\s*\|\s*(\d+(?:\.\d+)?)\s*kg·cm\s*\((\d+(?:\.\d+)?)\s*oz·in\),\s*(\d+(?:\.\d+)?)\s*A\s*\|$",
        "Stall extrapolation",
    )
    enc_m = _match(
        r"^\|\s*Encoder resolution\s*\|\s*(\d+)\s*CPR on the motor shaft;\s*(\d+)\s*CPR on the gearbox output shaft\s*\|$",
        "Encoder resolution",
    )

    return {
        "id": "pololu_4754_70to1",
        "product_name": product_m.group(1).strip(),
        "gearbox_d_mm": float(size_m.group(1)),
        "gearbox_l_mm": float(size_m.group(2)),
        "mass_g": float(weight_m.group(1)),
        "shaft_d_mm": float(shaft_m.group(1)),
        "shaft_l_mm": float(shaft_m.group(2)),
        "gear_ratio": float(ratio_m.group(1)),
        "rated_v": float(voltage_m.group(1)),
        "no_load_rpm": float(noload_m.group(1)),
        "no_load_ma": float(noload_m.group(2)),
        "stall_kg_cm": float(stall_m.group(1)),
        "stall_oz_in": float(stall_m.group(2)),
        "stall_a": float(stall_m.group(3)),
        "motor_cpr": int(enc_m.group(1)),
        "output_cpr": int(enc_m.group(2)),
        "provenance": "published_spec_not_measured",
        "note": (
            "Published manufacturer values from docs/motor-dimensions-published.md; "
            "not measured received hardware."
        ),
    }


def _load_policy(repo_root: pathlib.Path, rel_path: str, policy_id: str, label: str, training_world_id: str, provenance: str) -> dict[str, Any]:
    path = repo_root / rel_path
    raw_bytes = path.read_bytes()
    payload = json.loads(raw_bytes.decode("utf-8"))
    weights = payload.get("weights")
    if not isinstance(weights, list) or len(weights) != 38:
        raise ValueError(f"Expected 38 weights in {rel_path}, got {len(weights) if isinstance(weights, list) else type(weights)}")
    parsed_weights = []
    for idx, val in enumerate(weights):
        fval = float(val)
        if not math.isfinite(fval):
            raise ValueError(f"Non-finite weight at index {idx} in {rel_path}")
        parsed_weights.append(fval)
    return {
        "policy_id": policy_id,
        "schema": "rl-policy/1",
        "label": label,
        "training_world_id": training_world_id,
        "obs_len": 18,
        "weights": parsed_weights,
        "source_path": rel_path,
        "source_sha256": hashlib.sha256(raw_bytes).hexdigest(),
        "provenance": provenance,
    }


def _load_stockcar_modules(repo_root: pathlib.Path) -> dict[str, Any]:
    software_dir = str((repo_root / "software").resolve())
    if software_dir not in sys.path:
        sys.path.insert(0, software_dir)
    names = (
        "stockcar.ruleset",
        "stockcar.obstacles",
        "stockcar.humans",
        "stockcar.sensors_camera",
        "stockcar.sensors_vehicle",
        "stockcar.lapmodel",
    )
    return {name.split(".")[-1]: importlib.import_module(name) for name in names}


def build_catalog(repo_root: pathlib.Path | str) -> dict[str, Any]:
    root = pathlib.Path(repo_root).resolve()
    source_hashes = {}
    for rel in SOURCE_FILES_REL:
        target = root / rel
        if not target.is_file():
            raise FileNotFoundError(f"Required repo source file missing: {rel}")
        source_hashes[rel] = _sha256_file(target)

    mods = _load_stockcar_modules(root)
    ruleset = mods["ruleset"]
    obstacles_mod = mods["obstacles"]
    humans_mod = mods["humans"]
    sensors_cam = mods["sensors_camera"]
    sensors_veh = mods["sensors_vehicle"]
    lapmodel = mods["lapmodel"]

    field_raw = json.loads((root / "derived/organizer-cad-v10/field-v10.json").read_text(encoding="utf-8"))
    field_section = {
        "version": field_raw["version"],
        "date": field_raw["date"],
        "status": field_raw["status"],
        "frame": field_raw["frame"],
        "features": field_raw["features"],
        "clearances_in": field_raw["clearances_in"],
        "open_items": field_raw["open_items"],
        "source_path": "derived/organizer-cad-v10/field-v10.json",
        "source_sha256": source_hashes["derived/organizer-cad-v10/field-v10.json"],
        "provenance": "organizer_cad_june2026",
    }

    worlds_meta = json.loads((root / "software/stockcar/worlds.json").read_text(encoding="utf-8")).get("worlds", {})
    default_world_id = ruleset.default_name()
    worlds_section: dict[str, Any] = {}
    for world_id in ruleset.world_names():
        spec = _json_safe(ruleset.get(world_id))
        is_placeholder = world_id in EXPERIMENTAL_PLACEHOLDER_REASONS
        spec["world_id"] = world_id
        spec["is_default"] = world_id == default_world_id
        spec["deps"] = list(ruleset.deps(world_id))
        spec["description"] = worlds_meta.get(world_id, {}).get("description", "")
        spec["experimental_placeholder"] = is_placeholder
        spec["placeholder_reason"] = EXPERIMENTAL_PLACEHOLDER_REASONS.get(world_id, "")
        spec["provenance"] = "open_qa_assumption"
        worlds_section[world_id] = spec

    obstacles_section = {
        "guide_plush": _json_safe(obstacles_mod.GUIDE_PLUSH),
        "small_toy": dict(_json_safe(ruleset.SMALL_TOY), experimental_placeholder=True),
        "human_safety_disc": {
            "radius_in": float(humans_mod.HUMAN_RADIUS_IN),
            "diameter_in": float(humans_mod.HUMAN_RADIUS_IN * 2.0),
            "human_separation_in": float(humans_mod.HUMAN_SEPARATION_IN),
            "barrier_clearance_in": float(humans_mod.BARRIER_CLEARANCE_IN),
            "zones": list(humans_mod.ZONE_NAMES),
            "provenance": "open_qa_assumption",
        },
        "placement": {
            "grid_step_in": 0.25,
            "aligned_yaws_rad": [0.0, math.pi / 2.0],
            "empty_quadrants": 1,
            "provenance": "open_qa_assumption",
        },
    }

    sensors_section = {
        "tof": {
            "vehicle_rays": [
                {
                    "index": idx,
                    "forward_in": float(fx),
                    "lateral_in": float(fy),
                    "angle_rad": float(ang),
                    "angle_deg": round(math.degrees(ang), 6),
                }
                for idx, (fx, fy, ang) in enumerate(sensors_veh.VEHICLE_RAYS)
            ],
            "max_range_in": float(sensors_veh.MAX_RANGE_IN),
            "noise_in": 0.3,
            "dropout": 0.05,
            "vehicle_gate_in": 2.0,
            "centre_y_in": float(sensors_veh.CENTRE_Y),
            "vehicle_map": {
                "min_hits": 3,
                "cluster_in": 6.0,
            },
            "provenance": "open_qa_assumption",
        },
        "camera": {
            "tag_pose_in": [float(v) for v in sensors_cam.TAG_POSE],
            "flag_pose_in": [float(v) for v in sensors_cam.FLAG_POSE],
            "forward_in": float(sensors_cam.CAMERA_FORWARD_IN),
            "fov_rad": float(sensors_cam.CAMERA_FOV_RAD),
            "fov_deg": round(math.degrees(sensors_cam.CAMERA_FOV_RAD), 6),
            "max_range_in": float(sensors_cam.CAMERA_MAX_RANGE_IN),
            "apriltag_family": "tagStandard41h12",
            "apriltag_ids": [1, 2, 3],
            "provenance": "open_qa_assumption",
        },
        "lap_line": {
            "checker_band": _json_safe(field_raw["features"]["checker_band"]),
            "provenance": "organizer_cad_june2026",
        },
    }

    scoring_section = {
        "rule_set": "GM2-V3-2026-10-04",
        "bonus_s": float(lapmodel.BONUS_S),
        "auto_stop_s": float(lapmodel.AUTO_STOP_S),
        "hard_cap_s": 180.0,
        "exchange_s": float(lapmodel.EXCHANGE_S),
        "uturn_radius_in": float(lapmodel.UTURN_RADIUS_IN),
        "uturn_transition_in": float(lapmodel.UTURN_TRANSITION_IN),
        "straight_in": float(lapmodel.STRAIGHT_IN),
        "contact_penalty_s": float(lapmodel.CONTACT_PENALTY_S),
        "entry_in": float(lapmodel.ENTRY_IN),
        "pit_detour_in": float(lapmodel.PIT_DETOUR_IN),
        "park_in": float(lapmodel.PARK_IN),
        "fixed_stops_s": float(lapmodel.FIXED_STOPS_S),
        "envelopes": _json_safe(lapmodel.ENVELOPES),
        "points": {
            "green_start": 10,
            "course_entry": 25,
            "finish_3_laps": 100,
            "speed_bonus": 30,
            "final_parking": 15,
            "parking_min_overlap_fraction": 0.75,
            "wall_clean_per_lap": 15,
            "vehicle_clean_per_lap": 25,
            "final_lap_flag": 25,
            "tire_drop_assigned": 25,
            "tire_drop_other": 12,
            "tire_pickup_assigned": 40,
            "tire_pickup_other": 20,
            "timed_exchange_monolithic": 65,
            "early_start_penalty": -2,
            "publicity": 10,
            "robot_max_total": 390,
        },
        "provenance": "open_qa_assumption",
    }

    motor_md = (root / "docs/motor-dimensions-published.md").read_text(encoding="utf-8")
    motor_published_section = _parse_motor_published(motor_md)

    qa_variants_section = {
        "quadrant_reading_modes": _json_safe(
            field_raw["features"]["obstacle_quadrants"].get("interpretations", [])
        ),
        "apriltag_mount_variants": [
            {
                "id": "pit_post",
                "pose_in": [float(v) for v in sensors_cam.TAG_POSE],
                "open_question": "QA02",
                "note": "Default overhead/post mount near pit divider & start area (GM2 §3.4.1 / App. G).",
            },
            {
                "id": "east_divider",
                "pose_in": [28.0, 24.0],
                "open_question": "QA02",
                "note": "East face of pit divider wall separating pit area from racecourse (GM2 §3.3).",
            },
            {
                "id": "west_wall",
                "pose_in": [1.1, 39.0],
                "open_question": "QA02",
                "note": "West pit-area perimeter wall behind start/pit boxes.",
            },
        ],
        "start_trigger_modes": [
            {
                "id": "flag_raise",
                "open_question": "QA08",
                "note": "GM2 V3 §3.4.2: flag secured down, referee raises flag to start match (boot default).",
            },
            {
                "id": "flag_lower",
                "open_question": "QA08",
                "note": "GM2 V3 §3.1: alternate wording ('when the green flag is lowered').",
            },
            {
                "id": "switch_hold_5s",
                "hold_s": 5.0,
                "open_question": "QA08",
                "note": "GM1 V3 R03 / QA08 fallback: 5.0 s static hold after start-switch actuation.",
            },
        ],
        "g02_tolerance_options_in": [0.0, 0.5, 1.0],
        "pit_fixture_options": [
            {
                "id": "proposed_14mm_rails",
                "pit_fixture_enabled": True,
                "rail_height_mm": 14.0,
                "note": "Proposed 14 mm pit-box guide rails (boot default).",
            },
            {
                "id": "organizer_bare_floor_0mm",
                "pit_fixture_enabled": False,
                "rail_height_mm": 0.0,
                "note": "0 mm organizer bare plywood floor without pit-box rails.",
            },
        ],
        "r01_chassis_notes": {
            "square_10in": {"status": "PASS", "note": "Full 10x10x3 in minimum lower base; fits 12x12x12 in start cube."},
            "round_10in": {"status": "QA01_ROUND_10IN", "note": "10 in circle; contingent on QA01 ruling on corner footprint."},
            "round_8_5in": {"status": "QA01_COMPACT_STUDY", "note": "8.5 in < 10x10 in minimum base; strictly QA01-contingent study."},
            "square_8_5in": {"status": "QA01_COMPACT_STUDY", "note": "8.5 in < 10x10 in minimum base; strictly QA01-contingent study."},
        },
        "provenance": "open_qa_assumption",
    }

    mechanisms_extended_section = {
        "beveled_wedge_roller_scoop": {
            "id": "beveled_wedge_roller_scoop",
            "label": "Beveled-Wedge Roller Scoop (0 mm Bare-Floor Study)",
            "mechanism_mass_kg": 0.34,
            "mechanism_length_extra_in": 0.0,
            "mechanism_height_in": 6.4,
            "has_pickup": True,
            "gate_travel_mm": 54.0,
            "lift_max_force_n": 20.0,
            "intake_width_mm": 152.0,
            "mechanism_com_x_m": 0.040,
            "mechanism_com_y_m": 0.055,
            "bare_floor_capable": True,
            "toe_clearance_mm": 1.5,
            "bevel_deg": 10.0,
            "provenance": "synthetic_bare_floor_study",
            "note": "Unmeasured synthetic bare-floor scoop concept with 1.5 mm toe skim, active intake/eject roller, and gate-coupled top bore finger.",
        },
        "bore_mandrel_fork": {
            "id": "bore_mandrel_fork",
            "label": "34 mm Bore-Mandrel Fork (0 mm Bare-Floor Study)",
            "mechanism_mass_kg": 0.28,
            "mechanism_length_extra_in": 0.0,
            "mechanism_height_in": 8.2,
            "has_pickup": True,
            "gate_travel_mm": 54.0,
            "lift_max_force_n": 19.0,
            "intake_width_mm": 126.0,
            "mechanism_com_x_m": 0.034,
            "mechanism_com_y_m": 0.072,
            "bare_floor_capable": True,
            "mandrel_od_mm": 34.0,
            "tire_bore_id_mm": 40.30,
            "provenance": "synthetic_bare_floor_study",
            "note": "Unmeasured synthetic bore-engaging 34 mm tapered mandrel sized for the 40.30 mm tire bore.",
        },
    }

    policies_section = {
        "rl_v2": _load_policy(
            root,
            "derived/rl-v2/trained-weights.json",
            policy_id="rl_v2",
            label="Trained on v10 CCW gate",
            training_world_id="v10-ccw-gate",
            provenance="synthetic_rl_v2",
        ),
        "rl_v3_primary": _load_policy(
            root,
            "derived/rl-v3/world-ccw-line-sq-adv-align/trained-weights.json",
            policy_id="rl_v3_primary",
            label="Trained on world-ccw-line-sq-adv-align",
            training_world_id="world-ccw-line-sq-adv-align",
            provenance="synthetic_rl_v3",
        ),
    }

    provenance_section = {
        "framing": (
            "Personal hobby and learning project for the IEEE SoutheastCon 2027 Stock Car Race; "
            "synthetic simulation data only, not measured physical hardware or competition qualification."
        ),
        "default_world": default_world_id,
        "tags": {
            "field": "organizer_cad_june2026",
            "motor_published": "published_spec_not_measured",
            "worlds": "open_qa_assumption",
            "obstacles": "open_qa_assumption",
            "sensors": "open_qa_assumption",
            "scoring": "open_qa_assumption",
            "rl_v2": "synthetic_rl_v2",
            "rl_v3_primary": "synthetic_rl_v3",
        },
        "tag_descriptions": {
            "organizer_cad_june2026": (
                "Derived from derived/organizer-cad-v10/field-v10.json (June 2026 organizer CAD extraction; "
                "not a measured physical arena)."
            ),
            "published_spec_not_measured": (
                "Published Pololu #4754 manufacturer values from docs/motor-dimensions-published.md; "
                "caliper checks on received motors still required."
            ),
            "open_qa_assumption": (
                "Working-assumption constants from software/stockcar/*.py for open organizer questions QA01-QA10; "
                "not official rules rulings."
            ),
            "synthetic_rl_v2": (
                "Synthetic 38-weight linear tanh policy from derived/rl-v2/trained-weights.json "
                "(Trained on v10 CCW gate)."
            ),
            "synthetic_rl_v3": (
                "Synthetic 38-weight linear tanh policy from "
                "derived/rl-v3/world-ccw-line-sq-adv-align/trained-weights.json "
                "(Trained on world-ccw-line-sq-adv-align)."
            ),
        },
    }

    return _json_safe(
        {
            "schema": SCHEMA_VERSION,
            "provenance": provenance_section,
            "source_hashes": source_hashes,
            "field": field_section,
            "worlds": worlds_section,
            "obstacles": obstacles_section,
            "sensors": sensors_section,
            "scoring": scoring_section,
            "motor_published": motor_published_section,
            "policies": policies_section,
            "qa_variants": qa_variants_section,
            "mechanisms_extended": mechanisms_extended_section,
        }
    )


def serialize_catalog(catalog: dict[str, Any]) -> str:
    payload = json.dumps(catalog, indent=2, sort_keys=True, ensure_ascii=True) + "\n"
    lowered = payload.lower()
    for forbidden in ("/workspace/", "/home/vscode/", "/users/", ".step", ".f3d"):
        if forbidden in lowered:
            raise ValueError(f"Refusing to emit catalog containing forbidden token {forbidden!r}")
    return payload


def _parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Sync read-only repo inputs into arena_sim/project/data/arena-catalog.json."
    )
    parser.add_argument(
        "command",
        nargs="?",
        choices=("emit", "check"),
        default=None,
        help="Optional positional action ('emit' or 'check').",
    )
    parser.add_argument(
        "--check",
        action="store_true",
        help="Verify the existing arena-catalog.json matches freshly synced repo data byte-for-byte.",
    )
    parser.add_argument(
        "--emit",
        action="store_true",
        help="Write arena-catalog.json from checked-out working-tree inputs.",
    )
    parser.add_argument(
        "--offline",
        action="store_true",
        help="Confirm offline working-tree-only mode (no network access is ever performed).",
    )
    parser.add_argument(
        "--out",
        default=None,
        help=f"Optional output JSON path (default: {DEFAULT_OUTPUT_REL}).",
    )
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = _parse_args(argv)
    if args.command == "check" and args.emit:
        print("ERROR: cannot combine positional 'check' with --emit", file=sys.stderr)
        return 2
    if args.command == "emit" and args.check:
        print("ERROR: cannot combine positional 'emit' with --check", file=sys.stderr)
        return 2

    check_mode = args.check or args.command == "check"
    repo_root = pathlib.Path(__file__).resolve().parents[2]
    out_path = pathlib.Path(args.out) if args.out else (repo_root / DEFAULT_OUTPUT_REL)

    catalog = build_catalog(repo_root)
    expected_text = serialize_catalog(catalog)

    if check_mode:
        if not out_path.is_file():
            print(f"MISSING: {out_path} does not exist; run emit first.", file=sys.stderr)
            return 1
        actual_text = out_path.read_text(encoding="utf-8")
        if actual_text != expected_text:
            print(f"STALE: {out_path} differs from synced repo inputs.", file=sys.stderr)
            return 1
        digest = hashlib.sha256(expected_text.encode("utf-8")).hexdigest()
        print(f"OK: {out_path.relative_to(repo_root) if out_path.is_relative_to(repo_root) else out_path.name} sha256={digest}")
        return 0

    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(expected_text, encoding="utf-8")
    digest = hashlib.sha256(expected_text.encode("utf-8")).hexdigest()
    print(f"EMITTED: {out_path.relative_to(repo_root) if out_path.is_relative_to(repo_root) else out_path.name} sha256={digest}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
