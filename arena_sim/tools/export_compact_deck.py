#!/usr/bin/env python3
"""Open-source zero-vendor-CAD parametric printable 8.5 in compact deck exporter (stdlib-only).

Consumes an optional ``robot-config/1`` JSON (defaulting to ``round_8_5in`` +
``compliant_roller_scoop`` + ``202.0 mm`` track, matching the 20/20 390/390 synthetic
Jolt benchmark configuration) and emits a complete DIY fabrication bundle:

  1. ``compact_deck_8_5in.stl``         — Watertight closed 2-manifold binary STL
                                          (5.0 mm deck, wheel slots, recessed intake bay,
                                          Pololu #1995 bracket / caster / Pico 2 / E-stop holes)
  2. ``rear_caster_riser.stl``          — Watertight closed 2-manifold binary STL of the exact
                                          parametric shaft-down rear ball-caster spacer (6.91 mm)
  3. ``scoop_mount_bracket.stl``        — Watertight closed 2-manifold binary STL of the front
                                          recessed-intake mounting saddle (5.0 mm, M3 holes)
  4. ``compact_deck_drill_template.svg`` — True-scale 1:1 mm SVG drill template with an
                                          exact 100.0 mm printer calibration check bar
  5. ``compact_deck_2d.dxf``            — ASCII R12 2D contour (OUTLINE + HOLES layers)
  6. ``pico2_wiring_pinout.svg``        — Provisional Raspberry Pi Pico 2 (RP2350) wiring
                                          schematic matching firmware/pico2/config.py verbatim
  7. ``compact_deck_fit_report.json``   — Shaft-down vertical stack-up, sizing-box,
                                          motor-gap, ligament, and 3-STL manifold checks
  8. ``pico2_bench_checklist.md``       — Honest E02/E03 bench bring-up & fit_motor.py guide
  9. Optional ``--step``                — CadQuery STEP export when ``cadquery`` is installed

All geometry derives from published Pololu specifications and synthetic simulation
parameters — physical caliper verification on actual parts is required before machining.
"""
from __future__ import annotations

import argparse
import collections
import json
import math
import pathlib
import struct
import sys
from typing import Any

sys.dont_write_bytecode = True

IN_TO_MM = 25.4
MM_TO_IN = 1.0 / 25.4
SIZING_BOX_LIMIT_IN = 10.0
R01_MAX_START_CUBE_IN = 12.0
PRELOAD_TIRE_FRONT_OVERHANG_IN = 1.34
HISTORICAL_STEP_SHAFT_L_MM = 22.0
MOTOR_GAP_MIN_MM = 8.0
LIGAMENT_MIN_MM = 4.0

# Reference shaft-down mechanical constants matching derived/drivetrain-mule-v10/geometry.json (read-only)
GEARBOX_CENTER_ABOVE_MOUNT_MM = 18.4
SHAFT_OFFSET_MM = 7.0
DECK_THICKNESS_MM = 5.0
BRACKET_HOLE_PITCH_MM = 14.8
BRACKET_HOLE_DIA_MM = 3.4
CASTER_HEIGHT_MM = 13.52
CASTER_SPACER_MM = 3.175
CASTER_HOLE_SPACING_MM = 14.7
CASTER_HOLE_DIA_MM = 2.5

UNMEASURED_DISCLAIMER = (
    "SYNTHETIC / UNMEASURED TEMPLATE (AI-assisted hobby/learning project) — "
    "verify print scale with the 100.0 mm check bar and measure physical Pololu parts "
    "with calipers before cutting or drilling."
)

DEFAULT_COMPACT_CONFIG: dict[str, Any] = {
    "schema": "robot-config/1",
    "chassis_id": "round_8_5in",
    "chassis_shape": "round",
    "chassis_width_in": 8.5,
    "chassis_length_in": 8.5,
    "deck_height_mm": 28.6,
    "motor_id": "pololu_4754_70to1",
    "motor_l_mm": 70.0,
    "motor_d_mm": 37.0,
    "motor_shaft_l_mm": 16.0,
    "wheel_id": "80mm_rubber",
    "wheel_diameter_mm": 80.0,
    "wheel_width_mm": 13.5,
    "hub_offset_mm": 21.1,
    "track_mm": 202.0,
    "mechanism_id": "compliant_roller_scoop",
    "has_pickup": True,
    "gate_travel_mm": 0.0,
    "mechanism_length_extra_in": 0.0,
    "intake_width_mm": 152.0,
    "mechanism_height_in": 6.5,
    "sensor_height_in": 4.5,
}

PRESET_CONFIGS: dict[str, dict[str, Any]] = {
    "compact_round_8_5in": dict(DEFAULT_COMPACT_CONFIG),
    "square_10in_bare_floor": {
        **DEFAULT_COMPACT_CONFIG,
        "chassis_id": "square_10in",
        "chassis_shape": "square",
        "chassis_width_in": 10.0,
        "chassis_length_in": 10.0,
        "track_mm": 202.0,
        "mechanism_id": "bore_mandrel_fork",
        "has_pickup": True,
        "gate_travel_mm": 54.0,
        "intake_width_mm": 126.0,
        "mechanism_height_in": 8.2,
    },
}


def load_deck_config(config_path: pathlib.Path | None, preset: str | None = None) -> dict[str, Any]:
    """Load optional robot-config/1 JSON overlaid onto a named preset (default round_8_5in)."""
    preset_key = (preset or "compact_round_8_5in").strip()
    if preset_key not in PRESET_CONFIGS:
        raise ValueError(f"Unsupported preset {preset_key!r} (expected one of {sorted(PRESET_CONFIGS)})")
    cfg = dict(PRESET_CONFIGS[preset_key])
    if config_path is None:
        return cfg
    raw = json.loads(config_path.read_text(encoding="utf-8"))
    if not isinstance(raw, dict):
        raise ValueError("Robot config JSON root must be an object")
    if raw.get("schema") not in (None, "robot-config/1"):
        raise ValueError(f"Unsupported schema {raw.get('schema')!r} (expected 'robot-config/1')")

    # Apply preset defaults when only preset IDs are specified
    chassis_id = str(raw.get("chassis_id", cfg["chassis_id"]))
    if chassis_id == "square_10in":
        cfg.update({"chassis_shape": "square", "chassis_width_in": 10.0, "chassis_length_in": 10.0})
    elif chassis_id == "round_10in":
        cfg.update({"chassis_shape": "round", "chassis_width_in": 10.0, "chassis_length_in": 10.0})
    elif chassis_id == "square_8_5in":
        cfg.update({"chassis_shape": "square", "chassis_width_in": 8.5, "chassis_length_in": 8.5})
    elif chassis_id == "round_8_5in":
        cfg.update({"chassis_shape": "round", "chassis_width_in": 8.5, "chassis_length_in": 8.5})

    mech_id = str(raw.get("mechanism_id", cfg["mechanism_id"]))
    if mech_id == "none_race_only":
        cfg.update({"has_pickup": False, "gate_travel_mm": 0.0, "intake_width_mm": 0.0, "mechanism_height_in": 3.5})
    elif mech_id == "fork_and_54mm_gate":
        cfg.update({"has_pickup": True, "gate_travel_mm": 54.0, "intake_width_mm": 126.0, "mechanism_height_in": 8.2})
    elif mech_id == "compliant_roller_scoop":
        cfg.update({"has_pickup": True, "gate_travel_mm": 0.0, "intake_width_mm": 152.0, "mechanism_height_in": 6.5})
    elif mech_id == "beveled_wedge_roller_scoop":
        cfg.update({"has_pickup": True, "gate_travel_mm": 54.0, "intake_width_mm": 152.0, "mechanism_height_in": 6.4})
    elif mech_id == "bore_mandrel_fork":
        cfg.update({"has_pickup": True, "gate_travel_mm": 54.0, "intake_width_mm": 126.0, "mechanism_height_in": 8.2})

    for key in (
        "chassis_id",
        "chassis_shape",
        "chassis_width_in",
        "chassis_length_in",
        "deck_height_mm",
        "motor_id",
        "motor_l_mm",
        "motor_d_mm",
        "motor_shaft_l_mm",
        "wheel_id",
        "wheel_diameter_mm",
        "wheel_width_mm",
        "hub_offset_mm",
        "track_mm",
        "mechanism_id",
        "has_pickup",
        "gate_travel_mm",
        "mechanism_length_extra_in",
        "intake_width_mm",
        "mechanism_height_in",
        "sensor_height_in",
    ):
        if key in raw and raw[key] is not None:
            cfg[key] = raw[key]
    return cfg


def build_deck_spec(cfg: dict[str, Any]) -> dict[str, Any]:
    """Compute exact 2D outer contour (CCW), through-holes, and dimensional fit report."""
    shape = str(cfg.get("chassis_shape", "round")).lower()
    width_mm = float(cfg["chassis_width_in"]) * IN_TO_MM
    length_mm = float(cfg["chassis_length_in"]) * IN_TO_MM
    half_w = 0.5 * width_mm
    half_l = 0.5 * length_mm
    thickness_mm = DECK_THICKNESS_MM

    wheel_d = float(cfg["wheel_diameter_mm"])
    wheel_r = 0.5 * wheel_d
    wheel_w = float(cfg["wheel_width_mm"])
    track_mm = float(cfg["track_mm"])
    half_track = 0.5 * track_mm
    hub_offset = float(cfg["hub_offset_mm"])
    motor_l = float(cfg["motor_l_mm"])
    has_pickup = bool(cfg.get("has_pickup", True))

    # Shaft-down vertical stack-up (matches derived/drivetrain-mule-v10/geometry.json)
    shaft_above_mount = GEARBOX_CENTER_ABOVE_MOUNT_MM - SHAFT_OFFSET_MM  # 11.4 mm
    deck_top_mm = wheel_r - shaft_above_mount  # 28.6 mm for 80 mm wheels
    deck_bottom_mm = deck_top_mm - thickness_mm  # 23.6 mm
    caster_riser_mm = deck_bottom_mm - (CASTER_HEIGHT_MM + CASTER_SPACER_MM)  # 6.905 mm

    # Wheel slot cutout (recessed when wheels intersect deck envelope)
    wheel_slot_half_l = minf_safe(0.5 * wheel_d + 5.0, half_l - 12.0)
    wheel_slot_inner_y = half_track - 0.5 * wheel_w - 3.0
    has_wheel_slots = wheel_slot_inner_y < (half_w - 2.0)

    # Recessed front tire intake pocket (matches RobotRig3D pocket geometry)
    pocket_half_w = 52.0 if shape == "round" and width_mm < 240.0 else 56.0
    pocket_back_x = max(16.0, half_l - 86.0)

    outer_pts = _build_outer_contour_ccw(
        shape=shape,
        half_l=half_l,
        half_w=half_w,
        has_pickup=has_pickup,
        pocket_back_x=pocket_back_x,
        pocket_half_w=pocket_half_w,
        has_wheel_slots=has_wheel_slots,
        wheel_slot_half_l=wheel_slot_half_l,
        wheel_slot_inner_y=wheel_slot_inner_y,
    )

    # Motor bracket #1995 mounting holes (3 per side at 14.8 mm pitch, 23.75 mm inboard of wheel center)
    motor_hole_y = max(30.0, min(wheel_slot_inner_y - 10.0, half_track - 23.75))
    holes: list[dict[str, Any]] = []
    for side in (-1.0, 1.0):
        for dx in (-BRACKET_HOLE_PITCH_MM, 0.0, BRACKET_HOLE_PITCH_MM):
            holes.append({
                "x": round(dx, 3),
                "y": round(side * motor_hole_y, 3),
                "diameter_mm": BRACKET_HOLE_DIA_MM,
                "group": "motor_bracket_1995",
                "label": "M3 #1995",
            })

    # Rear ball caster (2 x M2.5 at 14.7 mm spacing)
    rear_caster_x = -min(half_l - 22.0, 84.0)
    for sy in (-0.5 * CASTER_HOLE_SPACING_MM, 0.5 * CASTER_HOLE_SPACING_MM):
        holes.append({
            "x": round(rear_caster_x, 3),
            "y": round(sy, 3),
            "diameter_mm": CASTER_HOLE_DIA_MM,
            "group": "rear_ball_caster",
            "label": "M2.5 Caster",
        })

    # Front support skids (strictly inside circular envelope and outboard of 52 mm pit rails)
    if has_pickup:
        skid_z = min(72.0, half_w - 28.0)
        if shape == "round":
            max_skid_r = max(55.0, half_w - 14.0)
            skid_x = min(0.38 * length_mm, math.sqrt(max(100.0, max_skid_r * max_skid_r - skid_z * skid_z)))
        else:
            skid_x = 0.36 * length_mm
        for side in (-1.0, 1.0):
            holes.append({
                "x": round(skid_x, 3),
                "y": round(side * skid_z, 3),
                "diameter_mm": 3.2,
                "group": "front_skid",
                "label": "M3 Skid",
            })

    # Raspberry Pi Pico 2 carrier board mounting holes (4 x M2, 47 x 17 mm pattern)
    pico_cx = -38.0
    for dx in (-23.5, 23.5):
        for dy in (-8.5, 8.5):
            holes.append({
                "x": round(pico_cx + dx, 3),
                "y": round(dy, 3),
                "diameter_mm": 2.4,
                "group": "pico2_carrier",
                "label": "M2 Pico2",
            })

    # Battery strap tie-down holes (4 x M3)
    for bx in (-56.0, -18.0):
        for by in (-30.0, 30.0):
            holes.append({
                "x": round(bx, 3),
                "y": round(by, 3),
                "diameter_mm": 3.2,
                "group": "battery_mount",
                "label": "M3 Batt",
            })

    # Rear accessible top-mount E-stop cutout (16.2 mm panel bushing, clear of battery strap holes)
    estop_x = -min(half_l - 38.0, 64.0)
    estop_y = min(half_w - 52.0, 48.0)
    holes.append({
        "x": round(estop_x, 3),
        "y": round(estop_y, 3),
        "diameter_mm": 16.2,
        "group": "estop_switch",
        "label": "16mm E-Stop",
    })

    # Filter out any hole that falls too close to the outer contour or overlaps another hole
    validated_holes: list[dict[str, Any]] = []
    min_ligament_mm = 999.0
    for h in holes:
        hx, hy, hr = float(h["x"]), float(h["y"]), 0.5 * float(h["diameter_mm"])
        if not _point_in_polygon(hx, hy, outer_pts):
            continue
        edge_dist = _point_to_polygon_distance(hx, hy, outer_pts) - hr
        if edge_dist < 2.5:
            continue
        overlap = False
        for prev in validated_holes:
            d_c = math.hypot(hx - float(prev["x"]), hy - float(prev["y"]))
            lig = d_c - hr - 0.5 * float(prev["diameter_mm"])
            if lig < 2.0:
                overlap = True
                break
            min_ligament_mm = min(min_ligament_mm, lig)
        if overlap:
            continue
        min_ligament_mm = min(min_ligament_mm, edge_dist)
        validated_holes.append(h)

    # Fit & rules checks (mirrors RobotConfig.evaluate_gates())
    chassis_w_in = float(cfg["chassis_width_in"])
    chassis_l_in = float(cfg["chassis_length_in"])
    deck_h_cfg_mm = float(cfg.get("deck_height_mm", 28.6))
    mech_len_extra_in = float(cfg.get("mechanism_length_extra_in", 0.0))
    gate_travel_mm = float(cfg.get("gate_travel_mm", 0.0))
    motor_shaft_l_mm = float(cfg.get("motor_shaft_l_mm", 16.0))

    overall_w_mm = max(width_mm, track_mm + wheel_w)
    overall_w_in = overall_w_mm * MM_TO_IN
    overall_l_in = chassis_l_in + mech_len_extra_in
    overall_h_in = max(float(cfg.get("mechanism_height_in", 6.5)), float(cfg.get("sensor_height_in", 4.5))) + (deck_h_cfg_mm - 28.6) * MM_TO_IN
    sizing_box_pass = (
        overall_w_in <= SIZING_BOX_LIMIT_IN + 1e-6
        and overall_l_in <= SIZING_BOX_LIMIT_IN + 1e-6
        and overall_h_in <= SIZING_BOX_LIMIT_IN + 1e-6
    )
    motor_gap_mm = track_mm - 2.0 * hub_offset - 2.0 * motor_l
    motor_gap_pass = motor_gap_mm >= MOTOR_GAP_MIN_MM - 1e-6
    riser_pass = caster_riser_mm > 0.0
    ligament_pass = min_ligament_mm >= LIGAMENT_MIN_MM - 1e-6

    # GM1 V3 R01 dual gates + 16 mm vs 22 mm D-shaft hub check (mirrors RobotConfig.evaluate_gates())
    preload_tire_overhang_in = PRELOAD_TIRE_FRONT_OVERHANG_IN if has_pickup else 0.0
    gate_protrusion_in = 0.25 if (has_pickup and gate_travel_mm > 0.0) else 0.0
    stowed_flag_height_in = (deck_h_cfg_mm + 96.0) * MM_TO_IN
    start_cube_width_in = overall_w_in
    start_cube_length_in = overall_l_in + preload_tire_overhang_in + gate_protrusion_in
    start_cube_height_in = max(overall_h_in, stowed_flag_height_in)
    r01_max_start_cube_12in_pass = (
        start_cube_width_in <= R01_MAX_START_CUBE_IN + 1e-6
        and start_cube_length_in <= R01_MAX_START_CUBE_IN + 1e-6
        and start_cube_height_in <= R01_MAX_START_CUBE_IN + 1e-6
    )

    r01_min_base_10x10x3_status = "QA01_COMPACT_STUDY"
    if shape == "square" and chassis_w_in >= 10.0 - 1e-6 and chassis_l_in >= 10.0 - 1e-6 and overall_h_in >= 3.0 - 1e-6:
        r01_min_base_10x10x3_status = "PASS"
    elif shape == "round" and chassis_w_in >= 10.0 - 1e-6 and chassis_l_in >= 10.0 - 1e-6:
        r01_min_base_10x10x3_status = "QA01_ROUND_10IN"

    shaft_short_for_hub = motor_shaft_l_mm < hub_offset - 0.5
    shaft_protrudes_wheel = motor_shaft_l_mm > hub_offset + 0.5 * wheel_w
    compact_track_conflict = track_mm < 202.0 and motor_l >= 68.0
    motor_hub_conflict = shaft_short_for_hub or shaft_protrudes_wheel or compact_track_conflict
    conflict_tag = "CONFLICT" if motor_hub_conflict else "CLEARED"
    d_shaft_conflict_note = (
        f"{conflict_tag}: Pololu #4754 D-shaft 16 mm (published) vs {HISTORICAL_STEP_SHAFT_L_MM:.0f} mm (historical STEP); "
        f"shaft={motor_shaft_l_mm:.1f} mm, hub_offset={hub_offset:.1f} mm, track={track_mm:.1f} mm, gap={motor_gap_mm:.1f} mm."
    )

    checks = [
        {"id": "sizing-box-10in", "value_in": round(max(overall_w_in, overall_l_in, overall_h_in), 3), "limit": "<= 10.0 in", "pass": sizing_box_pass},
        {"id": "r01-max-start-cube-12in", "value_in": round(max(start_cube_width_in, start_cube_length_in, start_cube_height_in), 3), "limit": "<= 12.0 in", "pass": r01_max_start_cube_12in_pass},
        {"id": "motor-body-gap", "value_mm": round(motor_gap_mm, 2), "limit": ">= 8.0 mm", "pass": motor_gap_pass},
        {"id": "caster-riser-positive", "value_mm": round(caster_riser_mm, 2), "limit": "> 0.0 mm", "pass": riser_pass},
        {"id": "hole-ligament-min", "value_mm": round(min_ligament_mm, 2), "limit": ">= 4.0 mm", "pass": ligament_pass},
    ]

    fit_report = {
        "schema": "arena-sim/compact-deck-fit/1",
        "disclaimer": UNMEASURED_DISCLAIMER,
        "chassis_id": str(cfg.get("chassis_id", "round_8_5in")),
        "chassis_shape": shape,
        "mechanism_id": str(cfg.get("mechanism_id", "compliant_roller_scoop")),
        "deck": {
            "width_mm": round(width_mm, 2),
            "length_mm": round(length_mm, 2),
            "thickness_mm": thickness_mm,
            "top_above_floor_mm": round(deck_top_mm, 2),
            "bottom_above_floor_mm": round(deck_bottom_mm, 2),
            "has_wheel_slots": has_wheel_slots,
            "wheel_slot_inner_y_mm": round(wheel_slot_inner_y, 2),
            "has_intake_pocket": has_pickup,
            "intake_pocket_back_x_mm": round(pocket_back_x, 2),
            "intake_pocket_width_mm": round(2.0 * pocket_half_w, 2),
        },
        "stack": {
            "wheel_diameter_mm": round(wheel_d, 2),
            "wheel_radius_mm": round(wheel_r, 2),
            "shaft_above_mount_mm": round(shaft_above_mount, 2),
            "caster_riser_mm": round(caster_riser_mm, 2),
        },
        "lateral": {
            "track_mm": round(track_mm, 2),
            "motor_hole_y_mm": round(motor_hole_y, 2),
            "overall_width_mm": round(overall_w_mm, 2),
            "overall_width_in": round(overall_w_in, 3),
            "overall_length_in": round(overall_l_in, 3),
            "motor_gap_mm": round(motor_gap_mm, 2),
        },
        "r01": {
            "max_start_cube_12in_pass": r01_max_start_cube_12in_pass,
            "start_cube_width_in": round(start_cube_width_in, 3),
            "start_cube_length_in": round(start_cube_length_in, 3),
            "start_cube_height_in": round(start_cube_height_in, 3),
            "min_base_10x10x3_status": r01_min_base_10x10x3_status,
        },
        "d_shaft": {
            "motor_shaft_l_mm": round(motor_shaft_l_mm, 2),
            "historical_step_shaft_l_mm": round(HISTORICAL_STEP_SHAFT_L_MM, 2),
            "hub_offset_mm": round(hub_offset, 2),
            "motor_hub_conflict": motor_hub_conflict,
            "d_shaft_conflict_note": d_shaft_conflict_note,
        },
        "hole_count": len(validated_holes),
        "holes": validated_holes,
        "checks": checks,
        "all_checks_pass": all(bool(c["pass"]) for c in checks),
    }

    return {
        "outer_pts": outer_pts,
        "holes": validated_holes,
        "thickness_mm": thickness_mm,
        "fit_report": fit_report,
    }


def minf_safe(a: float, b: float) -> float:
    return a if a < b else b


def _arc_points(radius: float, a0: float, a1: float, step_rad: float = math.radians(5.0)) -> list[tuple[float, float]]:
    span = a1 - a0
    n = max(1, int(math.ceil(abs(span) / step_rad)))
    return [
        (radius * math.cos(a0 + span * i / n), radius * math.sin(a0 + span * i / n))
        for i in range(n + 1)
    ]


def _dedup_ring(pts: list[tuple[float, float]], eps: float = 1e-4) -> list[tuple[float, float]]:
    out: list[tuple[float, float]] = []
    for p in pts:
        if not out or math.hypot(p[0] - out[-1][0], p[1] - out[-1][1]) > eps:
            out.append((round(p[0], 5), round(p[1], 5)))
    if len(out) >= 2 and math.hypot(out[0][0] - out[-1][0], out[0][1] - out[-1][1]) <= eps:
        out.pop()
    return out


def _build_outer_contour_ccw(
    shape: str,
    half_l: float,
    half_w: float,
    has_pickup: bool,
    pocket_back_x: float,
    pocket_half_w: float,
    has_wheel_slots: bool,
    wheel_slot_half_l: float,
    wheel_slot_inner_y: float,
) -> list[tuple[float, float]]:
    if shape != "round":
        pts: list[tuple[float, float]] = []
        if has_pickup:
            pts.extend([(pocket_back_x, pocket_half_w), (half_l, pocket_half_w), (half_l, half_w)])
        else:
            pts.extend([(half_l, 0.0), (half_l, half_w)])
        if has_wheel_slots:
            pts.extend([
                (wheel_slot_half_l, half_w),
                (wheel_slot_half_l, wheel_slot_inner_y),
                (-wheel_slot_half_l, wheel_slot_inner_y),
                (-wheel_slot_half_l, half_w),
            ])
        pts.extend([(-half_l, half_w), (-half_l, -half_w)])
        if has_wheel_slots:
            pts.extend([
                (-wheel_slot_half_l, -half_w),
                (-wheel_slot_half_l, -wheel_slot_inner_y),
                (wheel_slot_half_l, -wheel_slot_inner_y),
                (wheel_slot_half_l, -half_w),
            ])
        if has_pickup:
            pts.extend([(half_l, -half_w), (half_l, -pocket_half_w), (pocket_back_x, -pocket_half_w)])
        else:
            pts.append((half_l, -half_w))
        return _dedup_ring(pts)

    r = min(half_l, half_w)
    ang_p = math.asin(min(0.85, pocket_half_w / r)) if has_pickup else 0.0
    ang_wf = math.acos(min(0.85, wheel_slot_half_l / r)) if has_wheel_slots else (0.5 * math.pi)
    if has_wheel_slots and ang_wf <= ang_p + 0.05:
        has_wheel_slots = False

    pts = []
    if has_pickup:
        pts.append((pocket_back_x, pocket_half_w))
        if has_wheel_slots:
            pts.extend(_arc_points(r, ang_p, ang_wf))
            pts.append((wheel_slot_half_l, wheel_slot_inner_y))
            pts.append((-wheel_slot_half_l, wheel_slot_inner_y))
            pts.extend(_arc_points(r, math.pi - ang_wf, math.pi + ang_wf))
            pts.append((-wheel_slot_half_l, -wheel_slot_inner_y))
            pts.append((wheel_slot_half_l, -wheel_slot_inner_y))
            pts.extend(_arc_points(r, 2.0 * math.pi - ang_wf, 2.0 * math.pi - ang_p))
        else:
            pts.extend(_arc_points(r, ang_p, 2.0 * math.pi - ang_p))
        pts.append((pocket_back_x, -pocket_half_w))
    else:
        if has_wheel_slots:
            pts.extend(_arc_points(r, 0.0, ang_wf))
            pts.append((wheel_slot_half_l, wheel_slot_inner_y))
            pts.append((-wheel_slot_half_l, wheel_slot_inner_y))
            pts.extend(_arc_points(r, math.pi - ang_wf, math.pi + ang_wf))
            pts.append((-wheel_slot_half_l, -wheel_slot_inner_y))
            pts.append((wheel_slot_half_l, -wheel_slot_inner_y))
            pts.extend(_arc_points(r, 2.0 * math.pi - ang_wf, 2.0 * math.pi))
        else:
            pts.extend(_arc_points(r, 0.0, 2.0 * math.pi))
    return _dedup_ring(pts)


# ==============================================================================
# Pure-Python 2D Polygon-with-Holes Ear-Clipping & Watertight 2-Manifold Binary STL
# ==============================================================================

def _signed_area_2d(pts: list[tuple[float, float]]) -> float:
    area = 0.0
    n = len(pts)
    for i in range(n):
        x0, y0 = pts[i]
        x1, y1 = pts[(i + 1) % n]
        area += x0 * y1 - x1 * y0
    return 0.5 * area


def _cross2d(a: tuple[float, float], b: tuple[float, float], c: tuple[float, float]) -> float:
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def _point_in_polygon(px: float, py: float, poly: list[tuple[float, float]]) -> bool:
    inside = False
    n = len(poly)
    for i in range(n):
        x0, y0 = poly[i]
        x1, y1 = poly[(i + 1) % n]
        if (y0 > py) != (y1 > py):
            x_int = x0 + (py - y0) * (x1 - x0) / (y1 - y0)
            if px < x_int:
                inside = not inside
    return inside


def _point_to_segment_distance(px: float, py: float, ax: float, ay: float, bx: float, by: float) -> float:
    dx, dy = bx - ax, by - ay
    l2 = dx * dx + dy * dy
    if l2 <= 1e-12:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / l2))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def _point_to_polygon_distance(px: float, py: float, poly: list[tuple[float, float]]) -> float:
    best = float("inf")
    n = len(poly)
    for i in range(n):
        a = poly[i]
        b = poly[(i + 1) % n]
        best = min(best, _point_to_segment_distance(px, py, a[0], a[1], b[0], b[1]))
    return best


def _point_in_triangle_strict(
    p: tuple[float, float],
    a: tuple[float, float],
    b: tuple[float, float],
    c: tuple[float, float],
    eps: float = 1e-9,
) -> bool:
    c1 = _cross2d(a, b, p)
    c2 = _cross2d(b, c, p)
    c3 = _cross2d(c, a, p)
    return c1 >= -eps and c2 >= -eps and c3 >= -eps


def _make_hole_ring_cw(cx: float, cy: float, radius: float, segments: int = 16) -> list[tuple[float, float]]:
    # Clockwise winding for interior holes
    return [
        (round(cx + radius * math.cos(-2.0 * math.pi * i / segments), 5),
         round(cy + radius * math.sin(-2.0 * math.pi * i / segments), 5))
        for i in range(segments)
    ]


def _bridge_holes_into_outer(
    outer_pts: list[tuple[float, float]],
    hole_rings_cw: list[list[tuple[float, float]]],
) -> tuple[list[tuple[float, float]], list[int], list[list[int]]]:
    """Splice CW hole polygons into the CCW outer polygon via Eberly rightmost-ray bridges.

    Returns ``(all_vertices_2d, merged_index_loop, hole_index_loops)`` where shared
    vertex indices ensure bridge half-edges cancel identically during 3D extrusion.
    """
    verts: list[tuple[float, float]] = list(outer_pts)
    merged: list[int] = list(range(len(outer_pts)))
    hole_loops: list[list[int]] = []

    indexed_holes: list[tuple[float, int, list[int]]] = []
    for hring in hole_rings_cw:
        base = len(verts)
        verts.extend(hring)
        h_ids = list(range(base, base + len(hring)))
        hole_loops.append(h_ids)
        # Find rightmost vertex in this hole
        rm_local = max(range(len(hring)), key=lambda idx: (hring[idx][0], hring[idx][1]))
        indexed_holes.append((hring[rm_local][0], rm_local, h_ids))

    # Process holes from rightmost to leftmost so earlier bridges never obstruct later rays
    indexed_holes.sort(key=lambda item: item[0], reverse=True)

    for _rm_x, rm_local, h_ids in indexed_holes:
        m_idx = h_ids[rm_local]
        mx, my = verts[m_idx]

        # Cast horizontal ray +X from M=(mx, my) against edges of current merged polygon
        best_x = float("inf")
        best_edge_pos = -1
        n_m = len(merged)
        for i in range(n_m):
            a_id = merged[i]
            b_id = merged[(i + 1) % n_m]
            ax, ay = verts[a_id]
            bx, by = verts[b_id]
            if (ay <= my < by) or (by <= my < ay):
                x_hit = ax + (my - ay) * (bx - ax) / (by - ay)
                if x_hit >= mx - 1e-9 and x_hit < best_x:
                    best_x = x_hit
                    best_edge_pos = i
            elif abs(ay - my) <= 1e-9 and ax >= mx - 1e-9 and ax < best_x:
                best_x = ax
                best_edge_pos = i

        if best_edge_pos < 0:
            # Fallback: nearest visible vertex in merged polygon
            bridge_pos = min(
                range(n_m),
                key=lambda idx: math.hypot(verts[merged[idx]][0] - mx, verts[merged[idx]][1] - my),
            )
        else:
            a_pos = best_edge_pos
            b_pos = (best_edge_pos + 1) % n_m
            a_id = merged[a_pos]
            b_id = merged[b_pos]
            p_pos = a_pos if verts[a_id][0] >= verts[b_id][0] else b_pos
            p_pt = verts[merged[p_pos]]
            i_pt = (best_x, my)

            # Check if any reflex vertex of merged lies inside triangle (M, I, P)
            tri = [verts[m_idx], i_pt, p_pt]
            if _cross2d(tri[0], tri[1], tri[2]) < 0.0:
                tri = [verts[m_idx], p_pt, i_pt]

            best_pos = p_pos
            best_ang = float("inf")
            best_dist = float("inf")
            for k in range(n_m):
                vk_id = merged[k]
                if vk_id in (m_idx, merged[p_pos]):
                    continue
                vk = verts[vk_id]
                if vk[0] < mx - 1e-9:
                    continue
                prev_k = verts[merged[(k - 1) % n_m]]
                next_k = verts[merged[(k + 1) % n_m]]
                if _cross2d(prev_k, vk, next_k) >= 0.0:
                    continue  # convex vertex cannot block visibility
                if _point_in_triangle_strict(vk, tri[0], tri[1], tri[2]):
                    ang = abs(math.atan2(vk[1] - my, vk[0] - mx))
                    dist = math.hypot(vk[0] - mx, vk[1] - my)
                    if ang < best_ang - 1e-9 or (abs(ang - best_ang) <= 1e-9 and dist < best_dist):
                        best_ang = ang
                        best_dist = dist
                        best_pos = k
            bridge_pos = best_pos

        # Rotate hole loop so it starts at rm_local
        rot_hole = h_ids[rm_local:] + h_ids[:rm_local]
        bridge_v = merged[bridge_pos]
        # Splice: ... bridge_v -> rot_hole[0] -> ... -> rot_hole[-1] -> rot_hole[0] -> bridge_v ...
        merged = (
            merged[: bridge_pos + 1]
            + rot_hole
            + [rot_hole[0], bridge_v]
            + merged[bridge_pos + 1 :]
        )

    return verts, merged, hole_loops


def _ear_clip_triangulate(verts: list[tuple[float, float]], loop: list[int]) -> list[tuple[int, int, int]]:
    """Ear-clipping triangulation of a simple CCW polygon (including zero-width hole bridges)."""
    poly = list(loop)
    tris: list[tuple[int, int, int]] = []
    guard = len(poly) * len(poly) + 64

    while len(poly) > 3 and guard > 0:
        guard -= 1
        ear_found = False
        n = len(poly)
        for i in range(n):
            i_prev = poly[(i - 1) % n]
            i_curr = poly[i]
            i_next = poly[(i + 1) % n]
            if i_prev == i_curr or i_curr == i_next or i_prev == i_next:
                poly.pop(i)
                ear_found = True
                break
            a, b, c = verts[i_prev], verts[i_curr], verts[i_next]
            area2 = _cross2d(a, b, c)
            if area2 <= 1e-10:
                continue
            blocked = False
            for j in range(n):
                vj_id = poly[j]
                if vj_id in (i_prev, i_curr, i_next):
                    continue
                vj = verts[vj_id]
                # Skip vertices coincident with triangle corners (hole bridge duplicates)
                if (
                    (abs(vj[0] - a[0]) < 1e-9 and abs(vj[1] - a[1]) < 1e-9)
                    or (abs(vj[0] - b[0]) < 1e-9 and abs(vj[1] - b[1]) < 1e-9)
                    or (abs(vj[0] - c[0]) < 1e-9 and abs(vj[1] - c[1]) < 1e-9)
                ):
                    continue
                if _point_in_triangle_strict(vj, a, b, c):
                    blocked = True
                    break
            if not blocked:
                tris.append((i_prev, i_curr, i_next))
                poly.pop(i)
                ear_found = True
                break
        if not ear_found:
            # Remove collinear/degenerate zero-area vertex if present
            removed = False
            for i in range(len(poly)):
                a = verts[poly[(i - 1) % len(poly)]]
                b = verts[poly[i]]
                c = verts[poly[(i + 1) % len(poly)]]
                if abs(_cross2d(a, b, c)) <= 1e-8:
                    poly.pop(i)
                    removed = True
                    break
            if not removed:
                raise RuntimeError(f"Ear clipping stalled with {len(poly)} vertices remaining")

    if len(poly) == 3:
        a, b, c = verts[poly[0]], verts[poly[1]], verts[poly[2]]
        if _cross2d(a, b, c) > 1e-10:
            tris.append((poly[0], poly[1], poly[2]))
    return tris


def build_deck_triangles(spec: dict[str, Any], hole_segments: int = 16) -> list[tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]]:
    """Extrude the 2D outer contour + through-holes into a watertight closed 2-manifold triangle list."""
    outer_pts: list[tuple[float, float]] = spec["outer_pts"]
    holes: list[dict[str, Any]] = spec["holes"]
    thickness = float(spec["thickness_mm"])

    hole_rings_cw = [
        _make_hole_ring_cw(float(h["x"]), float(h["y"]), 0.5 * float(h["diameter_mm"]), segments=hole_segments)
        for h in holes
    ]
    verts_2d, merged_loop, hole_loops = _bridge_holes_into_outer(outer_pts, hole_rings_cw)
    tris_2d = _ear_clip_triangulate(verts_2d, merged_loop)

    top_v = [(p[0], p[1], thickness) for p in verts_2d]
    bot_v = [(p[0], p[1], 0.0) for p in verts_2d]

    tris_3d: list[tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]] = []
    # Top cap (+Z outward) & Bottom cap (-Z outward)
    for i, j, k in tris_2d:
        tris_3d.append((top_v[i], top_v[j], top_v[k]))
        tris_3d.append((bot_v[i], bot_v[k], bot_v[j]))

    # Outer perimeter walls (CCW outer -> outward normal)
    n_out = len(outer_pts)
    for i in range(n_out):
        j = (i + 1) % n_out
        tris_3d.append((bot_v[i], bot_v[j], top_v[j]))
        tris_3d.append((bot_v[i], top_v[j], top_v[i]))

    # Interior hole walls (CW hole -> inward-to-hole / outward-from-solid normal)
    for h_ids in hole_loops:
        nh = len(h_ids)
        for idx in range(nh):
            a = h_ids[idx]
            b = h_ids[(idx + 1) % nh]
            tris_3d.append((bot_v[a], bot_v[b], top_v[b]))
            tris_3d.append((bot_v[a], top_v[b], top_v[a]))

    return tris_3d


def verify_manifold_stl_mesh(
    tris: list[tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]]
) -> dict[str, Any]:
    """Verify exact closed 2-manifold edge pairing, positive volume, and bounding box."""
    directed_edges: collections.Counter[tuple[tuple[int, int, int], tuple[int, int, int]]] = collections.Counter()
    vol6 = 0.0
    xs: list[float] = []
    ys: list[float] = []
    zs: list[float] = []

    def q(v: tuple[float, float, float]) -> tuple[int, int, int]:
        return (int(round(v[0] * 10000.0)), int(round(v[1] * 10000.0)), int(round(v[2] * 10000.0)))

    for v0, v1, v2 in tris:
        for v in (v0, v1, v2):
            xs.append(v[0])
            ys.append(v[1])
            zs.append(v[2])
        # Signed 6x volume: v0 . (v1 x v2)
        cx = v1[1] * v2[2] - v1[2] * v2[1]
        cy = v1[2] * v2[0] - v1[0] * v2[2]
        cz = v1[0] * v2[1] - v1[1] * v2[0]
        vol6 += v0[0] * cx + v0[1] * cy + v0[2] * cz

        q0, q1, q2 = q(v0), q(v1), q(v2)
        directed_edges[(q0, q1)] += 1
        directed_edges[(q1, q2)] += 1
        directed_edges[(q2, q0)] += 1

    unpaired = 0
    non_manifold = 0
    for (u, v), cnt in directed_edges.items():
        if cnt != 1:
            non_manifold += 1
        if directed_edges.get((v, u), 0) != 1:
            unpaired += 1

    bbox = {
        "x_min_mm": round(min(xs), 3) if xs else 0.0,
        "x_max_mm": round(max(xs), 3) if xs else 0.0,
        "y_min_mm": round(min(ys), 3) if ys else 0.0,
        "y_max_mm": round(max(ys), 3) if ys else 0.0,
        "z_min_mm": round(min(zs), 3) if zs else 0.0,
        "z_max_mm": round(max(zs), 3) if zs else 0.0,
    }
    return {
        "triangle_count": len(tris),
        "watertight_manifold": (unpaired == 0 and non_manifold == 0 and vol6 > 0.0),
        "unpaired_half_edges": unpaired,
        "non_manifold_half_edges": non_manifold,
        "volume_mm3": round(vol6 / 6.0, 2),
        "bbox_mm": bbox,
    }


def write_binary_stl(
    out_path: pathlib.Path,
    tris: list[tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]],
    header_text: str = "arena-sim compact 8.5in printable deck (synthetic/unmeasured, units: mm)",
) -> None:
    """Write standard IEEE-754 little-endian binary STL."""
    hdr = header_text.encode("ascii", errors="replace")[:80].ljust(80, b" ")
    buf = bytearray()
    buf.extend(hdr)
    buf.extend(struct.pack("<I", len(tris)))
    for v0, v1, v2 in tris:
        ux, uy, uz = v1[0] - v0[0], v1[1] - v0[1], v1[2] - v0[2]
        vx, vy, vz = v2[0] - v0[0], v2[1] - v0[1], v2[2] - v0[2]
        nx = uy * vz - uz * vy
        ny = uz * vx - ux * vz
        nz = ux * vy - uy * vx
        nlen = math.sqrt(nx * nx + ny * ny + nz * nz)
        if nlen > 1e-12:
            nx, ny, nz = nx / nlen, ny / nlen, nz / nlen
        else:
            nx, ny, nz = 0.0, 0.0, 1.0
        buf.extend(
            struct.pack(
                "<12fH",
                nx, ny, nz,
                v0[0], v0[1], v0[2],
                v1[0], v1[1], v1[2],
                v2[0], v2[1], v2[2],
                0,
            )
        )
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_bytes(bytes(buf))


def format_drill_template_svg(spec: dict[str, Any]) -> str:
    """Emit true-scale 1:1 mm SVG drill template with exact 100.0 mm calibration check bar."""
    outer_pts: list[tuple[float, float]] = spec["outer_pts"]
    holes: list[dict[str, Any]] = spec["holes"]
    rep: dict[str, Any] = spec["fit_report"]
    w_mm = float(rep["deck"]["width_mm"])
    l_mm = float(rep["deck"]["length_mm"])
    pad = 22.0
    vb_x0 = -0.5 * l_mm - pad
    vb_y0 = -0.5 * w_mm - pad - 10.0
    vb_w = l_mm + 2.0 * pad
    vb_h = w_mm + 2.0 * pad + 26.0

    # Flip Y in SVG (+Y down) so arena/CAD +Y (left/north) points UP on paper
    poly_str = " ".join(f"{x:.3f},{-y:.3f}" for x, y in outer_pts)
    lines = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        (
            f'<svg xmlns="http://www.w3.org/2000/svg" '
            f'width="{vb_w:.2f}mm" height="{vb_h:.2f}mm" '
            f'viewBox="{vb_x0:.2f} {vb_y0:.2f} {vb_w:.2f} {vb_h:.2f}">'
        ),
        f"  <title>Arena Sim 1:1 Printable Deck Drill Template ({rep['chassis_id']}, track={rep['lateral']['track_mm']}mm)</title>",
        '  <rect x="{:.2f}" y="{:.2f}" width="{:.2f}" height="{:.2f}" fill="#ffffff"/>'.format(vb_x0, vb_y0, vb_w, vb_h),
        '  <g id="title_block" font-family="monospace" font-size="3.6" fill="#111827">',
        f'    <text x="{vb_x0 + 6.0:.2f}" y="{vb_y0 + 7.0:.2f}" font-weight="bold">1:1 PRINT DRILL TEMPLATE — {rep["chassis_id"]} ({w_mm:.1f}x{l_mm:.1f}x{rep["deck"]["thickness_mm"]:.1f} mm, track={rep["lateral"]["track_mm"]:.1f} mm)</text>',
        f'    <text x="{vb_x0 + 6.0:.2f}" y="{vb_y0 + 11.8:.2f}" font-size="2.9" fill="#991b1b">{UNMEASURED_DISCLAIMER}</text>',
        "  </g>",
        '  <g id="centerlines" stroke="#9ca3af" stroke-width="0.25" stroke-dasharray="3,2">',
        f'    <line x1="{-0.5 * l_mm - 8.0:.2f}" y1="0" x2="{0.5 * l_mm + 8.0:.2f}" y2="0"/>',
        f'    <line x1="0" y1="{-0.5 * w_mm - 8.0:.2f}" x2="0" y2="{0.5 * w_mm + 8.0:.2f}"/>',
        "  </g>",
        f'  <polygon id="deck_outline" points="{poly_str}" fill="#f8fafc" stroke="#0f172a" stroke-width="0.5"/>',
        '  <g id="drill_holes">',
    ]
    for h in holes:
        hx, hy, dia = float(h["x"]), -float(h["y"]), float(h["diameter_mm"])
        rad = 0.5 * dia
        ch = max(2.2, rad + 1.4)
        lines.append(f'    <circle cx="{hx:.3f}" cy="{hy:.3f}" r="{rad:.3f}" fill="#ffffff" stroke="#dc2626" stroke-width="0.35"/>')
        lines.append(f'    <line x1="{hx - ch:.3f}" y1="{hy:.3f}" x2="{hx + ch:.3f}" y2="{hy:.3f}" stroke="#2563eb" stroke-width="0.2"/>')
        lines.append(f'    <line x1="{hx:.3f}" y1="{hy - ch:.3f}" x2="{hx:.3f}" y2="{hy + ch:.3f}" stroke="#2563eb" stroke-width="0.2"/>')
    lines.append("  </g>")

    # Exact 100.0 mm scale verification bar at bottom
    bar_y = 0.5 * w_mm + 12.0
    lines.extend([
        '  <g id="calibration_bar_100mm" stroke="#0f172a" fill="#0f172a" font-family="monospace" font-size="3.4">',
        f'    <line x1="-50.000" y1="{bar_y:.3f}" x2="50.000" y2="{bar_y:.3f}" stroke-width="0.6"/>',
        f'    <line x1="-50.000" y1="{bar_y - 3.0:.3f}" x2="-50.000" y2="{bar_y + 3.0:.3f}" stroke-width="0.5"/>',
        f'    <line x1="50.000" y1="{bar_y - 3.0:.3f}" x2="50.000" y2="{bar_y + 3.0:.3f}" stroke-width="0.5"/>',
        f'    <text x="0" y="{bar_y + 5.5:.3f}" text-anchor="middle">100.0 mm SCALE CHECK BAR (print at 100% / Actual Size — measure before drilling)</text>',
        "  </g>",
        "</svg>\n",
    ])
    return "\n".join(lines)


def format_deck_dxf_r12(spec: dict[str, Any]) -> str:
    """Emit clean ASCII R12 DXF with OUTLINE (closed POLYLINE) and HOLES (CIRCLE) layers (mm)."""
    outer_pts: list[tuple[float, float]] = spec["outer_pts"]
    holes: list[dict[str, Any]] = spec["holes"]
    out: list[str] = [
        "0", "SECTION",
        "2", "HEADER",
        "9", "$INSUNITS", "70", "4",  # millimeters
        "0", "ENDSEC",
        "0", "SECTION",
        "2", "ENTITIES",
        "0", "POLYLINE",
        "8", "OUTLINE",
        "66", "1",
        "70", "1",  # closed polyline
    ]
    for x, y in outer_pts:
        out.extend(["0", "VERTEX", "8", "OUTLINE", "10", f"{x:.4f}", "20", f"{y:.4f}", "30", "0.0"])
    out.extend(["0", "SEQEND", "8", "OUTLINE"])
    for h in holes:
        out.extend([
            "0", "CIRCLE",
            "8", "HOLES",
            "10", f"{float(h['x']):.4f}",
            "20", f"{float(h['y']):.4f}",
            "30", "0.0",
            "40", f"{0.5 * float(h['diameter_mm']):.4f}",
        ])
    out.extend(["0", "ENDSEC", "0", "EOF"])
    return "\n".join(out) + "\n"


def _stadium_outline_ccw(half_x: float, half_y: float, corner_r: float) -> list[tuple[float, float]]:
    """Rounded rectangle CCW contour centered at origin with subdivided straight edges for clean Eberly bridging."""
    r = min(corner_r, half_x - 0.5, half_y - 0.5)
    ix = half_x - r
    iy = half_y - r
    raw: list[tuple[float, float]] = []
    for cx, cy, a0, a1 in (
        (ix, iy, 0.0, 0.5 * math.pi),
        (-ix, iy, 0.5 * math.pi, math.pi),
        (-ix, -iy, math.pi, 1.5 * math.pi),
        (ix, -iy, 1.5 * math.pi, 2.0 * math.pi),
    ):
        for px, py in _arc_points(r, a0, a1, step_rad=math.radians(15.0)):
            raw.append((cx + px, cy + py))
    ring = _dedup_ring(raw)
    # Subdivide any straight edge longer than 8.0 mm so multiple aligned holes bridge cleanly without crossings
    sub: list[tuple[float, float]] = []
    n = len(ring)
    for i in range(n):
        p0 = ring[i]
        p1 = ring[(i + 1) % n]
        seg_len = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
        steps = max(1, int(math.ceil(seg_len / 8.0)))
        for k in range(steps):
            t = k / steps
            sub.append((p0[0] + t * (p1[0] - p0[0]), p0[1] + t * (p1[1] - p0[1])))
    return _dedup_ring(sub)


def build_caster_riser_spec(deck_spec: dict[str, Any]) -> dict[str, Any]:
    """Parametric shaft-down Pololu 3/4 in ball-caster riser spacer (exact caster_riser_mm height)."""
    riser_h = max(1.5, float(deck_spec["fit_report"]["stack"]["caster_riser_mm"]))
    # 22 x 30 mm rounded spacer with 2 x M2.5 (2.5 mm) mounting holes at +/- 7.35 mm Y spacing
    outer_pts = _stadium_outline_ccw(half_x=11.0, half_y=15.0, corner_r=6.0)
    holes = [
        {"x": 0.0, "y": -0.5 * CASTER_HOLE_SPACING_MM, "diameter_mm": CASTER_HOLE_DIA_MM, "group": "caster_riser"},
        {"x": 0.0, "y": 0.5 * CASTER_HOLE_SPACING_MM, "diameter_mm": CASTER_HOLE_DIA_MM, "group": "caster_riser"},
    ]
    return {"outer_pts": outer_pts, "holes": holes, "thickness_mm": round(riser_h, 3)}


def build_scoop_bracket_spec(deck_spec: dict[str, Any]) -> dict[str, Any]:
    """Parametric front recessed-intake mounting saddle (5.0 mm thick, 4 x M3 holes)."""
    pocket_w = float(deck_spec["fit_report"]["deck"]["intake_pocket_width_mm"])
    half_y = max(46.0, 0.5 * pocket_w + 14.0)
    half_x = 12.0
    outer_pts = _stadium_outline_ccw(half_x=half_x, half_y=half_y, corner_r=4.0)
    hole_y_out = half_y - 7.0
    hole_y_in = 0.5 * pocket_w - 14.0
    holes = [
        {"x": 0.0, "y": -hole_y_out, "diameter_mm": 3.4, "group": "scoop_bracket"},
        {"x": 0.0, "y": hole_y_out, "diameter_mm": 3.4, "group": "scoop_bracket"},
        {"x": 0.0, "y": -hole_y_in, "diameter_mm": 3.4, "group": "scoop_bracket"},
        {"x": 0.0, "y": hole_y_in, "diameter_mm": 3.4, "group": "scoop_bracket"},
    ]
    return {"outer_pts": outer_pts, "holes": holes, "thickness_mm": DECK_THICKNESS_MM}


def format_pico2_wiring_svg(deck_spec: dict[str, Any]) -> str:
    """Emit clean open-source Raspberry Pi Pico 2 (RP2350) provisional wiring schematic SVG."""
    rep: dict[str, Any] = deck_spec["fit_report"]
    left_pins = [
        ("GP4", "I2C0 SDA — ToF bus / IMU (3.3V)", "#0ea5e9"),
        ("GP5", "I2C0 SCL — ToF bus / IMU (3.3V)", "#0ea5e9"),
        ("GP6", "Left Encoder A (5V -> 3.3V level-shift!)", "#f59e0b"),
        ("GP7", "Left Encoder B (5V -> 3.3V level-shift!)", "#f59e0b"),
        ("GP8", "Right Encoder A (5V -> 3.3V level-shift!)", "#f59e0b"),
        ("GP9", "Right Encoder B (5V -> 3.3V level-shift!)", "#f59e0b"),
        ("GP10", "Left Motor PWM (20 kHz)", "#10b981"),
        ("GP11", "Left Motor DIR (+1 fwd)", "#10b981"),
        ("GP12", "Right Motor PWM (20 kHz)", "#10b981"),
        ("GP13", "Right Motor DIR (-1 fwd)", "#10b981"),
    ]
    right_pins = [
        ("GP14", "Motor Driver ENABLE (active safety gate)", "#10b981"),
        ("GP15", "Motor Driver FAULT (input pull-up)", "#ef4444"),
        ("GP16", "E-STOP SENSE (hardware kill monitor)", "#ef4444"),
        ("GP17", "START SWITCH (5 s static arming)", "#8b5cf6"),
        ("GP26", "ADC0 — Left Motor Current Sense", "#a855f7"),
        ("GP27", "ADC1 — Right Motor Current Sense", "#a855f7"),
        ("GP28", "ADC2 — 12V Battery Divider (<= 3.3V max!)", "#a855f7"),
        ("VSYS", "5V Regulated Buck Input (from E-Stop bus)", "#dc2626"),
        ("3V3", "3.3V Sensor Rail (ToF / Level-Shifter LV)", "#0284c7"),
        ("GND", "Common Logic & Power Ground Star", "#475569"),
    ]
    lines = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        '<svg xmlns="http://www.w3.org/2000/svg" width="960" height="540" viewBox="0 0 960 540">',
        f'  <title>Provisional Pico 2 (RP2350) Wiring Schematic — {rep["chassis_id"]}</title>',
        '  <rect x="0" y="0" width="960" height="540" fill="#0b1120"/>',
        '  <rect x="16" y="14" width="928" height="62" rx="8" fill="#1e293b" stroke="#38bdf8" stroke-width="1.5"/>',
        f'  <text x="32" y="39" font-family="monospace" font-size="16" font-weight="bold" fill="#f8fafc">RASPBERRY PI PICO 2 (RP2350) — PROVISIONAL PIN MAP ({rep["chassis_id"]}, track={rep["lateral"]["track_mm"]} mm)</text>',
        '  <text x="32" y="61" font-family="monospace" font-size="12" fill="#fca5a5">PROVISIONAL / UNVALIDATED (matches firmware/pico2/config.py) — level-shift 5V -> 3.3V on 37D encoders &amp; verify driver datasheet before energizing.</text>',
        '  <rect x="380" y="96" width="200" height="390" rx="10" fill="#064e3b" stroke="#10b981" stroke-width="2.5"/>',
        '  <rect x="444" y="88" width="72" height="18" rx="3" fill="#94a3b8"/>',
        '  <text x="480" y="138" text-anchor="middle" font-family="monospace" font-size="15" font-weight="bold" fill="#ecfdf5">PICO 2</text>',
        '  <text x="480" y="158" text-anchor="middle" font-family="monospace" font-size="11" fill="#a7f3d0">RP2350 · 3.3V Logic</text>',
        '  <text x="480" y="176" text-anchor="middle" font-family="monospace" font-size="10" fill="#6ee7b7">200 Hz Ctrl / 20 kHz PWM</text>',
    ]
    for i, (pin, desc, col) in enumerate(left_pins):
        y = 118 + i * 36
        lines.append(f'  <line x1="340" y1="{y}" x2="380" y2="{y}" stroke="{col}" stroke-width="2.5"/>')
        lines.append(f'  <circle cx="380" cy="{y}" r="4.5" fill="{col}"/>')
        lines.append(f'  <rect x="24" y="{y - 13}" width="316" height="26" rx="4" fill="#111827" stroke="{col}" stroke-width="1.2"/>')
        lines.append(f'  <text x="34" y="{y + 4}" font-family="monospace" font-size="11" font-weight="bold" fill="{col}">{pin}</text>')
        lines.append(f'  <text x="74" y="{y + 4}" font-family="monospace" font-size="10.5" fill="#e2e8f0">{desc}</text>')
    for i, (pin, desc, col) in enumerate(right_pins):
        y = 118 + i * 36
        lines.append(f'  <line x1="580" y1="{y}" x2="620" y2="{y}" stroke="{col}" stroke-width="2.5"/>')
        lines.append(f'  <circle cx="580" cy="{y}" r="4.5" fill="{col}"/>')
        lines.append(f'  <rect x="620" y="{y - 13}" width="316" height="26" rx="4" fill="#111827" stroke="{col}" stroke-width="1.2"/>')
        lines.append(f'  <text x="630" y="{y + 4}" font-family="monospace" font-size="11" font-weight="bold" fill="{col}">{pin}</text>')
        lines.append(f'  <text x="674" y="{y + 4}" font-family="monospace" font-size="10.5" fill="#e2e8f0">{desc}</text>')
    lines.extend([
        '  <text x="480" y="518" text-anchor="middle" font-family="monospace" font-size="11" fill="#94a3b8">AI-assisted hobby/learning template — does not overwrite firmware/pico2/config.py; verify continuity &amp; polarity with wheels elevated (E02).</text>',
        "</svg>\n",
    ])
    return "\n".join(lines)


def format_bench_checklist_md(
    spec: dict[str, Any],
    mesh_stats: dict[str, Any],
    riser_stats: dict[str, Any] | None = None,
    bracket_stats: dict[str, Any] | None = None,
) -> str:
    """Emit concise, honest E02/E03 physical bring-up & calibration checklist."""
    rep: dict[str, Any] = spec["fit_report"]
    checks_md = "\n".join(
        f"- {'[PASS]' if c['pass'] else '[FAIL]'} `{c['id']}`: `{c.get('value_mm', c.get('value_in'))}` (limit `{c['limit']}`)"
        for c in rep["checks"]
    )
    extra_stl_lines = []
    if riser_stats is not None:
        extra_stl_lines.append(
            f"- **Rear Caster Riser (`rear_caster_riser.stl`):** `{riser_stats['triangle_count']}` tris, height `{riser_stats['bbox_mm']['z_max_mm']} mm`, watertight = `{riser_stats['watertight_manifold']}`"
        )
    if bracket_stats is not None:
        extra_stl_lines.append(
            f"- **Scoop Mount Bracket (`scoop_mount_bracket.stl`):** `{bracket_stats['triangle_count']}` tris, height `{bracket_stats['bbox_mm']['z_max_mm']} mm`, watertight = `{bracket_stats['watertight_manifold']}`"
        )
    return "\n".join([
        f"# Compact Printable Deck & Pico 2 Bench Checklist (`{rep['chassis_id']}`)",
        "",
        f"> **Provenance:** {UNMEASURED_DISCLAIMER}",
        "",
        "## 1. Dimensional Stack-Up & Manifold Verification",
        f"- **Deck:** `{rep['deck']['width_mm']} x {rep['deck']['length_mm']} x {rep['deck']['thickness_mm']} mm` (`{rep['chassis_shape']}`, top `{rep['deck']['top_above_floor_mm']} mm`, bottom `{rep['deck']['bottom_above_floor_mm']} mm` above floor)",
        f"- **Track / Overall Width:** `track = {rep['lateral']['track_mm']} mm`, `overall_width = {rep['lateral']['overall_width_mm']} mm` (`{rep['lateral']['overall_width_in']} in`), `motor_gap = {rep['lateral']['motor_gap_mm']} mm`",
        f"- **Caster Riser (shaft-down):** `{rep['stack']['caster_riser_mm']} mm` spacer beneath rear Pololu 3/4\" ball caster",
        f"- **Deck STL (`compact_deck_8_5in.stl`):** `{mesh_stats['triangle_count']}` triangles, watertight closed 2-manifold = `{mesh_stats['watertight_manifold']}`, volume = `{mesh_stats['volume_mm3']} mm^3`",
        *extra_stl_lines,
        "- **Provisional Wiring Schematic:** `pico2_wiring_pinout.svg` (matches `firmware/pico2/config.py`; 5V -> 3.3V encoder level-shifting required)",
        "",
        "### Automated Checks",
        checks_md,
        f"- **GM1 V3 R01 Start Cube (`<= 12.0 x 12.0 x 12.0 in`):** `{rep['r01']['start_cube_width_in']} x {rep['r01']['start_cube_length_in']} x {rep['r01']['start_cube_height_in']} in` (`pass={rep['r01']['max_start_cube_12in_pass']}`)",
        f"- **GM1 V3 R01 Minimum Base (`>= 10.0 x 10.0 x 3.0 in`):** `{rep['r01']['min_base_10x10x3_status']}`",
        f"- **Pololu #4754 D-Shaft Hub Check:** `{rep['d_shaft']['d_shaft_conflict_note']}`",
        "",
        "## 2. Print & Caliper Pre-Drill Checks (Before Cutting Hardware)",
        "- [ ] Print `compact_deck_drill_template.svg` at **100% / Actual Size** and confirm the `100.0 mm` check bar measures `99.5–100.5 mm` with calipers.",
        "- [ ] Verify actual Pololu 37D motor length, `#1995` bracket hole pitch (`14.8 mm` nominal), wheel OD (`80.0 mm` nominal), and rear ball caster height (`rear_caster_riser.stl`).",
        "- [ ] Measure physical Pololu #4754 D-shaft protrusion (`16.0 mm` published vs `22.0 mm` historical STEP) against actual wheel hub offset before locking `track_mm`.",
        f"- [ ] Test-fit motors, wheels, preloaded spare tire, stowed flag, scoop/mandrel saddle (`scoop_mount_bracket.stl`), and E-stop inside the GM1 V3 `R01` `12.0 x 12.0 x 12.0 in` Start Cube (and confirm `10.0 x 10.0 x 3.0 in` min-base status `{rep['r01']['min_base_10x10x3_status']}` against organizer `QA01`).",
        "",
        "## 3. E02 / E03 Pico 2 Bring-Up & Simulator Feedback Loop",
        "- [ ] Review `pico2_wiring_pinout.svg` against your motor driver datasheet and verify 5V -> 3.3V level shifting on encoder lines (`GP6–GP9`) before energizing.",
        "- [ ] Export simulation starting constants from Arena Sim (`Assembly & BOM -> Export Pico 2 (.py)`) as a non-destructive reference alongside `firmware/pico2/config.py`.",
        "- [ ] Run **E02 wheels-up bench motor ID** and fit actual motor gain/deadband via `tools/bench/fit_motor.py` (`motor-calibration/v1` JSON).",
        "- [ ] Run **E03 floor straight-line & turn trials** to measure actual `surface_mu`, bus voltage sag, and encoder scale.",
        "- [ ] Re-import your `caliper-bench/1` or `motor-calibration/v1` JSON into Arena Sim (`Swap Parts / Save & RL -> Import Bench JSON`) and re-run `arena_sim/tools/benchmark_suite.py --preset noise_audit`.",
        "",
    ])


def export_bundle(
    out_dir: pathlib.Path,
    config_path: pathlib.Path | None = None,
    emit_step: bool = False,
    preset: str | None = None,
) -> dict[str, Any]:
    """Generate the complete printable deck bundle and return verification metadata."""
    cfg = load_deck_config(config_path, preset=preset)
    spec = build_deck_spec(cfg)
    tris = build_deck_triangles(spec)
    mesh_stats = verify_manifold_stl_mesh(tris)
    if not mesh_stats["watertight_manifold"]:
        raise RuntimeError(f"Generated deck STL mesh failed manifold verification: {mesh_stats}")

    riser_spec = build_caster_riser_spec(spec)
    riser_tris = build_deck_triangles(riser_spec)
    riser_stats = verify_manifold_stl_mesh(riser_tris)
    if not riser_stats["watertight_manifold"]:
        raise RuntimeError(f"Generated caster riser STL failed manifold verification: {riser_stats}")

    bracket_spec = build_scoop_bracket_spec(spec)
    bracket_tris = build_deck_triangles(bracket_spec)
    bracket_stats = verify_manifold_stl_mesh(bracket_tris)
    if not bracket_stats["watertight_manifold"]:
        raise RuntimeError(f"Generated scoop bracket STL failed manifold verification: {bracket_stats}")

    out_dir.mkdir(parents=True, exist_ok=True)
    stl_path = out_dir / "compact_deck_8_5in.stl"
    riser_stl_path = out_dir / "rear_caster_riser.stl"
    bracket_stl_path = out_dir / "scoop_mount_bracket.stl"
    svg_path = out_dir / "compact_deck_drill_template.svg"
    wiring_svg_path = out_dir / "pico2_wiring_pinout.svg"
    dxf_path = out_dir / "compact_deck_2d.dxf"
    fit_path = out_dir / "compact_deck_fit_report.json"
    chk_path = out_dir / "pico2_bench_checklist.md"

    write_binary_stl(stl_path, tris)
    write_binary_stl(riser_stl_path, riser_tris, header_text="arena-sim shaft-down rear caster riser (synthetic/unmeasured, units: mm)")
    write_binary_stl(bracket_stl_path, bracket_tris, header_text="arena-sim recessed scoop mount bracket (synthetic/unmeasured, units: mm)")
    svg_path.write_text(format_drill_template_svg(spec), encoding="utf-8")
    wiring_svg_path.write_text(format_pico2_wiring_svg(spec), encoding="utf-8")
    dxf_path.write_text(format_deck_dxf_r12(spec), encoding="utf-8")

    fit_payload = dict(spec["fit_report"])
    fit_payload["mesh_verification"] = mesh_stats
    fit_payload["riser_mesh_verification"] = riser_stats
    fit_payload["bracket_mesh_verification"] = bracket_stats
    fit_path.write_text(json.dumps(fit_payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    chk_path.write_text(format_bench_checklist_md(spec, mesh_stats, riser_stats, bracket_stats), encoding="utf-8")

    result: dict[str, Any] = {
        "stl": str(stl_path),
        "riser_stl": str(riser_stl_path),
        "bracket_stl": str(bracket_stl_path),
        "svg": str(svg_path),
        "wiring_svg": str(wiring_svg_path),
        "dxf": str(dxf_path),
        "fit_report": str(fit_path),
        "checklist": str(chk_path),
        "mesh_verification": mesh_stats,
        "riser_mesh_verification": riser_stats,
        "bracket_mesh_verification": bracket_stats,
        "all_checks_pass": bool(spec["fit_report"]["all_checks_pass"]),
    }

    if emit_step:
        try:
            import cadquery as cq  # type: ignore[import-not-found]
        except ImportError as exc:
            raise RuntimeError(
                "Optional --step export requires 'cadquery' (not installed in stdlib-only environment); "
                "omit --step to emit pure-Python STL/SVG/DXF."
            ) from exc
        outer = spec["outer_pts"]
        wp = cq.Workplane("XY").polyline(outer).close().extrude(float(spec["thickness_mm"]))
        for h in spec["holes"]:
            wp = wp.faces(">Z").workplane().pushPoints([(float(h["x"]), float(h["y"]))]).hole(float(h["diameter_mm"]))
        step_path = out_dir / "compact_deck_8_5in.step"
        cq.exporters.export(wp, str(step_path))
        result["step"] = str(step_path)

    return result


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Export watertight STL, 1:1 SVG drill template, R12 DXF, fit report, and Pico 2 bench checklist for the compact 8.5 in deck."
    )
    parser.add_argument("--config", type=pathlib.Path, default=None, help="Optional robot-config/1 JSON path (overlays selected --preset).")
    parser.add_argument(
        "--preset",
        choices=tuple(sorted(PRESET_CONFIGS.keys())),
        default="compact_round_8_5in",
        help="Built-in starting preset ('compact_round_8_5in' [default] or 'square_10in_bare_floor').",
    )
    parser.add_argument("--out-dir", type=pathlib.Path, required=True, help="Output directory for generated fabrication files.")
    parser.add_argument("--step", action="store_true", help="Optionally also emit compact_deck_8_5in.step via CadQuery (if installed).")
    args = parser.parse_args(argv)

    res = export_bundle(args.out_dir, config_path=args.config, emit_step=args.step, preset=args.preset)
    mv = res["mesh_verification"]
    print(
        f"EXPORTED: dir={args.out_dir} tris={mv['triangle_count']} watertight={mv['watertight_manifold']} "
        f"vol_mm3={mv['volume_mm3']} all_checks_pass={res['all_checks_pass']}",
        flush=True,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
