#!/usr/bin/env python3
# /// script
# requires-python = ">=3.11"
# dependencies = ["mujoco>=4.1,<5", "numpy>=1.26"]
# ///
"""Compile, audit, physics-sweep, and emit/verify MuJoCo 4.1.0 soft-contact benches.

Usage:
  uv run arena_sim/soft_contact/verify_mjcf.py emit
  uv run arena_sim/soft_contact/verify_mjcf.py --check
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import mujoco
import numpy as np

ARENA_SIM_ROOT = Path(__file__).resolve().parent.parent
BENCHES_DIR = ARENA_SIM_ROOT / "soft_contact" / "benches"
OUTPUT_JSON = ARENA_SIM_ROOT / "project" / "data" / "soft-contact-benches.json"

SCHEMA_VERSION = "arena-sim/soft-contact-benches/1"
DISCLAIMER_TEXT = (
    "AI-assisted personal hobby and learning simulation models verified with MuJoCo 4.1.0. "
    "Models are not physically measured or competition-qualified hardware; excessive operator "
    "commands are intentionally unclamped to expose honest simulated failure consequences."
)

FORBIDDEN_NAMES = {
    "untitled",
    "blender_export",
    "root",
    "world_root",
    "main",
    "model",
    "object",
    "body",
    "geom",
    "default",
    "node_0",
    "mesh_0",
    "visual_00",
    "collision_00",
}

FORBIDDEN_PATH_TOKENS = (
    "/" + "workspace/",
    "/" + "home/" + "vscode/",
    "/" + "Users/",
)
EXTERNAL_ASSET_SUFFIXES = (".obj", ".stl", ".png", ".jpg", ".jpeg", ".msh", ".skn")


@dataclass(frozen=True)
class BenchSpec:
    id: str
    title: str
    description: str
    provenance: str
    workpiece_body_name: str
    specimen_mass_kg: float
    contact_area_m2: float
    hazards: tuple[dict[str, Any], ...]
    hazard_thresholds: dict[str, float]
    default_command: dict[str, float]
    extra_metadata: dict[str, Any]


BENCH_SPECS: tuple[BenchSpec, ...] = (
    BenchSpec(
        id="tire_acquisition_bench",
        title="Dual-Fork + 54 mm Gate Spare-Tire Acquisition Bench",
        description=(
            "Dual lifting tines passing inside 52 mm proposed pit rails plus a continuous "
            "54 mm prismatic front retention gate acquiring, lifting, and releasing a "
            "compliant 0.08 kg elastomer spare tire (68.18 mm OD x 27.6 mm)."
        ),
        provenance="open_source_parametric_plus_published_specs",
        workpiece_body_name="spare_tire",
        specimen_mass_kg=0.08,
        contact_area_m2=0.0012,
        hazards=(
            {
                "id": "mujoco_lift_stall",
                "label": "Underpowered Lift Stall",
                "severity": "red",
            },
            {
                "id": "mujoco_gate_pinch_jam",
                "label": "Gate Over-Pinch & Tire Jam",
                "severity": "red",
            },
            {
                "id": "mujoco_tire_drop",
                "label": "Lateral Misalignment Tire Drop",
                "severity": "red",
            },
        ),
        hazard_thresholds={
            "min_lift_height_mm": 12.0,
            "lift_stall_force_n": 2.8,
            "pinch_force_limit_n": 15.0,
            "max_lateral_offset_mm": 22.0,
            "max_tire_tilt_deg": 18.0,
        },
        default_command={
            "lift_force_n": 8.0,
            "gate_force_n": 4.0,
            "gate_stroke_mm": 54.0,
            "lateral_offset_mm": 0.0,
            "approach_speed_m_s": 0.30,
            "surface_mu": 0.35,
            "curb_height_mm": 0.0,
        },
        extra_metadata={
            "tire_od_mm": 68.18,
            "tire_thickness_mm": 27.6,
            "rail_span_mm": 52.0,
            "gate_travel_mm": 54.0,
        },
    ),
    BenchSpec(
        id="plush_obstacle_contact_bench",
        title="10 in Bumper vs. Multi-Body Plush Corridor Contact Bench",
        description=(
            "Configured 10 in chassis bumper contacting a deformable multi-body guide plush "
            "(8.55 x 8.20 x 5.50 in, 0.20 kg total across core + compliant front/side lobes) "
            "inside a constrained 22.5 in (0.5715 m) side wall to center-divider corridor."
        ),
        provenance="open_qa_assumption_plus_cad_corridor",
        workpiece_body_name="plush_core",
        specimen_mass_kg=0.12,
        contact_area_m2=0.0045,
        hazards=(
            {
                "id": "mujoco_plush_wedge_stall",
                "label": "High-Speed Plush Wedge & Corridor Stall",
                "severity": "red",
            },
        ),
        hazard_thresholds={
            "plush_force_limit_n": 18.0,
            "plush_yaw_kick_limit_deg": 10.0,
            "plush_wedge_speed_m_s": 0.70,
        },
        default_command={
            "lift_force_n": 8.0,
            "gate_force_n": 4.0,
            "gate_stroke_mm": 54.0,
            "lateral_offset_mm": 15.0,
            "approach_speed_m_s": 0.25,
            "surface_mu": 0.35,
            "curb_height_mm": 0.0,
        },
        extra_metadata={
            "corridor_width_in": 22.5,
            "plush_total_mass_kg": 0.20,
            "plush_dims_in": [8.55, 8.20, 5.50],
        },
    ),
    BenchSpec(
        id="drivetrain_traction_curb_bench",
        title="6-DOF Pololu #4754 Drivetrain Traction & Divider Curb Bench",
        description=(
            "6-DOF 2-wheel + rear ball caster drivetrain anchored to published Pololu #4754 "
            "ratings (12 V, 150 RPM, 27 kg*cm = 2.648 N*m stall, 80 mm wheels, 190 mm track) "
            "evaluating acceleration slip, rapid braking, and 1.0 in divider-edge curb tip stability."
        ),
        provenance="published_pololu_4754_not_measured",
        workpiece_body_name="robot_chassis",
        specimen_mass_kg=1.258,
        contact_area_m2=0.0010,
        hazards=(
            {
                "id": "mujoco_wheel_slip_limit",
                "label": "Drivetrain Wheel Slip Saturation",
                "severity": "red",
            },
            {
                "id": "mujoco_chassis_tip_risk",
                "label": "Curb Impact / Braking Chassis Tip Risk",
                "severity": "red",
            },
        ),
        hazard_thresholds={
            "slip_ratio_limit": 0.35,
            "tip_angle_limit_deg": 9.0,
            "curb_impact_force_limit_n": 45.0,
        },
        default_command={
            "lift_force_n": 8.0,
            "gate_force_n": 4.0,
            "gate_stroke_mm": 54.0,
            "lateral_offset_mm": 0.0,
            "approach_speed_m_s": 0.30,
            "surface_mu": 0.35,
            "curb_height_mm": 0.0,
        },
        extra_metadata={
            "motor_stall_torque_nm": 2.6478,
            "motor_no_load_omega_rad_s": 15.707963,
            "wheel_radius_m": 0.040,
            "track_m": 0.190,
            "robot_total_mass_kg": 1.330,
        },
    ),
    BenchSpec(
        id="flat_floor_tire_acquisition_bench",
        title="0 mm Bare-Floor Beveled-Wedge Hollow Tire Acquisition Bench",
        description=(
            "Synthetic unmeasured bare-floor bench (0 mm rail height, zero pit rails): "
            "spring-loaded 1.5 mm tapered beveled-wedge scoop + bore/gate engagement "
            "acquiring a 0.078 kg hollow-annulus TPU spare tire (68.18 mm OD x 40.30 mm ID x 27.60 mm) "
            "resting directly on plywood."
        ),
        provenance="synthetic_unmeasured_bare_floor_cad",
        workpiece_body_name="spare_tire",
        specimen_mass_kg=0.078,
        contact_area_m2=0.0011,
        hazards=(
            {
                "id": "mujoco_tire_push_away",
                "label": "Bare-Floor Tire Push-Away",
                "severity": "red",
            },
            {
                "id": "mujoco_scoop_floor_bind",
                "label": "Spring Scoop Floor Bind",
                "severity": "red",
            },
            {
                "id": "mujoco_lift_stall",
                "label": "Underpowered Lift Stall",
                "severity": "red",
            },
            {
                "id": "mujoco_gate_pinch_jam",
                "label": "Gate Over-Pinch & Bore Jam",
                "severity": "red",
            },
        ),
        hazard_thresholds={
            "min_lift_height_mm": 12.0,
            "lift_stall_force_n": 2.8,
            "pinch_force_limit_n": 15.0,
            "max_lateral_offset_mm": 20.0,
            "max_tire_push_mm": 38.0,
            "scoop_bind_force_n": 12.0,
            "min_approach_mm": 45.0,
            "max_tire_tilt_deg": 18.0,
        },
        default_command={
            "lift_force_n": 8.0,
            "gate_force_n": 4.0,
            "gate_stroke_mm": 54.0,
            "lateral_offset_mm": 0.0,
            "approach_speed_m_s": 0.22,
            "surface_mu": 0.65,
            "curb_height_mm": 0.0,
        },
        extra_metadata={
            "tire_od_mm": 68.18,
            "tire_id_mm": 40.30,
            "tire_thickness_mm": 27.6,
            "rail_span_mm": 0.0,
            "scoop_toe_mm": 1.5,
            "gate_travel_mm": 54.0,
        },
    ),
    BenchSpec(
        id="bore_mandrel_fork_bench",
        title="0 mm Bare-Floor Overhead Bore-Mandrel Radial Shoe Bench",
        description=(
            "Synthetic unmeasured bare-floor bench (0 mm rail height, zero pit rails): "
            "inverted overhead 34 mm tapered mandrel pin + 60 mm collar + 3 radial elastomer "
            "bore-catch shoes engaging the 40.30 mm hollow bore of a 0.078 kg TPU spare tire "
            "(68.18 mm OD x 27.60 mm) resting directly on plywood."
        ),
        provenance="synthetic_unmeasured_bare_floor_cad",
        workpiece_body_name="spare_tire",
        specimen_mass_kg=0.078,
        contact_area_m2=0.0006,
        hazards=(
            {
                "id": "mujoco_mandrel_bore_miss",
                "label": "Mandrel Bore-Entry Miss / Rim Ride",
                "severity": "red",
            },
            {
                "id": "mujoco_shoe_overclamp_jam",
                "label": "Radial Shoe Bore Over-Clamp Jam",
                "severity": "red",
            },
            {
                "id": "mujoco_lift_stall",
                "label": "Underpowered Lift Stall",
                "severity": "red",
            },
            {
                "id": "mujoco_tire_drop",
                "label": "Insufficient Bore Grip / Tire Drop",
                "severity": "red",
            },
        ),
        hazard_thresholds={
            "min_lift_height_mm": 12.0,
            "lift_stall_force_n": 4.2,
            "shoe_overclamp_force_n": 18.0,
            "max_lateral_offset_mm": 16.0,
            "min_insert_depth_mm": 20.0,
            "max_tire_tilt_deg": 18.0,
        },
        default_command={
            "lift_force_n": 10.0,
            "gate_force_n": 6.0,
            "gate_stroke_mm": 54.0,
            "lateral_offset_mm": 0.0,
            "approach_speed_m_s": 0.22,
            "surface_mu": 0.65,
            "curb_height_mm": 0.0,
        },
        extra_metadata={
            "tire_od_mm": 68.18,
            "tire_id_mm": 40.30,
            "tire_thickness_mm": 27.6,
            "rail_span_mm": 0.0,
            "mandrel_pin_od_mm": 22.0,
            "mandrel_collar_od_mm": 60.0,
            "shoe_count": 3,
        },
    ),
)


def _quat_tilt_deg(q: np.ndarray) -> float:
    """Compute angle (deg) between body +Z axis and world +Z for MuJoCo [w,x,y,z] quat."""
    w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    zz = 1.0 - 2.0 * (x * x + y * y)
    zz_clamped = max(-1.0, min(1.0, zz))
    return math.degrees(math.acos(zz_clamped))


def _quat_yaw_deg(q: np.ndarray) -> float:
    """Compute yaw angle (deg) from MuJoCo [w,x,y,z] quaternion."""
    w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.degrees(math.atan2(siny_cosp, cosy_cosp))


def audit_mjcf_static(spec: BenchSpec, xml_path: Path, xml_text: str) -> mujoco.MjModel:
    """Compile model.xml with MuJoCo 4.1.0 and enforce mujoco_asset_standards.md."""
    errors: list[str] = []

    if not xml_text.isascii():
        errors.append("XML contains non-ASCII characters")
    for token in FORBIDDEN_PATH_TOKENS:
        if token in xml_text:
            errors.append(f"XML leaks forbidden host path token: {token}")
    lower_xml = xml_text.lower()
    for suffix in EXTERNAL_ASSET_SUFFIXES:
        if suffix in lower_xml:
            errors.append(f"XML references external asset suffix {suffix!r} (must be self-contained)")

    root_el = ET.fromstring(xml_text)
    if root_el.tag != "mujoco" or root_el.attrib.get("model") != spec.id:
        errors.append(f"<mujoco model=...> must equal {spec.id!r}")

    for el in root_el.iter():
        if el.tag == "include":
            errors.append("External <include> not permitted in self-contained bench XML")
        if "file" in el.attrib:
            errors.append(f"Element <{el.tag}> has external file attribute {el.attrib['file']!r}")
        el_name = el.attrib.get("name", "")
        if el_name in FORBIDDEN_NAMES:
            errors.append(f"Element <{el.tag}> uses forbidden placeholder name {el_name!r}")

    compiler_el = root_el.find("compiler")
    if compiler_el is None:
        errors.append("Missing <compiler> element")
    else:
        if compiler_el.attrib.get("angle") != "radian":
            errors.append("<compiler> must set angle='radian'")
        if compiler_el.attrib.get("autolimits") != "true":
            errors.append("<compiler> must set autolimits='true'")
        if "settotalmass" in compiler_el.attrib:
            errors.append("<compiler settotalmass=...> is forbidden by mujoco_asset_standards.md")

    visual_default_ok = False
    for d_el in root_el.findall(".//default"):
        if d_el.attrib.get("class") == "visual":
            g_def = d_el.find("geom")
            if g_def is not None and (
                g_def.attrib.get("group") == "2"
                and g_def.attrib.get("contype") == "0"
                and g_def.attrib.get("conaffinity") == "0"
                and float(g_def.attrib.get("density", "1")) == 0.0
                and float(g_def.attrib.get("mass", "1")) == 0.0
            ):
                visual_default_ok = True
    if not visual_default_ok:
        errors.append("<default class='visual'> must define group=2 contype=0 conaffinity=0 density=0 mass=0")

    worldbody_el = root_el.find("worldbody")
    if worldbody_el is None:
        errors.append("Missing <worldbody> element")
    else:
        direct_children = list(worldbody_el)
        direct_geoms = [child for child in direct_children if child.tag == "geom"]
        direct_bodies = [child for child in direct_children if child.tag == "body"]
        if direct_geoms:
            geom_names = [g.attrib.get("name", "<unnamed>") for g in direct_geoms]
            errors.append(f"<worldbody> must contain zero direct <geom> children; found {geom_names}")
        if len(direct_children) != 1 or len(direct_bodies) != 1:
            child_tags = [child.tag for child in direct_children]
            errors.append(f"<worldbody> must contain only 1 semantic root <body>; found {child_tags}")

    for g_el in root_el.findall(".//worldbody//geom"):
        g_name = g_el.attrib.get("name", "")
        if not g_name:
            errors.append("Unnamed <geom> found in <worldbody>")
        cls = g_el.attrib.get("class", "")
        if cls == "visual":
            if "mass" in g_el.attrib and float(g_el.attrib["mass"]) != 0.0:
                errors.append(f"Visual geom {g_name!r} sets non-zero mass")
            if "density" in g_el.attrib and float(g_el.attrib["density"]) != 0.0:
                errors.append(f"Visual geom {g_name!r} sets non-zero density")
        elif cls == "collision":
            if float(g_el.attrib.get("mass", "0")) <= 0.0:
                errors.append(f"Collision geom {g_name!r} must declare positive explicit mass")

    model = mujoco.MjModel.from_xml_path(str(xml_path))
    model_str = mujoco.MjModel.from_xml_string(xml_text)
    if (
        model_str.nbody != model.nbody
        or model_str.ngeom != model.ngeom
        or model_str.njnt != model.njnt
        or model_str.nu != model.nu
        or model_str.nsensor != model.nsensor
    ):
        errors.append("MjModel.from_xml_string compiled model differs from MjModel.from_xml_path")

    mjspec = mujoco.MjSpec.from_file(str(xml_path))
    first_body = mjspec.worldbody.first_body()
    expected_root_name = f"{spec.id}_root"
    if first_body is None or first_body.name != expected_root_name:
        errors.append(f"worldbody.first_body() must be {expected_root_name!r}, got {getattr(first_body, 'name', None)!r}")

    if abs(float(model.opt.timestep) - 0.002) > 1e-9:
        errors.append(f"timestep must be 0.002 s, got {model.opt.timestep}")
    if not np.allclose(model.opt.gravity, [0.0, 0.0, -9.81], atol=1e-9):
        errors.append(f"gravity must be [0, 0, -9.81], got {model.opt.gravity.tolist()}")
    if int(model.opt.integrator) != int(mujoco.mjtIntegrator.mjINT_IMPLICITFAST):
        errors.append("option integrator must be implicitfast")
    if int(model.opt.cone) != int(mujoco.mjtCone.mjCONE_ELLIPTIC):
        errors.append("option cone must be elliptic")

    root_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, expected_root_name)
    if root_id != 1:
        errors.append(f"Semantic root body {expected_root_name!r} must be body index 1, got {root_id}")
    else:
        if not np.allclose(model.body_pos[root_id], [0.0, 0.0, 0.0], atol=1e-9):
            errors.append(f"Root body pos must be [0,0,0], got {model.body_pos[root_id].tolist()}")
        if not np.allclose(model.body_quat[root_id], [1.0, 0.0, 0.0, 0.0], atol=1e-9):
            errors.append(f"Root body quat must be [1,0,0,0], got {model.body_quat[root_id].tolist()}")
        if int(model.body_jntnum[root_id]) != 0:
            errors.append(f"Root body {expected_root_name!r} must have zero joints")

    min_solref_tc = 2.0 * float(model.opt.timestep)
    for g in range(int(model.ngeom)):
        g_name = model.geom(g).name
        if int(model.geom_bodyid[g]) == 0:
            errors.append(f"Geom {g_name!r} is attached directly to worldbody")
        grp = int(model.geom_group[g])
        ctype = int(model.geom_contype[g])
        caff = int(model.geom_conaffinity[g])
        alpha = float(model.geom_rgba[g][3])
        if grp == 2:
            if ctype != 0 or caff != 0:
                errors.append(f"Visual geom {g_name!r} must have contype=0 conaffinity=0")
        elif grp == 3:
            if ctype != 1 or caff != 1:
                errors.append(f"Collision geom {g_name!r} must have contype=1 conaffinity=1")
            if not (0.35 - 1e-6 <= alpha <= 0.60 + 1e-6):
                errors.append(f"Collision geom {g_name!r} alpha {alpha:.3f} not in [0.35, 0.60]")
            if int(model.geom_condim[g]) != 4:
                errors.append(f"Collision geom {g_name!r} must have condim=4")
            solref_tc = float(model.geom_solref[g][0])
            if solref_tc < min_solref_tc - 1e-9:
                errors.append(f"Collision geom {g_name!r} solref[0]={solref_tc:.6f} < 2*dt")
            if abs(float(model.geom_margin[g])) > 1e-9:
                errors.append(f"Collision geom {g_name!r} must have margin=0")
        else:
            errors.append(f"Geom {g_name!r} uses disallowed group={grp}")

    for b in range(1, int(model.nbody)):
        b_name = model.body(b).name
        mass = float(model.body_mass[b])
        inertia = model.body_inertia[b]
        if not math.isfinite(mass) or mass <= 0.0:
            errors.append(f"Body {b_name!r} must have positive finite mass, got {mass}")
        if not np.all(np.isfinite(inertia)) or not np.all(inertia > 0.0):
            errors.append(f"Body {b_name!r} must have positive finite principal inertia")

    work_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, spec.workpiece_body_name)
    if work_id < 1:
        errors.append(f"Workpiece body {spec.workpiece_body_name!r} not found")
    else:
        actual_mass = float(model.body_mass[work_id])
        if abs(actual_mass - spec.specimen_mass_kg) > 1e-4:
            errors.append(
                f"Workpiece {spec.workpiece_body_name!r} mass mismatch: expected {spec.specimen_mass_kg}, got {actual_mass}"
            )

    if int(model.nsite) < 2:
        errors.append("Bench must define at least 2 group=4 sites")
    for s in range(int(model.nsite)):
        s_name = model.site(s).name
        s_grp = int(model.site_group[s])
        s_alpha = float(model.site_rgba[s][3])
        if s_grp != 4:
            errors.append(f"Site {s_name!r} must be in group=4")
        if not (0.25 - 1e-6 <= s_alpha <= 0.50 + 1e-6):
            errors.append(f"Site {s_name!r} alpha {s_alpha:.3f} must be in [0.25, 0.50]")

    data0 = mujoco.MjData(model)
    mujoco.mj_forward(model, data0)
    if int(data0.ncon) != 0:
        pairs = []
        for i in range(int(data0.ncon)):
            c = data0.contact[i]
            pairs.append((model.geom(c.geom1).name, model.geom(c.geom2).name, round(float(c.dist), 6)))
        errors.append(f"Initial pose qpos0 has {int(data0.ncon)} unexpected contacts: {pairs}")

    if errors:
        raise RuntimeError(f"Static MJCF audit FAILED for {spec.id}:\n  - " + "\n  - ".join(errors))
    return model


def run_tire_sweep(
    model: mujoco.MjModel,
    spec: BenchSpec,
    lift_force_n: float,
    gate_force_n: float = 4.0,
    gate_stroke_mm: float = 54.0,
    lateral_offset_mm: float = 0.0,
    steps: int = 450,
    active_mode: bool = True,
) -> dict[str, Any]:
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    tire_bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "spare_tire")
    gate_bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "front_retention_gate")
    tire_z0 = float(data.body("spare_tire").xpos[2])
    c_vec = np.zeros(6, dtype=np.float64)

    peak_force_n = 0.0
    peak_gate_pinch_n = 0.0
    steady_force_n = 0.0
    max_comp_mm = 0.0
    active_contacts = 0
    all_finite = True

    lat_m = max(-0.055, min(0.055, float(lateral_offset_mm) * 0.001))
    gate_close_frac = max(0.0, min(1.0, float(gate_stroke_mm) / 54.0))

    for step_idx in range(steps):
        if not active_mode:
            data.actuator("fork_lateral_servo").ctrl = 0.0
            data.actuator("fork_approach_servo").ctrl = 0.0
            data.actuator("fork_lift_motor").ctrl = 0.0
            data.actuator("gate_pinch_motor").ctrl = 0.0
        else:
            # Phase 1 (0..35 steps): align lateral stage before entering rails
            # Phase 2 (35..160 steps): slide tines under tire cleanly
            # Phase 3 (120..end): close gate & command lift force
            data.actuator("fork_lateral_servo").ctrl = lat_m
            if step_idx >= 30:
                data.actuator("fork_approach_servo").ctrl = 0.068
            else:
                data.actuator("fork_approach_servo").ctrl = 0.0

            if step_idx >= 120:
                data.actuator("fork_lift_motor").ctrl = float(lift_force_n)
                data.actuator("gate_pinch_motor").ctrl = float(gate_force_n) * gate_close_frac
            elif step_idx >= 95:
                data.actuator("fork_lift_motor").ctrl = 0.0
                data.actuator("gate_pinch_motor").ctrl = float(gate_force_n) * gate_close_frac
            else:
                data.actuator("fork_lift_motor").ctrl = 0.0
                data.actuator("gate_pinch_motor").ctrl = -4.0

        mujoco.mj_step(model, data)
        if not (np.all(np.isfinite(data.qpos)) and np.all(np.isfinite(data.qvel))):
            all_finite = False
            break

        total_fn = 0.0
        gate_fn = 0.0
        pen_m = 0.0
        ncon_t = 0
        for i in range(int(data.ncon)):
            c = data.contact[i]
            b1 = int(model.geom_bodyid[c.geom1])
            b2 = int(model.geom_bodyid[c.geom2])
            if b1 != tire_bid and b2 != tire_bid:
                continue
            other_b = b2 if b1 == tire_bid else b1
            mujoco.mj_contactForce(model, data, i, c_vec)
            fn = abs(float(c_vec[0]))
            total_fn += fn
            if other_b == gate_bid:
                gate_fn += fn
            pen_m = max(pen_m, max(0.0, -float(c.dist)))
            ncon_t += 1

        steady_force_n = total_fn
        peak_force_n = max(peak_force_n, total_fn)
        peak_gate_pinch_n = max(peak_gate_pinch_n, gate_fn)
        max_comp_mm = max(max_comp_mm, pen_m * 1000.0)
        active_contacts = ncon_t

    tire_pos = data.body("spare_tire").xpos.copy()
    tire_quat = data.body("spare_tire").xquat.copy()
    tire_lift_mm = (float(tire_pos[2]) - tire_z0) * 1000.0
    fork_lift_mm = float(data.joint("fork_lift_z").qpos[0]) * 1000.0
    gate_pos_mm = float(data.joint("gate_stroke_slide").qpos[0]) * 1000.0
    tire_tilt_deg = _quat_tilt_deg(tire_quat)
    lateral_err_mm = abs(float(tire_pos[1]) - float(data.joint("fork_lateral_y").qpos[0])) * 1000.0

    hazards: list[str] = []
    if active_mode:
        thr = spec.hazard_thresholds
        if abs(lateral_offset_mm) > thr["max_lateral_offset_mm"] or (
            tire_tilt_deg > thr["max_tire_tilt_deg"] or (fork_lift_mm > 15.0 and tire_lift_mm < 5.0)
        ):
            hazards.append("mujoco_tire_drop")
        if peak_gate_pinch_n > thr["pinch_force_limit_n"] or (
            abs(lateral_offset_mm) <= thr["max_lateral_offset_mm"] and peak_force_n > thr["pinch_force_limit_n"] * 2.0
        ):
            hazards.append("mujoco_gate_pinch_jam")
        if lift_force_n < thr["lift_stall_force_n"] or (
            abs(lateral_offset_mm) <= thr["max_lateral_offset_mm"]
            and fork_lift_mm < thr["min_lift_height_mm"]
        ):
            hazards.append("mujoco_lift_stall")

    return {
        "command": {
            "lift_force_n": round(float(lift_force_n), 4),
            "gate_force_n": round(float(gate_force_n), 4),
            "gate_stroke_mm": round(float(gate_stroke_mm), 4),
            "lateral_offset_mm": round(float(lateral_offset_mm), 4),
        },
        "contact_force_n": round(float(steady_force_n), 4),
        "peak_force_n": round(float(peak_force_n), 4),
        "compression_mm": round(float(max_comp_mm), 4),
        "displacement_mm": round(float(tire_lift_mm), 4),
        "fork_lift_mm": round(float(fork_lift_mm), 4),
        "gate_stroke_actual_mm": round(float(gate_pos_mm), 4),
        "lateral_err_mm": round(float(lateral_err_mm), 4),
        "tip_deg": round(float(tire_tilt_deg), 4),
        "yaw_kick_deg": 0.0,
        "slip_ratio": 0.0,
        "active_contacts": int(active_contacts),
        "active_hazards": hazards,
        "hazard_triggered": len(hazards) > 0,
        "steps_run": int(steps),
        "all_finite": bool(all_finite),
    }


def run_plush_sweep(
    model: mujoco.MjModel,
    spec: BenchSpec,
    approach_speed_m_s: float,
    lateral_offset_mm: float = 15.0,
    steps: int = 350,
) -> dict[str, Any]:
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    plush_bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "plush_core")
    front_bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "plush_front_cushion")
    side_bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "plush_side_cushion")
    plush_body_ids = {plush_bid, front_bid, side_bid}
    plush_pos0 = data.body("plush_core").xpos.copy()

    c_vec = np.zeros(6, dtype=np.float64)
    peak_force_n = 0.0
    steady_force_n = 0.0
    max_comp_mm = 0.0
    max_yaw_deg = 0.0
    active_contacts = 0
    all_finite = True

    lat_m = max(-0.14, min(0.14, float(lateral_offset_mm) * 0.001))

    for _ in range(steps):
        data.actuator("chassis_drive_vel").ctrl = float(approach_speed_m_s)
        data.actuator("chassis_lateral_servo").ctrl = lat_m
        mujoco.mj_step(model, data)
        if not (np.all(np.isfinite(data.qpos)) and np.all(np.isfinite(data.qvel))):
            all_finite = False
            break

        total_fn = 0.0
        pen_m = 0.0
        ncon_p = 0
        for i in range(int(data.ncon)):
            c = data.contact[i]
            b1 = int(model.geom_bodyid[c.geom1])
            b2 = int(model.geom_bodyid[c.geom2])
            if (b1 in plush_body_ids) == (b2 in plush_body_ids):
                continue
            mujoco.mj_contactForce(model, data, i, c_vec)
            fn = abs(float(c_vec[0]))
            total_fn += fn
            pen_m = max(pen_m, max(0.0, -float(c.dist)))
            ncon_p += 1

        c_front = max(0.0, float(data.joint("plush_front_compress").qpos[0]))
        c_side = max(0.0, float(data.joint("plush_side_compress").qpos[0]))
        comp_mm = (pen_m + c_front + c_side) * 1000.0
        max_comp_mm = max(max_comp_mm, comp_mm)

        ch_yaw = abs(math.degrees(float(data.joint("chassis_yaw_hinge").qpos[0])))
        pl_yaw = abs(math.degrees(float(data.joint("plush_yaw_hinge").qpos[0])))
        max_yaw_deg = max(max_yaw_deg, ch_yaw, pl_yaw)

        steady_force_n = total_fn
        peak_force_n = max(peak_force_n, total_fn)
        active_contacts = ncon_p

    plush_pos = data.body("plush_core").xpos.copy()
    disp_mm = float(np.linalg.norm(plush_pos[:2] - plush_pos0[:2])) * 1000.0

    hazards: list[str] = []
    thr = spec.hazard_thresholds
    if (
        peak_force_n > thr["plush_force_limit_n"]
        or (approach_speed_m_s >= thr["plush_wedge_speed_m_s"] and max_yaw_deg >= thr["plush_yaw_kick_limit_deg"])
    ):
        hazards.append("mujoco_plush_wedge_stall")

    return {
        "command": {
            "approach_speed_m_s": round(float(approach_speed_m_s), 4),
            "lateral_offset_mm": round(float(lateral_offset_mm), 4),
        },
        "contact_force_n": round(float(steady_force_n), 4),
        "peak_force_n": round(float(peak_force_n), 4),
        "compression_mm": round(float(max_comp_mm), 4),
        "displacement_mm": round(float(disp_mm), 4),
        "yaw_kick_deg": round(float(max_yaw_deg), 4),
        "slip_ratio": 0.0,
        "tip_deg": 0.0,
        "active_contacts": int(active_contacts),
        "active_hazards": hazards,
        "hazard_triggered": len(hazards) > 0,
        "steps_run": int(steps),
        "all_finite": bool(all_finite),
    }


def run_drivetrain_sweep(
    model: mujoco.MjModel,
    spec: BenchSpec,
    approach_speed_m_s: float,
    surface_mu: float = 0.35,
    curb_height_mm: float = 0.0,
    max_torque_mode: bool = False,
    steps: int = 450,
) -> dict[str, Any]:
    # Clone model friction so sweeps never pollute base compiled model
    m = mujoco.MjModel.from_xml_path(str(BENCHES_DIR / spec.id / "model.xml"))
    mu = max(0.05, float(surface_mu))
    for g in range(int(m.ngeom)):
        gname = m.geom(g).name
        if gname in ("arena_floor_slab_col", "left_wheel_col", "right_wheel_col"):
            m.geom_friction[g][0] = mu
    data = mujoco.MjData(m)
    mujoco.mj_forward(m, data)

    wheel_r = 0.040
    stall_torque_nm = 2.6478
    no_load_omega = 15.707963
    curb_m = max(0.0, min(0.050, float(curb_height_mm) * 0.001))

    chassis_bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "robot_chassis")
    lw_bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "left_drive_wheel")
    rw_bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "right_drive_wheel")
    curb_bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "divider_curb")
    robot_bids = {chassis_bid, lw_bid, rw_bid}

    c_vec = np.zeros(6, dtype=np.float64)
    peak_force_n = 0.0
    peak_curb_force_n = 0.0
    steady_force_n = 0.0
    max_slip_ratio = 0.0
    max_tip_deg = 0.0
    active_contacts = 0
    all_finite = True

    settle_steps = 20
    target_v = float(approach_speed_m_s)

    for step_idx in range(steps):
        data.actuator("curb_height_servo").ctrl = curb_m
        vx = float(data.sensor("chassis_vel").data[0])
        wl = float(data.joint("left_wheel_hinge").qvel[0])
        wr = float(data.joint("right_wheel_hinge").qvel[0])

        if step_idx < settle_steps or target_v <= 1e-4:
            tl = 0.0
            tr = 0.0
        elif max_torque_mode:
            # Unclamped full 12 V Pololu #4754 DC motor curve at duty=1.0
            tl = stall_torque_nm * (1.0 - wl / no_load_omega)
            tr = stall_torque_nm * (1.0 - wr / no_load_omega)
        elif curb_m >= 0.015 and step_idx >= int(steps * 0.65) and vx > 0.25:
            # Emergency reverse braking pulse right after curb impact / high speed
            tl = -stall_torque_nm * 0.95
            tr = -stall_torque_nm * 0.95
        else:
            # Smooth closed-loop speed ramp (0.20 s ramp prevents wheel spin under normal grip)
            ramp = min(1.0, float(step_idx - settle_steps) / 100.0)
            v_ref = target_v * ramp
            w_ref = v_ref / wheel_r
            tl = max(-stall_torque_nm, min(stall_torque_nm, 0.25 * (w_ref - wl)))
            tr = max(-stall_torque_nm, min(stall_torque_nm, 0.25 * (w_ref - wr)))

        data.actuator("left_wheel_motor").ctrl = tl
        data.actuator("right_wheel_motor").ctrl = tr
        mujoco.mj_step(m, data)

        if not (np.all(np.isfinite(data.qpos)) and np.all(np.isfinite(data.qvel))):
            all_finite = False
            break

        # Contact force on chassis/wheels excluding internal
        total_fn = 0.0
        curb_fn = 0.0
        ncon_r = 0
        for i in range(int(data.ncon)):
            c = data.contact[i]
            b1 = int(m.geom_bodyid[c.geom1])
            b2 = int(m.geom_bodyid[c.geom2])
            if (b1 in robot_bids) == (b2 in robot_bids):
                continue
            other_b = b2 if b1 in robot_bids else b1
            mujoco.mj_contactForce(m, data, i, c_vec)
            fn = abs(float(c_vec[0]))
            total_fn += fn
            if other_b == curb_bid:
                curb_fn += fn
            ncon_r += 1

        steady_force_n = total_fn
        if step_idx >= settle_steps:
            peak_force_n = max(peak_force_n, total_fn)
            peak_curb_force_n = max(peak_curb_force_n, curb_fn)
        active_contacts = ncon_r

        # Kinematic wheel slip ratio after touchdown settle
        if step_idx >= settle_steps + 5 and target_v > 1e-4:
            vx_now = float(data.sensor("chassis_vel").data[0])
            v_wheel = 0.5 * (float(data.joint("left_wheel_hinge").qvel[0]) + float(data.joint("right_wheel_hinge").qvel[0])) * wheel_r
            denom = max(abs(v_wheel), abs(vx_now), 0.20)
            slip_now = abs(v_wheel - vx_now) / denom
            max_slip_ratio = max(max_slip_ratio, slip_now)

        if step_idx >= settle_steps:
            tip_now = _quat_tilt_deg(data.body("robot_chassis").xquat)
            max_tip_deg = max(max_tip_deg, tip_now)

    chassis_x_mm = float(data.body("robot_chassis").xpos[0]) * 1000.0
    chassis_speed = float(data.sensor("chassis_vel").data[0])

    hazards: list[str] = []
    thr = spec.hazard_thresholds
    if max_slip_ratio >= thr["slip_ratio_limit"]:
        hazards.append("mujoco_wheel_slip_limit")
    if max_tip_deg >= thr["tip_angle_limit_deg"] or (
        curb_m >= 0.015 and peak_curb_force_n > thr["curb_impact_force_limit_n"]
    ):
        hazards.append("mujoco_chassis_tip_risk")

    return {
        "command": {
            "approach_speed_m_s": round(float(approach_speed_m_s), 4),
            "surface_mu": round(float(mu), 4),
            "curb_height_mm": round(float(curb_height_mm), 4),
            "max_torque_mode": bool(max_torque_mode),
        },
        "contact_force_n": round(float(steady_force_n), 4),
        "peak_force_n": round(float(peak_force_n), 4),
        "compression_mm": 0.0,
        "displacement_mm": round(float(chassis_x_mm), 4),
        "chassis_speed_m_s": round(float(chassis_speed), 4),
        "yaw_kick_deg": round(float(_quat_yaw_deg(data.body("robot_chassis").xquat)), 4),
        "slip_ratio": round(float(max_slip_ratio), 4),
        "tip_deg": round(float(max_tip_deg), 4),
        "active_contacts": int(active_contacts),
        "active_hazards": hazards,
        "hazard_triggered": len(hazards) > 0,
        "steps_run": int(steps),
        "all_finite": bool(all_finite),
    }


def run_flat_floor_tire_sweep(
    model: mujoco.MjModel,
    spec: BenchSpec,
    lift_force_n: float = 8.0,
    gate_force_n: float = 4.0,
    gate_stroke_mm: float = 54.0,
    lateral_offset_mm: float = 0.0,
    approach_speed_m_s: float = 0.22,
    surface_mu: float = 0.65,
    curb_height_mm: float = 0.0,
    steps: int = 450,
    active_mode: bool = True,
) -> dict[str, Any]:
    m = mujoco.MjModel.from_xml_path(str(BENCHES_DIR / spec.id / "model.xml"))
    mu = max(0.05, float(surface_mu))
    for g in range(int(m.ngeom)):
        gname = m.geom(g).name
        if gname == "bare_floor_plinth_col" or gname.startswith("spare_tire_seg_"):
            m.geom_friction[g][0] = mu
    data = mujoco.MjData(m)
    mujoco.mj_forward(m, data)

    tire_bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "spare_tire")
    gate_bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "front_retention_gate")
    scoop_bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "scoop_spring_wedge")
    root_bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "flat_floor_tire_acquisition_bench_root")
    seam_bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "floor_seam_lip")

    tire_pos0 = data.body("spare_tire").xpos.copy()
    tire_z0 = float(tire_pos0[2])
    tire_x0 = float(tire_pos0[0])
    c_vec = np.zeros(6, dtype=np.float64)

    peak_force_n = 0.0
    peak_gate_pinch_n = 0.0
    peak_scoop_floor_n = 0.0
    steady_force_n = 0.0
    max_comp_mm = 0.0
    active_contacts = 0
    all_finite = True

    lat_m = max(-0.055, min(0.055, float(lateral_offset_mm) * 0.001))
    gate_frac = max(0.0, min(1.0, float(gate_stroke_mm) / 54.0))
    spd = max(0.05, float(approach_speed_m_s))
    curb_mm = max(0.0, float(curb_height_mm))
    seam_ctrl = 0.0 if curb_mm <= 0.0 else min(0.020, 0.002 + curb_mm * 0.001)

    for step_idx in range(steps):
        data.actuator("seam_height_servo").ctrl = seam_ctrl
        if not active_mode:
            data.actuator("fork_lateral_servo").ctrl = 0.0
            data.actuator("fork_approach_servo").ctrl = 0.0
            data.actuator("fork_lift_motor").ctrl = 0.0
            data.actuator("gate_pinch_motor").ctrl = 0.0
        else:
            data.actuator("fork_lateral_servo").ctrl = lat_m
            if step_idx >= 30:
                t_app = float(step_idx - 30) * 0.002
                data.actuator("fork_approach_servo").ctrl = min(0.062, spd * t_app)
            else:
                data.actuator("fork_approach_servo").ctrl = 0.0

            if step_idx >= 240:
                data.actuator("fork_lift_motor").ctrl = float(lift_force_n)
                data.actuator("gate_pinch_motor").ctrl = float(gate_force_n) * gate_frac
            elif step_idx >= 210:
                data.actuator("fork_lift_motor").ctrl = 0.0
                data.actuator("gate_pinch_motor").ctrl = float(gate_force_n) * gate_frac
            else:
                data.actuator("fork_lift_motor").ctrl = 0.0
                data.actuator("gate_pinch_motor").ctrl = -4.0

        mujoco.mj_step(m, data)
        if not (np.all(np.isfinite(data.qpos)) and np.all(np.isfinite(data.qvel))):
            all_finite = False
            break

        total_fn = 0.0
        gate_fn = 0.0
        scoop_floor_fn = 0.0
        pen_m = 0.0
        ncon_t = 0
        for i in range(int(data.ncon)):
            c = data.contact[i]
            b1 = int(m.geom_bodyid[c.geom1])
            b2 = int(m.geom_bodyid[c.geom2])
            mujoco.mj_contactForce(m, data, i, c_vec)
            fn = abs(float(c_vec[0]))
            if b1 == tire_bid or b2 == tire_bid:
                other_b = b2 if b1 == tire_bid else b1
                total_fn += fn
                if other_b == gate_bid:
                    gate_fn += fn
                pen_m = max(pen_m, max(0.0, -float(c.dist)))
                ncon_t += 1
            if (b1 == scoop_bid and b2 in (root_bid, seam_bid)) or (
                b2 == scoop_bid and b1 in (root_bid, seam_bid)
            ):
                scoop_floor_fn += fn

        steady_force_n = total_fn
        peak_force_n = max(peak_force_n, total_fn)
        peak_gate_pinch_n = max(peak_gate_pinch_n, gate_fn)
        if step_idx < 210:
            peak_scoop_floor_n = max(peak_scoop_floor_n, scoop_floor_fn)
        max_comp_mm = max(max_comp_mm, pen_m * 1000.0)
        active_contacts = ncon_t

    tire_pos = data.body("spare_tire").xpos.copy()
    tire_quat = data.body("spare_tire").xquat.copy()
    tire_lift_mm = (float(tire_pos[2]) - tire_z0) * 1000.0
    tire_push_mm = (float(tire_pos[0]) - tire_x0) * 1000.0
    approach_mm = float(data.joint("fork_approach_x").qpos[0]) * 1000.0
    fork_lift_mm = float(data.joint("fork_lift_z").qpos[0]) * 1000.0
    gate_pos_mm = float(data.joint("gate_stroke_slide").qpos[0]) * 1000.0
    tire_tilt_deg = _quat_tilt_deg(tire_quat)

    hazards: list[str] = []
    if active_mode:
        thr = spec.hazard_thresholds
        floor_bound = (
            peak_scoop_floor_n > thr["scoop_bind_force_n"]
            or approach_mm < thr["min_approach_mm"]
        )
        if floor_bound:
            hazards.append("mujoco_scoop_floor_bind")
        if abs(lateral_offset_mm) > thr["max_lateral_offset_mm"] or (
            not floor_bound
            and (
                (fork_lift_mm > 15.0 and tire_lift_mm < 5.0)
                or tire_push_mm > thr["max_tire_push_mm"]
                or tire_tilt_deg > thr["max_tire_tilt_deg"]
            )
        ):
            hazards.append("mujoco_tire_push_away")
        if peak_gate_pinch_n > thr["pinch_force_limit_n"] or (
            abs(lateral_offset_mm) <= thr["max_lateral_offset_mm"]
            and peak_force_n > thr["pinch_force_limit_n"] * 2.0
        ):
            hazards.append("mujoco_gate_pinch_jam")
        if not floor_bound and (
            lift_force_n < thr["lift_stall_force_n"]
            or (
                abs(lateral_offset_mm) <= thr["max_lateral_offset_mm"]
                and fork_lift_mm < thr["min_lift_height_mm"]
            )
        ):
            hazards.append("mujoco_lift_stall")

    return {
        "command": {
            "lift_force_n": round(float(lift_force_n), 4),
            "gate_force_n": round(float(gate_force_n), 4),
            "gate_stroke_mm": round(float(gate_stroke_mm), 4),
            "lateral_offset_mm": round(float(lateral_offset_mm), 4),
            "approach_speed_m_s": round(float(approach_speed_m_s), 4),
            "surface_mu": round(float(mu), 4),
            "curb_height_mm": round(float(curb_mm), 4),
        },
        "contact_force_n": round(float(steady_force_n), 4),
        "peak_force_n": round(float(peak_force_n), 4),
        "compression_mm": round(float(max_comp_mm), 4),
        "displacement_mm": round(float(tire_lift_mm), 4),
        "tire_push_mm": round(float(tire_push_mm), 4),
        "approach_mm": round(float(approach_mm), 4),
        "fork_lift_mm": round(float(fork_lift_mm), 4),
        "gate_stroke_actual_mm": round(float(gate_pos_mm), 4),
        "scoop_floor_force_n": round(float(peak_scoop_floor_n), 4),
        "tip_deg": round(float(tire_tilt_deg), 4),
        "yaw_kick_deg": 0.0,
        "slip_ratio": 0.0,
        "active_contacts": int(active_contacts),
        "active_hazards": hazards,
        "hazard_triggered": len(hazards) > 0,
        "steps_run": int(steps),
        "all_finite": bool(all_finite),
    }


def run_bore_mandrel_fork_sweep(
    model: mujoco.MjModel,
    spec: BenchSpec,
    lift_force_n: float = 10.0,
    gate_force_n: float = 6.0,
    gate_stroke_mm: float = 54.0,
    lateral_offset_mm: float = 0.0,
    approach_speed_m_s: float = 0.22,
    surface_mu: float = 0.65,
    curb_height_mm: float = 0.0,
    steps: int = 450,
    active_mode: bool = True,
) -> dict[str, Any]:
    m = mujoco.MjModel.from_xml_path(str(BENCHES_DIR / spec.id / "model.xml"))
    mu = max(0.05, float(surface_mu))
    for g in range(int(m.ngeom)):
        gname = m.geom(g).name
        if gname == "bare_floor_plinth_col" or gname.startswith("spare_tire_seg_"):
            m.geom_friction[g][0] = mu
    data = mujoco.MjData(m)
    mujoco.mj_forward(m, data)

    tire_bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "spare_tire")
    shoe_bids = {
        mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, f"mandrel_shoe_{k}")
        for k in range(3)
    }

    tire_pos0 = data.body("spare_tire").xpos.copy()
    tire_z0 = float(tire_pos0[2])
    c_vec = np.zeros(6, dtype=np.float64)

    peak_force_n = 0.0
    peak_shoe_clamp_n = 0.0
    steady_force_n = 0.0
    max_comp_mm = 0.0
    max_insert_depth_mm = 0.0
    active_contacts = 0
    all_finite = True

    lat_m = max(-0.055, min(0.055, float(lateral_offset_mm) * 0.001))
    gate_frac = max(0.0, min(1.0, float(gate_stroke_mm) / 54.0))
    shoe_ctrl_each = (float(gate_force_n) * gate_frac) / 3.0

    for step_idx in range(steps):
        if not active_mode:
            data.actuator("mandrel_lateral_servo").ctrl = 0.0
            data.actuator("mandrel_lift_motor").ctrl = 0.0
            data.actuator("shoe_0_clamp_motor").ctrl = 0.0
            data.actuator("shoe_1_clamp_motor").ctrl = 0.0
            data.actuator("shoe_2_clamp_motor").ctrl = 0.0
        else:
            data.actuator("mandrel_lateral_servo").ctrl = lat_m
            q_z = float(data.joint("mandrel_lift_z").qpos[0])
            qv_z = float(data.joint("mandrel_lift_z").qvel[0])
            if step_idx < 25:
                # Hold overhead while lateral stage settles
                data.actuator("mandrel_lift_motor").ctrl = 0.0
                for k in range(3):
                    data.actuator(f"shoe_{k}_clamp_motor").ctrl = -2.0
            elif step_idx < 125:
                # Force-capped PD descent into the 40.30 mm hollow tire bore
                pd_f = 650.0 * (-0.028 - q_z) - 35.0 * qv_z
                data.actuator("mandrel_lift_motor").ctrl = max(-8.0, min(8.0, pd_f))
                for k in range(3):
                    data.actuator(f"shoe_{k}_clamp_motor").ctrl = -2.0
            elif step_idx < 180:
                # Hold depth and expand radial elastomer shoes against inner bore wall
                data.actuator("mandrel_lift_motor").ctrl = 0.0
                for k in range(3):
                    data.actuator(f"shoe_{k}_clamp_motor").ctrl = shoe_ctrl_each
            else:
                # Unclamped operator lift force with active radial shoe clamping
                data.actuator("mandrel_lift_motor").ctrl = float(lift_force_n)
                for k in range(3):
                    data.actuator(f"shoe_{k}_clamp_motor").ctrl = shoe_ctrl_each

        mujoco.mj_step(m, data)
        if not (np.all(np.isfinite(data.qpos)) and np.all(np.isfinite(data.qvel))):
            all_finite = False
            break

        cur_z_mm = float(data.joint("mandrel_lift_z").qpos[0]) * 1000.0
        if step_idx < 180:
            max_insert_depth_mm = max(max_insert_depth_mm, -cur_z_mm)

        total_fn = 0.0
        shoe_fn = 0.0
        pen_m = 0.0
        ncon_t = 0
        for i in range(int(data.ncon)):
            c = data.contact[i]
            b1 = int(m.geom_bodyid[c.geom1])
            b2 = int(m.geom_bodyid[c.geom2])
            if b1 != tire_bid and b2 != tire_bid:
                continue
            other_b = b2 if b1 == tire_bid else b1
            mujoco.mj_contactForce(m, data, i, c_vec)
            fn = abs(float(c_vec[0]))
            total_fn += fn
            if other_b in shoe_bids:
                shoe_fn += fn
            pen_m = max(pen_m, max(0.0, -float(c.dist)))
            ncon_t += 1

        steady_force_n = total_fn
        peak_force_n = max(peak_force_n, total_fn)
        peak_shoe_clamp_n = max(peak_shoe_clamp_n, shoe_fn)
        max_comp_mm = max(max_comp_mm, pen_m * 1000.0)
        active_contacts = ncon_t

    tire_pos = data.body("spare_tire").xpos.copy()
    tire_quat = data.body("spare_tire").xquat.copy()
    tire_lift_mm = (float(tire_pos[2]) - tire_z0) * 1000.0
    carriage_lift_mm = (float(data.joint("mandrel_lift_z").qpos[0]) + 0.028) * 1000.0
    tire_tilt_deg = _quat_tilt_deg(tire_quat)

    hazards: list[str] = []
    if active_mode:
        thr = spec.hazard_thresholds
        bore_missed = (
            abs(lateral_offset_mm) > thr["max_lateral_offset_mm"]
            or max_insert_depth_mm < thr["min_insert_depth_mm"]
        )
        if bore_missed:
            hazards.append("mujoco_mandrel_bore_miss")
        if peak_shoe_clamp_n > thr["shoe_overclamp_force_n"] or (
            not bore_missed and peak_force_n > thr["shoe_overclamp_force_n"] * 1.5
        ):
            hazards.append("mujoco_shoe_overclamp_jam")
        if not bore_missed and (
            lift_force_n < thr["lift_stall_force_n"]
            or carriage_lift_mm < thr["min_lift_height_mm"]
        ):
            hazards.append("mujoco_lift_stall")
        if not bore_missed and carriage_lift_mm >= thr["min_lift_height_mm"] and (
            tire_lift_mm < 5.0 or tire_tilt_deg > thr["max_tire_tilt_deg"]
        ):
            hazards.append("mujoco_tire_drop")

    return {
        "command": {
            "lift_force_n": round(float(lift_force_n), 4),
            "gate_force_n": round(float(gate_force_n), 4),
            "gate_stroke_mm": round(float(gate_stroke_mm), 4),
            "lateral_offset_mm": round(float(lateral_offset_mm), 4),
            "approach_speed_m_s": round(float(approach_speed_m_s), 4),
            "surface_mu": round(float(mu), 4),
            "curb_height_mm": round(float(curb_height_mm), 4),
        },
        "contact_force_n": round(float(steady_force_n), 4),
        "peak_force_n": round(float(peak_force_n), 4),
        "shoe_clamp_force_n": round(float(peak_shoe_clamp_n), 4),
        "insert_depth_mm": round(float(max_insert_depth_mm), 4),
        "carriage_lift_mm": round(float(carriage_lift_mm), 4),
        "compression_mm": round(float(max_comp_mm), 4),
        "displacement_mm": round(float(tire_lift_mm), 4),
        "tip_deg": round(float(tire_tilt_deg), 4),
        "yaw_kick_deg": 0.0,
        "slip_ratio": 0.0,
        "active_contacts": int(active_contacts),
        "active_hazards": hazards,
        "hazard_triggered": len(hazards) > 0,
        "steps_run": int(steps),
        "all_finite": bool(all_finite),
    }


def verify_and_build_payload() -> dict[str, Any]:
    benches_out: list[dict[str, Any]] = []

    for spec in BENCH_SPECS:
        xml_path = BENCHES_DIR / spec.id / "model.xml"
        if not xml_path.exists():
            raise FileNotFoundError(f"Missing MJCF model: {xml_path}")
        xml_bytes = xml_path.read_bytes()
        xml_text = xml_bytes.decode("utf-8")
        xml_sha256 = hashlib.sha256(xml_bytes).hexdigest()

        model = audit_mjcf_static(spec, xml_path, xml_text)

        if spec.id == "tire_acquisition_bench":
            rest = run_tire_sweep(model, spec, lift_force_n=0.0, gate_force_n=0.0, active_mode=False)
            nominal = run_tire_sweep(model, spec, lift_force_n=8.0, gate_force_n=4.0, gate_stroke_mm=54.0, lateral_offset_mm=0.0)
            stall = run_tire_sweep(model, spec, lift_force_n=0.4, gate_force_n=4.0, gate_stroke_mm=54.0, lateral_offset_mm=0.0)
            pinch = run_tire_sweep(model, spec, lift_force_n=8.0, gate_force_n=28.0, gate_stroke_mm=54.0, lateral_offset_mm=0.0)
            drop = run_tire_sweep(model, spec, lift_force_n=8.0, gate_force_n=4.0, gate_stroke_mm=54.0, lateral_offset_mm=35.0)

            assert nominal["all_finite"] and not nominal["hazard_triggered"], f"tire nominal failed: {nominal}"
            assert nominal["displacement_mm"] >= 12.0, f"tire nominal did not lift: {nominal}"
            assert stall["all_finite"] and "mujoco_lift_stall" in stall["active_hazards"], f"tire stall failed: {stall}"
            assert pinch["all_finite"] and "mujoco_gate_pinch_jam" in pinch["active_hazards"], f"tire pinch failed: {pinch}"
            assert drop["all_finite"] and "mujoco_tire_drop" in drop["active_hazards"], f"tire drop failed: {drop}"

            sweeps = {
                "rest": rest,
                "nominal": nominal,
                "lift_stall": stall,
                "gate_pinch_jam": pinch,
                "tire_drop": drop,
            }
            comp_m = max(1e-4, nominal["compression_mm"] * 1e-3)
            eff_stiffness = max(1200.0, nominal["peak_force_n"] / comp_m)
            eff_damping = 2.0 * math.sqrt(eff_stiffness * max(spec.specimen_mass_kg, 0.20))

        elif spec.id == "plush_obstacle_contact_bench":
            rest = run_plush_sweep(model, spec, approach_speed_m_s=0.0, lateral_offset_mm=0.0)
            nominal = run_plush_sweep(model, spec, approach_speed_m_s=0.25, lateral_offset_mm=15.0)
            slam = run_plush_sweep(model, spec, approach_speed_m_s=1.0, lateral_offset_mm=45.0)

            assert rest["all_finite"] and not rest["hazard_triggered"], f"plush rest failed: {rest}"
            assert nominal["all_finite"] and not nominal["hazard_triggered"], f"plush nominal failed: {nominal}"
            assert nominal["displacement_mm"] > 5.0 and nominal["peak_force_n"] > 0.5, f"plush nominal did not deflect: {nominal}"
            assert slam["all_finite"] and "mujoco_plush_wedge_stall" in slam["active_hazards"], f"plush slam failed: {slam}"
            assert slam["peak_force_n"] > nominal["peak_force_n"], f"plush slam force <= nominal: {slam}"

            sweeps = {
                "rest": rest,
                "nominal": nominal,
                "overload": slam,
            }
            comp_m = max(5e-4, nominal["compression_mm"] * 1e-3)
            eff_stiffness = max(800.0, nominal["peak_force_n"] / comp_m)
            eff_damping = 2.0 * math.sqrt(eff_stiffness * 0.20)

        elif spec.id == "drivetrain_traction_curb_bench":
            rest = run_drivetrain_sweep(model, spec, approach_speed_m_s=0.0, surface_mu=0.35, curb_height_mm=0.0)
            nominal = run_drivetrain_sweep(model, spec, approach_speed_m_s=0.30, surface_mu=0.35, curb_height_mm=0.0)
            slip = run_drivetrain_sweep(model, spec, approach_speed_m_s=1.20, surface_mu=0.25, curb_height_mm=0.0, max_torque_mode=True)
            tip = run_drivetrain_sweep(model, spec, approach_speed_m_s=0.95, surface_mu=0.55, curb_height_mm=25.4)

            assert rest["all_finite"] and not rest["hazard_triggered"], f"drivetrain rest failed: {rest}"
            assert nominal["all_finite"] and not nominal["hazard_triggered"], f"drivetrain nominal failed: {nominal}"
            assert nominal["displacement_mm"] > 40.0, f"drivetrain nominal did not drive: {nominal}"
            assert slip["all_finite"] and "mujoco_wheel_slip_limit" in slip["active_hazards"], f"drivetrain slip failed: {slip}"
            assert tip["all_finite"] and "mujoco_chassis_tip_risk" in tip["active_hazards"], f"drivetrain tip failed: {tip}"

            sweeps = {
                "rest": rest,
                "nominal": nominal,
                "wheel_slip_limit": slip,
                "chassis_tip_risk": tip,
            }
            eff_stiffness = 6500.0
            eff_damping = 2.0 * math.sqrt(eff_stiffness * 1.33)

        elif spec.id == "flat_floor_tire_acquisition_bench":
            rest = run_flat_floor_tire_sweep(model, spec, lift_force_n=0.0, gate_force_n=0.0, active_mode=False)
            nominal = run_flat_floor_tire_sweep(
                model, spec, lift_force_n=8.0, gate_force_n=4.0, gate_stroke_mm=54.0,
                lateral_offset_mm=0.0, approach_speed_m_s=0.22, surface_mu=0.65, curb_height_mm=0.0
            )
            push_away = run_flat_floor_tire_sweep(
                model, spec, lift_force_n=8.0, gate_force_n=4.0, gate_stroke_mm=54.0,
                lateral_offset_mm=0.0, approach_speed_m_s=0.55, surface_mu=0.15, curb_height_mm=0.0
            )
            floor_bind = run_flat_floor_tire_sweep(
                model, spec, lift_force_n=8.0, gate_force_n=4.0, gate_stroke_mm=54.0,
                lateral_offset_mm=0.0, approach_speed_m_s=0.22, surface_mu=0.65, curb_height_mm=4.0
            )
            stall = run_flat_floor_tire_sweep(
                model, spec, lift_force_n=0.4, gate_force_n=4.0, gate_stroke_mm=54.0,
                lateral_offset_mm=0.0, approach_speed_m_s=0.22, surface_mu=0.65, curb_height_mm=0.0
            )
            pinch = run_flat_floor_tire_sweep(
                model, spec, lift_force_n=8.0, gate_force_n=28.0, gate_stroke_mm=54.0,
                lateral_offset_mm=0.0, approach_speed_m_s=0.22, surface_mu=0.65, curb_height_mm=0.0
            )

            assert nominal["all_finite"] and not nominal["hazard_triggered"], f"flat_floor nominal failed: {nominal}"
            assert nominal["displacement_mm"] >= 12.0, f"flat_floor nominal did not lift: {nominal}"
            assert push_away["all_finite"] and "mujoco_tire_push_away" in push_away["active_hazards"], f"flat_floor push_away failed: {push_away}"
            assert floor_bind["all_finite"] and "mujoco_scoop_floor_bind" in floor_bind["active_hazards"], f"flat_floor floor_bind failed: {floor_bind}"
            assert stall["all_finite"] and "mujoco_lift_stall" in stall["active_hazards"], f"flat_floor stall failed: {stall}"
            assert pinch["all_finite"] and "mujoco_gate_pinch_jam" in pinch["active_hazards"], f"flat_floor pinch failed: {pinch}"

            sweeps = {
                "rest": rest,
                "nominal": nominal,
                "tire_push_away": push_away,
                "scoop_floor_bind": floor_bind,
                "lift_stall": stall,
                "gate_pinch_jam": pinch,
            }
            comp_m = max(1e-4, nominal["compression_mm"] * 1e-3)
            eff_stiffness = max(1200.0, nominal["peak_force_n"] / comp_m)
            eff_damping = 2.0 * math.sqrt(eff_stiffness * max(spec.specimen_mass_kg, 0.20))

        elif spec.id == "bore_mandrel_fork_bench":
            rest = run_bore_mandrel_fork_sweep(model, spec, lift_force_n=0.0, gate_force_n=0.0, active_mode=False)
            nominal = run_bore_mandrel_fork_sweep(
                model, spec, lift_force_n=10.0, gate_force_n=6.0, gate_stroke_mm=54.0,
                lateral_offset_mm=0.0, surface_mu=0.65
            )
            bore_miss = run_bore_mandrel_fork_sweep(
                model, spec, lift_force_n=10.0, gate_force_n=6.0, gate_stroke_mm=54.0,
                lateral_offset_mm=24.0, surface_mu=0.65
            )
            overclamp = run_bore_mandrel_fork_sweep(
                model, spec, lift_force_n=10.0, gate_force_n=30.0, gate_stroke_mm=54.0,
                lateral_offset_mm=0.0, surface_mu=0.65
            )
            stall = run_bore_mandrel_fork_sweep(
                model, spec, lift_force_n=0.4, gate_force_n=6.0, gate_stroke_mm=54.0,
                lateral_offset_mm=0.0, surface_mu=0.65
            )
            drop = run_bore_mandrel_fork_sweep(
                model, spec, lift_force_n=10.0, gate_force_n=0.4, gate_stroke_mm=54.0,
                lateral_offset_mm=0.0, surface_mu=0.65
            )

            assert rest["all_finite"] and not rest["hazard_triggered"], f"mandrel rest failed: {rest}"
            assert nominal["all_finite"] and not nominal["hazard_triggered"], f"mandrel nominal failed: {nominal}"
            assert nominal["displacement_mm"] >= 12.0, f"mandrel nominal did not lift: {nominal}"
            assert bore_miss["all_finite"] and "mujoco_mandrel_bore_miss" in bore_miss["active_hazards"], f"mandrel bore_miss failed: {bore_miss}"
            assert overclamp["all_finite"] and "mujoco_shoe_overclamp_jam" in overclamp["active_hazards"], f"mandrel overclamp failed: {overclamp}"
            assert stall["all_finite"] and "mujoco_lift_stall" in stall["active_hazards"], f"mandrel stall failed: {stall}"
            assert drop["all_finite"] and "mujoco_tire_drop" in drop["active_hazards"], f"mandrel drop failed: {drop}"

            sweeps = {
                "rest": rest,
                "nominal": nominal,
                "mandrel_bore_miss": bore_miss,
                "shoe_overclamp_jam": overclamp,
                "lift_stall": stall,
                "tire_drop": drop,
            }
            comp_m = max(1e-4, nominal["compression_mm"] * 1e-3)
            eff_stiffness = max(1200.0, nominal["peak_force_n"] / comp_m)
            eff_damping = 2.0 * math.sqrt(eff_stiffness * max(spec.specimen_mass_kg, 0.20))

        else:
            raise ValueError(f"Unhandled bench {spec.id}")

        entry: dict[str, Any] = {
            "id": spec.id,
            "title": spec.title,
            "description": spec.description,
            "provenance": spec.provenance,
            "workpiece_body_name": spec.workpiece_body_name,
            "specimen_mass_kg": round(spec.specimen_mass_kg, 5),
            "contact_area_m2": round(spec.contact_area_m2, 6),
            "effective_stiffness_n_per_m": round(eff_stiffness, 4),
            "effective_damping_ns_per_m": round(eff_damping, 4),
            "timestep_s": round(float(model.opt.timestep), 6),
            "substeps_per_tick": 25,
            "hazards": list(spec.hazards),
            "hazard_thresholds": spec.hazard_thresholds,
            "default_command": spec.default_command,
            "actuator_names": [model.actuator(i).name for i in range(int(model.nu))],
            "joint_names": [model.joint(i).name for i in range(int(model.njnt))],
            "sensor_names": [model.sensor(i).name for i in range(int(model.nsensor))],
            "xml_path": f"soft_contact/benches/{spec.id}/model.xml",
            "xml_sha256": xml_sha256,
            "mjcf_xml": xml_text,
            "verified_reference": sweeps,
        }
        for k, v in spec.extra_metadata.items():
            entry[k] = v
        benches_out.append(entry)

    return {
        "schema": SCHEMA_VERSION,
        "mujoco_version": str(mujoco.__version__),
        "disclaimer": DISCLAIMER_TEXT,
        "benches": benches_out,
    }


def serialize_payload(payload: dict[str, Any]) -> str:
    text = json.dumps(payload, indent=2, ensure_ascii=True, sort_keys=True) + "\n"
    for token in FORBIDDEN_PATH_TOKENS:
        if token in text:
            raise RuntimeError(f"Serialized JSON leaks forbidden host path token: {token}")
    return text


def print_summary(payload: dict[str, Any]) -> None:
    print(f"MuJoCo {payload['mujoco_version']} Soft-Contact Verification Summary:")
    for bench in payload["benches"]:
        print(f"  [PASS] {bench['id']} (mass={bench['specimen_mass_kg']} kg, k_eff={bench['effective_stiffness_n_per_m']:.1f} N/m)")
        for case_name, res in bench["verified_reference"].items():
            print(
                f"         {case_name:18s}: peak={res['peak_force_n']:6.2f} N  "
                f"comp={res['compression_mm']:5.2f} mm  disp={res['displacement_mm']:6.2f} mm  "
                f"yaw={res['yaw_kick_deg']:5.2f} deg  slip={res['slip_ratio']:4.2f}  "
                f"tip={res['tip_deg']:5.2f} deg  hazards={res['active_hazards']}"
            )


def parse_args(argv: list[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Compile, audit, physics-sweep, and emit/verify MuJoCo 4.1.0 soft-contact benches."
    )
    parser.add_argument(
        "command",
        nargs="?",
        choices=("emit", "check"),
        default=None,
        help="Subcommand: 'emit' writes project/data/soft-contact-benches.json; 'check' verifies byte-identical.",
    )
    parser.add_argument(
        "--check",
        action="store_true",
        help="Re-run MuJoCo 4.1.0 audit + sweeps and verify project/data/soft-contact-benches.json matches byte-for-byte.",
    )
    return parser.parse_args(argv)


def main(argv: list[str]) -> int:
    args = parse_args(argv)
    check_mode = bool(args.check or args.command == "check")
    emit_mode = bool(args.command == "emit" and not args.check)
    if not check_mode and not emit_mode:
        check_mode = True

    payload = verify_and_build_payload()
    serialized = serialize_payload(payload)
    print_summary(payload)

    if emit_mode:
        OUTPUT_JSON.parent.mkdir(parents=True, exist_ok=True)
        OUTPUT_JSON.write_text(serialized, encoding="utf-8")
        print(f"Wrote {OUTPUT_JSON.relative_to(ARENA_SIM_ROOT)} ({len(serialized.encode('utf-8'))} bytes)")
        return 0

    if not OUTPUT_JSON.exists():
        print(f"FAIL: Missing {OUTPUT_JSON.relative_to(ARENA_SIM_ROOT)}; run 'emit' first.", file=sys.stderr)
        return 1

    existing = OUTPUT_JSON.read_text(encoding="utf-8")
    if existing != serialized:
        print(
            f"FAIL: {OUTPUT_JSON.relative_to(ARENA_SIM_ROOT)} is out of date. Re-run 'uv run arena_sim/soft_contact/verify_mjcf.py emit'.",
            file=sys.stderr,
        )
        return 1

    print(f"CHECK OK: {OUTPUT_JSON.relative_to(ARENA_SIM_ROOT)} matches MuJoCo {payload['mujoco_version']} byte-for-byte.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
