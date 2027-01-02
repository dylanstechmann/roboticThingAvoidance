#!/usr/bin/env python3
"""Parametric modular RL trainer & MuJoCo 4.1.0 MJCF emitter (stdlib-only).

Consumes ``robot-config/1`` JSON and ``arena_sim/project/data/arena-catalog.json``
to run deterministic domain-randomized cross-entropy method (CEM) training over
the 18-observation / 38-weight linear ``tanh`` policy contract, emitting an
``rl-policy/1`` JSON artifact and an optional self-contained MuJoCo 4.1.0 MJCF
robot model.

Usage:
  uv run --no-project --python 3.12 python -B arena_sim/tools/train_modular_rl.py \
      --config robot-config.json --out policy.json [--world <world_id>] \
      [--generations 10] [--seed 20261204] [--emit-mjcf robot.xml]
"""
from __future__ import annotations

import argparse
from collections.abc import Sequence
import concurrent.futures
import dataclasses
import hashlib
import json
import math
import numbers
import pathlib
import random
import sys
from typing import Any

sys.dont_write_bytecode = True

SCRIPT_DIR = pathlib.Path(__file__).resolve().parent
ARENA_SIM_ROOT = pathlib.Path(__file__).resolve().parents[1]
DEFAULT_CATALOG_PATH = ARENA_SIM_ROOT / "project" / "data" / "arena-catalog.json"

ROBOT_CONFIG_SCHEMA = "robot-config/1"
RL_POLICY_SCHEMA = "rl-policy/1"
RL_POLICY_V2_SCHEMA = "rl-policy/2"
MLP_HIDDEN_MIN = 2
MLP_HIDDEN_MAX = 64
DEFAULT_MLP_HIDDEN_DIM = 4

IN_TO_M = 0.0254
M_TO_IN = 1.0 / 0.0254
G_MPS2 = 9.81
SIZING_BOX_LIMIT_IN = 10.0
MOTOR_GAP_MIN_MM = 8.0
DEFAULT_UTURN_RADIUS_IN = 7.5
USABLE_SPEED_FRACTION = 0.8
USABLE_LATERAL_FRACTION = 0.7

OBS_LEN = 18
POLICY_WEIGHT_COUNT = 2 * (OBS_LEN + 1)  # 38 weights

TRAIN_SEEDS: tuple[int, ...] = (0, 1, 2, 3)
EVAL_SEEDS: tuple[int, ...] = (100, 101, 102, 103)

POPULATION_DEFAULT = 16
ELITE_COUNT = 4
GENERATIONS_DEFAULT = 10
DEFAULT_MASTER_SEED = 20261204
INIT_STD = 0.5
MIN_STD = 0.05
MAX_EPISODE_STEPS = 720
SIM_DT = 0.05
PHYSICS_SUBSTEPS = 3
PICO2_DT_S = 0.005
PICO2_SUBSTEPS_PER_STEP = 10
RAD_S_TO_RPM = 60.0 / math.tau

TRACTION_MU_PCT = 20.0
MOTOR_TORQUE_PCT = 15.0
MASS_PCT = 10.0
OBSTACLE_YAW_JITTER_RAD = 0.25
TOF_NOISE_IN = 0.3
TOF_DROPOUT = 0.05
TOF_MAX_RANGE_IN = 40.0
GYRO_NOISE_RAD_S = 0.02
GYRO_BIAS_SD_RAD_S = 0.01

VEHICLE_MAP_MAX_RANGE_IN = 28.0
VEHICLE_MAP_MIN_HITS = 2
VEHICLE_MAP_CLUSTER_IN = 6.0
VEHICLE_MAP_EXPIRY_S = 20.0
G02_TOLERANCE_MAX_IN = 2.0
DEFAULT_PIT_RAIL_HEIGHT_MM = 14.0
PIT_RAIL_HEIGHT_MAX_MM = 25.0

FORBIDDEN_PATH_TOKENS: tuple[str, ...] = (
    "/" + "workspace/",
    "/" + "home/" + "vscode/",
    "/" + "Users/",
)

R_TURN = 7.5
GATE = (36.5, 24.0)
LOW_LANE = 16.5
HIGH_LANE = 31.5
ROUTE_STEP = 0.5
CORRIDOR_MARGIN_IN = 0.25
LAP_TOLERANCE = 0.15
AUTO_STOP_S = 178.0
HARD_CAP_S = 180.0
BONUS_S = 165.0
EXCHANGE_S = 8.0
PHASE_ORDER: tuple[str, ...] = (
    "WAIT_START",
    "SWITCH_HOLD",
    "ENTER",
    "LAP",
    "TO_PIT",
    "EXCHANGE",
    "EXIT_PIT",
    "PARK",
    "DONE",
    "STOPPED",
)
QUADRANT_ORDER: tuple[str, ...] = ("low_west", "low_east", "high_west", "high_east")
VALID_OBSTACLE_PRESETS: tuple[str, ...] = ("world_default", "single_plush", "guide_4pack")
OBSTACLE_PRESET_SHAPES: dict[str, tuple[float, float]] = {
    "single_plush": (5.0, 4.2),
    "guide_4pack": (8.55, 8.2),
}

CHASSIS_PRESETS: dict[str, dict[str, Any]] = {
    "square_10in": {
        "chassis_shape": "square",
        "chassis_width_in": 10.0,
        "chassis_length_in": 10.0,
        "deck_height_mm": 28.6,
        "chassis_mass_kg": 0.32,
    },
    "round_10in": {
        "chassis_shape": "round",
        "chassis_width_in": 10.0,
        "chassis_length_in": 10.0,
        "deck_height_mm": 28.6,
        "chassis_mass_kg": 0.29,
    },
    "round_8_5in": {
        "chassis_shape": "round",
        "chassis_width_in": 8.5,
        "chassis_length_in": 8.5,
        "deck_height_mm": 28.6,
        "chassis_mass_kg": 0.25,
    },
    "square_8_5in": {
        "chassis_shape": "square",
        "chassis_width_in": 8.5,
        "chassis_length_in": 8.5,
        "deck_height_mm": 28.6,
        "chassis_mass_kg": 0.27,
    },
    "custom": {},
}

MOTOR_PRESETS: dict[str, dict[str, Any]] = {
    "pololu_4754_70to1": {
        "motor_voltage_v": 12.0,
        "motor_no_load_rpm": 150.0,
        "motor_stall_kg_cm": 27.0,
        "motor_stall_a": 5.5,
        "motor_no_load_a": 0.2,
        "motor_mass_g": 205.0,
        "motor_gear_ratio": 70.0,
        "motor_d_mm": 37.0,
        "motor_l_mm": 70.0,
        "motor_shaft_d_mm": 6.0,
        "motor_shaft_l_mm": 16.0,
        "motor_output_cpr": 4480,
        "k_rpm_per_duty_l": 0.0,
        "k_rpm_per_duty_r": 0.0,
        "deadband_duty_l": 0.0,
        "deadband_duty_r": 0.0,
        "tau_s_l": 0.0,
        "tau_s_r": 0.0,
    },
    "high_speed_50to1": {
        "motor_voltage_v": 12.0,
        "motor_no_load_rpm": 200.0,
        "motor_stall_kg_cm": 19.0,
        "motor_stall_a": 5.5,
        "motor_no_load_a": 0.2,
        "motor_mass_g": 200.0,
        "motor_gear_ratio": 50.0,
        "motor_d_mm": 37.0,
        "motor_l_mm": 68.0,
        "motor_shaft_d_mm": 6.0,
        "motor_shaft_l_mm": 16.0,
        "motor_output_cpr": 3200,
        "k_rpm_per_duty_l": 0.0,
        "k_rpm_per_duty_r": 0.0,
        "deadband_duty_l": 0.0,
        "deadband_duty_r": 0.0,
        "tau_s_l": 0.0,
        "tau_s_r": 0.0,
    },
    "high_torque_100to1": {
        "motor_voltage_v": 12.0,
        "motor_no_load_rpm": 100.0,
        "motor_stall_kg_cm": 38.0,
        "motor_stall_a": 5.5,
        "motor_no_load_a": 0.2,
        "motor_mass_g": 215.0,
        "motor_gear_ratio": 100.0,
        "motor_d_mm": 37.0,
        "motor_l_mm": 73.0,
        "motor_shaft_d_mm": 6.0,
        "motor_shaft_l_mm": 16.0,
        "motor_output_cpr": 6400,
        "k_rpm_per_duty_l": 0.0,
        "k_rpm_per_duty_r": 0.0,
        "deadband_duty_l": 0.0,
        "deadband_duty_r": 0.0,
        "tau_s_l": 0.0,
        "tau_s_r": 0.0,
    },
    "custom": {},
}

WHEEL_PRESETS: dict[str, dict[str, Any]] = {
    "80mm_rubber": {
        "wheel_diameter_mm": 80.0,
        "wheel_width_mm": 13.5,
        "wheel_mass_g": 36.0,
        "hub_offset_mm": 21.1,
        "surface_mu": 0.35,
    },
    "60mm_high_grip": {
        "wheel_diameter_mm": 60.0,
        "wheel_width_mm": 14.0,
        "wheel_mass_g": 28.0,
        "hub_offset_mm": 21.1,
        "surface_mu": 0.55,
    },
    "90mm_wide": {
        "wheel_diameter_mm": 90.0,
        "wheel_width_mm": 22.0,
        "wheel_mass_g": 52.0,
        "hub_offset_mm": 23.5,
        "surface_mu": 0.42,
    },
    "custom": {},
}

MECHANISM_PRESETS: dict[str, dict[str, Any]] = {
    "fork_and_54mm_gate": {
        "mechanism_mass_kg": 0.26,
        "mechanism_length_extra_in": 0.0,
        "mechanism_height_in": 8.2,
        "has_pickup": True,
        "gate_travel_mm": 54.0,
        "lift_max_force_n": 18.0,
        "intake_width_mm": 126.0,
        "mechanism_com_x_m": 0.032,
        "mechanism_com_y_m": 0.075,
    },
    "compliant_roller_scoop": {
        "mechanism_mass_kg": 0.32,
        "mechanism_length_extra_in": 0.0,
        "mechanism_height_in": 6.5,
        "has_pickup": True,
        "gate_travel_mm": 0.0,
        "lift_max_force_n": 20.0,
        "intake_width_mm": 152.0,
        "mechanism_com_x_m": 0.038,
        "mechanism_com_y_m": 0.060,
    },
    "beveled_wedge_roller_scoop": {
        "mechanism_mass_kg": 0.34,
        "mechanism_length_extra_in": 0.0,
        "mechanism_height_in": 6.4,
        "has_pickup": True,
        "gate_travel_mm": 54.0,
        "lift_max_force_n": 20.0,
        "intake_width_mm": 152.0,
        "mechanism_com_x_m": 0.040,
        "mechanism_com_y_m": 0.055,
    },
    "bore_mandrel_fork": {
        "mechanism_mass_kg": 0.28,
        "mechanism_length_extra_in": 0.0,
        "mechanism_height_in": 8.2,
        "has_pickup": True,
        "gate_travel_mm": 54.0,
        "lift_max_force_n": 19.0,
        "intake_width_mm": 126.0,
        "mechanism_com_x_m": 0.034,
        "mechanism_com_y_m": 0.072,
    },
    "none_race_only": {
        "mechanism_mass_kg": 0.0,
        "mechanism_length_extra_in": 0.0,
        "mechanism_height_in": 3.5,
        "has_pickup": False,
        "gate_travel_mm": 0.0,
        "lift_max_force_n": 0.0,
        "intake_width_mm": 0.0,
        "mechanism_com_x_m": 0.0,
        "mechanism_com_y_m": 0.0,
    },
}

SENSOR_PRESETS: dict[str, dict[str, Any]] = {
    "tof_5ray_plus_cam": {
        "sensor_mass_kg": 0.09,
        "tof_ray_count": 5,
        "has_camera": True,
        "has_reflectance": True,
        "sensor_height_in": 4.5,
    },
    "tof_9ray_wide_plus_cam": {
        "sensor_mass_kg": 0.13,
        "tof_ray_count": 9,
        "has_camera": True,
        "has_reflectance": True,
        "sensor_height_in": 4.8,
    },
    "reflectance_and_cam_only": {
        "sensor_mass_kg": 0.06,
        "tof_ray_count": 0,
        "has_camera": True,
        "has_reflectance": True,
        "sensor_height_in": 4.2,
    },
}

PRESET_MAP: dict[str, dict[str, dict[str, Any]]] = {
    "chassis_id": CHASSIS_PRESETS,
    "motor_id": MOTOR_PRESETS,
    "wheel_id": WHEEL_PRESETS,
    "mechanism_id": MECHANISM_PRESETS,
    "sensor_suite_id": SENSOR_PRESETS,
}

STRING_FIELDS: frozenset[str] = frozenset({
    "chassis_id",
    "chassis_shape",
    "motor_id",
    "wheel_id",
    "mechanism_id",
    "sensor_suite_id",
})

BOOL_FIELDS: frozenset[str] = frozenset({
    "has_pickup",
    "has_camera",
    "has_reflectance",
})

INT_FIELDS: frozenset[str] = frozenset({
    "motor_output_cpr",
    "tof_ray_count",
})

FLOAT_FIELDS: frozenset[str] = frozenset({
    "chassis_width_in",
    "chassis_length_in",
    "deck_height_mm",
    "chassis_mass_kg",
    "electronics_mass_kg",
    "motor_voltage_v",
    "source_voltage_v",
    "source_resistance_ohm",
    "driver_current_limit_a",
    "motor_no_load_rpm",
    "motor_stall_kg_cm",
    "motor_stall_a",
    "motor_no_load_a",
    "motor_mass_g",
    "motor_gear_ratio",
    "motor_d_mm",
    "motor_l_mm",
    "motor_shaft_d_mm",
    "motor_shaft_l_mm",
    "wheel_diameter_mm",
    "wheel_width_mm",
    "wheel_mass_g",
    "track_mm",
    "hub_offset_mm",
    "surface_mu",
    "driven_weight_fraction",
    "rolling_resistance_coeff",
    "mechanism_mass_kg",
    "mechanism_length_extra_in",
    "mechanism_height_in",
    "gate_travel_mm",
    "lift_max_force_n",
    "intake_width_mm",
    "mechanism_com_x_m",
    "mechanism_com_y_m",
    "sensor_mass_kg",
    "sensor_height_in",
    "uturn_radius_in",
    "k_rpm_per_duty_l",
    "k_rpm_per_duty_r",
    "deadband_duty_l",
    "deadband_duty_r",
    "tau_s_l",
    "tau_s_r",
})

FLOAT_VALIDATION_RULES: tuple[tuple[str, str, float, float], ...] = (
    ("chassis_width_in", "range", 2.0, 24.0),
    ("chassis_length_in", "range", 2.0, 24.0),
    ("deck_height_mm", "range", 5.0, 150.0),
    ("chassis_mass_kg", "pos", 0.0, 25.0),
    ("electronics_mass_kg", "nonneg", 0.0, 10.0),
    ("motor_voltage_v", "pos", 0.0, 48.0),
    ("source_voltage_v", "pos", 0.0, 48.0),
    ("source_resistance_ohm", "nonneg", 0.0, 20.0),
    ("driver_current_limit_a", "pos", 0.0, 50.0),
    ("motor_no_load_rpm", "pos", 0.0, 5000.0),
    ("motor_stall_kg_cm", "pos", 0.0, 500.0),
    ("motor_stall_a", "pos", 0.0, 100.0),
    ("motor_mass_g", "pos", 0.0, 2000.0),
    ("motor_gear_ratio", "pos", 0.0, 1000.0),
    ("motor_d_mm", "pos", 0.0, 150.0),
    ("motor_l_mm", "pos", 0.0, 250.0),
    ("motor_shaft_d_mm", "pos", 0.0, 40.0),
    ("motor_shaft_l_mm", "pos", 0.0, 80.0),
    ("wheel_diameter_mm", "range", 10.0, 250.0),
    ("wheel_width_mm", "range", 2.0, 80.0),
    ("wheel_mass_g", "pos", 0.0, 1000.0),
    ("track_mm", "range", 40.0, 500.0),
    ("hub_offset_mm", "nonneg", 0.0, 100.0),
    ("surface_mu", "range", 0.01, 2.5),
    ("driven_weight_fraction", "range", 0.1, 1.0),
    ("rolling_resistance_coeff", "nonneg", 0.0, 0.5),
    ("mechanism_mass_kg", "nonneg", 0.0, 10.0),
    ("mechanism_length_extra_in", "range", -4.0, 12.0),
    ("mechanism_height_in", "pos", 0.0, 24.0),
    ("gate_travel_mm", "nonneg", 0.0, 200.0),
    ("lift_max_force_n", "nonneg", 0.0, 200.0),
    ("intake_width_mm", "nonneg", 0.0, 300.0),
    ("mechanism_com_x_m", "range", -0.5, 0.5),
    ("mechanism_com_y_m", "range", -0.2, 0.5),
    ("sensor_mass_kg", "nonneg", 0.0, 5.0),
    ("sensor_height_in", "pos", 0.0, 24.0),
    ("uturn_radius_in", "pos", 0.0, 48.0),
    ("k_rpm_per_duty_l", "nonneg", 0.0, 5000.0),
    ("k_rpm_per_duty_r", "nonneg", 0.0, 5000.0),
    ("deadband_duty_l", "range", -0.5, 0.95),
    ("deadband_duty_r", "range", -0.5, 0.95),
    ("tau_s_l", "nonneg", 0.0, 10.0),
    ("tau_s_r", "nonneg", 0.0, 10.0),
)


class ValidationError(ValueError):
    """Raised when input config, world, or CLI options fail strict validation."""


def _reject_non_finite_json(token: str) -> Any:
    raise ValidationError(f"Non-finite JSON constant {token!r} is not permitted")


def _is_finite_number(val: Any) -> bool:
    return not isinstance(val, bool) and isinstance(val, numbers.Real) and math.isfinite(float(val))


def _is_valid_int_value(val: Any) -> bool:
    if isinstance(val, bool):
        return False
    if isinstance(val, int):
        return True
    if isinstance(val, float):
        return math.isfinite(val) and abs(val - round(val)) < 1e-6
    return False


def _wrap_angle(angle_rad: float) -> float:
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))


def _clamp(val: float, lo: float, hi: float) -> float:
    return lo if val < lo else (hi if val > hi else val)


def _sign(val: float) -> float:
    if val > 0.0:
        return 1.0
    if val < 0.0:
        return -1.0
    return 0.0


def load_catalog(catalog_path: pathlib.Path) -> tuple[dict[str, Any], str]:
    if not catalog_path.is_file():
        raise ValidationError(f"Missing arena catalog JSON: {catalog_path.name}")
    raw_bytes = catalog_path.read_bytes()
    catalog_sha256 = hashlib.sha256(raw_bytes).hexdigest()
    try:
        data = json.loads(raw_bytes.decode("utf-8"), parse_constant=_reject_non_finite_json)
    except ValidationError:
        raise
    except Exception as exc:
        raise ValidationError(f"Invalid arena catalog JSON: {exc}") from exc
    if not isinstance(data, dict) or data.get("schema") != "arena-sim/catalog/1":
        raise ValidationError("Invalid arena catalog schema (expected 'arena-sim/catalog/1')")
    return data, catalog_sha256


def _default_robot_state(catalog: dict[str, Any]) -> dict[str, Any]:
    state: dict[str, Any] = {
        "chassis_id": "square_10in",
        "chassis_shape": "square",
        "chassis_width_in": 10.0,
        "chassis_length_in": 10.0,
        "deck_height_mm": 28.6,
        "chassis_mass_kg": 0.32,
        "electronics_mass_kg": 0.20,
        "motor_id": "pololu_4754_70to1",
        "motor_voltage_v": 12.0,
        "source_voltage_v": 12.0,
        "source_resistance_ohm": 0.25,
        "driver_current_limit_a": 5.5,
        "motor_no_load_rpm": 150.0,
        "motor_stall_kg_cm": 27.0,
        "motor_stall_a": 5.5,
        "motor_no_load_a": 0.2,
        "motor_mass_g": 205.0,
        "motor_gear_ratio": 70.0,
        "motor_d_mm": 37.0,
        "motor_l_mm": 70.0,
        "motor_shaft_d_mm": 6.0,
        "motor_shaft_l_mm": 16.0,
        "motor_output_cpr": 4480,
        "wheel_id": "80mm_rubber",
        "wheel_diameter_mm": 80.0,
        "wheel_width_mm": 13.5,
        "wheel_mass_g": 36.0,
        "track_mm": 190.0,
        "hub_offset_mm": 21.1,
        "surface_mu": 0.35,
        "driven_weight_fraction": 0.8,
        "rolling_resistance_coeff": 0.03,
        "mechanism_id": "fork_and_54mm_gate",
        "mechanism_mass_kg": 0.26,
        "mechanism_length_extra_in": 0.0,
        "mechanism_height_in": 8.2,
        "has_pickup": True,
        "gate_travel_mm": 54.0,
        "lift_max_force_n": 18.0,
        "intake_width_mm": 126.0,
        "mechanism_com_x_m": 0.032,
        "mechanism_com_y_m": 0.075,
        "sensor_suite_id": "tof_5ray_plus_cam",
        "sensor_mass_kg": 0.09,
        "tof_ray_count": 5,
        "has_camera": True,
        "has_reflectance": True,
        "sensor_height_in": 4.5,
        "uturn_radius_in": DEFAULT_UTURN_RADIUS_IN,
        "k_rpm_per_duty_l": 0.0,
        "k_rpm_per_duty_r": 0.0,
        "deadband_duty_l": 0.0,
        "deadband_duty_r": 0.0,
        "tau_s_l": 0.0,
        "tau_s_r": 0.0,
    }
    motor_pub = catalog.get("motor_published", {})
    if isinstance(motor_pub, dict) and motor_pub:
        rated_v = float(motor_pub.get("rated_v", 12.0))
        stall_a = float(motor_pub.get("stall_a", 5.5))
        state["motor_voltage_v"] = rated_v
        state["source_voltage_v"] = rated_v
        state["motor_no_load_rpm"] = float(motor_pub.get("no_load_rpm", 150.0))
        state["motor_stall_kg_cm"] = float(motor_pub.get("stall_kg_cm", 27.0))
        state["motor_stall_a"] = stall_a
        state["driver_current_limit_a"] = stall_a
        state["motor_no_load_a"] = float(motor_pub.get("no_load_ma", 200.0)) * 0.001
        state["motor_mass_g"] = float(motor_pub.get("mass_g", 205.0))
        state["motor_gear_ratio"] = float(motor_pub.get("gear_ratio", 70.0))
        state["motor_d_mm"] = float(motor_pub.get("gearbox_d_mm", 37.0))
        state["motor_l_mm"] = float(motor_pub.get("gearbox_l_mm", 70.0))
        state["motor_shaft_d_mm"] = float(motor_pub.get("shaft_d_mm", 6.0))
        state["motor_shaft_l_mm"] = float(motor_pub.get("shaft_l_mm", 16.0))
        state["motor_output_cpr"] = int(motor_pub.get("output_cpr", 4480))
    scoring = catalog.get("scoring", {})
    if isinstance(scoring, dict) and "uturn_radius_in" in scoring:
        state["uturn_radius_in"] = float(scoring["uturn_radius_in"])
    return state


def load_and_validate_robot_config(
    config_path: pathlib.Path,
    catalog: dict[str, Any],
    catalog_sha256: str,
) -> tuple[dict[str, Any], str]:
    """Parse and strictly validate a robot-config/1 JSON file matching RobotConfig.gd."""
    if not config_path.is_file():
        raise ValidationError(f"Robot config file does not exist: {config_path.name}")
    try:
        raw_text = config_path.read_text(encoding="utf-8")
        data = json.loads(raw_text, parse_constant=_reject_non_finite_json)
    except ValidationError:
        raise
    except Exception as exc:
        raise ValidationError(f"Invalid robot-config JSON: {exc}") from exc

    if not isinstance(data, dict):
        raise ValidationError("Config JSON root must be an object")
    if data.get("schema") != ROBOT_CONFIG_SCHEMA:
        raise ValidationError(
            f"Unexpected robot config schema {data.get('schema')!r} (expected {ROBOT_CONFIG_SCHEMA!r})"
        )
    if "catalog_sha256" in data and not isinstance(data["catalog_sha256"], str):
        raise ValidationError("Field 'catalog_sha256' must be a String")

    required_presets = ("chassis_id", "motor_id", "wheel_id", "mechanism_id", "sensor_suite_id")
    for req_key in required_presets:
        if req_key not in data:
            raise ValidationError(f"Missing required key {req_key!r}")

    candidate = _default_robot_state(catalog)
    patch = {k: v for k, v in data.items() if k not in ("schema", "catalog_sha256", "gates")}

    for k in patch:
        if k not in candidate:
            raise ValidationError(f"Unknown config field {k!r}")

    for preset_key in required_presets:
        val = patch[preset_key]
        if not isinstance(val, str):
            raise ValidationError(f"Field {preset_key!r} must be a String")
        presets = PRESET_MAP[preset_key]
        if val not in presets:
            raise ValidationError(f"Unknown {preset_key} {val!r}")
        candidate[preset_key] = val
        candidate.update(presets[val])

    for k, val in patch.items():
        if k in PRESET_MAP:
            continue
        if k in STRING_FIELDS:
            if not isinstance(val, str):
                raise ValidationError(f"Field {k!r} must be a String")
            candidate[k] = val
        elif k in BOOL_FIELDS:
            if not isinstance(val, bool):
                raise ValidationError(f"Field {k!r} must be a bool")
            candidate[k] = val
        elif k in INT_FIELDS:
            if not _is_valid_int_value(val):
                raise ValidationError(f"Field {k!r} must be a finite integer")
            candidate[k] = int(round(float(val)))
        elif k in FLOAT_FIELDS:
            if not _is_finite_number(val):
                raise ValidationError(f"Field {k!r} must be a finite number")
            candidate[k] = float(val)
        else:
            raise ValidationError(f"Unsupported field {k!r}")

    _validate_robot_state(candidate)

    canonical_dict = dict(candidate)
    asym_keys = (
        "k_rpm_per_duty_l",
        "k_rpm_per_duty_r",
        "deadband_duty_l",
        "deadband_duty_r",
        "tau_s_l",
        "tau_s_r",
    )
    if not any(abs(float(canonical_dict.get(k, 0.0))) > 1e-6 for k in asym_keys):
        for k in asym_keys:
            canonical_dict.pop(k, None)
    canonical_dict["schema"] = ROBOT_CONFIG_SCHEMA
    canonical_dict["catalog_sha256"] = catalog_sha256
    canonical_json = json.dumps(canonical_dict, separators=(",", ":"), sort_keys=True, ensure_ascii=True)
    robot_config_sha256 = hashlib.sha256(canonical_json.encode("utf-8")).hexdigest()
    return canonical_dict, robot_config_sha256


def _validate_robot_state(s: dict[str, Any]) -> None:
    for fk in FLOAT_FIELDS:
        if not _is_finite_number(s.get(fk)):
            raise ValidationError(f"Non-finite field {fk!r}")
    for preset_key, presets in PRESET_MAP.items():
        if str(s.get(preset_key, "")) not in presets:
            raise ValidationError(f"Unknown {preset_key} {s.get(preset_key)!r}")
    if s.get("chassis_shape") not in ("square", "round"):
        raise ValidationError(f"Invalid chassis_shape {s.get('chassis_shape')!r}")

    for field, kind, lo, hi in FLOAT_VALIDATION_RULES:
        val = float(s[field])
        if kind == "pos":
            if not math.isfinite(val) or val <= 0.0 or val > hi:
                raise ValidationError(f"Field {field!r} must be in (0, {hi}] (got {val})")
        elif kind == "nonneg":
            if not math.isfinite(val) or val < 0.0 or val > hi:
                raise ValidationError(f"Field {field!r} must be in [0, {hi}] (got {val})")
        else:
            if not math.isfinite(val) or val < lo or val > hi:
                raise ValidationError(f"Field {field!r} must be in [{lo}, {hi}] (got {val})")

    max_noload_a = float(s["motor_stall_a"]) - 1e-4
    noload_a = float(s["motor_no_load_a"])
    if not math.isfinite(noload_a) or noload_a < 0.0 or noload_a > max_noload_a:
        raise ValidationError(
            f"Field 'motor_no_load_a' must be in [0, {max_noload_a}] (got {noload_a})"
        )

    cpr = int(s["motor_output_cpr"])
    if cpr <= 0:
        raise ValidationError(f"Field 'motor_output_cpr' must be > 0 (got {cpr})")
    rays = int(s["tof_ray_count"])
    if rays < 0 or rays > 64:
        raise ValidationError(f"Field 'tof_ray_count' must be in 0..64 (got {rays})")


def evaluate_robot_gates(cfg: dict[str, Any]) -> dict[str, Any]:
    """Mirror RobotConfig.evaluate_gates() and to_mujoco_params()."""
    motors_kg = 2.0 * (float(cfg["motor_mass_g"]) * 0.001)
    wheels_kg = 2.0 * (float(cfg["wheel_mass_g"]) * 0.001)
    total_mass = (
        float(cfg["chassis_mass_kg"])
        + float(cfg["electronics_mass_kg"])
        + motors_kg
        + wheels_kg
        + float(cfg["mechanism_mass_kg"])
        + float(cfg["sensor_mass_kg"])
    )
    wheel_radius_m = 0.5 * float(cfg["wheel_diameter_mm"]) * 0.001
    track_m = float(cfg["track_mm"]) * 0.001
    half_track_m = 0.5 * track_m
    deck_h_m = float(cfg["deck_height_mm"]) * 0.001

    wx = (
        float(cfg["mechanism_mass_kg"]) * float(cfg["mechanism_com_x_m"])
        + float(cfg["electronics_mass_kg"]) * (-0.025)
        + float(cfg["sensor_mass_kg"]) * 0.065
    )
    wy = (
        float(cfg["chassis_mass_kg"]) * (deck_h_m + 0.008)
        + float(cfg["electronics_mass_kg"]) * (deck_h_m + 0.024)
        + motors_kg * (wheel_radius_m + 0.007)
        + wheels_kg * wheel_radius_m
        + float(cfg["mechanism_mass_kg"]) * (deck_h_m + float(cfg["mechanism_com_y_m"]))
        + float(cfg["sensor_mass_kg"]) * (deck_h_m + 0.055)
    )
    inv_m = 1.0 / max(1e-6, total_mass)
    com_x_m = wx * inv_m
    com_y_m = wy * inv_m

    overall_width_in = max(
        float(cfg["chassis_width_in"]),
        (float(cfg["track_mm"]) + float(cfg["wheel_width_mm"])) * 0.001 * M_TO_IN,
    )
    overall_length_in = float(cfg["chassis_length_in"]) + float(cfg["mechanism_length_extra_in"])
    overall_height_in = (
        max(float(cfg["mechanism_height_in"]), float(cfg["sensor_height_in"]))
        + (float(cfg["deck_height_mm"]) - 28.6) * 0.001 * M_TO_IN
    )
    sizing_box_pass = (
        overall_width_in <= SIZING_BOX_LIMIT_IN + 1e-6
        and overall_length_in <= SIZING_BOX_LIMIT_IN + 1e-6
        and overall_height_in <= SIZING_BOX_LIMIT_IN + 1e-6
    )

    motor_gap_mm = float(cfg["track_mm"]) - 2.0 * float(cfg["hub_offset_mm"]) - 2.0 * float(cfg["motor_l_mm"])
    motor_gap_pass = motor_gap_mm >= MOTOR_GAP_MIN_MM - 1e-6

    no_load_omega = float(cfg["motor_no_load_rpm"]) * math.tau / 60.0
    voltage_ratio = float(cfg["source_voltage_v"]) / max(1e-6, float(cfg["motor_voltage_v"]))
    max_wheel_speed_m_s = no_load_omega * wheel_radius_m * voltage_ratio

    width_m = float(cfg["chassis_width_in"]) * IN_TO_M
    length_m = float(cfg["chassis_length_in"]) * IN_TO_M
    body_mass = max(1e-4, total_mass - motors_kg - wheels_kg)
    if cfg["chassis_shape"] == "round":
        body_inertia = (1.0 / 8.0) * body_mass * width_m * width_m
    else:
        body_inertia = (1.0 / 12.0) * body_mass * (width_m * width_m + length_m * length_m)
    wheel_and_motor_inertia = 2.0 * ((float(cfg["motor_mass_g"]) + float(cfg["wheel_mass_g"])) * 0.001) * half_track_m * half_track_m
    yaw_inertia_kg_m2 = max(1e-4, body_inertia + wheel_and_motor_inertia)

    return {
        "total_mass_kg": total_mass,
        "com_x_m": com_x_m,
        "com_height_m": com_y_m,
        "overall_width_in": overall_width_in,
        "overall_length_in": overall_length_in,
        "overall_height_in": overall_height_in,
        "sizing_box_pass": sizing_box_pass,
        "motor_gap_mm": motor_gap_mm,
        "motor_gap_pass": motor_gap_pass,
        "max_wheel_speed_m_s": max_wheel_speed_m_s,
        "yaw_inertia_kg_m2": yaw_inertia_kg_m2,
        "wheel_radius_m": wheel_radius_m,
        "half_track_m": half_track_m,
    }


def _motor_output_torque(current_a: float, omega_rad_s: float, kt: float, no_load_a: float) -> float:
    tau_em = kt * current_a
    tau_nl = kt * no_load_a
    speed_blend = math.tanh(omega_rad_s / 0.5)
    tau_after_kinetic = tau_em - tau_nl * speed_blend
    static_cap = tau_nl * (1.0 - abs(speed_blend))
    if abs(tau_after_kinetic) <= static_cap:
        return 0.0
    return tau_after_kinetic - _sign(tau_after_kinetic) * static_cap


def _wheel_forces_cached(
    v_cmd_norm: float,
    w_cmd_norm: float,
    current_v_m_s: float,
    current_w_rad_s: float,
    dyn: tuple[float, ...],
) -> tuple[float, float]:
    (
        wheel_radius_m,
        half_track_m,
        rated_v,
        source_v,
        r_source,
        limit_a,
        stall_a,
        no_load_a,
        ideal_omega,
        kt,
        traction_cap_n,
    ) = dyn
    omega_l = (current_v_m_s - half_track_m * current_w_rad_s) / wheel_radius_m
    omega_r = (current_v_m_s + half_track_m * current_w_rad_s) / wheel_radius_m

    v_norm = _clamp(v_cmd_norm, -1.0, 1.0)
    w_norm = _clamp(w_cmd_norm, -1.0, 1.0)
    duty_l = _clamp(v_norm - w_norm, -1.0, 1.0)
    duty_r = _clamp(v_norm + w_norm, -1.0, 1.0)

    bus_v = source_v
    i_l = 0.0
    i_r = 0.0
    for _ in range(6):
        i_l = _clamp(stall_a * (duty_l * bus_v / rated_v - omega_l / ideal_omega), -limit_a, limit_a)
        i_r = _clamp(stall_a * (duty_r * bus_v / rated_v - omega_r / ideal_omega), -limit_a, limit_a)
        supply_a = max(0.0, duty_l * i_l) + max(0.0, duty_r * i_r)
        bus_v = max(0.0, source_v - r_source * supply_a)

    i_l = _clamp(stall_a * (duty_l * bus_v / rated_v - omega_l / ideal_omega), -limit_a, limit_a)
    i_r = _clamp(stall_a * (duty_r * bus_v / rated_v - omega_r / ideal_omega), -limit_a, limit_a)

    torque_l = _motor_output_torque(i_l, omega_l, kt, no_load_a)
    torque_r = _motor_output_torque(i_r, omega_r, kt, no_load_a)

    raw_force_l = torque_l / wheel_radius_m
    raw_force_r = torque_r / wheel_radius_m
    left_force_n = _clamp(raw_force_l, -traction_cap_n, traction_cap_n)
    right_force_n = _clamp(raw_force_r, -traction_cap_n, traction_cap_n)

    forward_force_n = left_force_n + right_force_n
    yaw_torque_nm = half_track_m * (right_force_n - left_force_n)
    return forward_force_n, yaw_torque_nm


def _build_dyn_cache(
    cfg: dict[str, Any],
    surface_mu: float,
    torque_scale: float = 1.0,
    mass_kg: float | None = None,
) -> tuple[float, ...]:
    wheel_radius_m = 0.5 * float(cfg["wheel_diameter_mm"]) * 0.001
    half_track_m = 0.5 * float(cfg["track_mm"]) * 0.001
    eff_mass = mass_kg if mass_kg is not None else evaluate_robot_gates(cfg)["total_mass_kg"]

    rated_v = max(1e-6, float(cfg["motor_voltage_v"]))
    source_v = max(0.0, float(cfg["source_voltage_v"]))
    r_source = max(0.0, float(cfg["source_resistance_ohm"]))
    limit_a = max(1e-6, float(cfg["driver_current_limit_a"]))
    no_load_omega = max(1e-6, float(cfg["motor_no_load_rpm"]) * math.tau / 60.0)
    stall_a = max(1e-6, float(cfg["motor_stall_a"]))
    no_load_a = _clamp(float(cfg["motor_no_load_a"]), 0.0, stall_a - 1e-6)
    stall_torque_nm = max(0.0, float(cfg["motor_stall_kg_cm"]) * 0.0980665 * torque_scale)

    ideal_omega = no_load_omega / max(1e-6, 1.0 - no_load_a / stall_a)
    kt = stall_torque_nm / max(1e-6, stall_a - no_load_a)
    traction_cap_n = max(0.0, surface_mu) * 0.5 * float(cfg["driven_weight_fraction"]) * eff_mass * G_MPS2
    return (
        wheel_radius_m,
        half_track_m,
        rated_v,
        source_v,
        r_source,
        limit_a,
        stall_a,
        no_load_a,
        ideal_omega,
        kt,
        traction_cap_n,
    )


def wheel_commands_to_forces(
    cfg: dict[str, Any],
    v_cmd_norm: float,
    w_cmd_norm: float,
    current_v_m_s: float,
    current_w_rad_s: float,
    surface_mu: float,
    torque_scale: float = 1.0,
    mass_kg: float | None = None,
) -> tuple[float, float]:
    """Compute (forward_force_n, yaw_torque_nm) matching RobotDynamics.gd."""
    dyn = _build_dyn_cache(cfg, surface_mu, torque_scale=torque_scale, mass_kg=mass_kg)
    return _wheel_forces_cached(v_cmd_norm, w_cmd_norm, current_v_m_s, current_w_rad_s, dyn)


# ---------------------------------------------------------------------------
# Pure-Python 2D Geometry, Routes, World Layout & Domain-Randomized Simulator
# ---------------------------------------------------------------------------

def _axis_rect(x0: float, y0: float, x1: float, y1: float) -> list[tuple[float, float]]:
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


def _rect_footprint(cx: float, cy: float, yaw: float, length: float, width: float) -> list[tuple[float, float]]:
    c = math.cos(yaw)
    s = math.sin(yaw)
    hl = 0.5 * length
    hw = 0.5 * width
    return [
        (cx + c * hl - s * hw, cy + s * hl + c * hw),
        (cx - c * hl - s * hw, cy - s * hl + c * hw),
        (cx - c * hl + s * hw, cy - s * hl - c * hw),
        (cx + c * hl + s * hw, cy + s * hl - c * hw),
    ]


def _round_footprint(cx: float, cy: float, radius: float, sides: int = 16) -> list[tuple[float, float]]:
    r = radius / math.cos(math.pi / sides)
    return [
        (cx + r * math.cos(math.tau * k / sides), cy + r * math.sin(math.tau * k / sides))
        for k in range(sides)
    ]


def _poly_aabb(poly: list[tuple[float, float]]) -> tuple[float, float, float, float]:
    xs = [p[0] for p in poly]
    ys = [p[1] for p in poly]
    return min(xs), min(ys), max(xs), max(ys)


def _poly_axes(poly: list[tuple[float, float]]) -> list[tuple[float, float]]:
    axes: list[tuple[float, float]] = []
    n = len(poly)
    for i in range(n):
        x0, y0 = poly[i]
        x1, y1 = poly[(i + 1) % n]
        dx, dy = x1 - x0, y1 - y0
        ln = math.hypot(dx, dy)
        if ln > 1e-12:
            axes.append((-dy / ln, dx / ln))
    return axes


def _sat_overlaps(
    poly_a: list[tuple[float, float]],
    aabb_a: tuple[float, float, float, float],
    axes_a: list[tuple[float, float]],
    poly_b: list[tuple[float, float]],
    aabb_b: tuple[float, float, float, float],
    axes_b: list[tuple[float, float]],
) -> bool:
    if aabb_a[2] < aabb_b[0] or aabb_b[2] < aabb_a[0] or aabb_a[3] < aabb_b[1] or aabb_b[3] < aabb_a[1]:
        return False
    for axes in (axes_a, axes_b):
        for ax, ay in axes:
            a0 = a1 = poly_a[0][0] * ax + poly_a[0][1] * ay
            for px, py in poly_a[1:]:
                proj = px * ax + py * ay
                if proj < a0:
                    a0 = proj
                elif proj > a1:
                    a1 = proj
            b0 = b1 = poly_b[0][0] * ax + poly_b[0][1] * ay
            for px, py in poly_b[1:]:
                proj = px * ax + py * ay
                if proj < b0:
                    b0 = proj
                elif proj > b1:
                    b1 = proj
            if b0 > a1 or a0 > b1:
                return False
    return True


def _point_in_convex(px: float, py: float, poly: list[tuple[float, float]]) -> bool:
    sign = 0
    n = len(poly)
    for i in range(n):
        x0, y0 = poly[i]
        x1, y1 = poly[(i + 1) % n]
        c = (x1 - x0) * (py - y0) - (y1 - y0) * (px - x0)
        if abs(c) > 1e-12:
            s = 1 if c > 0.0 else -1
            if sign != 0 and s != sign:
                return False
            sign = s
    return True


def _overlap_fraction(poly: list[tuple[float, float]], box: tuple[float, float, float, float]) -> float:
    def _area(pts: list[tuple[float, float]]) -> float:
        acc = 0.0
        n = len(pts)
        for i in range(n):
            px0, py0 = pts[i - 1]
            px1, py1 = pts[i]
            acc += px0 * py1 - px1 * py0
        return abs(acc) * 0.5

    total = _area(poly)
    if total <= 1e-9:
        return 0.0
    x0, y0, x1, y1 = box
    pts = list(poly)
    for axis, bound, keep_below in ((0, x0, False), (0, x1, True), (1, y0, False), (1, y1, True)):
        if not pts:
            break
        clipped: list[tuple[float, float]] = []
        n = len(pts)
        for i in range(n):
            cur = pts[i]
            prev = pts[i - 1]
            cur_v = cur[axis]
            prev_v = prev[axis]
            cur_in = (cur_v <= bound) if keep_below else (cur_v >= bound)
            prev_in = (prev_v <= bound) if keep_below else (prev_v >= bound)
            if cur_in:
                if not prev_in:
                    denom = cur_v - prev_v
                    t = 0.0 if abs(denom) < 1e-12 else (bound - prev_v) / denom
                    clipped.append((prev[0] + t * (cur[0] - prev[0]), prev[1] + t * (cur[1] - prev[1])))
                clipped.append(cur)
            elif prev_in:
                denom = cur_v - prev_v
                t = 0.0 if abs(denom) < 1e-12 else (bound - prev_v) / denom
                clipped.append((prev[0] + t * (cur[0] - prev[0]), prev[1] + t * (cur[1] - prev[1])))
        pts = clipped
    if len(pts) < 3:
        return 0.0
    return _area(pts) / total


class RoutePath:
    def __init__(self, pts: list[tuple[float, float]]) -> None:
        self.pts = pts
        self.s: list[float] = [0.0]
        for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
            self.s.append(self.s[-1] + math.hypot(x1 - x0, y1 - y0))
        self.length = self.s[-1] if self.s else 0.0

    def nearest(self, x: float, y: float, start_idx: int, window: int = 60) -> int:
        if not self.pts:
            return 0
        best = min(max(0, start_idx), len(self.pts) - 1)
        best_d = math.inf
        end_idx = min(len(self.pts), best + window)
        for i in range(best, end_idx):
            dx = self.pts[i][0] - x
            dy = self.pts[i][1] - y
            d = dx * dx + dy * dy
            if d < best_d:
                best_d = d
                best = i
        return best

    def at(self, dist: float) -> tuple[float, float]:
        if not self.pts:
            return (0.0, 0.0)
        if dist <= 0.0:
            return self.pts[0]
        if dist >= self.length:
            return self.pts[-1]
        lo = 0
        hi = len(self.s) - 1
        while hi - lo > 1:
            mid = (lo + hi) // 2
            if self.s[mid] <= dist:
                lo = mid
            else:
                hi = mid
        denom = max(1e-9, self.s[hi] - self.s[lo])
        t = (dist - self.s[lo]) / denom
        return (
            self.pts[lo][0] + t * (self.pts[hi][0] - self.pts[lo][0]),
            self.pts[lo][1] + t * (self.pts[hi][1] - self.pts[lo][1]),
        )


def _line_pts(p0: tuple[float, float], p1: tuple[float, float]) -> list[tuple[float, float]]:
    n = max(1, int(math.hypot(p1[0] - p0[0], p1[1] - p0[1]) / ROUTE_STEP))
    return [
        (p0[0] + (p1[0] - p0[0]) * k / n, p0[1] + (p1[1] - p0[1]) * k / n)
        for k in range(1, n + 1)
    ]


def _polyline(waypoints: list[tuple[float, float]]) -> list[tuple[float, float]]:
    out: list[tuple[float, float]] = []
    for a, b in zip(waypoints, waypoints[1:]):
        out.extend(_line_pts(a, b))
    return out


def _arc_pts(center: tuple[float, float], a0: float, a1: float) -> list[tuple[float, float]]:
    n = max(2, int(abs(a1 - a0) * R_TURN / ROUTE_STEP))
    return [
        (
            center[0] + R_TURN * math.cos(a0 + (a1 - a0) * k / n),
            center[1] + R_TURN * math.sin(a0 + (a1 - a0) * k / n),
        )
        for k in range(1, n + 1)
    ]


def _cosine_blend(t: float) -> float:
    u = _clamp(t, 0.0, 1.0)
    return 0.5 * (1.0 - math.cos(math.pi * u))


def _free_center_intervals(
    band: tuple[float, float],
    poly: list[tuple[float, float]],
    robot_w: float,
    margin: float,
) -> list[tuple[float, float]]:
    oy0 = min(p[1] for p in poly)
    oy1 = max(p[1] for p in poly)
    half = 0.5 * robot_w + margin
    lo = band[0] + half
    hi = band[1] - half
    out: list[tuple[float, float]] = []
    if oy0 - half >= lo:
        out.append((lo, min(hi, oy0 - half)))
    if oy1 + half <= hi:
        out.append((max(lo, oy1 + half), hi))
    return [iv for iv in out if iv[0] <= iv[1]]


def _pick_lane_y(
    band: tuple[float, float],
    poly: list[tuple[float, float]],
    default_y: float,
    robot_w: float,
    margin: float,
) -> float:
    ivs = _free_center_intervals(band, poly, robot_w, margin)
    best_y = default_y
    best_dist = math.inf
    for lo, hi in ivs:
        y = _clamp(default_y, lo, hi)
        d = abs(y - default_y)
        if d < best_dist:
            best_dist = d
            best_y = y
    return best_y


def _profile_straight(
    x0: float,
    x1: float,
    y_start: float,
    spans: list[dict[str, float]],
    y_end: float,
    blend_in: float = 8.0,
    min_blend_in: float = 2.0,
) -> list[tuple[float, float]]:
    sign = 1.0 if x1 > x0 else -1.0
    total = abs(x1 - x0)
    n = max(1, int(round(total / ROUTE_STEP)))
    if not spans:
        return [(x0 + sign * (total * k / n), y_start) for k in range(1, n + 1)]

    items = []
    for sp in spans:
        d_near = _clamp((sp["x_near"] - x0) * sign, 0.0, total)
        d_far = _clamp((sp["x_far"] - x0) * sign, d_near, total)
        items.append((d_near, d_far, sp["y"]))
    items.sort(key=lambda item: item[0])

    pieces: list[tuple[float, float, float, float]] = []
    prev_d = 0.0
    prev_y = y_start
    for near, far, target_y in items:
        if near - prev_d < min_blend_in:
            if far > prev_d:
                pieces.append((prev_d, far, prev_y, target_y))
            prev_d = far
            prev_y = target_y
            continue
        bl = min(blend_in, near - prev_d)
        bl_start = near - bl
        if bl_start > prev_d:
            pieces.append((prev_d, bl_start, prev_y, prev_y))
        if near > bl_start:
            pieces.append((bl_start, near, prev_y, target_y))
        if far > near:
            pieces.append((near, far, target_y, target_y))
        prev_d = far
        prev_y = target_y

    if total > prev_d:
        pieces.append((prev_d, total, prev_y, y_end))
    if not pieces:
        pieces.append((0.0, total, y_start, y_end))

    pts: list[tuple[float, float]] = []
    for k in range(1, n + 1):
        d = total * k / n
        y_val = y_end
        for p0, p1, ya, yb in pieces:
            if d >= p0 - 1e-9 and d <= p1 + 1e-9:
                span = max(1e-9, p1 - p0)
                y_val = ya + (yb - ya) * _cosine_blend((d - p0) / span)
                break
        pts.append((x0 + sign * d, y_val))

    exit_n = max(1, int(round(blend_in / ROUTE_STEP)))
    if len(pts) > exit_n:
        anchor_y = pts[len(pts) - exit_n - 1][1]
        for j in range(exit_n):
            idx = len(pts) - exit_n + j
            t = (j + 1) / exit_n
            pts[idx] = (pts[idx][0], anchor_y + (y_end - anchor_y) * _cosine_blend(t))
    return pts


def _center_range(
    qrect: tuple[float, float, float, float],
    side: str,
    lane: str,
    length_in: float,
    width_in: float,
    yaw_rad: float,
) -> tuple[float, float, float, float] | None:
    x0, y0, x1, y1 = qrect
    c = abs(math.cos(yaw_rad))
    s = abs(math.sin(yaw_rad))
    hx = c * 0.5 * length_in + s * 0.5 * width_in
    hy = s * 0.5 * length_in + c * 0.5 * width_in
    mid = 0.5 * (y0 + y1)
    near_wall_low = side == "low"
    if lane == "outer":
        band = (y0, mid) if near_wall_low else (mid, y1)
    else:
        band = (mid, y1) if near_wall_low else (y0, mid)
    cx0, cx1 = x0 + hx, x1 - hx
    cy0, cy1 = max(band[0], y0 + hy), min(band[1], y1 - hy)
    if cx0 > cx1 + 1e-9 or cy0 > cy1 + 1e-9:
        return None
    return (min(cx0, cx1), max(cx0, cx1), min(cy0, cy1), max(cy0, cy1))


def _ray_cast_aabb_normal(
    ox: float,
    oy: float,
    ux: float,
    uy: float,
    aabb: tuple[float, float, float, float],
    max_range: float,
) -> tuple[float, float, float] | None:
    ax0, ay0, ax1, ay1 = aabb
    ux_small = abs(ux) < 1e-12
    uy_small = abs(uy) < 1e-12
    tx_min = -math.inf
    tx_max = math.inf
    nx_enter = 0.0
    nx_exit = 0.0
    if ux_small:
        if ox < ax0 or ox > ax1:
            return None
    else:
        inv_x = 1.0 / ux
        t1 = (ax0 - ox) * inv_x
        t2 = (ax1 - ox) * inv_x
        if t1 <= t2:
            tx_min, tx_max, nx_enter, nx_exit = t1, t2, -1.0, 1.0
        else:
            tx_min, tx_max, nx_enter, nx_exit = t2, t1, 1.0, -1.0

    ty_min = -math.inf
    ty_max = math.inf
    ny_enter = 0.0
    ny_exit = 0.0
    if uy_small:
        if oy < ay0 or oy > ay1:
            return None
    else:
        inv_y = 1.0 / uy
        t1y = (ay0 - oy) * inv_y
        t2y = (ay1 - oy) * inv_y
        if t1y <= t2y:
            ty_min, ty_max, ny_enter, ny_exit = t1y, t2y, -1.0, 1.0
        else:
            ty_min, ty_max, ny_enter, ny_exit = t2y, t1y, 1.0, -1.0

    t_enter = tx_min if tx_min > ty_min else ty_min
    t_exit = tx_max if tx_max < ty_max else ty_max
    if t_exit < 0.0 or t_enter > t_exit:
        return None
    t_hit = t_enter if t_enter >= 0.0 else t_exit
    if t_hit < 0.0 or t_hit > max_range:
        return None
    if t_enter >= 0.0:
        if tx_min >= ty_min:
            return (t_hit, nx_enter, 0.0)
        return (t_hit, 0.0, ny_enter)
    if tx_max <= ty_max:
        return (t_hit, -nx_exit, 0.0)
    return (t_hit, 0.0, -ny_exit)


def _ray_cast_poly_dist(
    ox: float,
    oy: float,
    ux: float,
    uy: float,
    poly: list[tuple[float, float]],
    aabb: tuple[float, float, float, float],
    max_range: float,
) -> float | None:
    if _ray_cast_aabb_normal(ox, oy, ux, uy, aabb, max_range) is None:
        return None
    best = math.inf
    n = len(poly)
    for i in range(n):
        ax, ay = poly[i]
        bx, by = poly[(i + 1) % n]
        ex = bx - ax
        ey = by - ay
        den = ux * ey - uy * ex
        if abs(den) < 1e-12:
            continue
        inv_den = 1.0 / den
        dx0 = ax - ox
        dy0 = ay - oy
        t = (dx0 * ey - dy0 * ex) * inv_den
        if t < 0.0 or t > max_range or t >= best:
            continue
        u_seg = (dx0 * uy - dy0 * ux) * inv_den
        if 0.0 <= u_seg <= 1.0:
            best = t
    return None if math.isinf(best) else best


def _ray_cast_phys_min_dist(
    ox: float,
    oy: float,
    ux: float,
    uy: float,
    phys_aabbs: list[tuple[float, float, float, float]],
    phys_rot_polys: list[tuple[list[tuple[float, float]], tuple[float, float, float, float]]],
    max_range: float,
) -> float | None:
    best = math.inf
    limit = max_range
    for aabb in phys_aabbs:
        hit = _ray_cast_aabb_normal(ox, oy, ux, uy, aabb, limit)
        if hit is not None and hit[0] < best:
            best = hit[0]
            limit = best
    for poly, aabb in phys_rot_polys:
        d = _ray_cast_poly_dist(ox, oy, ux, uy, poly, aabb, limit)
        if d is not None and d < best:
            best = d
            limit = best
    return None if math.isinf(best) else best


def _ray_cast_nominal_aabbs(
    ox: float,
    oy: float,
    ux: float,
    uy: float,
    aabbs: list[tuple[float, float, float, float]],
    max_range: float,
) -> tuple[float, float, float] | None:
    best: tuple[float, float, float] | None = None
    limit = max_range
    for aabb in aabbs:
        hit = _ray_cast_aabb_normal(ox, oy, ux, uy, aabb, limit)
        if hit is not None and (best is None or hit[0] < best[0]):
            best = hit
            limit = hit[0]
    return best


class Pico2LoopModel:
    """200 Hz Pico 2 DriveShaper + quantized x1 encoder WheelSpeedController PI model.

    Mirrors MissionController._step_pico2_firmware_loop() and firmware/pico2/runner_cal.py
    so RL policies trained with --pico2-loop learn robustness to drive-shaper ramp lag,
    turn-radius scaling, encoder quantization, asymmetric L/R deadband, and 16-bit PWM steps.
    """

    def __init__(self, robot_cfg: dict[str, Any], v_max_in_s: float, w_max_rad_s: float) -> None:
        self.wheel_r_m = max(0.005, 0.5 * float(robot_cfg["wheel_diameter_mm"]) * 0.001)
        self.half_track_m = max(0.02, 0.5 * float(robot_cfg["track_mm"]) * 0.001)
        self.cpr_x1 = max(1.0, float(robot_cfg["motor_output_cpr"]) * 0.25)
        self.v_max_m_s = v_max_in_s * IN_TO_M
        self.w_max_rad_s = w_max_rad_s

        src_v = max(1.0, float(robot_cfg["source_voltage_v"]))
        rated_v = max(1.0, float(robot_cfg["motor_voltage_v"]))
        no_load_rpm = max(10.0, float(robot_cfg["motor_no_load_rpm"]))
        self.max_wheel_rpm = max(10.0, no_load_rpm * (src_v / rated_v) * 0.8)
        self.max_wheel_speed_m_s = self.max_wheel_rpm / RAD_S_TO_RPM * self.wheel_r_m
        self.max_accel = 0.6
        self.max_brake = 1.0
        self.max_yaw_accel = 4.5

        k_l = float(robot_cfg.get("k_rpm_per_duty_l", 0.0))
        k_r = float(robot_cfg.get("k_rpm_per_duty_r", 0.0))
        self.kff_l = 1.0 / max(1.0, k_l if k_l > 0.0 else no_load_rpm)
        self.kff_r = 1.0 / max(1.0, k_r if k_r > 0.0 else no_load_rpm)
        self.static_l = _clamp(float(robot_cfg.get("deadband_duty_l", 0.0)), 0.0, 0.9)
        self.static_r = _clamp(float(robot_cfg.get("deadband_duty_r", 0.0)), 0.0, 0.9)
        self.kp = 0.004
        self.ki = 0.03
        self.max_slew = 4.0

        self.shaper_v = 0.0
        self.shaper_w = 0.0
        self.pi_int_l = 0.0
        self.pi_int_r = 0.0
        self.pi_out_l = 0.0
        self.pi_out_r = 0.0
        self.enc_acc_l = 0.0
        self.enc_acc_r = 0.0
        self.enc_cnt_l = 0
        self.enc_cnt_r = 0
        self.last_duty_l = 0.0
        self.last_duty_r = 0.0

    def reset(self) -> None:
        self.shaper_v = 0.0
        self.shaper_w = 0.0
        self.pi_int_l = 0.0
        self.pi_int_r = 0.0
        self.pi_out_l = 0.0
        self.pi_out_r = 0.0
        self.enc_acc_l = 0.0
        self.enc_acc_r = 0.0
        self.enc_cnt_l = 0
        self.enc_cnt_r = 0
        self.last_duty_l = 0.0
        self.last_duty_r = 0.0

    def step_tick(
        self,
        v_cmd: float,
        w_cmd: float,
        cur_v_m_s: float,
        cur_w_rad_s: float,
        dt_s: float = PICO2_DT_S,
    ) -> tuple[float, float]:
        req_v = _clamp(v_cmd, -1.0, 1.0) * self.v_max_m_s
        req_w = _clamp(w_cmd, -1.0, 1.0) * self.w_max_rad_s

        fastest_tgt = abs(req_v) + self.half_track_m * abs(req_w)
        if fastest_tgt > self.max_wheel_speed_m_s and fastest_tgt > 1e-9:
            sc = self.max_wheel_speed_m_s / fastest_tgt
            req_v *= sc
            req_w *= sc

        slowing = (req_v * self.shaper_v < 0.0) or (abs(req_v) < abs(self.shaper_v))
        speed_step = (self.max_brake if slowing else self.max_accel) * dt_s
        yaw_step = self.max_yaw_accel * dt_s
        dv = _clamp(req_v - self.shaper_v, -speed_step, speed_step)
        dw = _clamp(req_w - self.shaper_w, -yaw_step, yaw_step)
        load = abs(dv) / max(1e-9, speed_step) + abs(dw) / max(1e-9, yaw_step)
        if load > 1.0:
            dv /= load
            dw /= load
        nv = self.shaper_v + dv
        nw = self.shaper_w + dw
        fastest_n = abs(nv) + self.half_track_m * abs(nw)
        if fastest_n > self.max_wheel_speed_m_s and fastest_n > 1e-9:
            scn = self.max_wheel_speed_m_s / fastest_n
            nv *= scn
            nw *= scn
        self.shaper_v = nv
        self.shaper_w = nw

        target_rpm_l = ((nv - self.half_track_m * nw) / self.wheel_r_m) * RAD_S_TO_RPM
        target_rpm_r = ((nv + self.half_track_m * nw) / self.wheel_r_m) * RAD_S_TO_RPM

        omega_l = (cur_v_m_s - self.half_track_m * cur_w_rad_s) / self.wheel_r_m
        omega_r = (cur_v_m_s + self.half_track_m * cur_w_rad_s) / self.wheel_r_m
        self.enc_acc_l += (omega_l * dt_s / math.tau) * self.cpr_x1
        self.enc_acc_r += (omega_r * dt_s / math.tau) * self.cpr_x1
        cl = math.floor(self.enc_acc_l)
        cr = math.floor(self.enc_acc_r)
        dc_l = float(cl - self.enc_cnt_l)
        dc_r = float(cr - self.enc_cnt_r)
        self.enc_cnt_l = cl
        self.enc_cnt_r = cr
        meas_rpm_l = (dc_l / self.cpr_x1 / dt_s) * 60.0
        meas_rpm_r = (dc_r / self.cpr_x1 / dt_s) * 60.0

        max_step_pwm = self.max_slew * dt_s
        if abs(target_rpm_l) <= 1e-9:
            self.pi_int_l = 0.0
            des_l = 0.0
        else:
            err_l = target_rpm_l - meas_rpm_l
            ff_l = self.kff_l * target_rpm_l + (self.static_l if target_rpm_l > 0.0 else -self.static_l)
            cand_l = self.pi_int_l + self.ki * err_l * dt_s
            unsat_l = ff_l + self.kp * err_l + cand_l
            if (unsat_l > 1.0 and err_l > 0.0) or (unsat_l < -1.0 and err_l < 0.0):
                cand_l = self.pi_int_l
            self.pi_int_l = cand_l
            des_l = _clamp(ff_l + self.kp * err_l + self.pi_int_l, -1.0, 1.0)
        self.pi_out_l = _clamp(des_l, self.pi_out_l - max_step_pwm, self.pi_out_l + max_step_pwm)

        if abs(target_rpm_r) <= 1e-9:
            self.pi_int_r = 0.0
            des_r = 0.0
        else:
            err_r = target_rpm_r - meas_rpm_r
            ff_r = self.kff_r * target_rpm_r + (self.static_r if target_rpm_r > 0.0 else -self.static_r)
            cand_r = self.pi_int_r + self.ki * err_r * dt_s
            unsat_r = ff_r + self.kp * err_r + cand_r
            if (unsat_r > 1.0 and err_r > 0.0) or (unsat_r < -1.0 and err_r < 0.0):
                cand_r = self.pi_int_r
            self.pi_int_r = cand_r
            des_r = _clamp(ff_r + self.kp * err_r + self.pi_int_r, -1.0, 1.0)
        self.pi_out_r = _clamp(des_r, self.pi_out_r - max_step_pwm, self.pi_out_r + max_step_pwm)

        self.last_duty_l = round(self.pi_out_l * 65535.0) / 65535.0
        self.last_duty_r = round(self.pi_out_r * 65535.0) / 65535.0
        out_v = _clamp(0.5 * (self.last_duty_l + self.last_duty_r), -1.0, 1.0)
        out_w = _clamp(0.5 * (self.last_duty_r - self.last_duty_l), -1.0, 1.0)
        return out_v, out_w


class SensedPipelineModel:
    """Lightweight zero-oracle EKF + ToF VehicleMap + contact-proxy pipeline for RL training.

    Models EKF pose drift with contact-heading immunity, VehicleMap near-face detection
    range/latency (withholding unobserved obstacles at t=0), and sensed contact cooldown.
    """

    def __init__(
        self,
        start_pose: tuple[float, float, float],
        robot_cfg: dict[str, Any],
        gyro_bias: float,
    ) -> None:
        self.x_hat = start_pose[0]
        self.y_hat = start_pose[1]
        self.th_hat = start_pose[2]
        self.b_hat = 0.0
        self.p_xy = 0.25
        self.p_th = 0.0009
        self.gyro_bias = gyro_bias

        length_in = float(robot_cfg["chassis_length_in"])
        width_in = float(robot_cfg["chassis_width_in"])
        scale_l = min(1.0, length_in / 10.0)
        scale_w = min(1.0, width_in / 10.0)
        self.wall_rays: tuple[tuple[float, float, float], ...] = (
            (5.0 * scale_l, 2.0 * scale_w, 0.5235987755982988),
            (5.0 * scale_l, -2.0 * scale_w, -0.5235987755982988),
            (0.0, 5.0 * scale_w, 1.5707963267948966),
            (0.0, -5.0 * scale_w, -1.5707963267948966),
        )
        self.front_x = 0.5 * length_in
        self.veh_ray_angles: tuple[float, ...] = (
            -1.04719755, -0.6981317, -0.34906585, 0.0, 0.34906585, 0.6981317, 1.04719755
        )
        self.wheel_r_in = 0.5 * float(robot_cfg["wheel_diameter_mm"]) * 0.001 * M_TO_IN
        self.cpr_x1 = max(1.0, float(robot_cfg["motor_output_cpr"]) * 0.25)
        self.per_count_in = math.tau * self.wheel_r_in / self.cpr_x1
        self.enc_frac = 0.0
        self.tof_rays = int(robot_cfg["tof_ray_count"])

        self.clusters: list[dict[str, float]] = []
        self.sensed_v_in_s = 0.0
        self.sensed_w_rad_s = 0.0
        self.sensed_contact_cooldown_s = 0.0
        self.wall_updates = 0
        self.wall_rejects = 0
        self._sense_tick = 0

    def step_sense(
        self,
        true_x: float,
        true_y: float,
        true_th: float,
        v_true_in_s: float,
        w_true_rad_s: float,
        v_cmd: float,
        in_contact: bool,
        dt: float,
        t_s: float,
        phys_aabbs: list[tuple[float, float, float, float]],
        phys_rot_polys: list[tuple[list[tuple[float, float]], tuple[float, float, float, float]]],
        nom_aabbs: list[tuple[float, float, float, float]],
        obs_colliders: list[tuple[list[tuple[float, float]], tuple[float, float, float, float], list[tuple[float, float]]]],
        rng: random.Random,
    ) -> float:
        self._sense_tick += 1
        # 1. Quantized encoder + wheel-slip + noisy gyro dead-reckoning EKF predict
        slip = rng.gauss(0.0, 0.14 if in_contact else 0.015)
        ds_true = v_true_in_s * dt * (1.0 + slip)
        self.enc_frac += ds_true / self.per_count_in
        dc = math.floor(self.enc_frac + 0.5)
        self.enc_frac -= dc
        ds_meas = dc * self.per_count_in
        self.sensed_v_in_s = ds_meas / max(1e-6, dt)

        gyro_meas = w_true_rad_s + self.gyro_bias + rng.gauss(0.0, GYRO_NOISE_RAD_S)
        self.sensed_w_rad_s = gyro_meas - self.b_hat
        dth = self.sensed_w_rad_s * dt
        mid = self.th_hat + 0.5 * dth
        self.x_hat += ds_meas * math.cos(mid)
        self.y_hat += ds_meas * math.sin(mid)
        self.th_hat = _wrap_angle(self.th_hat + dth)

        qs = (0.02 * abs(ds_meas) + self.per_count_in) ** 2
        self.p_xy += qs + (0.04 * abs(ds_meas) * self.p_th)
        self.p_th += (GYRO_NOISE_RAD_S * dt) ** 2 + (0.002 * abs(dth)) ** 2
        if in_contact:
            self.p_xy = min(12.0, self.p_xy + 6.0 * dt)
            self.p_th = min(0.03, self.p_th + 0.02 * dt)
        elif dc == 0:
            # Stillness gyro bias correction
            self.b_hat += 0.18 * (gyro_meas - self.b_hat)

        # 2. EKF wall-ray update against nominal barriers (gated against unmapped obstacles & G02 shift)
        self.sensed_contact_cooldown_s = max(0.0, self.sensed_contact_cooldown_s - dt)
        suppress_heading = in_contact or self.sensed_contact_cooldown_s > 0.0
        min_front_ray = 96.0
        if self.tof_rays > 0:
            ct = math.cos(true_th)
            st = math.sin(true_th)
            r_var = TOF_NOISE_IN * TOF_NOISE_IN
            if (self._sense_tick & 1) == 1:
                for fx, fy, a_loc in self.wall_rays:
                    if rng.random() < TOF_DROPOUT:
                        continue
                    wox = true_x + fx * ct - fy * st
                    woy = true_y + fx * st + fy * ct
                    wa = true_th + a_loc
                    ux = math.cos(wa)
                    uy = math.sin(wa)
                    d_wall = _ray_cast_phys_min_dist(wox, woy, ux, uy, phys_aabbs, phys_rot_polys, TOF_MAX_RANGE_IN)
                    if d_wall is None:
                        continue
                    d_meas = d_wall
                    for o_poly, o_aabb, _o_axes in obs_colliders:
                        d_obs = _ray_cast_poly_dist(wox, woy, ux, uy, o_poly, o_aabb, d_meas)
                        if d_obs is not None and d_obs < d_meas:
                            d_meas = d_obs
                    d_noisy = max(0.0, d_meas + rng.gauss(0.0, TOF_NOISE_IN))
                    if abs(a_loc) < 0.7 and d_noisy < min_front_ray:
                        min_front_ray = d_noisy

                    ch = math.cos(self.th_hat)
                    sh = math.sin(self.th_hat)
                    ehx = self.x_hat + fx * ch - fy * sh
                    ehy = self.y_hat + fx * sh + fy * ch
                    eha = self.th_hat + a_loc
                    eux = math.cos(eha)
                    euy = math.sin(eha)
                    pred_hit = _ray_cast_nominal_aabbs(ehx, ehy, eux, euy, nom_aabbs, TOF_MAX_RANGE_IN)
                    if pred_hit is None:
                        self.wall_rejects += 1
                        continue
                    h0, nx, ny = pred_hit
                    denom = nx * eux + ny * euy
                    if abs(denom) < 0.2 or denom >= 0.0:
                        self.wall_rejects += 1
                        continue
                    h0_j = -nx / denom
                    h1_j = -ny / denom
                    if abs(h0_j) > 10.0 or abs(h1_j) > 10.0:
                        self.wall_rejects += 1
                        continue
                    innov = d_noisy - h0
                    S = self.p_xy * (h0_j * h0_j + h1_j * h1_j) + r_var
                    if innov * innov > 9.0 * S:
                        self.wall_rejects += 1
                        continue
                    kx = (self.p_xy * h0_j) / S
                    ky = (self.p_xy * h1_j) / S
                    self.x_hat = _clamp(self.x_hat + kx * innov, 1.5, 94.5)
                    self.y_hat = _clamp(self.y_hat + ky * innov, 1.5, 46.5)
                    self.p_xy = max(0.02, self.p_xy * (1.0 - 0.5 * min(0.85, (kx * h0_j + ky * h1_j))))
                    if not suppress_heading:
                        p_perp_x = -fy * ch - fx * sh
                        p_perp_y = -fy * sh + fx * ch
                        h2_j = (-(nx * p_perp_x + ny * p_perp_y) - h0 * (nx * (-euy) + ny * eux)) / denom
                        if abs(h2_j) <= 40.0:
                            kth = (self.p_th * h2_j) / (self.p_th * h2_j * h2_j + S)
                            self.th_hat = _wrap_angle(self.th_hat + 0.5 * kth * innov)
                            self.p_th = max(0.0002, self.p_th * (1.0 - min(0.5, 0.5 * kth * h2_j)))
                    self.wall_updates += 1

            # 3. VehicleMap near-face obstacle detection with range limit, dropout & hit-count latency
            near_obs = [
                (o_poly, o_aabb)
                for o_poly, o_aabb, _o_axes in obs_colliders
                if not (
                    true_x + VEHICLE_MAP_MAX_RANGE_IN + self.front_x < o_aabb[0]
                    or true_x - VEHICLE_MAP_MAX_RANGE_IN - self.front_x > o_aabb[2]
                    or true_y + VEHICLE_MAP_MAX_RANGE_IN + self.front_x < o_aabb[1]
                    or true_y - VEHICLE_MAP_MAX_RANGE_IN - self.front_x > o_aabb[3]
                )
            ]
            if near_obs:
                rox = true_x + self.front_x * ct
                roy = true_y + self.front_x * st
                eh_rox = self.x_hat + self.front_x * math.cos(self.th_hat)
                eh_roy = self.y_hat + self.front_x * math.sin(self.th_hat)
                for a_loc in self.veh_ray_angles:
                    if rng.random() < TOF_DROPOUT:
                        continue
                    wa = true_th + a_loc
                    ux = math.cos(wa)
                    uy = math.sin(wa)
                    d_obs_best = math.inf
                    for o_poly, o_aabb in near_obs:
                        d_o = _ray_cast_poly_dist(rox, roy, ux, uy, o_poly, o_aabb, min(VEHICLE_MAP_MAX_RANGE_IN, d_obs_best))
                        if d_o is not None and d_o < d_obs_best:
                            d_obs_best = d_o
                    if math.isinf(d_obs_best):
                        continue
                    d_w = _ray_cast_phys_min_dist(rox, roy, ux, uy, phys_aabbs, phys_rot_polys, d_obs_best)
                    if d_w is not None and d_w <= d_obs_best + 0.5:
                        continue
                    d_hit = max(0.2, d_obs_best + rng.gauss(0.0, TOF_NOISE_IN))
                    if abs(a_loc) <= 0.4 and d_hit < min_front_ray:
                        min_front_ray = d_hit
                    ea = self.th_hat + a_loc
                    hx = eh_rox + d_hit * math.cos(ea)
                    hy = eh_roy + d_hit * math.sin(ea)
                    self._add_vmap_hit(hx, hy, t_s)

        # Zero-oracle contact cooldown proxy (stall or imminent close-range hit)
        if (abs(v_cmd) > 0.35 and abs(self.sensed_v_in_s) < 1.5) or min_front_ray < 1.8:
            self.sensed_contact_cooldown_s = 1.5

        return self.nearest_confirmed_obstacle_dist(t_s)

    def _add_vmap_hit(self, hx: float, hy: float, t_s: float) -> None:
        for cl in self.clusters:
            if math.hypot(hx - cl["cx"], hy - cl["cy"]) <= VEHICLE_MAP_CLUSTER_IN:
                w = min(12.0, cl["hits"] + 1.0)
                cl["cx"] = (cl["cx"] * (w - 1.0) + hx) / w
                cl["cy"] = (cl["cy"] * (w - 1.0) + hy) / w
                cl["hits"] += 1.0
                cl["last_t"] = t_s
                return
        if len(self.clusters) < 10:
            self.clusters.append({"cx": hx, "cy": hy, "hits": 1.0, "last_t": t_s})

    def nearest_confirmed_obstacle_dist(self, t_s: float) -> float:
        best = 96.0
        alive: list[dict[str, float]] = []
        for cl in self.clusters:
            if t_s - cl["last_t"] > VEHICLE_MAP_EXPIRY_S:
                continue
            alive.append(cl)
            if cl["hits"] >= VEHICLE_MAP_MIN_HITS:
                d = math.hypot(cl["cx"] - self.x_hat, cl["cy"] - self.y_hat)
                if d < best:
                    best = d
        self.clusters = alive
        return best


class WorldInstance:
    """Domain-randomized world + routes built from arena-catalog.json."""

    def __init__(
        self,
        catalog: dict[str, Any],
        world_id: str,
        robot_cfg: dict[str, Any],
        gates: dict[str, Any],
        seed: int,
        master_seed: int,
        obstacle_preset: str = "world_default",
        g02_tolerance_in: float = 0.0,
        pit_rail_height_mm: float = DEFAULT_PIT_RAIL_HEIGHT_MM,
    ) -> None:
        world_spec = catalog["worlds"][world_id]
        field = catalog["field"]["features"]
        self.obstacle_preset: str = obstacle_preset
        self.direction: str = str(world_spec.get("direction", "ccw"))
        self.lane_rule: str = str(world_spec.get("lane_rule", "advisory"))
        self.reading: str = str(world_spec.get("reading", "offsets"))
        self.yaw_mode: str = str(world_spec.get("yaw_mode", "aligned"))
        self.preset: str = str(world_spec.get("preset", "aggressive"))
        self.envelope_id: str = str(world_spec.get("envelope", "nominal"))

        envelopes = catalog["scoring"]["envelopes"]
        self.env = envelopes.get(self.envelope_id, envelopes["nominal"])

        cd_rect = field["center_divider"]["rect"]
        cd_x0, cd_y0, cd_x1, cd_y1 = (float(v) for v in cd_rect)
        pd_rect = field["pit_divider"]["rect"]
        pd_x0, pd_y0, pd_x1, pd_y1 = (float(v) for v in pd_rect)
        faces = field["walls"]["inner_faces"]
        wx0, wy0, wx1, wy1 = (
            float(faces["x_min"]),
            float(faces["y_min"]),
            float(faces["x_max"]),
            float(faces["y_max"]),
        )
        self.low_corridor = (wy0, cd_y0)
        self.high_corridor = (cd_y1, wy1)

        barrier_rects = [
            (wx0 - 1.0, wy0 - 1.0, wx1 + 1.0, wy0),
            (wx0 - 1.0, wy1, wx1 + 1.0, wy1 + 1.0),
            (wx0 - 1.0, wy0, wx0, wy1),
            (wx1, wy0, wx1 + 1.0, wy1),
            (cd_x0, cd_y0, cd_x1, cd_y1),
            (pd_x0, pd_y0, pd_x1, pd_y1),
        ]
        self.g02_tolerance_in: float = max(0.0, float(g02_tolerance_in))
        self.pit_rail_height_mm: float = max(0.0, float(pit_rail_height_mm))
        self.nominal_barrier_aabbs: list[tuple[float, float, float, float]] = list(barrier_rects)
        self.nominal_barriers = []
        for rx0, ry0, rx1, ry1 in barrier_rects:
            poly = _axis_rect(rx0, ry0, rx1, ry1)
            self.nominal_barriers.append((poly, _poly_aabb(poly), _poly_axes(poly)))

        self.g02_tire_shift: tuple[float, float] = (0.0, 0.0)
        if self.g02_tolerance_in > 0.0:
            tol = self.g02_tolerance_in
            g02_rng = random.Random((seed * 73856093) ^ 0x473032)
            max_yaw = math.radians(2.5 * tol)
            cd_dx = g02_rng.uniform(-tol, tol)
            cd_dy = g02_rng.uniform(-tol, tol)
            cd_dyaw = g02_rng.uniform(-max_yaw, max_yaw)
            pd_dx = g02_rng.uniform(-tol, tol)
            pd_dy = g02_rng.uniform(-tol, tol)
            pd_dyaw = g02_rng.uniform(-max_yaw, max_yaw)
            self.g02_tire_shift = (g02_rng.uniform(-tol, tol), g02_rng.uniform(-tol, tol))

            self.barriers = list(self.nominal_barriers[:4])
            self.phys_aabbs: list[tuple[float, float, float, float]] = list(self.nominal_barrier_aabbs[:4])
            self.phys_rot_polys: list[tuple[list[tuple[float, float]], tuple[float, float, float, float]]] = []
            for (rx0, ry0, rx1, ry1), (dx, dy, dyaw) in (
                (barrier_rects[4], (cd_dx, cd_dy, cd_dyaw)),
                (barrier_rects[5], (pd_dx, pd_dy, pd_dyaw)),
            ):
                cx_b = 0.5 * (rx0 + rx1) + dx
                cy_b = 0.5 * (ry0 + ry1) + dy
                poly_b = _rect_footprint(cx_b, cy_b, dyaw, rx1 - rx0, ry1 - ry0)
                aabb_b = _poly_aabb(poly_b)
                self.barriers.append((poly_b, aabb_b, _poly_axes(poly_b)))
                self.phys_rot_polys.append((poly_b, aabb_b))
        else:
            self.barriers = list(self.nominal_barriers)
            self.phys_aabbs = list(self.nominal_barrier_aabbs)
            self.phys_rot_polys = []

        self.pit_boxes = {
            int(b["box"]): tuple(float(v) for v in b["rect"])
            for b in field["pit_boxes"]
        }
        sb = [float(v) for v in field["start_box"]["rect"]]
        self.start_center = (0.5 * (sb[0] + sb[2]), 0.5 * (sb[1] + sb[3]))

        tm = field["track_marking"]
        self.outer_ring = [(float(p[0]), float(p[1])) for p in tm["outer_ring"]]
        self.inner_ring = [(float(p[0]), float(p[1])) for p in tm["inner_ring"]]

        # Quadrants & deterministic layout + domain randomization
        x_ranges = field["obstacle_quadrants"]["x_ranges"]
        west, east = (float(x_ranges[0][0]), float(x_ranges[0][1])), (float(x_ranges[1][0]), float(x_ranges[1][1]))
        if self.reading == "sixteen_from_wall":
            lo_q = (wy0 + 2.0, wy0 + 18.0)
            hi_q = (wy1 - 18.0, wy1 - 2.0)
        elif self.reading == "sixteen_from_divider":
            lo_q = (cd_y0 - 18.0, cd_y0 - 2.0)
            hi_q = (cd_y1 + 2.0, cd_y1 + 18.0)
        else:
            lo_q = (wy0 + 2.0, cd_y0 - 2.0)
            hi_q = (cd_y1 + 2.0, wy1 - 2.0)

        quads = {
            "low_west": (west[0], lo_q[0], west[1], lo_q[1]),
            "low_east": (east[0], lo_q[0], east[1], lo_q[1]),
            "high_west": (west[0], hi_q[0], west[1], hi_q[1]),
            "high_east": (east[0], hi_q[0], east[1], hi_q[1]),
        }

        layout_rng = random.Random(seed)
        dr_seed = (master_seed * 6364136223846793005 + (seed + 17) * 1442695040888963407) & 0xFFFFFFFFFFFFFFFF
        self.dr_rng = random.Random(dr_seed)

        self.mu_scale = self.dr_rng.uniform(1.0 - TRACTION_MU_PCT / 100.0, 1.0 + TRACTION_MU_PCT / 100.0)
        self.torque_scale = self.dr_rng.uniform(1.0 - MOTOR_TORQUE_PCT / 100.0, 1.0 + MOTOR_TORQUE_PCT / 100.0)
        self.mass_scale = self.dr_rng.uniform(1.0 - MASS_PCT / 100.0, 1.0 + MASS_PCT / 100.0)
        self.gyro_bias = self.dr_rng.gauss(0.0, GYRO_BIAS_SD_RAD_S)

        shape = world_spec.get("shape", {})
        if obstacle_preset in OBSTACLE_PRESET_SHAPES:
            obs_len, obs_wid = OBSTACLE_PRESET_SHAPES[obstacle_preset]
        else:
            obs_len = float(shape.get("length_in", 8.55))
            obs_wid = float(shape.get("width_in", 8.2))
        empty_q = QUADRANT_ORDER[layout_rng.randint(0, len(QUADRANT_ORDER) - 1)]

        self.obstacles: list[dict[str, Any]] = []
        self.obs_colliders: list[tuple[list[tuple[float, float]], tuple[float, float, float, float], list[tuple[float, float]]]] = []
        for qname in QUADRANT_ORDER:
            if qname == empty_q:
                continue
            qrect = quads[qname]
            side = "low" if qname.startswith("low") else "high"
            lane = "outer" if layout_rng.randint(0, 1) == 0 else "inner"
            chosen_yaw = 0.0
            allowed = None
            for _ in range(20):
                chosen_yaw = (0.0 if layout_rng.randint(0, 1) == 0 else 0.5 * math.pi) if self.yaw_mode == "aligned" else layout_rng.uniform(0.0, math.pi)
                allowed = _center_range(qrect, side, lane, obs_len, obs_wid, chosen_yaw)
                if allowed is not None:
                    break
            if allowed is None:
                chosen_yaw = 0.0
                allowed = _center_range(qrect, side, lane, obs_len, obs_wid, chosen_yaw)
            cx = 0.5 * (qrect[0] + qrect[2])
            cy = 0.5 * (qrect[1] + qrect[3])
            if allowed is not None:
                cx = layout_rng.uniform(allowed[0], allowed[1])
                cy = layout_rng.uniform(allowed[2], allowed[3])

            # Domain-randomize obstacle yaw jitter while keeping inside quadrant
            jitter = self.dr_rng.uniform(-OBSTACLE_YAW_JITTER_RAD, OBSTACLE_YAW_JITTER_RAD)
            jit_yaw = _wrap_angle(chosen_yaw + jitter)
            jit_allowed = _center_range(qrect, side, lane, obs_len, obs_wid, jit_yaw)
            if jit_allowed is not None:
                chosen_yaw = jit_yaw
                cx = _clamp(cx, jit_allowed[0], jit_allowed[1])
                cy = _clamp(cy, jit_allowed[2], jit_allowed[3])

            poly = _rect_footprint(cx, cy, chosen_yaw, obs_len, obs_wid)
            self.obstacles.append({"cx": cx, "cy": cy, "yaw": chosen_yaw, "side": side, "poly": poly})
            self.obs_colliders.append((poly, _poly_aabb(poly), _poly_axes(poly)))

        self.assigned_box = layout_rng.randint(1, 3)

        # Build routes matching MissionController._build_routes (including Wave 14 tangential CW routing)
        box = self.pit_boxes[self.assigned_box]
        bc = (box[0] + 7.6, 0.5 * (box[1] + box[3]))
        high_exit = [(31.0, 39.25), (34.0, 36.5), (35.8, 33.0), (36.5, 29.0), GATE]
        lane_x = 16.6
        if self.direction == "cw":
            enter_pts = [self.start_center] + _polyline(
                [self.start_center, (24.0, 39.25), (31.0, 39.25), (35.5, 37.0), (39.5, 34.0), (42.5, 31.5)]
            )
            cw_pit_in = [
                GATE,
                (36.5, 29.0),
                (35.8, 33.0),
                (34.0, 36.5),
                (31.0, 39.25),
                (24.0, 39.25),
                (lane_x, 39.25),
            ]
            if abs(bc[1] - 39.25) > 0.2:
                cw_pit_in.append((lane_x, bc[1]))
            cw_pit_in.append(bc)
            to_box_pts = [GATE] + _polyline(cw_pit_in)
            from_box_pts = _polyline(
                [bc, (lane_x, bc[1]), (lane_x, 9.0), (28.0, 9.0), (34.0, 11.0), (36.5, 16.0), GATE]
            )
        else:
            enter_pts = [self.start_center] + _polyline([self.start_center, (24.0, 39.25)] + high_exit)
            approach = [(lane_x, 9.0)]
            if self.assigned_box != 1:
                approach.append((lane_x, bc[1]))
            approach.append(bc)
            to_box_pts = [GATE] + _polyline([GATE, (36.5, 16.0), (34.0, 11.0), (28.0, 9.0)] + approach)
            from_box_pts = _polyline([bc, (lane_x, bc[1]), (lane_x, 39.25), (24.0, 39.25)] + high_exit)

        robot_w = float(gates["overall_width_in"])
        low_obs = [o for o in self.obstacles if o["side"] == "low"]
        high_obs = [o for o in self.obstacles if o["side"] == "high"]

        loop_pts = [GATE]
        if self.direction == "cw":
            high_spans = self._build_spans("high", high_obs, 44.0, 80.0, robot_w)
            low_spans = self._build_spans("low", low_obs, 80.0, 44.0, robot_w)
            loop_pts.extend(_arc_pts((44.0, 24.0), math.pi, 0.5 * math.pi))
            loop_pts.extend(_profile_straight(44.0, 80.0, HIGH_LANE, high_spans, HIGH_LANE))
            loop_pts.extend(_arc_pts((80.0, 24.0), 0.5 * math.pi, -0.5 * math.pi))
            loop_pts.extend(_profile_straight(80.0, 44.0, LOW_LANE, low_spans, LOW_LANE))
            loop_pts.extend(_arc_pts((44.0, 24.0), 1.5 * math.pi, math.pi))
        else:
            low_spans = self._build_spans("low", low_obs, 44.0, 80.0, robot_w)
            high_spans = self._build_spans("high", high_obs, 80.0, 44.0, robot_w)
            loop_pts.extend(_arc_pts((44.0, 24.0), math.pi, 1.5 * math.pi))
            loop_pts.extend(_profile_straight(44.0, 80.0, LOW_LANE, low_spans, LOW_LANE))
            loop_pts.extend(_arc_pts((80.0, 24.0), -0.5 * math.pi, 0.5 * math.pi))
            loop_pts.extend(_profile_straight(80.0, 44.0, HIGH_LANE, high_spans, HIGH_LANE))
            loop_pts.extend(_arc_pts((44.0, 24.0), 0.5 * math.pi, math.pi))

        self.routes = {
            "ENTER": RoutePath(enter_pts),
            "LAP": RoutePath(loop_pts),
            "TO_PIT": RoutePath(to_box_pts),
            "EXIT_PIT": RoutePath(from_box_pts),
            "PARK": RoutePath(to_box_pts),
        }
        self.lap_length_in = self.routes["LAP"].length

        # Precompute sensor-aware speed limits matching MissionController
        hw_v_in_s = float(gates["max_wheel_speed_m_s"]) * M_TO_IN
        self.v_max_in_s = max(float(self.env["cruise"]) * 1.25, hw_v_in_s)
        self.w_max_rad_s = float(self.env["spin_rad_s"])
        self.eff_mass_kg = float(gates["total_mass_kg"]) * self.mass_scale
        self.eff_yaw_inertia = float(gates["yaw_inertia_kg_m2"]) * self.mass_scale
        self.eff_mu = float(robot_cfg["surface_mu"]) * self.mu_scale
        self.dyn_cache = _build_dyn_cache(
            robot_cfg,
            self.eff_mu,
            torque_scale=self.torque_scale,
            mass_kg=self.eff_mass_kg,
        )

    def _build_spans(
        self,
        side: str,
        obs_list: list[dict[str, Any]],
        x0: float,
        x1: float,
        robot_w: float,
    ) -> list[dict[str, float]]:
        if not obs_list:
            return []
        band = self.low_corridor if side == "low" else self.high_corridor
        default_y = LOW_LANE if side == "low" else HIGH_LANE
        half = 0.5 * robot_w + CORRIDOR_MARGIN_IN
        eastbound = x1 > x0
        entries = []
        for obs in obs_list:
            poly = obs["poly"]
            xs_min = min(p[0] for p in poly)
            xs_max = max(p[0] for p in poly)
            obs_w_eff = max(float(obs.get("width_in", 8.2)), float(obs.get("length_in", 8.55)))
            free_ivs = _free_center_intervals(band, poly, robot_w, CORRIDOR_MARGIN_IN)
            if free_ivs:
                best_iv = max(free_ivs, key=lambda iv: iv[1] - iv[0])
                span = best_iv[1] - best_iv[0]
                if span < 0.25:
                    lane_y = 0.5 * (best_iv[0] + best_iv[1])
                else:
                    wall_pad = 0.75 if span >= 1.4 else (0.50 if span >= 0.60 else 0.65)
                    pref_lo = band[0] + 0.5 * robot_w + wall_pad
                    pref_hi = band[1] - 0.5 * robot_w - wall_pad
                    lo = max(best_iv[0], pref_lo)
                    hi = min(best_iv[1], pref_hi)
                    if lo <= hi:
                        lane_y = 0.5 * (lo + hi)
                    elif best_iv[1] < pref_lo:
                        lane_y = best_iv[1]
                    else:
                        lane_y = best_iv[0]
            elif obs_w_eff <= 6.5:
                oy0 = min(p[1] for p in poly)
                oy1 = max(p[1] for p in poly)
                is_round = str(self.robot_cfg.get("chassis_shape", "square")) == "round"
                lc_margin = 0.45 if (self.direction == "cw" or is_round) else 0.85
                lc_h = 0.5 * robot_w + lc_margin
                lane_y = (band[0] + lc_h) if (oy0 - band[0]) >= (band[1] - oy1) else (band[1] - lc_h)
            else:
                lane_y = _pick_lane_y(band, poly, default_y, robot_w, CORRIDOR_MARGIN_IN)
            entries.append({
                "sort_key": xs_min if eastbound else -xs_min,
                "x_near": (xs_min - half) if eastbound else (xs_max + half),
                "x_far": (xs_max + half) if eastbound else (xs_min - half),
                "y": lane_y,
            })
        entries.sort(key=lambda e: e["sort_key"])
        return entries


def eval_linear_policy(weights: list[float], obs: list[float]) -> tuple[float, float]:
    z_v = weights[OBS_LEN]
    z_w = weights[2 * OBS_LEN + 1]
    for i in range(OBS_LEN):
        o = obs[i]
        z_v += weights[i] * o
        z_w += weights[OBS_LEN + 1 + i] * o
    return math.tanh(z_v), math.tanh(z_w)


def eval_mlp_policy(weights: list[float], obs: list[float], hidden_dim: int) -> tuple[float, float]:
    w1_len = hidden_dim * OBS_LEN
    b1_off = w1_len
    w2_off = b1_off + hidden_dim
    b2_off = w2_off + 2 * hidden_dim
    z_v = weights[b2_off]
    z_w = weights[b2_off + 1]
    for h in range(hidden_dim):
        acc = weights[b1_off + h]
        row = h * OBS_LEN
        for i in range(OBS_LEN):
            acc += weights[row + i] * obs[i]
        act_h = math.tanh(acc)
        z_v += weights[w2_off + h] * act_h
        z_w += weights[w2_off + hidden_dim + h] * act_h
    return math.tanh(z_v), math.tanh(z_w)


def mlp_weight_count(hidden_dim: int) -> int:
    return hidden_dim * (OBS_LEN + 3) + 2


def validate_policy_payload(payload: dict[str, Any]) -> dict[str, Any]:
    """Validate an rl-policy/1 or rl-policy/2 JSON payload matching MissionController.gd."""
    if not isinstance(payload, dict):
        raise ValidationError("Policy payload must be a JSON object")
    schema = payload.get("schema")
    if schema == RL_POLICY_SCHEMA:
        arch = "linear"
        hidden_dim = 0
        expected_len = POLICY_WEIGHT_COUNT
    elif schema == RL_POLICY_V2_SCHEMA:
        arch = str(payload.get("arch", "mlp")).strip().lower()
        if arch == "linear":
            hidden_dim = 0
            expected_len = POLICY_WEIGHT_COUNT
        elif arch == "mlp":
            raw_h = payload.get("hidden_dim", 0)
            if not _is_valid_int_value(raw_h):
                raise ValidationError(
                    f"Policy 'hidden_dim' must be an integer in [{MLP_HIDDEN_MIN}, {MLP_HIDDEN_MAX}] (got {raw_h!r})"
                )
            hidden_dim = int(round(float(raw_h)))
            if hidden_dim < MLP_HIDDEN_MIN or hidden_dim > MLP_HIDDEN_MAX:
                raise ValidationError(
                    f"Policy 'hidden_dim' must be in [{MLP_HIDDEN_MIN}, {MLP_HIDDEN_MAX}] (got {hidden_dim})"
                )
            expected_len = mlp_weight_count(hidden_dim)
        else:
            raise ValidationError(f"Unsupported rl-policy/2 arch {arch!r} (expected 'linear' or 'mlp')")
    else:
        raise ValidationError(
            f"Unexpected policy schema {schema!r} (expected {RL_POLICY_SCHEMA!r} or {RL_POLICY_V2_SCHEMA!r})"
        )

    weights = payload.get("weights")
    if not isinstance(weights, list):
        raise ValidationError("Policy JSON missing 'weights' array")
    if len(weights) != expected_len:
        raise ValidationError(
            f"Policy 'weights' must have {expected_len} entries (got {len(weights)})"
        )
    parsed_weights: list[float] = []
    for idx, w in enumerate(weights):
        if not _is_finite_number(w):
            raise ValidationError(f"Policy weight at index {idx} must be a finite number")
        parsed_weights.append(float(w))

    return {
        "schema": schema,
        "arch": arch,
        "hidden_dim": hidden_dim,
        "weight_count": len(parsed_weights),
        "weights": parsed_weights,
    }


def _counterpart_world_id(worlds: dict[str, Any], world_id: str) -> str:
    if "-ccw-" in world_id:
        cw = world_id.replace("-ccw-", "-cw-")
        if cw in worlds:
            return cw
        if "world-cw-line-sq-adv-align" in worlds:
            return "world-cw-line-sq-adv-align"
    elif "-cw-" in world_id:
        ccw = world_id.replace("-cw-", "-ccw-")
        if ccw in worlds:
            return ccw
        if "world-ccw-line-sq-adv-align" in worlds:
            return "world-ccw-line-sq-adv-align"
    return ""


def _robot_poly(
    x: float,
    y: float,
    th: float,
    shape: str,
    width_in: float,
    length_in: float,
) -> list[tuple[float, float]]:
    if shape == "round":
        return _round_footprint(x, y, 0.5 * width_in, sides=16)
    return _rect_footprint(x, y, th, length_in, width_in)


def _evaluate_gm2_v3_score(
    *,
    green_start: bool,
    entered: bool,
    laps: int,
    finish_s: float,
    parked: bool,
    has_pickup: bool,
    exchange_done: bool,
    wall_contacts: list[int],
    vehicle_contacts: list[int],
    flag_servo_up: bool,
) -> int:
    score = 10 if green_start else 0
    score += 25 if entered else 0
    finished_in_time = laps >= 3 and 0.0 <= finish_s <= HARD_CAP_S
    if finished_in_time:
        score += 100
        if finish_s < BONUS_S:
            score += 30
    score += 15 if parked else 0
    if has_pickup and exchange_done:
        score += 65
    for i in range(min(3, laps)):
        if wall_contacts[i] == 0:
            score += 15
        if vehicle_contacts[i] == 0:
            score += 25
    if flag_servo_up and laps >= 3:
        score += 25
    return score


def _circle_aabb_overlaps(cx: float, cy: float, r_sq: float, aabb: tuple[float, float, float, float]) -> bool:
    dx = 0.0
    if cx < aabb[0]:
        dx = aabb[0] - cx
    elif cx > aabb[2]:
        dx = cx - aabb[2]
    dy = 0.0
    if cy < aabb[1]:
        dy = aabb[1] - cy
    elif cy > aabb[3]:
        dy = cy - aabb[3]
    return dx * dx + dy * dy <= r_sq


def _circle_poly_overlaps(
    cx: float,
    cy: float,
    r: float,
    r_sq: float,
    poly: list[tuple[float, float]],
    aabb: tuple[float, float, float, float],
) -> bool:
    if cx + r < aabb[0] or cx - r > aabb[2] or cy + r < aabb[1] or cy - r > aabb[3]:
        return False
    if _point_in_convex(cx, cy, poly):
        return True
    n = len(poly)
    for i in range(n):
        ax, ay = poly[i]
        bx, by = poly[(i + 1) % n]
        ex, ey = bx - ax, by - ay
        len_sq = ex * ex + ey * ey
        if len_sq <= 1e-12:
            dx, dy = cx - ax, cy - ay
        else:
            t = _clamp(((cx - ax) * ex + (cy - ay) * ey) / len_sq, 0.0, 1.0)
            dx, dy = cx - (ax + t * ex), cy - (ay + t * ey)
        if dx * dx + dy * dy <= r_sq:
            return True
    return False


def _hits_barriers(
    px: float,
    py: float,
    pth: float,
    is_round: bool,
    half_l: float,
    half_w: float,
    r_sq: float,
    barriers: list[tuple[list[tuple[float, float]], tuple[float, float, float, float], list[tuple[float, float]]]],
) -> bool:
    if is_round:
        for _b_poly, b_aabb, _b_axes in barriers:
            if _circle_aabb_overlaps(px, py, r_sq, b_aabb):
                return True
        return False
    ct = math.cos(pth)
    st = math.sin(pth)
    r_poly = [
        (px + ct * half_l - st * half_w, py + st * half_l + ct * half_w),
        (px - ct * half_l - st * half_w, py - st * half_l + ct * half_w),
        (px - ct * half_l + st * half_w, py - st * half_l - ct * half_w),
        (px + ct * half_l + st * half_w, py + st * half_l - ct * half_w),
    ]
    r_aabb = (
        min(r_poly[0][0], r_poly[1][0], r_poly[2][0], r_poly[3][0]),
        min(r_poly[0][1], r_poly[1][1], r_poly[2][1], r_poly[3][1]),
        max(r_poly[0][0], r_poly[1][0], r_poly[2][0], r_poly[3][0]),
        max(r_poly[0][1], r_poly[1][1], r_poly[2][1], r_poly[3][1]),
    )
    r_axes = [(ct, st), (-st, ct)]
    for b_poly, b_aabb, b_axes in barriers:
        if _sat_overlaps(r_poly, r_aabb, r_axes, b_poly, b_aabb, b_axes):
            return True
    return False


def _segment_crosses_straightaway_band(
    prev_x: float, prev_y: float, cur_x: float, cur_y: float, band_y: float
) -> bool:
    dy0 = prev_y - band_y
    dy1 = cur_y - band_y
    if (dy0 < 0.0 and dy1 > 0.0) or (dy0 > 0.0 and dy1 < 0.0):
        t_hit = abs(dy0) / max(1e-9, abs(dy0) + abs(dy1))
        x_hit = prev_x + (cur_x - prev_x) * t_hit
        return 44.0 <= x_hit <= 80.0
    return False


def _eval_straightaway_lv_step(
    prev_x: float,
    prev_y: float,
    cur_x: float,
    cur_y: float,
    was_white: bool,
    outer_ring: list[tuple[float, float]],
    inner_ring: list[tuple[float, float]],
    outer_y_lo: float,
    outer_y_hi: float,
    inner_y_lo: float,
    inner_y_hi: float,
    lv_margin_in: float = 0.0,
) -> tuple[bool, bool]:
    """Return (violated_this_step, now_white) matching mission_controller.gd:2857-2886."""
    on_straight = (44.0 <= cur_x <= 80.0) or (44.0 <= prev_x <= 80.0)
    if not on_straight:
        return False, False
    if lv_margin_in > 0.0:
        in_outer = (outer_y_lo - lv_margin_in) <= cur_y <= (outer_y_hi + lv_margin_in)
        in_inner = (inner_y_lo + lv_margin_in) <= cur_y <= (inner_y_hi - lv_margin_in)
        now_white = in_outer and not in_inner
    else:
        now_white = _point_in_convex(cur_x, cur_y, outer_ring) and not _point_in_convex(cur_x, cur_y, inner_ring)
    crossed = (
        _segment_crosses_straightaway_band(prev_x, prev_y, cur_x, cur_y, 11.98)
        or _segment_crosses_straightaway_band(prev_x, prev_y, cur_x, cur_y, 36.02)
    )
    violated = (crossed or now_white) and (not was_white)
    return violated, now_white


def run_episode(
    weights: list[float],
    world_inst: WorldInstance,
    robot_cfg: dict[str, Any],
    *,
    max_steps: int = MAX_EPISODE_STEPS,
    noise_seed_offset: int = 0,
    rigid_walls: bool = True,
    arch: str = "linear",
    hidden_dim: int = 0,
    sensed_mode: bool = False,
    pico2_loop: bool = False,
    lv_penalty: float = 3.5,
    lv_margin_in: float = 0.0,
    turn_throttle_penalty: float = 0.0,
) -> dict[str, float]:
    """Run one domain-randomized episode returning reward, score, progress, and stats."""
    rng = random.Random((noise_seed_offset * 1315423911 + int(world_inst.mu_scale * 1e6) + world_inst.assigned_box) & 0xFFFFFFFF)
    x, y = world_inst.start_center
    th = 0.0
    v_in_s = 0.0
    w_rad_s = 0.0

    phase = "ENTER"
    route_name = "ENTER"
    route = world_inst.routes[route_name]
    route_idx = 0
    sensed_route_idx = 0
    route_done = False

    t = 0.65
    t0 = 0.65
    laps = 0
    finish_s = -1.0
    green_start = True
    entered = False
    parked = False
    flag_servo_up = False
    exchange_done = False
    exchange_started_s = -1.0
    odometry_in = 0.0
    lap_ref_odo_in = 0.0
    contact_cooldown_s = 0.0

    wall_contacts = [0, 0, 0]
    vehicle_contacts = [0, 0, 0]
    line_violations = 0
    was_white = False
    outer_y_lo = min((p[1] for p in world_inst.outer_ring), default=0.0)
    outer_y_hi = max((p[1] for p in world_inst.outer_ring), default=0.0)
    inner_y_lo = min((p[1] for p in world_inst.inner_ring), default=0.0)
    inner_y_hi = max((p[1] for p in world_inst.inner_ring), default=0.0)

    has_pickup = bool(robot_cfg["has_pickup"])
    is_round = robot_cfg["chassis_shape"] == "round"
    width_in = float(robot_cfg["chassis_width_in"])
    length_in = float(robot_cfg["chassis_length_in"])
    half_w = 0.5 * width_in
    half_l = 0.5 * length_in
    r_sq = half_w * half_w
    roll_coeff = float(robot_cfg["rolling_resistance_coeff"])
    tof_rays = int(robot_cfg["tof_ray_count"])

    total_reward = 0.0
    total_progress_in = 0.0
    ol_turn_throttle_sum = 0.0
    ol_turn_throttle_steps = 0
    stall_steps = 0
    sub_dt = SIM_DT / PHYSICS_SUBSTEPS
    phase_idx_map = {name: idx for idx, name in enumerate(PHASE_ORDER)}

    obs_centers = [(o["cx"], o["cy"]) for o in world_inst.obstacles]
    dyn_cache = world_inst.dyn_cache
    eff_mass_kg = world_inst.eff_mass_kg
    eff_yaw_inertia = world_inst.eff_yaw_inertia
    v_max_in_s = world_inst.v_max_in_s
    v_max_m_s = v_max_in_s * IN_TO_M
    w_max_rad_s = world_inst.w_max_rad_s
    roll_weight_n = roll_coeff * eff_mass_kg * G_MPS2
    barriers = world_inst.barriers
    phys_aabbs = world_inst.phys_aabbs
    phys_rot_polys = world_inst.phys_rot_polys
    nom_aabbs = world_inst.nominal_barrier_aabbs
    obs_colliders = world_inst.obs_colliders

    sensed_pipe: SensedPipelineModel | None = (
        SensedPipelineModel((x, y, th), robot_cfg, world_inst.gyro_bias) if sensed_mode else None
    )
    sense_rng = (
        random.Random(((noise_seed_offset ^ 0x5E45ED) * 1315423911 + int(world_inst.mu_scale * 1e6) + world_inst.assigned_box) & 0xFFFFFFFF)
        if sensed_mode
        else None
    )
    pico2_model: Pico2LoopModel | None = (
        Pico2LoopModel(robot_cfg, v_max_in_s, w_max_rad_s) if pico2_loop else None
    )
    prev_in_contact = False
    prev_v_cmd = 0.0

    for _step in range(max_steps):
        if phase in ("DONE", "STOPPED"):
            break
        if t - t0 >= AUTO_STOP_S:
            phase = "STOPPED"
            break

        # Build 18-float observation matching MissionController.build_observation()
        if sensed_pipe is not None and sense_rng is not None:
            nearest_obs = sensed_pipe.step_sense(
                x,
                y,
                th,
                v_in_s,
                w_rad_s,
                prev_v_cmd,
                prev_in_contact,
                SIM_DT,
                t,
                phys_aabbs,
                phys_rot_polys,
                nom_aabbs,
                obs_colliders,
                sense_rng,
            )
            obs_x = sensed_pipe.x_hat
            obs_y = sensed_pipe.y_hat
            th_obs = sensed_pipe.th_hat
            sensed_route_idx = route.nearest(obs_x, obs_y, sensed_route_idx)
            s_cur = route.s[sensed_route_idx]
            tx, ty = route.at(s_cur + 4.0)
            remaining = max(0.0, route.length - s_cur)
            c = math.cos(-th_obs)
            s = math.sin(-th_obs)
            rx = tx - obs_x
            ry = ty - obs_y
            lx = c * rx - s * ry
            ly = s * rx + c * ry
            v_obs = sensed_pipe.sensed_v_in_s
            w_obs = sensed_pipe.sensed_w_rad_s
            cd_flag = 1.0 if sensed_pipe.sensed_contact_cooldown_s > 0.0 else 0.0
        else:
            s_cur = route.s[route_idx]
            tx, ty = route.at(s_cur + 4.0)
            remaining = max(0.0, route.length - s_cur)

            # Apply deterministic gyro + ToF noise perturbations
            th_obs = _wrap_angle(th + rng.gauss(0.0, 0.008))
            obs_x = x
            obs_y = y
            c = math.cos(-th_obs)
            s = math.sin(-th_obs)
            rx = tx - x
            ry = ty - y
            lx = c * rx - s * ry
            ly = s * rx + c * ry

            if obs_centers:
                true_nearest = min(math.hypot(ox - x, oy - y) for ox, oy in obs_centers)
            else:
                true_nearest = 96.0
            if tof_rays > 0:
                if rng.random() < TOF_DROPOUT:
                    nearest_obs = min(96.0, true_nearest + 2.5)
                else:
                    nearest_obs = max(0.0, true_nearest + rng.gauss(0.0, TOF_NOISE_IN))
            else:
                nearest_obs = 96.0

            v_obs = v_in_s
            w_obs = w_rad_s + world_inst.gyro_bias + rng.gauss(0.0, GYRO_NOISE_RAD_S)
            cd_flag = 1.0 if contact_cooldown_s > 0.0 else 0.0

        obs = [
            obs_x / 96.0,
            obs_y / 48.0,
            math.sin(th_obs),
            math.cos(th_obs),
            v_obs / max(1e-6, v_max_in_s),
            w_obs / max(1e-6, w_max_rad_s),
            lx / 10.0,
            ly / 10.0,
            math.atan2(ly, lx) / math.pi,
            min(1.0, remaining / 200.0),
            phase_idx_map[phase] / 9.0,
            laps / 3.0,
            world_inst.assigned_box / 3.0,
            1.0 if flag_servo_up else 0.0,
            t / 180.0,
            min(1.0, nearest_obs / 48.0),
            1.0,
            cd_flag,
        ]

        if phase == "EXCHANGE":
            v_cmd, w_cmd = 0.0, 0.0
        elif arch == "mlp" and hidden_dim >= MLP_HIDDEN_MIN:
            v_cmd, w_cmd = eval_mlp_policy(weights, obs, hidden_dim)
        else:
            v_cmd, w_cmd = eval_linear_policy(weights, obs)
        prev_v_cmd = v_cmd

        # Sub-step RobotDynamics physics (with domain-randomized mu, torque, mass, and optional 200 Hz pico2 loop)
        v_m_s = v_in_s * IN_TO_M
        w_cur = w_rad_s
        prev_x, prev_y = x, y
        if phase == "EXCHANGE":
            v_m_s = 0.0
            w_cur = 0.0
            if pico2_model is not None:
                pico2_model.reset()
        elif pico2_model is not None:
            for _sub in range(PICO2_SUBSTEPS_PER_STEP):
                eff_v_cmd, eff_w_cmd = pico2_model.step_tick(v_cmd, w_cmd, v_m_s, w_cur, PICO2_DT_S)
                fwd_f, yaw_tau = _wheel_forces_cached(eff_v_cmd, eff_w_cmd, v_m_s, w_cur, dyn_cache)
                roll_f = roll_weight_n * math.tanh(v_m_s / 0.03)
                v_m_s = _clamp(v_m_s + ((fwd_f - roll_f) / eff_mass_kg) * PICO2_DT_S, -v_max_m_s, v_max_m_s)
                w_cur = _clamp(w_cur + ((yaw_tau - 0.14 * w_cur) / eff_yaw_inertia) * PICO2_DT_S, -w_max_rad_s, w_max_rad_s)

                th_mid = th + 0.5 * w_cur * PICO2_DT_S
                v_step_in = v_m_s * M_TO_IN
                x += v_step_in * math.cos(th_mid) * PICO2_DT_S
                y += v_step_in * math.sin(th_mid) * PICO2_DT_S
                th = _wrap_angle(th + w_cur * PICO2_DT_S)
        else:
            for _sub in range(PHYSICS_SUBSTEPS):
                fwd_f, yaw_tau = _wheel_forces_cached(v_cmd, w_cmd, v_m_s, w_cur, dyn_cache)
                roll_f = roll_weight_n * math.tanh(v_m_s / 0.03)
                v_m_s = _clamp(v_m_s + ((fwd_f - roll_f) / eff_mass_kg) * sub_dt, -v_max_m_s, v_max_m_s)
                w_cur = _clamp(w_cur + ((yaw_tau - 0.14 * w_cur) / eff_yaw_inertia) * sub_dt, -w_max_rad_s, w_max_rad_s)

                th_mid = th + 0.5 * w_cur * sub_dt
                v_step_in = v_m_s * M_TO_IN
                x += v_step_in * math.cos(th_mid) * sub_dt
                y += v_step_in * math.sin(th_mid) * sub_dt
                th = _wrap_angle(th + w_cur * sub_dt)

        v_in_s = v_m_s * M_TO_IN
        w_rad_s = w_cur
        t += SIM_DT
        contact_cooldown_s = max(0.0, contact_cooldown_s - SIM_DT)

        # Fast contact checks (O(1) circle/AABB or 2-axis rect SAT) with rigid-wall slide/block
        lap_idx = min(laps, 2)
        new_wall_lap = 0
        new_veh_lap = 0
        wall_hit = _hits_barriers(x, y, th, is_round, half_l, half_w, r_sq, barriers)
        # GM2 V3.1 §3.6: only gray course walls (x > 28 in or dividers) forfeit the 15-pt/lap bonus;
        # physical barrier slide still applies everywhere so robot never tunnels out of the pit area.
        gray_wall_hit = wall_hit and (x + half_l > 28.0 or (26.0 <= x + half_l and 15.5 <= y <= 32.5))
        if wall_hit and rigid_walls:
            if not _hits_barriers(x, prev_y, th, is_round, half_l, half_w, r_sq, barriers):
                y = prev_y
                v_in_s *= 0.65
            elif not _hits_barriers(prev_x, y, th, is_round, half_l, half_w, r_sq, barriers):
                x = prev_x
                v_in_s *= 0.65
            else:
                x, y = prev_x, prev_y
                v_in_s = 0.0

        odometry_in += math.hypot(x - prev_x, y - prev_y)

        veh_hit = False
        r_poly: list[tuple[float, float]] = []
        if is_round:
            for o_poly, o_aabb, _o_axes in obs_colliders:
                if _circle_poly_overlaps(x, y, half_w, r_sq, o_poly, o_aabb):
                    veh_hit = True
                    break
        else:
            ct = math.cos(th)
            st = math.sin(th)
            r_poly = [
                (x + ct * half_l - st * half_w, y + st * half_l + ct * half_w),
                (x - ct * half_l - st * half_w, y - st * half_l + ct * half_w),
                (x - ct * half_l + st * half_w, y - st * half_l - ct * half_w),
                (x + ct * half_l + st * half_w, y + st * half_l - ct * half_w),
            ]
            r_aabb = (
                min(r_poly[0][0], r_poly[1][0], r_poly[2][0], r_poly[3][0]),
                min(r_poly[0][1], r_poly[1][1], r_poly[2][1], r_poly[3][1]),
                max(r_poly[0][0], r_poly[1][0], r_poly[2][0], r_poly[3][0]),
                max(r_poly[0][1], r_poly[1][1], r_poly[2][1], r_poly[3][1]),
            )
            r_axes = [(ct, st), (-st, ct)]
            for o_poly, o_aabb, o_axes in obs_colliders:
                if _sat_overlaps(r_poly, r_aabb, r_axes, o_poly, o_aabb, o_axes):
                    veh_hit = True
                    break

        if gray_wall_hit and phase not in ("WAIT_START", "SWITCH_HOLD", "PARK", "DONE", "STOPPED") and laps < 3:
            if wall_contacts[lap_idx] == 0:
                new_wall_lap = 1
            wall_contacts[lap_idx] += 1
        if wall_hit and not rigid_walls:
            v_in_s *= 0.85

        if veh_hit and phase not in ("WAIT_START", "SWITCH_HOLD", "PARK", "DONE", "STOPPED") and laps < 3:
            if vehicle_contacts[lap_idx] == 0:
                new_veh_lap = 1
            vehicle_contacts[lap_idx] += 1
            contact_cooldown_s = 1.5
        prev_in_contact = bool(wall_hit or veh_hit)

        if world_inst.lane_rule == "enforced":
            lv_hit, now_white = _eval_straightaway_lv_step(
                prev_x, prev_y, x, y, was_white,
                world_inst.outer_ring, world_inst.inner_ring,
                outer_y_lo, outer_y_hi, inner_y_lo, inner_y_hi,
                lv_margin_in=lv_margin_in,
            )
            if lv_hit:
                line_violations += 1
            was_white = now_white
        else:
            was_white = False

        # Route advancement
        old_s = route.s[route_idx]
        route_idx = route.nearest(x, y, route_idx)
        end_pt = route.pts[-1]
        if route_idx >= len(route.pts) - 2 and math.hypot(x - end_pt[0], y - end_pt[1]) < 1.25:
            route_done = True
        progress = max(0.0, route.s[route_idx] - old_s)
        total_progress_in += progress
        if phase == "EXCHANGE":
            stall_steps = 0
        elif progress > 0.03:
            stall_steps = 0
        else:
            stall_steps += 1
            if rigid_walls and stall_steps >= 100:
                total_reward -= 2.0
                break

        # Supervisor state transitions
        mission_pts = 0.0
        prev_phase = phase
        if phase == "ENTER" and route_done:
            entered = True
            lap_ref_odo_in = odometry_in
            phase = "LAP"
            mission_pts += 25.0
        elif phase == "LAP" and route_done:
            need_in = (1.0 - LAP_TOLERANCE) * world_inst.lap_length_in
            if odometry_in - lap_ref_odo_in >= need_in * 0.5:
                done_lap = laps
                laps += 1
                lap_ref_odo_in = odometry_in
                if done_lap < 3:
                    if wall_contacts[done_lap] == 0:
                        mission_pts += 15.0
                    if vehicle_contacts[done_lap] == 0:
                        mission_pts += 25.0
                if laps >= 3:
                    finish_s = t - t0
                    phase = "PARK"
                    mission_pts += 100.0
                    if finish_s < BONUS_S:
                        mission_pts += 30.0
                    if flag_servo_up:
                        mission_pts += 25.0
                elif laps == 2:
                    flag_servo_up = True
                    if has_pickup:
                        phase = "TO_PIT"
                    else:
                        route_idx = 0
                        sensed_route_idx = 0
                        route_done = False
                else:
                    route_idx = 0
                    sensed_route_idx = 0
                    route_done = False
        elif phase == "TO_PIT" and route_done:
            if has_pickup:
                exchange_started_s = t
                phase = "EXCHANGE"
                if world_inst.g02_tolerance_in > 0.0 or world_inst.pit_rail_height_mm != DEFAULT_PIT_RAIL_HEIGHT_MM:
                    gx = end_pt[0] + world_inst.g02_tire_shift[0]
                    gy = end_pt[1] + world_inst.g02_tire_shift[1]
                    align_err = math.hypot(x - gx, y - gy)
                    rail_factor = 1.25 if world_inst.pit_rail_height_mm > 0.0 else 0.85
                    mission_pts -= min(6.0, align_err * rail_factor)
            else:
                phase = "EXIT_PIT"
        elif phase == "EXCHANGE":
            if t - exchange_started_s >= EXCHANGE_S:
                exchange_done = True
                phase = "EXIT_PIT"
                mission_pts += 65.0
        elif phase == "EXIT_PIT" and route_done:
            lap_ref_odo_in = odometry_in
            phase = "LAP"
        elif phase == "PARK" and route_done:
            box = world_inst.pit_boxes[world_inst.assigned_box]
            park_poly = _round_footprint(x, y, half_w, sides=16) if is_round else r_poly
            if _overlap_fraction(park_poly, box) >= 0.75 or math.hypot(x - end_pt[0], y - end_pt[1]) < 1.25:
                parked = True
                phase = "DONE"
                mission_pts += 15.0

        if phase != prev_phase and phase in world_inst.routes:
            route_name = phase
            route = world_inst.routes[route_name]
            if phase == "LAP" and prev_phase == "ENTER" and world_inst.direction == "cw":
                route_idx = route.nearest(x, y, 0)
                sensed_route_idx = route.nearest(sensed_pipe.x_hat, sensed_pipe.y_hat, 0) if sensed_pipe is not None else route_idx
            else:
                route_idx = 0
                sensed_route_idx = 0
            route_done = False

        if phase != "EXCHANGE":
            l_dist = max(1.0, math.hypot(lx, ly))
            front_align = lx / l_dist
            rev_pen = 0.04 * max(0.0, -v_cmd)
            fwd_align_bonus = 0.04 * max(0.0, v_cmd) * front_align
            heading_pen = 0.03 * abs(math.atan2(ly, lx)) / math.pi
            crosstrack_pen = 0.006 * min(4.0, abs(ly))
            idle_pen = 0.025 if abs(v_in_s) < 1.0 else 0.0
            turn_pen = (
                float(turn_throttle_penalty) * abs(v_cmd * w_cmd)
                if (turn_throttle_penalty > 0.0 and not pico2_loop)
                else 0.0
            )
            if not pico2_loop:
                ol_turn_throttle_sum += abs(v_cmd * w_cmd)
                ol_turn_throttle_steps += 1
        else:
            rev_pen = 0.0
            fwd_align_bonus = 0.0
            heading_pen = 0.0
            crosstrack_pen = 0.0
            idle_pen = 0.0
            turn_pen = 0.0

        # GM2 V3.1 §3.6 point-aligned shaping: reward completing laps cleanly (+15 gray wall,
        # +25 vehicle) and keep vehicle overlap 1.67x steeper than wall overlap, while keeping
        # forward progress dominant over sitting still so early CEM generations always drive forward.
        wall_pen = 0.06 if rigid_walls else 0.04
        overlap_pen = (wall_pen if gray_wall_hit else (0.02 if wall_hit else 0.0)) + (0.10 if veh_hit else 0.0)
        line_pen = 0.25 if (world_inst.lane_rule == "enforced" and was_white) else 0.0
        step_reward = (
            progress / 4.0
            - 0.002
            - idle_pen
            - heading_pen
            - crosstrack_pen
            - 0.35 * new_wall_lap
            - 0.60 * new_veh_lap
            - overlap_pen
            + fwd_align_bonus
            - rev_pen
            - turn_pen
            - line_pen
            + mission_pts / 15.0
        )
        total_reward += step_reward

    score = _evaluate_gm2_v3_score(
        green_start=green_start,
        entered=entered,
        laps=laps,
        finish_s=finish_s,
        parked=parked,
        has_pickup=has_pickup,
        exchange_done=exchange_done,
        wall_contacts=wall_contacts,
        vehicle_contacts=vehicle_contacts,
        flag_servo_up=flag_servo_up,
    )
    total_reward += float(score) / 10.0 if laps >= 1 else 0.0
    if world_inst.lane_rule == "enforced" and line_violations > 0:
        total_reward -= float(lv_penalty) * float(line_violations)
    return {
        "reward": total_reward,
        "score": float(score),
        "laps": float(laps),
        "progress_in": total_progress_in,
        "completed": 1.0 if phase == "DONE" else 0.0,
        "finish_s": float(finish_s) if finish_s is not None else float(HARD_CAP_S),
        "wall_contacts": float(sum(wall_contacts)),
        "vehicle_contacts": float(sum(vehicle_contacts)),
        "line_violations": float(line_violations),
        "mean_open_loop_turn_throttle": (
            (ol_turn_throttle_sum / ol_turn_throttle_steps) if ol_turn_throttle_steps > 0 else 0.0
        ),
    }


def load_init_policy_weights(
    path: pathlib.Path,
    *,
    arch: str,
    hidden_dim: int,
    ego_symmetric: bool,
    primary_weight_idxs: set[int],
) -> tuple[list[float], str, str]:
    """Load and validate warm-start weights from an existing rl-policy/1 or rl-policy/2 JSON."""
    if not path.is_file():
        raise ValidationError(f"--init-policy file not found: {path}")
    raw_bytes = path.read_bytes()
    init_sha = hashlib.sha256(raw_bytes).hexdigest()
    try:
        payload = json.loads(raw_bytes.decode("utf-8"))
    except Exception as exc:
        raise ValidationError(f"Invalid JSON in --init-policy {path.name}: {exc}") from exc
    if not isinstance(payload, dict):
        raise ValidationError(f"--init-policy {path.name} must be a JSON object")
    schema = str(payload.get("schema", ""))
    expected_n = mlp_weight_count(hidden_dim) if arch == "mlp" else POLICY_WEIGHT_COUNT
    if arch == "mlp":
        if schema != RL_POLICY_V2_SCHEMA or str(payload.get("arch", "")) != "mlp":
            raise ValidationError(
                f"--init-policy schema/arch mismatch for --arch mlp (got schema={schema!r}, arch={payload.get('arch')!r})"
            )
        if int(payload.get("hidden_dim", -1)) != hidden_dim:
            raise ValidationError(
                f"--init-policy hidden_dim={payload.get('hidden_dim')!r} does not match --hidden-dim {hidden_dim}"
            )
    else:
        if schema not in (RL_POLICY_SCHEMA, RL_POLICY_V2_SCHEMA) or str(payload.get("arch", "linear")) != "linear":
            raise ValidationError(
                f"--init-policy schema/arch mismatch for --arch linear (got schema={schema!r}, arch={payload.get('arch', 'linear')!r})"
            )
    weights_raw = payload.get("weights")
    if not isinstance(weights_raw, list) or len(weights_raw) != expected_n:
        raise ValidationError(
            f"--init-policy weights length mismatch: expected {expected_n}, got {len(weights_raw) if isinstance(weights_raw, list) else type(weights_raw).__name__}"
        )
    weights: list[float] = []
    for idx, val in enumerate(weights_raw):
        if not _is_finite_number(val):
            raise ValidationError(f"--init-policy weight[{idx}] is not a finite number")
        fv = float(val)
        if ego_symmetric and idx not in primary_weight_idxs:
            fv = 0.0
        weights.append(fv)
    policy_id = str(payload.get("policy_id", path.stem))
    return weights, init_sha, policy_id


_OBJECTIVE_FIELD_BOUNDS: dict[str, tuple[str, float, float]] = {
    "speed_bonus_scale": ("--speed-bonus-scale", 0.0, 5.0),
    "lv_penalty": ("--lv-penalty", 0.0, 50.0),
    "lv_margin_in": ("--lv-margin-in", 0.0, 3.0),
    "worst_regime_weight": ("--worst-regime-weight", 0.0, 2.0),
    "turn_throttle_penalty": ("--turn-throttle-penalty", 0.0, 2.0),
    "enforced_world_weight": ("--enforced-world-weight", 1.0, 10.0),
}


@dataclasses.dataclass(frozen=True)
class TrainingObjectiveConfig:
    """Shared training-objective shaping knobs across scalar and batched RL trainers.

    Pass ``objective=...`` to ``train_cem``, ``train_curriculum``, or ``train_batched_stage``
    instead of combining it with legacy individual objective kwargs (mixing raises
    ``ValidationError``).
    """

    speed_bonus_scale: float = 0.25
    lv_penalty: float = 3.5
    lv_margin_in: float = 0.0
    worst_regime_weight: float = 0.35
    include_open_loop_g02: bool = False
    turn_throttle_penalty: float = 0.0
    enforced_world_weight: float = 1.0

    def __post_init__(self) -> None:
        for field_name, (_flag, lo, hi) in _OBJECTIVE_FIELD_BOUNDS.items():
            raw = getattr(self, field_name)
            if not _is_finite_number(raw) or not (lo <= float(raw) <= hi):
                raise ValidationError(
                    f"{field_name} must be in [{lo}, {hi}] (got {raw!r})"
                )
            object.__setattr__(self, field_name, float(raw))
        object.__setattr__(self, "include_open_loop_g02", bool(self.include_open_loop_g02))


def resolve_objective(
    objective: TrainingObjectiveConfig | None = None,
    *,
    speed_bonus_scale: float | None = None,
    lv_penalty: float | None = None,
    lv_margin_in: float | None = None,
    worst_regime_weight: float | None = None,
    include_open_loop_g02: bool | None = None,
    turn_throttle_penalty: float | None = None,
    enforced_world_weight: float | None = None,
) -> TrainingObjectiveConfig:
    """Resolve TrainingObjectiveConfig from either ``objective`` or legacy individual kwargs."""
    overrides = {
        "speed_bonus_scale": speed_bonus_scale,
        "lv_penalty": lv_penalty,
        "lv_margin_in": lv_margin_in,
        "worst_regime_weight": worst_regime_weight,
        "include_open_loop_g02": include_open_loop_g02,
        "turn_throttle_penalty": turn_throttle_penalty,
        "enforced_world_weight": enforced_world_weight,
    }
    provided = [name for name, val in overrides.items() if val is not None]
    if objective is not None:
        if provided:
            raise ValidationError(
                "Cannot combine objective= with legacy keyword override(s): " + ", ".join(provided)
            )
        return objective
    defaults = TrainingObjectiveConfig()
    return TrainingObjectiveConfig(
        speed_bonus_scale=defaults.speed_bonus_scale if speed_bonus_scale is None else speed_bonus_scale,
        lv_penalty=defaults.lv_penalty if lv_penalty is None else lv_penalty,
        lv_margin_in=defaults.lv_margin_in if lv_margin_in is None else lv_margin_in,
        worst_regime_weight=defaults.worst_regime_weight if worst_regime_weight is None else worst_regime_weight,
        include_open_loop_g02=defaults.include_open_loop_g02 if include_open_loop_g02 is None else bool(include_open_loop_g02),
        turn_throttle_penalty=defaults.turn_throttle_penalty if turn_throttle_penalty is None else turn_throttle_penalty,
        enforced_world_weight=defaults.enforced_world_weight if enforced_world_weight is None else enforced_world_weight,
    )


def add_objective_cli_args(parser: argparse.ArgumentParser) -> None:
    """Register shared training-objective CLI flags with unified help text."""
    defaults = TrainingObjectiveConfig()
    parser.add_argument(
        "--speed-bonus-scale",
        type=float,
        default=defaults.speed_bonus_scale,
        help=f"Completion-time reward scale for --mix-regimes / --curriculum in [0.0, 5.0] (default: {defaults.speed_bonus_scale}).",
    )
    parser.add_argument(
        "--lv-penalty",
        type=float,
        default=defaults.lv_penalty,
        help=f"Terminal enforced-lane white-line violation penalty per LV in [0.0, 50.0] (default: {defaults.lv_penalty}).",
    )
    parser.add_argument(
        "--lv-margin-in",
        type=float,
        default=defaults.lv_margin_in,
        help=f"Optional extra enforced-lane white-line guard margin in inches [0.0, 3.0] during training (enforced-lane worlds only, e.g. world-ccw-line-sq-enf-align; default: {defaults.lv_margin_in}).",
    )
    parser.add_argument(
        "--worst-regime-weight",
        type=float,
        default=defaults.worst_regime_weight,
        help=f"Worst-regime floor weight in --mix-regimes / --curriculum objective in [0.0, 2.0] (default: {defaults.worst_regime_weight}).",
    )
    parser.add_argument(
        "--include-open-loop-g02",
        action="store_true",
        help="Include open-loop sensed_g02 (pico2_loop=False, g02>0) inside --mix-regimes (requires --g02-tolerance-in > 0) or --curriculum.",
    )
    parser.add_argument(
        "--turn-throttle-penalty",
        type=float,
        default=defaults.turn_throttle_penalty,
        help=(
            f"Optional training-only per-step penalty w * |v_cmd * w_cmd| in [0.0, 2.0] applied on non-exchange "
            f"open-loop (pico2_loop=False) steps only; when > 0, also records mean_open_loop_turn_throttle in "
            f"eval_summary (under by_regime on multi-regime/multi-config runs; default: {defaults.turn_throttle_penalty}; "
            f"typical: 0.03-0.06)."
        ),
    )
    parser.add_argument(
        "--enforced-world-weight",
        type=float,
        default=defaults.enforced_world_weight,
        help=(
            f"Optional relative weight in [1.0, 10.0] for enforced-lane worlds inside regime means "
            f"(also adds an enforced-only worst-regime floor under --mix-regimes / --curriculum when > 1.0 with "
            f"mixed advisory + enforced worlds; default: {defaults.enforced_world_weight}; "
            f"typical: 2.0-3.0 paired with --lv-penalty 8-15 and --worst-regime-weight 0.5-0.75 to avoid start-box collapse)."
        ),
    )


def parse_objective_config(args: argparse.Namespace) -> TrainingObjectiveConfig:
    """Validate and construct a TrainingObjectiveConfig from parsed CLI args."""
    parsed: dict[str, Any] = {"include_open_loop_g02": bool(args.include_open_loop_g02)}
    for field_name, (flag, lo, hi) in _OBJECTIVE_FIELD_BOUNDS.items():
        raw = getattr(args, field_name)
        if not _is_finite_number(raw) or not (lo <= float(raw) <= hi):
            raise ValidationError(f"{flag} must be in [{lo}, {hi}] (got {raw})")
        parsed[field_name] = float(raw)
    return TrainingObjectiveConfig(**parsed)


def _effective_g02_tolerance(g02_tolerance_in: float, curriculum: bool) -> float:
    return float(g02_tolerance_in) if float(g02_tolerance_in) > 0.0 else (1.0 if curriculum else 0.0)


def warn_inactive_objective_flags(
    obj: TrainingObjectiveConfig,
    *,
    mix_regimes: bool,
    curriculum: bool,
    pico2_loop: bool,
    g02_tolerance_in: float,
    has_enforced_world: bool = True,
    has_advisory_world: bool = True,
    stream: Any = None,
) -> list[str]:
    """Emit non-fatal stderr warnings when opt-in objective flags have no effect."""
    out_stream = sys.stderr if stream is None else stream
    eff_g02 = _effective_g02_tolerance(g02_tolerance_in, curriculum)
    warnings: list[str] = []
    if obj.include_open_loop_g02:
        if not (mix_regimes or curriculum):
            warnings.append(
                "WARNING: --include-open-loop-g02 has no effect without "
                "--mix-regimes (with --g02-tolerance-in > 0) or --curriculum."
            )
        elif eff_g02 <= 0.0:
            warnings.append(
                "WARNING: --include-open-loop-g02 has no effect when --g02-tolerance-in is 0.0 "
                "(pass --g02-tolerance-in > 0 or --curriculum)."
            )
    if obj.turn_throttle_penalty > 0.0 and pico2_loop and not (mix_regimes or curriculum):
        warnings.append(
            "WARNING: --turn-throttle-penalty applies only to open-loop (pico2_loop=False) steps "
            "and has no effect in a closed-loop-only --pico2-loop run "
            "(omit --pico2-loop, or use --mix-regimes / --curriculum)."
        )
    if obj.lv_margin_in > 0.0 and not has_enforced_world:
        warnings.append(
            "WARNING: --lv-margin-in applies only to enforced-lane worlds and has no effect "
            "on advisory-only worlds (add --world or --also-worlds world-ccw-line-sq-enf-align)."
        )
    if obj.enforced_world_weight > 1.0:
        if not has_enforced_world:
            warnings.append(
                "WARNING: --enforced-world-weight applies only to mixed advisory + enforced-lane worlds and has no effect "
                "on advisory-only worlds (add --also-worlds world-ccw-line-sq-enf-align alongside an advisory --world)."
            )
        elif not has_advisory_world:
            warnings.append(
                "WARNING: --enforced-world-weight has no relative weighting effect when all training "
                "worlds are already enforced-lane (add --also-worlds world-ccw-line-sq-adv-align alongside enforced worlds)."
            )
    for msg in warnings:
        print(msg, file=out_stream, flush=True)
    return warnings


def format_active_calibration_hint(
    obj: TrainingObjectiveConfig,
    *,
    has_enforced_world: bool,
    has_advisory_world: bool,
    has_open_loop: bool,
    mix_regimes: bool,
) -> str:
    """Format active objective-shaping CLI flags for negative-fitness/collapse warnings."""
    knobs: list[str] = []
    if has_enforced_world:
        knobs.append("--lv-penalty")
        if obj.lv_margin_in > 0.0:
            knobs.append("--lv-margin-in")
        if has_advisory_world and obj.enforced_world_weight > 1.0:
            knobs.append("--enforced-world-weight")
    if mix_regimes:
        knobs.append("--worst-regime-weight")
    if obj.turn_throttle_penalty > 0.0 and has_open_loop:
        knobs.append("--turn-throttle-penalty")
    return " / ".join(knobs) if knobs else "shaping penalty"


def apply_objective_metadata(
    payload: dict[str, Any],
    obj: TrainingObjectiveConfig,
    *,
    mix_regimes: bool,
    curriculum: bool,
    pico2_loop: bool,
    g02_tolerance_in: float,
    has_enforced_world: bool = True,
    has_advisory_world: bool = True,
) -> None:
    """Emit active training-objective metadata keys onto a policy JSON payload."""
    defaults = TrainingObjectiveConfig()
    eff_g02 = _effective_g02_tolerance(g02_tolerance_in, curriculum)
    if has_enforced_world and abs(float(obj.lv_penalty) - defaults.lv_penalty) > 1e-9:
        payload["lv_penalty"] = round(float(obj.lv_penalty), 4)
    if (mix_regimes or curriculum) and abs(float(obj.worst_regime_weight) - defaults.worst_regime_weight) > 1e-9:
        payload["worst_regime_weight"] = round(float(obj.worst_regime_weight), 4)
    if (mix_regimes or curriculum) and abs(float(obj.speed_bonus_scale) - defaults.speed_bonus_scale) > 1e-9:
        payload["speed_bonus_scale"] = round(float(obj.speed_bonus_scale), 4)
    if obj.lv_margin_in > 0.0 and has_enforced_world:
        payload["lv_margin_in"] = round(float(obj.lv_margin_in), 4)
    if obj.include_open_loop_g02 and (mix_regimes or curriculum) and eff_g02 > 0.0:
        payload["include_open_loop_g02"] = True
    if obj.turn_throttle_penalty > 0.0 and (mix_regimes or curriculum or not pico2_loop):
        payload["turn_throttle_penalty"] = round(float(obj.turn_throttle_penalty), 4)
    if obj.enforced_world_weight > 1.0 and has_enforced_world and has_advisory_world:
        payload["enforced_world_weight"] = round(float(obj.enforced_world_weight), 4)


@dataclasses.dataclass(frozen=True)
class RegimeSpec:
    """Typed training regime specification with optional positive objective weight."""

    label: str
    sensed_mode: bool
    pico2_loop: bool
    g02_tolerance_in: float
    weight: float = 1.0

    def __post_init__(self) -> None:
        if not _is_finite_number(self.weight) or float(self.weight) <= 0.0:
            raise ValidationError(f"RegimeSpec weight for {self.label!r} must be finite and > 0.0 (got {self.weight!r})")
        object.__setattr__(self, "weight", float(self.weight))


def _build_regime_schedule(
    sensed_mode: bool,
    pico2_loop: bool,
    g02_tolerance_in: float,
    mix_regimes: bool,
    include_open_loop_g02: bool = False,
) -> list[tuple[str, bool, bool, float]]:
    if not mix_regimes:
        return [("single", sensed_mode, pico2_loop, g02_tolerance_in)]
    schedule: list[tuple[str, bool, bool, float]] = [
        ("sensed_nom", True, False, 0.0),
    ]
    if include_open_loop_g02 and g02_tolerance_in > 0.0:
        schedule.append(("sensed_g02", True, False, g02_tolerance_in))
    schedule.append(("sensed_pico2", True, True, 0.0))
    if g02_tolerance_in > 0.0:
        schedule.append(("sensed_pico2_g02", True, True, g02_tolerance_in))
    return schedule


def build_weighted_regime_schedule(
    sensed_mode: bool,
    pico2_loop: bool,
    g02_tolerance_in: float,
    mix_regimes: bool,
    include_open_loop_g02: bool = False,
    regime_weights: dict[str, float] | None = None,
) -> list[RegimeSpec]:
    """Build typed weighted RegimeSpec schedule wrapping ``_build_regime_schedule``.

    Valid regime label keys in ``regime_weights`` are ``"single"`` (when ``mix_regimes=False``)
    or ``"sensed_nom"``, ``"sensed_g02"``, ``"sensed_pico2"``, and ``"sensed_pico2_g02"``
    (when ``mix_regimes=True``). Every value in ``regime_weights`` is validated upfront to be
    finite and ``> 0.0`` (even for labels inactive in the current schedule); unmatched valid keys
    are ignored. ``RegimeSpec.weight`` scales ``mean_all`` while leaving ``worst_reg`` unweighted.
    """
    raw = _build_regime_schedule(
        sensed_mode,
        pico2_loop,
        g02_tolerance_in,
        mix_regimes,
        include_open_loop_g02=include_open_loop_g02,
    )
    if regime_weights is not None:
        for rw_lbl, raw_w in regime_weights.items():
            if not _is_finite_number(raw_w) or float(raw_w) <= 0.0:
                raise ValidationError(f"Regime weight for {rw_lbl!r} must be finite and > 0.0 (got {raw_w!r})")
    specs: list[RegimeSpec] = []
    for lbl, s_flag, p2_flag, g02 in raw:
        wt = float(regime_weights[lbl]) if (regime_weights is not None and lbl in regime_weights) else 1.0
        specs.append(RegimeSpec(lbl, s_flag, p2_flag, g02, wt))
    return specs


_RegimeEntry = tuple[RegimeSpec, list[WorldInstance]] | tuple[str, bool, bool, float, list[WorldInstance]]


def _unpack_regime_entry(entry: _RegimeEntry) -> tuple[RegimeSpec, list[WorldInstance]]:
    if len(entry) == 2 and isinstance(entry[0], RegimeSpec):
        return entry[0], entry[1]
    lbl, s_flag, p2_flag, g02, worlds = entry  # type: ignore[misc]
    return RegimeSpec(str(lbl), bool(s_flag), bool(p2_flag), float(g02), 1.0), worlds


def _score_candidate_regimes(
    weights: list[float],
    regime_specs: Sequence[_RegimeEntry],
    robot_cfg: dict[str, Any],
    *,
    max_steps: int,
    master_seed: int,
    rigid_walls: bool,
    nuisance_weight_idxs: list[int],
    arch: str,
    hidden_dim: int,
    mix_regimes: bool,
    objective: TrainingObjectiveConfig = TrainingObjectiveConfig(),
) -> float:
    obj = objective
    is_mlp = (arch == "mlp")
    reg_coeff = 0.015 if is_mlp else 0.25
    w_enf = float(obj.enforced_world_weight)
    if not mix_regimes:
        spec, worlds = _unpack_regime_entry(regime_specs[0])
        w_sum_r = 0.0
        w_tot = 0.0
        for idx, wi in enumerate(worlds):
            r_val = run_episode(
                weights,
                wi,
                robot_cfg,
                max_steps=max_steps,
                noise_seed_offset=master_seed + idx,
                rigid_walls=rigid_walls,
                arch=arch,
                hidden_dim=hidden_dim,
                sensed_mode=spec.sensed_mode,
                pico2_loop=spec.pico2_loop,
                lv_penalty=obj.lv_penalty,
                lv_margin_in=obj.lv_margin_in,
                turn_throttle_penalty=obj.turn_throttle_penalty,
            )["reward"]
            wi_w = w_enf if wi.lane_rule == "enforced" else 1.0
            w_sum_r += wi_w * r_val
            w_tot += wi_w
        ep_sum = len(worlds) * (w_sum_r / max(1e-12, w_tot))
        reg = reg_coeff * len(worlds) * sum(weights[j] * weights[j] for j in nuisance_weight_idxs)
        return ep_sum - reg

    unpacked = [_unpack_regime_entry(entry) for entry in regime_specs]
    regime_means: list[float] = []
    regime_wts: list[float] = []
    worst_candidates: list[float] = []
    n_worlds_per_regime = max(1, len(unpacked[0][1]))
    for r_idx, (spec, worlds) in enumerate(unpacked):
        w_sum = 0.0
        w_tot = 0.0
        enf_objs: list[float] = []
        for idx, wi in enumerate(worlds):
            res = run_episode(
                weights,
                wi,
                robot_cfg,
                max_steps=max_steps,
                noise_seed_offset=master_seed + r_idx * 131 + idx,
                rigid_walls=rigid_walls,
                arch=arch,
                hidden_dim=hidden_dim,
                sensed_mode=spec.sensed_mode,
                pico2_loop=spec.pico2_loop,
                lv_penalty=obj.lv_penalty,
                lv_margin_in=obj.lv_margin_in,
                turn_throttle_penalty=obj.turn_throttle_penalty,
            )
            speed_bonus = obj.speed_bonus_scale * max(0.0, 130.0 - res["finish_s"]) if res["completed"] > 0.5 else 0.0
            ep_obj = res["reward"] + speed_bonus
            is_enf = (wi.lane_rule == "enforced")
            wi_w = w_enf if is_enf else 1.0
            w_sum += wi_w * ep_obj
            w_tot += wi_w
            if is_enf:
                enf_objs.append(ep_obj)
        reg_mean = w_sum / max(1e-12, w_tot)
        regime_means.append(reg_mean)
        regime_wts.append(float(spec.weight))
        worst_candidates.append(reg_mean)
        if w_enf > 1.0 and 0 < len(enf_objs) < len(worlds):
            worst_candidates.append(sum(enf_objs) / len(enf_objs))
    mean_all = sum(m * wt for m, wt in zip(regime_means, regime_wts)) / max(1e-12, sum(regime_wts))
    worst_reg = min(worst_candidates)
    reg = reg_coeff * n_worlds_per_regime * sum(weights[j] * weights[j] for j in nuisance_weight_idxs)
    return n_worlds_per_regime * (mean_all + obj.worst_regime_weight * worst_reg) - reg


_WORKER_EVAL_CTX: dict[str, Any] = {}


def _init_eval_worker(ctx: dict[str, Any]) -> None:
    _WORKER_EVAL_CTX.clear()
    _WORKER_EVAL_CTX.update(ctx)


def _eval_candidate_worker(weights: list[float]) -> float:
    return _score_candidate_regimes(
        weights,
        _WORKER_EVAL_CTX["regime_specs"],
        _WORKER_EVAL_CTX["robot_cfg"],
        max_steps=_WORKER_EVAL_CTX["max_steps"],
        master_seed=_WORKER_EVAL_CTX["master_seed"],
        rigid_walls=_WORKER_EVAL_CTX["rigid_walls"],
        nuisance_weight_idxs=_WORKER_EVAL_CTX["nuisance_weight_idxs"],
        arch=_WORKER_EVAL_CTX.get("arch", "linear"),
        hidden_dim=int(_WORKER_EVAL_CTX.get("hidden_dim", 0)),
        mix_regimes=bool(_WORKER_EVAL_CTX.get("mix_regimes", False)),
        objective=_WORKER_EVAL_CTX["objective"],
    )


def _policy_weight_groups(
    arch: str,
    hidden_dim: int,
    ego_symmetric: bool,
) -> tuple[int, set[int], list[int]]:
    is_mlp = (arch == "mlp")
    if is_mlp:
        n = mlp_weight_count(hidden_dim)
        w1_end = hidden_dim * OBS_LEN
        b2_w_idx = n - 1
        if ego_symmetric:
            mlp_ego_feats = {4, 5, 6, 7, 8, 15, 17}
            primary_weight_idxs: set[int] = {
                j for j in range(n)
                if (j < w1_end and (j % OBS_LEN) in mlp_ego_feats)
                or (w1_end <= j < b2_w_idx)
            }
        else:
            primary_weight_idxs = set(range(n))
        nuisance_weight_idxs = list(primary_weight_idxs)
        return n, primary_weight_idxs, nuisance_weight_idxs
    n = POLICY_WEIGHT_COUNT
    v_primary_idxs = {4, 6, 15, 17, OBS_LEN}
    w_primary_idxs = {5, 7, 8}
    primary_weight_idxs = set(v_primary_idxs) | {OBS_LEN + 1 + k for k in w_primary_idxs}
    nuisance_weight_idxs = [j for j in range(POLICY_WEIGHT_COUNT) if j not in primary_weight_idxs]
    return n, primary_weight_idxs, nuisance_weight_idxs


def train_cem(
    catalog: dict[str, Any],
    world_id: str,
    robot_cfg: dict[str, Any],
    *,
    generations: int,
    population: int,
    master_seed: int,
    obstacle_preset: str = "world_default",
    max_steps: int = MAX_EPISODE_STEPS,
    rigid_walls: bool = True,
    train_seeds: tuple[int, ...] = TRAIN_SEEDS,
    extra_world_ids: tuple[str, ...] = (),
    ego_symmetric: bool = False,
    antithetic: bool = True,
    workers: int = 1,
    arch: str = "linear",
    hidden_dim: int = DEFAULT_MLP_HIDDEN_DIM,
    sensed_mode: bool = False,
    pico2_loop: bool = False,
    g02_tolerance_in: float = 0.0,
    pit_rail_height_mm: float = DEFAULT_PIT_RAIL_HEIGHT_MM,
    init_weights: list[float] | None = None,
    init_std: float | None = None,
    mix_regimes: bool = False,
    speed_bonus_scale: float | None = None,
    lv_penalty: float | None = None,
    lv_margin_in: float | None = None,
    worst_regime_weight: float | None = None,
    include_open_loop_g02: bool | None = None,
    turn_throttle_penalty: float | None = None,
    enforced_world_weight: float | None = None,
    objective: TrainingObjectiveConfig | None = None,
) -> tuple[list[float], list[dict[str, float]], dict[str, float]]:
    """Run deterministic domain-randomized CEM over train_seeds, then evaluate on EVAL_SEEDS.

    Pass either ``objective=TrainingObjectiveConfig(...)`` or legacy individual objective kwargs
    (combining both raises ``ValidationError``).
    """
    obj = resolve_objective(
        objective,
        speed_bonus_scale=speed_bonus_scale,
        lv_penalty=lv_penalty,
        lv_margin_in=lv_margin_in,
        worst_regime_weight=worst_regime_weight,
        include_open_loop_g02=include_open_loop_g02,
        turn_throttle_penalty=turn_throttle_penalty,
        enforced_world_weight=enforced_world_weight,
    )
    gates = evaluate_robot_gates(robot_cfg)
    all_world_ids = (world_id,) + tuple(w for w in extra_world_ids if w != world_id)
    regime_schedule = build_weighted_regime_schedule(
        sensed_mode, pico2_loop, g02_tolerance_in, mix_regimes,
        include_open_loop_g02=obj.include_open_loop_g02,
    )

    train_worlds_cache: dict[float, list[WorldInstance]] = {}
    eval_worlds_cache: dict[float, list[WorldInstance]] = {}
    regime_specs: list[tuple[RegimeSpec, list[WorldInstance]]] = []
    eval_regime_specs: list[tuple[RegimeSpec, list[WorldInstance]]] = []
    for spec in regime_schedule:
        r_g02 = spec.g02_tolerance_in
        if r_g02 not in train_worlds_cache:
            train_worlds_cache[r_g02] = [
                WorldInstance(
                    catalog,
                    wid,
                    robot_cfg,
                    gates,
                    seed=s,
                    master_seed=master_seed + w_idx * 997,
                    obstacle_preset=obstacle_preset,
                    g02_tolerance_in=r_g02,
                    pit_rail_height_mm=pit_rail_height_mm,
                )
                for w_idx, wid in enumerate(all_world_ids)
                for s in train_seeds
            ]
            eval_worlds_cache[r_g02] = [
                WorldInstance(
                    catalog,
                    wid,
                    robot_cfg,
                    gates,
                    seed=s,
                    master_seed=master_seed + w_idx * 997,
                    obstacle_preset=obstacle_preset,
                    g02_tolerance_in=r_g02,
                    pit_rail_height_mm=pit_rail_height_mm,
                )
                for w_idx, wid in enumerate(all_world_ids)
                for s in EVAL_SEEDS
            ]
        regime_specs.append((spec, train_worlds_cache[r_g02]))
        eval_regime_specs.append((spec, eval_worlds_cache[r_g02]))

    is_mlp = (arch == "mlp")
    eff_hidden = int(hidden_dim) if is_mlp else 0
    n, primary_weight_idxs, nuisance_weight_idxs = _policy_weight_groups(arch, eff_hidden, ego_symmetric)

    def _fitness(w: list[float]) -> float:
        return _score_candidate_regimes(
            w,
            regime_specs,
            robot_cfg,
            max_steps=max_steps,
            master_seed=master_seed,
            rigid_walls=rigid_walls,
            nuisance_weight_idxs=nuisance_weight_idxs,
            arch=arch,
            hidden_dim=eff_hidden,
            mix_regimes=mix_regimes,
            objective=obj,
        )

    rng = random.Random(master_seed)
    if init_weights is not None:
        if len(init_weights) != n:
            raise ValidationError(f"init_weights length {len(init_weights)} != expected {n}")
        mean = [float(init_weights[j]) if (not ego_symmetric or j in primary_weight_idxs) else 0.0 for j in range(n)]
        warm_std = float(init_std) if init_std is not None else 0.35
        if is_mlp:
            std = [
                (0.0 if (ego_symmetric and j not in primary_weight_idxs) else (warm_std if j in primary_weight_idxs else min(0.05, warm_std * 0.25)))
                for j in range(n)
            ]
        else:
            std = [
                warm_std if j in primary_weight_idxs else (0.0 if ego_symmetric else min(0.02, warm_std * 0.1))
                for j in range(n)
            ]
    else:
        mean = [0.0] * n
        if is_mlp:
            w1_end = eff_hidden * OBS_LEN
            b1_end = w1_end + eff_hidden
            ego_feat_idxs = {4, 5, 6, 7, 8, 15, 17} if ego_symmetric else {4, 5, 6, 7, 8, 9, 15, 17}
            std = []
            for j in range(n):
                if ego_symmetric and j not in primary_weight_idxs:
                    std.append(0.0)
                elif j < w1_end:
                    feat = j % OBS_LEN
                    std.append((float(init_std) if init_std is not None else 0.45) if feat in ego_feat_idxs else 0.08)
                elif j < b1_end:
                    std.append(min(0.25, float(init_std)) if init_std is not None else 0.25)
                else:
                    std.append(float(init_std) if init_std is not None else 0.45)
        else:
            pri_std = float(init_std) if init_std is not None else 0.90
            std = [
                pri_std if j in primary_weight_idxs else (0.0 if ego_symmetric else 0.03)
                for j in range(n)
            ]
    best_weights = list(mean)
    best_fitness = _fitness(mean)
    if init_weights is not None and best_fitness < 0.0:
        has_enf = any(wi.lane_rule == "enforced" for _sp, ws in regime_specs for wi in ws)
        has_adv = any(wi.lane_rule != "enforced" for _sp, ws in regime_specs for wi in ws)
        has_ol = any(not sp.pico2_loop for sp, _ws in regime_specs)
        knob_hint = format_active_calibration_hint(
            obj,
            has_enforced_world=has_enf,
            has_advisory_world=has_adv,
            has_open_loop=has_ol,
            mix_regimes=mix_regimes,
        )
        print(
            f"WARNING: [train_cem] initial/warm-start weights evaluated to negative fitness ({best_fitness:.2f}); "
            f"check {knob_hint} calibration to avoid start-box collapse.",
            file=sys.stderr,
            flush=True,
        )
    curve: list[dict[str, float]] = []

    elite_n = max(1, min(ELITE_COUNT, population))
    pair_count = population // 2
    has_odd = (population % 2) == 1
    eff_workers = max(1, int(workers))
    pool: concurrent.futures.ProcessPoolExecutor | None = None
    if eff_workers > 1:
        pool = concurrent.futures.ProcessPoolExecutor(
            max_workers=eff_workers,
            initializer=_init_eval_worker,
            initargs=({
                "regime_specs": regime_specs,
                "robot_cfg": robot_cfg,
                "max_steps": max_steps,
                "master_seed": master_seed,
                "rigid_walls": rigid_walls,
                "nuisance_weight_idxs": nuisance_weight_idxs,
                "arch": arch,
                "hidden_dim": eff_hidden,
                "mix_regimes": mix_regimes,
                "objective": obj,
            },),
        )
    try:
        for gen in range(generations):
            candidates = [best_weights]
            if antithetic:
                # Antithetic (mirrored) Gaussian sampling keeps zero-mean unbiased while avoiding random sign lock-in.
                for _ in range(pair_count):
                    eps = [rng.gauss(0.0, std[j]) if std[j] > 0.0 else 0.0 for j in range(n)]
                    candidates.append([mean[j] + eps[j] for j in range(n)])
                    candidates.append([mean[j] - eps[j] for j in range(n)])
                if has_odd:
                    candidates.append([mean[j] + (rng.gauss(0.0, std[j]) if std[j] > 0.0 else 0.0) for j in range(n)])
            else:
                for _ in range(population):
                    candidates.append([mean[j] + (rng.gauss(0.0, std[j]) if std[j] > 0.0 else 0.0) for j in range(n)])
            if pool is not None:
                scores = list(pool.map(_eval_candidate_worker, candidates))
                scored = sorted(zip(scores, candidates), key=lambda item: -item[0])
            else:
                scored = sorted(((_fitness(c), c) for c in candidates), key=lambda item: -item[0])
            if scored[0][0] > best_fitness:
                best_fitness = scored[0][0]
                best_weights = list(scored[0][1])
            elite = [c for _, c in scored[:elite_n]]
            mean = [sum(c[j] for c in elite) / elite_n for j in range(n)]
            variance = [sum((c[j] - mean[j]) ** 2 for c in elite) / elite_n for j in range(n)]
            std = [
                (max(MIN_STD, math.sqrt(variance[j])) if (not ego_symmetric or j in primary_weight_idxs) else 0.0)
                for j in range(n)
            ]
            curve.append({
                "generation": gen,
                "best_fitness": round(best_fitness, 4),
                "mean_elite_fitness": round(sum(s for s, _ in scored[:elite_n]) / elite_n, 4),
            })
    finally:
        if pool is not None:
            pool.shutdown(wait=True)

    final_weights = [round(w, 6) for w in best_weights]
    eval_runs: list[dict[str, float]] = []
    eval_enf_lvs: list[float] = []
    eval_by_regime: dict[str, dict[str, float]] = {}
    for r_idx, (spec, e_worlds) in enumerate(eval_regime_specs):
        r_runs = [
            run_episode(
                final_weights,
                wi,
                robot_cfg,
                max_steps=max_steps,
                noise_seed_offset=master_seed + 1000 + (r_idx * 131 if mix_regimes else 0) + idx,
                rigid_walls=rigid_walls,
                arch=arch,
                hidden_dim=eff_hidden,
                sensed_mode=spec.sensed_mode,
                pico2_loop=spec.pico2_loop,
                lv_penalty=obj.lv_penalty,
            )
            for idx, wi in enumerate(e_worlds)
        ]
        eval_runs.extend(r_runs)
        r_enf_lvs = [r["line_violations"] for wi, r in zip(e_worlds, r_runs) if wi.lane_rule == "enforced"]
        eval_enf_lvs.extend(r_enf_lvs)
        if mix_regimes:
            rm = len(r_runs)
            reg_entry: dict[str, float] = {
                "episode_count": rm,
                "mean_reward": round(sum(r["reward"] for r in r_runs) / rm, 4),
                "mean_score": round(sum(r["score"] for r in r_runs) / rm, 4),
                "mean_laps": round(sum(r["laps"] for r in r_runs) / rm, 4),
                "completion_rate": round(sum(r["completed"] for r in r_runs) / rm, 4),
                "mean_finish_s": round(sum(r["finish_s"] for r in r_runs) / rm, 3),
            }
            if r_enf_lvs:
                reg_entry["mean_enforced_line_violations"] = round(sum(r_enf_lvs) / len(r_enf_lvs), 4)
            if obj.turn_throttle_penalty > 0.0 and not spec.pico2_loop:
                reg_entry["mean_open_loop_turn_throttle"] = round(
                    sum(r["mean_open_loop_turn_throttle"] for r in r_runs) / rm, 4
                )
            eval_by_regime[spec.label] = reg_entry
    m = len(eval_runs)
    eval_summary: dict[str, Any] = {
        "episode_count": m,
        "mean_reward": round(sum(r["reward"] for r in eval_runs) / m, 4),
        "mean_score": round(sum(r["score"] for r in eval_runs) / m, 4),
        "mean_laps": round(sum(r["laps"] for r in eval_runs) / m, 4),
        "mean_progress_in": round(sum(r["progress_in"] for r in eval_runs) / m, 4),
        "completion_rate": round(sum(r["completed"] for r in eval_runs) / m, 4),
        "mean_wall_contacts": round(sum(r["wall_contacts"] for r in eval_runs) / m, 4),
        "mean_vehicle_contacts": round(sum(r["vehicle_contacts"] for r in eval_runs) / m, 4),
    }
    if eval_enf_lvs:
        eval_summary["mean_enforced_line_violations"] = round(sum(eval_enf_lvs) / len(eval_enf_lvs), 4)
    if mix_regimes:
        eval_summary["by_regime"] = eval_by_regime
    elif obj.turn_throttle_penalty > 0.0 and eval_regime_specs and not eval_regime_specs[0][0].pico2_loop:
        eval_summary["mean_open_loop_turn_throttle"] = round(
            sum(r["mean_open_loop_turn_throttle"] for r in eval_runs) / m, 4
        )
    return final_weights, curve, eval_summary


def train_curriculum(
    catalog: dict[str, Any],
    world_id: str,
    robot_cfg: dict[str, Any],
    *,
    generations: int,
    population: int,
    master_seed: int,
    obstacle_preset: str = "world_default",
    max_steps: int = MAX_EPISODE_STEPS,
    rigid_walls: bool = True,
    train_seeds: tuple[int, ...] = TRAIN_SEEDS,
    extra_world_ids: tuple[str, ...] = (),
    ego_symmetric: bool = False,
    antithetic: bool = True,
    workers: int = 1,
    arch: str = "linear",
    hidden_dim: int = DEFAULT_MLP_HIDDEN_DIM,
    g02_tolerance_in: float = 1.0,
    pit_rail_height_mm: float = DEFAULT_PIT_RAIL_HEIGHT_MM,
    init_weights: list[float] | None = None,
    init_std: float | None = None,
    speed_bonus_scale: float | None = None,
    lv_penalty: float | None = None,
    lv_margin_in: float | None = None,
    worst_regime_weight: float | None = None,
    include_open_loop_g02: bool | None = None,
    turn_throttle_penalty: float | None = None,
    enforced_world_weight: float | None = None,
    objective: TrainingObjectiveConfig | None = None,
) -> tuple[list[float], list[dict[str, float]], dict[str, Any], list[dict[str, Any]]]:
    """3-stage curriculum: Stage 1 (nominal sensed) -> Stage 2 (+pico2 mix) -> Stage 3 (+G02 full mix).

    Pass either ``objective=TrainingObjectiveConfig(...)`` or legacy individual objective kwargs
    (combining both raises ``ValidationError``).
    """
    obj = resolve_objective(
        objective,
        speed_bonus_scale=speed_bonus_scale,
        lv_penalty=lv_penalty,
        lv_margin_in=lv_margin_in,
        worst_regime_weight=worst_regime_weight,
        include_open_loop_g02=include_open_loop_g02,
        turn_throttle_penalty=turn_throttle_penalty,
        enforced_world_weight=enforced_world_weight,
    )
    eff_g02 = g02_tolerance_in if g02_tolerance_in > 0.0 else 1.0
    if generations >= 3:
        g1 = max(1, int(round(generations * 0.25)))
        g2 = max(1, int(round(generations * 0.35)))
        g3 = max(1, generations - g1 - g2)
        stages_def = [
            ("stage1_sensed_nominal", g1, False, 0.0, False, init_std),
            ("stage2_nom_pico2_mix", g2, True, 0.0, True, 0.35 if init_std is None else min(0.45, init_std)),
            ("stage3_full_g02_mix", g3, True, eff_g02, True, 0.25 if init_std is None else min(0.30, init_std)),
        ]
    elif generations == 2:
        stages_def = [
            ("stage1_sensed_nominal", 1, False, 0.0, False, init_std),
            ("stage3_full_g02_mix", 1, True, eff_g02, True, 0.30 if init_std is None else min(0.35, init_std)),
        ]
    else:
        stages_def = [
            ("stage3_full_g02_mix", 1, True, eff_g02, True, init_std),
        ]

    cur_weights = init_weights
    all_curve: list[dict[str, float]] = []
    stage_reports: list[dict[str, Any]] = []
    last_eval: dict[str, Any] = {}
    gen_offset = 0
    for s_idx, (s_name, s_gens, s_pico2, s_g02, s_mix, s_std) in enumerate(stages_def):
        w_out, s_curve, s_eval = train_cem(
            catalog,
            world_id,
            robot_cfg,
            generations=s_gens,
            population=population,
            master_seed=master_seed + s_idx * 4099,
            obstacle_preset=obstacle_preset,
            max_steps=max_steps,
            rigid_walls=rigid_walls,
            train_seeds=train_seeds,
            extra_world_ids=extra_world_ids,
            ego_symmetric=ego_symmetric,
            antithetic=antithetic,
            workers=workers,
            arch=arch,
            hidden_dim=hidden_dim,
            sensed_mode=True,
            pico2_loop=s_pico2,
            g02_tolerance_in=s_g02,
            pit_rail_height_mm=pit_rail_height_mm,
            init_weights=cur_weights,
            init_std=s_std,
            mix_regimes=s_mix,
            objective=obj,
        )
        for pt in s_curve:
            all_curve.append({
                "generation": gen_offset + int(pt["generation"]),
                "best_fitness": float(pt["best_fitness"]),
                "mean_elite_fitness": float(pt["mean_elite_fitness"]),
            })
        gen_offset += len(s_curve)
        cur_weights = w_out
        last_eval = s_eval
        stage_reports.append({
            "stage": s_name,
            "generations": s_gens,
            "pico2_loop": s_pico2,
            "g02_tolerance_in": round(s_g02, 4),
            "mix_regimes": s_mix,
            "eval_mean_reward": s_eval["mean_reward"],
            "eval_mean_score": s_eval["mean_score"],
            "eval_completion_rate": s_eval["completion_rate"],
        })
    assert cur_weights is not None
    return cur_weights, all_curve, last_eval, stage_reports


# ---------------------------------------------------------------------------
# Parametric MuJoCo 4.1.0 MJCF XML Emitter
# ---------------------------------------------------------------------------

def build_parametric_mjcf(cfg: dict[str, Any]) -> str:
    """Emit a self-contained MuJoCo 4.1.0 XML matching the customized robot-config/1."""
    gates = evaluate_robot_gates(cfg)
    model_name = "modular_stockcar_robot"
    root_name = f"{model_name}_root"

    width_m = float(cfg["chassis_width_in"]) * IN_TO_M
    length_m = float(cfg["chassis_length_in"]) * IN_TO_M
    half_wid_m = 0.5 * width_m
    half_len_m = 0.5 * length_m
    deck_h_m = float(cfg["deck_height_mm"]) * 0.001
    wheel_r_m = 0.5 * float(cfg["wheel_diameter_mm"]) * 0.001
    half_ww_m = 0.5 * float(cfg["wheel_width_mm"]) * 0.001
    half_track_m = 0.5 * float(cfg["track_mm"]) * 0.001
    mu = float(cfg["surface_mu"])
    has_pickup = bool(cfg["has_pickup"])

    # Allocate positive mass across every collision geom so body mass sum == total_mass_kg
    wheel_mass_kg = float(cfg["wheel_mass_g"]) * 0.001
    motor_mass_kg = float(cfg["motor_mass_g"]) * 0.001
    chassis_mass_kg = float(cfg["chassis_mass_kg"])
    elec_mass_kg = float(cfg["electronics_mass_kg"])
    sensor_mass_kg = float(cfg["sensor_mass_kg"])
    mech_mass_kg = float(cfg["mechanism_mass_kg"])

    base_non_wheel = chassis_mass_kg + elec_mass_kg + 2.0 * motor_mass_kg + sensor_mass_kg
    caster_mass = min(0.015, 0.05 * base_non_wheel)
    skid_mass = min(0.005, 0.02 * base_non_wheel)
    if has_pickup:
        support_mass = caster_mass + 2.0 * skid_mass
    else:
        support_mass = 2.0 * caster_mass

    # Ensure pickup bodies always have strictly positive mass if has_pickup is true
    extra_mech_reserve = 0.0
    if has_pickup and mech_mass_kg < 0.01:
        extra_mech_reserve = min(0.01, 0.05 * base_non_wheel)
    eff_mech_mass = mech_mass_kg + extra_mech_reserve

    remaining_chassis = max(1e-4, base_non_wheel - support_mass - extra_mech_reserve)
    tower_mass = max(min(remaining_chassis * 0.45, max(0.02, elec_mass_kg + sensor_mass_kg)), 1e-4)
    if tower_mass >= remaining_chassis:
        tower_mass = 0.3 * remaining_chassis
    deck_mass = max(1e-4, remaining_chassis - tower_mass)

    # Spawn z_chassis above top of floor slab (z=0.020 m) with 0.5 mm clearance -> ncon == 0 at qpos0
    z_floor_top = 0.020
    z_chassis = z_floor_top + wheel_r_m + 0.0005
    r_caster = min(0.012, max(0.002, 0.8 * wheel_r_m))
    z_caster_local = -wheel_r_m + r_caster
    r_skid = min(0.010, max(0.002, 0.7 * wheel_r_m))
    z_skid_local = -wheel_r_m + r_skid + 0.002

    deck_half_t = 0.006
    z_deck_bottom_local = max(-wheel_r_m + 0.014, -wheel_r_m + 0.5 * deck_h_m)
    z_deck_local = z_deck_bottom_local + deck_half_t
    tower_half_x = min(0.065, max(0.015, 0.35 * length_m))
    tower_half_y = min(0.075, max(0.015, 0.35 * width_m))
    tower_half_z = 0.024
    z_tower_local = z_deck_local + deck_half_t + tower_half_z

    voltage_ratio = float(cfg["source_voltage_v"]) / max(1e-6, float(cfg["motor_voltage_v"]))
    stall_torque_nm = float(cfg["motor_stall_kg_cm"]) * 0.0980665
    stall_a = max(1e-6, float(cfg["motor_stall_a"]))
    no_load_a = min(float(cfg["motor_no_load_a"]), stall_a - 1e-6)
    kt = stall_torque_nm / max(1e-6, stall_a - no_load_a)
    max_curr = min(float(cfg["driver_current_limit_a"]), stall_a * voltage_ratio)
    motor_limit_nm = max(0.05, kt * max(0.0, max_curr - no_load_a))

    if cfg["chassis_shape"] == "round":
        deck_vis_geom = (
            f'        <geom name="chassis_deck_vis" class="visual" type="cylinder"\n'
            f'              pos="0 0 {z_deck_local:.6f}" size="{half_wid_m:.6f} {deck_half_t:.6f}" material="mat_chassis_alu"/>'
        )
        deck_col_geom = (
            f'        <geom name="chassis_deck_col" class="collision" type="cylinder"\n'
            f'              pos="0 0 {z_deck_local:.6f}" size="{half_wid_m:.6f} {deck_half_t:.6f}" mass="{deck_mass:.6f}"\n'
            f'              rgba="0.20 0.75 0.35 0.50"/>'
        )
    else:
        deck_vis_geom = (
            f'        <geom name="chassis_deck_vis" class="visual" type="box"\n'
            f'              pos="0 0 {z_deck_local:.6f}" size="{half_len_m:.6f} {half_wid_m:.6f} {deck_half_t:.6f}" material="mat_chassis_alu"/>'
        )
        deck_col_geom = (
            f'        <geom name="chassis_deck_col" class="collision" type="box"\n'
            f'              pos="0 0 {z_deck_local:.6f}" size="{half_len_m:.6f} {half_wid_m:.6f} {deck_half_t:.6f}" mass="{deck_mass:.6f}"\n'
            f'              rgba="0.20 0.75 0.35 0.50"/>'
        )

    max_skid_y = max(0.015, 0.45 * width_m)
    min_skid_y = min(0.025, max_skid_y)
    skid_z_y = _clamp(max(0.050, 0.5 * (float(cfg["intake_width_mm"]) * 0.001) + 0.006), min_skid_y, max_skid_y)
    if has_pickup:
        support_geoms = f"""        <geom name="front_skid_left_vis" class="visual" type="sphere"
              pos="{0.38 * length_m:.6f} {skid_z_y:.6f} {z_skid_local:.6f}" size="{r_skid:.6f}" material="mat_caster_steel"/>
        <geom name="front_skid_left_col" class="collision" type="sphere"
              pos="{0.38 * length_m:.6f} {skid_z_y:.6f} {z_skid_local:.6f}" size="{r_skid:.6f}" mass="{skid_mass:.6f}"
              friction="0.04 0.001 0.0001" rgba="0.25 0.55 0.90 0.45"/>
        <geom name="front_skid_right_vis" class="visual" type="sphere"
              pos="{0.38 * length_m:.6f} {-skid_z_y:.6f} {z_skid_local:.6f}" size="{r_skid:.6f}" material="mat_caster_steel"/>
        <geom name="front_skid_right_col" class="collision" type="sphere"
              pos="{0.38 * length_m:.6f} {-skid_z_y:.6f} {z_skid_local:.6f}" size="{r_skid:.6f}" mass="{skid_mass:.6f}"
              friction="0.04 0.001 0.0001" rgba="0.25 0.55 0.90 0.45"/>"""
        contact_support_pairs = """    <pair name="skid_l_floor_pair" geom1="front_skid_left_col" geom2="arena_floor_slab_col" condim="4" friction="0.04 0.001 0.0001" solref="0.008 1" solimp="0.92 0.98 0.001"/>
    <pair name="skid_r_floor_pair" geom1="front_skid_right_col" geom2="arena_floor_slab_col" condim="4" friction="0.04 0.001 0.0001" solref="0.008 1" solimp="0.92 0.98 0.001"/>"""

        tine_x = max(0.025, min(0.082, half_len_m - 0.015))
        gate_x = tine_x + 0.042
        max_gate_y = max(0.012, 0.42 * width_m)
        min_gate_y = min(0.025, max_gate_y)
        gate_half_y = _clamp(0.5 * (float(cfg["intake_width_mm"]) * 0.001) - 0.012, min_gate_y, max_gate_y)
        lift_z_local = -wheel_r_m + 0.018
        gate_travel_m = max(0.042, float(cfg["gate_travel_mm"]) * 0.001)
        carriage_mass = 0.7 * eff_mech_mass
        gate_mass = 0.3 * eff_mech_mass
        pickup_bodies = f"""
        <body name="lift_carriage" pos="{tine_x:.6f} 0 {lift_z_local:.6f}">
          <joint name="fork_lift_slide" type="slide" axis="0 0 1" range="0.0 0.120"
                 damping="18.0" armature="0.05" frictionloss="0.02"/>
          <geom name="fork_tine_left_vis" class="visual" type="box"
                pos="0 0.011 0.002" size="0.036 0.004 0.002" material="mat_pickup_amber"/>
          <geom name="fork_tine_left_col" class="collision" type="box"
                pos="0 0.011 0.002" size="0.036 0.004 0.002" mass="{0.5 * carriage_mass:.6f}"
                rgba="0.95 0.55 0.15 0.50"/>
          <geom name="fork_tine_right_vis" class="visual" type="box"
                pos="0 -0.011 0.002" size="0.036 0.004 0.002" material="mat_pickup_amber"/>
          <geom name="fork_tine_right_col" class="collision" type="box"
                pos="0 -0.011 0.002" size="0.036 0.004 0.002" mass="{0.5 * carriage_mass:.6f}"
                rgba="0.95 0.55 0.15 0.50"/>
          <site name="tire_pocket_site" class="site_anchor" type="box"
                pos="0 0 0.016" size="0.034 0.034 0.012" rgba="0.95 0.25 0.25 0.35"/>
        </body>

        <body name="front_retention_gate" pos="{gate_x:.6f} 0 {lift_z_local + 0.016:.6f}">
          <joint name="gate_stroke_slide" type="slide" axis="0 0 1" range="0.0 {gate_travel_m:.6f}"
                 damping="12.0" armature="0.02" frictionloss="0.01"/>
          <geom name="front_gate_bar_vis" class="visual" type="box"
                pos="0 0 0" size="0.003 {gate_half_y:.6f} 0.012" material="mat_gate_coral"/>
          <geom name="front_gate_bar_col" class="collision" type="box"
                pos="0 0 0" size="0.003 {gate_half_y:.6f} 0.012" mass="{gate_mass:.6f}"
                rgba="0.95 0.55 0.15 0.50"/>
        </body>"""
        pickup_excludes = """    <exclude name="chassis_carriage_exclude" body1="robot_chassis" body2="lift_carriage"/>
    <exclude name="chassis_gate_exclude" body1="robot_chassis" body2="front_retention_gate"/>
    <exclude name="carriage_gate_exclude" body1="lift_carriage" body2="front_retention_gate"/>
    <exclude name="wheel_l_carriage_exclude" body1="left_drive_wheel" body2="lift_carriage"/>
    <exclude name="wheel_r_carriage_exclude" body1="right_drive_wheel" body2="lift_carriage"/>
    <exclude name="wheel_l_gate_exclude" body1="left_drive_wheel" body2="front_retention_gate"/>
    <exclude name="wheel_r_gate_exclude" body1="right_drive_wheel" body2="front_retention_gate"/>"""
        pickup_actuators = f"""    <position name="fork_lift_servo" joint="fork_lift_slide" kp="600.0" kv="25.0"
              ctrllimited="true" ctrlrange="0.0 0.120" forcelimited="true" forcerange="-40.0 40.0"/>
    <position name="gate_retention_servo" joint="gate_stroke_slide" kp="400.0" kv="18.0"
              ctrllimited="true" ctrlrange="0.0 {gate_travel_m:.6f}" forcelimited="true" forcerange="-25.0 25.0"/>"""
    else:
        z_fcaster_local = -wheel_r_m + r_caster + 0.001
        support_geoms = f"""        <geom name="front_caster_ball_vis" class="visual" type="sphere"
              pos="{0.40 * length_m:.6f} 0 {z_fcaster_local:.6f}" size="{r_caster:.6f}" material="mat_caster_steel"/>
        <geom name="front_caster_ball_col" class="collision" type="sphere"
              pos="{0.40 * length_m:.6f} 0 {z_fcaster_local:.6f}" size="{r_caster:.6f}" mass="{caster_mass:.6f}"
              friction="0.015 0.001 0.0001" rgba="0.25 0.55 0.90 0.45"/>"""
        contact_support_pairs = """    <pair name="front_caster_floor_pair" geom1="front_caster_ball_col" geom2="arena_floor_slab_col" condim="4" friction="0.015 0.001 0.0001" solref="0.008 1" solimp="0.92 0.98 0.001"/>"""
        pickup_bodies = ""
        pickup_excludes = ""
        pickup_actuators = ""

    xml = f"""<mujoco model="{model_name}">
  <compiler angle="radian" autolimits="true"/>
  <option timestep="0.002" gravity="0 0 -9.81" integrator="implicitfast" cone="elliptic" impratio="10"/>

  <default>
    <default class="{model_name}">
      <joint damping="0.02" armature="0.004" frictionloss="0.003" solreflimit="0.005 1"/>
      <default class="visual">
        <geom group="2" contype="0" conaffinity="0" density="0" mass="0"/>
      </default>
      <default class="collision">
        <geom group="3" contype="1" conaffinity="1" condim="4" margin="0" gap="0"
              friction="{mu:.4f} 0.01 0.001" solref="0.008 1" solimp="0.92 0.98 0.001"
              rgba="0.20 0.75 0.35 0.50"/>
      </default>
      <default class="site_anchor">
        <site group="4"/>
      </default>
    </default>
  </default>

  <asset>
    <material name="mat_floor_plywood" rgba="0.30 0.27 0.22 1.0" metallic="0.0" roughness="0.80"/>
    <material name="mat_chassis_alu" rgba="0.24 0.30 0.38 1.0" metallic="0.45" roughness="0.45"/>
    <material name="mat_tower_slate" rgba="0.38 0.44 0.52 1.0" metallic="0.35" roughness="0.50"/>
    <material name="mat_wheel_rubber" rgba="0.15 0.17 0.21 1.0" metallic="0.0" roughness="0.78"/>
    <material name="mat_caster_steel" rgba="0.78 0.82 0.86 1.0" metallic="0.80" roughness="0.25"/>
    <material name="mat_pickup_amber" rgba="0.96 0.62 0.05 1.0" metallic="0.35" roughness="0.42"/>
    <material name="mat_gate_coral" rgba="0.94 0.27 0.27 1.0" metallic="0.25" roughness="0.45"/>
  </asset>

  <worldbody>
    <body name="{root_name}" pos="0 0 0" quat="1 0 0 0" childclass="{model_name}">
      <geom name="arena_floor_slab_vis" class="visual" type="box"
            pos="0.500 0 0.010" size="0.800 0.400 0.010" material="mat_floor_plywood"/>
      <geom name="arena_floor_slab_col" class="collision" type="box"
            pos="0.500 0 0.010" size="0.800 0.400 0.010" mass="12.0"
            friction="{mu:.4f} 0.01 0.001" rgba="0.20 0.75 0.35 0.50"/>

      <site name="drive_corridor_site" class="site_anchor" type="box"
            pos="0.350 0 0.050" size="0.450 0.220 0.035" rgba="0.15 0.80 0.85 0.30"/>

      <body name="robot_chassis" pos="0 0 {z_chassis:.6f}">
        <joint name="chassis_x" type="slide" axis="1 0 0" limited="false" damping="0.01" armature="0.001" frictionloss="0"/>
        <joint name="chassis_y" type="slide" axis="0 1 0" limited="false" damping="0.01" armature="0.001" frictionloss="0"/>
        <joint name="chassis_z" type="slide" axis="0 0 1" limited="false" damping="0.01" armature="0.001" frictionloss="0"/>
        <joint name="chassis_rot" type="ball" limited="false" damping="0.005" armature="0.0002" frictionloss="0"/>

{deck_vis_geom}
{deck_col_geom}

        <geom name="electronics_sensor_tower_vis" class="visual" type="box"
              pos="{gates['com_x_m']:.6f} 0 {z_tower_local:.6f}" size="{tower_half_x:.6f} {tower_half_y:.6f} {tower_half_z:.6f}" material="mat_tower_slate"/>
        <geom name="electronics_sensor_tower_col" class="collision" type="box"
              pos="{gates['com_x_m']:.6f} 0 {z_tower_local:.6f}" size="{tower_half_x:.6f} {tower_half_y:.6f} {tower_half_z:.6f}" mass="{tower_mass:.6f}"
              rgba="0.25 0.55 0.90 0.45"/>

        <geom name="rear_caster_ball_vis" class="visual" type="sphere"
              pos="{-0.40 * length_m:.6f} 0 {z_caster_local:.6f}" size="{r_caster:.6f}" material="mat_caster_steel"/>
        <geom name="rear_caster_ball_col" class="collision" type="sphere"
              pos="{-0.40 * length_m:.6f} 0 {z_caster_local:.6f}" size="{r_caster:.6f}" mass="{caster_mass:.6f}"
              friction="0.015 0.001 0.0001" rgba="0.25 0.55 0.90 0.45"/>

{support_geoms}

        <site name="chassis_imu_site" class="site_anchor" type="box"
              pos="0 0 {z_deck_local + deck_half_t + 0.010:.6f}" size="0.030 0.030 0.010" rgba="0.15 0.80 0.85 0.30"/>

        <body name="left_drive_wheel" pos="0 {half_track_m:.6f} 0">
          <joint name="left_wheel_hinge" type="hinge" axis="0 1 0"
                 damping="0.015" armature="0.004" frictionloss="0.003"/>
          <geom name="left_wheel_vis" class="visual" type="cylinder"
                pos="0 0 0" euler="1.5707963 0 0" size="{wheel_r_m:.6f} {half_ww_m:.6f}" material="mat_wheel_rubber"/>
          <geom name="left_wheel_col" class="collision" type="cylinder"
                pos="0 0 0" euler="1.5707963 0 0" size="{wheel_r_m:.6f} {half_ww_m:.6f}" mass="{wheel_mass_kg:.6f}"
                friction="{mu:.4f} 0.01 0.001" rgba="0.90 0.80 0.15 0.55"/>
          <site name="left_wheel_touch_site" class="site_anchor" type="cylinder"
                pos="0 0 0" euler="1.5707963 0 0" size="{wheel_r_m + 0.001:.6f} {half_ww_m + 0.001:.6f}" rgba="0.95 0.25 0.25 0.35"/>
        </body>

        <body name="right_drive_wheel" pos="0 {-half_track_m:.6f} 0">
          <joint name="right_wheel_hinge" type="hinge" axis="0 1 0"
                 damping="0.015" armature="0.004" frictionloss="0.003"/>
          <geom name="right_wheel_vis" class="visual" type="cylinder"
                pos="0 0 0" euler="1.5707963 0 0" size="{wheel_r_m:.6f} {half_ww_m:.6f}" material="mat_wheel_rubber"/>
          <geom name="right_wheel_col" class="collision" type="cylinder"
                pos="0 0 0" euler="1.5707963 0 0" size="{wheel_r_m:.6f} {half_ww_m:.6f}" mass="{wheel_mass_kg:.6f}"
                friction="{mu:.4f} 0.01 0.001" rgba="0.90 0.80 0.15 0.55"/>
          <site name="right_wheel_touch_site" class="site_anchor" type="cylinder"
                pos="0 0 0" euler="1.5707963 0 0" size="{wheel_r_m + 0.001:.6f} {half_ww_m + 0.001:.6f}" rgba="0.95 0.25 0.25 0.35"/>
        </body>
{pickup_bodies}
      </body>
    </body>
  </worldbody>

  <contact>
    <pair name="rear_caster_floor_pair" geom1="rear_caster_ball_col" geom2="arena_floor_slab_col" condim="4" friction="0.015 0.001 0.0001" solref="0.008 1" solimp="0.92 0.98 0.001"/>
{contact_support_pairs}
    <exclude name="wheel_l_r_exclude" body1="left_drive_wheel" body2="right_drive_wheel"/>
{pickup_excludes}
  </contact>

  <actuator>
    <motor name="left_wheel_motor" joint="left_wheel_hinge" gear="1.0"
           ctrllimited="true" ctrlrange="{-motor_limit_nm:.4f} {motor_limit_nm:.4f}"
           forcelimited="true" forcerange="{-motor_limit_nm:.4f} {motor_limit_nm:.4f}"/>
    <motor name="right_wheel_motor" joint="right_wheel_hinge" gear="1.0"
           ctrllimited="true" ctrlrange="{-motor_limit_nm:.4f} {motor_limit_nm:.4f}"
           forcelimited="true" forcerange="{-motor_limit_nm:.4f} {motor_limit_nm:.4f}"/>
{pickup_actuators}
  </actuator>

  <sensor>
    <touch name="left_wheel_touch" site="left_wheel_touch_site"/>
    <touch name="right_wheel_touch" site="right_wheel_touch_site"/>
    <framequat name="chassis_quat" objtype="body" objname="robot_chassis"/>
    <velocimeter name="chassis_vel" site="chassis_imu_site"/>
  </sensor>
</mujoco>
"""
    _assert_no_forbidden_tokens(xml, "MJCF XML")
    return xml


def _assert_no_forbidden_tokens(text: str, label: str) -> None:
    lowered = text.lower()
    for token in FORBIDDEN_PATH_TOKENS:
        if token.lower() in lowered:
            raise ValidationError(f"Refusing to emit {label} containing host path token {token!r}")


def _parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Train a modular domain-randomized CEM RL policy from robot-config/1."
    )
    parser.add_argument("--config", required=True, help="Path to input robot-config/1 JSON file.")
    parser.add_argument("--out", required=True, help="Path to output rl-policy/1 JSON file.")
    parser.add_argument("--world", default=None, help="Target world_id (default: catalog default world).")
    parser.add_argument(
        "--also-worlds",
        default=None,
        help="Optional comma-separated extra world_ids to co-train & evaluate on (e.g., world-cw-line-sq-adv-align).",
    )
    parser.add_argument(
        "--obstacle-preset",
        default="world_default",
        help="Obstacle footprint preset: world_default, single_plush (5.0x4.2 in est.), or guide_4pack (8.55x8.2 in).",
    )
    parser.add_argument("--generations", type=int, default=GENERATIONS_DEFAULT, help="Number of CEM generations.")
    parser.add_argument("--population", type=int, default=POPULATION_DEFAULT, help="CEM candidate population size.")
    parser.add_argument("--max-steps", type=int, default=MAX_EPISODE_STEPS, help="Max 20 Hz simulation steps per episode.")
    parser.add_argument(
        "--train-seeds",
        default=None,
        help="Optional comma-separated training seeds disjoint from EVAL_SEEDS (100..103), e.g. 0,1,2,3,4,5,6,7.",
    )
    parser.add_argument("--no-rigid-walls", action="store_true", help="Disable rigid-wall blocking during rollouts (legacy 2D slide).")
    parser.add_argument(
        "--ego-symmetric",
        action="store_true",
        help="Enforce strict differential-drive left/right mirror symmetry (8 active ego-frame weights, bias_w = 0.0, 0.0 on global/clock/asymmetric nuisance features).",
    )
    parser.add_argument(
        "--bidirectional",
        action="store_true",
        help="Automatically co-train & evaluate on both CCW and CW counterpart worlds.",
    )
    parser.add_argument(
        "--no-antithetic",
        action="store_true",
        help="Disable antithetic (mean +/- eps) candidate pairing and sample independent Gaussian candidates.",
    )
    parser.add_argument(
        "--workers",
        type=int,
        default=1,
        help="Deterministic parallel worker processes for candidate evaluation (default: 1).",
    )
    parser.add_argument(
        "--arch",
        default="linear",
        choices=["linear", "mlp"],
        help="Policy architecture: 'linear' (rl-policy/1, 38 weights) or 'mlp' (rl-policy/2, 18->H->2 tanh).",
    )
    parser.add_argument(
        "--hidden-dim",
        type=int,
        default=DEFAULT_MLP_HIDDEN_DIM,
        help=f"Hidden layer width H for --arch mlp (default: {DEFAULT_MLP_HIDDEN_DIM} for 18->4->2 tanh; ignored for --arch linear).",
    )
    parser.add_argument(
        "--sensed-mode",
        action="store_true",
        help="Train with zero-oracle EKF pose-drift dynamics, ToF VehicleMap near-face latency, and sensed contact proxy.",
    )
    parser.add_argument(
        "--pico2-loop",
        action="store_true",
        help="Train with 200 Hz Pico 2 DriveShaper + quantized x1 encoder WheelSpeedController PI loop in series.",
    )
    parser.add_argument(
        "--g02-tolerance-in",
        type=float,
        default=0.0,
        help="Domain-randomize physical divider & pit-goal G02 arena tolerances in inches [0.0, 2.0] while EKF uses nominal map.",
    )
    parser.add_argument(
        "--pit-rail-height-mm",
        type=float,
        default=DEFAULT_PIT_RAIL_HEIGHT_MM,
        help="Pit-box rail height in mm [0.0, 25.0] (0.0 = bare plywood floor; default 14.0 = pit rails).",
    )
    parser.add_argument(
        "--init-policy",
        default=None,
        help="Optional existing rl-policy/1 or rl-policy/2 JSON path to warm-start CEM mean & incumbent.",
    )
    parser.add_argument(
        "--init-std",
        type=float,
        default=None,
        help="Optional initial CEM exploration std in (0.0, 2.0] (useful with --init-policy).",
    )
    parser.add_argument(
        "--mix-regimes",
        action="store_true",
        help="Co-train across nominal sensed, 200 Hz pico2-loop, and (if >0) G02 tolerance regimes with speed + worst-regime Pareto shaping.",
    )
    parser.add_argument(
        "--curriculum",
        action="store_true",
        help="Run a 3-stage warm-started curriculum (nominal sensed -> +pico2 mix -> +G02 full mix).",
    )
    add_objective_cli_args(parser)
    parser.add_argument("--seed", type=int, default=DEFAULT_MASTER_SEED, help="Deterministic master training seed.")
    parser.add_argument("--emit-mjcf", default=None, help="Optional output path for parametric MuJoCo 4.1.0 XML.")
    parser.add_argument("--catalog", default=str(DEFAULT_CATALOG_PATH), help="Optional path to arena-catalog.json.")
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    try:
        args = _parse_args(argv)
        if args.generations <= 0:
            raise ValidationError(f"--generations must be > 0 (got {args.generations})")
        if args.population <= 0:
            raise ValidationError(f"--population must be > 0 (got {args.population})")
        if args.max_steps <= 0:
            raise ValidationError(f"--max-steps must be > 0 (got {args.max_steps})")
        if args.workers <= 0:
            raise ValidationError(f"--workers must be > 0 (got {args.workers})")
        objective = parse_objective_config(args)
        obstacle_preset = str(args.obstacle_preset).strip().lower()
        if obstacle_preset not in VALID_OBSTACLE_PRESETS:
            raise ValidationError(
                f"Unknown --obstacle-preset {args.obstacle_preset!r}; available: {list(VALID_OBSTACLE_PRESETS)}"
            )
        rigid_walls = not bool(args.no_rigid_walls)
        train_seeds = TRAIN_SEEDS
        if args.train_seeds is not None:
            parsed_seeds: list[int] = []
            for tok in str(args.train_seeds).split(","):
                tok = tok.strip()
                if not tok:
                    continue
                try:
                    sv = int(tok)
                except ValueError as exc:
                    raise ValidationError(f"Invalid --train-seeds token {tok!r}") from exc
                if sv in EVAL_SEEDS or (100 <= sv <= 119):
                    raise ValidationError(f"Training seed {sv} overlaps reserved evaluation split 100..119")
                if sv not in parsed_seeds:
                    parsed_seeds.append(sv)
            if not parsed_seeds:
                raise ValidationError("--train-seeds must contain at least one integer seed")
            train_seeds = tuple(parsed_seeds)

        catalog_path = pathlib.Path(args.catalog)
        catalog, catalog_sha256 = load_catalog(catalog_path)
        worlds = catalog.get("worlds", {})
        world_id = args.world or str(catalog.get("provenance", {}).get("default_world", ""))
        if world_id not in worlds:
            raise ValidationError(f"Unknown world_id {world_id!r}; available: {sorted(worlds.keys())}")
        extra_world_ids: list[str] = []
        if args.also_worlds is not None:
            for tok in str(args.also_worlds).split(","):
                w_tok = tok.strip()
                if not w_tok:
                    continue
                if w_tok not in worlds:
                    raise ValidationError(f"Unknown --also-worlds id {w_tok!r}; available: {sorted(worlds.keys())}")
                if w_tok != world_id and w_tok not in extra_world_ids:
                    extra_world_ids.append(w_tok)
        if bool(args.bidirectional):
            counterpart = _counterpart_world_id(worlds, world_id)
            if counterpart and counterpart != world_id and counterpart not in extra_world_ids:
                extra_world_ids.append(counterpart)
        all_world_ids = [world_id] + extra_world_ids

        config_path = pathlib.Path(args.config)
        robot_cfg, robot_config_sha256 = load_and_validate_robot_config(config_path, catalog, catalog_sha256)

        arch = str(args.arch).strip().lower()
        hidden_dim = int(args.hidden_dim) if arch == "mlp" else 0
        if arch == "mlp" and not (MLP_HIDDEN_MIN <= hidden_dim <= MLP_HIDDEN_MAX):
            raise ValidationError(f"--hidden-dim must be in [{MLP_HIDDEN_MIN}, {MLP_HIDDEN_MAX}] (got {hidden_dim})")
        if not _is_finite_number(args.g02_tolerance_in) or not (0.0 <= float(args.g02_tolerance_in) <= G02_TOLERANCE_MAX_IN):
            raise ValidationError(
                f"--g02-tolerance-in must be in [0.0, {G02_TOLERANCE_MAX_IN}] (got {args.g02_tolerance_in!r})"
            )
        if not _is_finite_number(args.pit_rail_height_mm) or not (0.0 <= float(args.pit_rail_height_mm) <= PIT_RAIL_HEIGHT_MAX_MM):
            raise ValidationError(
                f"--pit-rail-height-mm must be in [0.0, {PIT_RAIL_HEIGHT_MAX_MM}] (got {args.pit_rail_height_mm!r})"
            )
        g02_tol_in = float(args.g02_tolerance_in)
        pit_rail_mm = float(args.pit_rail_height_mm)
        mix_regimes = bool(args.mix_regimes)
        curriculum = bool(args.curriculum)
        sensed_mode = bool(args.sensed_mode) or mix_regimes or curriculum
        pico2_loop = bool(args.pico2_loop) or mix_regimes or curriculum
        if curriculum and g02_tol_in <= 0.0:
            g02_tol_in = 1.0
        has_enforced_world = any(
            str(worlds[wid].get("lane_rule", "advisory")) == "enforced" for wid in all_world_ids
        )
        has_advisory_world = any(
            str(worlds[wid].get("lane_rule", "advisory")) != "enforced" for wid in all_world_ids
        )
        init_std: float | None = None
        if args.init_std is not None:
            if not _is_finite_number(args.init_std) or not (0.0 < float(args.init_std) <= 2.0):
                raise ValidationError(f"--init-std must be in (0.0, 2.0] (got {args.init_std!r})")
            init_std = float(args.init_std)
        init_weights: list[float] | None = None
        init_policy_sha256: str | None = None
        init_policy_id: str | None = None
        if args.init_policy is not None:
            eff_h = hidden_dim if arch == "mlp" else 0
            _, pri_idxs, _ = _policy_weight_groups(arch, eff_h, bool(args.ego_symmetric))
            init_weights, init_policy_sha256, init_policy_id = load_init_policy_weights(
                pathlib.Path(args.init_policy),
                arch=arch,
                hidden_dim=eff_h,
                ego_symmetric=bool(args.ego_symmetric),
                primary_weight_idxs=pri_idxs,
            )
        warn_inactive_objective_flags(
            objective,
            mix_regimes=mix_regimes,
            curriculum=curriculum,
            pico2_loop=pico2_loop,
            g02_tolerance_in=g02_tol_in,
            has_enforced_world=has_enforced_world,
            has_advisory_world=has_advisory_world,
        )
        antithetic = not bool(args.no_antithetic)
        curriculum_stages: list[dict[str, Any]] | None = None
        if curriculum:
            weights, curve, eval_summary, curriculum_stages = train_curriculum(
                catalog,
                world_id,
                robot_cfg,
                generations=args.generations,
                population=args.population,
                master_seed=args.seed,
                obstacle_preset=obstacle_preset,
                max_steps=args.max_steps,
                rigid_walls=rigid_walls,
                train_seeds=train_seeds,
                extra_world_ids=tuple(extra_world_ids),
                ego_symmetric=bool(args.ego_symmetric),
                antithetic=antithetic,
                workers=int(args.workers),
                arch=arch,
                hidden_dim=hidden_dim if arch == "mlp" else DEFAULT_MLP_HIDDEN_DIM,
                g02_tolerance_in=g02_tol_in,
                pit_rail_height_mm=pit_rail_mm,
                init_weights=init_weights,
                init_std=init_std,
                objective=objective,
            )
        else:
            weights, curve, eval_summary = train_cem(
                catalog,
                world_id,
                robot_cfg,
                generations=args.generations,
                population=args.population,
                master_seed=args.seed,
                obstacle_preset=obstacle_preset,
                max_steps=args.max_steps,
                rigid_walls=rigid_walls,
                train_seeds=train_seeds,
                extra_world_ids=tuple(extra_world_ids),
                ego_symmetric=bool(args.ego_symmetric),
                antithetic=antithetic,
                workers=int(args.workers),
                arch=arch,
                hidden_dim=hidden_dim if arch == "mlp" else DEFAULT_MLP_HIDDEN_DIM,
                sensed_mode=sensed_mode,
                pico2_loop=pico2_loop,
                g02_tolerance_in=g02_tol_in,
                pit_rail_height_mm=pit_rail_mm,
                init_weights=init_weights,
                init_std=init_std,
                mix_regimes=mix_regimes,
                objective=objective,
            )

        mjcf_xml = build_parametric_mjcf(robot_cfg) if args.emit_mjcf else None

        preset_tag = f"_{obstacle_preset}" if obstacle_preset != "world_default" else ""
        dir_tag = "_bidir" if extra_world_ids else ""
        sym_tag = "_sym" if args.ego_symmetric else ""
        arch_tag = f"_mlp{hidden_dim}" if arch == "mlp" else ""
        sense_tag = "_sensed" if sensed_mode else ""
        pico_tag = "_pico2" if pico2_loop else ""
        g02_tag = f"_g02_{int(round(g02_tol_in * 100)):03d}" if g02_tol_in > 0.0 else ""
        curr_tag = "_curr" if curriculum else ("_mix" if mix_regimes else "")
        policy_id = f"custom_cem_{robot_cfg['chassis_id']}_{robot_cfg['motor_id']}{preset_tag}{dir_tag}{sym_tag}{arch_tag}{sense_tag}{pico_tag}{g02_tag}{curr_tag}_{robot_config_sha256[:8]}"
        if arch == "mlp":
            active_weight_count = (
                hidden_dim * 7 + hidden_dim + 2 * hidden_dim + 1
                if args.ego_symmetric
                else len(weights)
            )
        else:
            active_weight_count = 8 if args.ego_symmetric else len(weights)
        policy_payload: dict[str, Any] = {
            "schema": RL_POLICY_V2_SCHEMA if arch == "mlp" else RL_POLICY_SCHEMA,
            "policy_id": policy_id,
            "label": (
                f"Modular CEM ({robot_cfg['chassis_id']}, {robot_cfg['motor_id']}, {robot_cfg['wheel_id']}, {obstacle_preset}"
                + (", CCW+CW" if extra_world_ids else "")
                + (", ego-sym" if args.ego_symmetric else "")
                + (f", MLP-{hidden_dim}" if arch == "mlp" else "")
                + (", sensed" if sensed_mode else "")
                + (", pico2" if pico2_loop else "")
                + (f", G02+/-{g02_tol_in:.2f}in" if g02_tol_in > 0.0 else "")
                + (", curriculum" if curriculum else (", mix-regimes" if mix_regimes else ""))
                + ")"
            ),
            "world_id": world_id,
            "training_world_id": world_id,
            "training_world_ids": all_world_ids,
            "ego_symmetric": bool(args.ego_symmetric),
            "antithetic": antithetic,
            "bidirectional": len(all_world_ids) >= 2,
            "sensed_mode": sensed_mode,
            "pico2_loop": pico2_loop,
            "mix_regimes": mix_regimes or curriculum,
            "curriculum": curriculum,
            "g02_tolerance_in": round(g02_tol_in, 4),
            "pit_rail_height_mm": round(pit_rail_mm, 3),
            "obstacle_preset": obstacle_preset,
            "rigid_walls": rigid_walls,
            "max_steps": args.max_steps,
            "obs_len": OBS_LEN,
            "weight_count": len(weights),
            "active_weight_count": active_weight_count,
            "weights": weights,
        }
        if init_policy_sha256 is not None:
            policy_payload["init_policy_sha256"] = init_policy_sha256
            policy_payload["init_policy_id"] = init_policy_id
        if curriculum_stages is not None:
            policy_payload["curriculum_stages"] = curriculum_stages
        apply_objective_metadata(
            policy_payload,
            objective,
            mix_regimes=mix_regimes,
            curriculum=curriculum,
            pico2_loop=pico2_loop,
            g02_tolerance_in=g02_tol_in,
            has_enforced_world=has_enforced_world,
            has_advisory_world=has_advisory_world,
        )
        if arch == "mlp":
            policy_payload["arch"] = "mlp"
            policy_payload["hidden_dim"] = hidden_dim
        policy_payload.update({
            "robot_config_sha256": robot_config_sha256,
            "catalog_sha256": catalog_sha256,
            "master_seed": args.seed,
            "generations": args.generations,
            "population": args.population,
            "train_seeds": list(train_seeds),
            "eval_seeds": list(EVAL_SEEDS),
            "domain_randomization": {
                "traction_mu_pct": TRACTION_MU_PCT,
                "traction_mu_range": [0.8, 1.2],
                "motor_torque_pct": MOTOR_TORQUE_PCT,
                "motor_torque_range": [0.85, 1.15],
                "mass_pct": MASS_PCT,
                "mass_range": [0.9, 1.1],
                "obstacle_yaw_jitter_rad": OBSTACLE_YAW_JITTER_RAD,
                "tof_noise_in": TOF_NOISE_IN,
                "tof_dropout": TOF_DROPOUT,
                "gyro_noise_rad_s": GYRO_NOISE_RAD_S,
                "gyro_bias_sd_rad_s": GYRO_BIAS_SD_RAD_S,
                "sensed_mode": sensed_mode,
                "pico2_loop": pico2_loop,
                "g02_tolerance_in": round(g02_tol_in, 4),
                "pit_rail_height_mm": round(pit_rail_mm, 3),
            },
            "eval_summary": eval_summary,
            "training_curve": curve,
            "provenance": {
                "kind": "synthetic_domain_randomized_cem",
                "project_framing": (
                    "AI-assisted digital simulation for personal hobby/learning project — "
                    "not a physically measured or competition-qualified robot."
                ),
                "sim_to_real_disclaimer": (
                    "Trained purely in synthetic digital simulation using published Pololu specs and "
                    "organizer CAD geometry; physical hardware calibration, bench measurement, and "
                    "on-arena validation are required before real-robot deployment."
                ),
                "training_method": "cross-entropy method (CEM)",
                "sim_backend": "pure_python_stdlib_domain_randomized",
                "obstacle_preset_note": (
                    "single_plush (5.0 x 4.2 in) is estimated from the GM2 Appendix E photo and "
                    "Melissa & Doug #9168 4-pack ASIN B00EX5K1GG (not caliper-measured)."
                    if obstacle_preset == "single_plush"
                    else (
                        "guide_4pack (8.55 x 8.2 in) follows Arena Build Guide p. 11 literally."
                        if obstacle_preset == "guide_4pack"
                        else "world_default uses the ruleset world catalog obstacle dimensions."
                    )
                ),
            },
        })
        validate_policy_payload(policy_payload)
        policy_text = json.dumps(policy_payload, indent=2, sort_keys=True, ensure_ascii=True) + "\n"
        _assert_no_forbidden_tokens(policy_text, "policy JSON")

        out_path = pathlib.Path(args.out)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(policy_text, encoding="utf-8")

        if mjcf_xml is not None and args.emit_mjcf:
            mjcf_path = pathlib.Path(args.emit_mjcf)
            mjcf_path.parent.mkdir(parents=True, exist_ok=True)
            mjcf_path.write_text(mjcf_xml, encoding="utf-8")

        print(
            f"TRAINED: policy_id={policy_id} world={world_id} "
            f"robot_config_sha256={robot_config_sha256} mean_eval_reward={eval_summary['mean_reward']}",
            flush=True,
        )
        return 0
    except ValidationError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2
    except Exception as exc:
        print(f"ERROR: Unexpected failure: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
