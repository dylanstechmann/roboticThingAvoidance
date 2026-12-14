#!/usr/bin/env python3
# /// script
# requires-python = ">=3.11"
# dependencies = ["mujoco>=4.1,<5", "numpy>=1.26"]
# ///
"""Optional loopback-only HTTP JSON sidecar stepping real MuJoCo 4.1.0 benches.

Security:
  Refuses to bind any host outside {'127.0.0.1', 'localhost', '::1'}.

Endpoints:
  GET  /health
  POST /reset  {"bench_id": "...", "robot_params": {...}}
  POST /step   {"bench_id": "...", "cmd": {...}, "substeps": 25, "robot_params": {...}}

Usage:
  uv run arena_sim/soft_contact/mujoco_sidecar.py --host 127.0.0.1 --port 8765
"""

from __future__ import annotations

import argparse
import json
import math
import socket
import sys
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any
from urllib.parse import urlparse

import mujoco
import numpy as np

ARENA_SIM_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_BENCHES_JSON = ARENA_SIM_ROOT / "project" / "data" / "soft-contact-benches.json"

ALLOWED_LOOPBACK_HOSTS = frozenset({"127.0.0.1", "localhost", "::1"})
MAX_BODY_BYTES = 65536
MIN_SUBSTEPS = 1
MAX_SUBSTEPS = 2000


def _reject_non_finite_json_constant(token: str) -> Any:
    raise ValueError(f"Non-finite JSON constant not permitted: {token!r}")


def _parse_finite_float(payload: dict[str, Any], key: str, default: float) -> float:
    raw = payload.get(key, default)
    if isinstance(raw, bool) or not isinstance(raw, (int, float)):
        raise ValueError(f"Field {key!r} must be a finite number")
    val = float(raw)
    if not math.isfinite(val):
        raise ValueError(f"Field {key!r} must be finite")
    return val


def _parse_substeps(payload: dict[str, Any], key: str, default: int) -> int:
    raw = payload.get(key, default)
    if isinstance(raw, bool) or not isinstance(raw, int):
        raise ValueError(f"Field {key!r} must be an integer")
    return max(MIN_SUBSTEPS, min(MAX_SUBSTEPS, int(raw)))


def validate_loopback_host(host: str) -> str:
    """Enforce strict loopback-only binding; reject 0.0.0.0, LAN, or external hosts."""
    normalized = host.strip().lower()
    if normalized.startswith("[") and normalized.endswith("]"):
        normalized = normalized[1:-1]
    if normalized not in ALLOWED_LOOPBACK_HOSTS:
        raise ValueError(
            f"Refusing non-loopback bind host {host!r}. "
            f"Allowed hosts: {sorted(ALLOWED_LOOPBACK_HOSTS)}"
        )
    return normalized


def is_loopback_origin(origin: str) -> bool:
    if not origin:
        return False
    try:
        parsed = urlparse(origin)
    except ValueError:
        return False
    if parsed.scheme not in ("http", "https"):
        return False
    hostname = (parsed.hostname or "").strip().lower()
    return hostname in ALLOWED_LOOPBACK_HOSTS


def _quat_tilt_deg(q: np.ndarray) -> float:
    w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    zz = max(-1.0, min(1.0, 1.0 - 2.0 * (x * x + y * y)))
    return math.degrees(math.acos(zz))


def _quat_yaw_deg(q: np.ndarray) -> float:
    w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    return math.degrees(math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))


class BenchRuntime:
    """Stateful real MuJoCo 4.1.0 runtime for one arena_sim soft-contact bench."""

    def __init__(self, spec: dict[str, Any]) -> None:
        self.spec = spec
        self.bench_id = str(spec["id"])
        self.xml_text = str(spec["mjcf_xml"])
        self.model = mujoco.MjModel.from_xml_string(self.xml_text)
        self.data = mujoco.MjData(self.model)
        self.thresholds: dict[str, float] = dict(spec.get("hazard_thresholds", {}))
        self.default_cmd: dict[str, float] = dict(spec.get("default_command", {}))
        self._c_vec = np.zeros(6, dtype=np.float64)
        self._base_body_mass = self.model.body_mass.copy()
        self._base_body_inertia = self.model.body_inertia.copy()
        self._base_geom_friction = self.model.geom_friction.copy()
        self.robot_params: dict[str, Any] = {}
        self.reset()

    def _refresh_model_constants(self) -> None:
        """Recompute derived MuJoCo inertia/mass constants (body_invweight0, body_subtreemass) without clobbering MjData state."""
        saved_time = float(self.data.time)
        saved_qpos = self.data.qpos.copy()
        saved_qvel = self.data.qvel.copy()
        saved_act = self.data.act.copy() if int(self.model.na) > 0 else None
        saved_ctrl = self.data.ctrl.copy() if int(self.model.nu) > 0 else None
        mujoco.mj_setConst(self.model, self.data)
        self.data.time = saved_time
        self.data.qpos[:] = saved_qpos
        self.data.qvel[:] = saved_qvel
        if saved_act is not None:
            self.data.act[:] = saved_act
        if saved_ctrl is not None:
            self.data.ctrl[:] = saved_ctrl
        mujoco.mj_forward(self.model, self.data)

    def _apply_robot_params(self, robot_params: dict[str, Any] | None) -> None:
        if not robot_params:
            return
        self.robot_params = dict(robot_params)
        self.model.body_mass[:] = self._base_body_mass
        self.model.body_inertia[:] = self._base_body_inertia
        self.model.geom_friction[:] = self._base_geom_friction
        mass_changed = False
        if self.bench_id == "plush_obstacle_contact_bench":
            raw_m = robot_params.get("total_mass_kg", 1.33)
            if not isinstance(raw_m, bool) and isinstance(raw_m, (int, float)) and math.isfinite(float(raw_m)) and float(raw_m) > 0.1:
                bid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "robot_bumper_chassis")
                if bid >= 1:
                    self.model.body_mass[bid] = float(raw_m)
                    mass_changed = True
        elif self.bench_id == "drivetrain_traction_curb_bench":
            raw_m = robot_params.get("total_mass_kg", 1.33)
            if not isinstance(raw_m, bool) and isinstance(raw_m, (int, float)) and math.isfinite(float(raw_m)) and float(raw_m) > 0.2:
                bid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "robot_chassis")
                if bid >= 1:
                    self.model.body_mass[bid] = max(0.2, float(raw_m) - 0.072)
                    mass_changed = True
            raw_mu = robot_params.get("surface_mu", 0.35)
            if not isinstance(raw_mu, bool) and isinstance(raw_mu, (int, float)) and math.isfinite(float(raw_mu)) and float(raw_mu) > 0.01:
                for g in range(int(self.model.ngeom)):
                    if self.model.geom(g).name in ("arena_floor_slab_col", "left_wheel_col", "right_wheel_col"):
                        self.model.geom_friction[g][0] = float(raw_mu)
        elif self.bench_id in ("tire_acquisition_bench", "flat_floor_tire_acquisition_bench", "bore_mandrel_fork_bench"):
            raw_tm = robot_params.get("tire_mass_g")
            if not isinstance(raw_tm, bool) and isinstance(raw_tm, (int, float)) and math.isfinite(float(raw_tm)):
                tire_kg = max(0.04, min(0.25, float(raw_tm) * 0.001))
                tire_bid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "spare_tire")
                if tire_bid >= 1 and float(self._base_body_mass[tire_bid]) > 1e-6:
                    scale = tire_kg / float(self._base_body_mass[tire_bid])
                    self.model.body_mass[tire_bid] = tire_kg
                    self.model.body_inertia[tire_bid] = self._base_body_inertia[tire_bid] * scale
                    mass_changed = True
            raw_mu = robot_params.get("tire_ground_mu")
            if raw_mu is None and self.bench_id in ("flat_floor_tire_acquisition_bench", "bore_mandrel_fork_bench"):
                raw_mu = robot_params.get("surface_mu", 0.65)
            if not isinstance(raw_mu, bool) and isinstance(raw_mu, (int, float)) and math.isfinite(float(raw_mu)) and float(raw_mu) > 0.01:
                mu_clamped = max(0.10, min(1.50, float(raw_mu)))
                for g in range(int(self.model.ngeom)):
                    gname = self.model.geom(g).name
                    if self.bench_id in ("flat_floor_tire_acquisition_bench", "bore_mandrel_fork_bench"):
                        if gname == "bare_floor_plinth_col" or (gname.startswith("spare_tire_seg_") and gname.endswith("_col")):
                            self.model.geom_friction[g][0] = mu_clamped
                    else:
                        if gname in (
                            "pit_bench_plinth_col",
                            "spare_tire_col",
                            "source_rail_left_col",
                            "source_rail_right_col",
                            "dest_rail_left_col",
                            "dest_rail_right_col",
                        ):
                            self.model.geom_friction[g][0] = mu_clamped
        if mass_changed:
            self._refresh_model_constants()

    def reset(self, robot_params: dict[str, Any] | None = None) -> dict[str, Any]:
        if robot_params is not None:
            self._apply_robot_params(robot_params)
        mujoco.mj_resetData(self.model, self.data)
        mujoco.mj_forward(self.model, self.data)
        self.step_count = 0
        self.peak_force_n = 0.0
        self.peak_gate_pinch_n = 0.0
        self.peak_scoop_floor_n = 0.0
        self.peak_curb_force_n = 0.0
        self.max_insert_depth_mm = 0.0
        self.contact_force_n = 0.0
        self.compression_mm = 0.0
        self.displacement_mm = 0.0
        self.yaw_kick_deg = 0.0
        self.slip_ratio = 0.0
        self.tip_deg = 0.0
        self.chassis_speed_m_s = 0.0
        self.active_contacts = 0
        self.active_hazards: list[str] = []
        self.all_finite = True
        self._tire_z0 = (
            float(self.data.body("spare_tire").xpos[2])
            if self.bench_id in ("tire_acquisition_bench", "flat_floor_tire_acquisition_bench", "bore_mandrel_fork_bench")
            else 0.0
        )
        self._tire_x0 = (
            float(self.data.body("spare_tire").xpos[0])
            if self.bench_id in ("flat_floor_tire_acquisition_bench", "bore_mandrel_fork_bench")
            else 0.0
        )
        self._plush_pos0 = (
            self.data.body("plush_core").xpos[:2].copy()
            if self.bench_id == "plush_obstacle_contact_bench"
            else np.zeros(2)
        )
        self._last_cmd = dict(self.default_cmd)
        return self.snapshot()

    def step(
        self,
        cmd: dict[str, Any],
        substeps: int = 25,
        robot_params: dict[str, Any] | None = None,
        reset_first: bool = False,
    ) -> dict[str, Any]:
        steps = max(MIN_SUBSTEPS, min(MAX_SUBSTEPS, int(substeps)))
        merged = dict(self.default_cmd)
        for k, v in cmd.items():
            if k == "robot_params" and isinstance(v, dict):
                continue
            if k == "max_torque_mode":
                if not isinstance(v, bool):
                    raise ValueError("Command field 'max_torque_mode' must be a boolean")
                merged[k] = v
            elif isinstance(v, bool) or not isinstance(v, (int, float)):
                raise ValueError(f"Command field {k!r} must be a finite number")
            else:
                fv = float(v)
                if not math.isfinite(fv):
                    raise ValueError(f"Command field {k!r} must be finite")
                merged[k] = fv

        if reset_first:
            self.reset(robot_params)
        elif robot_params is not None:
            self._apply_robot_params(robot_params)

        if (
            self.bench_id in ("flat_floor_tire_acquisition_bench", "bore_mandrel_fork_bench")
            and "surface_mu" not in cmd
            and isinstance(self.robot_params.get("tire_ground_mu"), (int, float))
            and not isinstance(self.robot_params.get("tire_ground_mu"), bool)
            and math.isfinite(float(self.robot_params["tire_ground_mu"]))
        ):
            merged["surface_mu"] = float(self.robot_params["tire_ground_mu"])

        self._last_cmd = merged

        if self.bench_id == "tire_acquisition_bench":
            self._step_tire(merged, steps)
        elif self.bench_id == "plush_obstacle_contact_bench":
            self._step_plush(merged, steps)
        elif self.bench_id == "drivetrain_traction_curb_bench":
            self._step_drivetrain(merged, steps)
        elif self.bench_id == "flat_floor_tire_acquisition_bench":
            self._step_flat_floor_tire(merged, steps)
        elif self.bench_id == "bore_mandrel_fork_bench":
            self._step_bore_mandrel_fork(merged, steps)
        return self.snapshot()

    def _step_tire(self, cmd: dict[str, Any], steps: int) -> None:
        lift_n = float(cmd.get("lift_force_n", 8.0))
        gate_n = float(cmd.get("gate_force_n", 4.0))
        gate_stroke = float(cmd.get("gate_stroke_mm", 54.0))
        lat_mm = float(cmd.get("lateral_offset_mm", 0.0))
        lat_m = max(-0.055, min(0.055, lat_mm * 0.001))
        gate_frac = max(0.0, min(1.0, gate_stroke / 54.0))

        tire_bid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "spare_tire")
        gate_bid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "front_retention_gate")

        for _ in range(steps):
            s_idx = self.step_count
            self.data.actuator("fork_lateral_servo").ctrl = lat_m
            self.data.actuator("fork_approach_servo").ctrl = 0.068 if s_idx >= 30 else 0.0
            if s_idx >= 120:
                self.data.actuator("fork_lift_motor").ctrl = lift_n
                self.data.actuator("gate_pinch_motor").ctrl = gate_n * gate_frac
            elif s_idx >= 95:
                self.data.actuator("fork_lift_motor").ctrl = 0.0
                self.data.actuator("gate_pinch_motor").ctrl = gate_n * gate_frac
            else:
                self.data.actuator("fork_lift_motor").ctrl = 0.0
                self.data.actuator("gate_pinch_motor").ctrl = -4.0

            mujoco.mj_step(self.model, self.data)
            self.step_count += 1
            if not (np.all(np.isfinite(self.data.qpos)) and np.all(np.isfinite(self.data.qvel))):
                self.all_finite = False
                break

            total_fn = 0.0
            gate_fn = 0.0
            pen_m = 0.0
            ncon_t = 0
            for i in range(int(self.data.ncon)):
                c = self.data.contact[i]
                b1 = int(self.model.geom_bodyid[c.geom1])
                b2 = int(self.model.geom_bodyid[c.geom2])
                if b1 != tire_bid and b2 != tire_bid:
                    continue
                other_b = b2 if b1 == tire_bid else b1
                mujoco.mj_contactForce(self.model, self.data, i, self._c_vec)
                fn = abs(float(self._c_vec[0]))
                total_fn += fn
                if other_b == gate_bid:
                    gate_fn += fn
                pen_m = max(pen_m, max(0.0, -float(c.dist)))
                ncon_t += 1

            self.contact_force_n = total_fn
            self.peak_force_n = max(self.peak_force_n, total_fn)
            self.peak_gate_pinch_n = max(self.peak_gate_pinch_n, gate_fn)
            self.compression_mm = max(self.compression_mm, pen_m * 1000.0)
            self.active_contacts = ncon_t

        tire_pos = self.data.body("spare_tire").xpos.copy()
        self.displacement_mm = (float(tire_pos[2]) - self._tire_z0) * 1000.0
        self.tip_deg = _quat_tilt_deg(self.data.body("spare_tire").xquat)
        fork_lift_mm = float(self.data.joint("fork_lift_z").qpos[0]) * 1000.0

        hazards: list[str] = []
        thr = self.thresholds
        if abs(lat_mm) > thr.get("max_lateral_offset_mm", 22.0) or (
            self.tip_deg > thr.get("max_tire_tilt_deg", 18.0)
            or (fork_lift_mm > 15.0 and self.displacement_mm < 5.0)
        ):
            hazards.append("mujoco_tire_drop")
        if self.peak_gate_pinch_n > thr.get("pinch_force_limit_n", 15.0) or (
            abs(lat_mm) <= thr.get("max_lateral_offset_mm", 22.0)
            and self.peak_force_n > thr.get("pinch_force_limit_n", 15.0) * 2.0
        ):
            hazards.append("mujoco_gate_pinch_jam")
        if lift_n < thr.get("lift_stall_force_n", 2.8) or (
            self.step_count >= 250
            and abs(lat_mm) <= thr.get("max_lateral_offset_mm", 22.0)
            and fork_lift_mm < thr.get("min_lift_height_mm", 12.0)
        ):
            hazards.append("mujoco_lift_stall")
        self.active_hazards = hazards

    def _step_plush(self, cmd: dict[str, Any], steps: int) -> None:
        spd = float(cmd.get("approach_speed_m_s", 0.25))
        lat_mm = float(cmd.get("lateral_offset_mm", 15.0))
        lat_m = max(-0.14, min(0.14, lat_mm * 0.001))

        plush_bids = {
            mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, n)
            for n in ("plush_core", "plush_front_cushion", "plush_side_cushion")
        }

        for _ in range(steps):
            self.data.actuator("chassis_drive_vel").ctrl = spd
            self.data.actuator("chassis_lateral_servo").ctrl = lat_m
            mujoco.mj_step(self.model, self.data)
            self.step_count += 1
            if not (np.all(np.isfinite(self.data.qpos)) and np.all(np.isfinite(self.data.qvel))):
                self.all_finite = False
                break

            total_fn = 0.0
            pen_m = 0.0
            ncon_p = 0
            for i in range(int(self.data.ncon)):
                c = self.data.contact[i]
                b1 = int(self.model.geom_bodyid[c.geom1])
                b2 = int(self.model.geom_bodyid[c.geom2])
                if (b1 in plush_bids) == (b2 in plush_bids):
                    continue
                mujoco.mj_contactForce(self.model, self.data, i, self._c_vec)
                total_fn += abs(float(self._c_vec[0]))
                pen_m = max(pen_m, max(0.0, -float(c.dist)))
                ncon_p += 1

            c_front = max(0.0, float(self.data.joint("plush_front_compress").qpos[0]))
            c_side = max(0.0, float(self.data.joint("plush_side_compress").qpos[0]))
            self.compression_mm = max(self.compression_mm, (pen_m + c_front + c_side) * 1000.0)
            ch_yaw = abs(math.degrees(float(self.data.joint("chassis_yaw_hinge").qpos[0])))
            pl_yaw = abs(math.degrees(float(self.data.joint("plush_yaw_hinge").qpos[0])))
            self.yaw_kick_deg = max(self.yaw_kick_deg, ch_yaw, pl_yaw)
            self.contact_force_n = total_fn
            self.peak_force_n = max(self.peak_force_n, total_fn)
            self.active_contacts = ncon_p

        plush_pos = self.data.body("plush_core").xpos[:2].copy()
        self.displacement_mm = float(np.linalg.norm(plush_pos - self._plush_pos0)) * 1000.0

        thr = self.thresholds
        hazards: list[str] = []
        if (
            self.peak_force_n > thr.get("plush_force_limit_n", 18.0)
            or (
                spd >= thr.get("plush_wedge_speed_m_s", 0.70)
                and self.yaw_kick_deg >= thr.get("plush_yaw_kick_limit_deg", 10.0)
            )
        ):
            hazards.append("mujoco_plush_wedge_stall")
        self.active_hazards = hazards

    def _step_drivetrain(self, cmd: dict[str, Any], steps: int) -> None:
        spd = float(cmd.get("approach_speed_m_s", 0.30))
        mu = max(0.05, float(cmd.get("surface_mu", self.robot_params.get("surface_mu", 0.35))))
        curb_mm = float(cmd.get("curb_height_mm", 0.0))
        max_torque = bool(cmd.get("max_torque_mode", spd >= 1.0 and curb_mm < 5.0))

        for g in range(int(self.model.ngeom)):
            if self.model.geom(g).name in ("arena_floor_slab_col", "left_wheel_col", "right_wheel_col"):
                self.model.geom_friction[g][0] = mu

        left_wg = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, "left_wheel_col")
        mjcf_wheel_r = float(self.model.geom_size[left_wg][0]) if left_wg >= 0 else 0.040
        cfg_wheel_r = max(0.01, float(self.robot_params.get("wheel_radius_m", mjcf_wheel_r)))
        r_scale = mjcf_wheel_r / cfg_wheel_r
        stall_t = max(0.2, float(self.robot_params.get("motor_stall_torque_nm", 2.6478))) * r_scale
        no_load_w = max(1.0, float(self.robot_params.get("motor_no_load_omega_rad_s", 15.707963))) / r_scale
        curb_m = max(0.0, min(0.050, curb_mm * 0.001))

        robot_bids = {
            mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, n)
            for n in ("robot_chassis", "left_drive_wheel", "right_drive_wheel")
        }
        curb_bid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "divider_curb")

        for _ in range(steps):
            s_idx = self.step_count
            self.data.actuator("curb_height_servo").ctrl = curb_m
            vx = float(self.data.sensor("chassis_vel").data[0])
            wl = float(self.data.joint("left_wheel_hinge").qvel[0])
            wr = float(self.data.joint("right_wheel_hinge").qvel[0])

            if s_idx < 20 or spd <= 1e-4:
                tl = 0.0
                tr = 0.0
            elif max_torque:
                tl = stall_t * (1.0 - wl / no_load_w)
                tr = stall_t * (1.0 - wr / no_load_w)
            elif curb_m >= 0.015 and s_idx >= 280 and vx > 0.25:
                tl = -stall_t * 0.95
                tr = -stall_t * 0.95
            else:
                ramp = min(1.0, float(s_idx - 20) / 100.0)
                w_ref = (spd * ramp) / mjcf_wheel_r
                tl = max(-stall_t, min(stall_t, 0.25 * (w_ref - wl)))
                tr = max(-stall_t, min(stall_t, 0.25 * (w_ref - wr)))

            self.data.actuator("left_wheel_motor").ctrl = tl
            self.data.actuator("right_wheel_motor").ctrl = tr
            mujoco.mj_step(self.model, self.data)
            self.step_count += 1
            if not (np.all(np.isfinite(self.data.qpos)) and np.all(np.isfinite(self.data.qvel))):
                self.all_finite = False
                break

            total_fn = 0.0
            curb_fn = 0.0
            ncon_r = 0
            for i in range(int(self.data.ncon)):
                c = self.data.contact[i]
                b1 = int(self.model.geom_bodyid[c.geom1])
                b2 = int(self.model.geom_bodyid[c.geom2])
                if (b1 in robot_bids) == (b2 in robot_bids):
                    continue
                other_b = b2 if b1 in robot_bids else b1
                mujoco.mj_contactForce(self.model, self.data, i, self._c_vec)
                fn = abs(float(self._c_vec[0]))
                total_fn += fn
                if other_b == curb_bid:
                    curb_fn += fn
                ncon_r += 1

            self.contact_force_n = total_fn
            self.active_contacts = ncon_r
            if s_idx >= 20:
                self.peak_force_n = max(self.peak_force_n, total_fn)
                self.peak_curb_force_n = max(self.peak_curb_force_n, curb_fn)
                self.tip_deg = max(self.tip_deg, _quat_tilt_deg(self.data.body("robot_chassis").xquat))
            if s_idx >= 25 and spd > 1e-4:
                vx_now = float(self.data.sensor("chassis_vel").data[0])
                v_w = 0.5 * (float(self.data.joint("left_wheel_hinge").qvel[0]) + float(self.data.joint("right_wheel_hinge").qvel[0])) * mjcf_wheel_r
                denom = max(abs(v_w), abs(vx_now), 0.20)
                self.slip_ratio = max(self.slip_ratio, abs(v_w - vx_now) / denom)

        self.displacement_mm = float(self.data.body("robot_chassis").xpos[0]) * 1000.0
        self.chassis_speed_m_s = float(self.data.sensor("chassis_vel").data[0])
        self.yaw_kick_deg = _quat_yaw_deg(self.data.body("robot_chassis").xquat)

        thr = self.thresholds
        hazards: list[str] = []
        if self.slip_ratio >= thr.get("slip_ratio_limit", 0.35):
            hazards.append("mujoco_wheel_slip_limit")
        if self.tip_deg >= thr.get("tip_angle_limit_deg", 9.0) or (
            curb_m >= 0.015 and self.peak_curb_force_n > thr.get("curb_impact_force_limit_n", 45.0)
        ):
            hazards.append("mujoco_chassis_tip_risk")
        self.active_hazards = hazards

    def _step_flat_floor_tire(self, cmd: dict[str, Any], steps: int) -> None:
        lift_n = float(cmd.get("lift_force_n", 8.0))
        gate_n = float(cmd.get("gate_force_n", 4.0))
        gate_stroke = float(cmd.get("gate_stroke_mm", 54.0))
        lat_mm = float(cmd.get("lateral_offset_mm", 0.0))
        spd = max(0.05, float(cmd.get("approach_speed_m_s", 0.22)))
        default_mu = float(self.robot_params.get("tire_ground_mu", self.robot_params.get("surface_mu", 0.65)))
        mu = max(0.05, float(cmd.get("surface_mu", default_mu)))
        curb_mm = max(0.0, float(cmd.get("curb_height_mm", 0.0)))

        for g in range(int(self.model.ngeom)):
            gname = self.model.geom(g).name
            if gname == "bare_floor_plinth_col" or gname.startswith("spare_tire_seg_"):
                self.model.geom_friction[g][0] = mu

        lat_m = max(-0.055, min(0.055, lat_mm * 0.001))
        gate_frac = max(0.0, min(1.0, gate_stroke / 54.0))
        seam_ctrl = 0.0 if curb_mm <= 0.0 else min(0.020, 0.002 + curb_mm * 0.001)

        tire_bid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "spare_tire")
        gate_bid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "front_retention_gate")
        scoop_bid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "scoop_spring_wedge")
        root_bid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "flat_floor_tire_acquisition_bench_root")
        seam_bid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "floor_seam_lip")

        for _ in range(steps):
            s_idx = self.step_count
            self.data.actuator("seam_height_servo").ctrl = seam_ctrl
            self.data.actuator("fork_lateral_servo").ctrl = lat_m
            if s_idx >= 30:
                t_app = float(s_idx - 30) * 0.002
                self.data.actuator("fork_approach_servo").ctrl = min(0.062, spd * t_app)
            else:
                self.data.actuator("fork_approach_servo").ctrl = 0.0

            if s_idx >= 240:
                self.data.actuator("fork_lift_motor").ctrl = lift_n
                self.data.actuator("gate_pinch_motor").ctrl = gate_n * gate_frac
            elif s_idx >= 210:
                self.data.actuator("fork_lift_motor").ctrl = 0.0
                self.data.actuator("gate_pinch_motor").ctrl = gate_n * gate_frac
            else:
                self.data.actuator("fork_lift_motor").ctrl = 0.0
                self.data.actuator("gate_pinch_motor").ctrl = -4.0

            mujoco.mj_step(self.model, self.data)
            self.step_count += 1
            if not (np.all(np.isfinite(self.data.qpos)) and np.all(np.isfinite(self.data.qvel))):
                self.all_finite = False
                break

            total_fn = 0.0
            gate_fn = 0.0
            scoop_floor_fn = 0.0
            pen_m = 0.0
            ncon_t = 0
            for i in range(int(self.data.ncon)):
                c = self.data.contact[i]
                b1 = int(self.model.geom_bodyid[c.geom1])
                b2 = int(self.model.geom_bodyid[c.geom2])
                mujoco.mj_contactForce(self.model, self.data, i, self._c_vec)
                fn = abs(float(self._c_vec[0]))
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

            self.contact_force_n = total_fn
            self.peak_force_n = max(self.peak_force_n, total_fn)
            self.peak_gate_pinch_n = max(self.peak_gate_pinch_n, gate_fn)
            if s_idx < 210:
                self.peak_scoop_floor_n = max(self.peak_scoop_floor_n, scoop_floor_fn)
            self.compression_mm = max(self.compression_mm, pen_m * 1000.0)
            self.active_contacts = ncon_t

        tire_pos = self.data.body("spare_tire").xpos.copy()
        self.displacement_mm = (float(tire_pos[2]) - self._tire_z0) * 1000.0
        tire_push_mm = (float(tire_pos[0]) - self._tire_x0) * 1000.0
        self.tip_deg = _quat_tilt_deg(self.data.body("spare_tire").xquat)
        approach_mm = float(self.data.joint("fork_approach_x").qpos[0]) * 1000.0
        fork_lift_mm = float(self.data.joint("fork_lift_z").qpos[0]) * 1000.0

        thr = self.thresholds
        hazards: list[str] = []
        floor_bound = (
            self.peak_scoop_floor_n > thr.get("scoop_bind_force_n", 12.0)
            or (self.step_count >= 210 and approach_mm < thr.get("min_approach_mm", 45.0))
        )
        if floor_bound:
            hazards.append("mujoco_scoop_floor_bind")
        if abs(lat_mm) > thr.get("max_lateral_offset_mm", 20.0) or (
            not floor_bound
            and (
                (fork_lift_mm > 15.0 and self.displacement_mm < 5.0)
                or tire_push_mm > thr.get("max_tire_push_mm", 38.0)
                or self.tip_deg > thr.get("max_tire_tilt_deg", 18.0)
            )
        ):
            hazards.append("mujoco_tire_push_away")
        if self.peak_gate_pinch_n > thr.get("pinch_force_limit_n", 15.0) or (
            abs(lat_mm) <= thr.get("max_lateral_offset_mm", 20.0)
            and self.peak_force_n > thr.get("pinch_force_limit_n", 15.0) * 2.0
        ):
            hazards.append("mujoco_gate_pinch_jam")
        if not floor_bound and (
            lift_n < thr.get("lift_stall_force_n", 2.8)
            or (
                self.step_count >= 310
                and abs(lat_mm) <= thr.get("max_lateral_offset_mm", 20.0)
                and fork_lift_mm < thr.get("min_lift_height_mm", 12.0)
            )
        ):
            hazards.append("mujoco_lift_stall")
        self.active_hazards = hazards

    def _step_bore_mandrel_fork(self, cmd: dict[str, Any], steps: int) -> None:
        lift_n = float(cmd.get("lift_force_n", 10.0))
        gate_n = float(cmd.get("gate_force_n", 6.0))
        gate_stroke = float(cmd.get("gate_stroke_mm", 54.0))
        lat_mm = float(cmd.get("lateral_offset_mm", 0.0))
        default_mu = self.robot_params.get("tire_ground_mu", self.robot_params.get("surface_mu", 0.65))
        mu = max(0.05, float(cmd.get("surface_mu", default_mu)))
        for g in range(int(self.model.ngeom)):
            gname = self.model.geom(g).name
            if gname == "bare_floor_plinth_col" or (gname.startswith("spare_tire_seg_") and gname.endswith("_col")):
                self.model.geom_friction[g][0] = mu

        lat_m = max(-0.055, min(0.055, lat_mm * 0.001))
        gate_frac = max(0.0, min(1.0, gate_stroke / 54.0))
        shoe_ctrl_each = (gate_n * gate_frac) / 3.0

        tire_bid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "spare_tire")
        shoe_bids = {
            mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, f"mandrel_shoe_{k}")
            for k in range(3)
        }

        for _ in range(steps):
            s_idx = self.step_count
            self.data.actuator("mandrel_lateral_servo").ctrl = lat_m
            q_z = float(self.data.joint("mandrel_lift_z").qpos[0])
            qv_z = float(self.data.joint("mandrel_lift_z").qvel[0])
            if s_idx < 25:
                self.data.actuator("mandrel_lift_motor").ctrl = 0.0
                for k in range(3):
                    self.data.actuator(f"shoe_{k}_clamp_motor").ctrl = -2.0
            elif s_idx < 125:
                pd_f = 650.0 * (-0.028 - q_z) - 35.0 * qv_z
                self.data.actuator("mandrel_lift_motor").ctrl = max(-8.0, min(8.0, pd_f))
                for k in range(3):
                    self.data.actuator(f"shoe_{k}_clamp_motor").ctrl = -2.0
            elif s_idx < 180:
                self.data.actuator("mandrel_lift_motor").ctrl = 0.0
                for k in range(3):
                    self.data.actuator(f"shoe_{k}_clamp_motor").ctrl = shoe_ctrl_each
            else:
                self.data.actuator("mandrel_lift_motor").ctrl = lift_n
                for k in range(3):
                    self.data.actuator(f"shoe_{k}_clamp_motor").ctrl = shoe_ctrl_each

            mujoco.mj_step(self.model, self.data)
            self.step_count += 1
            if not (np.all(np.isfinite(self.data.qpos)) and np.all(np.isfinite(self.data.qvel))):
                self.all_finite = False
                break

            cur_z_mm = float(self.data.joint("mandrel_lift_z").qpos[0]) * 1000.0
            if s_idx < 180:
                self.max_insert_depth_mm = max(self.max_insert_depth_mm, -cur_z_mm)

            total_fn = 0.0
            shoe_fn = 0.0
            pen_m = 0.0
            ncon_t = 0
            for i in range(int(self.data.ncon)):
                c = self.data.contact[i]
                b1 = int(self.model.geom_bodyid[c.geom1])
                b2 = int(self.model.geom_bodyid[c.geom2])
                if b1 != tire_bid and b2 != tire_bid:
                    continue
                other_b = b2 if b1 == tire_bid else b1
                mujoco.mj_contactForce(self.model, self.data, i, self._c_vec)
                fn = abs(float(self._c_vec[0]))
                total_fn += fn
                if other_b in shoe_bids:
                    shoe_fn += fn
                pen_m = max(pen_m, max(0.0, -float(c.dist)))
                ncon_t += 1

            self.contact_force_n = total_fn
            self.peak_force_n = max(self.peak_force_n, total_fn)
            self.peak_gate_pinch_n = max(self.peak_gate_pinch_n, shoe_fn)
            self.compression_mm = max(self.compression_mm, pen_m * 1000.0)
            self.active_contacts = ncon_t

        tire_pos = self.data.body("spare_tire").xpos.copy()
        self.displacement_mm = (float(tire_pos[2]) - self._tire_z0) * 1000.0
        self.tip_deg = _quat_tilt_deg(self.data.body("spare_tire").xquat)
        carriage_lift_mm = (float(self.data.joint("mandrel_lift_z").qpos[0]) + 0.028) * 1000.0

        thr = self.thresholds
        hazards: list[str] = []
        bore_missed = (
            abs(lat_mm) > thr.get("max_lateral_offset_mm", 16.0)
            or (self.step_count >= 125 and self.max_insert_depth_mm < thr.get("min_insert_depth_mm", 20.0))
        )
        if bore_missed:
            hazards.append("mujoco_mandrel_bore_miss")
        if self.peak_gate_pinch_n > thr.get("shoe_overclamp_force_n", 18.0) or (
            not bore_missed and self.peak_force_n > thr.get("shoe_overclamp_force_n", 18.0) * 1.5
        ):
            hazards.append("mujoco_shoe_overclamp_jam")
        if not bore_missed and (
            lift_n < thr.get("lift_stall_force_n", 4.2)
            or (self.step_count >= 250 and carriage_lift_mm < thr.get("min_lift_height_mm", 12.0))
        ):
            hazards.append("mujoco_lift_stall")
        if not bore_missed and carriage_lift_mm >= thr.get("min_lift_height_mm", 12.0) and (
            self.displacement_mm < 5.0 or self.tip_deg > thr.get("max_tire_tilt_deg", 18.0)
        ):
            hazards.append("mujoco_tire_drop")
        self.active_hazards = hazards

    def snapshot(self) -> dict[str, Any]:
        return {
            "ok": True,
            "backend": "local_sidecar",
            "mujoco_version": str(mujoco.__version__),
            "bench_id": self.bench_id,
            "sim_time_s": round(float(self.data.time), 6),
            "step_count": int(self.step_count),
            "contact_force_n": round(float(self.contact_force_n), 4),
            "peak_force_n": round(float(self.peak_force_n), 4),
            "compression_mm": round(float(self.compression_mm), 4),
            "displacement_mm": round(float(self.displacement_mm), 4),
            "yaw_kick_deg": round(float(self.yaw_kick_deg), 4),
            "slip_ratio": round(float(self.slip_ratio), 4),
            "tip_deg": round(float(self.tip_deg), 4),
            "chassis_speed_m_s": round(float(self.chassis_speed_m_s), 4),
            "active_contacts": int(self.active_contacts),
            "active_hazards": list(self.active_hazards),
            "hazard_triggered": len(self.active_hazards) > 0,
            "qpos": [round(float(v), 6) for v in self.data.qpos],
            "all_finite": bool(self.all_finite),
        }


class SidecarEngine:
    """Thread-safe manager holding MuJoCo 4.1.0 bench runtimes."""

    def __init__(self, benches_json: Path = DEFAULT_BENCHES_JSON) -> None:
        raw = json.loads(benches_json.read_text(encoding="utf-8"))
        self._lock = threading.Lock()
        self._benches: dict[str, BenchRuntime] = {}
        for spec in raw.get("benches", []):
            rt = BenchRuntime(spec)
            self._benches[rt.bench_id] = rt

    def bench_ids(self) -> list[str]:
        return list(self._benches.keys())

    def health(self) -> dict[str, Any]:
        return {
            "ok": True,
            "backend": "local_sidecar",
            "mujoco_version": str(mujoco.__version__),
            "benches": self.bench_ids(),
        }

    def reset(self, bench_id: str, robot_params: dict[str, Any] | None = None) -> dict[str, Any]:
        with self._lock:
            rt = self._benches.get(bench_id)
            if rt is None:
                raise KeyError(f"Unknown bench_id: {bench_id!r}")
            return rt.reset(robot_params)

    def step(
        self,
        bench_id: str,
        cmd: dict[str, Any],
        substeps: int = 25,
        robot_params: dict[str, Any] | None = None,
        reset_first: bool = False,
    ) -> dict[str, Any]:
        with self._lock:
            rt = self._benches.get(bench_id)
            if rt is None:
                raise KeyError(f"Unknown bench_id: {bench_id!r}")
            return rt.step(cmd, substeps, robot_params, reset_first=reset_first)


class SidecarHTTPServer(ThreadingHTTPServer):
    allow_reuse_address = True

    def __init__(self, host: str, port: int, engine: SidecarEngine) -> None:
        safe_host = validate_loopback_host(host)
        self.address_family = socket.AF_INET6 if safe_host == "::1" else socket.AF_INET
        self.engine = engine
        super().__init__((safe_host, int(port)), SidecarRequestHandler)


class SidecarRequestHandler(BaseHTTPRequestHandler):
    server: SidecarHTTPServer

    def log_message(self, format: str, *args: Any) -> None:
        return

    def _write_json(self, status: int, payload: dict[str, Any]) -> None:
        body = (json.dumps(payload, ensure_ascii=True, allow_nan=False) + "\n").encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        origin = self.headers.get("Origin", "")
        if is_loopback_origin(origin):
            self.send_header("Access-Control-Allow-Origin", origin)
            self.send_header("Vary", "Origin")
        self.end_headers()
        self.wfile.write(body)

    def _read_json_body(self) -> dict[str, Any]:
        length_str = self.headers.get("Content-Length", "0")
        try:
            length = int(length_str)
        except ValueError as exc:
            raise ValueError("Invalid Content-Length header") from exc
        if length < 0 or length > MAX_BODY_BYTES:
            raise ValueError(f"Request body exceeds limit ({MAX_BODY_BYTES} bytes)")
        raw = self.rfile.read(length) if length > 0 else b"{}"
        parsed = json.loads(raw.decode("utf-8"), parse_constant=_reject_non_finite_json_constant)
        if not isinstance(parsed, dict):
            raise ValueError("JSON body must be an object")
        return parsed

    def do_OPTIONS(self) -> None:
        origin = self.headers.get("Origin", "")
        self.send_response(204)
        if is_loopback_origin(origin):
            self.send_header("Access-Control-Allow-Origin", origin)
            self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
            self.send_header("Access-Control-Allow-Headers", "Content-Type")
            self.send_header("Vary", "Origin")
        self.end_headers()

    def do_GET(self) -> None:
        path = urlparse(self.path).path
        if path == "/health":
            self._write_json(200, self.server.engine.health())
            return
        self._write_json(404, {"ok": False, "error": f"Unknown endpoint: {path}"})

    def do_POST(self) -> None:
        path = urlparse(self.path).path
        if path not in ("/reset", "/step"):
            self._write_json(404, {"ok": False, "error": f"Unknown endpoint: {path}"})
            return

        try:
            payload = self._read_json_body()
        except (ValueError, json.JSONDecodeError) as exc:
            self._write_json(400, {"ok": False, "error": str(exc)})
            return

        bench_id_raw = payload.get("bench_id", "")
        if not isinstance(bench_id_raw, str) or not bench_id_raw.strip():
            self._write_json(400, {"ok": False, "error": "Missing required string field 'bench_id'"})
            return
        bench_id = bench_id_raw.strip()

        robot_params = payload.get("robot_params")
        if robot_params is not None and not isinstance(robot_params, dict):
            self._write_json(400, {"ok": False, "error": "'robot_params' must be an object"})
            return

        try:
            if path == "/reset":
                self._write_json(200, self.server.engine.reset(bench_id, robot_params))
                return
            cmd = payload.get("cmd", {})
            if not isinstance(cmd, dict):
                raise ValueError("'cmd' must be an object")
            if not cmd:
                # Allow flat keys for convenience
                cmd = {
                    k: payload[k]
                    for k in (
                        "lift_force_n",
                        "gate_force_n",
                        "gate_stroke_mm",
                        "lateral_offset_mm",
                        "approach_speed_m_s",
                        "surface_mu",
                        "curb_height_mm",
                        "max_torque_mode",
                    )
                    if k in payload
                }
            substeps = _parse_substeps(payload, "substeps", 25)
            reset_first_raw = payload.get("reset_first", False)
            if not isinstance(reset_first_raw, bool):
                raise ValueError("Field 'reset_first' must be a boolean")
            snap = self.server.engine.step(bench_id, cmd, substeps, robot_params, reset_first=reset_first_raw)
            self._write_json(200, snap)
        except KeyError as exc:
            self._write_json(404, {"ok": False, "error": str(exc)})
        except (TypeError, ValueError) as exc:
            self._write_json(400, {"ok": False, "error": str(exc)})


def parse_args(argv: list[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Loopback-only HTTP JSON sidecar stepping real MuJoCo 4.1.0 soft-contact benches."
    )
    parser.add_argument(
        "--host",
        default="127.0.0.1",
        help="Bind host (strictly loopback-only: 127.0.0.1, localhost, or ::1).",
    )
    parser.add_argument(
        "--port",
        type=int,
        default=8765,
        help="TCP port to listen on (default: 8765).",
    )
    parser.add_argument(
        "--benches-json",
        type=Path,
        default=DEFAULT_BENCHES_JSON,
        help="Path to soft-contact-benches.json.",
    )
    return parser.parse_args(argv)


def main(argv: list[str]) -> int:
    args = parse_args(argv)
    try:
        safe_host = validate_loopback_host(args.host)
    except ValueError as exc:
        print(f"SECURITY ERROR: {exc}", file=sys.stderr)
        return 2

    engine = SidecarEngine(args.benches_json)
    server = SidecarHTTPServer(safe_host, args.port, engine)
    bound_host, bound_port = server.server_address[:2]
    display_host = f"[{bound_host}]" if ":" in str(bound_host) else str(bound_host)
    print(
        f"MuJoCo {mujoco.__version__} loopback sidecar listening on "
        f"http://{display_host}:{bound_port} ({len(engine.bench_ids())} benches)",
        flush=True,
    )
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
