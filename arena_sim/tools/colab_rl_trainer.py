#!/usr/bin/env python3
"""Vectorized PyTorch CUDA / NumPy CPU batched RL trainer for arena_sim.

Accelerates large-population multi-regime curriculum evolutionary search
(antithetic rank-weighted CEM) over both ``rl-policy/1`` (38-weight linear)
and ``rl-policy/2`` (``18 -> H -> 2`` ``tanh`` MLP) on Google Colab GPUs
(e.g., L4/T4/A100 via PyTorch CUDA) while falling back cleanly to vectorized
NumPy on local CPU / CI without requiring PyTorch locally.

All worlds, routes, G02 physical/nominal barrier splits, and policy schemas
are constructed directly through ``train_modular_rl.py`` so emitted JSON
policies pass ``train_modular_rl.validate_policy_payload()`` verbatim and
load directly into Godot ``MissionController``.
"""
from __future__ import annotations

import argparse
import contextlib
import hashlib
import json
import math
import pathlib
import random
import sys
import time
from typing import Any

import numpy as np

sys.dont_write_bytecode = True

try:
    from arena_sim.tools import train_modular_rl as tmr
except ImportError:
    _here = pathlib.Path(__file__).resolve().parent
    if str(_here) not in sys.path:
        sys.path.insert(0, str(_here))
    import train_modular_rl as tmr  # type: ignore[no-redef]


PHASE_ENTER = 0
PHASE_LAP = 1
PHASE_TO_PIT = 2
PHASE_EXCHANGE = 3
PHASE_EXIT_PIT = 4
PHASE_PARK = 5
PHASE_DONE = 6
PHASE_STOPPED = 7

# Map compact internal phase code -> MissionController PHASE_ORDER index for obs[10]
PHASE_CODE_TO_OBS_IDX = (2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0)
ROUTE_PHASE_NAMES = ("ENTER", "LAP", "TO_PIT", "EXIT_PIT", "PARK")
PHASE_TO_ROUTE_SLOT = (0, 1, 2, 2, 3, 4, 4, 4)

# Index layout for PackedWorlds.p2_params (shared by PackedWorlds and _torch_pico2_* kernels)
_P2_HALF_TRACK_M = 0
_P2_MAX_WHEEL_SPEED_M_S = 1
_P2_ACCEL_STEP = 2
_P2_BRAKE_STEP = 3
_P2_YAW_STEP = 4
_P2_INV_WHEEL_R = 5
_P2_SCALE_ENC = 6
_P2_RPM_SCALE = 7
_P2_MAX_STEP_PWM = 8
_P2_KP = 9
_P2_KI = 10
_P2_KFF_L = 11
_P2_KFF_R = 12
_P2_STATIC_L = 13
_P2_STATIC_R = 14
_P2_PARAM_COUNT = 15


def _select_backend(requested: str, device_req: str) -> tuple[str, Any, Any]:
    req = requested.strip().lower()
    if req not in ("auto", "torch", "numpy"):
        raise tmr.ValidationError(f"Unsupported --backend {requested!r} (expected auto|torch|numpy)")
    if req in ("auto", "torch"):
        try:
            import torch  # type: ignore[import-not-found]
            if device_req == "auto":
                use_cuda = bool(torch.cuda.is_available())
                if req == "auto" and not use_cuda:
                    return "numpy", None, "cpu"
                dev = torch.device("cuda" if use_cuda else "cpu")
            else:
                dev = torch.device(device_req)
            return "torch", torch, dev
        except ImportError:
            if req == "torch":
                raise tmr.ValidationError("--backend torch requested but PyTorch is not installed")
    return "numpy", None, "cpu"


_TORCH_COMPILED_CACHE: dict[str, Any] = {}


class _ArrayOps:
    """Minimal unified array abstraction over PyTorch (CUDA/CPU) and NumPy (CPU)."""

    def __init__(self, backend: str, torch_mod: Any, device: Any, dtype_name: str = "float32") -> None:
        self.backend = backend
        self.torch = torch_mod
        self.device = device
        self.dtype_name = dtype_name
        self.is_torch = (backend == "torch")
        self._scalar_cache: dict[tuple[Any, Any], Any] = {}
        if self.is_torch:
            self.fdtype = torch_mod.float64 if dtype_name == "float64" else torch_mod.float32
            self.idtype = torch_mod.int64
            self.bdtype = torch_mod.bool
            self.use_compile = str(device).startswith("cuda") and hasattr(torch_mod, "compile")
        else:
            self.fdtype = np.float64 if dtype_name == "float64" else np.float32
            self.idtype = np.int64
            self.bdtype = np.bool_
            self.use_compile = False

    def get_compiled(self, key: str, fn: Any) -> Any:
        if not self.use_compile:
            return fn
        cache_key = f"{key}:{self.dtype_name}"
        cached = _TORCH_COMPILED_CACHE.get(cache_key)
        if cached is not None:
            return cached
        try:
            compiled = self.torch.compile(fn, mode="default", dynamic=True)
        except Exception as exc:
            _TORCH_COMPILED_CACHE[cache_key] = fn
            print(
                f"WARNING: torch.compile({key}) failed ({type(exc).__name__}: {exc}); "
                f"falling back to eager execution (substantially slower on CUDA).",
                file=sys.stderr,
                flush=True,
            )
            return fn

        # PyTorch 2.x torch.compile is lazy: real TorchDynamo/Inductor/Triton failures raise on
        # first invocation. Guard call #1, promote compiled into cache on success, and fall back
        # once with a warning if compilation fails while eager execution succeeds.
        state: list[Any] = [compiled, False]

        def _guarded(*args: Any, **kwargs: Any) -> Any:
            if state[1]:
                return state[0](*args, **kwargs)
            try:
                res = compiled(*args, **kwargs)
            except Exception as exc:
                if isinstance(exc, (KeyboardInterrupt, SystemExit, MemoryError)):
                    raise
                res = fn(*args, **kwargs)
                state[0] = fn
                state[1] = True
                _TORCH_COMPILED_CACHE[cache_key] = fn
                print(
                    f"WARNING: torch.compile({key}) failed on first call ({type(exc).__name__}: {exc}); "
                    f"falling back to eager execution (substantially slower on CUDA).",
                    file=sys.stderr,
                    flush=True,
                )
                return res
            state[1] = True
            _TORCH_COMPILED_CACHE[cache_key] = compiled
            return res

        _TORCH_COMPILED_CACHE[cache_key] = _guarded
        return _guarded

    def mark_static_dim(self, tensor: Any, dim: int) -> None:
        if not self.use_compile:
            return
        dynamo = getattr(self.torch, "_dynamo", None)
        mark_fn = getattr(dynamo, "mark_static", None)
        if callable(mark_fn):
            mark_fn(tensor, dim)

    def _scalar(self, val: Any, dtype: Any) -> Any:
        key = (val, dtype)
        t = self._scalar_cache.get(key)
        if t is None:
            t = self.torch.tensor(val, dtype=dtype, device=self.device)
            self._scalar_cache[key] = t
        return t

    def f(self, arr: Any) -> Any:
        if self.is_torch:
            return self.torch.as_tensor(arr, dtype=self.fdtype, device=self.device)
        return np.asarray(arr, dtype=self.fdtype)

    def i(self, arr: Any) -> Any:
        if self.is_torch:
            return self.torch.as_tensor(arr, dtype=self.idtype, device=self.device)
        return np.asarray(arr, dtype=self.idtype)

    def b(self, arr: Any) -> Any:
        if self.is_torch:
            return self.torch.as_tensor(arr, dtype=self.bdtype, device=self.device)
        return np.asarray(arr, dtype=self.bdtype)

    def zeros(self, shape: tuple[int, ...]) -> Any:
        if self.is_torch:
            return self.torch.zeros(shape, dtype=self.fdtype, device=self.device)
        return np.zeros(shape, dtype=self.fdtype)

    def zeros_i(self, shape: tuple[int, ...]) -> Any:
        if self.is_torch:
            return self.torch.zeros(shape, dtype=self.idtype, device=self.device)
        return np.zeros(shape, dtype=self.idtype)

    def zeros_b(self, shape: tuple[int, ...]) -> Any:
        if self.is_torch:
            return self.torch.zeros(shape, dtype=self.bdtype, device=self.device)
        return np.zeros(shape, dtype=self.bdtype)

    def full(self, shape: tuple[int, ...], val: float) -> Any:
        if self.is_torch:
            return self.torch.full(shape, val, dtype=self.fdtype, device=self.device)
        return np.full(shape, val, dtype=self.fdtype)

    def arange_i(self, n: int) -> Any:
        if self.is_torch:
            return self.torch.arange(n, dtype=self.idtype, device=self.device)
        return np.arange(n, dtype=self.idtype)

    def cos(self, x: Any) -> Any:
        return self.torch.cos(x) if self.is_torch else np.cos(x)

    def sin(self, x: Any) -> Any:
        return self.torch.sin(x) if self.is_torch else np.sin(x)

    def atan2(self, y: Any, x: Any) -> Any:
        return self.torch.atan2(y, x) if self.is_torch else np.arctan2(y, x)

    def tanh(self, x: Any) -> Any:
        return self.torch.tanh(x) if self.is_torch else np.tanh(x)

    def sqrt(self, x: Any) -> Any:
        return self.torch.sqrt(x) if self.is_torch else np.sqrt(x)

    def abs(self, x: Any) -> Any:
        return self.torch.abs(x) if self.is_torch else np.abs(x)

    def floor(self, x: Any) -> Any:
        return self.torch.floor(x) if self.is_torch else np.floor(x)

    def round(self, x: Any) -> Any:
        return self.torch.round(x) if self.is_torch else np.round(x)

    def clamp(self, x: Any, lo: Any, hi: Any) -> Any:
        if self.is_torch:
            if self.torch.is_tensor(lo) or self.torch.is_tensor(hi):
                return self.minimum(self.maximum(x, lo), hi)
            return self.torch.clamp(x, min=lo, max=hi)
        return np.clip(x, lo, hi)

    def minimum(self, a: Any, b: Any) -> Any:
        if self.is_torch:
            if not self.torch.is_tensor(b):
                return self.torch.clamp(a, max=b)
            if not self.torch.is_tensor(a):
                return self.torch.clamp(b, max=a)
            return self.torch.minimum(a, b)
        return np.minimum(a, b)

    def maximum(self, a: Any, b: Any) -> Any:
        if self.is_torch:
            if not self.torch.is_tensor(b):
                return self.torch.clamp(a, min=b)
            if not self.torch.is_tensor(a):
                return self.torch.clamp(b, min=a)
            return self.torch.maximum(a, b)
        return np.maximum(a, b)

    def where(self, cond: Any, a: Any, b: Any) -> Any:
        if self.is_torch:
            ta = self.torch.is_tensor(a)
            tb = self.torch.is_tensor(b)
            if not ta and not tb:
                dt = self.fdtype if (isinstance(a, float) or isinstance(b, float)) else self.idtype
                return self.torch.where(cond, self._scalar(a, dt), self._scalar(b, dt))
            if ta and not tb:
                return self.torch.where(cond, a, self._scalar(b, a.dtype))
            if tb and not ta:
                return self.torch.where(cond, self._scalar(a, b.dtype), b)
            if a.dtype != b.dtype:
                b = b.to(dtype=a.dtype)
            return self.torch.where(cond, a, b)
        return np.where(cond, a, b)

    def any_axis(self, x: Any, axis: int) -> Any:
        return self.torch.any(x, dim=axis) if self.is_torch else np.any(x, axis=axis)

    def all_scalar(self, x: Any) -> bool:
        return bool(self.torch.all(x).item()) if self.is_torch else bool(np.all(x))

    def any_scalar(self, x: Any) -> bool:
        return bool(self.torch.any(x).item()) if self.is_torch else bool(np.any(x))

    def argmin(self, x: Any, axis: int) -> Any:
        return self.torch.argmin(x, dim=axis) if self.is_torch else np.argmin(x, axis=axis)

    def min_axis(self, x: Any, axis: int) -> Any:
        if self.is_torch:
            return self.torch.min(x, dim=axis).values
        return np.min(x, axis=axis)

    def stack_last(self, arrs: list[Any]) -> Any:
        if self.is_torch:
            return self.torch.stack(arrs, dim=-1)
        return np.stack(arrs, axis=-1)

    def cat0(self, a: Any, b: Any) -> Any:
        if self.is_torch:
            return self.torch.cat((a, b), dim=0)
        return np.concatenate((a, b), axis=0)

    def to_numpy(self, x: Any) -> np.ndarray:
        if self.is_torch:
            return x.detach().cpu().numpy()
        return np.asarray(x)

    def wrap_angle(self, a: Any) -> Any:
        return ((a + math.pi) % math.tau) - math.pi

    def rand_uniform(self, rng_state: list[Any], shape: tuple[int, ...]) -> Any:
        """Deterministic cross-platform LCG-free PCG/Philox step using numpy or torch generator."""
        if self.is_torch:
            return self.torch.rand(shape, generator=rng_state[0], dtype=self.fdtype, device=self.device)
        return rng_state[0].random(shape, dtype=np.float64).astype(self.fdtype)

    def rand_normal(self, rng_state: list[Any], shape: tuple[int, ...]) -> Any:
        if self.is_torch:
            return self.torch.randn(shape, generator=rng_state[0], dtype=self.fdtype, device=self.device)
        return rng_state[0].standard_normal(shape).astype(self.fdtype)

    def make_rng(self, seed: int) -> list[Any]:
        s = int(seed) & 0x7FFFFFFF
        if self.is_torch:
            g = self.torch.Generator(device=self.device)
            g.manual_seed(s)
            return [g]
        return [np.random.default_rng(s)]


def _poly_to_obb(poly: list[tuple[float, float]]) -> tuple[float, float, float, float, float, float]:
    """Convert a 4-vertex rectangle polygon into exact OBB (cx, cy, hx, hy, ux, uy)."""
    cx = 0.25 * sum(p[0] for p in poly)
    cy = 0.25 * sum(p[1] for p in poly)
    e0x = poly[1][0] - poly[0][0]
    e0y = poly[1][1] - poly[0][1]
    l0 = max(1e-9, math.hypot(e0x, e0y))
    ux = e0x / l0
    uy = e0y / l0
    vx = -uy
    vy = ux
    hx = max(abs((p[0] - cx) * ux + (p[1] - cy) * uy) for p in poly)
    hy = max(abs((p[0] - cx) * vx + (p[1] - cy) * vy) for p in poly)
    return (cx, cy, hx, hy, ux, uy)


def _aabb_to_obb(aabb: tuple[float, float, float, float]) -> tuple[float, float, float, float, float, float]:
    x0, y0, x1, y1 = aabb
    return (0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.5 * abs(x1 - x0), 0.5 * abs(y1 - y0), 1.0, 0.0)


class PackedWorlds:
    """Dense tensor pack of multiple WorldInstance objects across regimes for batched rollout.

    Ordering contract (Wave v26 M6):
    - Caller-order metadata (aligned to ``world_entries`` and ``run_batched_rollout`` outputs):
      ``regime_labels``, ``unique_regimes``, ``regime_idx_np``, ``is_enforced_orig_np``,
      ``pico2_flag_orig_np``, and ``regime_weights_np`` (optional positive weights per regime).
    - Packed-order rollout tensors (stable-partitioned into contiguous ``[pico2 | open-loop]``
      slices of lengths ``p2_world_count`` and ``nom_world_count``): ``route_pts``, ``phys_bar``,
      ``nom_bar``, ``obs_obb``, ``is_enforced``, ``dyn_cols``, etc.
    - Map between orderings with ``packed_to_orig_np``, ``orig_to_packed_np``, and
      ``unpack_to_caller_cw(arr, c_sz)``.
    """

    def __init__(
        self,
        world_entries: list[tuple[str, bool, bool, float, tmr.WorldInstance]],
        robot_cfg: dict[str, Any],
        xp: _ArrayOps,
        *,
        regime_weights: dict[str, float] | None = None,
    ) -> None:
        self.xp = xp
        self.robot_cfg = robot_cfg
        self.count = len(world_entries)
        self.regime_labels = [e[0] for e in world_entries]
        self.unique_regimes = list(dict.fromkeys(self.regime_labels))
        self.regime_idx_np = np.array([self.unique_regimes.index(lbl) for lbl in self.regime_labels], dtype=np.int64)
        self.is_enforced_orig_np = np.array([e[4].lane_rule == "enforced" for e in world_entries], dtype=np.bool_)
        self.pico2_flag_orig_np = np.array([bool(e[2]) for e in world_entries], dtype=np.bool_)
        if regime_weights is not None:
            for rw_lbl, raw_w in regime_weights.items():
                if not tmr._is_finite_number(raw_w) or float(raw_w) <= 0.0:
                    raise tmr.ValidationError(
                        f"PackedWorlds regime_weights[{rw_lbl!r}] must be finite and > 0.0 (got {raw_w!r})"
                    )
        self.regime_weights_np = np.array(
            [float(regime_weights.get(lbl, 1.0)) if regime_weights else 1.0 for lbl in self.unique_regimes],
            dtype=np.float64,
        )

        # Stable-partition packed world tensors into [pico2 | open-loop] so GPU physics
        # runs strictly on active contiguous slices while outputs unpermute to caller order.
        p2_orig = [i for i, e in enumerate(world_entries) if bool(e[2])]
        nom_orig = [i for i, e in enumerate(world_entries) if not bool(e[2])]
        self.p2_world_count = len(p2_orig)
        self.nom_world_count = len(nom_orig)
        self.packed_to_orig_np = np.array(p2_orig + nom_orig, dtype=np.int64)
        orig_to_packed = np.empty((self.count,), dtype=np.int64)
        orig_to_packed[self.packed_to_orig_np] = np.arange(self.count, dtype=np.int64)
        self.orig_to_packed_np = orig_to_packed
        packed_entries = [world_entries[int(oi)] for oi in self.packed_to_orig_np]

        w_count = self.count
        l_max = max(
            len(wi.routes[rname].pts)
            for _, _, _, _, wi in packed_entries
            for rname in ROUTE_PHASE_NAMES
        )
        b_max = max(len(wi.barriers) for _, _, _, _, wi in packed_entries)
        nb_max = max(len(wi.nominal_barrier_aabbs) for _, _, _, _, wi in packed_entries)
        o_max = max(1, max(len(wi.obstacles) for _, _, _, _, wi in packed_entries))

        self.l_max = l_max
        self.b_max = b_max
        self.nb_max = nb_max
        self.o_max = o_max

        route_pts = np.zeros((w_count, 5, l_max, 2), dtype=np.float64)
        route_s = np.zeros((w_count, 5, l_max), dtype=np.float64)
        route_len = np.ones((w_count, 5), dtype=np.int64)
        route_total_s = np.zeros((w_count, 5), dtype=np.float64)
        route_end = np.zeros((w_count, 5, 2), dtype=np.float64)

        phys_bar = np.zeros((w_count, b_max, 6), dtype=np.float64)
        phys_bar_valid = np.zeros((w_count, b_max), dtype=np.bool_)
        nom_bar = np.zeros((w_count, nb_max, 6), dtype=np.float64)
        nom_bar_valid = np.zeros((w_count, nb_max), dtype=np.bool_)

        obs_obb = np.zeros((w_count, o_max, 6), dtype=np.float64)
        obs_valid = np.zeros((w_count, o_max), dtype=np.bool_)

        start_xy = np.zeros((w_count, 2), dtype=np.float64)
        assigned_box = np.zeros((w_count,), dtype=np.float64)
        lap_length = np.zeros((w_count,), dtype=np.float64)
        is_cw = np.zeros((w_count,), dtype=np.bool_)
        cw_lap_start_idx = np.zeros((w_count,), dtype=np.int64)
        is_enforced = np.zeros((w_count,), dtype=np.bool_)
        sensed_flag = np.zeros((w_count,), dtype=np.bool_)
        g02_tol = np.zeros((w_count,), dtype=np.float64)
        pit_rail_mm = np.zeros((w_count,), dtype=np.float64)
        g02_tire_shift = np.zeros((w_count, 2), dtype=np.float64)
        pit_box_rect = np.zeros((w_count, 4), dtype=np.float64)

        dyn_cols = np.zeros((w_count, 11), dtype=np.float64)
        eff_mass_kg = np.zeros((w_count,), dtype=np.float64)
        eff_yaw_inertia = np.zeros((w_count,), dtype=np.float64)
        roll_weight_n = np.zeros((w_count,), dtype=np.float64)
        v_max_in_s = np.zeros((w_count,), dtype=np.float64)
        w_max_rad_s = np.zeros((w_count,), dtype=np.float64)
        gyro_bias = np.zeros((w_count,), dtype=np.float64)

        # Ring bounds for enforced straightaway white-line violation check (44 <= x <= 80)
        outer_y_lo = np.zeros((w_count,), dtype=np.float64)
        outer_y_hi = np.zeros((w_count,), dtype=np.float64)
        inner_y_lo = np.zeros((w_count,), dtype=np.float64)
        inner_y_hi = np.zeros((w_count,), dtype=np.float64)

        roll_coeff = float(robot_cfg["rolling_resistance_coeff"])

        for w_i, (_lbl, s_flag, _p2_flag, g_tol, wi) in enumerate(packed_entries):
            for r_slot, rname in enumerate(ROUTE_PHASE_NAMES):
                rt = wi.routes[rname]
                n_pts = len(rt.pts)
                route_len[w_i, r_slot] = n_pts
                route_total_s[w_i, r_slot] = rt.length
                route_end[w_i, r_slot, 0] = rt.pts[-1][0]
                route_end[w_i, r_slot, 1] = rt.pts[-1][1]
                pts_arr = np.asarray(rt.pts, dtype=np.float64)
                s_arr = np.asarray(rt.s, dtype=np.float64)
                route_pts[w_i, r_slot, :n_pts, :] = pts_arr
                route_pts[w_i, r_slot, n_pts:, :] = pts_arr[-1]
                route_s[w_i, r_slot, :n_pts] = s_arr
                route_s[w_i, r_slot, n_pts:] = s_arr[-1]

            for b_i, (b_poly, _b_aabb, _b_axes) in enumerate(wi.barriers):
                phys_bar[w_i, b_i, :] = _poly_to_obb(b_poly)
                phys_bar_valid[w_i, b_i] = True
            for nb_i, nb_aabb in enumerate(wi.nominal_barrier_aabbs):
                nom_bar[w_i, nb_i, :] = _aabb_to_obb(nb_aabb)
                nom_bar_valid[w_i, nb_i] = True
            for o_i, (o_poly, _o_aabb, _o_axes) in enumerate(wi.obs_colliders):
                obs_obb[w_i, o_i, :] = _poly_to_obb(o_poly)
                obs_valid[w_i, o_i] = True

            start_xy[w_i, 0] = wi.start_center[0]
            start_xy[w_i, 1] = wi.start_center[1]
            assigned_box[w_i] = float(wi.assigned_box)
            lap_length[w_i] = float(wi.lap_length_in)
            is_cw[w_i] = (wi.direction == "cw")
            if wi.direction == "cw":
                ex, ey = wi.routes["ENTER"].pts[-1]
                cw_lap_start_idx[w_i] = wi.routes["LAP"].nearest(ex, ey, 0, window=len(wi.routes["LAP"].pts))
            is_enforced[w_i] = (wi.lane_rule == "enforced")
            sensed_flag[w_i] = bool(s_flag)
            g02_tol[w_i] = float(g_tol)
            pit_rail_mm[w_i] = float(wi.pit_rail_height_mm)
            g02_tire_shift[w_i, 0] = wi.g02_tire_shift[0]
            g02_tire_shift[w_i, 1] = wi.g02_tire_shift[1]
            bx0, by0, bx1, by1 = wi.pit_boxes[wi.assigned_box]
            pit_box_rect[w_i, :] = (bx0, by0, bx1, by1)

            dyn_cols[w_i, :] = wi.dyn_cache
            eff_mass_kg[w_i] = wi.eff_mass_kg
            eff_yaw_inertia[w_i] = wi.eff_yaw_inertia
            roll_weight_n[w_i] = roll_coeff * wi.eff_mass_kg * tmr.G_MPS2
            v_max_in_s[w_i] = wi.v_max_in_s
            w_max_rad_s[w_i] = wi.w_max_rad_s
            gyro_bias[w_i] = wi.gyro_bias

            if wi.outer_ring:
                outer_y_lo[w_i] = min(p[1] for p in wi.outer_ring)
                outer_y_hi[w_i] = max(p[1] for p in wi.outer_ring)
            if wi.inner_ring:
                inner_y_lo[w_i] = min(p[1] for p in wi.inner_ring)
                inner_y_hi[w_i] = max(p[1] for p in wi.inner_ring)

        self.route_pts = xp.f(route_pts)
        self.route_s = xp.f(route_s)
        self.route_len = xp.i(route_len)
        self.route_total_s = xp.f(route_total_s)
        self.route_end = xp.f(route_end)

        self.phys_bar = xp.f(phys_bar)
        self.phys_bar_valid = xp.b(phys_bar_valid)
        self.nom_bar = xp.f(nom_bar)
        self.nom_bar_valid = xp.b(nom_bar_valid)

        self.obs_obb = xp.f(obs_obb)
        self.obs_valid = xp.b(obs_valid)

        self.start_xy = xp.f(start_xy)
        self.assigned_box = xp.f(assigned_box)
        self.lap_length = xp.f(lap_length)
        self.is_cw = xp.b(is_cw)
        self.cw_lap_start_idx = xp.i(cw_lap_start_idx)
        self.is_enforced = xp.b(is_enforced)
        self.sensed_flag = xp.b(sensed_flag)
        self.any_sensed = bool(np.any(sensed_flag))
        self.any_pico2 = self.p2_world_count > 0
        self.all_pico2 = self.nom_world_count == 0
        self.g02_tol = xp.f(g02_tol)
        self.pit_rail_mm = xp.f(pit_rail_mm)
        self.g02_tire_shift = xp.f(g02_tire_shift)
        self.pit_box_rect = xp.f(pit_box_rect)

        self.dyn_cols = xp.f(dyn_cols)
        self.eff_mass_kg = xp.f(eff_mass_kg)
        self.eff_yaw_inertia = xp.f(eff_yaw_inertia)
        self.roll_weight_n = xp.f(roll_weight_n)
        self.v_max_in_s = xp.f(v_max_in_s)
        self.v_max_m_s = xp.f(v_max_in_s * tmr.IN_TO_M)
        self.w_max_rad_s = xp.f(w_max_rad_s)
        self.gyro_bias = xp.f(gyro_bias)

        self.outer_y_lo = xp.f(outer_y_lo)
        self.outer_y_hi = xp.f(outer_y_hi)
        self.inner_y_lo = xp.f(inner_y_lo)
        self.inner_y_hi = xp.f(inner_y_hi)

        # Static robot constants
        self.has_pickup = bool(robot_cfg["has_pickup"])
        self.is_round = (robot_cfg["chassis_shape"] == "round")
        self.width_in = float(robot_cfg["chassis_width_in"])
        self.length_in = float(robot_cfg["chassis_length_in"])
        self.half_w = 0.5 * self.width_in
        self.half_l = 0.5 * self.length_in
        self.r_sq = self.half_w * self.half_w
        self.tof_rays = int(robot_cfg["tof_ray_count"])

        # Pico 2 loop constants matching train_modular_rl.Pico2LoopModel
        p2_ref = tmr.Pico2LoopModel(robot_cfg, float(v_max_in_s[0]), float(w_max_rad_s[0]))
        self.p2_wheel_r_m = p2_ref.wheel_r_m
        self.p2_half_track_m = p2_ref.half_track_m
        self.p2_cpr_x1 = p2_ref.cpr_x1
        self.p2_max_wheel_speed_m_s = p2_ref.max_wheel_speed_m_s
        self.p2_max_accel = p2_ref.max_accel
        self.p2_max_brake = p2_ref.max_brake
        self.p2_max_yaw_accel = p2_ref.max_yaw_accel
        self.p2_kp = p2_ref.kp
        self.p2_ki = p2_ref.ki
        self.p2_max_slew = p2_ref.max_slew
        self.p2_kff_l = p2_ref.kff_l
        self.p2_kff_r = p2_ref.kff_r
        self.p2_static_l = p2_ref.static_l
        self.p2_static_r = p2_ref.static_r
        p2_dt = tmr.PICO2_DT_S
        # Packed 15-element Pico 2 chassis parameter vector (all rate limits in per-substep units)
        # so multi-chassis runs reuse a single compiled Triton kernel without float specialization.
        p2_vals = [0.0] * _P2_PARAM_COUNT
        p2_vals[_P2_HALF_TRACK_M] = self.p2_half_track_m
        p2_vals[_P2_MAX_WHEEL_SPEED_M_S] = self.p2_max_wheel_speed_m_s
        p2_vals[_P2_ACCEL_STEP] = self.p2_max_accel * p2_dt
        p2_vals[_P2_BRAKE_STEP] = self.p2_max_brake * p2_dt
        p2_vals[_P2_YAW_STEP] = self.p2_max_yaw_accel * p2_dt
        p2_vals[_P2_INV_WHEEL_R] = 1.0 / self.p2_wheel_r_m
        p2_vals[_P2_SCALE_ENC] = (p2_dt / math.tau) * self.p2_cpr_x1
        p2_vals[_P2_RPM_SCALE] = 60.0 / (self.p2_cpr_x1 * p2_dt)
        p2_vals[_P2_MAX_STEP_PWM] = self.p2_max_slew * p2_dt
        p2_vals[_P2_KP] = self.p2_kp
        p2_vals[_P2_KI] = self.p2_ki
        p2_vals[_P2_KFF_L] = self.p2_kff_l
        p2_vals[_P2_KFF_R] = self.p2_kff_r
        p2_vals[_P2_STATIC_L] = self.p2_static_l
        p2_vals[_P2_STATIC_R] = self.p2_static_r
        self.p2_params = xp.f(p2_vals)
        xp.mark_static_dim(self.p2_params, 0)

        # Sensed sensor geometry matching train_modular_rl.SensedPipelineModel
        scale_l = min(1.0, self.length_in / 10.0)
        scale_w = min(1.0, self.width_in / 10.0)
        self.wall_ray_fx_py = (5.0 * scale_l, 5.0 * scale_l, 0.0, 0.0)
        self.wall_ray_fy_py = (2.0 * scale_w, -2.0 * scale_w, 5.0 * scale_w, -5.0 * scale_w)
        self.wall_ray_fx = xp.f(list(self.wall_ray_fx_py))
        self.wall_ray_fy = xp.f(list(self.wall_ray_fy_py))
        self.wall_ray_ang = xp.f([0.5235987755982988, -0.5235987755982988, 1.5707963267948966, -1.5707963267948966])
        self.veh_ray_ang = xp.f([-1.04719755, -0.6981317, -0.34906585, 0.0, 0.34906585, 0.6981317, 1.04719755])
        self.any_cw = bool(np.any(is_cw))
        self.front_x = 0.5 * self.length_in
        wheel_r_in = 0.5 * float(robot_cfg["wheel_diameter_mm"]) * 0.001 * tmr.M_TO_IN
        self.per_count_in = math.tau * wheel_r_in / self.p2_cpr_x1

    def unpack_to_caller_cw(self, arr: Any, c_sz: int) -> np.ndarray:
        """Convert flat packed [W_packed * C] rollout tensor to [C, W_orig] float64 in caller world order."""
        return (
            self.xp.to_numpy(arr)
            .astype(np.float64)
            .reshape(self.count, c_sz)
            .T[:, self.orig_to_packed_np]
        )


def _torch_wheel_forces_fn(
    v_cmd_norm: Any,
    w_cmd_norm: Any,
    cur_v_m_s: Any,
    cur_w_rad_s: Any,
    dyn: Any,
) -> tuple[Any, Any]:
    import torch  # type: ignore[import-not-found]

    wheel_r = dyn[:, 0]
    half_t = dyn[:, 1]
    inv_rated = 1.0 / dyn[:, 2]
    source_v = dyn[:, 3]
    r_source = dyn[:, 4]
    limit_a = dyn[:, 5]
    stall_a = dyn[:, 6]
    no_load_a = dyn[:, 7]
    inv_ideal = 1.0 / dyn[:, 8]
    kt = dyn[:, 9]
    traction_cap = dyn[:, 10]

    omega_l = (cur_v_m_s - half_t * cur_w_rad_s) / wheel_r
    omega_r = (cur_v_m_s + half_t * cur_w_rad_s) / wheel_r

    v_n = torch.clamp(v_cmd_norm, -1.0, 1.0)
    w_n = torch.clamp(w_cmd_norm, -1.0, 1.0)
    duty_l = torch.clamp(v_n - w_n, -1.0, 1.0)
    duty_r = torch.clamp(v_n + w_n, -1.0, 1.0)

    bus_v = source_v
    for _ in range(6):
        i_l = torch.clamp(stall_a * (duty_l * bus_v * inv_rated - omega_l * inv_ideal), -limit_a, limit_a)
        i_r = torch.clamp(stall_a * (duty_r * bus_v * inv_rated - omega_r * inv_ideal), -limit_a, limit_a)
        supply_a = torch.clamp(duty_l * i_l, min=0.0) + torch.clamp(duty_r * i_r, min=0.0)
        bus_v = torch.clamp(source_v - r_source * supply_a, min=0.0)

    i_l = torch.clamp(stall_a * (duty_l * bus_v * inv_rated - omega_l * inv_ideal), -limit_a, limit_a)
    i_r = torch.clamp(stall_a * (duty_r * bus_v * inv_rated - omega_r * inv_ideal), -limit_a, limit_a)

    tau_nl = kt * no_load_a
    sb_l = torch.tanh(omega_l * 2.0)
    tk_l = kt * i_l - tau_nl * sb_l
    sc_l = tau_nl * (1.0 - torch.abs(sb_l))
    tau_l = torch.where(torch.abs(tk_l) <= sc_l, 0.0, tk_l - torch.sign(tk_l) * sc_l)

    sb_r = torch.tanh(omega_r * 2.0)
    tk_r = kt * i_r - tau_nl * sb_r
    sc_r = tau_nl * (1.0 - torch.abs(sb_r))
    tau_r = torch.where(torch.abs(tk_r) <= sc_r, 0.0, tk_r - torch.sign(tk_r) * sc_r)

    fl = torch.clamp(tau_l / wheel_r, -traction_cap, traction_cap)
    fr = torch.clamp(tau_r / wheel_r, -traction_cap, traction_cap)
    return fl + fr, half_t * (fr - fl)


def _torch_nom_substeps_fn(
    v_cmd: Any, w_cmd: Any, v_m_s: Any, w_cur: Any, x: Any, y: Any, th: Any,
    dyn: Any, roll_weight_n: Any, eff_mass_kg: Any, eff_yaw_inertia: Any,
    v_max_m_s: Any, w_max_rad_s: Any, sub_dt: float,
) -> tuple[Any, Any, Any, Any, Any]:
    import torch  # type: ignore[import-not-found]

    for _ in range(tmr.PHYSICS_SUBSTEPS):
        ff, yt = _torch_wheel_forces_fn(v_cmd, w_cmd, v_m_s, w_cur, dyn)
        rf = roll_weight_n * torch.tanh(v_m_s / 0.03)
        v_m_s = torch.clamp(v_m_s + ((ff - rf) / eff_mass_kg) * sub_dt, -v_max_m_s, v_max_m_s)
        w_cur = torch.clamp(w_cur + ((yt - 0.14 * w_cur) / eff_yaw_inertia) * sub_dt, -w_max_rad_s, w_max_rad_s)
        th_m = th + 0.5 * w_cur * sub_dt
        v_st_in = v_m_s * tmr.M_TO_IN
        x = x + v_st_in * torch.cos(th_m) * sub_dt
        y = y + v_st_in * torch.sin(th_m) * sub_dt
        th = ((th + w_cur * sub_dt + math.pi) % math.tau) - math.pi
    return v_m_s, w_cur, x, y, th


def _torch_pico2_scale_cmd_fn(
    v_cmd: Any, w_cmd: Any, v_max_m_s: Any, w_max_rad_s: Any, p2_params: Any,
) -> tuple[Any, Any]:
    """Fused 20 Hz command clamping and wheel-speed saturation prelude for the Pico 2 loop."""
    import torch  # type: ignore[import-not-found]

    ht = p2_params[_P2_HALF_TRACK_M]
    max_ws = p2_params[_P2_MAX_WHEEL_SPEED_M_S]
    req_v_base = torch.clamp(v_cmd, -1.0, 1.0) * v_max_m_s
    req_w_base = torch.clamp(w_cmd, -1.0, 1.0) * w_max_rad_s
    fastest0 = torch.abs(req_v_base) + ht * torch.abs(req_w_base)
    sc0 = torch.where(fastest0 > max_ws, max_ws / torch.clamp(fastest0, min=1e-9), 1.0)
    return req_v_base * sc0, req_w_base * sc0


def _torch_pico2_one_substep_fn(
    req_v: Any, req_w: Any, v_m_s: Any, w_cur: Any, x: Any, y: Any, th: Any,
    sv: Any, sw: Any, enc_acc_l: Any, enc_acc_r: Any, enc_cnt_l: Any, enc_cnt_r: Any,
    pi_int_l: Any, pi_int_r: Any, pi_out_l: Any, pi_out_r: Any,
    dyn: Any, roll_weight_n: Any, eff_mass_kg: Any, eff_yaw_inertia: Any,
    v_max_m_s: Any, w_max_rad_s: Any, p2_params: Any,
) -> tuple[Any, ...]:
    """Single 200 Hz (5 ms) Pico 2 DriveShaper + quantized PI + drivetrain substep.

    Compiled as a 1-substep Triton kernel via ``get_compiled("pico2_one_substep", ...)``
    and invoked ``PICO2_SUBSTEPS_PER_STEP`` (10) times per 20 Hz outer step because
    compiling the full 10x6 unrolled Pico 2 + bus-voltage loop stalls PyTorch 2.14
    Inductor (>8 min on 2-vCPU Colab hosts), whereas the 3x6 nominal loop compiles cleanly.
    ``p2_params`` packs the 15 static chassis constants (with accel/brake/yaw/slew limits
    uniformly in per-substep units) so multi-chassis runs share one compiled kernel.
    """
    import torch  # type: ignore[import-not-found]

    dt_s = tmr.PICO2_DT_S
    ht = p2_params[_P2_HALF_TRACK_M]
    max_ws = p2_params[_P2_MAX_WHEEL_SPEED_M_S]
    accel_step = p2_params[_P2_ACCEL_STEP]
    brake_step = p2_params[_P2_BRAKE_STEP]
    yaw_step = p2_params[_P2_YAW_STEP]
    inv_wr = p2_params[_P2_INV_WHEEL_R]
    scale_enc = p2_params[_P2_SCALE_ENC]
    rpm_scale = p2_params[_P2_RPM_SCALE]
    max_step_pwm = p2_params[_P2_MAX_STEP_PWM]
    kp = p2_params[_P2_KP]
    ki = p2_params[_P2_KI]
    kff_l = p2_params[_P2_KFF_L]
    kff_r = p2_params[_P2_KFF_R]
    static_l = p2_params[_P2_STATIC_L]
    static_r = p2_params[_P2_STATIC_R]

    slowing = (req_v * sv < 0.0) | (torch.abs(req_v) < torch.abs(sv))
    speed_step = torch.where(slowing, brake_step, accel_step)
    dv = torch.clamp(req_v - sv, -speed_step, speed_step)
    dw = torch.clamp(req_w - sw, -yaw_step, yaw_step)
    load = torch.abs(dv) / torch.clamp(speed_step, min=1e-9) + torch.abs(dw) / torch.clamp(yaw_step, min=1e-9)
    inv_load = torch.where(load > 1.0, 1.0 / torch.clamp(load, min=1e-9), 1.0)
    nv = sv + dv * inv_load
    nw = sw + dw * inv_load
    fastest_n = torch.abs(nv) + ht * torch.abs(nw)
    scn = torch.where(fastest_n > max_ws, max_ws / torch.clamp(fastest_n, min=1e-9), 1.0)
    sv = nv * scn
    sw = nw * scn

    target_rpm_l = ((sv - ht * sw) * inv_wr) * tmr.RAD_S_TO_RPM
    target_rpm_r = ((sv + ht * sw) * inv_wr) * tmr.RAD_S_TO_RPM

    omega_l = (v_m_s - ht * w_cur) * inv_wr
    omega_r = (v_m_s + ht * w_cur) * inv_wr
    enc_acc_l = enc_acc_l + omega_l * scale_enc
    enc_acc_r = enc_acc_r + omega_r * scale_enc
    cl = torch.floor(enc_acc_l)
    cr = torch.floor(enc_acc_r)
    meas_rpm_l = (cl - enc_cnt_l) * rpm_scale
    meas_rpm_r = (cr - enc_cnt_r) * rpm_scale
    enc_cnt_l = cl
    enc_cnt_r = cr

    zero_l = torch.abs(target_rpm_l) <= 1e-9
    err_l = target_rpm_l - meas_rpm_l
    ff_l = kff_l * target_rpm_l + torch.where(target_rpm_l > 0.0, static_l, -static_l)
    cand_l = pi_int_l + ki * err_l * dt_s
    unsat_l = ff_l + kp * err_l + cand_l
    windup_l = ((unsat_l > 1.0) & (err_l > 0.0)) | ((unsat_l < -1.0) & (err_l < 0.0))
    pi_int_l = torch.where(zero_l, 0.0, torch.where(windup_l, pi_int_l, cand_l))
    des_l = torch.where(zero_l, 0.0, torch.clamp(ff_l + kp * err_l + pi_int_l, -1.0, 1.0))
    pi_out_l = torch.clamp(des_l, pi_out_l - max_step_pwm, pi_out_l + max_step_pwm)

    zero_r = torch.abs(target_rpm_r) <= 1e-9
    err_r = target_rpm_r - meas_rpm_r
    ff_r = kff_r * target_rpm_r + torch.where(target_rpm_r > 0.0, static_r, -static_r)
    cand_r = pi_int_r + ki * err_r * dt_s
    unsat_r = ff_r + kp * err_r + cand_r
    windup_r = ((unsat_r > 1.0) & (err_r > 0.0)) | ((unsat_r < -1.0) & (err_r < 0.0))
    pi_int_r = torch.where(zero_r, 0.0, torch.where(windup_r, pi_int_r, cand_r))
    des_r = torch.where(zero_r, 0.0, torch.clamp(ff_r + kp * err_r + pi_int_r, -1.0, 1.0))
    pi_out_r = torch.clamp(des_r, pi_out_r - max_step_pwm, pi_out_r + max_step_pwm)

    duty_l = torch.round(pi_out_l * 65535.0) / 65535.0
    duty_r = torch.round(pi_out_r * 65535.0) / 65535.0
    ev = torch.clamp(0.5 * (duty_l + duty_r), -1.0, 1.0)
    ew = torch.clamp(0.5 * (duty_r - duty_l), -1.0, 1.0)

    ff, yt = _torch_wheel_forces_fn(ev, ew, v_m_s, w_cur, dyn)
    rf = roll_weight_n * torch.tanh(v_m_s / 0.03)
    v_m_s = torch.clamp(v_m_s + ((ff - rf) / eff_mass_kg) * dt_s, -v_max_m_s, v_max_m_s)
    w_cur = torch.clamp(w_cur + ((yt - 0.14 * w_cur) / eff_yaw_inertia) * dt_s, -w_max_rad_s, w_max_rad_s)
    th_m = th + 0.5 * w_cur * dt_s
    v_st_in = v_m_s * tmr.M_TO_IN
    x = x + v_st_in * torch.cos(th_m) * dt_s
    y = y + v_st_in * torch.sin(th_m) * dt_s
    th = ((th + w_cur * dt_s + math.pi) % math.tau) - math.pi
    return v_m_s, w_cur, x, y, th, sv, sw, enc_acc_l, enc_acc_r, enc_cnt_l, enc_cnt_r, pi_int_l, pi_int_r, pi_out_l, pi_out_r


def _torch_pico2_substeps_fn(
    v_cmd: Any, w_cmd: Any, v_m_s: Any, w_cur: Any, x: Any, y: Any, th: Any,
    sv: Any, sw: Any, enc_acc_l: Any, enc_acc_r: Any, enc_cnt_l: Any, enc_cnt_r: Any,
    pi_int_l: Any, pi_int_r: Any, pi_out_l: Any, pi_out_r: Any,
    dyn: Any, roll_weight_n: Any, eff_mass_kg: Any, eff_yaw_inertia: Any,
    v_max_m_s: Any, w_max_rad_s: Any, p2_params: Any,
    *,
    step_fn: Any = _torch_pico2_one_substep_fn,
    scale_fn: Any = _torch_pico2_scale_cmd_fn,
) -> tuple[Any, ...]:
    """Run all 10 200 Hz Pico 2 substeps for one 20 Hz step via compiled 1-substep kernels."""
    req_v, req_w = scale_fn(v_cmd, w_cmd, v_max_m_s, w_max_rad_s, p2_params)
    for _ in range(tmr.PICO2_SUBSTEPS_PER_STEP):
        (
            v_m_s, w_cur, x, y, th,
            sv, sw, enc_acc_l, enc_acc_r, enc_cnt_l, enc_cnt_r,
            pi_int_l, pi_int_r, pi_out_l, pi_out_r,
        ) = step_fn(
            req_v, req_w, v_m_s, w_cur, x, y, th,
            sv, sw, enc_acc_l, enc_acc_r, enc_cnt_l, enc_cnt_r,
            pi_int_l, pi_int_r, pi_out_l, pi_out_r,
            dyn, roll_weight_n, eff_mass_kg, eff_yaw_inertia,
            v_max_m_s, w_max_rad_s, p2_params,
        )
    return v_m_s, w_cur, x, y, th, sv, sw, enc_acc_l, enc_acc_r, enc_cnt_l, enc_cnt_r, pi_int_l, pi_int_r, pi_out_l, pi_out_r


def _torch_obb_overlaps_fn(
    rx: Any, ry: Any, rth: Any, is_round: bool, half_l: float, half_w: float, r_sq: float,
    obbs: Any, valid: Any,
) -> Any:
    import torch  # type: ignore[import-not-found]

    dx = rx[:, None] - obbs[:, :, 0]
    dy = ry[:, None] - obbs[:, :, 1]
    hx = obbs[:, :, 2]
    hy = obbs[:, :, 3]
    bux = obbs[:, :, 4]
    buy = obbs[:, :, 5]
    bvx = -buy
    bvy = bux

    if is_round:
        lx = dx * bux + dy * buy
        ly = dx * bvx + dy * bvy
        qx = torch.clamp(torch.abs(lx) - hx, min=0.0)
        qy = torch.clamp(torch.abs(ly) - hy, min=0.0)
        return torch.any((qx * qx + qy * qy <= r_sq) & valid, dim=1)

    rc = torch.cos(rth)[:, None]
    rs = torch.sin(rth)[:, None]
    rvx = -rs
    rvy = rc
    c00 = torch.abs(rc * bux + rs * buy)
    c01 = torch.abs(rc * bvx + rs * bvy)
    c10 = torch.abs(rvx * bux + rvy * buy)
    c11 = torch.abs(rvx * bvx + rvy * bvy)
    sep0 = torch.abs(dx * rc + dy * rs) > (half_l + hx * c00 + hy * c01)
    sep1 = torch.abs(dx * rvx + dy * rvy) > (half_w + hx * c10 + hy * c11)
    sep2 = torch.abs(dx * bux + dy * buy) > (hx + half_l * c00 + half_w * c10)
    sep3 = torch.abs(dx * bvx + dy * bvy) > (hy + half_l * c01 + half_w * c11)
    return torch.any((~(sep0 | sep1 | sep2 | sep3)) & valid, dim=1)


def _torch_ray_cast_obbs_fn(
    ox: Any, oy: Any, ux: Any, uy: Any, obbs: Any, valid: Any, max_range: float, want_normal: bool,
) -> tuple[Any, Any, Any]:
    import torch  # type: ignore[import-not-found]

    inf_val = max_range + 100.0
    dx = ox[:, :, None] - obbs[:, None, :, 0]
    dy = oy[:, :, None] - obbs[:, None, :, 1]
    hx = obbs[:, None, :, 2]
    hy = obbs[:, None, :, 3]
    bux = obbs[:, None, :, 4]
    buy = obbs[:, None, :, 5]
    bvx = -buy
    bvy = bux

    lox = dx * bux + dy * buy
    loy = dx * bvx + dy * bvy
    lux = ux[:, :, None] * bux + uy[:, :, None] * buy
    luy = ux[:, :, None] * bvx + uy[:, :, None] * bvy

    eps = 1e-9
    sx = torch.where(lux >= 0.0, 1.0, -1.0)
    sy = torch.where(luy >= 0.0, 1.0, -1.0)
    inv_x = 1.0 / torch.where(torch.abs(lux) > eps, lux, sx * eps)
    inv_y = 1.0 / torch.where(torch.abs(luy) > eps, luy, sy * eps)

    tx1 = (-hx - lox) * inv_x
    tx2 = (hx - lox) * inv_x
    tx_min = torch.minimum(tx1, tx2)
    tx_max = torch.maximum(tx1, tx2)
    x_par_miss = (torch.abs(lux) <= eps) & (torch.abs(lox) > hx)
    tx_min = torch.where(torch.abs(lux) <= eps, -inf_val, tx_min)
    tx_max = torch.where(torch.abs(lux) <= eps, inf_val, tx_max)

    ty1 = (-hy - loy) * inv_y
    ty2 = (hy - loy) * inv_y
    ty_min = torch.minimum(ty1, ty2)
    ty_max = torch.maximum(ty1, ty2)
    y_par_miss = (torch.abs(luy) <= eps) & (torch.abs(loy) > hy)
    ty_min = torch.where(torch.abs(luy) <= eps, -inf_val, ty_min)
    ty_max = torch.where(torch.abs(luy) <= eps, inf_val, ty_max)

    t_enter = torch.maximum(tx_min, ty_min)
    t_exit = torch.minimum(tx_max, ty_max)
    hit_ok = valid[:, None, :] & (~x_par_miss) & (~y_par_miss) & (t_exit >= 0.0) & (t_enter <= t_exit)
    t_hit = torch.where(t_enter >= 0.0, t_enter, t_exit)
    hit_ok = hit_ok & (t_hit >= 0.0) & (t_hit <= max_range)
    t_eff = torch.where(hit_ok, t_hit, inf_val)

    min_vals, min_idx = torch.min(t_eff, dim=2)
    if not want_normal:
        return min_vals, min_vals, min_vals

    ent_x = tx_min >= ty_min
    ex_x = tx_max <= ty_max
    nx_enter_loc = torch.where(lux >= 0.0, -1.0, 1.0)
    ny_enter_loc = torch.where(luy >= 0.0, -1.0, 1.0)
    lnx = torch.where(t_enter >= 0.0, torch.where(ent_x, nx_enter_loc, 0.0), torch.where(ex_x, nx_enter_loc, 0.0))
    lny = torch.where(t_enter >= 0.0, torch.where(ent_x, 0.0, ny_enter_loc), torch.where(ex_x, 0.0, ny_enter_loc))
    wnx = lnx * bux + lny * bvx
    wny = lnx * buy + lny * bvy
    gather_idx = min_idx.unsqueeze(-1)
    return min_vals, torch.gather(wnx, 2, gather_idx).squeeze(-1), torch.gather(wny, 2, gather_idx).squeeze(-1)


def _batched_obb_overlaps(
    xp: _ArrayOps,
    rx: Any,
    ry: Any,
    rth: Any,
    is_round: bool,
    half_l: float,
    half_w: float,
    r_sq: float,
    obbs: Any,
    valid: Any,
) -> Any:
    """Exact batched 2D circle-vs-OBB or 4-axis SAT OBB-vs-OBB overlap test."""
    if xp.is_torch:
        fn = xp.get_compiled("obb_overlaps", _torch_obb_overlaps_fn)
        return fn(rx, ry, rth, is_round, half_l, half_w, r_sq, obbs, valid)
    dx = rx[:, None] - obbs[:, :, 0]
    dy = ry[:, None] - obbs[:, :, 1]
    hx = obbs[:, :, 2]
    hy = obbs[:, :, 3]
    bux = obbs[:, :, 4]
    buy = obbs[:, :, 5]
    bvx = -buy
    bvy = bux

    if is_round:
        lx = dx * bux + dy * buy
        ly = dx * bvx + dy * bvy
        qx = xp.maximum(xp.abs(lx) - hx, 0.0)
        qy = xp.maximum(xp.abs(ly) - hy, 0.0)
        hit = (qx * qx + qy * qy <= r_sq) & valid
        return xp.any_axis(hit, 1)

    rc = xp.cos(rth)[:, None]
    rs = xp.sin(rth)[:, None]
    rvx = -rs
    rvy = rc

    # Dot products between robot basis (rc, rs) / (rvx, rvy) and OBB basis (bux, buy) / (bvx, bvy)
    c00 = xp.abs(rc * bux + rs * buy)
    c01 = xp.abs(rc * bvx + rs * bvy)
    c10 = xp.abs(rvx * bux + rvy * buy)
    c11 = xp.abs(rvx * bvx + rvy * bvy)

    # Axis 1: robot forward (rc, rs)
    sep0 = xp.abs(dx * rc + dy * rs) > (half_l + hx * c00 + hy * c01)
    # Axis 2: robot lateral (rvx, rvy)
    sep1 = xp.abs(dx * rvx + dy * rvy) > (half_w + hx * c10 + hy * c11)
    # Axis 3: OBB u (bux, buy)
    sep2 = xp.abs(dx * bux + dy * buy) > (hx + half_l * c00 + half_w * c10)
    # Axis 4: OBB v (bvx, bvy)
    sep3 = xp.abs(dx * bvx + dy * bvy) > (hy + half_l * c01 + half_w * c11)

    hit = (~(sep0 | sep1 | sep2 | sep3)) & valid
    return xp.any_axis(hit, 1)


def _batched_ray_cast_obbs(
    xp: _ArrayOps,
    ox: Any,
    oy: Any,
    ux: Any,
    uy: Any,
    obbs: Any,
    valid: Any,
    max_range: float,
    want_normal: bool = False,
) -> tuple[Any, Any | None, Any | None]:
    """Exact batched ray-vs-OBB slab intersection."""
    if xp.is_torch:
        fn = xp.get_compiled("ray_cast_obbs", _torch_ray_cast_obbs_fn)
        d, nx, ny = fn(ox, oy, ux, uy, obbs, valid, max_range, want_normal)
        return (d, nx, ny) if want_normal else (d, None, None)
    inf_val = max_range + 100.0
    dx = ox[:, :, None] - obbs[:, None, :, 0]
    dy = oy[:, :, None] - obbs[:, None, :, 1]
    hx = obbs[:, None, :, 2]
    hy = obbs[:, None, :, 3]
    bux = obbs[:, None, :, 4]
    buy = obbs[:, None, :, 5]
    bvx = -buy
    bvy = bux

    # Transform ray origin and direction into each OBB's local frame
    lox = dx * bux + dy * buy
    loy = dx * bvx + dy * bvy
    lux = ux[:, :, None] * bux + uy[:, :, None] * buy
    luy = ux[:, :, None] * bvx + uy[:, :, None] * bvy

    eps = 1e-9
    sx = xp.where(lux >= 0.0, 1.0, -1.0)
    sy = xp.where(luy >= 0.0, 1.0, -1.0)
    inv_x = 1.0 / xp.where(xp.abs(lux) > eps, lux, sx * eps)
    inv_y = 1.0 / xp.where(xp.abs(luy) > eps, luy, sy * eps)

    tx1 = (-hx - lox) * inv_x
    tx2 = (hx - lox) * inv_x
    tx_min = xp.minimum(tx1, tx2)
    tx_max = xp.maximum(tx1, tx2)
    x_par_miss = (xp.abs(lux) <= eps) & (xp.abs(lox) > hx)
    tx_min = xp.where(xp.abs(lux) <= eps, -inf_val, tx_min)
    tx_max = xp.where(xp.abs(lux) <= eps, inf_val, tx_max)

    ty1 = (-hy - loy) * inv_y
    ty2 = (hy - loy) * inv_y
    ty_min = xp.minimum(ty1, ty2)
    ty_max = xp.maximum(ty1, ty2)
    y_par_miss = (xp.abs(luy) <= eps) & (xp.abs(loy) > hy)
    ty_min = xp.where(xp.abs(luy) <= eps, -inf_val, ty_min)
    ty_max = xp.where(xp.abs(luy) <= eps, inf_val, ty_max)

    t_enter = xp.maximum(tx_min, ty_min)
    t_exit = xp.minimum(tx_max, ty_max)
    hit_ok = valid[:, None, :] & (~x_par_miss) & (~y_par_miss) & (t_exit >= 0.0) & (t_enter <= t_exit)
    t_hit = xp.where(t_enter >= 0.0, t_enter, t_exit)
    hit_ok = hit_ok & (t_hit >= 0.0) & (t_hit <= max_range)
    t_eff = xp.where(hit_ok, t_hit, inf_val)

    min_idx = xp.argmin(t_eff, axis=2)  # [N, R]
    n_sz, r_sz = t_eff.shape[0], t_eff.shape[1]
    n_ar = xp.arange_i(n_sz)[:, None]
    r_ar = xp.arange_i(r_sz)[None, :]
    min_dist = t_eff[n_ar, r_ar, min_idx]

    if not want_normal:
        return min_dist, None, None

    # Local outward normal on the hit slab face
    ent_x = tx_min >= ty_min
    ex_x = tx_max <= ty_max
    nx_enter_loc = xp.where(lux >= 0.0, -1.0, 1.0)
    ny_enter_loc = xp.where(luy >= 0.0, -1.0, 1.0)
    nx_exit_loc = -nx_enter_loc
    ny_exit_loc = -ny_enter_loc

    lnx = xp.where(t_enter >= 0.0, xp.where(ent_x, nx_enter_loc, 0.0), xp.where(ex_x, -nx_exit_loc, 0.0))
    lny = xp.where(t_enter >= 0.0, xp.where(ent_x, 0.0, ny_enter_loc), xp.where(ex_x, 0.0, -ny_exit_loc))
    # Rotate local normal back to world coordinates
    wnx = lnx * bux + lny * bvx
    wny = lnx * buy + lny * bvy
    return min_dist, wnx[n_ar, r_ar, min_idx], wny[n_ar, r_ar, min_idx]


def _batched_wheel_forces(
    xp: _ArrayOps,
    v_cmd_norm: Any,
    w_cmd_norm: Any,
    cur_v_m_s: Any,
    cur_w_rad_s: Any,
    dyn: Any,
) -> tuple[Any, Any]:
    """Exact vectorized port of train_modular_rl._wheel_forces_cached."""
    wheel_r = dyn[:, 0]
    half_t = dyn[:, 1]
    rated_v = dyn[:, 2]
    source_v = dyn[:, 3]
    r_source = dyn[:, 4]
    limit_a = dyn[:, 5]
    stall_a = dyn[:, 6]
    no_load_a = dyn[:, 7]
    ideal_omega = dyn[:, 8]
    kt = dyn[:, 9]
    traction_cap = dyn[:, 10]

    omega_l = (cur_v_m_s - half_t * cur_w_rad_s) / wheel_r
    omega_r = (cur_v_m_s + half_t * cur_w_rad_s) / wheel_r

    v_n = xp.clamp(v_cmd_norm, -1.0, 1.0)
    w_n = xp.clamp(w_cmd_norm, -1.0, 1.0)
    duty_l = xp.clamp(v_n - w_n, -1.0, 1.0)
    duty_r = xp.clamp(v_n + w_n, -1.0, 1.0)

    bus_v = source_v
    inv_rated = 1.0 / rated_v
    inv_ideal = 1.0 / ideal_omega
    for _ in range(6):
        i_l = xp.clamp(stall_a * (duty_l * bus_v * inv_rated - omega_l * inv_ideal), -limit_a, limit_a)
        i_r = xp.clamp(stall_a * (duty_r * bus_v * inv_rated - omega_r * inv_ideal), -limit_a, limit_a)
        supply_a = xp.maximum(duty_l * i_l, 0.0) + xp.maximum(duty_r * i_r, 0.0)
        bus_v = xp.maximum(source_v - r_source * supply_a, 0.0)

    i_l = xp.clamp(stall_a * (duty_l * bus_v * inv_rated - omega_l * inv_ideal), -limit_a, limit_a)
    i_r = xp.clamp(stall_a * (duty_r * bus_v * inv_rated - omega_r * inv_ideal), -limit_a, limit_a)

    tau_nl = kt * no_load_a
    # Left motor torque
    sb_l = xp.tanh(omega_l / 0.5)
    tk_l = kt * i_l - tau_nl * sb_l
    sc_l = tau_nl * (1.0 - xp.abs(sb_l))
    sign_l = xp.where(tk_l > 0.0, 1.0, xp.where(tk_l < 0.0, -1.0, 0.0))
    tau_l = xp.where(xp.abs(tk_l) <= sc_l, 0.0, tk_l - sign_l * sc_l)
    # Right motor torque
    sb_r = xp.tanh(omega_r / 0.5)
    tk_r = kt * i_r - tau_nl * sb_r
    sc_r = tau_nl * (1.0 - xp.abs(sb_r))
    sign_r = xp.where(tk_r > 0.0, 1.0, xp.where(tk_r < 0.0, -1.0, 0.0))
    tau_r = xp.where(xp.abs(tk_r) <= sc_r, 0.0, tk_r - sign_r * sc_r)

    fl = xp.clamp(tau_l / wheel_r, -traction_cap, traction_cap)
    fr = xp.clamp(tau_r / wheel_r, -traction_cap, traction_cap)
    return fl + fr, half_t * (fr - fl)


def _batched_pico2_tick(
    xp: _ArrayOps,
    pw: PackedWorlds,
    v_cmd: Any,
    w_cmd: Any,
    cur_v_m_s: Any,
    cur_w_rad_s: Any,
    v_max_m_s: Any,
    w_max_rad_s: Any,
    state: dict[str, Any],
    dt_s: float = tmr.PICO2_DT_S,
) -> tuple[Any, Any]:
    """Exact vectorized port of train_modular_rl.Pico2LoopModel.step_tick."""
    req_v = xp.clamp(v_cmd, -1.0, 1.0) * v_max_m_s
    req_w = xp.clamp(w_cmd, -1.0, 1.0) * w_max_rad_s

    ht = pw.p2_half_track_m
    max_ws = pw.p2_max_wheel_speed_m_s
    fastest = xp.abs(req_v) + ht * xp.abs(req_w)
    sc = xp.where(fastest > max_ws, max_ws / xp.maximum(fastest, 1e-9), 1.0)
    req_v = req_v * sc
    req_w = req_w * sc

    sv = state["shaper_v"]
    sw = state["shaper_w"]
    slowing = (req_v * sv < 0.0) | (xp.abs(req_v) < xp.abs(sv))
    speed_step = xp.where(slowing, pw.p2_max_brake * dt_s, pw.p2_max_accel * dt_s)
    yaw_step = pw.p2_max_yaw_accel * dt_s

    dv = xp.clamp(req_v - sv, -speed_step, speed_step)
    dw = xp.clamp(req_w - sw, -yaw_step, yaw_step)
    load = xp.abs(dv) / xp.maximum(speed_step, 1e-9) + xp.abs(dw) / max(1e-9, yaw_step)
    inv_load = xp.where(load > 1.0, 1.0 / xp.maximum(load, 1e-9), 1.0)
    nv = sv + dv * inv_load
    nw = sw + dw * inv_load

    fastest_n = xp.abs(nv) + ht * xp.abs(nw)
    scn = xp.where(fastest_n > max_ws, max_ws / xp.maximum(fastest_n, 1e-9), 1.0)
    nv = nv * scn
    nw = nw * scn
    state["shaper_v"] = nv
    state["shaper_w"] = nw

    inv_wr = 1.0 / pw.p2_wheel_r_m
    target_rpm_l = ((nv - ht * nw) * inv_wr) * tmr.RAD_S_TO_RPM
    target_rpm_r = ((nv + ht * nw) * inv_wr) * tmr.RAD_S_TO_RPM

    omega_l = (cur_v_m_s - ht * cur_w_rad_s) * inv_wr
    omega_r = (cur_v_m_s + ht * cur_w_rad_s) * inv_wr
    scale_enc = (dt_s / math.tau) * pw.p2_cpr_x1
    state["enc_acc_l"] = state["enc_acc_l"] + omega_l * scale_enc
    state["enc_acc_r"] = state["enc_acc_r"] + omega_r * scale_enc
    cl = xp.floor(state["enc_acc_l"])
    cr = xp.floor(state["enc_acc_r"])
    dc_l = cl - state["enc_cnt_l"]
    dc_r = cr - state["enc_cnt_r"]
    state["enc_cnt_l"] = cl
    state["enc_cnt_r"] = cr
    rpm_scale = 60.0 / (pw.p2_cpr_x1 * dt_s)
    meas_rpm_l = dc_l * rpm_scale
    meas_rpm_r = dc_r * rpm_scale

    max_step_pwm = pw.p2_max_slew * dt_s

    # Left PI
    zero_l = xp.abs(target_rpm_l) <= 1e-9
    err_l = target_rpm_l - meas_rpm_l
    ff_l = pw.p2_kff_l * target_rpm_l + xp.where(target_rpm_l > 0.0, pw.p2_static_l, -pw.p2_static_l)
    cand_l = state["pi_int_l"] + pw.p2_ki * err_l * dt_s
    unsat_l = ff_l + pw.p2_kp * err_l + cand_l
    windup_l = ((unsat_l > 1.0) & (err_l > 0.0)) | ((unsat_l < -1.0) & (err_l < 0.0))
    new_int_l = xp.where(zero_l, 0.0, xp.where(windup_l, state["pi_int_l"], cand_l))
    state["pi_int_l"] = new_int_l
    des_l = xp.where(zero_l, 0.0, xp.clamp(ff_l + pw.p2_kp * err_l + new_int_l, -1.0, 1.0))
    state["pi_out_l"] = xp.clamp(des_l, state["pi_out_l"] - max_step_pwm, state["pi_out_l"] + max_step_pwm)

    # Right PI
    zero_r = xp.abs(target_rpm_r) <= 1e-9
    err_r = target_rpm_r - meas_rpm_r
    ff_r = pw.p2_kff_r * target_rpm_r + xp.where(target_rpm_r > 0.0, pw.p2_static_r, -pw.p2_static_r)
    cand_r = state["pi_int_r"] + pw.p2_ki * err_r * dt_s
    unsat_r = ff_r + pw.p2_kp * err_r + cand_r
    windup_r = ((unsat_r > 1.0) & (err_r > 0.0)) | ((unsat_r < -1.0) & (err_r < 0.0))
    new_int_r = xp.where(zero_r, 0.0, xp.where(windup_r, state["pi_int_r"], cand_r))
    state["pi_int_r"] = new_int_r
    des_r = xp.where(zero_r, 0.0, xp.clamp(ff_r + pw.p2_kp * err_r + new_int_r, -1.0, 1.0))
    state["pi_out_r"] = xp.clamp(des_r, state["pi_out_r"] - max_step_pwm, state["pi_out_r"] + max_step_pwm)

    duty_l = xp.round(state["pi_out_l"] * 65535.0) / 65535.0
    duty_r = xp.round(state["pi_out_r"] * 65535.0) / 65535.0
    return xp.clamp(0.5 * (duty_l + duty_r), -1.0, 1.0), xp.clamp(0.5 * (duty_r - duty_l), -1.0, 1.0)


def _eval_policies_batched(
    xp: _ArrayOps,
    weights_mat: Any,
    obs: Any,
    arch: str,
    hidden_dim: int,
    *,
    layout: str = "cw",
) -> tuple[Any, Any]:
    """Evaluate C candidate policies across W worlds simultaneously.

    weights_mat: [C, D]
    obs: [C, W, 18] when layout == 'cw', or [W, C, 18] when layout == 'wc'.
    Returns (v_cmd [C*W], w_cmd [C*W]) in [-1, 1] matching the input flat layout.
    """
    if layout not in ("cw", "wc"):
        raise ValueError(f"Unsupported policy eval layout {layout!r}; expected 'cw' or 'wc'")
    is_wc = (layout == "wc")
    if is_wc:
        w_sz, c_sz, _ = obs.shape
        obs_cw = obs.transpose(0, 1) if xp.is_torch else np.swapaxes(obs, 0, 1)
    else:
        c_sz, w_sz, _ = obs.shape
        obs_cw = obs
    einsum = xp.torch.einsum if xp.is_torch else np.einsum
    if arch == "mlp" and hidden_dim >= tmr.MLP_HIDDEN_MIN:
        h = hidden_dim
        w1_end = h * tmr.OBS_LEN
        b1_end = w1_end + h
        w2_end = b1_end + 2 * h
        w1 = weights_mat[:, :w1_end].reshape(c_sz, h, tmr.OBS_LEN)
        b1 = weights_mat[:, w1_end:b1_end].reshape(c_sz, 1, h)
        w2 = weights_mat[:, b1_end:w2_end].reshape(c_sz, 2, h)
        b2 = weights_mat[:, w2_end:w2_end + 2].reshape(c_sz, 1, 2)
        hid = xp.tanh(einsum("cwf,chf->cwh", obs_cw, w1) + b1)
        out = xp.tanh(einsum("cwh,ckh->cwk", hid, w2) + b2)
        if is_wc and xp.is_torch:
            out_2wc = out.permute(2, 1, 0).contiguous()
            return out_2wc[0].reshape(w_sz * c_sz), out_2wc[1].reshape(w_sz * c_sz)
        v_cw, w_cw = out[:, :, 0], out[:, :, 1]
    else:
        wv = weights_mat[:, :tmr.OBS_LEN]        # [C, 18]
        bv = weights_mat[:, tmr.OBS_LEN:tmr.OBS_LEN + 1]  # [C, 1]
        ww = weights_mat[:, tmr.OBS_LEN + 1:2 * tmr.OBS_LEN + 1]  # [C, 18]
        bw = weights_mat[:, 2 * tmr.OBS_LEN + 1:2 * tmr.OBS_LEN + 2]  # [C, 1]
        v_cw = xp.tanh(einsum("cwf,cf->cw", obs_cw, wv) + bv)
        w_cw = xp.tanh(einsum("cwf,cf->cw", obs_cw, ww) + bw)
    if is_wc:
        if xp.is_torch:
            return (
                v_cw.transpose(0, 1).contiguous().reshape(w_sz * c_sz),
                w_cw.transpose(0, 1).contiguous().reshape(w_sz * c_sz),
            )
        return (
            np.ascontiguousarray(v_cw.T).reshape(w_sz * c_sz),
            np.ascontiguousarray(w_cw.T).reshape(w_sz * c_sz),
        )
    return v_cw.reshape(c_sz * w_sz), w_cw.reshape(c_sz * w_sz)


def run_batched_rollout(
    weights_batch: np.ndarray,
    pw: PackedWorlds,
    *,
    max_steps: int,
    noise_seed: int,
    rigid_walls: bool = True,
    arch: str = "linear",
    hidden_dim: int = 0,
    lv_penalty: float = 3.5,
    lv_margin_in: float = 0.0,
    turn_throttle_penalty: float = 0.0,
    track_turn_throttle: bool = True,
) -> dict[str, np.ndarray]:
    """Run C candidate policies across W PackedWorlds in parallel on GPU or CPU.

    Returns dict of [C, W] float64 arrays in exact caller world order: reward, score,
    laps, completed, finish_s, progress_in, wall_contacts, vehicle_contacts,
    line_violations, mean_open_loop_turn_throttle.

    Note on cross-version RNG streams: Wave v26 uses packed [W_packed, C] lane ordering
    (repeat-deterministic and zero-diff CUDA-vs-NumPy within v26; reproducing pre-v26
    seeds requires v25 commit ``7c1229c``). Set ``track_turn_throttle=False`` to skip
    per-step ``mean_open_loop_turn_throttle`` accumulation when the metric is unused.
    """
    xp = pw.xp
    # Avoid TorchDynamo 0/1 size specialization when compiling a batch where N, n_p2, or n_nom == 1.
    pad_single = (
        xp.use_compile
        and int(weights_batch.shape[0]) == 1
        and (pw.count == 1 or pw.p2_world_count == 1 or pw.nom_world_count == 1)
    )
    eff_weights = np.repeat(weights_batch, 2, axis=0) if pad_single else weights_batch
    ctx = xp.torch.inference_mode() if xp.is_torch else contextlib.nullcontext()
    with ctx:
        out = _run_batched_rollout_impl(
            eff_weights, pw, max_steps=max_steps, noise_seed=noise_seed,
            rigid_walls=rigid_walls, arch=arch, hidden_dim=hidden_dim,
            lv_penalty=lv_penalty, lv_margin_in=lv_margin_in,
            turn_throttle_penalty=turn_throttle_penalty,
            track_turn_throttle=track_turn_throttle,
        )
    return {k: v[:1] for k, v in out.items()} if pad_single else out


def _run_batched_rollout_impl(
    weights_batch: np.ndarray,
    pw: PackedWorlds,
    *,
    max_steps: int,
    noise_seed: int,
    rigid_walls: bool = True,
    arch: str = "linear",
    hidden_dim: int = 0,
    lv_penalty: float = 3.5,
    lv_margin_in: float = 0.0,
    turn_throttle_penalty: float = 0.0,
    track_turn_throttle: bool = True,
) -> dict[str, np.ndarray]:
    xp = pw.xp
    c_sz = int(weights_batch.shape[0])
    w_sz = pw.count
    n_sz = c_sz * w_sz
    n_p2 = pw.p2_world_count * c_sz
    n_nom = pw.nom_world_count * c_sz

    w_mat = xp.f(weights_batch)
    # World index for each flat episode [N] in [W_packed, C] layout:
    # [:n_p2] are contiguous pico2 lanes; [n_p2:] are contiguous open-loop lanes.
    w_idx = xp.i(np.repeat(np.arange(w_sz, dtype=np.int64), c_sz))
    # Tile static world tensors to [N, ...] via indexing
    phys_bar = pw.phys_bar[w_idx]
    phys_bar_valid = pw.phys_bar_valid[w_idx]
    nom_bar = pw.nom_bar[w_idx]
    nom_bar_valid = pw.nom_bar_valid[w_idx]
    obs_obb = pw.obs_obb[w_idx]
    obs_valid = pw.obs_valid[w_idx]

    dyn = pw.dyn_cols[w_idx]
    eff_mass_kg = pw.eff_mass_kg[w_idx]
    eff_yaw_inertia = pw.eff_yaw_inertia[w_idx]
    roll_weight_n = pw.roll_weight_n[w_idx]
    v_max_in_s = pw.v_max_in_s[w_idx]
    v_max_m_s = pw.v_max_m_s[w_idx]
    w_max_rad_s = pw.w_max_rad_s[w_idx]
    gyro_bias = pw.gyro_bias[w_idx]
    assigned_box = pw.assigned_box[w_idx]
    lap_length = pw.lap_length[w_idx]
    is_cw = pw.is_cw[w_idx]
    cw_lap_start_idx = pw.cw_lap_start_idx[w_idx]
    is_enforced = pw.is_enforced[w_idx]
    sensed_flag = pw.sensed_flag[w_idx]
    g02_tol = pw.g02_tol[w_idx]
    pit_rail_mm = pw.pit_rail_mm[w_idx]
    g02_shift_x = pw.g02_tire_shift[w_idx, 0]
    g02_shift_y = pw.g02_tire_shift[w_idx, 1]
    pit_box_x0 = pw.pit_box_rect[w_idx, 0]
    pit_box_y0 = pw.pit_box_rect[w_idx, 1]
    pit_box_x1 = pw.pit_box_rect[w_idx, 2]
    pit_box_y1 = pw.pit_box_rect[w_idx, 3]
    outer_y_lo = pw.outer_y_lo[w_idx]
    outer_y_hi = pw.outer_y_hi[w_idx]
    inner_y_lo = pw.inner_y_lo[w_idx]
    inner_y_hi = pw.inner_y_hi[w_idx]

    # Dynamic episode states [N]
    x = pw.start_xy[w_idx, 0] + 0.0
    y = pw.start_xy[w_idx, 1] + 0.0
    th = xp.zeros((n_sz,))
    v_in_s = xp.zeros((n_sz,))
    w_rad_s = xp.zeros((n_sz,))

    phase = xp.zeros_i((n_sz,))  # PHASE_ENTER = 0
    route_slot = xp.zeros_i((n_sz,))
    route_idx = xp.zeros_i((n_sz,))
    sensed_route_idx = xp.zeros_i((n_sz,))

    t = xp.full((n_sz,), 0.65)
    t0 = 0.65
    laps = xp.zeros_i((n_sz,))
    finish_s = xp.full((n_sz,), -1.0)
    entered = xp.zeros_b((n_sz,))
    parked = xp.zeros_b((n_sz,))
    flag_up = xp.zeros_b((n_sz,))
    exchange_done = xp.zeros_b((n_sz,))
    exchange_start_t = xp.full((n_sz,), -1.0)
    odometry_in = xp.zeros((n_sz,))
    lap_ref_odo = xp.zeros((n_sz,))
    contact_cd = xp.zeros((n_sz,))
    wall_c0 = xp.zeros_i((n_sz,))
    wall_c1 = xp.zeros_i((n_sz,))
    wall_c2 = xp.zeros_i((n_sz,))
    veh_c0 = xp.zeros_i((n_sz,))
    veh_c1 = xp.zeros_i((n_sz,))
    veh_c2 = xp.zeros_i((n_sz,))
    line_viols = xp.zeros_i((n_sz,))
    was_white = xp.zeros_b((n_sz,))
    stall_steps = xp.zeros_i((n_sz,))
    total_reward = xp.zeros((n_sz,))
    total_progress = xp.zeros((n_sz,))
    prev_in_contact = xp.zeros_b((n_sz,))
    prev_v_cmd = xp.zeros((n_sz,))

    # Pre-sliced contiguous physics views & active-only Pico 2 / open-loop telemetry state
    if n_p2 > 0:
        dyn_p2 = dyn[:n_p2]
        xp.mark_static_dim(dyn_p2, 1)
        roll_w_p2 = roll_weight_n[:n_p2]
        eff_m_p2 = eff_mass_kg[:n_p2]
        eff_j_p2 = eff_yaw_inertia[:n_p2]
        vmax_m_p2 = v_max_m_s[:n_p2]
        wmax_p2 = w_max_rad_s[:n_p2]
        p2_state: dict[str, Any] = {
            "shaper_v": xp.zeros((n_p2,)),
            "shaper_w": xp.zeros((n_p2,)),
            "enc_acc_l": xp.zeros((n_p2,)),
            "enc_acc_r": xp.zeros((n_p2,)),
            "enc_cnt_l": xp.zeros((n_p2,)),
            "enc_cnt_r": xp.zeros((n_p2,)),
            "pi_int_l": xp.zeros((n_p2,)),
            "pi_int_r": xp.zeros((n_p2,)),
            "pi_out_l": xp.zeros((n_p2,)),
            "pi_out_r": xp.zeros((n_p2,)),
        }
    else:
        p2_state = {}
    need_turn_pen = (turn_throttle_penalty > 0.0) and (n_nom > 0)
    need_ol_tt = bool(track_turn_throttle) and (n_nom > 0)
    zeros_p2 = xp.zeros((n_p2,)) if (n_p2 > 0 and need_turn_pen) else None
    if n_nom > 0:
        dyn_nom = dyn[n_p2:]
        xp.mark_static_dim(dyn_nom, 1)
        roll_w_nom = roll_weight_n[n_p2:]
        eff_m_nom = eff_mass_kg[n_p2:]
        eff_j_nom = eff_yaw_inertia[n_p2:]
        vmax_m_nom = v_max_m_s[n_p2:]
        wmax_nom = w_max_rad_s[n_p2:]
        if need_ol_tt:
            ol_tt_sum = xp.zeros((n_nom,))
            ol_tt_steps = xp.zeros((n_nom,))

    # Sensed EKF + VehicleMap state [N]
    x_hat = x + 0.0
    y_hat = y + 0.0
    th_hat = xp.zeros((n_sz,))
    b_hat = xp.zeros((n_sz,))
    p_xy = xp.full((n_sz,), 0.25)
    p_th = xp.full((n_sz,), 0.0009)
    enc_frac = xp.zeros((n_sz,))
    sensed_v = xp.zeros((n_sz,))
    sensed_w = xp.zeros((n_sz,))
    sensed_cd = xp.zeros((n_sz,))
    vmap_hits = xp.zeros((n_sz, pw.o_max))
    vmap_last_t = xp.full((n_sz, pw.o_max), -1000.0)
    vmap_cx = xp.zeros((n_sz, pw.o_max))
    vmap_cy = xp.zeros((n_sz, pw.o_max))

    phase_obs_lut = xp.f(PHASE_CODE_TO_OBS_IDX)
    route_slot_lut = xp.i(PHASE_TO_ROUTE_SLOT)
    win_offsets = xp.arange_i(16)[None, :]  # [1, 16] lookahead nearest window
    sub_dt = tmr.SIM_DT / tmr.PHYSICS_SUBSTEPS
    rng_state = xp.make_rng(noise_seed)
    n_ar_full = xp.arange_i(n_sz)
    ones_n = xp.full((n_sz,), 1.0)
    ones7 = xp.full((1, 7), 1.0)
    full96 = xp.full((n_sz,), 96.0)
    p2_scale_fn = xp.get_compiled("pico2_scale_cmd", _torch_pico2_scale_cmd_fn) if (xp.is_torch and pw.any_pico2) else None
    p2_one_fn = xp.get_compiled("pico2_one_substep", _torch_pico2_one_substep_fn) if (xp.is_torch and pw.any_pico2) else None
    nom_fn = xp.get_compiled("nom_substeps", _torch_nom_substeps_fn) if (xp.is_torch and not pw.all_pico2) else None

    for step_i in range(max_steps):
        active = phase < PHASE_DONE
        if (step_i & 63) == 63 and not xp.any_scalar(active):
            break
        timed_out = active & ((t - t0) >= tmr.AUTO_STOP_S)
        phase = xp.where(timed_out, PHASE_STOPPED, phase)
        active = phase < PHASE_DONE

        # ---- 1. Observation & Sensed EKF/VehicleMap ----
        if pw.any_sensed:
            slip_sd = xp.where(prev_in_contact, 0.14, 0.015)
            slip = xp.rand_normal(rng_state, (n_sz,)) * slip_sd
            ds_true = v_in_s * tmr.SIM_DT * (1.0 + slip)
            enc_frac_next = enc_frac + ds_true / pw.per_count_in
            dc = xp.floor(enc_frac_next + 0.5)
            enc_frac = xp.where(active & sensed_flag, enc_frac_next - dc, enc_frac)
            ds_meas = dc * pw.per_count_in
            sensed_v = xp.where(active & sensed_flag, ds_meas / tmr.SIM_DT, sensed_v)

            gyro_meas = w_rad_s + gyro_bias + xp.rand_normal(rng_state, (n_sz,)) * tmr.GYRO_NOISE_RAD_S
            s_w_new = gyro_meas - b_hat
            sensed_w = xp.where(active & sensed_flag, s_w_new, sensed_w)
            dth = s_w_new * tmr.SIM_DT
            mid = th_hat + 0.5 * dth
            x_hat = xp.where(active & sensed_flag, x_hat + ds_meas * xp.cos(mid), x_hat)
            y_hat = xp.where(active & sensed_flag, y_hat + ds_meas * xp.sin(mid), y_hat)
            th_hat = xp.where(active & sensed_flag, xp.wrap_angle(th_hat + dth), th_hat)

            qs = (0.02 * xp.abs(ds_meas) + pw.per_count_in) ** 2
            p_xy_new = p_xy + qs + 0.04 * xp.abs(ds_meas) * p_th
            p_th_new = p_th + (tmr.GYRO_NOISE_RAD_S * tmr.SIM_DT) ** 2 + (0.002 * xp.abs(dth)) ** 2
            p_xy_new = xp.where(prev_in_contact, xp.minimum(p_xy_new + 6.0 * tmr.SIM_DT, 12.0), p_xy_new)
            p_th_new = xp.where(prev_in_contact, xp.minimum(p_th_new + 0.02 * tmr.SIM_DT, 0.03), p_th_new)
            still = (~prev_in_contact) & (dc == 0.0)
            b_hat = xp.where(active & sensed_flag & still, b_hat + 0.18 * (gyro_meas - b_hat), b_hat)
            p_xy = xp.where(active & sensed_flag, p_xy_new, p_xy)
            p_th = xp.where(active & sensed_flag, p_th_new, p_th)

            sensed_cd = xp.where(active & sensed_flag, xp.maximum(sensed_cd - tmr.SIM_DT, 0.0), sensed_cd)
            suppress_heading = prev_in_contact | (sensed_cd > 0.0)
            min_front_ray = full96

            if pw.tof_rays > 0:
                ct = xp.cos(th)
                st = xp.sin(th)
                # 10 Hz 4-ray EKF wall updates on odd steps
                if (step_i & 1) == 0:
                    fx = pw.wall_ray_fx[None, :]
                    fy = pw.wall_ray_fy[None, :]
                    ang = pw.wall_ray_ang[None, :]
                    wox = x[:, None] + fx * ct[:, None] - fy * st[:, None]
                    woy = y[:, None] + fx * st[:, None] + fy * ct[:, None]
                    wa = th[:, None] + ang
                    ux = xp.cos(wa)
                    uy = xp.sin(wa)
                    d_wall, _, _ = _batched_ray_cast_obbs(
                        xp, wox, woy, ux, uy, phys_bar, phys_bar_valid, tmr.TOF_MAX_RANGE_IN, want_normal=False
                    )
                    d_obs_w, _, _ = _batched_ray_cast_obbs(
                        xp, wox, woy, ux, uy, obs_obb, obs_valid, tmr.TOF_MAX_RANGE_IN, want_normal=False
                    )
                    d_meas = xp.minimum(d_wall, d_obs_w)
                    drop_w = xp.rand_uniform(rng_state, (n_sz, 4)) < tmr.TOF_DROPOUT
                    d_noisy = xp.maximum(d_meas + xp.rand_normal(rng_state, (n_sz, 4)) * tmr.TOF_NOISE_IN, 0.0)
                    valid_w = (d_wall <= tmr.TOF_MAX_RANGE_IN) & (~drop_w) & active[:, None] & sensed_flag[:, None]

                    # Track min front ray for contact proxy (rays 0 and 1 have |ang| = 30 deg < 0.7)
                    f_ray = xp.minimum(
                        xp.where(valid_w[:, 0], d_noisy[:, 0], 96.0),
                        xp.where(valid_w[:, 1], d_noisy[:, 1], 96.0),
                    )
                    min_front_ray = xp.minimum(min_front_ray, f_ray)

                    ch = xp.cos(th_hat)
                    sh = xp.sin(th_hat)
                    ehx = x_hat[:, None] + fx * ch[:, None] - fy * sh[:, None]
                    ehy = y_hat[:, None] + fx * sh[:, None] + fy * ch[:, None]
                    eha = th_hat[:, None] + ang
                    eux = xp.cos(eha)
                    euy = xp.sin(eha)
                    h0_all, nx_all, ny_all = _batched_ray_cast_obbs(
                        xp, ehx, ehy, eux, euy, nom_bar, nom_bar_valid, tmr.TOF_MAX_RANGE_IN, want_normal=True
                    )
                    r_var = tmr.TOF_NOISE_IN * tmr.TOF_NOISE_IN
                    for r_k in range(4):
                        h0 = h0_all[:, r_k]
                        nx = nx_all[:, r_k]
                        ny = ny_all[:, r_k]
                        eux_k = eux[:, r_k]
                        euy_k = euy[:, r_k]
                        denom = nx * eux_k + ny * euy_k
                        safe_den = xp.where(xp.abs(denom) >= 0.2, denom, -1.0)
                        h0_j = -nx / safe_den
                        h1_j = -ny / safe_den
                        innov = d_noisy[:, r_k] - h0
                        s_val = p_xy * (h0_j * h0_j + h1_j * h1_j) + r_var
                        ok_k = (
                            valid_w[:, r_k]
                            & (h0 <= tmr.TOF_MAX_RANGE_IN)
                            & (denom <= -0.2)
                            & (xp.abs(h0_j) <= 10.0)
                            & (xp.abs(h1_j) <= 10.0)
                            & (innov * innov <= 9.0 * s_val)
                        )
                        kx = (p_xy * h0_j) / s_val
                        ky = (p_xy * h1_j) / s_val
                        x_hat = xp.where(ok_k, xp.clamp(x_hat + kx * innov, 1.5, 94.5), x_hat)
                        y_hat = xp.where(ok_k, xp.clamp(y_hat + ky * innov, 1.5, 46.5), y_hat)
                        gain_xy = xp.minimum(kx * h0_j + ky * h1_j, 0.85)
                        p_xy = xp.where(ok_k, xp.maximum(p_xy * (1.0 - 0.5 * gain_xy), 0.02), p_xy)

                        fx_k = pw.wall_ray_fx_py[r_k]
                        fy_k = pw.wall_ray_fy_py[r_k]
                        p_perp_x = -fy_k * ch - fx_k * sh
                        p_perp_y = -fy_k * sh + fx_k * ch
                        h2_j = (-(nx * p_perp_x + ny * p_perp_y) - h0 * (nx * (-euy_k) + ny * eux_k)) / safe_den
                        ok_th = ok_k & (~suppress_heading) & (xp.abs(h2_j) <= 40.0)
                        kth = (p_th * h2_j) / (p_th * h2_j * h2_j + s_val)
                        th_hat = xp.where(ok_th, xp.wrap_angle(th_hat + 0.5 * kth * innov), th_hat)
                        p_th = xp.where(ok_th, xp.maximum(p_th * (1.0 - xp.minimum(0.5 * kth * h2_j, 0.5)), 0.0002), p_th)

                # 7-ray forward VehicleMap near-face detection at 10 Hz (alternating with EKF wall rays)
                if (step_i & 1) == 1:
                    rox = (x + pw.front_x * ct)[:, None]
                    roy = (y + pw.front_x * st)[:, None]
                    # Broadcast rox/roy to [N, 7]
                    rox7 = rox * ones7
                    roy7 = roy * ones7
                    va = th[:, None] + pw.veh_ray_ang[None, :]
                    vux = xp.cos(va)
                    vuy = xp.sin(va)
                    d_w7, _, _ = _batched_ray_cast_obbs(
                        xp, rox7, roy7, vux, vuy, phys_bar, phys_bar_valid, tmr.VEHICLE_MAP_MAX_RANGE_IN, want_normal=False
                    )
                    # Cast against each obstacle slot individually to attribute hit & project into EKF frame
                    eh_rox = x_hat + pw.front_x * xp.cos(th_hat)
                    eh_roy = y_hat + pw.front_x * xp.sin(th_hat)
                    ea7 = th_hat[:, None] + pw.veh_ray_ang[None, :]
                    drop7 = xp.rand_uniform(rng_state, (n_sz, 7)) < tmr.TOF_DROPOUT
                    noise7 = xp.rand_normal(rng_state, (n_sz, 7)) * tmr.TOF_NOISE_IN

                    for o_i in range(pw.o_max):
                        o_slice = obs_obb[:, o_i:o_i + 1, :]
                        ov_slice = obs_valid[:, o_i:o_i + 1]
                        d_o7, _, _ = _batched_ray_cast_obbs(
                            xp, rox7, roy7, vux, vuy, o_slice, ov_slice, tmr.VEHICLE_MAP_MAX_RANGE_IN, want_normal=False
                        )
                        hit_o7 = (d_o7 <= tmr.VEHICLE_MAP_MAX_RANGE_IN) & (d_o7 + 0.5 < d_w7) & (~drop7) & active[:, None] & sensed_flag[:, None]
                        d_hit7 = xp.maximum(d_o7 + noise7, 0.2)
                        d_masked = xp.where(hit_o7, d_hit7, 999.0)
                        best_r = xp.argmin(d_masked, axis=1)
                        best_d = d_masked[n_ar_full, best_r]
                        any_hit_o = best_d < 900.0
                        center_hit = hit_o7[:, 2] | hit_o7[:, 3] | hit_o7[:, 4]
                        center_d = xp.minimum(
                            xp.where(hit_o7[:, 2], d_hit7[:, 2], 96.0),
                            xp.minimum(
                                xp.where(hit_o7[:, 3], d_hit7[:, 3], 96.0),
                                xp.where(hit_o7[:, 4], d_hit7[:, 4], 96.0),
                            ),
                        )
                        min_front_ray = xp.where(center_hit, xp.minimum(min_front_ray, center_d), min_front_ray)

                        best_ea = ea7[n_ar_full, best_r]
                        hx_o = eh_rox + best_d * xp.cos(best_ea)
                        hy_o = eh_roy + best_d * xp.sin(best_ea)
                        old_hits = vmap_hits[:, o_i]
                        new_hits = old_hits + 1.0
                        w_avg = xp.minimum(new_hits, 12.0)
                        new_cx = xp.where(old_hits <= 0.5, hx_o, (vmap_cx[:, o_i] * (w_avg - 1.0) + hx_o) / w_avg)
                        new_cy = xp.where(old_hits <= 0.5, hy_o, (vmap_cy[:, o_i] * (w_avg - 1.0) + hy_o) / w_avg)
                        vmap_cx[:, o_i] = xp.where(any_hit_o, new_cx, vmap_cx[:, o_i])
                        vmap_cy[:, o_i] = xp.where(any_hit_o, new_cy, vmap_cy[:, o_i])
                        vmap_hits[:, o_i] = xp.where(any_hit_o, new_hits, old_hits)
                        vmap_last_t[:, o_i] = xp.where(any_hit_o, t, vmap_last_t[:, o_i])

            # Sensed contact cooldown proxy
            stall_proxy = ((xp.abs(prev_v_cmd) > 0.35) & (xp.abs(sensed_v) < 1.5)) | (min_front_ray < 1.8)
            sensed_cd = xp.where(active & sensed_flag & stall_proxy, 1.5, sensed_cd)

            # Nearest confirmed obstacle in VehicleMap
            conf_mask = (vmap_hits >= tmr.VEHICLE_MAP_MIN_HITS) & ((t[:, None] - vmap_last_t) <= tmr.VEHICLE_MAP_EXPIRY_S)
            vmap_dists = xp.sqrt((vmap_cx - x_hat[:, None]) ** 2 + (vmap_cy - y_hat[:, None]) ** 2)
            nearest_sensed = xp.min_axis(xp.where(conf_mask, vmap_dists, 96.0), axis=1)

            # Advance sensed_route_idx on active route
            r_len_cur = pw.route_len[w_idx, route_slot]
            cand_s_idx = xp.minimum(sensed_route_idx[:, None] + win_offsets, (r_len_cur - 1)[:, None])
            pts_sw = pw.route_pts[w_idx[:, None], route_slot[:, None], cand_s_idx]  # [N, 16, 2]
            dsq_sw = (pts_sw[:, :, 0] - x_hat[:, None]) ** 2 + (pts_sw[:, :, 1] - y_hat[:, None]) ** 2
            best_sw_off = xp.argmin(dsq_sw, axis=1)
            sensed_route_idx = xp.where(active & sensed_flag, cand_s_idx[n_ar_full, best_sw_off], sensed_route_idx)
        else:
            nearest_sensed = full96

        # Non-sensed observation components (used for non-sensed worlds)
        r_len_cur = pw.route_len[w_idx, route_slot]
        eff_r_idx = xp.where(sensed_flag, sensed_route_idx, route_idx)
        s_cur = pw.route_s[w_idx, route_slot, eff_r_idx]
        # +4.0 in lookahead = +8 steps of 0.5 in route spacing (exact match for ROUTE_STEP=0.5)
        la_idx = xp.minimum(eff_r_idx + 8, r_len_cur - 1)
        tx = pw.route_pts[w_idx, route_slot, la_idx, 0]
        ty = pw.route_pts[w_idx, route_slot, la_idx, 1]
        remaining = xp.maximum(pw.route_total_s[w_idx, route_slot] - s_cur, 0.0)

        obs_x = xp.where(sensed_flag, x_hat, x)
        obs_y = xp.where(sensed_flag, y_hat, y)
        th_unsensed = xp.wrap_angle(th + xp.rand_normal(rng_state, (n_sz,)) * 0.008)
        th_obs = xp.where(sensed_flag, th_hat, th_unsensed)

        co = xp.cos(-th_obs)
        so = xp.sin(-th_obs)
        rx_l = tx - obs_x
        ry_l = ty - obs_y
        lx = co * rx_l - so * ry_l
        ly = so * rx_l + co * ry_l

        # Nearest obstacle for non-sensed worlds
        obs_cdists = xp.sqrt((obs_obb[:, :, 0] - x[:, None]) ** 2 + (obs_obb[:, :, 1] - y[:, None]) ** 2)
        true_nearest = xp.min_axis(xp.where(obs_valid, obs_cdists, 96.0), axis=1)
        if pw.tof_rays > 0:
            drop_ns = xp.rand_uniform(rng_state, (n_sz,)) < tmr.TOF_DROPOUT
            nearest_ns = xp.where(
                drop_ns,
                xp.minimum(true_nearest + 2.5, 96.0),
                xp.maximum(true_nearest + xp.rand_normal(rng_state, (n_sz,)) * tmr.TOF_NOISE_IN, 0.0),
            )
        else:
            nearest_ns = xp.full((n_sz,), 96.0)
        nearest_obs = xp.where(sensed_flag, nearest_sensed, nearest_ns)

        v_obs = xp.where(sensed_flag, sensed_v, v_in_s)
        w_obs = xp.where(
            sensed_flag,
            sensed_w,
            w_rad_s + gyro_bias + xp.rand_normal(rng_state, (n_sz,)) * tmr.GYRO_NOISE_RAD_S,
        )
        cd_flag = xp.where(sensed_flag, xp.where(sensed_cd > 0.0, 1.0, 0.0), xp.where(contact_cd > 0.0, 1.0, 0.0))

        obs_n = xp.stack_last([
            obs_x / 96.0,
            obs_y / 48.0,
            xp.sin(th_obs),
            xp.cos(th_obs),
            v_obs / xp.maximum(v_max_in_s, 1e-6),
            w_obs / xp.maximum(w_max_rad_s, 1e-6),
            lx / 10.0,
            ly / 10.0,
            xp.atan2(ly, lx) / math.pi,
            xp.minimum(remaining / 200.0, 1.0),
            phase_obs_lut[phase] / 9.0,
            (laps * 1.0) / 3.0,
            assigned_box / 3.0,
            xp.where(flag_up, 1.0, 0.0),
            t / 180.0,
            xp.minimum(nearest_obs / 48.0, 1.0),
            ones_n,
            cd_flag,
        ])
        v_cmd, w_cmd = _eval_policies_batched(
            xp, w_mat, obs_n.reshape(w_sz, c_sz, tmr.OBS_LEN), arch, hidden_dim, layout="wc"
        )
        in_exch = (phase == PHASE_EXCHANGE)
        v_cmd = xp.where(active & (~in_exch), v_cmd, 0.0)
        w_cmd = xp.where(active & (~in_exch), w_cmd, 0.0)
        prev_v_cmd = xp.where(active, v_cmd, prev_v_cmd)

        # ---- 2. Physics Integration (contiguous [:n_p2] 200 Hz pico2 / [n_p2:] 3-substep nominal) ----
        prev_x = x
        prev_y = y
        v_m_s = v_in_s * tmr.IN_TO_M
        w_cur = w_rad_s

        drive_mask = active & (~in_exch)
        if n_p2 > 0:
            reset_p2 = active[:n_p2] & in_exch[:n_p2]
            for k_st in p2_state:
                p2_state[k_st] = xp.where(reset_p2, 0.0, p2_state[k_st])
            drive_p2 = drive_mask[:n_p2]
            v_p2_in, w_p2_in = v_m_s[:n_p2], w_cur[:n_p2]
            x_p2_in, y_p2_in, th_p2_in = x[:n_p2], y[:n_p2], th[:n_p2]
            vc_p2, wc_p2 = v_cmd[:n_p2], w_cmd[:n_p2]
            if xp.is_torch:
                assert p2_one_fn is not None and p2_scale_fn is not None
                (
                    vx_p2, wx_p2, x_p2, y_p2, th_p2,
                    sv2, sw2, ea_l, ea_r, ec_l, ec_r, pi_l, pi_r, po_l, po_r,
                ) = _torch_pico2_substeps_fn(
                    vc_p2, wc_p2, v_p2_in, w_p2_in, x_p2_in, y_p2_in, th_p2_in,
                    p2_state["shaper_v"], p2_state["shaper_w"],
                    p2_state["enc_acc_l"], p2_state["enc_acc_r"],
                    p2_state["enc_cnt_l"], p2_state["enc_cnt_r"],
                    p2_state["pi_int_l"], p2_state["pi_int_r"],
                    p2_state["pi_out_l"], p2_state["pi_out_r"],
                    dyn_p2, roll_w_p2, eff_m_p2, eff_j_p2, vmax_m_p2, wmax_p2,
                    pw.p2_params,
                    step_fn=p2_one_fn,
                    scale_fn=p2_scale_fn,
                )
                p2_state["shaper_v"] = xp.where(drive_p2, sv2, p2_state["shaper_v"])
                p2_state["shaper_w"] = xp.where(drive_p2, sw2, p2_state["shaper_w"])
                p2_state["enc_acc_l"] = xp.where(drive_p2, ea_l, p2_state["enc_acc_l"])
                p2_state["enc_acc_r"] = xp.where(drive_p2, ea_r, p2_state["enc_acc_r"])
                p2_state["enc_cnt_l"] = xp.where(drive_p2, ec_l, p2_state["enc_cnt_l"])
                p2_state["enc_cnt_r"] = xp.where(drive_p2, ec_r, p2_state["enc_cnt_r"])
                p2_state["pi_int_l"] = xp.where(drive_p2, pi_l, p2_state["pi_int_l"])
                p2_state["pi_int_r"] = xp.where(drive_p2, pi_r, p2_state["pi_int_r"])
                p2_state["pi_out_l"] = xp.where(drive_p2, po_l, p2_state["pi_out_l"])
                p2_state["pi_out_r"] = xp.where(drive_p2, po_r, p2_state["pi_out_r"])
            else:
                vx_p2, wx_p2, x_p2, y_p2, th_p2 = v_p2_in, w_p2_in, x_p2_in, y_p2_in, th_p2_in
                p2_next = dict(p2_state)
                for _sub in range(tmr.PICO2_SUBSTEPS_PER_STEP):
                    ev, ew = _batched_pico2_tick(
                        xp, pw, vc_p2, wc_p2, vx_p2, wx_p2, vmax_m_p2, wmax_p2, p2_next, tmr.PICO2_DT_S
                    )
                    ff, yt = _batched_wheel_forces(xp, ev, ew, vx_p2, wx_p2, dyn_p2)
                    rf = roll_w_p2 * xp.tanh(vx_p2 / 0.03)
                    vx_p2 = xp.clamp(vx_p2 + ((ff - rf) / eff_m_p2) * tmr.PICO2_DT_S, -vmax_m_p2, vmax_m_p2)
                    wx_p2 = xp.clamp(wx_p2 + ((yt - 0.14 * wx_p2) / eff_j_p2) * tmr.PICO2_DT_S, -wmax_p2, wmax_p2)
                    th_m = th_p2 + 0.5 * wx_p2 * tmr.PICO2_DT_S
                    v_st_in = vx_p2 * tmr.M_TO_IN
                    x_p2 = x_p2 + v_st_in * xp.cos(th_m) * tmr.PICO2_DT_S
                    y_p2 = y_p2 + v_st_in * xp.sin(th_m) * tmr.PICO2_DT_S
                    th_p2 = xp.wrap_angle(th_p2 + wx_p2 * tmr.PICO2_DT_S)
                for k_st in p2_state:
                    p2_state[k_st] = xp.where(drive_p2, p2_next[k_st], p2_state[k_st])
            v_p2_out = xp.where(drive_p2, vx_p2, v_p2_in)
            w_p2_out = xp.where(drive_p2, wx_p2, w_p2_in)
            x_p2_out = xp.where(drive_p2, x_p2, x_p2_in)
            y_p2_out = xp.where(drive_p2, y_p2, y_p2_in)
            th_p2_out = xp.where(drive_p2, th_p2, th_p2_in)

        if n_nom > 0:
            drive_nom = drive_mask[n_p2:]
            v_nom_in, w_nom_in = v_m_s[n_p2:], w_cur[n_p2:]
            x_nom_in, y_nom_in, th_nom_in = x[n_p2:], y[n_p2:], th[n_p2:]
            vc_nom, wc_nom = v_cmd[n_p2:], w_cmd[n_p2:]
            if xp.is_torch:
                assert nom_fn is not None
                vx_n, wx_n, x_n, y_n, th_n = nom_fn(
                    vc_nom, wc_nom, v_nom_in, w_nom_in, x_nom_in, y_nom_in, th_nom_in,
                    dyn_nom, roll_w_nom, eff_m_nom, eff_j_nom, vmax_m_nom, wmax_nom, sub_dt,
                )
            else:
                vx_n, wx_n, x_n, y_n, th_n = v_nom_in, w_nom_in, x_nom_in, y_nom_in, th_nom_in
                for _sub in range(tmr.PHYSICS_SUBSTEPS):
                    ff, yt = _batched_wheel_forces(xp, vc_nom, wc_nom, vx_n, wx_n, dyn_nom)
                    rf = roll_w_nom * xp.tanh(vx_n / 0.03)
                    vx_n = xp.clamp(vx_n + ((ff - rf) / eff_m_nom) * sub_dt, -vmax_m_nom, vmax_m_nom)
                    wx_n = xp.clamp(wx_n + ((yt - 0.14 * wx_n) / eff_j_nom) * sub_dt, -wmax_nom, wmax_nom)
                    th_m = th_n + 0.5 * wx_n * sub_dt
                    v_st_in = vx_n * tmr.M_TO_IN
                    x_n = x_n + v_st_in * xp.cos(th_m) * sub_dt
                    y_n = y_n + v_st_in * xp.sin(th_m) * sub_dt
                    th_n = xp.wrap_angle(th_n + wx_n * sub_dt)
            v_nom_out = xp.where(drive_nom, vx_n, v_nom_in)
            w_nom_out = xp.where(drive_nom, wx_n, w_nom_in)
            x_nom_out = xp.where(drive_nom, x_n, x_nom_in)
            y_nom_out = xp.where(drive_nom, y_n, y_nom_in)
            th_nom_out = xp.where(drive_nom, th_n, th_nom_in)

        if n_p2 > 0 and n_nom > 0:
            v_m_s = xp.cat0(v_p2_out, v_nom_out)
            w_cur = xp.cat0(w_p2_out, w_nom_out)
            x = xp.cat0(x_p2_out, x_nom_out)
            y = xp.cat0(y_p2_out, y_nom_out)
            th = xp.cat0(th_p2_out, th_nom_out)
        elif n_p2 > 0:
            v_m_s, w_cur, x, y, th = v_p2_out, w_p2_out, x_p2_out, y_p2_out, th_p2_out
        else:
            v_m_s, w_cur, x, y, th = v_nom_out, w_nom_out, x_nom_out, y_nom_out, th_nom_out

        v_in_s = xp.where(active, xp.where(in_exch, 0.0, v_m_s * tmr.M_TO_IN), v_in_s)
        w_rad_s = xp.where(active, xp.where(in_exch, 0.0, w_cur), w_rad_s)
        t = xp.where(active, t + tmr.SIM_DT, t)
        contact_cd = xp.where(active, xp.maximum(contact_cd - tmr.SIM_DT, 0.0), contact_cd)

        # ---- 3. Contact Detection & Rigid-Wall Slide ----
        wall_hit = _batched_obb_overlaps(
            xp, x, y, th, pw.is_round, pw.half_l, pw.half_w, pw.r_sq, phys_bar, phys_bar_valid
        ) & active
        gray_wall_hit = wall_hit & (((x + pw.half_l) > 28.0) | (((x + pw.half_l) >= 26.0) & (y >= 15.5) & (y <= 32.5)))
        if rigid_walls:
            slide_x_ok = (~_batched_obb_overlaps(
                xp, x, prev_y, th, pw.is_round, pw.half_l, pw.half_w, pw.r_sq, phys_bar, phys_bar_valid
            )) & wall_hit
            slide_y_ok = (~slide_x_ok) & (~_batched_obb_overlaps(
                xp, prev_x, y, th, pw.is_round, pw.half_l, pw.half_w, pw.r_sq, phys_bar, phys_bar_valid
            )) & wall_hit
            block_both = wall_hit & (~slide_x_ok) & (~slide_y_ok)
            y = xp.where(slide_x_ok | block_both, prev_y, y)
            x = xp.where(slide_y_ok | block_both, prev_x, x)
            v_in_s = xp.where(slide_x_ok | slide_y_ok, v_in_s * 0.65, xp.where(block_both, 0.0, v_in_s))
        else:
            v_in_s = xp.where(wall_hit, v_in_s * 0.85, v_in_s)

        step_odo = xp.sqrt((x - prev_x) ** 2 + (y - prev_y) ** 2)
        odometry_in = xp.where(active, odometry_in + step_odo, odometry_in)

        veh_hit = _batched_obb_overlaps(
            xp, x, y, th, pw.is_round, pw.half_l, pw.half_w, pw.r_sq, obs_obb, obs_valid
        ) & active

        track_phase = active & (phase != PHASE_PARK) & (laps < 3)
        gw_track = gray_wall_hit & track_phase
        vh_track = veh_hit & track_phase
        new_wall_lap = xp.where(
            gw_track & (
                ((laps == 0) & (wall_c0 == 0))
                | ((laps == 1) & (wall_c1 == 0))
                | ((laps >= 2) & (wall_c2 == 0))
            ),
            1.0,
            0.0,
        )
        new_veh_lap = xp.where(
            vh_track & (
                ((laps == 0) & (veh_c0 == 0))
                | ((laps == 1) & (veh_c1 == 0))
                | ((laps >= 2) & (veh_c2 == 0))
            ),
            1.0,
            0.0,
        )
        wall_c0 = xp.where(gw_track & (laps == 0), wall_c0 + 1, wall_c0)
        wall_c1 = xp.where(gw_track & (laps == 1), wall_c1 + 1, wall_c1)
        wall_c2 = xp.where(gw_track & (laps >= 2), wall_c2 + 1, wall_c2)
        veh_c0 = xp.where(vh_track & (laps == 0), veh_c0 + 1, veh_c0)
        veh_c1 = xp.where(vh_track & (laps == 1), veh_c1 + 1, veh_c1)
        veh_c2 = xp.where(vh_track & (laps >= 2), veh_c2 + 1, veh_c2)
        contact_cd = xp.where(vh_track, 1.5, contact_cd)
        prev_in_contact = xp.where(active, wall_hit | veh_hit, prev_in_contact)

        # Enforced straightaway white-line violation check (matches mission_controller.gd:2857-2886)
        on_straight = is_enforced & active & (
            ((x >= 44.0) & (x <= 80.0)) | ((prev_x >= 44.0) & (prev_x <= 80.0))
        )
        lv_m = float(lv_margin_in)
        in_outer = (y >= (outer_y_lo - lv_m)) & (y <= (outer_y_hi + lv_m))
        in_inner = (y >= (inner_y_lo + lv_m)) & (y <= (inner_y_hi - lv_m))
        now_white = on_straight & in_outer & (~in_inner)

        # Continuous segment-crossing across y = 11.98 and y = 36.02 prevents 20 Hz step tunneling
        dy0_lo = prev_y - 11.98
        dy1_lo = y - 11.98
        opp_lo = ((dy0_lo < 0.0) & (dy1_lo > 0.0)) | ((dy0_lo > 0.0) & (dy1_lo < 0.0))
        t_lo = xp.abs(dy0_lo) / xp.maximum(xp.abs(dy0_lo) + xp.abs(dy1_lo), 1e-9)
        x_lo = prev_x + (x - prev_x) * t_lo
        cross_lo = opp_lo & (x_lo >= 44.0) & (x_lo <= 80.0)

        dy0_hi = prev_y - 36.02
        dy1_hi = y - 36.02
        opp_hi = ((dy0_hi < 0.0) & (dy1_hi > 0.0)) | ((dy0_hi > 0.0) & (dy1_hi < 0.0))
        t_hi = xp.abs(dy0_hi) / xp.maximum(xp.abs(dy0_hi) + xp.abs(dy1_hi), 1e-9)
        x_hi = prev_x + (x - prev_x) * t_hi
        cross_hi = opp_hi & (x_hi >= 44.0) & (x_hi <= 80.0)

        crossed_seg = on_straight & (cross_lo | cross_hi)
        line_viols = xp.where((crossed_seg | now_white) & (~was_white), line_viols + 1, line_viols)
        was_white = xp.where(active, now_white, was_white)

        # ---- 4. Route Advancement & Supervisor Transitions ----
        old_s = pw.route_s[w_idx, route_slot, route_idx]
        cand_r_idx = xp.minimum(route_idx[:, None] + win_offsets, (r_len_cur - 1)[:, None])
        pts_w = pw.route_pts[w_idx[:, None], route_slot[:, None], cand_r_idx]
        dsq_w = (pts_w[:, :, 0] - x[:, None]) ** 2 + (pts_w[:, :, 1] - y[:, None]) ** 2
        best_off = xp.argmin(dsq_w, axis=1)
        route_idx = xp.where(active, cand_r_idx[n_ar_full, best_off], route_idx)

        end_x = pw.route_end[w_idx, route_slot, 0]
        end_y = pw.route_end[w_idx, route_slot, 1]
        end_dist = xp.sqrt((x - end_x) ** 2 + (y - end_y) ** 2)
        route_done = active & (route_idx >= (r_len_cur - 2)) & (end_dist < 1.25)

        new_s = pw.route_s[w_idx, route_slot, route_idx]
        progress = xp.where(active, xp.maximum(new_s - old_s, 0.0), 0.0)
        total_progress = total_progress + progress

        stall_steps = xp.where(active, xp.where(in_exch | (progress > 0.03), 0, stall_steps + 1), stall_steps)
        stalled_out = active & (stall_steps >= 100) if rigid_walls else xp.zeros_b((n_sz,))

        mission_pts = xp.zeros((n_sz,))
        prev_phase = phase

        # ENTER -> LAP
        ev_enter = (phase == PHASE_ENTER) & route_done
        entered = entered | ev_enter
        lap_ref_odo = xp.where(ev_enter, odometry_in, lap_ref_odo)
        phase = xp.where(ev_enter, PHASE_LAP, phase)
        mission_pts = xp.where(ev_enter, mission_pts + 25.0, mission_pts)

        # LAP completion
        need_in = (1.0 - tmr.LAP_TOLERANCE) * lap_length * 0.5
        ev_lap = (prev_phase == PHASE_LAP) & route_done & ((odometry_in - lap_ref_odo) >= need_in)
        done_lap = laps
        laps = xp.where(ev_lap, laps + 1, laps)
        lap_ref_odo = xp.where(ev_lap, odometry_in, lap_ref_odo)
        lap_wc0 = xp.where(done_lap == 0, wall_c0, xp.where(done_lap == 1, wall_c1, wall_c2))
        lap_vc0 = xp.where(done_lap == 0, veh_c0, xp.where(done_lap == 1, veh_c1, veh_c2))
        mission_pts = xp.where(ev_lap & (done_lap < 3) & (lap_wc0 == 0), mission_pts + 15.0, mission_pts)
        mission_pts = xp.where(ev_lap & (done_lap < 3) & (lap_vc0 == 0), mission_pts + 25.0, mission_pts)

        ev_lap3 = ev_lap & (laps >= 3)
        finish_s = xp.where(ev_lap3, t - t0, finish_s)
        phase = xp.where(ev_lap3, PHASE_PARK, phase)
        mission_pts = xp.where(ev_lap3, mission_pts + 100.0, mission_pts)
        mission_pts = xp.where(ev_lap3 & ((t - t0) < tmr.BONUS_S), mission_pts + 30.0, mission_pts)
        mission_pts = xp.where(ev_lap3 & flag_up, mission_pts + 25.0, mission_pts)

        ev_lap2 = ev_lap & (laps == 2)
        flag_up = flag_up | ev_lap2
        if pw.has_pickup:
            phase = xp.where(ev_lap2, PHASE_TO_PIT, phase)
        ev_lap_wrap = ev_lap & ((laps == 1) | ((laps == 2) & (not pw.has_pickup)))
        route_idx = xp.where(ev_lap_wrap, 0, route_idx)
        sensed_route_idx = xp.where(ev_lap_wrap, 0, sensed_route_idx)

        # TO_PIT -> EXCHANGE / EXIT_PIT
        ev_to_pit = (prev_phase == PHASE_TO_PIT) & route_done
        if pw.has_pickup:
            exchange_start_t = xp.where(ev_to_pit, t, exchange_start_t)
            phase = xp.where(ev_to_pit, PHASE_EXCHANGE, phase)
            g02_pen_mask = ev_to_pit & ((g02_tol > 0.0) | (xp.abs(pit_rail_mm - tmr.DEFAULT_PIT_RAIL_HEIGHT_MM) > 1e-3))
            align_err = xp.sqrt((x - (end_x + g02_shift_x)) ** 2 + (y - (end_y + g02_shift_y)) ** 2)
            rail_fac = xp.where(pit_rail_mm > 0.0, 1.25, 0.85)
            mission_pts = xp.where(g02_pen_mask, mission_pts - xp.minimum(align_err * rail_fac, 6.0), mission_pts)
        else:
            phase = xp.where(ev_to_pit, PHASE_EXIT_PIT, phase)

        # EXCHANGE -> EXIT_PIT
        ev_exch_done = (prev_phase == PHASE_EXCHANGE) & active & ((t - exchange_start_t) >= tmr.EXCHANGE_S)
        exchange_done = exchange_done | ev_exch_done
        phase = xp.where(ev_exch_done, PHASE_EXIT_PIT, phase)
        mission_pts = xp.where(ev_exch_done, mission_pts + 65.0, mission_pts)

        # EXIT_PIT -> LAP
        ev_exit_pit = (prev_phase == PHASE_EXIT_PIT) & route_done
        lap_ref_odo = xp.where(ev_exit_pit, odometry_in, lap_ref_odo)
        phase = xp.where(ev_exit_pit, PHASE_LAP, phase)

        # PARK -> DONE
        in_box_approx = (
            (x >= pit_box_x0 + 0.25 * pw.half_l)
            & (x <= pit_box_x1 - 0.25 * pw.half_l)
            & (y >= pit_box_y0 + 0.25 * pw.half_w)
            & (y <= pit_box_y1 - 0.25 * pw.half_w)
        )
        ev_park = (prev_phase == PHASE_PARK) & route_done & (in_box_approx | (end_dist < 1.25))
        parked = parked | ev_park
        phase = xp.where(ev_park, PHASE_DONE, phase)
        mission_pts = xp.where(ev_park, mission_pts + 15.0, mission_pts)

        # Route switch on phase change
        phase_changed = (phase != prev_phase) & (phase < PHASE_DONE)
        route_slot = xp.where(phase_changed, route_slot_lut[phase], route_slot)
        # On CW ENTER -> LAP, start at precomputed nearest LAP point to ENTER end
        cw_enter_lap = phase_changed & (prev_phase == PHASE_ENTER) & (phase == PHASE_LAP) & is_cw
        route_idx = xp.where(cw_enter_lap, cw_lap_start_idx, xp.where(phase_changed, 0, route_idx))
        sensed_route_idx = xp.where(cw_enter_lap, cw_lap_start_idx, xp.where(phase_changed, 0, sensed_route_idx))

        # ---- 5. GM2 V3.1 Point-Aligned Step Reward ----
        l_dist = xp.maximum(xp.sqrt(lx * lx + ly * ly), 1.0)
        front_align = lx / l_dist
        rev_pen = xp.where(in_exch, 0.0, 0.04 * xp.maximum(-v_cmd, 0.0))
        fwd_bonus = xp.where(in_exch, 0.0, 0.04 * xp.maximum(v_cmd, 0.0) * front_align)
        head_pen = xp.where(in_exch, 0.0, 0.03 * xp.abs(xp.atan2(ly, lx)) / math.pi)
        ct_pen = xp.where(in_exch, 0.0, 0.006 * xp.minimum(xp.abs(ly), 4.0))
        idle_pen = xp.where(in_exch, 0.0, xp.where(xp.abs(v_in_s) < 1.0, 0.025, 0.0))
        if need_turn_pen or need_ol_tt:
            # phase is post-transition here to match train_modular_rl.run_episode;
            # v_cmd and w_cmd are already zeroed during pre-transition in_exch steps.
            ol_not_exch = phase[n_p2:] != PHASE_EXCHANGE
            ol_abs_vw = xp.abs(v_cmd[n_p2:] * w_cmd[n_p2:])
            if need_turn_pen:
                turn_pen_nom = xp.where(ol_not_exch, float(turn_throttle_penalty) * ol_abs_vw, 0.0)
                turn_pen = xp.cat0(zeros_p2, turn_pen_nom) if n_p2 > 0 else turn_pen_nom
            else:
                turn_pen = 0.0
            if need_ol_tt:
                ol_step = active[n_p2:] & ol_not_exch
                ol_tt_sum = ol_tt_sum + xp.where(ol_step, ol_abs_vw, 0.0)
                ol_tt_steps = ol_tt_steps + xp.where(ol_step, 1.0, 0.0)
        else:
            turn_pen = 0.0

        wall_pen = 0.06 if rigid_walls else 0.04
        overlap_pen = xp.where(gray_wall_hit, wall_pen, xp.where(wall_hit, 0.02, 0.0)) + xp.where(veh_hit, 0.10, 0.0)
        line_pen = xp.where(is_enforced & now_white, 0.25, 0.0)
        step_r = (
            progress / 4.0
            - 0.002
            - idle_pen
            - head_pen
            - ct_pen
            - 0.35 * new_wall_lap
            - 0.60 * new_veh_lap
            - overlap_pen
            + fwd_bonus
            - rev_pen
            - turn_pen
            - line_pen
            + mission_pts / 15.0
        )
        step_r = xp.where(stalled_out, step_r - 2.0, step_r)
        total_reward = xp.where(active, total_reward + step_r, total_reward)
        phase = xp.where(stalled_out, PHASE_STOPPED, phase)

    # Final GM2 V3 score
    finished_in_time = (laps >= 3) & (finish_s >= 0.0) & (finish_s <= tmr.HARD_CAP_S)
    score = xp.full((n_sz,), 10.0)  # green_start = True
    score = score + xp.where(entered, 25.0, 0.0)
    score = score + xp.where(finished_in_time, 100.0, 0.0)
    score = score + xp.where(finished_in_time & (finish_s < tmr.BONUS_S), 30.0, 0.0)
    score = score + xp.where(parked, 15.0, 0.0)
    if pw.has_pickup:
        score = score + xp.where(exchange_done, 65.0, 0.0)
    score = score + xp.where((laps >= 1) & (wall_c0 == 0), 15.0, 0.0)
    score = score + xp.where((laps >= 1) & (veh_c0 == 0), 25.0, 0.0)
    score = score + xp.where((laps >= 2) & (wall_c1 == 0), 15.0, 0.0)
    score = score + xp.where((laps >= 2) & (veh_c1 == 0), 25.0, 0.0)
    score = score + xp.where((laps >= 3) & (wall_c2 == 0), 15.0, 0.0)
    score = score + xp.where((laps >= 3) & (veh_c2 == 0), 25.0, 0.0)
    score = score + xp.where(flag_up & (laps >= 3), 25.0, 0.0)

    total_reward = total_reward + xp.where(laps >= 1, score / 10.0, 0.0)
    total_reward = total_reward - xp.where(is_enforced & (line_viols > 0), float(lv_penalty) * (line_viols * 1.0), 0.0)
    completed = xp.where(phase == PHASE_DONE, 1.0, 0.0)
    eff_finish = xp.where(finish_s >= 0.0, finish_s, float(tmr.HARD_CAP_S))
    wall_tot = (wall_c0 + wall_c1 + wall_c2) * 1.0
    veh_tot = (veh_c0 + veh_c1 + veh_c2) * 1.0

    if need_ol_tt:
        ol_tt_nom = ol_tt_sum / xp.maximum(ol_tt_steps, 1.0)
        ol_tt_mean = xp.cat0(xp.zeros((n_p2,)), ol_tt_nom) if n_p2 > 0 else ol_tt_nom
        ol_tt_cw = pw.unpack_to_caller_cw(ol_tt_mean, c_sz)
    else:
        ol_tt_cw = np.zeros((c_sz, w_sz), dtype=np.float64)

    return {
        "reward": pw.unpack_to_caller_cw(total_reward, c_sz),
        "score": pw.unpack_to_caller_cw(score, c_sz),
        "laps": pw.unpack_to_caller_cw(laps * 1.0, c_sz),
        "completed": pw.unpack_to_caller_cw(completed, c_sz),
        "finish_s": pw.unpack_to_caller_cw(eff_finish, c_sz),
        "progress_in": pw.unpack_to_caller_cw(total_progress, c_sz),
        "wall_contacts": pw.unpack_to_caller_cw(wall_tot, c_sz),
        "vehicle_contacts": pw.unpack_to_caller_cw(veh_tot, c_sz),
        "line_violations": pw.unpack_to_caller_cw(line_viols * 1.0, c_sz),
        "mean_open_loop_turn_throttle": ol_tt_cw,
    }


def _aggregate_candidate_fitness(
    rollout: dict[str, np.ndarray],
    weights_batch: np.ndarray,
    pw: PackedWorlds,
    *,
    nuisance_idxs: list[int],
    arch: str,
    mix_regimes: bool,
    objective: tmr.TrainingObjectiveConfig = tmr.TrainingObjectiveConfig(),
) -> np.ndarray:
    return _aggregate_multi_config_fitness(
        [rollout],
        weights_batch,
        [pw],
        nuisance_idxs=nuisance_idxs,
        arch=arch,
        mix_regimes=mix_regimes,
        objective=objective,
    )


def _collect_regime_objective_terms(
    rollouts: list[dict[str, np.ndarray]],
    pws: list[PackedWorlds],
    *,
    objective: tmr.TrainingObjectiveConfig,
    cfg_wts: tuple[float, ...],
    cfg_tags: list[str] | None = None,
) -> tuple[list[np.ndarray], list[float], list[np.ndarray], list[str], int]:
    """Single source of truth for per-regime weighted means and worst-regime floor terms."""
    w_enf = float(objective.enforced_world_weight)
    multi_cfg = len(pws) > 1
    reg_cols: list[np.ndarray] = []
    reg_wts: list[float] = []
    worst_cols: list[np.ndarray] = []
    worst_labels: list[str] = []
    tot_worlds = 0
    for ci, (roll, pw, cfg_w) in enumerate(zip(rollouts, pws, cfg_wts)):
        pfx = f"{cfg_tags[ci]}:" if (multi_cfg and cfg_tags is not None) else ""
        speed_bonus = np.where(
            roll["completed"] > 0.5,
            float(objective.speed_bonus_scale) * np.maximum(0.0, 130.0 - roll["finish_s"]),
            0.0,
        )
        ep_obj = roll["reward"] + speed_bonus
        tot_worlds += pw.count
        world_w = np.where(pw.is_enforced_orig_np, w_enf, 1.0)
        for r_i, r_lbl in enumerate(pw.unique_regimes):
            mask = (pw.regime_idx_np == r_i)
            w_m = world_w[mask]
            reg_mean = np.sum(ep_obj[:, mask] * w_m[None, :], axis=1) / max(1e-12, float(np.sum(w_m)))
            lbl = f"{pfx}{r_lbl}"
            reg_cols.append(reg_mean)
            reg_wts.append(float(pw.regime_weights_np[r_i]) * float(cfg_w))
            worst_cols.append(reg_mean)
            worst_labels.append(lbl)
            enf_mask = mask & pw.is_enforced_orig_np
            if w_enf > 1.0 and np.any(enf_mask) and np.any(mask & (~pw.is_enforced_orig_np)):
                worst_cols.append(np.mean(ep_obj[:, enf_mask], axis=1))
                worst_labels.append(f"{lbl}:enf")
    return reg_cols, reg_wts, worst_cols, worst_labels, tot_worlds


def _aggregate_multi_config_fitness(
    rollouts: list[dict[str, np.ndarray]],
    weights_batch: np.ndarray,
    pws: list[PackedWorlds],
    *,
    nuisance_idxs: list[int],
    arch: str,
    mix_regimes: bool,
    objective: tmr.TrainingObjectiveConfig = tmr.TrainingObjectiveConfig(),
    config_weights: tuple[float, ...] | None = None,
) -> np.ndarray:
    if not pws:
        raise tmr.ValidationError("pws must not be empty")
    if len(rollouts) != len(pws):
        raise tmr.ValidationError(
            f"rollouts length ({len(rollouts)}) must match pws length ({len(pws)})"
        )
    cfg_wts = tuple(config_weights) if config_weights is not None else (1.0,) * len(pws)
    if len(cfg_wts) != len(pws):
        raise tmr.ValidationError(
            f"config_weights length ({len(cfg_wts)}) must match pws length ({len(pws)})"
        )
    for idx, raw_cw in enumerate(cfg_wts):
        if not tmr._is_finite_number(raw_cw) or float(raw_cw) <= 0.0:
            raise tmr.ValidationError(
                f"config_weights[{idx}] must be finite and > 0.0 (got {raw_cw!r})"
            )
    c_sz = weights_batch.shape[0]
    reg_coeff = 0.015 if arch == "mlp" else 0.25
    nuis = weights_batch[:, nuisance_idxs] if nuisance_idxs else np.zeros((c_sz, 1), dtype=np.float64)
    nuis_sq = np.sum(nuis * nuis, axis=1)
    w_enf = float(objective.enforced_world_weight)

    if not mix_regimes:
        tot_worlds = sum(pw.count for pw in pws)
        ep_wsum = np.zeros((c_sz,), dtype=np.float64)
        tot_w = 0.0
        for roll, pw, cfg_w in zip(rollouts, pws, cfg_wts):
            world_w = float(cfg_w) * np.where(pw.is_enforced_orig_np, w_enf, 1.0)
            ep_wsum += np.sum(roll["reward"] * world_w[None, :], axis=1)
            tot_w += float(np.sum(world_w))
        ep_sum = tot_worlds * (ep_wsum / max(1e-12, tot_w))
        return ep_sum - reg_coeff * tot_worlds * nuis_sq

    reg_cols, reg_wts, worst_cols, _worst_labels, tot_worlds = _collect_regime_objective_terms(
        rollouts, pws, objective=objective, cfg_wts=cfg_wts,
    )
    reg_means = np.stack(reg_cols, axis=1)
    wt_arr = np.asarray(reg_wts, dtype=np.float64)
    worlds_per_reg = max(1, tot_worlds // len(reg_cols))
    mean_all = np.sum(reg_means * wt_arr[None, :], axis=1) / max(1e-12, float(np.sum(wt_arr)))
    worst_reg = np.min(np.stack(worst_cols, axis=1), axis=1)
    return worlds_per_reg * (mean_all + float(objective.worst_regime_weight) * worst_reg) - reg_coeff * worlds_per_reg * nuis_sq


def _summarize_training_telemetry(
    rolls: list[dict[str, np.ndarray]],
    pws: list[PackedWorlds],
    cand_idx: int,
    *,
    mix_regimes: bool,
    objective: tmr.TrainingObjectiveConfig,
    cfg_tags: list[str],
) -> tuple[float | None, float | None, str | None]:
    """Compute enforced-world LV mean and worst-regime floor diagnostics for one candidate."""
    enf_lvs: list[np.ndarray] = []
    for roll, pw in zip(rolls, pws):
        if np.any(pw.is_enforced_orig_np):
            enf_lvs.append(roll["line_violations"][cand_idx, pw.is_enforced_orig_np])
    mean_enf_lv = float(np.mean(np.concatenate(enf_lvs))) if enf_lvs else None

    if not mix_regimes:
        return mean_enf_lv, None, None

    sliced = [
        {k: roll[k][cand_idx:cand_idx + 1] for k in ("reward", "completed", "finish_s")}
        for roll in rolls
    ]
    _rc, _rw, worst_cols, worst_labels, _tw = _collect_regime_objective_terms(
        sliced, pws, objective=objective, cfg_wts=(1.0,) * len(pws), cfg_tags=cfg_tags,
    )
    worst_vals = np.array([float(col[0]) for col in worst_cols], dtype=np.float64)
    w_i = int(np.argmin(worst_vals))
    return mean_enf_lv, float(worst_vals[w_i]), worst_labels[w_i]


def _format_telemetry_suffix(
    enf_lv: float | None,
    worst_val: float | None,
    worst_lbl: str | None,
    lv_margin_in: float,
    *,
    sep: str = " ",
) -> str:
    parts: list[str] = []
    if enf_lv is not None:
        lv_tag = f"enf_lv(+{lv_margin_in:g}in)" if lv_margin_in > 0.0 else "enf_lv"
        parts.append(f"{lv_tag}={enf_lv:.2f}")
    if worst_val is not None and worst_lbl is not None:
        parts.append(f"worst={worst_val:.2f}({worst_lbl})")
    return (sep + sep.join(parts)) if parts else ""


def _active_calibration_hint(
    obj: tmr.TrainingObjectiveConfig,
    pws: list[PackedWorlds],
    *,
    mix_regimes: bool,
) -> str:
    return tmr.format_active_calibration_hint(
        obj,
        has_enforced_world=any(bool(np.any(pw.is_enforced_orig_np)) for pw in pws),
        has_advisory_world=any(bool(np.any(~pw.is_enforced_orig_np)) for pw in pws),
        has_open_loop=any(pw.nom_world_count > 0 for pw in pws),
        mix_regimes=mix_regimes,
    )


def train_batched_stage(
    catalog: dict[str, Any],
    world_ids: tuple[str, ...],
    robot_cfg: dict[str, Any],
    xp: _ArrayOps,
    *,
    generations: int,
    population: int,
    master_seed: int,
    obstacle_preset: str,
    max_steps: int,
    rigid_walls: bool,
    train_seeds: tuple[int, ...],
    ego_symmetric: bool,
    antithetic: bool,
    arch: str,
    hidden_dim: int,
    sensed_mode: bool,
    pico2_loop: bool,
    g02_tolerance_in: float,
    pit_rail_height_mm: float,
    mix_regimes: bool,
    init_weights: list[float] | None,
    init_std: float | None,
    elite_frac: float,
    elite_weighting: str,
    sigma_smooth: float,
    speed_bonus_scale: float | None = None,
    lv_penalty: float | None = None,
    lv_margin_in: float | None = None,
    worst_regime_weight: float | None = None,
    include_open_loop_g02: bool | None = None,
    turn_throttle_penalty: float | None = None,
    enforced_world_weight: float | None = None,
    objective: tmr.TrainingObjectiveConfig | None = None,
    extra_robot_cfgs: tuple[dict[str, Any], ...] = (),
    also_config_weight: float = 1.0,
    mix_bare_floor: bool = False,
    stage_label: str = "train",
    verbose: bool = True,
) -> tuple[list[float], list[dict[str, float]], dict[str, Any]]:
    """Run one batched CEM training stage and held-out EVAL_SEEDS evaluation.

    Pass either ``objective=TrainingObjectiveConfig(...)`` or legacy individual objective kwargs
    (combining both raises ``ValidationError``).
    """
    if not tmr._is_finite_number(also_config_weight) or not (0.1 <= float(also_config_weight) <= 2.0):
        raise tmr.ValidationError(
            f"also_config_weight must be in [0.1, 2.0] (got {also_config_weight!r})"
        )
    obj = tmr.resolve_objective(
        objective,
        speed_bonus_scale=speed_bonus_scale,
        lv_penalty=lv_penalty,
        lv_margin_in=lv_margin_in,
        worst_regime_weight=worst_regime_weight,
        include_open_loop_g02=include_open_loop_g02,
        turn_throttle_penalty=turn_throttle_penalty,
        enforced_world_weight=enforced_world_weight,
    )
    all_cfgs = (robot_cfg,) + tuple(extra_robot_cfgs)
    config_weights = (1.0,) + (float(also_config_weight),) * len(extra_robot_cfgs)
    rail_heights = (
        (float(pit_rail_height_mm), 0.0)
        if (mix_bare_floor and float(pit_rail_height_mm) > 0.0)
        else (float(pit_rail_height_mm),)
    )
    schedule = tmr.build_weighted_regime_schedule(
        sensed_mode, pico2_loop, g02_tolerance_in, mix_regimes,
        include_open_loop_g02=obj.include_open_loop_g02,
    )
    pw_trains: list[PackedWorlds] = []
    pw_evals: list[PackedWorlds] = []
    cfg_tags: list[str] = []
    for c_idx, cfg_item in enumerate(all_cfgs):
        gates = tmr.evaluate_robot_gates(cfg_item)
        cfg_tag = f"{cfg_item.get('chassis_id', f'cfg{c_idx}')}_{int(round(float(cfg_item.get('track_mm', 202.0))))}mm"
        cfg_tags.append(cfg_tag)
        train_entries: list[tuple[str, bool, bool, float, tmr.WorldInstance]] = []
        eval_entries: list[tuple[str, bool, bool, float, tmr.WorldInstance]] = []
        reg_weights_map: dict[str, float] = {}
        for rh_mm in rail_heights:
            rh_sfx = f"_r{int(round(rh_mm))}" if len(rail_heights) > 1 else ""
            for spec in schedule:
                eff_lbl = f"{spec.label}{rh_sfx}"
                reg_weights_map[eff_lbl] = spec.weight
                for w_idx, wid in enumerate(world_ids):
                    for s in train_seeds:
                        wi = tmr.WorldInstance(
                            catalog, wid, cfg_item, gates,
                            seed=s, master_seed=master_seed + w_idx * 997,
                            obstacle_preset=obstacle_preset,
                            g02_tolerance_in=spec.g02_tolerance_in, pit_rail_height_mm=rh_mm,
                        )
                        train_entries.append((eff_lbl, spec.sensed_mode, spec.pico2_loop, spec.g02_tolerance_in, wi))
                    for s in tmr.EVAL_SEEDS:
                        wi_e = tmr.WorldInstance(
                            catalog, wid, cfg_item, gates,
                            seed=s, master_seed=master_seed + w_idx * 997,
                            obstacle_preset=obstacle_preset,
                            g02_tolerance_in=spec.g02_tolerance_in, pit_rail_height_mm=rh_mm,
                        )
                        eval_entries.append((eff_lbl, spec.sensed_mode, spec.pico2_loop, spec.g02_tolerance_in, wi_e))
        pw_trains.append(PackedWorlds(train_entries, cfg_item, xp, regime_weights=reg_weights_map))
        pw_evals.append(PackedWorlds(eval_entries, cfg_item, xp, regime_weights=reg_weights_map))
    total_train_worlds = sum(pw.count for pw in pw_trains)

    is_mlp = (arch == "mlp")
    eff_hidden = int(hidden_dim) if is_mlp else 0
    n_dim, pri_idxs, nuis_idxs = tmr._policy_weight_groups(arch, eff_hidden, ego_symmetric)
    active_mask = np.array([not ego_symmetric or j in pri_idxs for j in range(n_dim)], dtype=np.bool_)

    if init_weights is not None:
        mean = np.array(
            [float(init_weights[j]) if active_mask[j] else 0.0 for j in range(n_dim)],
            dtype=np.float64,
        )
        warm_std = float(init_std) if init_std is not None else 0.35
        std = np.array(
            [
                warm_std if j in pri_idxs else (0.0 if ego_symmetric else min(0.03, warm_std * 0.15))
                for j in range(n_dim)
            ],
            dtype=np.float64,
        )
    else:
        mean = np.zeros((n_dim,), dtype=np.float64)
        if is_mlp:
            w1_end = eff_hidden * tmr.OBS_LEN
            b1_end = w1_end + eff_hidden
            ego_feats = {4, 5, 6, 7, 8, 15, 17} if ego_symmetric else {4, 5, 6, 7, 8, 9, 15, 17}
            std_list: list[float] = []
            for j in range(n_dim):
                if ego_symmetric and j not in pri_idxs:
                    std_list.append(0.0)
                elif j < w1_end:
                    feat = j % tmr.OBS_LEN
                    std_list.append((float(init_std) if init_std is not None else 0.45) if feat in ego_feats else 0.08)
                elif j < b1_end:
                    std_list.append(min(0.25, float(init_std)) if init_std is not None else 0.25)
                else:
                    std_list.append(float(init_std) if init_std is not None else 0.45)
            std = np.array(std_list, dtype=np.float64)
        else:
            pri_std = float(init_std) if init_std is not None else 0.90
            std = np.array(
                [pri_std if j in pri_idxs else (0.0 if ego_symmetric else 0.03) for j in range(n_dim)],
                dtype=np.float64,
            )

    total_p2_worlds = sum(pw.p2_world_count for pw in pw_trains)
    total_nom_worlds = sum(pw.nom_world_count for pw in pw_trains)
    best_weights = mean.copy()
    if verbose:
        print(
            f"[{stage_label}] init/compile starting "
            f"(worlds={total_train_worlds}, p2={total_p2_worlds} nom={total_nom_worlds}, compile={int(xp.use_compile)})...",
            flush=True,
        )
    t_init = time.monotonic()
    init_rolls = [
        run_batched_rollout(
            best_weights[None, :], pw, max_steps=max_steps, noise_seed=master_seed + ci * 97,
            rigid_walls=rigid_walls, arch=arch, hidden_dim=eff_hidden,
            lv_penalty=obj.lv_penalty, lv_margin_in=obj.lv_margin_in,
            turn_throttle_penalty=obj.turn_throttle_penalty,
            track_turn_throttle=False,
        )
        for ci, pw in enumerate(pw_trains)
    ]
    best_fitness = float(
        _aggregate_multi_config_fitness(
            init_rolls, best_weights[None, :], pw_trains,
            nuisance_idxs=nuis_idxs, arch=arch, mix_regimes=mix_regimes,
            objective=obj, config_weights=config_weights,
        )[0]
    )
    warn_init_neg = (init_weights is not None and best_fitness < 0.0)
    extra_init = ""
    if verbose or warn_init_neg:
        init_enf_lv, init_worst_val, init_worst_lbl = _summarize_training_telemetry(
            init_rolls, pw_trains, 0, mix_regimes=mix_regimes, objective=obj, cfg_tags=cfg_tags,
        )
        extra_init = _format_telemetry_suffix(
            init_enf_lv, init_worst_val, init_worst_lbl, obj.lv_margin_in, sep=", ",
        )
    if verbose:
        dt_init = time.monotonic() - t_init
        print(
            f"[{stage_label}] init/compile done in {dt_init:.1f}s "
            f"(worlds={total_train_worlds}, best_fit={best_fitness:8.2f}{extra_init})",
            flush=True,
        )
    if warn_init_neg:
        knob_hint = _active_calibration_hint(obj, pw_trains, mix_regimes=mix_regimes)
        print(
            f"WARNING: [{stage_label}] initial/warm-start weights evaluated to negative fitness "
            f"({best_fitness:.2f}{extra_init}); check {knob_hint} calibration to avoid start-box collapse.",
            file=sys.stderr,
            flush=True,
        )

    elite_n = max(2, min(population, int(round(population * elite_frac))))
    if elite_weighting == "rank":
        raw_w = np.array([math.log(elite_n + 0.5) - math.log(i + 1.0) for i in range(elite_n)], dtype=np.float64)
        e_weights = raw_w / np.sum(raw_w)
    else:
        e_weights = np.full((elite_n,), 1.0 / elite_n, dtype=np.float64)

    rng = random.Random(master_seed)
    pair_count = population // 2
    has_odd = (population % 2) == 1
    curve: list[dict[str, float]] = []
    parked_streak = 0
    collapse_warned = False

    for gen in range(generations):
        t_gen = time.monotonic()
        cands = np.zeros((population + 1, n_dim), dtype=np.float64)
        cands[0, :] = best_weights
        row = 1
        if antithetic:
            for _ in range(pair_count):
                eps = np.array([rng.gauss(0.0, float(std[j])) if std[j] > 0.0 else 0.0 for j in range(n_dim)], dtype=np.float64)
                cands[row, :] = mean + eps
                cands[row + 1, :] = mean - eps
                row += 2
            if has_odd:
                eps = np.array([rng.gauss(0.0, float(std[j])) if std[j] > 0.0 else 0.0 for j in range(n_dim)], dtype=np.float64)
                cands[row, :] = mean + eps
        else:
            for _ in range(population):
                eps = np.array([rng.gauss(0.0, float(std[j])) if std[j] > 0.0 else 0.0 for j in range(n_dim)], dtype=np.float64)
                cands[row, :] = mean + eps
                row += 1

        rolls = [
            run_batched_rollout(
                cands, pw, max_steps=max_steps, noise_seed=master_seed + gen * 17 + ci * 97,
                rigid_walls=rigid_walls, arch=arch, hidden_dim=eff_hidden,
                lv_penalty=obj.lv_penalty, lv_margin_in=obj.lv_margin_in,
                turn_throttle_penalty=obj.turn_throttle_penalty,
                track_turn_throttle=False,
            )
            for ci, pw in enumerate(pw_trains)
        ]
        fits = _aggregate_multi_config_fitness(
            rolls, cands, pw_trains,
            nuisance_idxs=nuis_idxs, arch=arch, mix_regimes=mix_regimes,
            objective=obj, config_weights=config_weights,
        )
        order = np.argsort(-fits, kind="mergesort")
        top_idx = int(order[0])
        if float(fits[top_idx]) > best_fitness:
            best_fitness = float(fits[top_idx])
            best_weights = cands[top_idx].copy()

        elite_cands = cands[order[:elite_n]]
        elite_fits = fits[order[:elite_n]]
        new_mean = np.sum(elite_cands * e_weights[:, None], axis=0)
        new_var = np.sum(((elite_cands - new_mean[None, :]) ** 2) * e_weights[:, None], axis=0)
        new_std = np.sqrt(np.maximum(new_var, 0.0))
        blended_std = sigma_smooth * std + (1.0 - sigma_smooth) * new_std
        mean = np.where(active_mask, new_mean, 0.0)
        std = np.where(active_mask, np.maximum(tmr.MIN_STD, blended_std), 0.0)

        curve.append({
            "generation": gen,
            "best_fitness": round(best_fitness, 4),
            "mean_elite_fitness": round(float(np.mean(elite_fits)), 4),
        })
        top_done = float(np.mean(np.concatenate([r["completed"][top_idx] for r in rolls])))
        top_score = float(np.mean(np.concatenate([r["score"][top_idx] for r in rolls])))
        top_laps = float(np.mean(np.concatenate([r["laps"][top_idx] for r in rolls])))
        is_parked = (top_score <= 35.0 + 1e-6 and top_laps <= 1e-9 and top_done <= 1e-9)
        if is_parked:
            parked_streak += 1
        else:
            parked_streak = 0
        fire_collapse_warn = (init_weights is not None and parked_streak >= 2 and not collapse_warned)
        extra_gen = ""
        if verbose or fire_collapse_warn:
            gen_enf_lv, gen_worst_val, gen_worst_lbl = _summarize_training_telemetry(
                rolls, pw_trains, top_idx, mix_regimes=mix_regimes, objective=obj, cfg_tags=cfg_tags,
            )
            extra_gen = _format_telemetry_suffix(
                gen_enf_lv, gen_worst_val, gen_worst_lbl, obj.lv_margin_in, sep=" ",
            )
        if fire_collapse_warn:
            collapse_warned = True
            knob_hint = _active_calibration_hint(obj, pw_trains, mix_regimes=mix_regimes)
            print(
                f"WARNING: [{stage_label}] start-box collapse suspected at gen {gen + 1}/{generations} "
                f"(gen_fit={float(fits[top_idx]):.2f} best_fit={best_fitness:.2f} score={top_score:.1f} "
                f"laps={top_laps:.2f} done=0.0%{extra_gen} "
                f"for {parked_streak} consecutive generations); consider lowering {knob_hint}.",
                file=sys.stderr,
                flush=True,
            )
        if verbose:
            dt_g = max(1e-6, time.monotonic() - t_gen)
            eps_s = (cands.shape[0] * total_train_worlds) / dt_g
            top_t = float(np.mean(np.concatenate([r["finish_s"][top_idx] for r in rolls])))
            print(
                f"[{stage_label}] gen={gen + 1:3d}/{generations} best_fit={best_fitness:8.2f} "
                f"score={top_score:5.1f} done={top_done * 100:5.1f}% t={top_t:5.1f}s{extra_gen} ({eps_s:6.1f} ep/s)",
                flush=True,
            )

    final_weights = [round(float(v), 6) for v in best_weights]
    evs = [
        run_batched_rollout(
            np.array([final_weights], dtype=np.float64), pw,
            max_steps=max_steps, noise_seed=master_seed + 1000 + ci * 97,
            rigid_walls=rigid_walls, arch=arch, hidden_dim=eff_hidden, lv_penalty=obj.lv_penalty,
            track_turn_throttle=(obj.turn_throttle_penalty > 0.0),
        )
        for ci, pw in enumerate(pw_evals)
    ]
    ev_cat = {
        k: np.concatenate([e[k] for e in evs], axis=1)
        for k in ("reward", "score", "laps", "progress_in", "completed", "finish_s", "wall_contacts", "vehicle_contacts")
    }
    eval_summary: dict[str, Any] = {
        "episode_count": int(sum(pw.count for pw in pw_evals)),
        "mean_reward": round(float(np.mean(ev_cat["reward"])), 4),
        "mean_score": round(float(np.mean(ev_cat["score"])), 4),
        "mean_laps": round(float(np.mean(ev_cat["laps"])), 4),
        "mean_progress_in": round(float(np.mean(ev_cat["progress_in"])), 4),
        "completion_rate": round(float(np.mean(ev_cat["completed"])), 4),
        "mean_finish_s": round(float(np.mean(ev_cat["finish_s"])), 3),
        "mean_wall_contacts": round(float(np.mean(ev_cat["wall_contacts"])), 4),
        "mean_vehicle_contacts": round(float(np.mean(ev_cat["vehicle_contacts"])), 4),
    }
    ev_enf_lvs = [
        ev["line_violations"][0, pw.is_enforced_orig_np]
        for ev, pw in zip(evs, pw_evals)
        if np.any(pw.is_enforced_orig_np)
    ]
    if ev_enf_lvs:
        eval_summary["mean_enforced_line_violations"] = round(float(np.mean(np.concatenate(ev_enf_lvs))), 4)
    if mix_regimes or len(pw_evals) > 1 or len(rail_heights) > 1:
        by_reg: dict[str, dict[str, float]] = {}
        multi_cfg = len(pw_evals) > 1
        for ci, (ev, pw) in enumerate(zip(evs, pw_evals)):
            pfx = f"{cfg_tags[ci]}:" if multi_cfg else ""
            for r_i, r_lbl in enumerate(pw.unique_regimes):
                mask = (pw.regime_idx_np == r_i)
                reg_entry: dict[str, float] = {
                    "episode_count": int(np.sum(mask)),
                    "mean_reward": round(float(np.mean(ev["reward"][0, mask])), 4),
                    "mean_score": round(float(np.mean(ev["score"][0, mask])), 4),
                    "mean_laps": round(float(np.mean(ev["laps"][0, mask])), 4),
                    "completion_rate": round(float(np.mean(ev["completed"][0, mask])), 4),
                    "mean_finish_s": round(float(np.mean(ev["finish_s"][0, mask])), 3),
                }
                enf_mask = mask & pw.is_enforced_orig_np
                if np.any(enf_mask):
                    reg_entry["mean_enforced_line_violations"] = round(
                        float(np.mean(ev["line_violations"][0, enf_mask])), 4
                    )
                if obj.turn_throttle_penalty > 0.0 and not bool(np.any(pw.pico2_flag_orig_np[mask])):
                    reg_entry["mean_open_loop_turn_throttle"] = round(
                        float(np.mean(ev["mean_open_loop_turn_throttle"][0, mask])), 4
                    )
                by_reg[f"{pfx}{r_lbl}"] = reg_entry
        eval_summary["by_regime"] = by_reg
    elif obj.turn_throttle_penalty > 0.0 and pw_evals and not bool(np.any(pw_evals[0].pico2_flag_orig_np)):
        eval_summary["mean_open_loop_turn_throttle"] = round(
            float(np.mean(evs[0]["mean_open_loop_turn_throttle"][0])), 4
        )
    return final_weights, curve, eval_summary


def _parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Vectorized PyTorch CUDA / NumPy CPU batched RL curriculum trainer for arena_sim."
    )
    parser.add_argument("--config", required=True, help="Path to input robot-config/1 JSON.")
    parser.add_argument("--also-configs", default=None, help="Optional comma-separated extra robot-config/1 JSON paths to co-train across.")
    parser.add_argument(
        "--also-config-weight",
        type=float,
        default=1.0,
        help=(
            "Optional relative weight in [0.1, 2.0] for secondary --also-configs in the weighted mean objective "
            "(secondary configs remain guarded unweighted in the worst-regime floor under --mix-regimes / --curriculum; "
            "default: 1.0; typical: 0.35-0.45)."
        ),
    )
    parser.add_argument("--out", required=True, help="Path to output rl-policy/1 or rl-policy/2 JSON.")
    parser.add_argument("--world", default=None, help="Target world_id (default: catalog default world).")
    parser.add_argument("--also-worlds", default=None, help="Comma-separated extra world_ids to co-train on.")
    parser.add_argument("--obstacle-preset", default="single_plush", help="world_default | single_plush | guide_4pack.")
    parser.add_argument("--generations", type=int, default=45, help="Total generations (split across stages if --curriculum).")
    parser.add_argument("--population", type=int, default=128, help="Candidate population per generation.")
    parser.add_argument("--elite-frac", type=float, default=0.12, help="Top elite fraction in (0, 0.5].")
    parser.add_argument("--elite-weighting", default="rank", choices=["rank", "uniform"], help="Elite weighting rule.")
    parser.add_argument("--sigma-smooth", type=float, default=0.55, help="Std smoothing factor in [0, 0.95].")
    parser.add_argument("--max-steps", type=int, default=2200, help="Max 20 Hz steps per episode.")
    parser.add_argument("--train-seeds", default="0,1,2,3,4,5", help="Comma-separated train seeds disjoint from 100..119.")
    parser.add_argument("--no-rigid-walls", action="store_true", help="Disable rigid-wall blocking.")
    parser.add_argument("--ego-symmetric", action="store_true", help="Enforce mirror symmetry.")
    parser.add_argument("--bidirectional", action="store_true", help="Co-train on CCW + CW counterpart worlds.")
    parser.add_argument("--no-antithetic", action="store_true", help="Disable antithetic sampling.")
    parser.add_argument("--arch", default="linear", choices=["linear", "mlp"], help="linear (rl-policy/1) or mlp (rl-policy/2).")
    parser.add_argument("--hidden-dim", type=int, default=6, help="Hidden width H for --arch mlp.")
    parser.add_argument("--sensed-mode", action="store_true", help="Enable zero-oracle EKF + VehicleMap.")
    parser.add_argument("--pico2-loop", action="store_true", help="Enable 200 Hz DriveShaper + quantized PI loop.")
    parser.add_argument("--g02-tolerance-in", type=float, default=0.0, help="G02 tolerance perturbation [0, 2] in.")
    parser.add_argument("--pit-rail-height-mm", type=float, default=tmr.DEFAULT_PIT_RAIL_HEIGHT_MM, help="Pit rail height [0, 25] mm.")
    parser.add_argument("--mix-bare-floor", action="store_true", help="Co-train primary pit rail height alongside 0 mm bare floor.")
    parser.add_argument("--mix-regimes", action="store_true", help="Co-train nominal + pico2 + G02 regimes simultaneously.")
    parser.add_argument("--curriculum", action="store_true", help="Run 3-stage warm-started curriculum.")
    parser.add_argument("--init-policy", default=None, help="Optional existing policy JSON to warm-start.")
    parser.add_argument("--init-std", type=float, default=None, help="Optional initial std in (0, 2].")
    tmr.add_objective_cli_args(parser)
    parser.add_argument("--backend", default="auto", choices=["auto", "torch", "numpy"], help="Array backend.")
    parser.add_argument("--device", default="auto", help="PyTorch device (auto, cuda, cpu).")
    parser.add_argument("--dtype", default="float32", choices=["float32", "float64"], help="Array precision.")
    parser.add_argument("--seed", type=int, default=20261215, help="Deterministic master seed.")
    parser.add_argument("--catalog", default=str(tmr.DEFAULT_CATALOG_PATH), help="Path to arena-catalog.json.")
    parser.add_argument("--quiet", action="store_true", help="Suppress per-generation progress logs.")
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    try:
        args = _parse_args(argv)
        if args.generations <= 0:
            raise tmr.ValidationError(f"--generations must be > 0 (got {args.generations})")
        if args.population <= 1:
            raise tmr.ValidationError(f"--population must be >= 2 (got {args.population})")
        if args.max_steps <= 0:
            raise tmr.ValidationError(f"--max-steps must be > 0 (got {args.max_steps})")
        if not (0.0 < float(args.elite_frac) <= 0.5):
            raise tmr.ValidationError(f"--elite-frac must be in (0, 0.5] (got {args.elite_frac})")
        if not (0.0 <= float(args.sigma_smooth) <= 0.95):
            raise tmr.ValidationError(f"--sigma-smooth must be in [0, 0.95] (got {args.sigma_smooth})")
        if not tmr._is_finite_number(args.also_config_weight) or not (0.1 <= float(args.also_config_weight) <= 2.0):
            raise tmr.ValidationError(
                f"--also-config-weight must be in [0.1, 2.0] (got {args.also_config_weight})"
            )
        also_config_weight = float(args.also_config_weight)
        objective = tmr.parse_objective_config(args)

        obstacle_preset = str(args.obstacle_preset).strip().lower()
        if obstacle_preset not in tmr.VALID_OBSTACLE_PRESETS:
            raise tmr.ValidationError(f"Unknown --obstacle-preset {args.obstacle_preset!r}")

        parsed_seeds: list[int] = []
        for tok in str(args.train_seeds).split(","):
            tok = tok.strip()
            if not tok:
                continue
            sv = int(tok)
            if sv in tmr.EVAL_SEEDS or (100 <= sv <= 119):
                raise tmr.ValidationError(f"Training seed {sv} overlaps reserved evaluation split 100..119")
            if sv not in parsed_seeds:
                parsed_seeds.append(sv)
        if not parsed_seeds:
            raise tmr.ValidationError("--train-seeds must contain at least one seed")
        train_seeds = tuple(parsed_seeds)

        catalog, catalog_sha256 = tmr.load_catalog(pathlib.Path(args.catalog))
        worlds = catalog.get("worlds", {})
        world_id = args.world or str(catalog.get("provenance", {}).get("default_world", ""))
        if world_id not in worlds:
            raise tmr.ValidationError(f"Unknown world_id {world_id!r}")
        extra_world_ids: list[str] = []
        if args.also_worlds:
            for tok in str(args.also_worlds).split(","):
                wt = tok.strip()
                if wt:
                    if wt not in worlds:
                        raise tmr.ValidationError(f"Unknown --also-worlds id {wt!r}")
                    if wt != world_id and wt not in extra_world_ids:
                        extra_world_ids.append(wt)
        if args.bidirectional:
            cp = tmr._counterpart_world_id(worlds, world_id)
            if cp and cp != world_id and cp not in extra_world_ids:
                extra_world_ids.append(cp)
        all_world_ids = (world_id,) + tuple(extra_world_ids)

        robot_cfg, robot_config_sha256 = tmr.load_and_validate_robot_config(
            pathlib.Path(args.config), catalog, catalog_sha256
        )
        extra_robot_cfgs_list: list[dict[str, Any]] = []
        extra_chassis_ids: list[str] = []
        if args.also_configs:
            for raw_cp in str(args.also_configs).split(","):
                cp_tok = raw_cp.strip()
                if not cp_tok:
                    continue
                ecfg, _ = tmr.load_and_validate_robot_config(
                    pathlib.Path(cp_tok), catalog, catalog_sha256
                )
                extra_robot_cfgs_list.append(ecfg)
                extra_chassis_ids.append(str(ecfg.get("chassis_id", "custom")))
        extra_robot_cfgs = tuple(extra_robot_cfgs_list)
        mix_bare_floor = bool(args.mix_bare_floor)

        arch = str(args.arch).strip().lower()
        hidden_dim = int(args.hidden_dim) if arch == "mlp" else 0
        if arch == "mlp" and not (tmr.MLP_HIDDEN_MIN <= hidden_dim <= tmr.MLP_HIDDEN_MAX):
            raise tmr.ValidationError(f"--hidden-dim must be in [{tmr.MLP_HIDDEN_MIN}, {tmr.MLP_HIDDEN_MAX}]")
        if not (0.0 <= float(args.g02_tolerance_in) <= tmr.G02_TOLERANCE_MAX_IN):
            raise tmr.ValidationError(f"--g02-tolerance-in out of [0, {tmr.G02_TOLERANCE_MAX_IN}]")
        if not (0.0 <= float(args.pit_rail_height_mm) <= tmr.PIT_RAIL_HEIGHT_MAX_MM):
            raise tmr.ValidationError(f"--pit-rail-height-mm out of [0, {tmr.PIT_RAIL_HEIGHT_MAX_MM}]")

        init_std: float | None = None
        if args.init_std is not None:
            if not (0.0 < float(args.init_std) <= 2.0):
                raise tmr.ValidationError(f"--init-std must be in (0, 2] (got {args.init_std})")
            init_std = float(args.init_std)

        init_weights: list[float] | None = None
        init_sha: str | None = None
        init_pid: str | None = None
        if args.init_policy is not None:
            _, pri_idxs, _ = tmr._policy_weight_groups(arch, hidden_dim, bool(args.ego_symmetric))
            init_weights, init_sha, init_pid = tmr.load_init_policy_weights(
                pathlib.Path(args.init_policy),
                arch=arch,
                hidden_dim=hidden_dim,
                ego_symmetric=bool(args.ego_symmetric),
                primary_weight_idxs=pri_idxs,
            )

        g02_tol = float(args.g02_tolerance_in)
        pit_rail = float(args.pit_rail_height_mm)
        mix_regimes = bool(args.mix_regimes)
        curriculum = bool(args.curriculum)
        sensed_mode = bool(args.sensed_mode) or mix_regimes or curriculum
        pico2_loop = bool(args.pico2_loop) or mix_regimes or curriculum
        if curriculum and g02_tol <= 0.0:
            g02_tol = 1.0
        has_enforced_world = any(
            str(worlds[wid].get("lane_rule", "advisory")) == "enforced" for wid in all_world_ids
        )
        has_advisory_world = any(
            str(worlds[wid].get("lane_rule", "advisory")) != "enforced" for wid in all_world_ids
        )

        backend_name, torch_mod, device = _select_backend(args.backend, args.device)
        tmr.warn_inactive_objective_flags(
            objective,
            mix_regimes=mix_regimes,
            curriculum=curriculum,
            pico2_loop=pico2_loop,
            g02_tolerance_in=g02_tol,
            has_enforced_world=has_enforced_world,
            has_advisory_world=has_advisory_world,
        )
        if abs(also_config_weight - 1.0) > 1e-9 and not extra_robot_cfgs:
            print(
                "WARNING: --also-config-weight has no effect without --also-configs.",
                file=sys.stderr,
                flush=True,
            )
        xp = _ArrayOps(backend_name, torch_mod, device, dtype_name=args.dtype)
        dev_str = str(device)
        if not args.quiet:
            preview_sched = tmr.build_weighted_regime_schedule(
                sensed_mode, pico2_loop, g02_tol, mix_regimes or curriculum,
                include_open_loop_g02=objective.include_open_loop_g02,
            )
            regimes_str = ",".join(spec.label for spec in preview_sched)
            active_tokens = [f"configs={1 + len(extra_robot_cfgs)}"]
            if has_enforced_world:
                active_tokens.append(f"lv_penalty={objective.lv_penalty}")
                if objective.lv_margin_in > 0.0:
                    active_tokens.append(f"lv_margin_in={objective.lv_margin_in}")
                if has_advisory_world and objective.enforced_world_weight > 1.0:
                    active_tokens.append(f"enforced_world_weight={objective.enforced_world_weight}")
            if extra_robot_cfgs and abs(also_config_weight - 1.0) > 1e-9:
                active_tokens.append(f"also_config_weight={also_config_weight}")
            if mix_regimes or curriculum:
                active_tokens.append(f"worst_regime_weight={objective.worst_regime_weight}")
                if abs(float(objective.speed_bonus_scale) - tmr.TrainingObjectiveConfig().speed_bonus_scale) > 1e-9:
                    active_tokens.append(f"speed_bonus_scale={objective.speed_bonus_scale}")
            if objective.turn_throttle_penalty > 0.0 and (mix_regimes or curriculum or not pico2_loop):
                active_tokens.append(f"turn_throttle_penalty={objective.turn_throttle_penalty}")
            print(
                f"BACKEND: {backend_name} device={dev_str} dtype={args.dtype} "
                f"arch={arch}{f'-{hidden_dim}' if arch == 'mlp' else ''} pop={args.population} "
                f"gens={args.generations} compile={int(xp.use_compile)} regimes={regimes_str} "
                + " ".join(active_tokens),
                flush=True,
            )

        curriculum_stages: list[dict[str, Any]] | None = None
        if curriculum:
            g_tot = int(args.generations)
            if g_tot >= 3:
                g1 = max(1, int(round(g_tot * 0.25)))
                g2 = max(1, int(round(g_tot * 0.35)))
                g3 = max(1, g_tot - g1 - g2)
                stages = [
                    ("stage1_sensed_nominal", g1, False, 0.0, False, init_std),
                    ("stage2_nom_pico2_mix", g2, True, 0.0, True, 0.35 if init_std is None else min(0.45, init_std)),
                    ("stage3_full_g02_mix", g3, True, g02_tol, True, 0.25 if init_std is None else min(0.30, init_std)),
                ]
            elif g_tot == 2:
                stages = [
                    ("stage1_sensed_nominal", 1, False, 0.0, False, init_std),
                    ("stage3_full_g02_mix", 1, True, g02_tol, True, 0.30 if init_std is None else min(0.35, init_std)),
                ]
            else:
                stages = [("stage3_full_g02_mix", 1, True, g02_tol, True, init_std)]

            cur_w = init_weights
            curve: list[dict[str, float]] = []
            curriculum_stages = []
            eval_summary: dict[str, Any] = {}
            gen_off = 0
            for s_i, (s_name, s_g, s_p2, s_g02, s_mix, s_std) in enumerate(stages):
                w_out, s_curve, s_eval = train_batched_stage(
                    catalog, all_world_ids, robot_cfg, xp,
                    generations=s_g, population=args.population,
                    master_seed=args.seed + s_i * 4099,
                    obstacle_preset=obstacle_preset, max_steps=args.max_steps,
                    rigid_walls=not bool(args.no_rigid_walls),
                    train_seeds=train_seeds, ego_symmetric=bool(args.ego_symmetric),
                    antithetic=not bool(args.no_antithetic),
                    arch=arch, hidden_dim=hidden_dim,
                    sensed_mode=True, pico2_loop=s_p2, g02_tolerance_in=s_g02,
                    pit_rail_height_mm=pit_rail, mix_regimes=s_mix,
                    init_weights=cur_w, init_std=s_std,
                    elite_frac=float(args.elite_frac),
                    elite_weighting=str(args.elite_weighting),
                    sigma_smooth=float(args.sigma_smooth),
                    objective=objective,
                    extra_robot_cfgs=extra_robot_cfgs,
                    also_config_weight=also_config_weight,
                    mix_bare_floor=mix_bare_floor,
                    stage_label=s_name, verbose=not bool(args.quiet),
                )
                for pt in s_curve:
                    curve.append({
                        "generation": gen_off + int(pt["generation"]),
                        "best_fitness": float(pt["best_fitness"]),
                        "mean_elite_fitness": float(pt["mean_elite_fitness"]),
                    })
                gen_off += len(s_curve)
                cur_w = w_out
                eval_summary = s_eval
                curriculum_stages.append({
                    "stage": s_name,
                    "generations": s_g,
                    "pico2_loop": s_p2,
                    "g02_tolerance_in": round(s_g02, 4),
                    "mix_regimes": s_mix,
                    "eval_mean_reward": s_eval["mean_reward"],
                    "eval_mean_score": s_eval["mean_score"],
                    "eval_completion_rate": s_eval["completion_rate"],
                })
            assert cur_w is not None
            weights = cur_w
        else:
            weights, curve, eval_summary = train_batched_stage(
                catalog, all_world_ids, robot_cfg, xp,
                generations=args.generations, population=args.population,
                master_seed=args.seed, obstacle_preset=obstacle_preset,
                max_steps=args.max_steps, rigid_walls=not bool(args.no_rigid_walls),
                train_seeds=train_seeds, ego_symmetric=bool(args.ego_symmetric),
                antithetic=not bool(args.no_antithetic),
                arch=arch, hidden_dim=hidden_dim,
                sensed_mode=sensed_mode, pico2_loop=pico2_loop,
                g02_tolerance_in=g02_tol, pit_rail_height_mm=pit_rail,
                mix_regimes=mix_regimes, init_weights=init_weights, init_std=init_std,
                elite_frac=float(args.elite_frac),
                elite_weighting=str(args.elite_weighting),
                sigma_smooth=float(args.sigma_smooth),
                objective=objective,
                extra_robot_cfgs=extra_robot_cfgs,
                also_config_weight=also_config_weight,
                mix_bare_floor=mix_bare_floor,
                stage_label="batched_cem", verbose=not bool(args.quiet),
            )

        preset_tag = f"_{obstacle_preset}" if obstacle_preset != "world_default" else ""
        dir_tag = "_bidir" if extra_world_ids else ""
        sym_tag = "_sym" if args.ego_symmetric else ""
        arch_tag = f"_mlp{hidden_dim}" if arch == "mlp" else ""
        sense_tag = "_sensed" if sensed_mode else ""
        pico_tag = "_pico2" if pico2_loop else ""
        g02_tag = f"_g02_{int(round(g02_tol * 100)):03d}" if g02_tol > 0.0 else ""
        curr_tag = "_curr" if curriculum else ("_mix" if mix_regimes else "")
        policy_id = f"colab_cem_{robot_cfg['chassis_id']}_{robot_cfg['motor_id']}{preset_tag}{dir_tag}{sym_tag}{arch_tag}{sense_tag}{pico_tag}{g02_tag}{curr_tag}_{robot_config_sha256[:8]}"
        active_wc = (
            (hidden_dim * 7 + hidden_dim + 2 * hidden_dim + 1 if args.ego_symmetric else len(weights))
            if arch == "mlp"
            else (8 if args.ego_symmetric else len(weights))
        )
        sim_backend_tag = (
            f"pytorch_{dev_str}_batched_domain_randomized"
            if backend_name == "torch"
            else "numpy_cpu_batched_domain_randomized"
        )
        payload: dict[str, Any] = {
            "schema": tmr.RL_POLICY_V2_SCHEMA if arch == "mlp" else tmr.RL_POLICY_SCHEMA,
            "policy_id": policy_id,
            "label": (
                f"Colab Batched CEM ({robot_cfg['chassis_id']}, {robot_cfg['motor_id']}, {obstacle_preset}"
                + (", CCW+CW" if extra_world_ids else "")
                + (", ego-sym" if args.ego_symmetric else "")
                + (f", MLP-{hidden_dim}" if arch == "mlp" else "")
                + (", sensed" if sensed_mode else "")
                + (", pico2" if pico2_loop else "")
                + (f", G02+/-{g02_tol:.2f}in" if g02_tol > 0.0 else "")
                + (", curriculum" if curriculum else (", mix-regimes" if mix_regimes else ""))
                + ")"
            ),
            "world_id": world_id,
            "training_world_id": world_id,
            "training_world_ids": list(all_world_ids),
            "ego_symmetric": bool(args.ego_symmetric),
            "antithetic": not bool(args.no_antithetic),
            "bidirectional": len(all_world_ids) >= 2,
            "sensed_mode": sensed_mode,
            "pico2_loop": pico2_loop,
            "mix_regimes": mix_regimes or curriculum,
            "curriculum": curriculum,
            "g02_tolerance_in": round(g02_tol, 4),
            "pit_rail_height_mm": round(pit_rail, 3),
            "obstacle_preset": obstacle_preset,
            "rigid_walls": not bool(args.no_rigid_walls),
            "max_steps": int(args.max_steps),
            "obs_len": tmr.OBS_LEN,
            "weight_count": len(weights),
            "active_weight_count": active_wc,
            "weights": weights,
            "robot_config_sha256": robot_config_sha256,
            "catalog_sha256": catalog_sha256,
            "master_seed": int(args.seed),
            "generations": int(args.generations),
            "population": int(args.population),
            "train_seeds": list(train_seeds),
            "eval_seeds": list(tmr.EVAL_SEEDS),
            "domain_randomization": {
                "traction_mu_pct": tmr.TRACTION_MU_PCT,
                "traction_mu_range": [0.8, 1.2],
                "motor_torque_pct": tmr.MOTOR_TORQUE_PCT,
                "motor_torque_range": [0.85, 1.15],
                "mass_pct": tmr.MASS_PCT,
                "mass_range": [0.9, 1.1],
                "obstacle_yaw_jitter_rad": tmr.OBSTACLE_YAW_JITTER_RAD,
                "tof_noise_in": tmr.TOF_NOISE_IN,
                "tof_dropout": tmr.TOF_DROPOUT,
                "gyro_noise_rad_s": tmr.GYRO_NOISE_RAD_S,
                "gyro_bias_sd_rad_s": tmr.GYRO_BIAS_SD_RAD_S,
                "sensed_mode": sensed_mode,
                "pico2_loop": pico2_loop,
                "g02_tolerance_in": round(g02_tol, 4),
                "pit_rail_height_mm": round(pit_rail, 3),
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
                "training_method": f"antithetic {args.elite_weighting}-weighted CEM",
                "sim_backend": sim_backend_tag,
            },
        }
        if arch == "mlp":
            payload["arch"] = "mlp"
            payload["hidden_dim"] = hidden_dim
        if init_sha is not None:
            payload["init_policy_sha256"] = init_sha
            payload["init_policy_id"] = init_pid
        if curriculum_stages is not None:
            payload["curriculum_stages"] = curriculum_stages
        if extra_chassis_ids:
            payload["extra_chassis_ids"] = extra_chassis_ids
            if abs(also_config_weight - 1.0) > 1e-9:
                payload["also_config_weight"] = round(also_config_weight, 4)
        if mix_bare_floor:
            payload["mix_bare_floor"] = True
        tmr.apply_objective_metadata(
            payload,
            objective,
            mix_regimes=mix_regimes,
            curriculum=curriculum,
            pico2_loop=pico2_loop,
            g02_tolerance_in=g02_tol,
            has_enforced_world=has_enforced_world,
            has_advisory_world=has_advisory_world,
        )

        tmr.validate_policy_payload(payload)
        out_text = json.dumps(payload, indent=2, sort_keys=True, ensure_ascii=True) + "\n"
        tmr._assert_no_forbidden_tokens(out_text, "policy JSON")
        out_path = pathlib.Path(args.out)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(out_text, encoding="utf-8")
        enf_lv_tok = (
            f" enf_lv={eval_summary['mean_enforced_line_violations']}"
            if "mean_enforced_line_violations" in eval_summary
            else ""
        )
        print(
            f"TRAINED: policy_id={policy_id} backend={sim_backend_tag} "
            f"mean_eval_reward={eval_summary['mean_reward']} mean_eval_score={eval_summary['mean_score']} "
            f"completion={eval_summary['completion_rate']}{enf_lv_tok}",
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
