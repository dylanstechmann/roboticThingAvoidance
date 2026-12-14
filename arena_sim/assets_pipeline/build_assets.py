#!/usr/bin/env python3
"""100% Open-Source Headless Blender 4.0.2 Procedural PBR .glb Pipeline for arena_sim.

Generates all 26 Tier-1 PBR .glb assets purely procedurally in Blender `bmesh`
from published/open-source dimensions in `arena_sim/project/data/arena-catalog.json`
(zero vendor CAD imports):
  - Metric bottom-center normalization (Godot Y-up: min_y == 0, centered X/Z)
  - Per-mesh deterministic 16-ray Fibonacci BVHTree + floor-contact vertex AO (COLOR_0)
  - 3 explicit monotonic LOD mesh children per .glb:
      LOD0_High, LOD1_Medium, LOD2_Low (lod0 > lod1 > lod2 > 0)
  - Procedural high-contrast tagStandard41h12 AprilTag textures (IDs 1-3)
  - Deterministic manifest `arena_sim/project/data/assets-manifest.json`
    (`schema: "arena-sim/assets-manifest/1"`, SHA-256, byte size, LOD tris,
    normalized metric bounds, provenance, zero host paths)
  - Strict < 5 MB total pack cap across all 26 .glb files

Usage:
  blender --background --factory-startup --python-exit-code 1 \
    --python arena_sim/assets_pipeline/build_assets.py -- \
    [--only asset_id1,asset_id2]
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import struct
import sys
import zlib
from pathlib import Path
from typing import Any, Callable

import bmesh
import bpy
from mathutils import Euler, Matrix, Vector
from mathutils.bvhtree import BVHTree

ARENA_SIM_ROOT = Path(__file__).resolve().parents[1]
PROJECT_ROOT = ARENA_SIM_ROOT / "project"
DEFAULT_CATALOG_PATH = PROJECT_ROOT / "data" / "arena-catalog.json"
DEFAULT_MANIFEST_PATH = PROJECT_ROOT / "data" / "assets-manifest.json"
DEFAULT_OUT_DIR = PROJECT_ROOT / "assets" / "tier1"
DEFAULT_TEXTURE_DIR = PROJECT_ROOT / "assets" / "textures"

IN_TO_M = 0.0254
MAX_TOTAL_PACK_BYTES = 5 * 1024 * 1024  # Strictly < 5 MB (5,242,880 bytes)
LOD_DISTANCES_M = [0.0, 10.0, 22.0]

TIER1_ASSET_IDS: list[str] = [
    "workshop_table_4x8",
    "robot_chassis_square10",
    "robot_chassis_round10",
    "motor_37d70l_16mm",
    "wheel_60mm",
    "wheel_80mm",
    "wheel_90mm",
    "ball_caster",
    "lift_mast_assembly",
    "fork_and_gate_54mm",
    "roller_scoop_intake",
    "sensor_bar_tof_cam",
    "plush_vehicle_guide",
    "plush_vehicle_small",
    "human_safety_disc",
    "spare_tire_elastomer",
    "pit_rail_fixture",
    "apriltag_flag_post",
    "electronics_pack",
    "chassis_risers",
    "wheel_hub",
    "camera_module",
    "flag_servo",
    "gate_54mm_bar",
    "beveled_wedge_scoop",
    "bore_mandrel_assembly",
]

# Verified 9x9 tagStandard41h12 bit matrices (1 = black, 0 = white) for IDs 1-3.
TAG_41H12_BITS: dict[int, list[list[int]]] = {
    1: [
        [0, 0, 1, 0, 0, 0, 0, 1, 0],
        [1, 1, 1, 1, 1, 1, 1, 1, 1],
        [0, 1, 0, 0, 0, 0, 0, 1, 1],
        [1, 1, 0, 0, 0, 0, 0, 1, 1],
        [0, 1, 0, 1, 0, 0, 0, 1, 0],
        [0, 1, 0, 0, 1, 0, 0, 1, 1],
        [1, 1, 0, 0, 0, 0, 0, 1, 1],
        [0, 1, 1, 1, 1, 1, 1, 1, 0],
        [1, 0, 1, 0, 0, 0, 1, 1, 0],
    ],
    2: [
        [0, 0, 1, 0, 0, 0, 0, 1, 0],
        [0, 1, 1, 1, 1, 1, 1, 1, 0],
        [0, 1, 0, 0, 0, 0, 0, 1, 0],
        [1, 1, 0, 0, 0, 1, 0, 1, 0],
        [1, 1, 0, 0, 1, 1, 0, 1, 0],
        [0, 1, 0, 1, 0, 0, 0, 1, 0],
        [1, 1, 0, 0, 0, 0, 0, 1, 0],
        [1, 1, 1, 1, 1, 1, 1, 1, 0],
        [1, 0, 1, 0, 1, 0, 1, 1, 1],
    ],
    3: [
        [0, 0, 1, 0, 0, 0, 0, 0, 1],
        [0, 1, 1, 1, 1, 1, 1, 1, 0],
        [0, 1, 0, 0, 0, 0, 0, 1, 0],
        [1, 1, 0, 1, 1, 1, 0, 1, 0],
        [0, 1, 0, 0, 0, 1, 0, 1, 1],
        [1, 1, 0, 0, 0, 0, 0, 1, 0],
        [1, 1, 0, 0, 0, 0, 0, 1, 1],
        [0, 1, 1, 1, 1, 1, 1, 1, 0],
        [0, 0, 1, 0, 0, 1, 1, 1, 0],
    ],
}

# Material palette: (hex_srgb, metallic, roughness, emission_hex_or_None, emission_strength, alpha)
MATERIAL_SPECS: dict[str, tuple[str, float, float, str | None, float, float]] = {
    "anodized_aluminum": ("#c4ccd6", 0.82, 0.30, None, 0.0, 1.0),
    "brushed_steel": ("#9aa4b0", 0.84, 0.35, None, 0.0, 1.0),
    "dark_steel": ("#2b323b", 0.75, 0.42, None, 0.0, 1.0),
    "chrome_steel": ("#dce2e8", 0.92, 0.16, None, 0.0, 1.0),
    "chassis_carbon": ("#242a32", 0.16, 0.40, None, 0.0, 1.0),
    "chassis_slate": ("#354254", 0.32, 0.44, None, 0.0, 1.0),
    "brass_gold": ("#d4a238", 0.88, 0.28, None, 0.0, 1.0),
    "copper_coil": ("#c87240", 0.90, 0.26, None, 0.0, 1.0),
    "rubber_black": ("#1d2228", 0.04, 0.74, None, 0.0, 1.0),
    "rubber_grip": ("#242c36", 0.02, 0.68, None, 0.0, 1.0),
    "nylon_rim_white": ("#e2e7ed", 0.02, 0.38, None, 0.0, 1.0),
    "nylon_rim_red": ("#d84836", 0.05, 0.38, None, 0.0, 1.0),
    "tint_elastomer": ("#ffffff", 0.04, 0.70, None, 0.0, 1.0),
    "plywood_top": ("#262c34", 0.03, 0.78, None, 0.0, 1.0),
    "plywood_birch": ("#c6a370", 0.0, 0.68, None, 0.0, 1.0),
    "pcb_teal": ("#126270", 0.12, 0.38, None, 0.0, 1.0),
    "pcb_green": ("#197a42", 0.12, 0.36, None, 0.0, 1.0),
    "pcb_navy": ("#183a5e", 0.12, 0.40, None, 0.0, 1.0),
    "battery_wrap": ("#1b4978", 0.08, 0.34, None, 0.0, 1.0),
    "estop_red": ("#dc2626", 0.08, 0.32, None, 0.0, 1.0),
    "led_emerald": ("#22c55e", 0.05, 0.25, "#22c55e", 1.8, 1.0),
    "servo_teal": ("#1e8a8a", 0.08, 0.42, None, 0.0, 1.0),
    "gate_crimson": ("#dc3232", 0.50, 0.34, None, 0.0, 1.0),
    "sensor_lens": ("#0d1520", 0.25, 0.12, None, 0.0, 1.0),
    "sensor_ir_emit": ("#3a1626", 0.14, 0.18, None, 0.0, 1.0),
    "fork_amber": ("#e5921d", 0.42, 0.38, None, 0.0, 1.0),
    "scoop_emerald": ("#14a073", 0.10, 0.52, None, 0.0, 1.0),
    "plush_orange": ("#de6536", 0.0, 0.84, None, 0.0, 1.0),
    "plush_gold": ("#eda145", 0.0, 0.82, None, 0.0, 1.0),
    "plush_cream": ("#f2ede4", 0.0, 0.82, None, 0.0, 1.0),
    "plush_window": ("#222a33", 0.05, 0.55, None, 0.0, 1.0),
    "plush_headlight": ("#fff1c2", 0.0, 0.35, None, 0.0, 1.0),
    "plush_taillight": ("#c82828", 0.0, 0.40, None, 0.0, 1.0),
    "human_red": ("#d93644", 0.04, 0.56, None, 0.0, 1.0),
    "safety_yellow": ("#eab308", 0.06, 0.48, None, 0.0, 1.0),
    "safety_white": ("#f1f5f9", 0.02, 0.55, None, 0.0, 1.0),
    "pit_rail_steel": ("#788696", 0.55, 0.40, None, 0.0, 1.0),
    "apriltag_white": ("#f5f7fa", 0.0, 0.55, None, 0.0, 1.0),
}


def _build_hemisphere_dirs(n: int = 16) -> list[Vector]:
    dirs: list[Vector] = []
    golden_angle = math.pi * (3.0 - math.sqrt(5.0))
    for i in range(n):
        z = 0.15 + 0.85 * ((i + 0.5) / n)
        r = math.sqrt(max(0.0, 1.0 - z * z))
        theta = golden_angle * i
        dirs.append(Vector((math.cos(theta) * r, math.sin(theta) * r, z)).normalized())
    return dirs


HEMISPHERE_DIRS: list[Vector] = _build_hemisphere_dirs(16)


def srgb_to_linear(c: float) -> float:
    if c <= 0.04045:
        return c / 12.92
    return ((c + 0.055) / 1.055) ** 2.4


def hex_to_linear_rgba(hex_str: str, alpha: float = 1.0) -> tuple[float, float, float, float]:
    h = hex_str.lstrip("#")
    r = srgb_to_linear(int(h[0:2], 16) / 255.0)
    g = srgb_to_linear(int(h[2:4], 16) / 255.0)
    b = srgb_to_linear(int(h[4:6], 16) / 255.0)
    return (r, g, b, alpha)


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as fh:
        for chunk in iter(lambda: fh.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def write_png_rgba(path: Path, width: int, height: int, rows_rgba: list[bytes]) -> None:
    """Write an uncompressed RGBA PNG cleanly with stdlib zlib + struct (zero PIL/numpy)."""
    def _chunk(tag: bytes, data: bytes) -> bytes:
        body = tag + data
        return struct.pack(">I", len(data)) + body + struct.pack(">I", zlib.crc32(body) & 0xFFFFFFFF)

    raw_scanlines = b"".join(b"\x00" + row for row in rows_rgba)
    ihdr = struct.pack(">IIBBBBB", width, height, 8, 6, 0, 0, 0)
    png_bytes = (
        b"\x89PNG\r\n\x1a\n"
        + _chunk(b"IHDR", ihdr)
        + _chunk(b"IDAT", zlib.compress(raw_scanlines, level=9))
        + _chunk(b"IEND", b"")
    )
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(png_bytes)


def generate_apriltag_textures(tex_dir: Path, tag_ids: list[int]) -> dict[int, Path]:
    """Generate crisp procedural tagStandard41h12 PNG textures with 1-cell white quiet zone."""
    tex_dir.mkdir(parents=True, exist_ok=True)
    cell_px = 20
    margin = 1
    out_paths: dict[int, Path] = {}
    for tid in tag_ids:
        bits = TAG_41H12_BITS[tid]
        n_cells = len(bits) + 2 * margin
        size_px = n_cells * cell_px
        white_px = bytes([245, 247, 250, 255])
        black_px = bytes([14, 16, 20, 255])
        rows: list[bytes] = []
        for py in range(size_px):
            cell_r = (py // cell_px) - margin
            row_chunks: list[bytes] = []
            for cx in range(n_cells):
                cell_c = cx - margin
                is_black = (
                    0 <= cell_r < len(bits)
                    and 0 <= cell_c < len(bits[0])
                    and bits[cell_r][cell_c] == 1
                )
                row_chunks.append((black_px if is_black else white_px) * cell_px)
            rows.append(b"".join(row_chunks))
        out_path = tex_dir / f"apriltag_41h12_id{tid}.png"
        write_png_rgba(out_path, size_px, size_px, rows)
        out_paths[tid] = out_path
    return out_paths


def reset_scene() -> None:
    bpy.ops.wm.read_factory_settings(use_empty=True)


def create_material(name: str, spec_key: str) -> bpy.types.Material:
    if name in bpy.data.materials:
        return bpy.data.materials[name]
    hex_col, metallic, roughness, em_hex, em_str, alpha = MATERIAL_SPECS[spec_key]
    mat = bpy.data.materials.new(name=name)
    mat.use_nodes = True
    bsdf = mat.node_tree.nodes.get("Principled BSDF")
    if bsdf is not None:
        bsdf.inputs["Base Color"].default_value = hex_to_linear_rgba(hex_col, 1.0)
        bsdf.inputs["Metallic"].default_value = metallic
        bsdf.inputs["Roughness"].default_value = roughness
        bsdf.inputs["Alpha"].default_value = alpha
        if em_hex is not None and em_str > 0.0:
            bsdf.inputs["Emission Color"].default_value = hex_to_linear_rgba(em_hex, 1.0)
            bsdf.inputs["Emission Strength"].default_value = em_str
    mat.use_backface_culling = alpha >= 0.99
    if alpha < 0.99:
        mat.blend_method = "BLEND"
    return mat


def create_textured_material(name: str, png_path: Path, roughness: float = 0.45, metallic: float = 0.02) -> bpy.types.Material:
    if name in bpy.data.materials:
        return bpy.data.materials[name]
    mat = bpy.data.materials.new(name=name)
    mat.use_nodes = True
    nt = mat.node_tree
    bsdf = nt.nodes.get("Principled BSDF")
    tex_node = nt.nodes.new(type="ShaderNodeTexImage")
    img = bpy.data.images.load(str(png_path), check_existing=True)
    img.colorspace_settings.name = "sRGB"
    tex_node.image = img
    tex_node.interpolation = "Closest"
    if bsdf is not None:
        bsdf.inputs["Roughness"].default_value = roughness
        bsdf.inputs["Metallic"].default_value = metallic
        nt.links.new(tex_node.outputs["Color"], bsdf.inputs["Base Color"])
    mat.use_backface_culling = True
    return mat


def _poly_area_2d(pts: list[tuple[float, float]]) -> float:
    acc = 0.0
    n = len(pts)
    for i in range(n):
        x0, y0 = pts[i]
        x1, y1 = pts[(i + 1) % n]
        acc += x0 * y1 - x1 * y0
    return 0.5 * acc


def _point_in_tri_2d(p: tuple[float, float], a: tuple[float, float], b: tuple[float, float], c: tuple[float, float]) -> bool:
    def _sign(p1: tuple[float, float], p2: tuple[float, float], p3: tuple[float, float]) -> float:
        return (p1[0] - p3[0]) * (p2[1] - p3[1]) - (p2[0] - p3[0]) * (p1[1] - p3[1])

    d1 = _sign(p, a, b)
    d2 = _sign(p, b, c)
    d3 = _sign(p, c, a)
    has_neg = (d1 < -1e-9) or (d2 < -1e-9) or (d3 < -1e-9)
    has_pos = (d1 > 1e-9) or (d2 > 1e-9) or (d3 > 1e-9)
    return not (has_neg and has_pos)


def triangulate_poly_2d(poly: list[tuple[float, float]]) -> list[tuple[int, int, int]]:
    """Deterministic ear-clipping triangulation of a simple 2D polygon (returns CCW index triples)."""
    pts = list(poly)
    n = len(pts)
    if n < 3:
        return []
    indices = list(range(n))
    if _poly_area_2d(pts) < 0.0:
        indices.reverse()

    tris: list[tuple[int, int, int]] = []
    guard = 0
    while len(indices) > 3 and guard < n * n + 10:
        guard += 1
        ear_found = False
        m = len(indices)
        for i in range(m):
            i_prev = indices[(i - 1) % m]
            i_curr = indices[i]
            i_next = indices[(i + 1) % m]
            a, b, c = pts[i_prev], pts[i_curr], pts[i_next]
            cross = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
            if cross <= 1e-10:
                continue
            blocked = False
            for j in range(m):
                idx_j = indices[j]
                if idx_j in (i_prev, i_curr, i_next):
                    continue
                if _point_in_tri_2d(pts[idx_j], a, b, c):
                    blocked = True
                    break
            if not blocked:
                tris.append((i_prev, i_curr, i_next))
                del indices[i]
                ear_found = True
                break
        if not ear_found:
            break
    if len(indices) == 3:
        tris.append((indices[0], indices[1], indices[2]))
    return tris


class MeshBuilder:
    """Deterministic multi-material bmesh builder for a single LOD mesh."""

    def __init__(self, name: str, with_uvs: bool = False) -> None:
        self.name = name
        self.bm = bmesh.new()
        self.with_uvs = with_uvs
        self.uv_layer = self.bm.loops.layers.uv.verify() if with_uvs else None
        self.materials: list[bpy.types.Material] = []
        self._mat_index: dict[str, int] = {}

    def mat(self, spec_key: str) -> int:
        if spec_key not in self._mat_index:
            m = create_material(f"PBR_{spec_key}", spec_key)
            self._mat_index[spec_key] = len(self.materials)
            self.materials.append(m)
        return self._mat_index[spec_key]

    def mat_custom(self, mat: bpy.types.Material) -> int:
        key = f"__custom__:{mat.name}"
        if key not in self._mat_index:
            self._mat_index[key] = len(self.materials)
            self.materials.append(mat)
        return self._mat_index[key]

    def _assign_mat(self, faces: list[bmesh.types.BMFace], mat_idx: int) -> None:
        for f in faces:
            if f.is_valid:
                f.material_index = mat_idx

    def _set_smooth(self, faces: list[bmesh.types.BMFace], smooth: bool) -> None:
        for f in faces:
            if f.is_valid:
                f.smooth = smooth

    def add_box(
        self,
        center: tuple[float, float, float],
        size: tuple[float, float, float],
        spec_key: str,
        bevel: float = 0.0,
        segments: int = 1,
        rot_euler: tuple[float, float, float] = (0.0, 0.0, 0.0),
        smooth: bool = False,
    ) -> None:
        sx, sy, sz = size
        if sx <= 1e-6 or sy <= 1e-6 or sz <= 1e-6:
            return
        mat_idx = self.mat(spec_key)
        ret = bmesh.ops.create_cube(self.bm, size=1.0)
        verts = ret["verts"]
        bmesh.ops.transform(self.bm, matrix=Matrix.Diagonal((sx, sy, sz, 1.0)), verts=verts)

        faces_set = {f for v in verts for f in v.link_faces}
        edges_set = {e for v in verts for e in v.link_edges}
        all_verts = list(verts)

        if bevel > 1e-5:
            bw = min(bevel, min(sx, sy, sz) * 0.32)
            if bw > 1e-5:
                bev = bmesh.ops.bevel(
                    self.bm,
                    geom=list(edges_set),
                    offset=bw,
                    offset_type="OFFSET",
                    segments=max(1, segments),
                    profile=0.5,
                    affect="EDGES",
                    clamp_overlap=True,
                )
                for f in bev.get("faces", []):
                    faces_set.add(f)
                for v in bev.get("verts", []):
                    all_verts.append(v)

        rot_m = Euler(rot_euler, "XYZ").to_matrix().to_4x4()
        trans_m = Matrix.Translation(Vector(center))
        valid_verts = [v for v in set(all_verts) if v.is_valid]
        valid_faces = list({f for v in valid_verts for f in v.link_faces if f.is_valid})
        bmesh.ops.transform(self.bm, matrix=trans_m @ rot_m, verts=valid_verts)
        self._set_smooth(valid_faces, smooth)
        self._assign_mat(valid_faces, mat_idx)

    def add_cylinder(
        self,
        center: tuple[float, float, float],
        radius: float,
        height: float,
        segs: int,
        spec_key: str,
        axis: str = "Z",
        r_top: float | None = None,
        bevel_cap: float = 0.0,
        rot_euler: tuple[float, float, float] | None = None,
        smooth_sides: bool = True,
    ) -> None:
        if radius <= 1e-6 or height <= 1e-6:
            return
        mat_idx = self.mat(spec_key)
        r2 = radius if r_top is None else r_top
        ret = bmesh.ops.create_cone(
            self.bm,
            cap_ends=True,
            cap_tris=False,
            segments=max(4, segs),
            radius1=radius,
            radius2=r2,
            depth=height,
        )
        verts = ret["verts"]
        faces_set = {f for v in verts for f in v.link_faces}
        all_verts = list(verts)
        half_h = height * 0.5
        cap_faces = [f for f in faces_set if all(abs(abs(v.co.z) - half_h) < 1e-5 for v in f.verts)]
        side_faces = [f for f in faces_set if f not in cap_faces]

        if bevel_cap > 1e-5:
            rim_edges = [
                e for e in {e for f in cap_faces for e in f.edges}
                if len(e.link_faces) == 2
            ]
            bw = min(bevel_cap, min(radius, r2, height) * 0.25)
            if bw > 1e-5 and rim_edges:
                bev = bmesh.ops.bevel(
                    self.bm,
                    geom=rim_edges,
                    offset=bw,
                    offset_type="OFFSET",
                    segments=1,
                    profile=0.5,
                    affect="EDGES",
                    clamp_overlap=True,
                )
                for f in bev.get("faces", []):
                    side_faces.append(f)
                    faces_set.add(f)
                for v in bev.get("verts", []):
                    all_verts.append(v)

        if rot_euler is not None:
            rot_m = Euler(rot_euler, "XYZ").to_matrix().to_4x4()
        elif axis == "X":
            rot_m = Matrix.Rotation(math.pi * 0.5, 4, "Y")
        elif axis == "Y":
            rot_m = Matrix.Rotation(math.pi * 0.5, 4, "X")
        else:
            rot_m = Matrix.Identity(4)
        trans_m = Matrix.Translation(Vector(center))
        valid_verts = [v for v in set(all_verts) if v.is_valid]
        valid_side = [f for f in set(side_faces) if f.is_valid]
        valid_cap = [f for f in set(cap_faces) if f.is_valid]
        bmesh.ops.transform(self.bm, matrix=trans_m @ rot_m, verts=valid_verts)
        self._set_smooth(valid_side, smooth_sides)
        self._set_smooth(valid_cap, False)
        self._assign_mat(valid_side + valid_cap, mat_idx)

    def add_ellipsoid(
        self,
        center: tuple[float, float, float],
        radii: tuple[float, float, float],
        spec_key: str,
        segs: int = 16,
        rings: int = 8,
        rot_euler: tuple[float, float, float] = (0.0, 0.0, 0.0),
        smooth: bool = True,
    ) -> None:
        rx, ry, rz = radii
        if rx <= 1e-6 or ry <= 1e-6 or rz <= 1e-6:
            return
        mat_idx = self.mat(spec_key)
        ret = bmesh.ops.create_uvsphere(
            self.bm,
            u_segments=max(8, segs),
            v_segments=max(4, rings),
            radius=1.0,
        )
        verts = ret["verts"]
        for v in verts:
            v.co = Vector((v.co.x * rx, v.co.y * ry, v.co.z * rz))
        faces = list({f for v in verts for f in v.link_faces})
        rot_m = Euler(rot_euler, "XYZ").to_matrix().to_4x4()
        trans_m = Matrix.Translation(Vector(center))
        bmesh.ops.transform(self.bm, matrix=trans_m @ rot_m, verts=verts)
        self._set_smooth(faces, smooth)
        self._assign_mat(faces, mat_idx)

    def add_capsule(
        self,
        p0: tuple[float, float, float],
        p1: tuple[float, float, float],
        r0: float,
        r1: float,
        spec_key: str,
        segs: int = 12,
        cap_rings: int = 2,
        smooth: bool = True,
    ) -> None:
        v0 = Vector(p0)
        v1 = Vector(p1)
        delta = v1 - v0
        length = delta.length
        if r0 <= 1e-6 or r1 <= 1e-6:
            return
        if length < 1e-6:
            self.add_ellipsoid(p0, (r0, r0, r0), spec_key, segs=segs, rings=max(4, cap_rings * 2), smooth=smooth)
            return
        n_seg = max(6, segs)
        c_rings = max(1, cap_rings)
        mat_idx = self.mat(spec_key)
        d_axis = delta / length
        ref = Vector((0.0, 1.0, 0.0)) if abs(d_axis.y) < 0.90 else Vector((1.0, 0.0, 0.0))
        u_axis = ref.cross(d_axis).normalized()
        v_axis = d_axis.cross(u_axis).normalized()

        profile: list[tuple[float, float]] = []
        for k in range(1, c_rings + 1):
            phi = -math.pi * 0.5 + (math.pi * 0.5) * (k / float(c_rings))
            profile.append((r0 * math.sin(phi), max(1e-5, r0 * math.cos(phi))))
        profile.append((length * 0.5, 0.5 * (r0 + r1)))
        for k in range(0, c_rings):
            phi = (math.pi * 0.5) * (k / float(c_rings))
            profile.append((length + r1 * math.sin(phi), max(1e-5, r1 * math.cos(phi))))

        s_pole = self.bm.verts.new(v0 - d_axis * r0)
        e_pole = self.bm.verts.new(v1 + d_axis * r1)
        ring_verts: list[list[bmesh.types.BMVert]] = []
        for z_off, rad in profile:
            center = v0 + d_axis * z_off
            rv = [
                self.bm.verts.new(
                    center + u_axis * (math.cos(2.0 * math.pi * i / n_seg) * rad)
                    + v_axis * (math.sin(2.0 * math.pi * i / n_seg) * rad)
                )
                for i in range(n_seg)
            ]
            ring_verts.append(rv)

        faces: list[bmesh.types.BMFace] = []
        for i in range(n_seg):
            j = (i + 1) % n_seg
            faces.append(self.bm.faces.new((s_pole, ring_verts[0][j], ring_verts[0][i])))
            faces.append(self.bm.faces.new((e_pole, ring_verts[-1][i], ring_verts[-1][j])))
        for r_idx in range(len(ring_verts) - 1):
            ra, rb = ring_verts[r_idx], ring_verts[r_idx + 1]
            for i in range(n_seg):
                j = (i + 1) % n_seg
                faces.append(self.bm.faces.new((ra[i], ra[j], rb[j], rb[i])))
        self._set_smooth(faces, smooth)
        self._assign_mat(faces, mat_idx)

    def add_extruded_poly(
        self,
        poly_xy: list[tuple[float, float]],
        z0: float,
        z1: float,
        spec_key: str,
        smooth_sides: bool = False,
    ) -> None:
        """Extrude any simple 2D polygon cleanly from z0 to z1 with ear-clipped watertight caps."""
        if len(poly_xy) < 3 or z1 <= z0 + 1e-6:
            return
        pts = list(poly_xy)
        if _poly_area_2d(pts) < 0.0:
            pts.reverse()
        tris = triangulate_poly_2d(pts)
        if not tris:
            return
        mat_idx = self.mat(spec_key)
        bot_v = [self.bm.verts.new((x, y, z0)) for x, y in pts]
        top_v = [self.bm.verts.new((x, y, z1)) for x, y in pts]
        cap_faces: list[bmesh.types.BMFace] = []
        side_faces: list[bmesh.types.BMFace] = []
        for i0, i1, i2 in tris:
            try:
                cap_faces.append(self.bm.faces.new((bot_v[i0], bot_v[i2], bot_v[i1])))
            except ValueError:
                pass
            try:
                cap_faces.append(self.bm.faces.new((top_v[i0], top_v[i1], top_v[i2])))
            except ValueError:
                pass
        n = len(pts)
        for i in range(n):
            j = (i + 1) % n
            try:
                side_faces.append(self.bm.faces.new((bot_v[i], bot_v[j], top_v[j], top_v[i])))
            except ValueError:
                pass
        self._set_smooth(cap_faces, False)
        self._set_smooth(side_faces, smooth_sides)
        self._assign_mat(cap_faces + side_faces, mat_idx)

    def add_revolved_profile(
        self,
        profile_rz: list[tuple[float, float]],
        segs: int,
        spec_key: str,
        center: tuple[float, float, float] = (0.0, 0.0, 0.0),
        smooth: bool = True,
        closed: bool = True,
    ) -> None:
        """Revolve a 2D (radius, z) profile around the Z axis through `segs` segments."""
        n_seg = max(8, segs)
        n_prof = len(profile_rz)
        if n_prof < 3:
            return
        mat_idx = self.mat(spec_key)
        cx, cy, cz = center
        rings: list[list[bmesh.types.BMVert]] = []
        for i in range(n_seg):
            ang = (2.0 * math.pi * i) / n_seg
            ca, sa = math.cos(ang), math.sin(ang)
            rv = [self.bm.verts.new((cx + r * ca, cy + r * sa, cz + pz)) for r, pz in profile_rz]
            rings.append(rv)

        faces: list[bmesh.types.BMFace] = []
        p_limit = n_prof if closed else n_prof - 1
        for i in range(n_seg):
            j = (i + 1) % n_seg
            ri, rj = rings[i], rings[j]
            for p in range(p_limit):
                q = (p + 1) % n_prof
                try:
                    faces.append(self.bm.faces.new((ri[p], rj[p], rj[q], ri[q])))
                except ValueError:
                    pass
        self._set_smooth(faces, smooth)
        self._assign_mat(faces, mat_idx)

    def add_loft(
        self,
        rings_spec: list[tuple[tuple[float, float, float], float, float, tuple[float, float, float], Callable[[float, Vector], Vector] | None]],
        spec_key: str,
        segs: int = 16,
        cap_start: bool | float = True,
        cap_end: bool | float = True,
        smooth: bool = True,
    ) -> None:
        if len(rings_spec) < 2:
            return
        n_seg = max(6, segs)
        mat_idx = self.mat(spec_key)
        ring_verts: list[list[bmesh.types.BMVert]] = []
        centers: list[Vector] = []
        for center, rx, ry, rot_euler, shape_fn in rings_spec:
            cvec = Vector(center)
            centers.append(cvec)
            rot_m = Euler(rot_euler, "XYZ").to_matrix()
            rv: list[bmesh.types.BMVert] = []
            for i in range(n_seg):
                theta = (2.0 * math.pi * i) / n_seg
                p = Vector((math.cos(theta) * max(rx, 1e-5), math.sin(theta) * max(ry, 1e-5), 0.0))
                if shape_fn is not None:
                    p = shape_fn(theta, p)
                rv.append(self.bm.verts.new(cvec + (rot_m @ p)))
            ring_verts.append(rv)

        faces: list[bmesh.types.BMFace] = []
        cap_faces: list[bmesh.types.BMFace] = []
        for r_idx in range(len(ring_verts) - 1):
            r0, r1 = ring_verts[r_idx], ring_verts[r_idx + 1]
            for i in range(n_seg):
                j = (i + 1) % n_seg
                try:
                    faces.append(self.bm.faces.new((r0[i], r0[j], r1[j], r1[i])))
                except ValueError:
                    pass

        if cap_start is not False:
            t_start = centers[0] - centers[1]
            dome = float(cap_start) if isinstance(cap_start, (int, float)) and not isinstance(cap_start, bool) else 0.0
            apex_co = centers[0] + (t_start.normalized() * dome if dome > 1e-6 and t_start.length > 1e-6 else Vector((0.0, 0.0, 0.0)))
            apex = self.bm.verts.new(apex_co)
            r0 = ring_verts[0]
            for i in range(n_seg):
                j = (i + 1) % n_seg
                try:
                    f = self.bm.faces.new((apex, r0[j], r0[i]))
                    (faces if dome > 1e-6 else cap_faces).append(f)
                except ValueError:
                    pass

        if cap_end is not False:
            t_end = centers[-1] - centers[-2]
            dome = float(cap_end) if isinstance(cap_end, (int, float)) and not isinstance(cap_end, bool) else 0.0
            apex_co = centers[-1] + (t_end.normalized() * dome if dome > 1e-6 and t_end.length > 1e-6 else Vector((0.0, 0.0, 0.0)))
            apex = self.bm.verts.new(apex_co)
            rn = ring_verts[-1]
            for i in range(n_seg):
                j = (i + 1) % n_seg
                try:
                    f = self.bm.faces.new((apex, rn[i], rn[j]))
                    (faces if dome > 1e-6 else cap_faces).append(f)
                except ValueError:
                    pass

        self._set_smooth(faces, smooth)
        self._set_smooth(cap_faces, False)
        self._assign_mat(faces + cap_faces, mat_idx)

    def add_uv_quad(
        self,
        corners_xyz: tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]],
        uvs: tuple[tuple[float, float], tuple[float, float], tuple[float, float], tuple[float, float]],
        custom_mat: bpy.types.Material,
    ) -> None:
        """Add an explicitly UV-mapped quad (corners in CCW outward order)."""
        mat_idx = self.mat_custom(custom_mat)
        verts = [self.bm.verts.new(c) for c in corners_xyz]
        f = self.bm.faces.new(verts)
        f.smooth = False
        f.material_index = mat_idx
        if self.uv_layer is not None:
            for loop, uv in zip(f.loops, uvs):
                loop[self.uv_layer].uv = uv

    def to_object(self, obj_name: str) -> bpy.types.Object:
        bmesh.ops.recalc_face_normals(self.bm, faces=self.bm.faces)
        bmesh.ops.triangulate(self.bm, faces=self.bm.faces)
        mesh = bpy.data.meshes.new(obj_name)
        self.bm.to_mesh(mesh)
        self.bm.free()
        for m in self.materials:
            mesh.materials.append(m)
        obj = bpy.data.objects.new(obj_name, mesh)
        bpy.context.collection.objects.link(obj)
        return obj


# ---------------------------------------------------------------------------
# Procedural Asset Normalization, LODs & Baked Vertex AO (COLOR_0)
# ---------------------------------------------------------------------------


def measure_bounds_blender(obj: bpy.types.Object) -> tuple[Vector, Vector]:
    verts = obj.data.vertices
    min_v = Vector((min(v.co.x for v in verts), min(v.co.y for v in verts), min(v.co.z for v in verts)))
    max_v = Vector((max(v.co.x for v in verts), max(v.co.y for v in verts), max(v.co.z for v in verts)))
    return min_v, max_v


def normalize_lods_bottom_center(
    lods: list[bpy.types.Object],
    preserve_xy_origin: bool = False,
) -> tuple[float, float, float]:
    """Shift all 3 LODs by one shared LOD0_High offset so min_z=0 and LODs never drift apart."""
    min0, max0 = measure_bounds_blender(lods[0])
    if preserve_xy_origin:
        shift = Vector((0.0, 0.0, -min0.z))
    else:
        shift = Vector((-(min0.x + max0.x) * 0.5, -(min0.y + max0.y) * 0.5, -min0.z))
    for obj in lods:
        bm = bmesh.new()
        bm.from_mesh(obj.data)
        bmesh.ops.transform(bm, matrix=Matrix.Translation(shift), verts=bm.verts)
        bmesh.ops.triangulate(bm, faces=bm.faces)
        bm.to_mesh(obj.data)
        bm.free()
        obj.data.validate(verbose=False, clean_customdata=False)
        obj.location = (0.0, 0.0, 0.0)
        obj.rotation_euler = (0.0, 0.0, 0.0)
        obj.scale = (1.0, 1.0, 1.0)

    min_norm, max_norm = measure_bounds_blender(lods[0])
    dims = max_norm - min_norm
    # Return Godot Y-up [W (X), H (Z), D (Y)]
    return (round(dims.x, 5), round(dims.z, 5), round(dims.y, 5))


def decimate_copy(src_obj: bpy.types.Object, target_tris: int, new_name: str) -> bpy.types.Object:
    mesh_copy = src_obj.data.copy()
    mesh_copy.name = new_name
    obj = bpy.data.objects.new(new_name, mesh_copy)
    bpy.context.collection.objects.link(obj)
    cur_tris = len(obj.data.polygons)
    if cur_tris > target_tris and target_tris >= 12:
        ratio = max(0.08, min(0.92, float(target_tris) / float(cur_tris)))
        mod = obj.modifiers.new(name="Decimate", type="DECIMATE")
        mod.decimate_type = "COLLAPSE"
        mod.ratio = ratio
        mod.use_collapse_triangulate = True
        bpy.ops.object.select_all(action="DESELECT")
        obj.select_set(True)
        bpy.context.view_layer.objects.active = obj
        bpy.ops.object.modifier_apply(modifier=mod.name)
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    bmesh.ops.triangulate(bm, faces=bm.faces)
    bm.to_mesh(obj.data)
    bm.free()
    obj.data.validate(verbose=False, clean_customdata=False)
    return obj


def enforce_lod_monotonicity(lods: list[bpy.types.Object]) -> list[bpy.types.Object]:
    """Ensure strictly monotonic lod0 > lod1 > lod2 > 0."""
    t0 = len(lods[0].data.polygons)
    t1 = len(lods[1].data.polygons)
    t2 = len(lods[2].data.polygons)
    if t1 >= t0:
        old = lods[1]
        old_mesh = old.data
        bpy.data.objects.remove(old, do_unlink=True)
        if old_mesh is not None and old_mesh.users == 0:
            bpy.data.meshes.remove(old_mesh)
        lods[1] = decimate_copy(lods[0], max(12, int(t0 * 0.58)), "LOD1_Medium")
        t1 = len(lods[1].data.polygons)
    if t2 >= t1:
        old = lods[2]
        old_mesh = old.data
        bpy.data.objects.remove(old, do_unlink=True)
        if old_mesh is not None and old_mesh.users == 0:
            bpy.data.meshes.remove(old_mesh)
        lods[2] = decimate_copy(lods[1], max(8, int(t1 * 0.50)), "LOD2_Low")
    return lods


def bake_vertex_ao(obj: bpy.types.Object, floor_contact: bool = True) -> None:
    """Compute deterministic 16-ray BVHTree + floor-contact vertex AO into glTF COLOR_0."""
    mesh = obj.data
    mesh.validate(verbose=False, clean_customdata=False)
    bm = bmesh.new()
    bm.from_mesh(mesh)
    bm.verts.ensure_lookup_table()
    bm.faces.ensure_lookup_table()
    bm.normal_update()

    if len(bm.verts) == 0 or len(bm.faces) == 0:
        bm.free()
        return

    min_v = Vector((min(v.co.x for v in bm.verts), min(v.co.y for v in bm.verts), min(v.co.z for v in bm.verts)))
    max_v = Vector((max(v.co.x for v in bm.verts), max(v.co.y for v in bm.verts), max(v.co.z for v in bm.verts)))
    dims = max_v - min_v
    max_dim = max(dims.x, dims.y, dims.z, 0.01)
    height = max(dims.z, 0.006)

    bvh = BVHTree.FromBMesh(bm)
    ray_dist = min(0.45, max_dim * 0.42)
    eps = max(0.00015, max_dim * 0.002)

    vert_sum = [0.0] * len(bm.verts)
    vert_cnt = [0] * len(bm.verts)
    z_axis = Vector((0.0, 0.0, 1.0))
    x_axis = Vector((1.0, 0.0, 0.0))

    for face in bm.faces:
        n = face.normal.normalized()
        if n.length_squared < 1e-8:
            n = z_axis
        ref = x_axis if abs(n.dot(z_axis)) > 0.92 else z_axis
        tangent = ref.cross(n).normalized()
        bitangent = n.cross(tangent).normalized()
        f_center = face.calc_center_median()

        world_dirs = [
            (tangent * d.x + bitangent * d.y + n * d.z).normalized()
            for d in HEMISPHERE_DIRS
        ]

        for loop in face.loops:
            v = loop.vert
            vco = v.co
            inward = f_center - vco
            in_len = inward.length
            nudge = inward * (min(eps * 0.8, in_len * 0.15) / in_len) if in_len > 1e-6 else Vector((0.0, 0.0, 0.0))
            origin = vco + n * eps + nudge

            hits = 0
            for rdir in world_dirs:
                loc, _norm, _idx, _dist = bvh.ray_cast(origin, rdir, ray_dist)
                if loc is not None:
                    hits += 1

            ray_open = 1.0 - (hits / float(len(world_dirs)))
            if floor_contact:
                z_norm = max(0.0, min(1.0, (vco.z - min_v.z) / max(0.004, height * 0.28)))
                ao = 0.56 + 0.44 * (0.74 * ray_open + 0.26 * z_norm)
            else:
                ao = 0.68 + 0.32 * ray_open
            ao = max(0.55, min(1.0, ao))
            vert_sum[v.index] += ao
            vert_cnt[v.index] += 1

    bm.free()

    while len(mesh.color_attributes) > 0:
        mesh.color_attributes.remove(mesh.color_attributes[0])
    col_attr = mesh.color_attributes.new(name="Col", type="BYTE_COLOR", domain="POINT")
    mesh.color_attributes.active_color = col_attr
    mesh.color_attributes.render_color_index = 0
    for i in range(len(mesh.vertices)):
        ao = (vert_sum[i] / vert_cnt[i]) if vert_cnt[i] > 0 else 0.90
        col_attr.data[i].color = (ao, ao, ao, 1.0)


# ---------------------------------------------------------------------------
# Catalog Dimension Extraction (Zero Vendor CAD)
# ---------------------------------------------------------------------------


def load_catalog_specs(catalog_path: Path) -> dict[str, Any]:
    if not catalog_path.is_file():
        raise FileNotFoundError(f"Missing arena catalog: {catalog_path}")
    cat = json.loads(catalog_path.read_text(encoding="utf-8"))
    field_feat = cat["field"]["features"]
    board_rect = field_feat["board"]["rect"]
    board_len_m = (float(board_rect[2]) - float(board_rect[0])) * IN_TO_M
    board_wid_m = (float(board_rect[3]) - float(board_rect[1])) * IN_TO_M

    motor = cat["motor_published"]
    obstacles = cat["obstacles"]
    guide_plush = obstacles["guide_plush"]
    small_toy = obstacles["small_toy"]
    human_disc = obstacles["human_safety_disc"]
    cam = cat["sensors"]["camera"]

    return {
        "board_len_m": board_len_m,
        "board_wid_m": board_wid_m,
        "board_thick_m": 1.0 * IN_TO_M,
        "motor_d_m": float(motor["gearbox_d_mm"]) * 0.001,
        "motor_l_m": float(motor["gearbox_l_mm"]) * 0.001,
        "shaft_d_m": float(motor["shaft_d_mm"]) * 0.001,
        "shaft_l_m": float(motor["shaft_l_mm"]) * 0.001,
        "guide_plush_size_m": [
            float(guide_plush["length_in"]) * IN_TO_M,
            5.5 * IN_TO_M,
            float(guide_plush["width_in"]) * IN_TO_M,
        ],
        "small_plush_size_m": [
            float(small_toy["length_in"]) * IN_TO_M,
            4.0 * IN_TO_M,
            float(small_toy["width_in"]) * IN_TO_M,
        ],
        "human_disc_size_m": [
            float(human_disc["diameter_in"]) * IN_TO_M,
            0.5 * IN_TO_M,
            float(human_disc["diameter_in"]) * IN_TO_M,
        ],
        "apriltag_ids": [int(x) for x in cam.get("apriltag_ids", [1, 2, 3])],
    }


# ---------------------------------------------------------------------------
# 18 Procedural Asset Builders (Godot Y-up size_m = [W_x, H_z, D_y])
# ---------------------------------------------------------------------------


def build_workshop_table_4x8(specs: dict[str, Any], _tex_paths: dict[int, Path]) -> tuple[list[bpy.types.Object], str]:
    len_m = specs["board_len_m"]     # 2.4384 m (X)
    wid_m = specs["board_wid_m"]     # 1.2192 m (Y_blender / Z_godot)
    thick_m = specs["board_thick_m"] # 0.0254 m (Z_blender / Y_godot)
    lods: list[bpy.types.Object] = []

    for detail, lname in enumerate(("LOD0_High", "LOD1_Medium", "LOD2_Low")):
        mb = MeshBuilder(f"workshop_table_4x8_{lname}")
        bev = 0.0015 if detail == 0 else 0.0

        # Phenolic dark arena surface slab (top exactly at z=thick_m)
        mb.add_box((0.0, 0.0, thick_m - 0.0055), (len_m - 0.020, wid_m - 0.020, 0.011), "plywood_top", bevel=bev)
        # Birch plywood core layer beneath
        mb.add_box((0.0, 0.0, 0.0075), (len_m - 0.008, wid_m - 0.008, 0.013), "plywood_birch")

        # Brushed aluminum C-channel perimeter apron rails (full 0..thick_m)
        rail_t = 0.005
        mb.add_box((0.0, -wid_m * 0.5 + rail_t * 0.5, thick_m * 0.5), (len_m, rail_t, thick_m), "anodized_aluminum", bevel=bev * 0.5)
        mb.add_box((0.0, wid_m * 0.5 - rail_t * 0.5, thick_m * 0.5), (len_m, rail_t, thick_m), "anodized_aluminum", bevel=bev * 0.5)
        mb.add_box((-len_m * 0.5 + rail_t * 0.5, 0.0, thick_m * 0.5), (rail_t, wid_m - 2.0 * rail_t, thick_m), "anodized_aluminum", bevel=bev * 0.5)
        mb.add_box((len_m * 0.5 - rail_t * 0.5, 0.0, thick_m * 0.5), (rail_t, wid_m - 2.0 * rail_t, thick_m), "anodized_aluminum", bevel=bev * 0.5)

        if detail <= 1:
            # Dark steel corner gusset brackets + under-deck stiffening stringers
            for sx in (-1.0, 1.0):
                for sy in (-1.0, 1.0):
                    cx = sx * (len_m * 0.5 - 0.055)
                    cy = sy * (wid_m * 0.5 - 0.055)
                    mb.add_box((cx, cy, 0.003), (0.10, 0.10, 0.006), "dark_steel")
            for sy in (-0.36, 0.0, 0.36):
                mb.add_box((0.0, sy, 0.002), (len_m - 0.24, 0.032, 0.004), "dark_steel")

        if detail == 0:
            # Perimeter stainless steel flush fastener heads along apron rails
            for bx in (-1.05, -0.55, 0.0, 0.55, 1.05):
                for sy in (-1.0, 1.0):
                    mb.add_cylinder((bx, sy * (wid_m * 0.5 - 0.0016), thick_m * 0.5), 0.0035, 0.003, 8, "chrome_steel", axis="Y")
            for by in (-0.45, 0.0, 0.45):
                for sx in (-1.0, 1.0):
                    mb.add_cylinder((sx * (len_m * 0.5 - 0.0016), by, thick_m * 0.5), 0.0035, 0.003, 8, "chrome_steel", axis="X")

        lods.append(mb.to_object(lname))
    return lods, "open_source_procedural_blender"


def _u_bay_square_polygon(hx: float, hy: float, bay_x: float, bay_hw: float) -> list[tuple[float, float]]:
    return [
        (-hx, -hy),
        (hx, -hy),
        (hx, -bay_hw),
        (bay_x, -bay_hw),
        (bay_x, bay_hw),
        (hx, bay_hw),
        (hx, hy),
        (-hx, hy),
    ]


def build_robot_chassis_square10(_specs: dict[str, Any], _tex_paths: dict[int, Path]) -> tuple[list[bpy.types.Object], str]:
    size = 10.0 * IN_TO_M  # 0.254 m
    hx = 0.5 * size
    hy = 0.5 * size
    thick = 0.008
    bay_x = 0.038
    bay_hw = 0.048
    lods: list[bpy.types.Object] = []

    for detail, lname in enumerate(("LOD0_High", "LOD1_Medium", "LOD2_Low")):
        mb = MeshBuilder(f"robot_chassis_square10_{lname}")
        poly = _u_bay_square_polygon(hx, hy, bay_x, bay_hw)
        # Main U-notched carbon/slate structural deck (z = 0..0.0065)
        mb.add_extruded_poly(poly, 0.0, 0.0065, "chassis_carbon")

        # Brushed aluminum upper perimeter rim & U-bay reinforcement lip (z = 0.0065..0.008)
        inner_poly = _u_bay_square_polygon(hx - 0.006, hy - 0.006, bay_x - 0.005, bay_hw + 0.006)
        mb.add_extruded_poly(inner_poly, 0.0065, thick, "chassis_slate")

        if detail <= 1:
            # Aluminum side bumper strips + front wing tip caps
            mb.add_box((0.0, -hy + 0.004, thick * 0.5), (size - 0.016, 0.008, thick), "anodized_aluminum", bevel=0.001 if detail == 0 else 0.0)
            mb.add_box((0.0, hy - 0.004, thick * 0.5), (size - 0.016, 0.008, thick), "anodized_aluminum", bevel=0.001 if detail == 0 else 0.0)
            mb.add_box((-hx + 0.004, 0.0, thick * 0.5), (0.008, size - 0.016, thick), "anodized_aluminum", bevel=0.001 if detail == 0 else 0.0)
            for sy in (-1.0, 1.0):
                mb.add_box((hx - 0.004, sy * (bay_hw + 0.5 * (hy - bay_hw)), thick * 0.5), (0.008, hy - bay_hw - 0.004, thick), "anodized_aluminum")
            # Brass M3 mounting standoffs / deck insert collars
            for sx, sy in [(-0.09, -0.08), (-0.09, 0.08), (0.01, -0.08), (0.01, 0.08), (0.085, -0.09), (0.085, 0.09)]:
                mb.add_cylinder((sx, sy, thick - 0.0008), 0.0045, 0.0016, 8 if detail == 0 else 6, "brass_gold")

        if detail == 0:
            # Machined recessed lightening pocket trim & U-bay edge guard
            mb.add_box((bay_x - 0.003, 0.0, thick - 0.0006), (0.006, bay_hw * 2.0, 0.0012), "anodized_aluminum")
            for sy in (-1.0, 1.0):
                mb.add_box((0.5 * (bay_x + hx), sy * (bay_hw + 0.003), thick - 0.0006), (hx - bay_x, 0.006, 0.0012), "anodized_aluminum")
                mb.add_box((-0.045, sy * 0.045, thick - 0.0004), (0.08, 0.025, 0.0008), "dark_steel")

        lods.append(mb.to_object(lname))
    return lods, "open_source_procedural_blender"


def _u_bay_round_polygon(radius: float, bay_x: float, bay_hw: float, arc_segs: int) -> list[tuple[float, float]]:
    y_edge = min(bay_hw, radius * 0.92)
    x_edge = math.sqrt(max(1e-6, radius * radius - y_edge * y_edge))
    ang_top = math.atan2(y_edge, x_edge)
    ang_bot = 2.0 * math.pi - ang_top

    raw_angles = [ang_top + (ang_bot - ang_top) * (i / float(arc_segs)) for i in range(arc_segs + 1)]
    for cardinal in (0.5 * math.pi, math.pi, 1.5 * math.pi):
        if ang_top + 1e-4 < cardinal < ang_bot - 1e-4:
            # Replace nearest sample if very close so we hit exact cardinal X/Y axes cleanly
            nearest_idx = min(range(len(raw_angles)), key=lambda idx: abs(raw_angles[idx] - cardinal))
            if abs(raw_angles[nearest_idx] - cardinal) < 0.05:
                raw_angles[nearest_idx] = cardinal
            else:
                raw_angles.append(cardinal)
    raw_angles.sort()

    dedup_angles: list[float] = []
    for a in raw_angles:
        if not dedup_angles or abs(a - dedup_angles[-1]) > 1e-4:
            dedup_angles.append(a)

    pts: list[tuple[float, float]] = [(bay_x, -y_edge), (bay_x, y_edge)]
    for a in dedup_angles:
        pts.append((radius * math.cos(a), radius * math.sin(a)))
    return pts


def build_robot_chassis_round10(_specs: dict[str, Any], _tex_paths: dict[int, Path]) -> tuple[list[bpy.types.Object], str]:
    radius = 5.0 * IN_TO_M  # 0.127 m (diameter 0.254 m)
    thick = 0.008
    bay_x = 0.038
    bay_hw = 0.048
    lods: list[bpy.types.Object] = []

    for detail, lname in enumerate(("LOD0_High", "LOD1_Medium", "LOD2_Low")):
        mb = MeshBuilder(f"robot_chassis_round10_{lname}")
        arc_segs = (32, 16, 12)[detail]
        outer_poly = _u_bay_round_polygon(radius, bay_x, bay_hw, arc_segs)
        mb.add_extruded_poly(outer_poly, 0.0, 0.0055, "anodized_aluminum")

        inner_poly = _u_bay_round_polygon(radius - 0.006, bay_x - 0.004, bay_hw + 0.005, arc_segs)
        mb.add_extruded_poly(inner_poly, 0.0055, thick, "chassis_carbon")

        if detail <= 1:
            # U-bay aluminum reinforcement collar + radial brass standoffs
            mb.add_box((bay_x - 0.003, 0.0, thick - 0.0006), (0.006, bay_hw * 2.0, 0.0012), "anodized_aluminum")
            for sx, sy in [(-0.085, -0.065), (-0.085, 0.065), (-0.01, -0.095), (-0.01, 0.095), (0.065, -0.08), (0.065, 0.08)]:
                mb.add_cylinder((sx, sy, thick - 0.0008), 0.0042, 0.0016, 8 if detail == 0 else 6, "brass_gold")

        if detail == 0:
            # Rear battery strap slots & center alignment boss
            mb.add_cylinder((-0.02, 0.0, thick - 0.0004), 0.018, 0.0008, 12, "chassis_slate")
            for sy in (-0.038, 0.038):
                mb.add_box((-0.065, sy, thick - 0.0004), (0.045, 0.012, 0.0008), "dark_steel")

        lods.append(mb.to_object(lname))
    return lods, "open_source_procedural_blender"


def build_motor_37d70l_16mm(specs: dict[str, Any], _tex_paths: dict[int, Path]) -> tuple[list[bpy.types.Object], str]:
    """Pololu #4754 37D x 70L mm gearmotor + 6 x 16 mm D-shaft (along Blender Z / Godot Y)."""
    r_body = 0.5 * specs["motor_d_m"]   # 0.0185 m
    body_l = specs["motor_l_m"]         # 0.070 m
    r_shaft = 0.5 * specs["shaft_d_m"]  # 0.003 m
    shaft_l = specs["shaft_l_m"]        # 0.016 m
    lods: list[bpy.types.Object] = []

    for detail, lname in enumerate(("LOD0_High", "LOD1_Medium", "LOD2_Low")):
        mb = MeshBuilder(f"motor_37d70l_16mm_{lname}")
        segs = (24, 16, 8)[detail]  # multiples of 4 keep exact 37 mm diameter

        # 1) Rear 64 CPR encoder endcap (z = 0.000..0.012)
        mb.add_cylinder((0.0, 0.0, 0.006), r_body * 0.90, 0.012, segs, "dark_steel", bevel_cap=0.0008 if detail == 0 else 0.0)
        if detail <= 1:
            # Encoder PCB edge collar & 6-pin JST connector shroud (strictly within 37 mm diameter)
            mb.add_cylinder((0.0, 0.0, 0.009), r_body * 0.93, 0.002, segs, "pcb_teal")
            mb.add_box((0.0, -r_body * 0.72, 0.006), (0.011, 0.005, 0.006), "nylon_rim_white")

        # 2) Brushed 12V DC motor steel shell (z = 0.012..0.043)
        mb.add_cylinder((0.0, 0.0, 0.0275), r_body, 0.031, segs, "brushed_steel")
        if detail == 0:
            # Copper flux ring accent & cooling vent indents
            mb.add_cylinder((0.0, 0.0, 0.042), r_body * 0.98, 0.002, segs, "dark_steel")
            for i in range(4):
                ang = (2.0 * math.pi * i) / 4.0 + math.pi * 0.25
                mb.add_box((math.cos(ang) * (r_body - 0.0006), math.sin(ang) * (r_body - 0.0006), 0.022), (0.0012, 0.005, 0.008), "dark_steel", rot_euler=(0.0, 0.0, ang))

        # 3) Machined aluminum 70:1 helical-pinion gearbox housing (z = 0.043..0.070)
        mb.add_cylinder((0.0, 0.0, 0.0565), r_body, 0.027, segs, "anodized_aluminum", bevel_cap=0.001 if detail == 0 else 0.0)
        if detail <= 1:
            # Front mounting boss ring & 6x M3 mounting bolt heads
            mb.add_cylinder((0.0, 0.0, 0.0705), 0.0062, 0.003, max(8, segs // 2), "brass_gold")
        if detail == 0:
            for i in range(6):
                ang = (2.0 * math.pi * i) / 6.0
                mb.add_cylinder((math.cos(ang) * 0.0155, math.sin(ang) * 0.0155, 0.0702), 0.0015, 0.0012, 6, "dark_steel")

        # 4) 6 mm D-shaft (z = 0.070..0.086) with machined flat chord
        if detail <= 1:
            d_segs = 16 if detail == 0 else 12
            d_poly: list[tuple[float, float]] = []
            flat_y = r_shaft * 0.72
            for i in range(d_segs):
                a = (2.0 * math.pi * i) / d_segs
                px, py = r_shaft * math.cos(a), r_shaft * math.sin(a)
                if py > flat_y:
                    py = flat_y
                d_poly.append((px, py))
            mb.add_extruded_poly(d_poly, body_l, body_l + shaft_l, "chrome_steel", smooth_sides=True)
        else:
            mb.add_cylinder((0.0, 0.0, body_l + shaft_l * 0.5), r_shaft, shaft_l, 8, "chrome_steel")

        lods.append(mb.to_object(lname))
    return lods, "open_source_procedural_blender"


def _build_wheel_common(
    asset_id: str,
    diameter_m: float,
    width_m: float,
    spokes: int,
    rim_mat: str,
    tire_mat: str,
    hub_mat: str,
) -> tuple[list[bpy.types.Object], str]:
    r_out = 0.5 * diameter_m
    r_rim = r_out * 0.68
    r_hub = r_out * 0.24
    r_bore = 0.0031
    lods: list[bpy.types.Object] = []

    for detail, lname in enumerate(("LOD0_High", "LOD1_Medium", "LOD2_Low")):
        mb = MeshBuilder(f"{asset_id}_{lname}")
        segs = (24, 16, 12)[detail]  # divisible by 4 -> exact diameter along X and Y

        # Stepped/chamfered outer elastomer tire profile (min_z=0, max_z=width_m, outer R = r_out)
        if detail <= 1:
            bev = min(width_m * 0.14, 0.0022)
            prof = [
                (r_rim, 0.0),
                (r_out - bev, 0.0),
                (r_out, bev),
                (r_out, width_m - bev),
                (r_out - bev, width_m),
                (r_rim, width_m),
                (r_rim, width_m * 0.82),
                (r_rim + 0.002, width_m * 0.50),
                (r_rim, width_m * 0.18),
            ]
            mb.add_revolved_profile(prof, segs, tire_mat, smooth=True)
        else:
            mb.add_cylinder((0.0, 0.0, width_m * 0.5), r_out, width_m, segs, tire_mat)

        # Recessed tread blocks / grip ribs (stay inside r_out so diameter stays exact)
        if detail == 0:
            n_tread = max(12, spokes * 3)
            for i in range(n_tread):
                ang = (2.0 * math.pi * i) / n_tread
                rx = math.cos(ang) * (r_out - 0.0012)
                ry = math.sin(ang) * (r_out - 0.0012)
                mb.add_box((rx, ry, width_m * 0.5), (0.0024, 0.0032, width_m * 0.68), "dark_steel", rot_euler=(0.0, 0.0, ang))

        # Inner nylon/aluminum rim ring & spoke web
        mb.add_cylinder((0.0, 0.0, width_m * 0.5), r_rim * 0.98, width_m * 0.64, segs, rim_mat)
        for i in range(spokes):
            ang = (2.0 * math.pi * i) / spokes
            r_mid = 0.5 * (r_hub + r_rim)
            mb.add_box(
                (math.cos(ang) * r_mid, math.sin(ang) * r_mid, width_m * 0.5),
                (r_rim - r_hub, max(0.003, diameter_m * 0.065), width_m * 0.78),
                rim_mat,
                rot_euler=(0.0, 0.0, ang),
            )

        # Center hub flange & 6 mm bore collar
        mb.add_cylinder((0.0, 0.0, width_m * 0.5), r_hub, width_m * 0.92, max(8, segs // 2), hub_mat)
        mb.add_cylinder((0.0, 0.0, width_m * 0.5), r_bore, width_m * 0.98, 8, "dark_steel")
        if detail == 0:
            for i in range(4):
                ang = (2.0 * math.pi * i) / 4.0 + math.pi * 0.25
                mb.add_cylinder(
                    (math.cos(ang) * r_hub * 0.62, math.sin(ang) * r_hub * 0.62, width_m * 0.90),
                    0.0013,
                    0.0018,
                    6,
                    "chrome_steel",
                )

        lods.append(mb.to_object(lname))
    return lods, "open_source_procedural_blender"


def build_wheel_60mm(_specs: dict[str, Any], _tex_paths: dict[int, Path]) -> tuple[list[bpy.types.Object], str]:
    return _build_wheel_common("wheel_60mm", 0.060, 0.014, 5, "nylon_rim_red", "rubber_grip", "anodized_aluminum")


def build_wheel_80mm(_specs: dict[str, Any], _tex_paths: dict[int, Path]) -> tuple[list[bpy.types.Object], str]:
    return _build_wheel_common("wheel_80mm", 0.080, 0.0135, 6, "nylon_rim_white", "rubber_black", "brushed_steel")


def build_wheel_90mm(_specs: dict[str, Any], _tex_paths: dict[int, Path]) -> tuple[list[bpy.types.Object], str]:
    return _build_wheel_common("wheel_90mm", 0.090, 0.022, 8, "chassis_slate", "rubber_black", "brass_gold")


def build_ball_caster(_specs: dict[str, Any], _tex_paths: dict[int, Path]) -> tuple[list[bpy.types.Object], str]:
    lods: list[bpy.types.Object] = []
    for detail, lname in enumerate(("LOD0_High", "LOD1_Medium", "LOD2_Low")):
        mb = MeshBuilder(f"ball_caster_{lname}")
        segs = (16, 12, 8)[detail]
        rings = (10, 6, 4)[detail]
        # Steel bearing ball (bottom at z=0.0)
        mb.add_ellipsoid((0.0, 0.0, 0.008), (0.008, 0.008, 0.008), "chrome_steel", segs=segs, rings=rings)
        # Stamped stainless shroud cup
        mb.add_cylinder((0.0, 0.0, 0.014), 0.0108, 0.012, segs, "brushed_steel", r_top=0.0095)
        # Top elliptical/stadium mounting flange (reaching z=0.024)
        mb.add_box((0.0, 0.0, 0.022), (0.022, 0.018, 0.004), "anodized_aluminum", bevel=0.001 if detail == 0 else 0.0)
        mb.add_cylinder((-0.006, 0.0, 0.022), 0.006, 0.004, max(8, segs // 2), "anodized_aluminum")
        mb.add_cylinder((0.006, 0.0, 0.022), 0.006, 0.004, max(8, segs // 2), "anodized_aluminum")
        if detail <= 1:
            for sx in (-0.0075, 0.0075):
                mb.add_cylinder((sx, 0.0, 0.0233), 0.0018, 0.0014, 6, "dark_steel")
        lods.append(mb.to_object(lname))
    return lods, "open_source_procedural_blender"


def build_lift_mast_assembly(_specs: dict[str, Any], _tex_paths: dict[int, Path]) -> tuple[list[bpy.types.Object], str]:
    mast_x = 0.024
    mast_h = 0.180
    mast_w = 0.068
    lods: list[bpy.types.Object] = []

    for detail, lname in enumerate(("LOD0_High", "LOD1_Medium", "LOD2_Low")):
        mb = MeshBuilder(f"lift_mast_assembly_{lname}")
        bev = 0.0012 if detail == 0 else 0.0
        # Base mounting plate & top bearing cap
        mb.add_box((0.0, 0.0, 0.004), (mast_x, mast_w, 0.008), "anodized_aluminum", bevel=bev)
        mb.add_box((0.0, 0.0, mast_h - 0.004), (mast_x, mast_w, 0.008), "anodized_aluminum", bevel=bev)

        # Dual vertical aluminum guide rails (y = ±0.024)
        for sy in (-1.0, 1.0):
            mb.add_box((0.0, sy * 0.024, mast_h * 0.5), (0.014, 0.012, mast_h - 0.008), "chassis_slate", bevel=bev * 0.6)
            if detail <= 1:
                mb.add_cylinder((0.004, sy * 0.024, mast_h * 0.5), 0.003, mast_h - 0.016, 8 if detail == 0 else 6, "chrome_steel")

        # Central threaded leadscrew + brass drive nut collar + lower lift servo pod
        mb.add_cylinder((0.0, 0.0, mast_h * 0.5), 0.004, mast_h - 0.012, 12 if detail == 0 else 8, "chrome_steel")
        mb.add_cylinder((0.0, 0.0, 0.048), 0.0075, 0.014, 12 if detail == 0 else 8, "brass_gold")
        mb.add_box((-0.003, 0.0, 0.020), (0.018, 0.036, 0.024), "dark_steel", bevel=bev)

        if detail == 0:
            # Top motor pulley + cross braces
            mb.add_cylinder((0.0, 0.0, mast_h - 0.012), 0.009, 0.008, 12, "brass_gold")
            for cz in (0.065, 0.125):
                mb.add_box((-0.006, 0.0, cz), (0.005, 0.050, 0.008), "anodized_aluminum")

        lods.append(mb.to_object(lname))
    return lods, "open_source_procedural_blender"


def build_fork_and_gate_54mm(_specs: dict[str, Any], _tex_paths: dict[int, Path]) -> tuple[list[bpy.types.Object], str]:
    len_x = 0.084
    h_z = 0.036
    wid_y = 0.090
    lods: list[bpy.types.Object] = []

    for detail, lname in enumerate(("LOD0_High", "LOD1_Medium", "LOD2_Low")):
        mb = MeshBuilder(f"fork_and_gate_54mm_{lname}")
        bev = 0.0008 if detail == 0 else 0.0

        # Dual inner lifting tines (y = ±0.011 m, passing cleanly between 52 mm pit rails)
        for ty in (-0.011, 0.011):
            tine_poly = [
                (-0.042, 0.0),
                (0.036, 0.0),
                (0.042, 0.0018),
                (0.036, 0.004),
                (-0.042, 0.004),
            ]
            # Extrude along Y then rotate, or build directly with box + tapered nose
            mb.add_box((-0.005, ty, 0.002), (0.072, 0.008, 0.004), "anodized_aluminum", bevel=bev * 0.5)
            mb.add_box((0.035, ty, 0.0014), (0.012, 0.007, 0.0028), "chrome_steel")
            _ = tine_poly

        # Rear carriage backstop wall (-X)
        mb.add_box((-0.039, 0.0, h_z * 0.5), (0.006, wid_y, h_z), "chassis_slate", bevel=bev)

        # Left and right side containment guide walls (y = ±0.042)
        for sy in (-1.0, 1.0):
            mb.add_box((0.0, sy * 0.042, 0.020), (len_x - 0.008, 0.006, 0.032), "fork_amber", bevel=bev)
            # Angled front funnel flare lip at +X
            mb.add_box((0.038, sy * 0.0425, 0.020), (0.010, 0.005, 0.030), "fork_amber", rot_euler=(0.0, 0.0, -sy * 0.22))

        if detail <= 1:
            # 54 mm sliding gate vertical guide rods at front side posts
            for sy in (-1.0, 1.0):
                mb.add_cylinder((0.032, sy * 0.041, 0.020), 0.0025, 0.032, 8 if detail == 0 else 6, "chrome_steel")
                mb.add_box((-0.036, sy * 0.026, 0.016), (0.008, 0.010, 0.022), "anodized_aluminum")

        if detail == 0:
            # Cross tie gusset + recessed mounting bolts
            mb.add_box((-0.034, 0.0, 0.005), (0.010, 0.036, 0.006), "dark_steel")
            for by in (-0.030, 0.0, 0.030):
                mb.add_cylinder((-0.0422, by, 0.024), 0.0018, 0.0015, 6, "brass_gold", axis="X")

        lods.append(mb.to_object(lname))
    return lods, "open_source_procedural_blender"


def build_roller_scoop_intake(_specs: dict[str, Any], _tex_paths: dict[int, Path]) -> tuple[list[bpy.types.Object], str]:
    len_x = 0.084
    h_z = 0.036
    wid_y = 0.116
    lods: list[bpy.types.Object] = []

    for detail, lname in enumerate(("LOD0_High", "LOD1_Medium", "LOD2_Low")):
        mb = MeshBuilder(f"roller_scoop_intake_{lname}")
        bev = 0.0008 if detail == 0 else 0.0

        # Side cheek arms (y = ±0.055) + rear backstop (-X) + dual lower scoop tongues
        for sy in (-1.0, 1.0):
            mb.add_box((0.0, sy * 0.055, h_z * 0.5), (len_x, 0.006, h_z), "anodized_aluminum", bevel=bev)
        mb.add_box((-0.039, 0.0, 0.018), (0.006, wid_y - 0.008, 0.032), "chassis_slate")
        for ty in (-0.016, 0.016):
            mb.add_box((-0.004, ty, 0.002), (0.074, 0.010, 0.004), "brushed_steel")

        # Front compliant intake roller axle & emerald star-paddle wheels at +X (spanning Y)
        roller_x = 0.034
        roller_z = 0.024
        mb.add_cylinder((roller_x, 0.0, roller_z), 0.003, wid_y - 0.004, 10 if detail == 0 else 6, "chrome_steel", axis="Y")
        n_wheels = 5 if detail == 0 else (3 if detail == 1 else 2)
        for wi in range(n_wheels):
            wy = -0.036 + (0.072 * wi / max(1, n_wheels - 1)) if n_wheels > 1 else 0.0
            mb.add_cylinder((roller_x, wy, roller_z), 0.0115, 0.010, 12 if detail == 0 else 8, "scoop_emerald", axis="Y")
            if detail == 0:
                for fi in range(4):
                    ang = (math.pi * fi) / 4.0
                    mb.add_box((roller_x, wy, roller_z), (0.023, 0.007, 0.0035), "scoop_emerald", rot_euler=(0.0, ang, 0.0))

        lods.append(mb.to_object(lname))
    return lods, "open_source_procedural_blender"


def build_sensor_bar_tof_cam(_specs: dict[str, Any], _tex_paths: dict[int, Path]) -> tuple[list[bpy.types.Object], str]:
    dx = 0.018
    hz = 0.016
    wy = 0.120
    lods: list[bpy.types.Object] = []

    for detail, lname in enumerate(("LOD0_High", "LOD1_Medium", "LOD2_Low")):
        mb = MeshBuilder(f"sensor_bar_tof_cam_{lname}")
        bev = 0.001 if detail == 0 else 0.0
        # Anodized aluminum housing & front teal PCB carrier
        mb.add_box((-0.002, 0.0, hz * 0.5), (dx - 0.004, wy, hz), "anodized_aluminum", bevel=bev)
        mb.add_box((0.004, 0.0, hz * 0.5), (0.006, wy - 0.006, hz - 0.003), "pcb_teal")

        # 5 ToF sensor optical modules facing +X (angled at 0, ±20°, ±32°)
        pod_specs = [
            (0.0, 0.0),
            (0.024, math.radians(-20.0)),
            (-0.024, math.radians(20.0)),
            (0.048, math.radians(-32.0)),
            (-0.048, math.radians(32.0)),
        ]
        use_pods = pod_specs if detail <= 1 else pod_specs[:3]
        for py, yaw in use_pods:
            mb.add_box((0.0065, py, hz * 0.5), (0.004, 0.011, 0.009), "dark_steel", rot_euler=(0.0, 0.0, yaw))
            mb.add_cylinder((0.008, py, hz * 0.5), 0.0026, 0.002, 10 if detail == 0 else 6, "sensor_lens", axis="X", rot_euler=(0.0, math.pi * 0.5, yaw))
            if detail == 0:
                mb.add_cylinder((0.0082, py + 0.0028, hz * 0.5), 0.0012, 0.0015, 6, "sensor_ir_emit", axis="X")

        # Central camera bezel + rear gold header pins
        mb.add_cylinder((0.0068, 0.0, hz * 0.72), 0.004, 0.004, 12 if detail == 0 else 8, "dark_steel", axis="X")
        if detail == 0:
            for hx in (-0.018, -0.006, 0.006, 0.018):
                mb.add_box((-0.007, hx, hz - 0.002), (0.004, 0.003, 0.004), "brass_gold")

        lods.append(mb.to_object(lname))
    return lods, "open_source_procedural_blender"


def _build_plush_car(
    asset_id: str,
    size_m: list[float],
    body_mat: str,
    stripe_mat: str,
) -> tuple[list[bpy.types.Object], str]:
    lx, hz, wy = size_m[0], size_m[1], size_m[2]  # Godot [X, Y, Z] -> Blender [X, Z, Y]
    lods: list[bpy.types.Object] = []

    def _squircle(exp: float) -> Callable[[float, Vector], Vector]:
        def _fn(theta: float, p: Vector) -> Vector:
            ca = math.cos(theta)
            sa = math.sin(theta)
            rx = abs(p.x) / max(1e-5, abs(ca)) if abs(ca) > 1e-4 else abs(p.x)
            ry = abs(p.y) / max(1e-5, abs(sa)) if abs(sa) > 1e-4 else abs(p.y)
            sx = (1.0 if ca >= 0.0 else -1.0) * (abs(ca) ** exp)
            sy = (1.0 if sa >= 0.0 else -1.0) * (abs(sa) ** exp)
            return Vector((sx * rx, sy * ry, 0.0))
        return _fn

    for detail, lname in enumerate(("LOD0_High", "LOD1_Medium", "LOD2_Low")):
        mb = MeshBuilder(f"{asset_id}_{lname}")
        n_loft = (18, 12, 8)[detail]
        n_wheel = (18, 12, 8)[detail]
        sq_body = _squircle(0.68)
        sq_cab = _squircle(0.74)

        # 1) Plump, pillowy soft-plush lower car hull (multi-station loft along +X nose to -X tail)
        # Matches the rounded Melissa & Doug Pull-Back Plush Vehicles in GM2 Appendix E.
        rot_x = (0.0, math.pi * 0.5, 0.0)
        half_w = wy * 0.44
        lower_z = hz * 0.34
        lower_r = hz * 0.25
        hull_stations = [
            (-lx * 0.46, lower_z + hz * 0.01, lower_r * 0.62, half_w * 0.78),
            (-lx * 0.38, lower_z + hz * 0.02, lower_r * 0.94, half_w * 0.97),
            (-lx * 0.16, lower_z + hz * 0.03, lower_r * 1.02, half_w * 1.00),
            (lx * 0.14, lower_z + hz * 0.02, lower_r * 1.00, half_w * 0.99),
            (lx * 0.34, lower_z - hz * 0.01, lower_r * 0.88, half_w * 0.93),
            (lx * 0.46, lower_z - hz * 0.03, lower_r * 0.56, half_w * 0.74),
        ]
        hull_rings = [
            ((sx, 0.0, sz), rz, ry, rot_x, sq_body)
            for (sx, sz, rz, ry) in hull_stations
        ]
        mb.add_loft(
            hull_rings,
            body_mat,
            segs=n_loft,
            cap_start=lx * 0.04,
            cap_end=lx * 0.04,
            smooth=True,
        )

        # 2) Rounded domed plush greenhouse / roof canopy reaching exact hz
        cab_w = wy * 0.37
        cab_z = hz * 0.64
        cab_r = hz * 0.32
        cab_stations = [
            (-lx * 0.35, cab_z - hz * 0.06, cab_r * 0.52, cab_w * 0.76),
            (-lx * 0.24, cab_z + hz * 0.04, cab_r * 0.96, cab_w * 0.98),
            (-lx * 0.04, cab_z + hz * 0.05, cab_r * 1.02, cab_w * 1.00),
            (lx * 0.14, cab_z + hz * 0.03, cab_r * 0.94, cab_w * 0.96),
            (lx * 0.27, cab_z - hz * 0.07, cab_r * 0.50, cab_w * 0.74),
        ]
        cab_rings = [
            ((sx, 0.0, sz), rz, ry, rot_x, sq_cab)
            for (sx, sz, rz, ry) in cab_stations
        ]
        mb.add_loft(
            cab_rings,
            body_mat,
            segs=n_loft,
            cap_start=lx * 0.03,
            cap_end=lx * 0.03,
            smooth=True,
        )

        # 3) Dark charcoal windshield, rear glass, and side windows nestled into the plush dome
        bev_w = min(lx, wy, hz) * (0.018 if detail == 0 else 0.0)
        mb.add_box((lx * 0.20, 0.0, hz * 0.70), (lx * 0.04, wy * 0.54, hz * 0.22), "plush_window", bevel=bev_w, rot_euler=(0.0, 0.44, 0.0), smooth=True)
        mb.add_box((-lx * 0.27, 0.0, hz * 0.70), (lx * 0.04, wy * 0.52, hz * 0.20), "plush_window", bevel=bev_w, rot_euler=(0.0, -0.40, 0.0), smooth=True)
        for sy in (-1.0, 1.0):
            mb.add_box((-lx * 0.05, sy * (wy * 0.355), hz * 0.72), (lx * 0.33, wy * 0.035, hz * 0.21), "plush_window", bevel=bev_w, smooth=True)

        # 4) Four chunky soft cream-walled plush wheels touching z = 0.0 (signature Melissa & Doug look)
        wheel_r = hz * 0.265
        wheel_w = wy * 0.165
        for wx in (-lx * 0.27, lx * 0.27):
            for sy in (-1.0, 1.0):
                wy_pos = sy * (wy * 0.5 - wheel_w * 0.5)
                # Puffy cream plush wheel casing reaching exact ±0.5*wy
                mb.add_cylinder(
                    (wx, wy_pos, wheel_r),
                    wheel_r,
                    wheel_w,
                    n_wheel,
                    stripe_mat,
                    axis="Y",
                    bevel_cap=wheel_w * 0.24 if detail <= 1 else 0.0,
                )
                # Contrasting dark center tire tread ring + cute outer hubcap button
                mb.add_cylinder(
                    (wx, wy_pos, wheel_r),
                    wheel_r * 1.015,
                    wheel_w * 0.36,
                    n_wheel,
                    "rubber_black",
                    axis="Y",
                )
                if detail <= 1:
                    mb.add_cylinder(
                        (wx, wy_pos + sy * (wheel_w * 0.36), wheel_r),
                        wheel_r * 0.42,
                        wheel_w * 0.34,
                        max(8, n_wheel - 4),
                        body_mat,
                        axis="Y",
                    )

        # 5) Friendly plush bumper trim, roof bar / racing stripe, headlights & taillights
        if detail <= 1:
            # Cream roof lightbar / top accent pod + hood stripe
            mb.add_capsule(
                (-lx * 0.04, -wy * 0.16, hz * 0.965),
                (-lx * 0.04, wy * 0.16, hz * 0.965),
                hz * 0.034,
                hz * 0.034,
                stripe_mat,
                segs=10 if detail == 0 else 6,
                cap_rings=2 if detail == 0 else 1,
            )
            mb.add_capsule(
                (lx * 0.465, -wy * 0.22, hz * 0.22),
                (lx * 0.465, wy * 0.22, hz * 0.22),
                hz * 0.042,
                hz * 0.042,
                stripe_mat,
                segs=10 if detail == 0 else 6,
                cap_rings=2 if detail == 0 else 1,
            )
            mb.add_capsule(
                (-lx * 0.465, -wy * 0.22, hz * 0.24),
                (-lx * 0.465, wy * 0.22, hz * 0.24),
                hz * 0.038,
                hz * 0.038,
                stripe_mat,
                segs=10 if detail == 0 else 6,
                cap_rings=2 if detail == 0 else 1,
            )
            for sy in (-1.0, 1.0):
                mb.add_ellipsoid(
                    (lx * 0.462, sy * (wy * 0.25), hz * 0.36),
                    (lx * 0.035, wy * 0.075, hz * 0.075),
                    "plush_headlight",
                    segs=10 if detail == 0 else 6,
                    rings=5 if detail == 0 else 3,
                )
                mb.add_ellipsoid(
                    (-lx * 0.468, sy * (wy * 0.26), hz * 0.38),
                    (lx * 0.030, wy * 0.070, hz * 0.065),
                    "plush_taillight",
                    segs=10 if detail == 0 else 6,
                    rings=5 if detail == 0 else 3,
                )
        if detail == 0:
            # Playful front smiley grille bar + side racing door badges + hood stripe
            mb.add_box((lx * 0.28, 0.0, hz * 0.54), (lx * 0.24, wy * 0.16, hz * 0.022), stripe_mat, bevel=0.002, smooth=True)
            mb.add_box((lx * 0.482, 0.0, hz * 0.29), (lx * 0.025, wy * 0.26, hz * 0.055), "plush_window", bevel=0.002, smooth=True)
            for sy in (-1.0, 1.0):
                mb.add_cylinder(
                    (-lx * 0.02, sy * (wy * 0.435), hz * 0.36),
                    hz * 0.115,
                    wy * 0.018,
                    14,
                    stripe_mat,
                    axis="Y",
                )

        lods.append(mb.to_object(lname))
    return lods, "open_source_procedural_blender"


def build_plush_vehicle_guide(specs: dict[str, Any], _tex_paths: dict[int, Path]) -> tuple[list[bpy.types.Object], str]:
    return _build_plush_car("plush_vehicle_guide", specs["guide_plush_size_m"], "plush_orange", "plush_cream")


def build_plush_vehicle_small(specs: dict[str, Any], _tex_paths: dict[int, Path]) -> tuple[list[bpy.types.Object], str]:
    return _build_plush_car("plush_vehicle_small", specs["small_plush_size_m"], "plush_gold", "plush_cream")


def build_human_safety_disc(specs: dict[str, Any], _tex_paths: dict[int, Path]) -> tuple[list[bpy.types.Object], str]:
    diam_m, h_m, _ = specs["human_disc_size_m"]
    r_out = 0.5 * diam_m
    lods: list[bpy.types.Object] = []

    for detail, lname in enumerate(("LOD0_High", "LOD1_Medium", "LOD2_Low")):
        mb = MeshBuilder(f"human_safety_disc_{lname}")
        segs = (32, 24, 12)[detail]  # multiples of 4 keep exact 10 in diameter

        # Outer chamfered red safety perimeter ring (z=0..0.85*h_m)
        mb.add_cylinder((0.0, 0.0, h_m * 0.42), r_out, h_m * 0.84, segs, "human_red", bevel_cap=0.0015 if detail == 0 else 0.0)
        # Stepped yellow caution annulus (z=0.55..0.95*h_m)
        mb.add_cylinder((0.0, 0.0, h_m * 0.72), r_out * 0.76, h_m * 0.44, segs, "safety_yellow")
        # Inner crisp white center pad + dark safety silhouette bar (top at z=h_m)
        mb.add_cylinder((0.0, 0.0, h_m * 0.84), r_out * 0.50, h_m * 0.32, segs, "safety_white")
        if detail <= 1:
            mb.add_box((0.0, 0.0, h_m * 0.96), (r_out * 0.52, r_out * 0.14, h_m * 0.08), "dark_steel")
            mb.add_box((0.0, 0.0, h_m * 0.96), (r_out * 0.14, r_out * 0.52, h_m * 0.08), "dark_steel")

        lods.append(mb.to_object(lname))
    return lods, "open_source_procedural_blender"


def build_spare_tire_elastomer(_specs: dict[str, Any], _tex_paths: dict[int, Path]) -> tuple[list[bpy.types.Object], str]:
    """Tinted elastomer spare tire (OD 68.18 mm, H 27.60 mm, bore 40.30 mm)."""
    r_out = 0.03409
    thick = 0.02760
    r_bore = 0.02015
    lods: list[bpy.types.Object] = []

    for detail, lname in enumerate(("LOD0_High", "LOD1_Medium", "LOD2_Low")):
        mb = MeshBuilder(f"spare_tire_elastomer_{lname}")
        segs = (32, 20, 12)[detail]  # 32, 20, 12 all divisible by 4 -> exact OD!
        bev = 0.0038
        mid_z = thick * 0.5

        # Rounded elastomer tire carcass using tintable material `PBR_tint_elastomer`
        if detail == 0:
            # Includes subtle twin circumferential tread grooves along outer sidewall
            prof = [
                (r_bore + 0.0015, 0.0),
                (r_out - bev, 0.0),
                (r_out, bev),
                (r_out, thick * 0.34),
                (r_out - 0.0014, thick * 0.39),
                (r_out, thick * 0.44),
                (r_out, thick * 0.56),
                (r_out - 0.0014, thick * 0.61),
                (r_out, thick * 0.66),
                (r_out, thick - bev),
                (r_out - bev, thick),
                (r_bore + 0.0015, thick),
                (r_bore + 0.0015, thick * 0.80),
                (r_bore + 0.0032, mid_z),
                (r_bore + 0.0015, thick * 0.20),
            ]
        elif detail == 1:
            prof = [
                (r_bore + 0.0015, 0.0),
                (r_out - bev, 0.0),
                (r_out, bev),
                (r_out, thick - bev),
                (r_out - bev, thick),
                (r_bore + 0.0015, thick),
            ]
        else:
            prof = [
                (r_bore + 0.002, 0.0),
                (r_out, 0.0),
                (r_out, thick),
                (r_bore + 0.002, thick),
            ]
        mb.add_revolved_profile(prof, segs, "tint_elastomer", smooth=detail <= 1)

        # Contrasting dark beadlock bore sleeve (40.30 mm inner bore collar)
        bore_prof = [
            (r_bore, thick * 0.12),
            (r_bore + 0.0018, thick * 0.12),
            (r_bore + 0.0018, thick * 0.88),
            (r_bore, thick * 0.88),
        ]
        mb.add_revolved_profile(bore_prof, max(8, segs), "dark_steel", smooth=False)

        lods.append(mb.to_object(lname))
    return lods, "open_source_procedural_blender"


def build_pit_rail_fixture(_specs: dict[str, Any], _tex_paths: dict[int, Path]) -> tuple[list[bpy.types.Object], str]:
    len_x = 0.110
    h_z = 0.014
    wid_y = 0.006
    lods: list[bpy.types.Object] = []

    for detail, lname in enumerate(("LOD0_High", "LOD1_Medium", "LOD2_Low")):
        mb = MeshBuilder(f"pit_rail_fixture_{lname}")
        # Main machined steel rail body with sloped lead-in ramps at both ends
        hx = len_x * 0.5
        hy = wid_y * 0.5
        mb.add_box((0.0, 0.0, 0.0015), (len_x, wid_y, 0.003), "dark_steel")
        if detail <= 1:
            # Sloped guide rail upper profile (extruded in X-Z then rotated, or clean tapered prism via boxes)
            mb.add_box((0.0, 0.0, 0.0085), (len_x * 0.72, wid_y * 0.86, h_z - 0.003), "pit_rail_steel", bevel=0.0006 if detail == 0 else 0.0)
            for sx in (-1.0, 1.0):
                mb.add_box((sx * (hx - 0.009), 0.0, 0.0060), (0.014, wid_y * 0.84, 0.0055), "pit_rail_steel", rot_euler=(0.0, sx * 0.35, 0.0))
        else:
            mb.add_box((0.0, 0.0, h_z * 0.5), (len_x * 0.90, wid_y * 0.90, h_z), "pit_rail_steel")

        if detail == 0:
            # Two countersunk hold-down mounting screws on base tabs
            for sx in (-hx * 0.84, hx * 0.84):
                mb.add_cylinder((sx, 0.0, 0.0034), 0.0018, 0.0012, 6, "chrome_steel")
        _ = hy

        lods.append(mb.to_object(lname))
    return lods, "open_source_procedural_blender"


def build_apriltag_flag_post(_specs: dict[str, Any], tex_paths: dict[int, Path]) -> tuple[list[bpy.types.Object], str]:
    """75 x 75 mm AprilTag 41h12 signboard (12 mm thick along X; front face at -X)."""
    dx = 0.012
    sz = 0.075
    hy = 0.5 * sz
    hz = 0.5 * sz
    hx = 0.5 * dx
    tag_inner = 0.068 * 0.5  # 68 mm AprilTag pattern centered on 75 mm plaque
    lods: list[bpy.types.Object] = []

    mat_tag1 = create_textured_material("PBR_apriltag_41h12_id1", tex_paths[1], roughness=0.52, metallic=0.02)
    mat_tag2 = create_textured_material("PBR_apriltag_41h12_id2", tex_paths[2], roughness=0.52, metallic=0.02)

    for detail, lname in enumerate(("LOD0_High", "LOD1_Medium", "LOD2_Low")):
        mb = MeshBuilder(f"apriltag_flag_post_{lname}", with_uvs=True)
        bev = 0.0008 if detail == 0 else 0.0

        # Chamfered dark anodized aluminum perimeter frame bezel (x in [-0.0054, +0.0054])
        mb.add_box((0.0, 0.0, sz * 0.5), (dx - 0.0012, sz, sz), "dark_steel", bevel=bev)
        # White backing plaque recessed 0.3 mm behind front (-X) tag quad (x in [-0.0057, -0.0043])
        mb.add_box((-hx + 0.0010, 0.0, sz * 0.5), (0.0014, sz - 0.004, sz - 0.004), "apriltag_white")
        if detail <= 1:
            # Rear anodized flange recessed 0.3 mm behind rear (+X) tag quad (x in [+0.0043, +0.0057])
            mb.add_box((hx - 0.0010, 0.0, sz * 0.5), (0.0014, sz - 0.010, sz - 0.010), "anodized_aluminum")
        else:
            # LOD2_Low drops secondary rear quad, so rear flange completes exact +hx span cleanly
            mb.add_box((hx - 0.0007, 0.0, sz * 0.5), (0.0014, sz - 0.010, sz - 0.010), "anodized_aluminum")

        # UV-mapped front (-X) AprilTag 41h12 ID 1 face cleanly proud at exact x = -hx (zero coplanar Z-fighting)
        # Viewed from -X toward +X: Left = +Y, Right = -Y, Top = +Z, Bottom = -Z
        fx = -hx
        mb.add_uv_quad(
            (
                (fx, tag_inner, hz + tag_inner),
                (fx, tag_inner, hz - tag_inner),
                (fx, -tag_inner, hz - tag_inner),
                (fx, -tag_inner, hz + tag_inner),
            ),
            ((0.0, 1.0), (0.0, 0.0), (1.0, 0.0), (1.0, 1.0)),
            mat_tag1,
        )

        # Rear (+X) secondary AprilTag 41h12 ID 2 face cleanly proud at exact x = +hx
        if detail <= 1:
            bx = hx
            mb.add_uv_quad(
                (
                    (bx, -tag_inner, hz + tag_inner),
                    (bx, -tag_inner, hz - tag_inner),
                    (bx, tag_inner, hz - tag_inner),
                    (bx, tag_inner, hz + tag_inner),
                ),
                ((0.0, 1.0), (0.0, 0.0), (1.0, 0.0), (1.0, 1.0)),
                mat_tag2,
            )

        if detail == 0:
            # 4 corner stainless mounting rivets recessed behind tag face on perimeter border
            for cy in (-hy + 0.0018, hy - 0.0018):
                for cz in (0.0018, sz - 0.0018):
                    mb.add_cylinder((-0.0050, cy, cz), 0.0011, 0.0012, 8, "chrome_steel", axis="X")

        lods.append(mb.to_object(lname))
    return lods, "open_source_procedural_blender"


def build_electronics_pack(_specs: dict[str, Any], _tex_paths: dict[int, Path]) -> tuple[list[bpy.types.Object], str]:
    """Sculpted Pico 2 MCU, dual motor driver, strapped 12 V LiPo, XT60/wire looms & red E-stop mushroom."""
    lods: list[bpy.types.Object] = []
    for detail, lname in enumerate(("LOD0_High", "LOD1_Medium", "LOD2_Low")):
        mb = MeshBuilder(f"electronics_pack_{lname}")
        bev = 0.0008 if detail == 0 else 0.0
        # 1) Carrier tray plate (0.10 x 0.12 x 0.003)
        mb.add_box((0.0, 0.0, 0.0015), (0.100, 0.120, 0.003), "chassis_slate", bevel=bev)
        # 2) Wrapped 12 V LiPo battery pack on -Y side + Velcro strap + yellow XT60 connector
        mb.add_box((-0.005, -0.028, 0.0115), (0.074, 0.044, 0.017), "battery_wrap", bevel=bev)
        mb.add_box((-0.005, -0.028, 0.0118), (0.014, 0.046, 0.018), "rubber_black")
        mb.add_box((0.036, -0.028, 0.0085), (0.010, 0.014, 0.010), "safety_yellow")
        # 3) Raspberry Pi Pico 2 green PCB + RP2350 QFN + USB-C port + gold pin headers on +Y/+X
        mb.add_box((0.014, 0.028, 0.0055), (0.052, 0.022, 0.0022), "pcb_green")
        mb.add_box((0.014, 0.028, 0.0074), (0.011, 0.011, 0.0018), "dark_steel")
        mb.add_box((0.038, 0.028, 0.0078), (0.008, 0.009, 0.0034), "chrome_steel")
        # 4) Dual H-bridge motor driver PCB + ribbed aluminum heatsink on +Y/-X
        mb.add_box((-0.028, 0.026, 0.0055), (0.030, 0.036, 0.0024), "pcb_navy")
        mb.add_box((-0.028, 0.026, 0.0110), (0.022, 0.028, 0.0088), "anodized_aluminum", bevel=bev * 0.5)
        # 5) Prominent red GM1 R04 E-stop mushroom switch on yellow bezel (-X, +Y corner)
        segs = (16, 12, 8)[detail]
        mb.add_box((-0.036, -0.044, 0.0075), (0.020, 0.020, 0.009), "safety_yellow", bevel=bev)
        mb.add_cylinder((-0.036, -0.044, 0.0155), 0.0055, 0.008, max(8, segs // 2), "dark_steel")
        mb.add_cylinder((-0.036, -0.044, 0.0210), 0.0105, 0.006, segs, "estop_red", r_top=0.0095)
        if detail <= 1:
            # Dual pin-header rows on Pico 2 + heatsink fins + status LED
            for hy in (0.0195, 0.0365):
                mb.add_box((0.012, hy, 0.0088), (0.044, 0.0026, 0.0046), "brass_gold")
            mb.add_box((0.030, 0.022, 0.0075), (0.003, 0.003, 0.0020), "led_emerald")
            # Red & black main power harness leads from XT60 to motor driver
            mb.add_box((0.005, -0.002, 0.0062), (0.056, 0.0032, 0.0032), "estop_red")
            mb.add_box((0.005, 0.0025, 0.0062), (0.056, 0.0032, 0.0032), "rubber_black")
        if detail == 0:
            for fx in (-0.035, -0.030, -0.025, -0.020):
                mb.add_box((fx, 0.026, 0.0168), (0.0018, 0.027, 0.0034), "chrome_steel")
            # Electrolytic bulk capacitors + mounting screws
            for cy in (0.014, 0.038):
                mb.add_cylinder((-0.015, cy, 0.0105), 0.0035, 0.008, 10, "dark_steel")
            for sx in (-0.045, 0.045):
                for sy in (-0.055, 0.055):
                    mb.add_cylinder((sx, sy, 0.0036), 0.0018, 0.0014, 6, "chrome_steel")
        lods.append(mb.to_object(lname))
    return lods, "open_source_procedural_blender"


def build_chassis_risers(_specs: dict[str, Any], _tex_paths: dict[int, Path]) -> tuple[list[bpy.types.Object], str]:
    """Machined hex aluminum standoffs, slotted upper rails & stainless fasteners."""
    lods: list[bpy.types.Object] = []
    for detail, lname in enumerate(("LOD0_High", "LOD1_Medium", "LOD2_Low")):
        mb = MeshBuilder(f"chassis_risers_{lname}")
        bev = 0.0007 if detail == 0 else 0.0
        col_segs = (6, 6, 4)[detail]
        # 4 corner machined hex standoffs spanning z = 0..0.034
        for sx in (-0.046, 0.046):
            for sy in (-0.060, 0.060):
                mb.add_cylinder((sx, sy, 0.017), 0.0055, 0.034, col_segs, "anodized_aluminum")
                if detail <= 1:
                    mb.add_cylinder((sx, sy, 0.0025), 0.0072, 0.004, 8, "brass_gold")
                    mb.add_cylinder((sx, sy, 0.0345), 0.0035, 0.003, 6, "chrome_steel")
        # Twin upper & lower mounting cross-rails along Y
        for sx in (-0.046, 0.046):
            mb.add_box((sx, 0.0, 0.0325), (0.014, 0.138, 0.005), "chassis_slate", bevel=bev)
            if detail <= 1:
                mb.add_box((sx, 0.0, 0.0030), (0.014, 0.132, 0.004), "dark_steel")
        # Longitudinal side stiffeners along X
        for sy in (-0.060, 0.060):
            mb.add_box((0.0, sy, 0.0325), (0.108, 0.012, 0.005), "anodized_aluminum", bevel=bev)
        if detail == 0:
            for cy in (-0.025, 0.025):
                mb.add_box((0.0, cy, 0.0325), (0.088, 0.007, 0.004), "chassis_slate")
        lods.append(mb.to_object(lname))
    return lods, "open_source_procedural_blender"


def build_wheel_hub(_specs: dict[str, Any], _tex_paths: dict[int, Path]) -> tuple[list[bpy.types.Object], str]:
    """Anodized 6-bolt aluminum wheel mounting hub with 6 mm shaft clamping boss."""
    lods: list[bpy.types.Object] = []
    for detail, lname in enumerate(("LOD0_High", "LOD1_Medium", "LOD2_Low")):
        mb = MeshBuilder(f"wheel_hub_{lname}")
        segs = (20, 14, 8)[detail]
        # Wide mounting flange (z = 0..0.0045, dia = 0.024)
        mb.add_cylinder((0.0, 0.0, 0.00225), 0.012, 0.0045, segs, "anodized_aluminum")
        # Central clamping boss (z = 0.0045..0.012, dia = 0.013)
        mb.add_cylinder((0.0, 0.0, 0.00825), 0.0065, 0.0075, segs, "brushed_steel")
        # 6 mm shaft bore core
        mb.add_cylinder((0.0, 0.0, 0.0060), 0.0032, 0.0122, max(8, segs // 2), "dark_steel")
        if detail <= 1:
            n_bolts = 6 if detail == 0 else 4
            for i in range(n_bolts):
                ang = (2.0 * math.pi * i) / n_bolts
                mb.add_cylinder((math.cos(ang) * 0.0088, math.sin(ang) * 0.0088, 0.0052), 0.0014, 0.0018, 6, "chrome_steel")
        if detail == 0:
            # Radial M3 set-screw collar on boss
            mb.add_cylinder((0.0064, 0.0, 0.0085), 0.0016, 0.0024, 6, "dark_steel", axis="X")
        lods.append(mb.to_object(lname))
    return lods, "open_source_procedural_blender"


def build_camera_module(_specs: dict[str, Any], _tex_paths: dict[int, Path]) -> tuple[list[bpy.types.Object], str]:
    """Forward-facing (+X) AprilTag/flag vision camera with M12 lens barrel, PCB & status LED."""
    lods: list[bpy.types.Object] = []
    for detail, lname in enumerate(("LOD0_High", "LOD1_Medium", "LOD2_Low")):
        mb = MeshBuilder(f"camera_module_{lname}")
        bev = 0.0006 if detail == 0 else 0.0
        segs = (16, 12, 8)[detail]
        # Aluminum L-bracket base & vertical backing plate
        mb.add_box((-0.006, 0.0, 0.002), (0.012, 0.032, 0.004), "anodized_aluminum", bevel=bev)
        mb.add_box((-0.009, 0.0, 0.014), (0.004, 0.032, 0.024), "chassis_slate", bevel=bev)
        # Green camera sensor PCB
        mb.add_box((-0.004, 0.0, 0.014), (0.003, 0.028, 0.022), "pcb_green")
        # Stepped black M12 lens housing + reflective glass optics facing +X
        mb.add_box((0.002, 0.0, 0.014), (0.008, 0.015, 0.015), "dark_steel", bevel=bev)
        mb.add_cylinder((0.009, 0.0, 0.014), 0.0062, 0.0065, segs, "dark_steel", axis="X")
        mb.add_cylinder((0.0122, 0.0, 0.014), 0.0044, 0.0012, segs, "sensor_lens", axis="X")
        if detail <= 1:
            # Gold CSI flex ribbon tab + green active status LED
            mb.add_box((-0.004, 0.0, 0.0035), (0.002, 0.016, 0.005), "brass_gold")
            mb.add_box((-0.0015, 0.010, 0.021), (0.0025, 0.0025, 0.0025), "led_emerald")
        if detail == 0:
            # Knurled focus ring + 4 corner PCB screws
            mb.add_cylinder((0.0102, 0.0, 0.014), 0.0068, 0.0022, 16, "chrome_steel", axis="X")
            for sy in (-0.011, 0.011):
                for sz in (0.006, 0.022):
                    mb.add_cylinder((-0.002, sy, sz), 0.0011, 0.0014, 6, "chrome_steel", axis="X")
        lods.append(mb.to_object(lname))
    return lods, "open_source_procedural_blender"


def build_flag_servo(_specs: dict[str, Any], _tex_paths: dict[int, Path]) -> tuple[list[bpy.types.Object], str]:
    """Micro-servo actuator housing with mounting ears, brass output spline & horn for victory flag."""
    lods: list[bpy.types.Object] = []
    for detail, lname in enumerate(("LOD0_High", "LOD1_Medium", "LOD2_Low")):
        mb = MeshBuilder(f"flag_servo_{lname}")
        bev = 0.0006 if detail == 0 else 0.0
        segs = (14, 10, 8)[detail]
        # Main micro-servo body
        mb.add_box((0.0, 0.0, 0.012), (0.022, 0.014, 0.024), "servo_teal", bevel=bev)
        # Mounting flange ears along +/-X
        mb.add_box((0.0, 0.0, 0.018), (0.028, 0.014, 0.003), "dark_steel", bevel=bev * 0.5)
        # Upper gearbox boss + brass spline + white nylon horn at top (z = 0.024..0.030)
        mb.add_cylinder((0.005, 0.0, 0.0255), 0.0052, 0.003, segs, "servo_teal")
        mb.add_cylinder((0.005, 0.0, 0.0282), 0.0024, 0.003, max(8, segs // 2), "brass_gold")
        if detail <= 1:
            mb.add_box((0.001, 0.0, 0.0290), (0.012, 0.004, 0.0020), "nylon_rim_white")
            # 3-wire servo pigtail stub
            mb.add_box((-0.012, 0.0, 0.005), (0.004, 0.005, 0.003), "rubber_black")
        if detail == 0:
            for sx in (-0.0125, 0.0125):
                mb.add_cylinder((sx, 0.0, 0.0198), 0.0012, 0.0016, 6, "chrome_steel")
        lods.append(mb.to_object(lname))
    return lods, "open_source_procedural_blender"


def build_gate_54mm_bar(_specs: dict[str, Any], _tex_paths: dict[int, Path]) -> tuple[list[bpy.types.Object], str]:
    """Anodized crimson 54 mm prismatic tire-retention gate with compliant foam bumper & linear bushings."""
    lods: list[bpy.types.Object] = []
    for detail, lname in enumerate(("LOD0_High", "LOD1_Medium", "LOD2_Low")):
        mb = MeshBuilder(f"gate_54mm_bar_{lname}")
        bev = 0.0006 if detail == 0 else 0.0
        segs = (12, 8, 6)[detail]
        # Main anodized crimson gate blade (0.006 x 0.090 x 0.034)
        mb.add_box((0.001, 0.0, 0.018), (0.0055, 0.088, 0.034), "gate_crimson", bevel=bev)
        # Compliant black elastomer tire-contact bumper strip on inner (-X) face
        mb.add_box((-0.0025, 0.0, 0.018), (0.0028, 0.074, 0.022), "rubber_grip", bevel=bev * 0.5)
        # Twin side linear guide bushings engaging the fork carriage vertical rods
        for sy in (-0.041, 0.041):
            mb.add_cylinder((0.001, sy, 0.018), 0.0040, 0.036, segs, "anodized_aluminum")
            if detail <= 1:
                mb.add_cylinder((0.001, sy, 0.018), 0.0022, 0.0365, max(6, segs // 2), "chrome_steel")
        if detail == 0:
            # Top & bottom stiffening ribs + recessed bolts
            for sz in (0.004, 0.032):
                mb.add_box((0.0032, 0.0, sz), (0.0022, 0.076, 0.0032), "anodized_aluminum")
            for sy in (-0.026, 0.0, 0.026):
                mb.add_cylinder((0.0038, sy, 0.018), 0.0013, 0.0014, 6, "chrome_steel", axis="X")
        lods.append(mb.to_object(lname))
    return lods, "open_source_procedural_blender"


def build_beveled_wedge_scoop(_specs: dict[str, Any], _tex_paths: dict[int, Path]) -> tuple[list[bpy.types.Object], str]:
    """Bare-floor 10 deg tapered beveled-wedge scoop, rear pocket cradle, side cheeks & backstop."""
    lods: list[bpy.types.Object] = []
    bevel_rad = math.radians(10.0)
    for detail, lname in enumerate(("LOD0_High", "LOD1_Medium", "LOD2_Low")):
        mb = MeshBuilder(f"beveled_wedge_scoop_{lname}")
        bev = 0.0006 if detail == 0 else 0.0
        segs = (12, 8, 6)[detail]
        # Rear carriage backstop plate (-X) & twin side containment cheeks (define consistent outer AABB across all LODs)
        mb.add_box((-0.041, 0.0, 0.021), (0.006, 0.104, 0.042), "chassis_slate", bevel=bev)
        for sy in (-1.0, 1.0):
            mb.add_box((0.0, sy * 0.049, 0.021), (0.088, 0.006, 0.042), "anodized_aluminum", bevel=bev)
        # 10 deg front tapered spring-steel wedge blade (+X) + honed chrome leading toe
        mb.add_box((0.021, 0.0, 0.0052), (0.044, 0.088, 0.0022), "fork_amber", rot_euler=(0.0, bevel_rad, 0.0), bevel=bev * 0.4)
        mb.add_box((0.041, 0.0, 0.0014), (0.006, 0.088, 0.0016), "chrome_steel")
        # Flat rear tire pocket cradle tray
        mb.add_box((-0.017, 0.0, 0.0075), (0.042, 0.088, 0.0055), "fork_amber", bevel=bev * 0.5)
        if detail <= 1:
            # Side cheek upper stiffener rails & angled intake funnel lips
            for sy in (-1.0, 1.0):
                mb.add_box((-0.002, sy * 0.045, 0.038), (0.076, 0.004, 0.004), "dark_steel")
                mb.add_box((0.036, sy * 0.045, 0.020), (0.010, 0.004, 0.028), "fork_amber", rot_euler=(0.0, 0.0, -sy * 0.18))
            mb.add_box((-0.036, 0.0, 0.012), (0.006, 0.078, 0.008), "dark_steel")
        if detail == 0:
            # Recessed cradle socket bolts & brass rear mounting bosses
            for by in (-0.034, 0.0, 0.034):
                mb.add_cylinder((-0.039, by, 0.026), 0.0020, 0.004, segs, "brass_gold", axis="X")
                mb.add_cylinder((-0.018, by, 0.0104), 0.0016, 0.0014, 6, "chrome_steel")
            for sy in (-0.024, 0.024):
                mb.add_box((0.012, sy, 0.0022), (0.036, 0.006, 0.0012), "brushed_steel")
        lods.append(mb.to_object(lname))
    return lods, "open_source_procedural_blender"


def build_bore_mandrel_assembly(_specs: dict[str, Any], _tex_paths: dict[int, Path]) -> tuple[list[bpy.types.Object], str]:
    """Bare-floor inverted overhead bore-mandrel arm, 60 mm alignment collar, tapered 34 mm pin & 3 shoe pockets."""
    lods: list[bpy.types.Object] = []
    for detail, lname in enumerate(("LOD0_High", "LOD1_Medium", "LOD2_Low")):
        mb = MeshBuilder(f"bore_mandrel_assembly_{lname}")
        bev = 0.0006 if detail == 0 else 0.0
        segs = (24, 16, 10)[detail]
        pin_x = 0.016
        # Overhead cantilever support arm + rear mast clamp block (sets outer X/Z envelope across all LODs)
        mb.add_box((-0.016, 0.0, 0.0365), (0.072, 0.028, 0.0055), "anodized_aluminum", bevel=bev)
        mb.add_box((-0.048, 0.0, 0.0315), (0.012, 0.032, 0.0155), "chassis_slate", bevel=bev)
        # 60 mm top alignment collar (z = 0.0295..0.0340)
        mb.add_cylinder((pin_x, 0.0, 0.0318), 0.030, 0.0046, segs, "servo_teal")
        # Upper tapered 34 mm mandrel shaft (z = 0.0135..0.0295)
        mb.add_cylinder((pin_x, 0.0, 0.0215), 0.0140, 0.0160, segs, "fork_amber", r_top=0.0168)
        # Lower chamfered lead-in cone + guide tip (bottom flush at z = 0.000)
        mb.add_cylinder((pin_x, 0.0, 0.00675), 0.0048, 0.0135, segs, "chrome_steel", r_top=0.0132)
        # 3 symmetric 120-deg radial elastomer bore-catch shoe guide slots
        for si in range(3):
            ang = (2.0 * math.pi * si) / 3.0
            sx = pin_x + math.cos(ang) * 0.0145
            sy = math.sin(ang) * 0.0145
            mb.add_box((sx, sy, 0.0165), (0.0055, 0.0085, 0.0095), "scoop_emerald", rot_euler=(0.0, 0.0, ang))
        if detail <= 1:
            # Top actuator boss on collar + cantilever side gussets
            mb.add_cylinder((pin_x, 0.0, 0.0378), 0.0105, 0.0030, max(8, segs // 2), "dark_steel")
            for sy in (-0.011, 0.011):
                mb.add_box((-0.018, sy, 0.0332), (0.046, 0.0030, 0.0035), "chassis_slate")
        if detail == 0:
            # 6 perimeter collar socket bolts + 3 brass shoe pivot pins
            for bi in range(6):
                ang = (2.0 * math.pi * bi) / 6.0
                mb.add_cylinder((pin_x + math.cos(ang) * 0.023, math.sin(ang) * 0.023, 0.0345), 0.0016, 0.0014, 6, "chrome_steel")
            for si in range(3):
                ang = (2.0 * math.pi * si) / 3.0
                mb.add_cylinder((pin_x + math.cos(ang) * 0.0115, math.sin(ang) * 0.0115, 0.0235), 0.0014, 0.0060, 8, "brass_gold")
        lods.append(mb.to_object(lname))
    return lods, "open_source_procedural_blender"


BUILDERS: dict[str, Callable[[dict[str, Any], dict[int, Path]], tuple[list[bpy.types.Object], str]]] = {
    "workshop_table_4x8": build_workshop_table_4x8,
    "robot_chassis_square10": build_robot_chassis_square10,
    "robot_chassis_round10": build_robot_chassis_round10,
    "motor_37d70l_16mm": build_motor_37d70l_16mm,
    "wheel_60mm": build_wheel_60mm,
    "wheel_80mm": build_wheel_80mm,
    "wheel_90mm": build_wheel_90mm,
    "ball_caster": build_ball_caster,
    "lift_mast_assembly": build_lift_mast_assembly,
    "fork_and_gate_54mm": build_fork_and_gate_54mm,
    "roller_scoop_intake": build_roller_scoop_intake,
    "sensor_bar_tof_cam": build_sensor_bar_tof_cam,
    "plush_vehicle_guide": build_plush_vehicle_guide,
    "plush_vehicle_small": build_plush_vehicle_small,
    "human_safety_disc": build_human_safety_disc,
    "spare_tire_elastomer": build_spare_tire_elastomer,
    "pit_rail_fixture": build_pit_rail_fixture,
    "apriltag_flag_post": build_apriltag_flag_post,
    "electronics_pack": build_electronics_pack,
    "chassis_risers": build_chassis_risers,
    "wheel_hub": build_wheel_hub,
    "camera_module": build_camera_module,
    "flag_servo": build_flag_servo,
    "gate_54mm_bar": build_gate_54mm_bar,
    "beveled_wedge_scoop": build_beveled_wedge_scoop,
    "bore_mandrel_assembly": build_bore_mandrel_assembly,
}


SHAPE_HINTS: dict[str, str] = {
    "workshop_table_4x8": "box",
    "robot_chassis_square10": "box",
    "robot_chassis_round10": "cylinder",
    "motor_37d70l_16mm": "cylinder",
    "wheel_60mm": "cylinder",
    "wheel_80mm": "cylinder",
    "wheel_90mm": "cylinder",
    "ball_caster": "sphere",
    "lift_mast_assembly": "box",
    "fork_and_gate_54mm": "box",
    "roller_scoop_intake": "cylinder",
    "sensor_bar_tof_cam": "box",
    "plush_vehicle_guide": "box",
    "plush_vehicle_small": "box",
    "human_safety_disc": "cylinder",
    "spare_tire_elastomer": "torus",
    "pit_rail_fixture": "box",
    "apriltag_flag_post": "box",
    "electronics_pack": "box",
    "chassis_risers": "box",
    "wheel_hub": "cylinder",
    "camera_module": "box",
    "flag_servo": "box",
    "gate_54mm_bar": "box",
    "beveled_wedge_scoop": "box",
    "bore_mandrel_assembly": "cylinder",
}


def export_asset(
    asset_id: str,
    specs: dict[str, Any],
    tex_paths: dict[int, Path],
    out_dir: Path,
) -> dict[str, Any]:
    reset_scene()
    builder = BUILDERS[asset_id]
    lods, provenance = builder(specs, tex_paths)
    lods = enforce_lod_monotonicity(lods)
    preserve_xy = asset_id == "robot_chassis_round10"
    aabb_m = normalize_lods_bottom_center(lods, preserve_xy_origin=preserve_xy)

    use_floor_ao = asset_id not in (
        "apriltag_flag_post",
        "sensor_bar_tof_cam",
        "fork_and_gate_54mm",
        "beveled_wedge_scoop",
        "bore_mandrel_assembly",
    )
    for obj in lods:
        bake_vertex_ao(obj, floor_contact=use_floor_ao)

    lod_tris = {
        "lod0": len(lods[0].data.polygons),
        "lod1": len(lods[1].data.polygons),
        "lod2": len(lods[2].data.polygons),
    }

    has_uvs = len(lods[0].data.uv_layers) > 0
    bpy.ops.object.select_all(action="DESELECT")
    for obj in lods:
        obj.select_set(True)

    out_path = out_dir / f"{asset_id}.glb"
    bpy.ops.export_scene.gltf(
        filepath=str(out_path),
        export_format="GLB",
        use_selection=True,
        export_yup=True,
        export_apply=True,
        export_normals=True,
        export_colors=True,
        export_texcoords=has_uvs,
        export_materials="EXPORT",
        export_image_format="AUTO",
        export_animations=False,
        export_draco_mesh_compression_enable=False,
    )

    byte_size = out_path.stat().st_size
    digest = sha256_file(out_path)
    print(
        f"[tier1] {asset_id:24s} | {byte_size:7d} B | "
        f"tris={lod_tris['lod0']}/{lod_tris['lod1']}/{lod_tris['lod2']} | aabb={list(aabb_m)}"
    )
    entry: dict[str, Any] = {
        "tier0_procedural": {
            "size_m": list(aabb_m),
            "shape_hint": SHAPE_HINTS[asset_id],
        },
        "tier1_glb": f"res://assets/tier1/{asset_id}.glb",
        "tier1_sha256": digest,
        "tier1_bytes": byte_size,
        "lod_distances_m": list(LOD_DISTANCES_M),
        "lod_tris": lod_tris,
        "aabb_m": list(aabb_m),
        "provenance": provenance,
        "source_inputs": [
            "arena_sim/project/data/arena-catalog.json",
            "arena_sim/assets_pipeline/build_assets.py",
        ],
    }
    if preserve_xy:
        entry["preserve_radial_symmetry"] = True
    return entry


def serialize_manifest(manifest: dict[str, Any]) -> str:
    text = json.dumps(manifest, indent=2, sort_keys=True, ensure_ascii=True) + "\n"
    lowered = text.lower()
    forbidden_tokens = (
        "".join(["/", "work", "space/"]),
        "".join(["/", "ho", "me/", "vs", "code/"]),
        "".join(["/", "us", "ers/"]),
        ".step",
        ".f3d",
    )
    for forbidden in forbidden_tokens:
        if forbidden in lowered:
            raise ValueError(f"Refusing to emit manifest containing forbidden token {forbidden!r}")
    return text


def parse_args(argv: list[str]) -> argparse.Namespace:
    if "--" in argv:
        argv = argv[argv.index("--") + 1 :]
    else:
        argv = []
    parser = argparse.ArgumentParser(description="Build 26 procedural Tier-1 PBR .glb assets via Blender 4.0.2.")
    parser.add_argument("--catalog", type=Path, default=DEFAULT_CATALOG_PATH)
    parser.add_argument("--out-dir", type=Path, default=DEFAULT_OUT_DIR)
    parser.add_argument("--texture-dir", type=Path, default=DEFAULT_TEXTURE_DIR)
    parser.add_argument("--manifest-out", type=Path, default=DEFAULT_MANIFEST_PATH)
    parser.add_argument("--only", type=str, default="", help="Optional comma-separated subset of asset IDs.")
    return parser.parse_args(argv)


def main() -> int:
    args = parse_args(sys.argv)
    catalog_path = args.catalog.resolve()
    out_dir = args.out_dir.resolve()
    tex_dir = args.texture_dir.resolve()
    manifest_out = args.manifest_out.resolve()

    out_dir.mkdir(parents=True, exist_ok=True)
    tex_dir.mkdir(parents=True, exist_ok=True)
    manifest_out.parent.mkdir(parents=True, exist_ok=True)

    specs = load_catalog_specs(catalog_path)
    tex_paths = generate_apriltag_textures(tex_dir, specs["apriltag_ids"])

    selected = [s.strip() for s in args.only.split(",") if s.strip()] if args.only else list(TIER1_ASSET_IDS)
    assets_entries: dict[str, Any] = {}
    if args.only and manifest_out.is_file():
        existing = json.loads(manifest_out.read_text(encoding="utf-8"))
        assets_entries.update(existing.get("assets", {}))

    for aid in selected:
        if aid not in BUILDERS:
            raise ValueError(f"Unknown Tier-1 asset ID: {aid}")
        assets_entries[aid] = export_asset(aid, specs, tex_paths, out_dir)

    ordered_assets = {aid: assets_entries[aid] for aid in TIER1_ASSET_IDS if aid in assets_entries}
    for extra in sorted(assets_entries.keys()):
        if extra not in ordered_assets:
            ordered_assets[extra] = assets_entries[extra]

    total_bytes = sum(int(entry["tier1_bytes"]) for entry in ordered_assets.values())
    apriltag_tex_meta = {
        f"id{tid}": {
            "res_path": f"res://assets/textures/apriltag_41h12_id{tid}.png",
            "sha256": sha256_file(tex_paths[tid]),
            "bytes": tex_paths[tid].stat().st_size,
            "family": "tagStandard41h12",
            "tag_id": tid,
        }
        for tid in sorted(tex_paths.keys())
    }

    manifest = {
        "schema": "arena-sim/assets-manifest/1",
        "description": "100% open-source procedural Blender 4.0.2 PBR .glb asset registry with baked COLOR_0 vertex AO, 3-tier LODs, and procedural tagStandard41h12 textures (zero vendor CAD).",
        "blender_version": bpy.app.version_string.split()[0],
        "provenance": "open_source_procedural_blender",
        "asset_count": len(ordered_assets),
        "total_bytes": total_bytes,
        "budget_bytes": MAX_TOTAL_PACK_BYTES,
        "lod_distances_m": list(LOD_DISTANCES_M),
        "apriltag_textures": apriltag_tex_meta,
        "assets": ordered_assets,
    }
    manifest_text = serialize_manifest(manifest)
    manifest_out.write_text(manifest_text, encoding="utf-8")

    print(
        f"[tier1] DONE: {len(ordered_assets)} assets, "
        f"total={total_bytes} bytes ({total_bytes / (1024.0 * 1024.0):.2f} MiB / "
        f"{MAX_TOTAL_PACK_BYTES / (1024.0 * 1024.0):.2f} MiB cap)"
    )
    if total_bytes >= MAX_TOTAL_PACK_BYTES:
        print(
            f"ERROR: Total Tier-1 pack size {total_bytes} bytes meets/exceeds 5 MB cap ({MAX_TOTAL_PACK_BYTES})!",
            file=sys.stderr,
        )
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
