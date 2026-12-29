#!/usr/bin/env python3
"""Pre-flash dry-run verifier CLI for Pico 2 Flash Bundle ZIPs and staged flash dirs.

Supports three verification modes:
  * ``--bundle`` / ``--generate-from-godot``: unpacks any 10-entry (route) or 11-entry
    (+ ``rl_policy_sim_export.py``) Pico 2 Flash Bundle ZIP (<=1 MiB/entry, <=10 MiB
    total) in an isolated temp workspace, validates PKZIP entries without symlinks or
    traversal, enforces UTF-8 pure constant-assignment AST checks on ``*_sim_export.py``,
    runs ``tools/micropython_lint.py``, optionally writes a self-contained ``--stage-dir``
    (with ``flash_manifest.json`` SHA-256 digests) only when verification passes, and
    executes an isolated synthetic host ``FakeHal`` dry-run through
    ``firmware/pico2/main_v2.py`` (preflight -> E02 bench -> E03 ``main_v2.floor()`` ->
    mission, ``--max-steps`` in [1, 36000] defaulting to 120), emitting a
    ``pico2-bundle-verify/1`` JSON receipt.
  * ``--verify-stage``: verifies an existing ``--stage-dir`` (rejects symlinks and
    unexpected directories/files including bytecode, checks ``flash_manifest.json`` and
    firmware SHA-256 digests against ``firmware/pico2/*.py``, runs MicroPython lint and
    pure constant-assignment AST checks on ``*_sim_export.py``, and executes an isolated
    ``FakeHal`` dry-run importing ``host_tests.fakes`` before ``--verify-stage`` without
    ``firmware/pico2`` on ``sys.path``), emitting a ``pico2-stage-verify/1`` JSON receipt.

AI-agent-run synthetic host simulation only — NOT physical Pico 2 hardware, flashed
MicroPython, or competition-qualified robot validation.
"""
from __future__ import annotations

import argparse
import ast
import base64
import hashlib
import io
import json
import os
import pathlib
import re
import shutil
import stat
import subprocess
import sys
import tempfile
import tokenize
import zipfile
from typing import Any

REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
ARENA_SIM_DIR = REPO_ROOT / "arena_sim"
GODOT_PROJECT = ARENA_SIM_DIR / "project"
FIRMWARE_DIR = REPO_ROOT / "firmware"
PICO2_DIR = FIRMWARE_DIR / "pico2"
LINT_SCRIPT = REPO_ROOT / "tools" / "micropython_lint.py"

SCHEMA_VERSION = "pico2-bundle-verify/1"
FLASH_STAGE_SCHEMA = "pico2-flash-stage/1"
STAGE_VERIFY_SCHEMA = "pico2-stage-verify/1"
BASE_BUNDLE_ENTRIES = (
    "routes/enter.rt",
    "routes/lap.rt",
    "routes/to_pit_1.rt",
    "routes/to_pit_2.rt",
    "routes/to_pit_3.rt",
    "routes/exit_pit_1.rt",
    "routes/exit_pit_2.rt",
    "routes/exit_pit_3.rt",
    "field_tables_sim_export.py",
    "config_sim_export.py",
)
RL_BUNDLE_ENTRY = "rl_policy_sim_export.py"


SUBPROCESS_TIMEOUT_S = 60
INSTALL_GODOT_TIMEOUT_S = 600
MAX_DRY_RUN_STEPS = 36000
MAX_ZIP_ENTRY_BYTES = 1 * 1024 * 1024
MAX_ZIP_TOTAL_BYTES = 10 * 1024 * 1024

MAX_AST_DEPTH = 6
MAX_AST_EXPANDED_WEIGHT = MAX_ZIP_ENTRY_BYTES

_CODING_COOKIE_RE = re.compile(rb"^[ \t\f]*#.*?coding[:=][ \t]*([-_.a-zA-Z0-9]+)")
_SAFE_ID_RE = re.compile(r"^[A-Za-z0-9_-]+$")


def _sanitize_host_paths(text: str, *roots: pathlib.Path) -> str:
    out = text
    candidates: set[str] = set()
    for root in roots:
        raw_cands = [str(root.resolve())]
        if root.is_absolute():
            raw_cands.append(str(root))
        for cand in raw_cands:
            if cand and cand not in (".", "..", "/", "\\") and len(cand) >= 2:
                candidates.add(cand)
    for cand in sorted(candidates, key=len, reverse=True):
        out = out.replace(cand, "<redacted>")
    return out


def _format_proc_failure(proc: subprocess.CompletedProcess[str], *roots: pathlib.Path) -> str:
    err = _sanitize_host_paths((proc.stderr or "").strip(), *roots)
    out = _sanitize_host_paths((proc.stdout or "").strip(), *roots)
    if err and out:
        if len(err) + len(out) + 1 <= 400:
            return f"{out}\n{err}"
        err_tail = err[-280:]
        out_budget = max(0, 400 - len(err_tail) - 1)
        return f"{out[-out_budget:]}\n{err_tail}" if out_budget > 0 else err_tail
    return (err or out)[-400:]


def _script_error(proc: subprocess.CompletedProcess[str]) -> str:
    """The first GDScript runtime error of a Godot run and where it happened, or "".

    Such an error ends only the function it happens in. Godot carries on with default values, so it
    can still print a result and exit 0.
    """
    lines = f"{proc.stdout or ''}\n{proc.stderr or ''}".splitlines()
    at = next((i for i, line in enumerate(lines) if line.lstrip().startswith("SCRIPT ERROR:")), None)
    return "" if at is None else " ".join(line.strip() for line in lines[at : at + 2])


def _read_bounded_regular_file(
    fp: pathlib.Path,
    max_bytes: int,
    label: str,
    *redact_roots: pathlib.Path,
) -> tuple[bytes | None, str | None]:
    try:
        st = os.lstat(fp)
    except OSError as exc:
        return None, _sanitize_host_paths(f"Failed to stat {label}: {exc}", fp.parent, *redact_roots, REPO_ROOT)
    if stat.S_ISLNK(st.st_mode):
        return None, f"Symlink not permitted: {label}"
    if not stat.S_ISREG(st.st_mode):
        return None, f"Expected regular file: {label}"
    if st.st_size > max_bytes:
        return None, f"{label} exceeds {max_bytes} byte limit ({st.st_size} bytes)"
    try:
        with fp.open("rb") as fh:
            raw = fh.read(max_bytes + 1)
    except OSError as exc:
        return None, _sanitize_host_paths(f"Failed to read {label}: {exc}", fp.parent, *redact_roots, REPO_ROOT)
    if len(raw) > max_bytes:
        return None, f"{label} exceeded {max_bytes} byte limit during read"
    return raw, None


def _validate_dry_run_args(
    mode: str,
    assigned_box: int,
    max_steps: int,
    run_floor: bool,
    e03_log_out: pathlib.Path | None,
) -> None:
    if mode not in ("auto", "route", "rl"):
        raise ValueError(f"Unsupported mode {mode!r}; expected auto|route|rl")
    if assigned_box not in (1, 2, 3):
        raise ValueError(f"assigned_box must be 1, 2, or 3 (got {assigned_box})")
    if max_steps < 1 or max_steps > MAX_DRY_RUN_STEPS:
        raise ValueError(f"max_steps must be in [1, {MAX_DRY_RUN_STEPS}] (got {max_steps})")
    if not run_floor and e03_log_out is not None:
        raise ValueError("e03_log_out cannot be combined with run_floor=False")


def _path_within_dir(target: pathlib.Path, root: pathlib.Path) -> bool:
    try:
        return target.resolve().is_relative_to(root.resolve())
    except OSError:
        return False


def _assert_outputs_outside_dir(
    root_dir: pathlib.Path,
    named_paths: list[tuple[str, pathlib.Path | None]],
    root_label: str = "stage_dir",
) -> None:
    for name, path in named_paths:
        if path is not None and _path_within_dir(path, root_dir):
            raise ValueError(f"{name} cannot be placed inside {root_label}")


def _make_receipt(schema: str, ok: bool, errors: list[str], **extra: Any) -> dict[str, Any]:
    return {
        "schema": schema,
        "ok": ok,
        "synthetic_host_only": True,
        "not_flashed_on_hardware": True,
        **extra,
        "errors": errors,
    }


def _run_micropython_lint(
    target_dir: pathlib.Path, *redact_roots: pathlib.Path
) -> tuple[bool, str | None]:
    try:
        lres = subprocess.run(
            [sys.executable, "-I", str(LINT_SCRIPT), str(target_dir)],
            capture_output=True,
            text=True,
            check=False,
            timeout=SUBPROCESS_TIMEOUT_S,
        )
    except subprocess.TimeoutExpired:
        return False, f"MicroPython lint timed out after {SUBPROCESS_TIMEOUT_S}s"
    if lres.returncode == 0:
        return True, None
    detail = _format_proc_failure(lres, target_dir, *redact_roots, REPO_ROOT)
    return False, f"MicroPython lint failed: {detail}" if detail else "MicroPython lint failed"


def _const_expr_weight(
    node: ast.AST,
    defined_weights: dict[str, int],
    depth: int = 0,
) -> int | None:
    if depth > MAX_AST_DEPTH:
        return None
    if isinstance(node, ast.Constant):
        if node.value is None or isinstance(node.value, (bool, int, float)):
            return 1
        if isinstance(node.value, str):
            w = max(1, len(node.value))
            return w if w <= MAX_AST_EXPANDED_WEIGHT else None
        return None
    if isinstance(node, ast.UnaryOp):
        if (
            isinstance(node.op, (ast.UAdd, ast.USub))
            and isinstance(node.operand, ast.Constant)
            and isinstance(node.operand.value, (int, float))
            and not isinstance(node.operand.value, bool)
        ):
            return 1
        return None
    if isinstance(node, (ast.List, ast.Tuple, ast.Set)):
        total = 1
        for elt in node.elts:
            ew = _const_expr_weight(elt, defined_weights, depth + 1)
            if ew is None:
                return None
            total += 1 + ew
            if total > MAX_AST_EXPANDED_WEIGHT:
                return None
        return total
    if isinstance(node, ast.Dict):
        total = 1
        for k, v in zip(node.keys, node.values):
            if k is None:
                return None
            kw = _const_expr_weight(k, defined_weights, depth + 1)
            vw = _const_expr_weight(v, defined_weights, depth + 1)
            if kw is None or vw is None:
                return None
            total += 2 + kw + vw
            if total > MAX_AST_EXPANDED_WEIGHT:
                return None
        return total
    if isinstance(node, ast.Name):
        if isinstance(node.ctx, ast.Load) and node.id in defined_weights:
            return defined_weights[node.id]
        return None
    return None


def _validate_sim_export_ast(py_path: pathlib.Path, source: str | bytes) -> list[str]:
    """Enforce UTF-8 without PEP 263 cookies and bounded pure top-level constant assignments on *_sim_export.py."""
    raw = source.encode("utf-8") if isinstance(source, str) else bytes(source)
    if len(raw) > MAX_ZIP_ENTRY_BYTES:
        return [f"{py_path.name}: source exceeds {MAX_ZIP_ENTRY_BYTES} byte limit"]
    if raw.startswith(b"\xef\xbb\xbf"):
        return [f"{py_path.name}: UTF-8 BOM is not permitted in sim export module"]
    for line_idx, line in enumerate(raw.splitlines()[:2], start=1):
        if _CODING_COOKIE_RE.match(line):
            return [f"{py_path.name}: PEP 263 coding cookie is not permitted (line {line_idx})"]
    try:
        enc, _ = tokenize.detect_encoding(io.BytesIO(raw).readline)
        if enc != "utf-8":
            return [f"{py_path.name}: disallowed source encoding {enc!r}; expected 'utf-8'"]
        raw.decode("utf-8")
    except (SyntaxError, UnicodeDecodeError) as exc:
        return [f"{py_path.name}: invalid UTF-8 source encoding: {exc}"]
    try:
        tree = ast.parse(raw, filename=py_path.name)
    except SyntaxError as exc:
        return [f"{py_path.name}: syntax error at line {exc.lineno or 0}: {exc.msg}"]
    except (ValueError, RecursionError, MemoryError) as exc:
        return [f"{py_path.name}: AST parse limit exceeded ({type(exc).__name__})"]
    if not isinstance(tree, ast.Module):
        return [f"{py_path.name}: expected module AST"]
    errors: list[str] = []
    defined_weights: dict[str, int] = {}
    cumulative_weight = 0
    for stmt in tree.body:
        if not isinstance(stmt, ast.Assign):
            errors.append(
                f"{py_path.name}: disallowed AST statement {type(stmt).__name__} at line {getattr(stmt, 'lineno', 0)} (only top-level constant assignments permitted)"
            )
            continue
        if len(stmt.targets) != 1 or not isinstance(stmt.targets[0], ast.Name):
            errors.append(
                f"{py_path.name}: disallowed assignment target at line {stmt.lineno} (must assign a single name)"
            )
            continue
        try:
            expr_w = _const_expr_weight(stmt.value, defined_weights, 0)
        except RecursionError:
            expr_w = None
        if expr_w is None:
            errors.append(
                f"{py_path.name}: non-constant expression or AST nesting/amplification limit exceeded for {stmt.targets[0].id} at line {stmt.lineno}"
            )
            continue
        cumulative_weight += expr_w
        if cumulative_weight > MAX_AST_EXPANDED_WEIGHT:
            errors.append(
                f"{py_path.name}: expanded constant weight exceeds {MAX_AST_EXPANDED_WEIGHT} limit at line {stmt.lineno}"
            )
            break
        defined_weights[stmt.targets[0].id] = expr_w
    return errors


def _validate_sim_exports_in_dir(export_dir: pathlib.Path, has_rl: bool) -> list[str]:
    names = ["config_sim_export.py", "field_tables_sim_export.py"]
    if has_rl:
        names.append(RL_BUNDLE_ENTRY)
    errors: list[str] = []
    for name in names:
        fp = export_dir / name
        raw, read_err = _read_bounded_regular_file(fp, MAX_ZIP_ENTRY_BYTES, name, export_dir)
        if read_err is not None or raw is None:
            errors.append(read_err or f"Failed to read {name}")
            continue
        errors.extend(_validate_sim_export_ast(fp, raw))
    return errors


def _resolve_confined_child_file(name: str, parent_dir: pathlib.Path) -> pathlib.Path | None:
    if not name or name in (".", "..") or "/" in name or "\\" in name:
        return None
    if pathlib.PurePosixPath(name).name != name:
        return None
    cand = parent_dir / name
    if cand.is_symlink() or not cand.is_file():
        return None
    if cand.resolve().parent != parent_dir.resolve():
        return None
    return cand


def _resolve_godot_bin(explicit: str | None = None) -> str:
    if explicit:
        return explicit
    installer = ARENA_SIM_DIR / "tools" / "install_godot.sh"
    if installer.is_file():
        try:
            probe = subprocess.run(
                ["bash", str(installer), "--print-bin"],
                capture_output=True,
                text=True,
                check=False,
                timeout=15,
            )
        except (OSError, subprocess.TimeoutExpired):
            probe = None
        if probe is not None and probe.returncode == 0:
            lines = [ln.strip() for ln in probe.stdout.splitlines() if ln.strip()]
            if lines:
                cand = pathlib.Path(lines[-1])
                if cand.is_file() and os.access(cand, os.X_OK):
                    return str(cand)
    found = shutil.which("godot") or shutil.which("godot4")
    if found:
        return found
    if installer.is_file():
        try:
            res = subprocess.run(
                ["bash", str(installer)],
                capture_output=True,
                text=True,
                check=False,
                timeout=INSTALL_GODOT_TIMEOUT_S,
            )
        except subprocess.TimeoutExpired as exc:
            raise RuntimeError(f"install_godot.sh timed out after {INSTALL_GODOT_TIMEOUT_S}s") from exc
        except OSError:
            res = None
        if res is not None and res.returncode == 0:
            lines = [ln.strip() for ln in res.stdout.splitlines() if ln.strip()]
            if lines:
                cand = pathlib.Path(lines[-1])
                if cand.is_file() and os.access(cand, os.X_OK):
                    return str(cand)
    raise FileNotFoundError("Could not locate Godot 4.7.2 binary; pass --godot-bin")


def generate_flash_bundle_from_godot(
    out_zip: pathlib.Path,
    *,
    include_rl_policy: bool = False,
    controller_mode: str = "rl_mlp_sensed_pico2_policy",
    world_id: str = "world-ccw-line-sq-adv-align",
    godot_bin: str | None = None,
) -> pathlib.Path:
    """Invoke headless Godot to emit a live HardwareBridge Pico 2 Flash Bundle ZIP."""
    if not _SAFE_ID_RE.fullmatch(world_id):
        raise ValueError(f"Invalid world_id {world_id!r}; expected [A-Za-z0-9_-]+")
    if not _SAFE_ID_RE.fullmatch(controller_mode):
        raise ValueError(f"Invalid controller_mode {controller_mode!r}; expected [A-Za-z0-9_-]+")
    gbin = _resolve_godot_bin(godot_bin)
    world_lit = json.dumps(world_id)
    ctrl_lit = json.dumps(controller_mode)
    script_src = f"""extends SceneTree
func _init() -> void:
\tvar cat := ArenaCatalog.load_default()
\tvar w := RulesetWorld.build(cat, {world_lit}, "cad_1x1", 1.0, 100, "single_plush")
\tvar cfg := RobotConfig.default_config(cat)
\tvar lay := ArenaLayoutModel.from_world(w)
\tvar mc := MissionController.new()
\tmc.reset(w, cfg, lay, {{"controller_mode": {ctrl_lit}}})
\tvar b64 := HardwareBridge.build_pico2_flash_bundle_zip_base64(
\t\tw, cfg, mc, "nominal", w.catalog_sha256, {"true" if include_rl_policy else "false"}
\t)
\tprint("BUNDLE_B64:" + b64)
\tquit(0)
"""
    gd_tmp_p: pathlib.Path | None = None
    with tempfile.TemporaryDirectory(prefix="pico2_godot_export_") as gd_tmp:
        gd_tmp_p = pathlib.Path(gd_tmp)
        gd_path = gd_tmp_p / "export_bundle.gd"
        gd_path.write_text(script_src, encoding="utf-8")
        try:
            res = subprocess.run(
                [gbin, "--headless", "--path", str(GODOT_PROJECT), "--script", str(gd_path)],
                capture_output=True,
                text=True,
                check=False,
                timeout=SUBPROCESS_TIMEOUT_S,
            )
        except subprocess.TimeoutExpired as exc:
            raise RuntimeError(f"Godot flash bundle export timed out after {SUBPROCESS_TIMEOUT_S}s") from exc
    redact_roots = (gd_tmp_p, GODOT_PROJECT, REPO_ROOT) if gd_tmp_p is not None else (GODOT_PROJECT, REPO_ROOT)
    crash = _sanitize_host_paths(_script_error(res), *redact_roots)
    if res.returncode != 0 or crash:
        raise RuntimeError(f"Godot flash bundle export failed (rc={res.returncode}): {crash or _format_proc_failure(res, *redact_roots)}")
    b64_line = ""
    for line in res.stdout.splitlines():
        if line.startswith("BUNDLE_B64:"):
            b64_line = line[len("BUNDLE_B64:"):].strip()
            break
    if not b64_line:
        raise RuntimeError(f"Godot export did not emit BUNDLE_B64 marker: {_format_proc_failure(res, *redact_roots)}")
    out_zip.parent.mkdir(parents=True, exist_ok=True)
    out_zip.write_bytes(base64.b64decode(b64_line))
    return out_zip


def verify_mission_log_in_godot(
    mission_log_path: pathlib.Path,
    *,
    world_id: str = "world-ccw-line-sq-adv-align",
    godot_bin: str | None = None,
) -> dict[str, Any]:
    """Run headless Godot MatchReplay.import_mission_log_jsonl() on a mission-log-v1 JSONL file."""
    if not mission_log_path.is_file():
        return {"ok": False, "error": f"Mission log file not found: {mission_log_path.name}", "frames": 0, "final_phase": ""}
    try:
        gbin = _resolve_godot_bin(godot_bin)
    except (OSError, RuntimeError, ValueError) as exc:
        return {
            "ok": False,
            "error": _sanitize_host_paths(str(exc), mission_log_path.parent, GODOT_PROJECT, REPO_ROOT),
            "frames": 0,
            "final_phase": "",
        }
    log_path_lit = json.dumps(str(mission_log_path.resolve()))
    world_lit = json.dumps(str(world_id))
    script_src = f"""extends SceneTree
func _init() -> void:
\tvar cat := ArenaCatalog.load_default()
\tvar w := RulesetWorld.build(cat, {world_lit}, "cad_1x1", 1.0, 100, "single_plush")
\tvar cfg := RobotConfig.default_config(cat)
\tvar raw := FileAccess.get_file_as_string({log_path_lit})
\tvar mr := MatchReplay.new()
\tvar res := mr.import_mission_log_jsonl(raw, cfg, w)
\tvar summ: Dictionary = res.get("summary", {{}}) as Dictionary
\tvar out := {{
\t\t"ok": bool(res.get("ok", false)),
\t\t"error": str(res.get("error", "")),
\t\t"source_schema": str(res.get("source_schema", "")),
\t\t"frames": int(summ.get("frame_count", mr.get_frame_count())),
\t\t"final_phase": str(res.get("final_phase", "")),
\t\t"laps": int(res.get("laps", 0)),
\t}}
\tprint("REPLAY_JSON:" + JSON.stringify(out))
\tquit(0 if bool(out["ok"]) else 1)
"""
    gd_tmp_p: pathlib.Path | None = None
    try:
        with tempfile.TemporaryDirectory(prefix="pico2_godot_replay_") as gd_tmp:
            gd_tmp_p = pathlib.Path(gd_tmp)
            gd_path = gd_tmp_p / "verify_replay.gd"
            gd_path.write_text(script_src, encoding="utf-8")
            res = subprocess.run(
                [gbin, "--headless", "--path", str(GODOT_PROJECT), "--script", str(gd_path)],
                capture_output=True,
                text=True,
                check=False,
                timeout=SUBPROCESS_TIMEOUT_S,
            )
    except subprocess.TimeoutExpired:
        return {
            "ok": False,
            "error": f"Godot MatchReplay check timed out after {SUBPROCESS_TIMEOUT_S}s",
            "frames": 0,
            "final_phase": "",
        }
    except (OSError, RuntimeError, ValueError) as exc:
        r_roots = (gd_tmp_p, mission_log_path.parent, GODOT_PROJECT, REPO_ROOT) if gd_tmp_p is not None else (mission_log_path.parent, GODOT_PROJECT, REPO_ROOT)
        return {
            "ok": False,
            "error": _sanitize_host_paths(str(exc), *r_roots),
            "frames": 0,
            "final_phase": "",
        }
    r_roots = (gd_tmp_p, mission_log_path.parent, GODOT_PROJECT, REPO_ROOT) if gd_tmp_p is not None else (mission_log_path.parent, GODOT_PROJECT, REPO_ROOT)
    crash = _sanitize_host_paths(_script_error(res), *r_roots)
    for line in res.stdout.splitlines():
        if line.startswith("REPLAY_JSON:") and not crash:
            try:
                parsed = json.loads(line[len("REPLAY_JSON:"):].strip())
            except ValueError as exc:
                return {
                    "ok": False,
                    "error": f"Failed to parse Godot REPLAY_JSON marker: {exc}",
                    "frames": 0,
                    "final_phase": "",
                }
            return {
                "ok": bool(parsed.get("ok", False)) and int(parsed.get("frames", 0)) > 0,
                "source_schema": str(parsed.get("source_schema", "")),
                "frames": int(parsed.get("frames", 0)),
                "final_phase": str(parsed.get("final_phase", "")),
                "laps": int(parsed.get("laps", 0)),
                **({"error": str(parsed["error"])} if parsed.get("error") else {}),
            }
    return {
        "ok": False,
        "error": f"Godot MatchReplay check failed (rc={res.returncode}): {crash or _format_proc_failure(res, *r_roots)}",
        "frames": 0,
        "final_phase": "",
    }


def _assert_safe_stage_dir(
    stage_dir: pathlib.Path,
    unpacked_bundle_dir: pathlib.Path | None = None,
) -> pathlib.Path:
    if ".." in stage_dir.parts:
        raise ValueError(f"Refusing to stage into path with '..' traversal: {stage_dir.name}")
    if stage_dir.is_symlink():
        raise ValueError(f"Refusing to stage into symlinked directory: {stage_dir.name}")
    stage_resolved = stage_dir.resolve()
    protected = [REPO_ROOT.resolve(), FIRMWARE_DIR.resolve(), PICO2_DIR.resolve()]
    if unpacked_bundle_dir is not None:
        protected.append(unpacked_bundle_dir.resolve())
    for prot in protected:
        if stage_resolved == prot or prot.is_relative_to(stage_resolved):
            raise ValueError(f"Refusing to stage into protected or ancestor directory: {stage_resolved.name}")
    if stage_resolved.is_relative_to(FIRMWARE_DIR.resolve()):
        raise ValueError(f"Refusing to stage inside firmware directory: {stage_resolved.name}")
    if stage_resolved.exists():
        if not stage_resolved.is_dir():
            raise ValueError(f"Stage target exists and is not a directory: {stage_resolved.name}")
        has_entries = False
        for root_str, dirnames, filenames in os.walk(stage_resolved, followlinks=False):
            root_p = pathlib.Path(root_str)
            for dname in dirnames:
                has_entries = True
                dp = root_p / dname
                if dp.is_symlink():
                    raise ValueError(
                        f"Refusing to stage through existing symlinked directory: {dp.relative_to(stage_resolved).as_posix()}"
                    )
            for fname in filenames:
                has_entries = True
                fp = root_p / fname
                if fp.is_symlink():
                    raise ValueError(
                        f"Refusing to stage through existing symlinked file: {fp.relative_to(stage_resolved).as_posix()}"
                    )
        if has_entries:
            manifest_p = stage_resolved / "flash_manifest.json"
            raw_m, m_err = _read_bounded_regular_file(
                manifest_p, MAX_ZIP_ENTRY_BYTES, "flash_manifest.json", stage_resolved
            )
            valid_stage_marker = False
            if m_err is None and raw_m is not None:
                try:
                    m_obj = json.loads(raw_m.decode("utf-8"))
                    valid_stage_marker = isinstance(m_obj, dict) and m_obj.get("schema") == FLASH_STAGE_SCHEMA
                except (UnicodeDecodeError, ValueError):
                    valid_stage_marker = False
            if not valid_stage_marker:
                raise ValueError(
                    f"Refusing to overwrite non-empty directory '{stage_resolved.name}' lacking a valid "
                    f"{FLASH_STAGE_SCHEMA} flash_manifest.json; pass a dedicated empty or previously staged --stage-dir"
                )
    return stage_resolved


def stage_flash_directory(
    unpacked_bundle_dir: pathlib.Path,
    stage_dir: pathlib.Path,
    *,
    mode: str,
    assigned_box: int,
    has_rl_policy: bool,
) -> dict[str, Any]:
    """Assemble a self-contained Pico 2 flash staging dir with SHA-256 manifest & full MicroPython lint.

    IMPORTANT: ``stage_dir`` must be a dedicated empty or previously staged
    ``pico2-flash-stage/1`` directory; stale unrelated files and subdirectories
    inside a reused stage directory are recursively deleted once the new tree
    passes MicroPython lint in an isolated temporary sibling directory.
    """
    stage_resolved = _assert_safe_stage_dir(stage_dir, unpacked_bundle_dir)
    stage_parent = stage_resolved.parent
    stage_parent.mkdir(parents=True, exist_ok=True)
    tmp_stage = pathlib.Path(tempfile.mkdtemp(prefix=".pico2_stage_tmp_", dir=str(stage_parent)))
    try:
        origin_map: dict[str, str] = {}

        # Copy firmware/pico2/*.py read-only (never mutating repo files)
        for src_py in sorted(p for p in PICO2_DIR.glob("*.py") if not p.is_symlink() and p.is_file()):
            dst = tmp_stage / src_py.name
            shutil.copyfile(src_py, dst)
            origin_map[src_py.name] = "firmware/pico2"

        # Copy unpacked bundle routes/*.rt and *_sim_export.py modules
        for src_b in sorted(p for p in unpacked_bundle_dir.rglob("*") if not p.is_symlink() and p.is_file()):
            rel = src_b.relative_to(unpacked_bundle_dir).as_posix()
            dst = tmp_stage / rel
            dst.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(src_b, dst)
            origin_map[rel] = "bundle"

        # Run MicroPython lint across the assembled tree BEFORE mutating stage_dir or writing flash_manifest.json
        stage_lint_ok, lint_error = _run_micropython_lint(tmp_stage, stage_parent)
        if not stage_lint_ok:
            return {
                "ok": False,
                "schema": FLASH_STAGE_SCHEMA,
                "lint_ok": False,
                "lint_error": lint_error,
                "file_count": 0,
                "total_bytes": 0,
                "manifest_file": "flash_manifest.json",
                "not_flashed_on_hardware": True,
            }

        file_entries: list[dict[str, Any]] = []
        total_bytes = 0
        for rel_posix in sorted(origin_map):
            raw = (tmp_stage / rel_posix).read_bytes()
            total_bytes += len(raw)
            file_entries.append({
                "bytes": len(raw),
                "origin": origin_map[rel_posix],
                "path": rel_posix,
                "sha256": hashlib.sha256(raw).hexdigest(),
            })

        manifest = {
            "schema": FLASH_STAGE_SCHEMA,
            "synthetic_host_only": True,
            "not_flashed_on_hardware": True,
            "disclaimer": (
                "AI-assisted synthetic flash staging directory — verify on physical Pico 2 hardware "
                "with wheels off the ground before floor trials."
            ),
            "mode": mode,
            "assigned_box": assigned_box,
            "has_rl_policy": has_rl_policy,
            "lint_ok": True,
            "file_count": len(file_entries),
            "total_bytes": total_bytes,
            "files": file_entries,
            "quickstart_commands": {
                "copy_to_pico2": "mpremote cp -r . :",
                "preflight_repl": f"import main_v2; print(main_v2.preflight(include_rl={has_rl_policy}))",
                "bench_e02_repl": "import main_v2; print(main_v2.bench(motor='both', run_id=1))",
                "floor_e03_repl": "import main_v2; print(main_v2.floor('straight', length_m=0.15, run_id=1))",
                "mission_repl": f"import main_v2; print(main_v2.mission(mode='{mode}', assigned_box={assigned_box}, run_id=1))",
            },
        }
        (tmp_stage / "flash_manifest.json").write_text(
            json.dumps(manifest, indent=2, sort_keys=True) + "\n", encoding="utf-8"
        )

        # Commit cleanly into stage_resolved
        if not stage_resolved.exists():
            tmp_stage.rename(stage_resolved)
        else:
            keep_files = set(origin_map.keys()) | {"flash_manifest.json"}
            keep_dirs = {"routes"}
            # Prune stale/colliding entries FIRST so name clashes (e.g., stale file named 'routes') never fail copies
            for root_str, dirnames, filenames in os.walk(stage_resolved, topdown=False, followlinks=False):
                root_p = pathlib.Path(root_str)
                for fname in filenames:
                    fp = root_p / fname
                    rel_f = fp.relative_to(stage_resolved).as_posix()
                    if rel_f not in keep_files or rel_f in keep_dirs:
                        fp.unlink()
                for dname in dirnames:
                    dp = root_p / dname
                    rel_d = dp.relative_to(stage_resolved).as_posix()
                    if rel_d not in keep_dirs or rel_d in keep_files:
                        shutil.rmtree(dp)
            for rel_posix in sorted(origin_map):
                dst = stage_resolved / rel_posix
                dst.parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(tmp_stage / rel_posix, dst)
            shutil.copyfile(tmp_stage / "flash_manifest.json", stage_resolved / "flash_manifest.json")

        return {
            "ok": True,
            "schema": FLASH_STAGE_SCHEMA,
            "lint_ok": True,
            "lint_error": None,
            "file_count": len(file_entries),
            "total_bytes": total_bytes,
            "manifest_file": "flash_manifest.json",
            "not_flashed_on_hardware": True,
        }
    finally:
        if tmp_stage.exists():
            shutil.rmtree(tmp_stage, ignore_errors=True)


_ISOLATED_DRY_RUN_SCRIPT = r"""
import contextlib
import importlib
import io
import json
import pathlib
import sys
import traceback

cfg_path = pathlib.Path(sys.argv[1]).resolve()
cfg = json.loads(cfg_path.read_text(encoding="utf-8"))

import_dir = pathlib.Path(cfg["import_dir"]).resolve()
fw_dir = pathlib.Path(cfg["firmware_dir"]).resolve()
run_out = pathlib.Path(cfg["run_out"]).resolve()
result_path = pathlib.Path(cfg["result_path"]).resolve()
eff_mode = str(cfg["mode"])
assigned_box = int(cfg["assigned_box"])
run_bench = bool(cfg["run_bench"])
has_rl = bool(cfg["has_rl"])
run_floor = bool(cfg["run_floor"])
check_stage_isolation = bool(cfg["check_stage_isolation"])

pico2_resolved = (fw_dir / "pico2").resolve()
init_sys_path = [str(fw_dir)]
if not check_stage_isolation:
    init_sys_path.append(str(pico2_resolved))
for entry in sys.path:
    if not entry:
        continue
    try:
        ep = pathlib.Path(entry).resolve()
    except OSError:
        continue
    if ep in (import_dir, fw_dir, pico2_resolved):
        continue
    init_sys_path.append(entry)
sys.path[:] = init_sys_path

stage = "init"
try:
    max_steps = int(cfg["max_steps"])
    max_dry_run_steps = int(cfg["max_dry_run_steps"])
    if max_steps < 1 or max_steps > max_dry_run_steps:
        raise ValueError(f"max_steps must be in [1, {max_dry_run_steps}] (got {max_steps})")
    stage = "import_fakes"
    from host_tests.fakes import FakeHal
    fakes_mod = sys.modules.get("host_tests.fakes")
    fakes_file = getattr(fakes_mod, "__file__", None) if fakes_mod is not None else None
    if not fakes_file or not pathlib.Path(fakes_file).resolve().is_relative_to(fw_dir):
        raise ImportError("host_tests.fakes resolved outside firmware directory")

    stage = "import_main_v2"
    if check_stage_isolation:
        # host_tests/__init__.py prepends firmware/pico2 and fakes.py imports config from it;
        # strip pico2 and reload config from stage_dir once FakeHal is safely imported.
        sys.path[:] = [
            e for e in sys.path
            if e and pathlib.Path(e).resolve() != pico2_resolved
        ]
        sys.modules.pop("config", None)
    sys.path.insert(0, str(import_dir))
    importlib.invalidate_caches()
    if check_stage_isolation:
        import config as _stage_config
        fakes_mod.config = _stage_config
    import main_v2

    class _DryRunHal(FakeHal):
        def __init__(self) -> None:
            super().__init__(step_us=500)

        def battery_v(self) -> float:
            return 12.1

        def read_tof_rays(self) -> list[float]:
            return [22.0, 20.0, 12.0, 12.0]

    routes_dir = str(import_dir / "routes")
    captured_out = io.StringIO()
    with contextlib.redirect_stdout(captured_out):
        stage = "preflight"
        pf_rep = main_v2.preflight(routes_dir=routes_dir, include_rl=has_rl, hal=_DryRunHal())

        bench_rep = None
        if run_bench:
            stage = "bench"
            bench_rep = main_v2.bench(
                motor="both",
                run_id=1,
                hal=_DryRunHal(),
                out_dir=str(run_out),
                steps=(0.2, 0.4),
                hold_ms=40,
                settle_ms=10,
            )

        floor_rep = None
        if run_floor:
            stage = "floor"
            floor_rep = main_v2.floor(
                trial="straight",
                speed_in_s=8.0,
                length_m=0.15,
                run_id=1,
                hal=_DryRunHal(),
                out_dir=str(run_out),
            )

        def _sensor_feed(step_idx, _sess):
            return {
                "gyro_rad_s": 0.0,
                "tof_readings": [24.0, 24.0, 12.0, 12.0],
                "observations": {"flag": True} if step_idx == 0 else {},
            }

        stage = "mission"
        mission_rep = main_v2.mission(
            mode=eff_mode,
            routes_dir=routes_dir,
            assigned_box=assigned_box,
            run_id=1,
            max_steps=max_steps,
            require_preflight=True,
            hal=_DryRunHal(),
            out_dir=str(run_out),
            sensor_step_fn=_sensor_feed,
        )

    stage = "verify_imports"
    export_mods = ["config_sim_export", "field_tables_sim_export"]
    if has_rl:
        export_mods.append("rl_policy_sim_export")
    stage_mods = ["config", "main_v2", "preflight_v2", "mission_v2"] if check_stage_isolation else []
    checked_mods = stage_mods + export_mods

    import_errors = []
    for mod_name in checked_mods:
        mod = sys.modules.get(mod_name)
        mod_file = getattr(mod, "__file__", None) if mod is not None else None
        if not mod_file:
            import_errors.append(f"Module {mod_name} was not imported from target directory")
            continue
        if pathlib.Path(mod_file).resolve().parent != import_dir:
            import_errors.append(f"Module {mod_name} resolved outside target directory")

    ml_name = ""
    ml_raw = mission_rep.get("mission_log_path")
    if ml_raw:
        ml_p = pathlib.Path(ml_raw).resolve()
        if ml_p.is_file() and ml_p.parent == run_out:
            ml_name = ml_p.name

    e03_name = ""
    if floor_rep is not None:
        e03_raw = floor_rep.get("path")
        if e03_raw:
            e03_p = pathlib.Path(e03_raw).resolve()
            if e03_p.is_file() and e03_p.parent == run_out:
                e03_name = e03_p.name

    result = {
        "ok": True,
        "import_errors": import_errors,
        "isolated_stage_import": len(import_errors) == 0,
        "preflight": {
            "ok": bool(pf_rep.get("ok")),
            "passed": list(pf_rep.get("passed", [])),
            "failed": list(pf_rep.get("failed", [])),
            "skipped": list(pf_rep.get("skipped", [])),
            "summary": str(pf_rep.get("summary", "")),
        },
        "bench": None if bench_rep is None else {
            "outcome": bench_rep["outcome"],
            "records": int(bench_rep["records"]),
            "dropped": int(bench_rep.get("dropped", 0)),
            "worst_late_ms": int(bench_rep.get("worst_late_ms", 0)),
            "calibrated": bool(bench_rep["calibrated"]),
        },
        "floor": None if floor_rep is None else {
            "summary": dict(floor_rep["summary"]),
            "records": int(floor_rep["records"]),
            "dropped": int(floor_rep.get("dropped", 0)),
            "worst_late_ms": int(floor_rep.get("worst_late_ms", 0)),
            "calibrated": bool(floor_rep["calibrated"]),
        },
        "mission": {
            "ok": bool(mission_rep.get("ok")),
            "reason": str(mission_rep.get("reason", "")),
            "mode": eff_mode,
            "state": mission_rep.get("state"),
            "steps": int(mission_rep.get("steps", 0)),
            "telemetry_records": int(mission_rep.get("telemetry_records", 0)),
            "telemetry_dropped": int(mission_rep.get("telemetry_dropped", 0)),
            "mission_log_records": int(mission_rep.get("mission_log_records", 0)),
            "mission_log_dropped": int(mission_rep.get("mission_log_dropped", 0)),
            "log_errors": [str(e) for e in (mission_rep.get("log_errors") or [])],
            "worst_late_ms": int(mission_rep.get("worst_late_ms", 0)),
        },
        "mission_log_name": ml_name,
        "e03_log_name": e03_name,
    }
    result_path.write_text(json.dumps(result, sort_keys=True), encoding="utf-8")
except Exception as exc:
    tb = traceback.extract_tb(exc.__traceback__)
    loc = (
        " (" + " -> ".join(f"{pathlib.Path(f.filename).name}:{f.lineno} in {f.name}" for f in tb[-3:]) + ")"
        if tb
        else ""
    )
    result = {
        "ok": False,
        "stage": stage,
        "error": f"[{stage}] {type(exc).__name__}: {exc}{loc}",
        "import_errors": [],
        "isolated_stage_import": False,
    }
    result_path.write_text(json.dumps(result, sort_keys=True), encoding="utf-8")
    sys.exit(1)
"""


MISSION_SAFETY_FAULT_REASONS = frozenset({
    "not_armed",
    "estop",
    "auto_stop",
    "command_watchdog",
    "loop_overrun",
    "driver_fault",
})


def _run_isolated_dry_run(
    import_dir: pathlib.Path,
    *,
    mode: str,
    assigned_box: int,
    max_steps: int,
    run_bench: bool,
    has_rl: bool,
    run_floor: bool,
    check_stage_isolation: bool,
    mission_log_out: pathlib.Path | None = None,
    e03_log_out: pathlib.Path | None = None,
    verify_godot_replay: bool = False,
    world_id: str = "world-ccw-line-sq-adv-align",
    godot_bin: str | None = None,
) -> dict[str, Any]:
    """Run main_v2 preflight/bench/floor/mission inside an isolated subprocess using file IPC."""
    _validate_dry_run_args(mode, assigned_box, max_steps, run_floor, e03_log_out)
    with tempfile.TemporaryDirectory() as tmp_run_str:
        tmp_run = pathlib.Path(tmp_run_str)
        run_out = tmp_run / "run_out"
        run_out.mkdir(parents=True, exist_ok=True)
        cfg_path = tmp_run / "dry_run_cfg.json"
        result_path = tmp_run / "dry_run_result.json"
        cfg_payload = {
            "import_dir": str(import_dir.resolve()),
            "firmware_dir": str(FIRMWARE_DIR.resolve()),
            "run_out": str(run_out.resolve()),
            "result_path": str(result_path.resolve()),
            "mode": mode,
            "assigned_box": int(assigned_box),
            "max_steps": int(max_steps),
            "max_dry_run_steps": int(MAX_DRY_RUN_STEPS),
            "run_bench": bool(run_bench),
            "has_rl": bool(has_rl),
            "run_floor": bool(run_floor),
            "check_stage_isolation": bool(check_stage_isolation),
        }
        cfg_path.write_text(json.dumps(cfg_payload, sort_keys=True), encoding="utf-8")

        try:
            proc = subprocess.run(
                [sys.executable, "-I", "-B", "-c", _ISOLATED_DRY_RUN_SCRIPT, str(cfg_path)],
                cwd=str(tmp_run),
                capture_output=True,
                text=True,
                check=False,
                timeout=SUBPROCESS_TIMEOUT_S,
            )
        except subprocess.TimeoutExpired:
            return {
                "ok": False,
                "isolated_stage_import": False,
                "errors": [f"Isolated dry-run subprocess timed out after {SUBPROCESS_TIMEOUT_S}s"],
            }

        if result_path.is_symlink() or not result_path.is_file() or result_path.resolve().parent != tmp_run.resolve():
            detail = _format_proc_failure(proc, import_dir, REPO_ROOT, run_out, tmp_run)
            return {
                "ok": False,
                "isolated_stage_import": False,
                "errors": [f"Isolated FakeHal dry-run failed (rc={proc.returncode}): {detail}"],
            }

        try:
            sub_payload = json.loads(result_path.read_text(encoding="utf-8"))
        except Exception as exc:
            detail = _sanitize_host_paths(str(exc), import_dir, REPO_ROOT, run_out, tmp_run)
            return {
                "ok": False,
                "isolated_stage_import": False,
                "errors": [f"Failed to parse isolated dry-run result JSON: {detail}"],
            }

        if proc.returncode != 0 or not sub_payload.get("ok", False):
            err_msg = str(sub_payload.get("error", "")).strip()
            if err_msg:
                sanitized_err = _sanitize_host_paths(err_msg, import_dir, REPO_ROOT, run_out, tmp_run)
                detail = (
                    f"{sanitized_err[:220]} ... {sanitized_err[-175:]}"
                    if len(sanitized_err) > 400
                    else sanitized_err
                )
            else:
                detail = _format_proc_failure(proc, import_dir, REPO_ROOT, run_out, tmp_run)
            return {
                "ok": False,
                "isolated_stage_import": False,
                "errors": [f"Isolated FakeHal dry-run failed (rc={proc.returncode}): {detail}"],
            }

        errors: list[str] = [str(ie) for ie in sub_payload.get("import_errors", [])]
        isolated_ok = bool(sub_payload.get("isolated_stage_import", False))
        pf_rep = sub_payload.get("preflight", {})
        bench_rep = sub_payload.get("bench")
        floor_rep = sub_payload.get("floor")
        mission_rep = sub_payload.get("mission", {})

        ml_name = str(sub_payload.get("mission_log_name", ""))
        ml_path: pathlib.Path | None = None
        if ml_name:
            ml_path = _resolve_confined_child_file(ml_name, run_out)
            if ml_path is None:
                errors.append("Mission log output filename failed path confinement check")

        e03_name = str(sub_payload.get("e03_log_name", ""))
        e03_path: pathlib.Path | None = None
        if e03_name:
            e03_path = _resolve_confined_child_file(e03_name, run_out)
            if e03_path is None:
                errors.append("E03 floor log output filename failed path confinement check")

        if not pf_rep.get("ok"):
            errors.append("Preflight failed: " + ", ".join(pf_rep.get("failed", [])))

        bench_ok = True
        if run_bench:
            if not isinstance(bench_rep, dict):
                bench_ok = False
                errors.append("E02 bench dry-run did not return a valid receipt")
            else:
                bench_records = int(bench_rep.get("records", 0))
                bench_dropped = int(bench_rep.get("dropped", 0))
                bench_ok = (
                    bench_rep.get("outcome") == "completed"
                    and bench_records > 0
                    and bench_dropped == 0
                )
                if not bench_ok:
                    errors.append(
                        f"E02 bench dry-run failed: outcome={bench_rep.get('outcome')!r}, records={bench_records}, dropped={bench_dropped}"
                    )

        floor_ok = True
        if run_floor:
            if not isinstance(floor_rep, dict):
                floor_ok = False
                errors.append("E03 floor dry-run did not return a valid receipt")
            else:
                floor_summary = floor_rep.get("summary") or {}
                floor_records = int(floor_rep.get("records", 0))
                floor_dropped = int(floor_rep.get("dropped", 0))
                floor_ok = (
                    floor_summary.get("result") == "completed"
                    and floor_records > 0
                    and floor_dropped == 0
                )
                if not floor_ok:
                    errors.append(
                        f"E03 floor dry-run failed: result={floor_summary.get('result')!r}, records={floor_records}, dropped={floor_dropped}"
                    )

        mission_reason = str(mission_rep.get("reason", ""))
        mission_log_records = int(mission_rep.get("mission_log_records", 0))
        mission_log_dropped = int(mission_rep.get("mission_log_dropped", 0))
        telemetry_dropped = int(mission_rep.get("telemetry_dropped", 0))
        mission_log_errors = [
            _sanitize_host_paths(str(e), import_dir, REPO_ROOT, run_out, tmp_run)
            for e in (mission_rep.get("log_errors") or [])
        ]
        mission_worst_late_ms = int(mission_rep.get("worst_late_ms", 0))
        mission_ok = (
            bool(mission_rep.get("ok"))
            and (mission_reason not in MISSION_SAFETY_FAULT_REASONS)
            and mission_log_records > 0
            and mission_log_dropped == 0
            and telemetry_dropped == 0
            and len(mission_log_errors) == 0
        )
        if not mission_rep.get("ok"):
            errors.append(f"Mission dry-run failed: {mission_reason}")
        elif mission_reason in MISSION_SAFETY_FAULT_REASONS:
            errors.append(f"Mission dry-run safety stop: {mission_reason}")
        else:
            if mission_log_records <= 0:
                errors.append(f"Mission dry-run produced no mission log records: {mission_log_records}")
            if mission_log_dropped > 0:
                errors.append(f"Mission dry-run dropped {mission_log_dropped} mission log records")
            if telemetry_dropped > 0:
                errors.append(f"Mission dry-run dropped {telemetry_dropped} telemetry records")
            for log_err in mission_log_errors:
                errors.append(f"Mission dry-run log error: {log_err}")

        if mission_log_out is not None and mission_ok:
            if ml_path is not None:
                try:
                    mission_log_out.parent.mkdir(parents=True, exist_ok=True)
                    shutil.copyfile(ml_path, mission_log_out)
                except OSError as exc:
                    errors.append(
                        _sanitize_host_paths(
                            f"Failed to write --mission-log-out ({mission_log_out.name}): {exc}",
                            mission_log_out.parent,
                            run_out,
                            tmp_run,
                            REPO_ROOT,
                        )
                    )
            else:
                errors.append("Requested --mission-log-out was not produced by passing mission dry-run")

        if e03_log_out is not None and run_floor and floor_ok:
            if e03_path is not None:
                try:
                    e03_log_out.parent.mkdir(parents=True, exist_ok=True)
                    shutil.copyfile(e03_path, e03_log_out)
                except OSError as exc:
                    errors.append(
                        _sanitize_host_paths(
                            f"Failed to write --e03-log-out ({e03_log_out.name}): {exc}",
                            e03_log_out.parent,
                            run_out,
                            tmp_run,
                            REPO_ROOT,
                        )
                    )
            else:
                errors.append("Requested --e03-log-out was not produced by passing E03 floor dry-run")

        godot_replay_rep: dict[str, Any] | None = None
        if verify_godot_replay:
            if mission_ok and ml_path is not None:
                godot_replay_rep = verify_mission_log_in_godot(
                    ml_path,
                    world_id=world_id,
                    godot_bin=godot_bin,
                )
            else:
                godot_replay_rep = {
                    "ok": False,
                    "error": "Isolated mission dry-run did not emit a mission-log-v1 file",
                    "frames": 0,
                    "final_phase": "",
                }
            if not godot_replay_rep.get("ok"):
                errors.append(
                    f"Godot MatchReplay verification failed: {godot_replay_rep.get('error', 'unknown error')}"
                )

        return {
            "ok": (
                isolated_ok
                and bool(pf_rep.get("ok"))
                and mission_ok
                and bench_ok
                and floor_ok
                and (godot_replay_rep is None or bool(godot_replay_rep.get("ok")))
                and not errors
            ),
            "isolated_stage_import": isolated_ok,
            "preflight": pf_rep,
            "bench": bench_rep,
            "floor": floor_rep,
            "mission": {
                "ok": mission_ok,
                "reason": mission_reason,
                "mode": mode,
                "state": mission_rep.get("state"),
                "steps": int(mission_rep.get("steps", 0)),
                "telemetry_records": int(mission_rep.get("telemetry_records", 0)),
                "telemetry_dropped": telemetry_dropped,
                "mission_log_records": mission_log_records,
                "mission_log_dropped": mission_log_dropped,
                "log_errors": mission_log_errors,
                "worst_late_ms": mission_worst_late_ms,
            },
            "godot_replay": godot_replay_rep,
            "errors": errors,
        }


def verify_staged_flash_dir(
    stage_dir: pathlib.Path,
    *,
    mode: str = "auto",
    assigned_box: int = 1,
    max_steps: int = 120,
    run_bench: bool = True,
    run_floor: bool = True,
    mission_log_out: pathlib.Path | None = None,
    e03_log_out: pathlib.Path | None = None,
    verify_godot_replay: bool = False,
    world_id: str = "world-ccw-line-sq-adv-align",
    godot_bin: str | None = None,
) -> dict[str, Any]:
    """Verify an assembled --stage-dir manifest, SHA-256 digests, lint, and isolated FakeHal dry-run."""
    _validate_dry_run_args(mode, assigned_box, max_steps, run_floor, e03_log_out)
    _assert_outputs_outside_dir(
        stage_dir,
        [("mission_log_out", mission_log_out), ("e03_log_out", e03_log_out)],
        root_label="stage_dir",
    )

    errors: list[str] = []
    if stage_dir.is_symlink() or not stage_dir.is_dir():
        return _make_receipt(
            STAGE_VERIFY_SCHEMA,
            False,
            [f"Staged directory not found or is a symlink: {stage_dir.name}"],
            isolated_stage_import=False,
        )

    manifest_path = stage_dir / "flash_manifest.json"
    manifest_raw, manifest_read_err = _read_bounded_regular_file(
        manifest_path, MAX_ZIP_ENTRY_BYTES, "flash_manifest.json", stage_dir
    )
    if manifest_read_err is not None or manifest_raw is None:
        return _make_receipt(
            STAGE_VERIFY_SCHEMA,
            False,
            [manifest_read_err or "Failed to read flash_manifest.json"],
            isolated_stage_import=False,
        )

    try:
        manifest = json.loads(manifest_raw.decode("utf-8"))
    except Exception as exc:
        detail = _sanitize_host_paths(str(exc), stage_dir, REPO_ROOT)
        return _make_receipt(
            STAGE_VERIFY_SCHEMA,
            False,
            [f"Failed to parse flash_manifest.json: {detail}"],
            isolated_stage_import=False,
        )

    if not isinstance(manifest, dict) or manifest.get("schema") != FLASH_STAGE_SCHEMA:
        errors.append(
            f"Unsupported manifest schema: expected {FLASH_STAGE_SCHEMA!r}, got {manifest.get('schema') if isinstance(manifest, dict) else type(manifest).__name__!r}"
        )

    files_list = manifest.get("files") if isinstance(manifest, dict) else None
    if not isinstance(files_list, list) or not files_list:
        errors.append("flash_manifest.json missing non-empty 'files' list")
        files_list = []

    fw_sources = {
        p.name: p
        for p in sorted(PICO2_DIR.glob("*.py"))
        if not p.is_symlink() and p.is_file()
    }
    allowed_stage_entries = set(BASE_BUNDLE_ENTRIES) | {RL_BUNDLE_ENTRY} | set(fw_sources.keys())

    walk_files: set[str] = set()
    for root_str, dirnames, filenames in os.walk(stage_dir, followlinks=False):
        root_p = pathlib.Path(root_str)
        for dname in list(dirnames):
            dp = root_p / dname
            rel_d = dp.relative_to(stage_dir).as_posix()
            if dp.is_symlink():
                errors.append(f"Symlink not permitted in staged directory: {rel_d}")
                dirnames.remove(dname)
                continue
            if rel_d != "routes":
                errors.append(f"Unexpected directory in staged directory: {rel_d}")
        for fname in filenames:
            fp = root_p / fname
            rel_f = fp.relative_to(stage_dir).as_posix()
            if fp.is_symlink():
                errors.append(f"Symlink not permitted in staged directory: {rel_f}")
                continue
            walk_files.add(rel_f)

    stage_resolved = stage_dir.resolve()
    expected_paths: set[str] = set()
    verified_files = 0
    total_bytes = 0
    read_total_bytes = 0

    for idx, entry in enumerate(files_list):
        if not isinstance(entry, dict):
            errors.append(f"Manifest entry #{idx} is not an object")
            continue
        rel = str(entry.get("path", ""))
        if not rel or "\\" in rel or rel.startswith("/") or ".." in pathlib.PurePosixPath(rel).parts:
            errors.append(f"Unsafe manifest path at index {idx}: {rel!r}")
            continue
        if rel not in allowed_stage_entries:
            errors.append(f"Disallowed manifest entry: {rel}")
            continue
        if rel in expected_paths:
            errors.append(f"Duplicate manifest entry: {rel}")
            continue
        expected_paths.add(rel)
        raw_fp = stage_dir / rel
        if raw_fp.is_symlink() or raw_fp.parent.is_symlink():
            errors.append(f"Symlinked manifest path not permitted: {rel}")
            continue
        fp = raw_fp.resolve()
        if stage_resolved not in fp.parents:
            errors.append(f"Manifest path escapes stage directory: {rel}")
            continue
        if not fp.is_file():
            errors.append(f"Missing staged file listed in manifest: {rel}")
            continue
        exp_bytes = entry.get("bytes")
        if not isinstance(exp_bytes, int) or isinstance(exp_bytes, bool) or exp_bytes < 0:
            errors.append(f"Invalid declared byte-size for {rel}: {exp_bytes!r}")
            continue
        if exp_bytes > MAX_ZIP_ENTRY_BYTES:
            errors.append(f"Staged file exceeds {MAX_ZIP_ENTRY_BYTES} byte limit: {rel}")
            continue
        remaining_total = MAX_ZIP_TOTAL_BYTES - read_total_bytes
        if exp_bytes > remaining_total:
            errors.append(f"Staged files exceed {MAX_ZIP_TOTAL_BYTES} byte total limit")
            break
        raw, read_err = _read_bounded_regular_file(
            fp, min(MAX_ZIP_ENTRY_BYTES, remaining_total), rel, stage_dir
        )
        if read_err is not None or raw is None:
            errors.append(read_err or f"Failed to read {rel}")
            continue
        read_total_bytes += len(raw)
        if len(raw) != exp_bytes:
            errors.append(f"Byte-size mismatch for {rel}: expected {exp_bytes}, actual {len(raw)}")
            continue
        exp_sha = str(entry.get("sha256", ""))
        act_sha = hashlib.sha256(raw).hexdigest()
        if act_sha != exp_sha:
            errors.append(f"SHA-256 mismatch for {rel}: expected {exp_sha}, actual {act_sha}")
            continue
        if rel in fw_sources:
            fw_raw = fw_sources[rel].read_bytes()
            if raw != fw_raw:
                errors.append(f"Staged firmware module differs from firmware/pico2/{rel}")
                continue
        verified_files += 1
        total_bytes += len(raw)

    if isinstance(manifest, dict) and isinstance(manifest.get("file_count"), int):
        if int(manifest["file_count"]) != len(expected_paths):
            errors.append(
                f"Manifest file_count mismatch: declared {manifest['file_count']}, listed {len(expected_paths)}"
            )

    # Reject any unexpected extra files inside the staged directory (including __pycache__ / *.pyc)
    for rel in sorted(walk_files):
        if rel == "flash_manifest.json":
            continue
        if rel not in expected_paths:
            errors.append(f"Unexpected extra file in staged directory: {rel}")

    missing_req = [e for e in (*BASE_BUNDLE_ENTRIES, *sorted(fw_sources.keys())) if e not in expected_paths]
    if missing_req:
        errors.append("Missing required staged entries: " + ", ".join(missing_req))

    has_rl = RL_BUNDLE_ENTRY in expected_paths
    eff_mode = ("rl" if has_rl else "route") if mode == "auto" else mode
    if eff_mode == "rl" and not has_rl:
        errors.append("Requested mode='rl' but rl_policy_sim_export.py is not present in staged directory")

    # Abort before invoking AST/lint subprocesses if structural, symlink, size, or digest checks already failed
    lint_ok = False
    if not errors:
        errors.extend(_validate_sim_exports_in_dir(stage_dir, has_rl))
        if not errors:
            lint_ok, lint_error = _run_micropython_lint(stage_dir)
            if lint_error:
                errors.append(lint_error)

    if errors:
        return _make_receipt(
            STAGE_VERIFY_SCHEMA,
            False,
            errors,
            isolated_stage_import=False,
            manifest_schema=str(manifest.get("schema", "")) if isinstance(manifest, dict) else "",
            verified_files=verified_files,
            total_bytes=total_bytes,
            has_rl_policy=has_rl,
            mode=eff_mode,
            lint_ok=lint_ok,
        )

    # Isolated subprocess FakeHal dry-run importing main_v2 strictly from <stage_dir> (no firmware/pico2 on sys.path)
    dry_res = _run_isolated_dry_run(
        stage_resolved,
        mode=eff_mode,
        assigned_box=assigned_box,
        max_steps=max_steps,
        run_bench=run_bench,
        has_rl=has_rl,
        run_floor=run_floor,
        check_stage_isolation=True,
        mission_log_out=mission_log_out,
        e03_log_out=e03_log_out,
        verify_godot_replay=verify_godot_replay,
        world_id=world_id,
        godot_bin=godot_bin,
    )
    if "preflight" not in dry_res:
        return _make_receipt(
            STAGE_VERIFY_SCHEMA,
            False,
            list(dry_res.get("errors", [])),
            isolated_stage_import=False,
            manifest_schema=FLASH_STAGE_SCHEMA,
            verified_files=verified_files,
            total_bytes=total_bytes,
            has_rl_policy=has_rl,
            mode=eff_mode,
            lint_ok=lint_ok,
        )

    return _make_receipt(
        STAGE_VERIFY_SCHEMA,
        bool(dry_res["ok"]) and lint_ok,
        list(dry_res["errors"]),
        isolated_stage_import=bool(dry_res["isolated_stage_import"]),
        disclaimer=(
            "AI-assisted isolated staged-directory verification using FakeHal — "
            "not physical Pico 2 hardware, flashed MicroPython, or competition qualification."
        ),
        manifest_schema=FLASH_STAGE_SCHEMA,
        verified_files=verified_files,
        total_bytes=total_bytes,
        has_rl_policy=has_rl,
        mode=eff_mode,
        lint_ok=lint_ok,
        preflight=dry_res["preflight"],
        bench=dry_res["bench"],
        floor=dry_res["floor"],
        mission=dry_res["mission"],
        godot_replay=dry_res["godot_replay"],
    )


def verify_flash_bundle_zip(
    bundle_zip: pathlib.Path,
    *,
    mode: str = "auto",
    assigned_box: int = 1,
    max_steps: int = 120,
    run_bench: bool = True,
    run_floor: bool = True,
    mission_log_out: pathlib.Path | None = None,
    e03_log_out: pathlib.Path | None = None,
    stage_dir: pathlib.Path | None = None,
    verify_godot_replay: bool = False,
    world_id: str = "world-ccw-line-sq-adv-align",
    godot_bin: str | None = None,
) -> dict[str, Any]:
    """Validate manifest, MicroPython lint, RT10 routes, and run synthetic main_v2 dry-run."""
    _validate_dry_run_args(mode, assigned_box, max_steps, run_floor, e03_log_out)
    if stage_dir is not None:
        _assert_outputs_outside_dir(
            stage_dir,
            [("mission_log_out", mission_log_out), ("e03_log_out", e03_log_out)],
            root_label="stage_dir",
        )

    errors: list[str] = []
    if not bundle_zip.is_file():
        return _make_receipt(SCHEMA_VERSION, False, [f"Bundle ZIP not found: {bundle_zip.name}"])

    with tempfile.TemporaryDirectory() as tmp_dir:
        tmp = pathlib.Path(tmp_dir)
        unpacked = tmp / "bundle"
        unpacked.mkdir(parents=True, exist_ok=True)
        names: list[str] = []
        has_rl = False
        try:
            with zipfile.ZipFile(bundle_zip, "r") as zf:
                infos = zf.infolist()
                raw_names = [m.filename for m in infos]
                has_rl = RL_BUNDLE_ENTRY in raw_names
                expected_set = set(BASE_BUNDLE_ENTRIES) | ({RL_BUNDLE_ENTRY} if has_rl else set())
                seen_names: set[str] = set()
                unexpected: list[str] = []
                valid_infos: list[zipfile.ZipInfo] = []
                declared_total = 0

                for member in infos:
                    fname = member.filename
                    if fname in seen_names:
                        errors.append(f"Duplicate ZIP entry: {fname}")
                        continue
                    seen_names.add(fname)
                    names.append(fname)
                    if member.is_dir() or fname.endswith("/"):
                        errors.append(f"Directory ZIP entry not permitted: {fname}")
                        continue
                    if "\\" in fname or fname.startswith("/") or ".." in pathlib.PurePosixPath(fname).parts:
                        errors.append(f"Unsafe ZIP entry path: {fname}")
                        continue
                    if stat.S_ISLNK((member.external_attr >> 16) & 0xFFFF):
                        errors.append(f"Symlink ZIP entry not permitted: {fname}")
                        continue
                    if fname not in expected_set:
                        unexpected.append(fname)
                        continue
                    if member.file_size < 0 or member.file_size > MAX_ZIP_ENTRY_BYTES:
                        errors.append(
                            f"ZIP entry exceeds {MAX_ZIP_ENTRY_BYTES} byte limit: {fname} ({member.file_size} bytes)"
                        )
                        continue
                    declared_total += member.file_size
                    if declared_total > MAX_ZIP_TOTAL_BYTES:
                        errors.append(
                            f"ZIP total uncompressed size exceeds {MAX_ZIP_TOTAL_BYTES} byte limit"
                        )
                        break
                    valid_infos.append(member)

                missing_base = [e for e in BASE_BUNDLE_ENTRIES if e not in seen_names]
                if missing_base:
                    errors.append("Missing required bundle entries: " + ", ".join(missing_base))
                if unexpected:
                    errors.append("Unexpected ZIP entries: " + ", ".join(unexpected))

                if not errors:
                    unpacked_resolved = unpacked.resolve()
                    actual_total = 0
                    for member in valid_infos:
                        dst = unpacked / member.filename
                        dst.parent.mkdir(parents=True, exist_ok=True)
                        if not dst.resolve().is_relative_to(unpacked_resolved):
                            errors.append(f"ZIP entry escapes bundle directory: {member.filename}")
                            break
                        entry_bytes = 0
                        with zf.open(member, "r") as src_f, dst.open("wb") as out_f:
                            while True:
                                chunk = src_f.read(65536)
                                if not chunk:
                                    break
                                entry_bytes += len(chunk)
                                actual_total += len(chunk)
                                if entry_bytes > MAX_ZIP_ENTRY_BYTES:
                                    errors.append(
                                        f"ZIP entry exceeded {MAX_ZIP_ENTRY_BYTES} byte limit during extraction: {member.filename}"
                                    )
                                    break
                                if actual_total > MAX_ZIP_TOTAL_BYTES:
                                    errors.append(
                                        f"ZIP total decompressed size exceeded {MAX_ZIP_TOTAL_BYTES} byte limit"
                                    )
                                    break
                                out_f.write(chunk)
                        if errors:
                            break
        except Exception as exc:
            detail = _sanitize_host_paths(str(exc), bundle_zip.parent, unpacked, REPO_ROOT)
            return _make_receipt(SCHEMA_VERSION, False, [f"Failed to read ZIP archive: {detail}"])

        eff_mode = ("rl" if has_rl else "route") if mode == "auto" else mode
        if eff_mode == "rl" and not has_rl:
            errors.append("Requested mode='rl' but rl_policy_sim_export.py is not present in bundle")

        lint_ok = False
        if not errors:
            # Enforce pure constant-assignment AST check on *_sim_export.py before lint/dry-run
            errors.extend(_validate_sim_exports_in_dir(unpacked, has_rl))
            py_files = sorted(
                p for p in unpacked.rglob("*.py") if not p.is_symlink() and p.is_file()
            )
            if not errors and py_files:
                lint_ok, lint_error = _run_micropython_lint(unpacked)
                if lint_error:
                    errors.append(lint_error)

        if errors:
            return _make_receipt(
                SCHEMA_VERSION,
                False,
                errors,
                entry_count=len(names),
                has_rl_policy=has_rl,
                mode=eff_mode,
                lint_ok=lint_ok,
            )

        dry_res = _run_isolated_dry_run(
            unpacked,
            mode=eff_mode,
            assigned_box=assigned_box,
            max_steps=max_steps,
            run_bench=run_bench,
            has_rl=has_rl,
            run_floor=run_floor,
            check_stage_isolation=False,
            mission_log_out=mission_log_out,
            e03_log_out=e03_log_out,
            verify_godot_replay=verify_godot_replay,
            world_id=world_id,
            godot_bin=godot_bin,
        )
        all_errors = list(dry_res.get("errors", []))
        if "preflight" not in dry_res:
            return _make_receipt(
                SCHEMA_VERSION,
                False,
                all_errors,
                entry_count=len(names),
                has_rl_policy=has_rl,
                mode=eff_mode,
                lint_ok=lint_ok,
            )

        stage_rep: dict[str, Any] | None = None
        if stage_dir is not None and bool(dry_res["ok"]) and lint_ok:
            try:
                stage_rep = stage_flash_directory(
                    unpacked,
                    stage_dir,
                    mode=eff_mode,
                    assigned_box=assigned_box,
                    has_rl_policy=has_rl,
                )
            except (OSError, ValueError) as exc:
                redact_roots: list[pathlib.Path] = [stage_dir, stage_dir.parent, unpacked, REPO_ROOT]
                try:
                    redact_roots.append(stage_dir.resolve().parent)
                except OSError:
                    pass
                all_errors.append(_sanitize_host_paths(str(exc), *redact_roots))
                stage_rep = None
            else:
                if not stage_rep.get("ok"):
                    all_errors.append(stage_rep.get("lint_error") or "Staged flash directory failed MicroPython lint")

        ok = (
            bool(dry_res["ok"])
            and lint_ok
            and (stage_dir is None or (stage_rep is not None and bool(stage_rep.get("ok"))))
            and not all_errors
        )
        return _make_receipt(
            SCHEMA_VERSION,
            ok,
            all_errors,
            disclaimer=(
                "AI-assisted synthetic host dry-run using FakeHal — "
                "not physical Pico 2 hardware, flashed MicroPython, or competition qualification."
            ),
            entry_count=len(names),
            has_rl_policy=has_rl,
            mode=eff_mode,
            lint_ok=lint_ok,
            preflight=dry_res["preflight"],
            bench=dry_res["bench"],
            floor=dry_res["floor"],
            mission=dry_res["mission"],
            godot_replay=dry_res["godot_replay"],
            stage=stage_rep,
        )


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(
        description="Pre-flash lint + synthetic FakeHal dry-run verifier for Pico 2 Flash Bundle ZIPs."
    )
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument(
        "--bundle",
        help="Path to an exported pico2_flash_bundle.zip file (10- or 11-entry, <=1 MiB/entry, <=10 MiB total).",
    )
    src.add_argument(
        "--generate-from-godot",
        action="store_true",
        help="Export a live bundle via headless Godot before verifying it.",
    )
    src.add_argument(
        "--verify-stage",
        default=None,
        help="Path to an existing --stage-dir directory to verify firmware/bundle SHA-256 digests, reject symlinks/extra files, lint, and run an isolated FakeHal dry-run (cannot be combined with --stage-dir).",
    )
    ap.add_argument("--include-rl-policy", action="store_true", help="Include rl_policy_sim_export.py when generating.")
    ap.add_argument("--controller", default="rl_mlp_sensed_pico2_policy", help="Controller mode when generating.")
    ap.add_argument(
        "--world",
        default="world-ccw-line-sq-adv-align",
        help="World ID for --generate-from-godot and --verify-godot-replay (default: world-ccw-line-sq-adv-align).",
    )
    ap.add_argument("--godot-bin", default=None, help="Optional explicit Godot binary path.")
    ap.add_argument("--mode", choices=["auto", "route", "rl"], default="auto", help="Dry-run mission mode.")
    ap.add_argument("--assigned-box", type=int, default=1, choices=[1, 2, 3], help="Assigned pit box.")
    ap.add_argument(
        "--max-steps",
        type=int,
        default=120,
        help=f"200 Hz ticks for mission dry-run ([1, {MAX_DRY_RUN_STEPS}], default 120).",
    )
    ap.add_argument("--skip-bench", action="store_true", help="Skip E02 bench dry-run.")
    ap.add_argument("--skip-floor", action="store_true", help="Skip E03 straight floor dry-run.")
    ap.add_argument(
        "--json-out",
        default=None,
        help="Optional output path for pico2-bundle-verify/1 or pico2-stage-verify/1 JSON receipt.",
    )
    ap.add_argument("--mission-log-out", default=None, help="Optional output path for mission-log-v1 JSONL.")
    ap.add_argument(
        "--e03-log-out",
        default=None,
        help="Optional output path for E03 telemetry-v1 JSONL (cannot be combined with --skip-floor).",
    )
    ap.add_argument(
        "--stage-dir",
        default=None,
        help=(
            "Optional dedicated empty or previously staged pico2-flash-stage/1 directory to stage "
            "firmware/pico2/*.py + unpacked bundle + flash_manifest.json when verification passes "
            "(WARNING: unrelated files and subdirectories inside a reused stage directory are recursively "
            "deleted; cannot be combined with --verify-stage or enclose --mission-log-out/--e03-log-out/--json-out)."
        ),
    )
    ap.add_argument(
        "--verify-godot-replay",
        action="store_true",
        help="Import emitted mission-log-v1 JSONL back into headless Godot MatchReplay.",
    )
    args = ap.parse_args(argv)

    if args.max_steps < 1 or args.max_steps > MAX_DRY_RUN_STEPS:
        ap.error(f"--max-steps must be between 1 and {MAX_DRY_RUN_STEPS} (got {args.max_steps})")

    if args.skip_floor and args.e03_log_out:
        ap.error("--e03-log-out cannot be combined with --skip-floor")

    if args.verify_stage:
        if args.stage_dir:
            ap.error("--stage-dir cannot be combined with --verify-stage")
        verify_p = pathlib.Path(args.verify_stage)
        try:
            _assert_outputs_outside_dir(
                verify_p,
                [
                    ("--mission-log-out", pathlib.Path(args.mission_log_out) if args.mission_log_out else None),
                    ("--e03-log-out", pathlib.Path(args.e03_log_out) if args.e03_log_out else None),
                    ("--json-out", pathlib.Path(args.json_out) if args.json_out else None),
                ],
                root_label="--verify-stage",
            )
        except ValueError as exc:
            ap.error(str(exc))
        receipt = verify_staged_flash_dir(
            verify_p,
            mode=str(args.mode),
            assigned_box=int(args.assigned_box),
            max_steps=int(args.max_steps),
            run_bench=not bool(args.skip_bench),
            run_floor=not bool(args.skip_floor),
            mission_log_out=pathlib.Path(args.mission_log_out) if args.mission_log_out else None,
            e03_log_out=pathlib.Path(args.e03_log_out) if args.e03_log_out else None,
            verify_godot_replay=bool(args.verify_godot_replay),
            world_id=str(args.world),
            godot_bin=args.godot_bin,
        )
    else:
        stage_p = pathlib.Path(args.stage_dir) if args.stage_dir else None
        if stage_p is not None:
            try:
                _assert_outputs_outside_dir(
                    stage_p,
                    [
                        ("--mission-log-out", pathlib.Path(args.mission_log_out) if args.mission_log_out else None),
                        ("--e03-log-out", pathlib.Path(args.e03_log_out) if args.e03_log_out else None),
                        ("--json-out", pathlib.Path(args.json_out) if args.json_out else None),
                    ],
                    root_label="--stage-dir",
                )
            except ValueError as exc:
                ap.error(str(exc))
        with tempfile.TemporaryDirectory() as tmp_gen:
            gen_error: str | None = None
            if args.generate_from_godot:
                bundle_path = pathlib.Path(tmp_gen) / "generated_pico2_flash_bundle.zip"
                try:
                    generate_flash_bundle_from_godot(
                        bundle_path,
                        include_rl_policy=bool(args.include_rl_policy),
                        controller_mode=str(args.controller),
                        world_id=str(args.world),
                        godot_bin=args.godot_bin,
                    )
                except (OSError, RuntimeError, ValueError) as exc:
                    gen_error = _sanitize_host_paths(str(exc), GODOT_PROJECT, REPO_ROOT, pathlib.Path(tmp_gen))
            else:
                bundle_path = pathlib.Path(args.bundle)

            if gen_error is not None:
                receipt = _make_receipt(SCHEMA_VERSION, False, [gen_error])
            else:
                receipt = verify_flash_bundle_zip(
                    bundle_path,
                    mode=str(args.mode),
                    assigned_box=int(args.assigned_box),
                    max_steps=int(args.max_steps),
                    run_bench=not bool(args.skip_bench),
                    run_floor=not bool(args.skip_floor),
                    mission_log_out=pathlib.Path(args.mission_log_out) if args.mission_log_out else None,
                    e03_log_out=pathlib.Path(args.e03_log_out) if args.e03_log_out else None,
                    stage_dir=stage_p,
                    verify_godot_replay=bool(args.verify_godot_replay),
                    world_id=str(args.world),
                    godot_bin=args.godot_bin,
                )

    out_txt = json.dumps(receipt, indent=2, sort_keys=True)
    if args.json_out:
        out_p = pathlib.Path(args.json_out)
        out_p.parent.mkdir(parents=True, exist_ok=True)
        out_p.write_text(out_txt + "\n", encoding="utf-8")
    print(out_txt)
    return 0 if receipt.get("ok") else 1


if __name__ == "__main__":
    raise SystemExit(main())
