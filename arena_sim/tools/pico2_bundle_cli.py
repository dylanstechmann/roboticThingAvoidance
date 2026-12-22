#!/usr/bin/env python3
"""Pre-flash dry-run verifier CLI for Godot-exported Pico 2 Flash Bundle ZIPs.

Unpacks any 10-entry (route) or 11-entry (+ rl_policy_sim_export.py) Pico 2 Flash Bundle
ZIP in an isolated temp workspace, validates the PKZIP manifest and RT10 headers, runs
tools/micropython_lint.py on every exported .py module, and executes a synthetic host
FakeHal dry-run through firmware/pico2/main_v2.py (preflight -> E02 bench -> mission).

Synthetic host simulation only — NOT physical Pico 2 hardware or flashed MicroPython validation.
"""
from __future__ import annotations

import argparse
import base64
import hashlib
import importlib
import json
import pathlib
import shutil
import subprocess
import sys
import tempfile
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


def _resolve_godot_bin(explicit: str | None = None) -> str:
    if explicit:
        return explicit
    installer = ARENA_SIM_DIR / "tools" / "install_godot.sh"
    if installer.is_file():
        res = subprocess.run(["bash", str(installer)], capture_output=True, text=True, check=False)
        if res.returncode == 0:
            lines = [ln.strip() for ln in res.stdout.splitlines() if ln.strip()]
            if lines and pathlib.Path(lines[-1]).is_file():
                return lines[-1]
    found = shutil.which("godot") or shutil.which("godot4")
    if found:
        return found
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
    gbin = _resolve_godot_bin(godot_bin)
    script_src = f"""extends SceneTree
func _init() -> void:
\tvar cat := ArenaCatalog.load_default()
\tvar w := RulesetWorld.build(cat, "{world_id}", "cad_1x1", 1.0, 100, "single_plush")
\tvar cfg := RobotConfig.default_config(cat)
\tvar lay := ArenaLayoutModel.from_world(w)
\tvar mc := MissionController.new()
\tmc.reset(w, cfg, lay, {{"controller_mode": "{controller_mode}"}})
\tvar b64 := HardwareBridge.build_pico2_flash_bundle_zip_base64(
\t\tw, cfg, mc, "nominal", w.catalog_sha256, {"true" if include_rl_policy else "false"}
\t)
\tprint("BUNDLE_B64:" + b64)
\tquit(0)
"""
    with tempfile.NamedTemporaryFile(
        mode="w", suffix=".gd", dir=str(GODOT_PROJECT), delete=False, encoding="utf-8"
    ) as tf:
        tf.write(script_src)
        gd_path = pathlib.Path(tf.name)
    try:
        res = subprocess.run(
            [gbin, "--headless", "--path", str(GODOT_PROJECT), "--script", f"res://{gd_path.name}"],
            capture_output=True,
            text=True,
            check=False,
            timeout=90,
        )
    finally:
        gd_path.unlink(missing_ok=True)
    if res.returncode != 0:
        raise RuntimeError(f"Godot flash bundle export failed (rc={res.returncode}):\n{res.stdout}\n{res.stderr}")
    b64_line = ""
    for line in res.stdout.splitlines():
        if line.startswith("BUNDLE_B64:"):
            b64_line = line[len("BUNDLE_B64:"):].strip()
            break
    if not b64_line:
        raise RuntimeError(f"Godot export did not emit BUNDLE_B64 marker:\n{res.stdout}\n{res.stderr}")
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
    gbin = _resolve_godot_bin(godot_bin)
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
    with tempfile.NamedTemporaryFile(
        mode="w", suffix=".gd", dir=str(GODOT_PROJECT), delete=False, encoding="utf-8"
    ) as tf:
        tf.write(script_src)
        gd_path = pathlib.Path(tf.name)
    try:
        res = subprocess.run(
            [gbin, "--headless", "--path", str(GODOT_PROJECT), "--script", f"res://{gd_path.name}"],
            capture_output=True,
            text=True,
            check=False,
            timeout=90,
        )
    finally:
        gd_path.unlink(missing_ok=True)
    for line in res.stdout.splitlines():
        if line.startswith("REPLAY_JSON:"):
            parsed = json.loads(line[len("REPLAY_JSON:"):].strip())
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
        "error": f"Godot MatchReplay check failed (rc={res.returncode}): {(res.stdout + res.stderr).strip()[:400]}",
        "frames": 0,
        "final_phase": "",
    }


def stage_flash_directory(
    unpacked_bundle_dir: pathlib.Path,
    stage_dir: pathlib.Path,
    *,
    mode: str,
    assigned_box: int,
    has_rl_policy: bool,
) -> dict[str, Any]:
    """Assemble a self-contained Pico 2 flash staging dir with SHA-256 manifest & full MicroPython lint."""
    stage_dir.mkdir(parents=True, exist_ok=True)
    origin_map: dict[str, str] = {}

    # Copy firmware/pico2/*.py read-only (never mutating repo files)
    for src_py in sorted(p for p in PICO2_DIR.glob("*.py") if p.is_file()):
        dst = stage_dir / src_py.name
        shutil.copyfile(src_py, dst)
        origin_map[src_py.name] = "firmware/pico2"

    # Copy unpacked bundle routes/*.rt and *_sim_export.py modules
    for src_b in sorted(p for p in unpacked_bundle_dir.rglob("*") if p.is_file()):
        rel = src_b.relative_to(unpacked_bundle_dir).as_posix()
        dst = stage_dir / rel
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(src_b, dst)
        origin_map[rel] = "bundle"

    # Run MicroPython lint across the entire staged directory
    lres = subprocess.run(
        [sys.executable, "-I", str(LINT_SCRIPT), str(stage_dir)],
        capture_output=True,
        text=True,
        check=False,
    )
    stage_lint_ok = (lres.returncode == 0)

    file_entries: list[dict[str, Any]] = []
    total_bytes = 0
    for rel_posix in sorted(origin_map):
        raw = (stage_dir / rel_posix).read_bytes()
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
        "lint_ok": stage_lint_ok,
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
    manifest_path = stage_dir / "flash_manifest.json"
    manifest_path.write_text(json.dumps(manifest, indent=2, sort_keys=True) + "\n", encoding="utf-8")

    return {
        "ok": stage_lint_ok,
        "schema": FLASH_STAGE_SCHEMA,
        "lint_ok": stage_lint_ok,
        "file_count": len(file_entries),
        "total_bytes": total_bytes,
        "manifest_file": "flash_manifest.json",
        "not_flashed_on_hardware": True,
    }


def _sanitize_host_paths(text: str, *roots: pathlib.Path) -> str:
    out = text
    for root in roots:
        for cand in (str(root.resolve()), str(root)):
            if cand:
                out = out.replace(cand, "<redacted>")
    return out


_ISOLATED_STAGE_DRY_RUN_SCRIPT = r"""
import json
import pathlib
import sys

stage_dir = pathlib.Path(sys.argv[1]).resolve()
fw_dir = pathlib.Path(sys.argv[2]).resolve()
run_out = pathlib.Path(sys.argv[3]).resolve()
eff_mode = sys.argv[4]
assigned_box = int(sys.argv[5])
max_steps = int(sys.argv[6])
run_bench = bool(int(sys.argv[7]))
has_rl = bool(int(sys.argv[8]))
run_floor = bool(int(sys.argv[9]))

pico2_resolved = (fw_dir / "pico2").resolve()
clean_sys_path = [str(stage_dir), str(fw_dir)]
for entry in sys.path:
    if not entry:
        continue
    try:
        ep = pathlib.Path(entry).resolve()
    except OSError:
        continue
    if ep in (stage_dir, fw_dir, pico2_resolved):
        continue
    clean_sys_path.append(entry)
sys.path[:] = clean_sys_path

import main_v2
from host_tests.fakes import FakeHal


class _DryRunHal(FakeHal):
    def __init__(self) -> None:
        super().__init__(step_us=500)

    def battery_v(self) -> float:
        return 12.1

    def read_tof_rays(self) -> list[float]:
        return [22.0, 20.0, 12.0, 12.0]


routes_dir = str(stage_dir / "routes")
pf_rep = main_v2.preflight(routes_dir=routes_dir, include_rl=has_rl, hal=_DryRunHal())

bench_rep = None
if run_bench:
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

checked_mods = [
    "config",
    "main_v2",
    "preflight_v2",
    "mission_v2",
    "config_sim_export",
    "field_tables_sim_export",
]
if has_rl:
    checked_mods.append("rl_policy_sim_export")

import_errors = []
for mod_name in checked_mods:
    mod = sys.modules.get(mod_name)
    mod_file = getattr(mod, "__file__", None) if mod is not None else None
    if not mod_file:
        import_errors.append(f"Module {mod_name} was not imported from staged directory")
        continue
    if pathlib.Path(mod_file).resolve().parent != stage_dir:
        import_errors.append(f"Module {mod_name} resolved outside staged directory")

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
        "calibrated": bool(bench_rep["calibrated"]),
    },
    "floor": None if floor_rep is None else {
        "summary": dict(floor_rep["summary"]),
        "records": int(floor_rep["records"]),
        "calibrated": bool(floor_rep["calibrated"]),
    },
    "mission": {
        "ok": bool(mission_rep.get("ok")),
        "reason": str(mission_rep.get("reason", "")),
        "mode": eff_mode,
        "state": mission_rep.get("state"),
        "steps": int(mission_rep.get("steps", 0)),
        "telemetry_records": int(mission_rep.get("telemetry_records", 0)),
        "mission_log_records": int(mission_rep.get("mission_log_records", 0)),
    },
    "mission_log_name": ml_name,
    "e03_log_name": e03_name,
}
print("STAGE_DRY_RUN_JSON:" + json.dumps(result, sort_keys=True))
"""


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
    if mode not in ("auto", "route", "rl"):
        raise ValueError(f"Unsupported mode {mode!r}; expected auto|route|rl")
    if assigned_box not in (1, 2, 3):
        raise ValueError(f"assigned_box must be 1, 2, or 3 (got {assigned_box})")

    errors: list[str] = []
    if not stage_dir.is_dir():
        return {
            "schema": STAGE_VERIFY_SCHEMA,
            "ok": False,
            "synthetic_host_only": True,
            "not_flashed_on_hardware": True,
            "isolated_stage_import": False,
            "errors": [f"Staged directory not found: {stage_dir.name}"],
        }

    manifest_path = stage_dir / "flash_manifest.json"
    if not manifest_path.is_file():
        return {
            "schema": STAGE_VERIFY_SCHEMA,
            "ok": False,
            "synthetic_host_only": True,
            "not_flashed_on_hardware": True,
            "isolated_stage_import": False,
            "errors": ["Missing flash_manifest.json in staged directory"],
        }

    try:
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    except Exception as exc:
        return {
            "schema": STAGE_VERIFY_SCHEMA,
            "ok": False,
            "synthetic_host_only": True,
            "not_flashed_on_hardware": True,
            "isolated_stage_import": False,
            "errors": [f"Failed to parse flash_manifest.json: {exc}"],
        }

    if not isinstance(manifest, dict) or manifest.get("schema") != FLASH_STAGE_SCHEMA:
        errors.append(
            f"Unsupported manifest schema: expected {FLASH_STAGE_SCHEMA!r}, got {manifest.get('schema') if isinstance(manifest, dict) else type(manifest).__name__!r}"
        )

    files_list = manifest.get("files") if isinstance(manifest, dict) else None
    if not isinstance(files_list, list) or not files_list:
        errors.append("flash_manifest.json missing non-empty 'files' list")
        files_list = []

    stage_resolved = stage_dir.resolve()
    expected_paths: set[str] = set()
    verified_files = 0
    total_bytes = 0

    for idx, entry in enumerate(files_list):
        if not isinstance(entry, dict):
            errors.append(f"Manifest entry #{idx} is not an object")
            continue
        rel = str(entry.get("path", ""))
        if not rel or rel.startswith("/") or ".." in pathlib.PurePosixPath(rel).parts:
            errors.append(f"Unsafe manifest path at index {idx}: {rel!r}")
            continue
        if rel in expected_paths:
            errors.append(f"Duplicate manifest entry: {rel}")
            continue
        expected_paths.add(rel)
        fp = (stage_dir / rel).resolve()
        if stage_resolved not in fp.parents:
            errors.append(f"Manifest path escapes stage directory: {rel}")
            continue
        if not fp.is_file():
            errors.append(f"Missing staged file listed in manifest: {rel}")
            continue
        raw = fp.read_bytes()
        exp_bytes = entry.get("bytes")
        exp_sha = str(entry.get("sha256", ""))
        act_sha = hashlib.sha256(raw).hexdigest()
        if not isinstance(exp_bytes, int) or len(raw) != exp_bytes:
            errors.append(f"Byte-size mismatch for {rel}: expected {exp_bytes}, actual {len(raw)}")
            continue
        if act_sha != exp_sha:
            errors.append(f"SHA-256 mismatch for {rel}: expected {exp_sha}, actual {act_sha}")
            continue
        verified_files += 1
        total_bytes += len(raw)

    if isinstance(manifest, dict) and isinstance(manifest.get("file_count"), int):
        if int(manifest["file_count"]) != len(expected_paths):
            errors.append(
                f"Manifest file_count mismatch: declared {manifest['file_count']}, listed {len(expected_paths)}"
            )

    # Reject any unexpected extra files inside the staged directory
    for p in sorted(stage_dir.rglob("*")):
        if not p.is_file():
            continue
        rel = p.relative_to(stage_dir).as_posix()
        rel_parts = pathlib.PurePosixPath(rel).parts
        if rel == "flash_manifest.json" or "__pycache__" in rel_parts or rel.endswith(".pyc"):
            continue
        if rel not in expected_paths:
            errors.append(f"Unexpected extra file in staged directory: {rel}")

    missing_req = [e for e in (*BASE_BUNDLE_ENTRIES, "main_v2.py", "config.py") if e not in expected_paths]
    if missing_req:
        errors.append("Missing required staged entries: " + ", ".join(missing_req))

    has_rl = RL_BUNDLE_ENTRY in expected_paths
    eff_mode = ("rl" if has_rl else "route") if mode == "auto" else mode
    if eff_mode == "rl" and not has_rl:
        errors.append("Requested mode='rl' but rl_policy_sim_export.py is not present in staged directory")

    # Re-run MicroPython lint across the staged directory
    lres = subprocess.run(
        [sys.executable, "-I", str(LINT_SCRIPT), str(stage_dir)],
        capture_output=True,
        text=True,
        check=False,
    )
    lint_ok = (lres.returncode == 0)
    if not lint_ok:
        lint_detail = _sanitize_host_paths((lres.stdout + lres.stderr).strip(), stage_dir, REPO_ROOT)
        errors.append(f"MicroPython lint failed: {lint_detail[:400]}")

    if errors:
        return {
            "schema": STAGE_VERIFY_SCHEMA,
            "ok": False,
            "synthetic_host_only": True,
            "not_flashed_on_hardware": True,
            "isolated_stage_import": False,
            "manifest_schema": str(manifest.get("schema", "")) if isinstance(manifest, dict) else "",
            "verified_files": verified_files,
            "total_bytes": total_bytes,
            "has_rl_policy": has_rl,
            "mode": eff_mode,
            "lint_ok": lint_ok,
            "errors": errors,
        }

    # Isolated subprocess FakeHal dry-run importing main_v2 strictly from <stage_dir> (no firmware/pico2 on sys.path)
    with tempfile.TemporaryDirectory() as tmp_run:
        run_out = pathlib.Path(tmp_run) / "run_out"
        run_out.mkdir(parents=True, exist_ok=True)
        proc = subprocess.run(
            [
                sys.executable,
                "-I",
                "-B",
                "-c",
                _ISOLATED_STAGE_DRY_RUN_SCRIPT,
                str(stage_resolved),
                str(FIRMWARE_DIR.resolve()),
                str(run_out.resolve()),
                eff_mode,
                str(assigned_box),
                str(max_steps),
                "1" if run_bench else "0",
                "1" if has_rl else "0",
                "1" if run_floor else "0",
            ],
            cwd=str(tmp_run),
            capture_output=True,
            text=True,
            check=False,
            timeout=90,
        )

        sub_payload: dict[str, Any] | None = None
        for line in proc.stdout.splitlines():
            if line.startswith("STAGE_DRY_RUN_JSON:"):
                sub_payload = json.loads(line[len("STAGE_DRY_RUN_JSON:"):].strip())
                break

        if proc.returncode != 0 or sub_payload is None:
            detail = _sanitize_host_paths((proc.stdout + "\n" + proc.stderr).strip(), stage_dir, REPO_ROOT, run_out)
            errors.append(f"Isolated stage FakeHal dry-run failed (rc={proc.returncode}): {detail[:400]}")
            return {
                "schema": STAGE_VERIFY_SCHEMA,
                "ok": False,
                "synthetic_host_only": True,
                "not_flashed_on_hardware": True,
                "isolated_stage_import": False,
                "manifest_schema": FLASH_STAGE_SCHEMA,
                "verified_files": verified_files,
                "total_bytes": total_bytes,
                "has_rl_policy": has_rl,
                "mode": eff_mode,
                "lint_ok": lint_ok,
                "errors": errors,
            }

        for ie in sub_payload.get("import_errors", []):
            errors.append(str(ie))
        isolated_ok = bool(sub_payload.get("isolated_stage_import", False))
        pf_rep = sub_payload.get("preflight", {})
        bench_rep = sub_payload.get("bench")
        floor_rep = sub_payload.get("floor")
        mission_rep = sub_payload.get("mission", {})
        ml_name = str(sub_payload.get("mission_log_name", ""))
        ml_path = (run_out / ml_name) if ml_name else None
        e03_name = str(sub_payload.get("e03_log_name", ""))
        e03_path = (run_out / e03_name) if e03_name else None

        if mission_log_out is not None and mission_rep.get("ok") and ml_path is not None and ml_path.is_file():
            mission_log_out.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(ml_path, mission_log_out)

        if e03_log_out is not None and e03_path is not None and e03_path.is_file():
            e03_log_out.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(e03_path, e03_log_out)

        godot_replay_rep: dict[str, Any] | None = None
        if verify_godot_replay:
            if mission_rep.get("ok") and ml_path is not None and ml_path.is_file():
                godot_replay_rep = verify_mission_log_in_godot(
                    ml_path,
                    world_id=world_id,
                    godot_bin=godot_bin,
                )
            else:
                godot_replay_rep = {
                    "ok": False,
                    "error": "Isolated stage mission dry-run did not emit a mission-log-v1 file",
                    "frames": 0,
                    "final_phase": "",
                }
            if not godot_replay_rep.get("ok"):
                errors.append(
                    f"Godot MatchReplay verification failed: {godot_replay_rep.get('error', 'unknown error')}"
                )

        if not pf_rep.get("ok"):
            errors.append("Preflight failed: " + ", ".join(pf_rep.get("failed", [])))
        if floor_rep is not None and floor_rep.get("summary", {}).get("result") != "completed":
            errors.append(f"E03 floor dry-run failed: {floor_rep.get('summary', {})}")
        if not mission_rep.get("ok"):
            errors.append(f"Mission dry-run failed: {mission_rep.get('reason', '')}")

        ok = (
            isolated_ok
            and lint_ok
            and bool(pf_rep.get("ok"))
            and bool(mission_rep.get("ok"))
            and (bench_rep is None or bench_rep.get("outcome") == "completed")
            and (floor_rep is None or floor_rep.get("summary", {}).get("result") == "completed")
            and (godot_replay_rep is None or bool(godot_replay_rep.get("ok")))
            and not errors
        )

        return {
            "schema": STAGE_VERIFY_SCHEMA,
            "ok": ok,
            "synthetic_host_only": True,
            "not_flashed_on_hardware": True,
            "isolated_stage_import": isolated_ok,
            "disclaimer": (
                "AI-assisted isolated staged-directory verification using FakeHal — "
                "not physical Pico 2 hardware, flashed MicroPython, or competition qualification."
            ),
            "manifest_schema": FLASH_STAGE_SCHEMA,
            "verified_files": verified_files,
            "total_bytes": total_bytes,
            "has_rl_policy": has_rl,
            "mode": eff_mode,
            "lint_ok": lint_ok,
            "preflight": pf_rep,
            "bench": bench_rep,
            "floor": floor_rep,
            "mission": {
                "ok": bool(mission_rep.get("ok")),
                "mode": eff_mode,
                "state": mission_rep.get("state"),
                "steps": int(mission_rep.get("steps", 0)),
                "telemetry_records": int(mission_rep.get("telemetry_records", 0)),
                "mission_log_records": int(mission_rep.get("mission_log_records", 0)),
            },
            "godot_replay": godot_replay_rep,
            "errors": errors,
        }


def _make_dry_run_hal(bus_v: float = 12.1) -> Any:
    if str(FIRMWARE_DIR) not in sys.path:
        sys.path.insert(0, str(FIRMWARE_DIR))
    if str(PICO2_DIR) not in sys.path:
        sys.path.insert(0, str(PICO2_DIR))
    from host_tests.fakes import FakeHal

    class _DryRunHal(FakeHal):
        def __init__(self) -> None:
            super().__init__(step_us=500)

        def battery_v(self) -> float:
            return bus_v

        def read_tof_rays(self) -> list[float]:
            return [22.0, 20.0, 12.0, 12.0]

    return _DryRunHal()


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
    if mode not in ("auto", "route", "rl"):
        raise ValueError(f"Unsupported mode {mode!r}; expected auto|route|rl")
    if assigned_box not in (1, 2, 3):
        raise ValueError(f"assigned_box must be 1, 2, or 3 (got {assigned_box})")

    errors: list[str] = []
    if not bundle_zip.is_file():
        return {
            "schema": SCHEMA_VERSION,
            "ok": False,
            "synthetic_host_only": True,
            "errors": [f"Bundle ZIP not found: {bundle_zip.name}"],
        }

    with tempfile.TemporaryDirectory() as tmp_dir:
        tmp = pathlib.Path(tmp_dir)
        unpacked = tmp / "bundle"
        unpacked.mkdir(parents=True, exist_ok=True)
        try:
            with zipfile.ZipFile(bundle_zip, "r") as zf:
                names = zf.namelist()
                for member in zf.infolist():
                    if member.filename.startswith("/") or ".." in pathlib.PurePosixPath(member.filename).parts:
                        errors.append(f"Unsafe ZIP entry path: {member.filename}")
                if not errors:
                    zf.extractall(unpacked)
        except Exception as exc:
            return {
                "schema": SCHEMA_VERSION,
                "ok": False,
                "synthetic_host_only": True,
                "errors": [f"Failed to read ZIP archive: {exc}"],
            }

        missing_base = [e for e in BASE_BUNDLE_ENTRIES if e not in names]
        if missing_base:
            errors.append("Missing required bundle entries: " + ", ".join(missing_base))
        has_rl = RL_BUNDLE_ENTRY in names
        expected_set = set(BASE_BUNDLE_ENTRIES) | ({RL_BUNDLE_ENTRY} if has_rl else set())
        unexpected = [n for n in names if n not in expected_set]
        if unexpected:
            errors.append("Unexpected ZIP entries: " + ", ".join(unexpected))

        eff_mode = ("rl" if has_rl else "route") if mode == "auto" else mode
        if eff_mode == "rl" and not has_rl:
            errors.append("Requested mode='rl' but rl_policy_sim_export.py is not present in bundle")

        # Lint all exported .py files in the unpacked bundle directory against MicroPython RP2350 rules
        py_files = [str(unpacked / p) for p in sorted(names) if p.endswith(".py") and (unpacked / p).is_file()]
        lint_ok = False
        lint_detail = ""
        if py_files:
            lres = subprocess.run(
                [sys.executable, "-I", str(LINT_SCRIPT), str(unpacked)],
                capture_output=True,
                text=True,
                check=False,
            )
            lint_ok = (lres.returncode == 0)
            lint_detail = (lres.stdout + lres.stderr).strip()
            if not lint_ok:
                errors.append(f"MicroPython lint failed: {lint_detail}")

        if errors:
            return {
                "schema": SCHEMA_VERSION,
                "ok": False,
                "synthetic_host_only": True,
                "entry_count": len(names),
                "has_rl_policy": has_rl,
                "mode": eff_mode,
                "lint_ok": lint_ok,
                "errors": errors,
            }

        # Run main_v2 inside an isolated import scope pointing at unpacked bundle exports
        export_mods = ("config_sim_export", "field_tables_sim_export", "rl_policy_sim_export")
        saved_mods = {m: sys.modules.get(m) for m in export_mods}
        for m in export_mods:
            sys.modules.pop(m, None)
        sys.path.insert(0, str(unpacked))
        if str(PICO2_DIR) not in sys.path:
            sys.path.insert(0, str(PICO2_DIR))
        if str(FIRMWARE_DIR) not in sys.path:
            sys.path.insert(0, str(FIRMWARE_DIR))
        importlib.invalidate_caches()

        try:
            import main_v2

            routes_dir = str(unpacked / "routes")
            run_out = tmp / "run_out"
            run_out.mkdir(parents=True, exist_ok=True)

            hal_pf = _make_dry_run_hal()
            pf_rep = main_v2.preflight(routes_dir=routes_dir, include_rl=has_rl, hal=hal_pf)

            bench_rep = None
            if run_bench:
                hal_b = _make_dry_run_hal()
                bench_rep = main_v2.bench(
                    motor="both",
                    run_id=1,
                    hal=hal_b,
                    out_dir=str(run_out),
                    steps=(0.2, 0.4),
                    hold_ms=40,
                    settle_ms=10,
                )

            floor_rep = None
            if run_floor:
                hal_f = _make_dry_run_hal()
                floor_rep = main_v2.floor(
                    trial="straight",
                    speed_in_s=8.0,
                    length_m=0.15,
                    run_id=1,
                    hal=hal_f,
                    out_dir=str(run_out),
                )
                if e03_log_out is not None and floor_rep.get("path") and pathlib.Path(floor_rep["path"]).is_file():
                    e03_log_out.parent.mkdir(parents=True, exist_ok=True)
                    shutil.copyfile(floor_rep["path"], e03_log_out)

            def _sensor_feed(step_idx: int, _sess: Any) -> dict[str, Any]:
                return {
                    "gyro_rad_s": 0.0,
                    "tof_readings": [24.0, 24.0, 12.0, 12.0],
                    "observations": {"flag": True} if step_idx == 0 else {},
                }

            hal_m = _make_dry_run_hal()
            mission_rep = main_v2.mission(
                mode=eff_mode,
                routes_dir=routes_dir,
                assigned_box=assigned_box,
                run_id=1,
                max_steps=max_steps,
                require_preflight=True,
                hal=hal_m,
                out_dir=str(run_out),
                sensor_step_fn=_sensor_feed,
            )

            if mission_log_out is not None and mission_rep.get("ok") and mission_rep.get("mission_log_path"):
                mission_log_out.parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(mission_rep["mission_log_path"], mission_log_out)

            godot_replay_rep: dict[str, Any] | None = None
            if verify_godot_replay:
                ml_path = mission_rep.get("mission_log_path")
                if mission_rep.get("ok") and ml_path:
                    godot_replay_rep = verify_mission_log_in_godot(
                        pathlib.Path(ml_path),
                        world_id=world_id,
                        godot_bin=godot_bin,
                    )
                else:
                    godot_replay_rep = {
                        "ok": False,
                        "error": "Mission dry-run did not emit a mission-log-v1 file",
                        "frames": 0,
                        "final_phase": "",
                    }
                if not godot_replay_rep.get("ok"):
                    errors.append(
                        f"Godot MatchReplay verification failed: {godot_replay_rep.get('error', 'unknown error')}"
                    )

            stage_rep: dict[str, Any] | None = None
            if stage_dir is not None:
                stage_rep = stage_flash_directory(
                    unpacked,
                    stage_dir,
                    mode=eff_mode,
                    assigned_box=assigned_box,
                    has_rl_policy=has_rl,
                )
                if not stage_rep.get("ok"):
                    errors.append("Staged flash directory failed MicroPython lint")

            ok = (
                bool(pf_rep.get("ok"))
                and bool(mission_rep.get("ok"))
                and (bench_rep is None or bench_rep.get("outcome") == "completed")
                and (floor_rep is None or floor_rep.get("summary", {}).get("result") == "completed")
                and (godot_replay_rep is None or bool(godot_replay_rep.get("ok")))
                and (stage_rep is None or bool(stage_rep.get("ok")))
            )
            if not pf_rep.get("ok"):
                errors.append("Preflight failed: " + ", ".join(pf_rep.get("failed", [])))
            if floor_rep is not None and floor_rep.get("summary", {}).get("result") != "completed":
                errors.append(f"E03 floor dry-run failed: {floor_rep.get('summary', {})}")
            if not mission_rep.get("ok"):
                errors.append(f"Mission dry-run failed: {mission_rep.get('reason')}")
            return {
                "schema": SCHEMA_VERSION,
                "ok": ok,
                "synthetic_host_only": True,
                "disclaimer": (
                    "AI-assisted synthetic host dry-run using FakeHal — "
                    "not physical Pico 2 hardware, flashed MicroPython, or competition qualification."
                ),
                "entry_count": len(names),
                "has_rl_policy": has_rl,
                "mode": eff_mode,
                "lint_ok": lint_ok,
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
                    "calibrated": bool(bench_rep["calibrated"]),
                },
                "floor": None if floor_rep is None else {
                    "summary": dict(floor_rep["summary"]),
                    "records": int(floor_rep["records"]),
                    "calibrated": bool(floor_rep["calibrated"]),
                },
                "mission": {
                    "ok": bool(mission_rep.get("ok")),
                    "mode": eff_mode,
                    "state": mission_rep.get("state"),
                    "steps": int(mission_rep.get("steps", 0)),
                    "telemetry_records": int(mission_rep.get("telemetry_records", 0)),
                    "mission_log_records": int(mission_rep.get("mission_log_records", 0)),
                },
                "godot_replay": godot_replay_rep,
                "stage": stage_rep,
                "errors": errors,
            }
        finally:
            if str(unpacked) in sys.path:
                sys.path.remove(str(unpacked))
            for m in export_mods:
                if saved_mods[m] is None:
                    sys.modules.pop(m, None)
                else:
                    sys.modules[m] = saved_mods[m]
            importlib.invalidate_caches()


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(
        description="Pre-flash lint + synthetic FakeHal dry-run verifier for Pico 2 Flash Bundle ZIPs."
    )
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--bundle", help="Path to an exported pico2_flash_bundle.zip file.")
    src.add_argument(
        "--generate-from-godot",
        action="store_true",
        help="Export a live bundle via headless Godot before verifying it.",
    )
    src.add_argument(
        "--verify-stage",
        default=None,
        help="Path to an existing --stage-dir directory to verify SHA-256 digests, lint, and isolated FakeHal dry-run.",
    )
    ap.add_argument("--include-rl-policy", action="store_true", help="Include rl_policy_sim_export.py when generating.")
    ap.add_argument("--controller", default="rl_mlp_sensed_pico2_policy", help="Controller mode when generating.")
    ap.add_argument("--world", default="world-ccw-line-sq-adv-align", help="World ID when generating.")
    ap.add_argument("--godot-bin", default=None, help="Optional explicit Godot binary path.")
    ap.add_argument("--mode", choices=["auto", "route", "rl"], default="auto", help="Dry-run mission mode.")
    ap.add_argument("--assigned-box", type=int, default=1, choices=[1, 2, 3], help="Assigned pit box.")
    ap.add_argument("--max-steps", type=int, default=120, help="200 Hz ticks for mission dry-run.")
    ap.add_argument("--skip-bench", action="store_true", help="Skip E02 bench dry-run.")
    ap.add_argument("--skip-floor", action="store_true", help="Skip E03 straight floor dry-run.")
    ap.add_argument("--json-out", default=None, help="Optional output path for pico2-bundle-verify/1 JSON receipt.")
    ap.add_argument("--mission-log-out", default=None, help="Optional output path for mission-log-v1 JSONL.")
    ap.add_argument("--e03-log-out", default=None, help="Optional output path for E03 telemetry-v1 JSONL.")
    ap.add_argument(
        "--stage-dir",
        default=None,
        help="Optional directory to stage firmware/pico2/*.py + unpacked bundle + flash_manifest.json.",
    )
    ap.add_argument(
        "--verify-godot-replay",
        action="store_true",
        help="Import emitted mission-log-v1 JSONL back into headless Godot MatchReplay.",
    )
    args = ap.parse_args(argv)

    if args.verify_stage:
        if args.stage_dir:
            ap.error("--stage-dir cannot be combined with --verify-stage")
        receipt = verify_staged_flash_dir(
            pathlib.Path(args.verify_stage),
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
        with tempfile.TemporaryDirectory() as tmp_gen:
            if args.generate_from_godot:
                bundle_path = pathlib.Path(tmp_gen) / "generated_pico2_flash_bundle.zip"
                generate_flash_bundle_from_godot(
                    bundle_path,
                    include_rl_policy=bool(args.include_rl_policy),
                    controller_mode=str(args.controller),
                    world_id=str(args.world),
                    godot_bin=args.godot_bin,
                )
            else:
                bundle_path = pathlib.Path(args.bundle)

            receipt = verify_flash_bundle_zip(
                bundle_path,
                mode=str(args.mode),
                assigned_box=int(args.assigned_box),
                max_steps=int(args.max_steps),
                run_bench=not bool(args.skip_bench),
                run_floor=not bool(args.skip_floor),
                mission_log_out=pathlib.Path(args.mission_log_out) if args.mission_log_out else None,
                e03_log_out=pathlib.Path(args.e03_log_out) if args.e03_log_out else None,
                stage_dir=pathlib.Path(args.stage_dir) if args.stage_dir else None,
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
