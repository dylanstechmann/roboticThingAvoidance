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
    mission_log_out: pathlib.Path | None = None,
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

            ok = bool(pf_rep.get("ok")) and bool(mission_rep.get("ok")) and (
                bench_rep is None or bench_rep.get("outcome") == "completed"
            )
            if not pf_rep.get("ok"):
                errors.append("Preflight failed: " + ", ".join(pf_rep.get("failed", [])))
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
                "mission": {
                    "ok": bool(mission_rep.get("ok")),
                    "mode": eff_mode,
                    "state": mission_rep.get("state"),
                    "steps": int(mission_rep.get("steps", 0)),
                    "telemetry_records": int(mission_rep.get("telemetry_records", 0)),
                    "mission_log_records": int(mission_rep.get("mission_log_records", 0)),
                },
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
    ap.add_argument("--include-rl-policy", action="store_true", help="Include rl_policy_sim_export.py when generating.")
    ap.add_argument("--controller", default="rl_mlp_sensed_pico2_policy", help="Controller mode when generating.")
    ap.add_argument("--world", default="world-ccw-line-sq-adv-align", help="World ID when generating.")
    ap.add_argument("--godot-bin", default=None, help="Optional explicit Godot binary path.")
    ap.add_argument("--mode", choices=["auto", "route", "rl"], default="auto", help="Dry-run mission mode.")
    ap.add_argument("--assigned-box", type=int, default=1, choices=[1, 2, 3], help="Assigned pit box.")
    ap.add_argument("--max-steps", type=int, default=120, help="200 Hz ticks for mission dry-run.")
    ap.add_argument("--skip-bench", action="store_true", help="Skip E02 bench dry-run.")
    ap.add_argument("--json-out", default=None, help="Optional output path for pico2-bundle-verify/1 JSON receipt.")
    ap.add_argument("--mission-log-out", default=None, help="Optional output path for mission-log-v1 JSONL.")
    args = ap.parse_args(argv)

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
            mission_log_out=pathlib.Path(args.mission_log_out) if args.mission_log_out else None,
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
