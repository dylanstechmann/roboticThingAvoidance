#!/usr/bin/env python3
"""Pure-stdlib unit tests for arena_sim/tools/pico2_bundle_cli.py (live Godot ZIP -> main_v2 dry-run)."""
from __future__ import annotations

from unittest import mock
import hashlib
import json
import pathlib
import shutil
import subprocess
import sys
import tempfile
import unittest
import zipfile

REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
CLI_SCRIPT = REPO_ROOT / "arena_sim" / "tools" / "pico2_bundle_cli.py"

if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from arena_sim.tools import compare_bench_telemetry as cbt  # noqa: E402
from arena_sim.tools import pico2_bundle_cli as cli  # noqa: E402


class TestPico2BundleCli(unittest.TestCase):
    def test_live_godot_10_entry_and_11_entry_rl_bundles_verify_cleanly(self) -> None:
        with tempfile.TemporaryDirectory() as tmp_dir:
            tmp = pathlib.Path(tmp_dir)
            z10 = tmp / "bundle_10.zip"
            z11 = tmp / "bundle_11_rl.zip"
            cli.generate_flash_bundle_from_godot(z10, include_rl_policy=False)
            cli.generate_flash_bundle_from_godot(
                z11, include_rl_policy=True, controller_mode="rl_mlp_sensed_pico2_policy"
            )

            # 10-entry default bundle -> auto route mode + --stage-dir + --verify-godot-replay
            r10_json = tmp / "receipt_10.json"
            r10_log = tmp / "mission_10.jsonl"
            r10_e03 = tmp / "e03_10.jsonl"
            stage10 = tmp / "stage_10"
            p10 = subprocess.run(
                [
                    sys.executable, "-B", str(CLI_SCRIPT),
                    "--bundle", str(z10),
                    "--mode", "auto",
                    "--max-steps", "60",
                    "--json-out", str(r10_json),
                    "--mission-log-out", str(r10_log),
                    "--e03-log-out", str(r10_e03),
                    "--stage-dir", str(stage10),
                    "--verify-godot-replay",
                ],
                cwd=str(REPO_ROOT),
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(p10.returncode, 0, f"10-entry CLI failed:\n{p10.stdout}\n{p10.stderr}")
            rec10 = json.loads(r10_json.read_text(encoding="utf-8"))
            self.assertTrue(rec10["ok"])
            self.assertEqual(rec10["schema"], "pico2-bundle-verify/1")
            self.assertTrue(rec10["synthetic_host_only"])
            self.assertEqual(rec10["entry_count"], 10)
            self.assertFalse(rec10["has_rl_policy"])
            self.assertEqual(rec10["mode"], "route")
            self.assertTrue(rec10["lint_ok"])
            self.assertEqual(len(rec10["preflight"]["passed"]), 5)
            self.assertEqual(rec10["bench"]["outcome"], "completed")
            self.assertIsInstance(rec10.get("floor"), dict)
            self.assertEqual(rec10["floor"]["summary"]["result"], "completed")
            self.assertGreater(rec10["floor"]["records"], 5)
            self.assertIn("dropped", rec10["floor"])
            self.assertEqual(rec10["floor"]["dropped"], 0)
            self.assertTrue(r10_e03.is_file())
            e03_recs, e03_srcs = cbt.load_validated_telemetry([r10_e03])
            self.assertGreater(len(e03_recs), 5)
            self.assertEqual(e03_recs[0].get("mode"), "DRIVE")
            self.assertEqual(len(e03_srcs), 1)
            e03_odo = cbt._integrate_drive_odometry(e03_recs, 80.0, 202.0, 1120)
            self.assertGreaterEqual(e03_odo["distance_m"], 0.10)
            self.assertLessEqual(e03_odo["distance_m"], 0.25)

            # Verify emitted main_v2.floor() JSONL imports into Godot HardwareBridge.analyze_e03_drive_jsonl()
            godot_bin = cli._resolve_godot_bin()
            e03_gd = tmp / "check_e03_floor.gd"
            e03_gd.write_text(
                f"""extends SceneTree
func _init() -> void:
\tvar cat := ArenaCatalog.load_default()
\tvar cfg := RobotConfig.default_config(cat)
\tvar txt := FileAccess.get_file_as_string("{r10_e03.as_posix()}")
\tvar res := HardwareBridge.analyze_e03_drive_jsonl(txt, cfg, {{}})
\tprint("FLOOR_E03_JSON:" + JSON.stringify(res))
\tquit(0 if bool(res.get("ok", false)) else 1)
""",
                encoding="utf-8",
            )
            e03_gd_res = subprocess.run(
                [godot_bin, "--headless", "--path", str(cli.GODOT_PROJECT), "--script", str(e03_gd)],
                capture_output=True,
                text=True,
                check=False,
                timeout=60,
            )
            self.assertEqual(
                e03_gd_res.returncode,
                0,
                f"Godot analyze_e03_drive_jsonl failed on main_v2.floor() log:\n{e03_gd_res.stdout}\n{e03_gd_res.stderr}",
            )
            gd_e03_line = next(
                (ln[len("FLOOR_E03_JSON:"):] for ln in e03_gd_res.stdout.splitlines() if ln.startswith("FLOOR_E03_JSON:")),
                "",
            )
            self.assertTrue(gd_e03_line, "Missing FLOOR_E03_JSON output from Godot")
            gd_e03 = json.loads(gd_e03_line)
            self.assertTrue(gd_e03["ok"])
            self.assertEqual(int(gd_e03["drive_records"]), int(e03_odo["drive_records"]))
            self.assertAlmostEqual(float(gd_e03["distance_m"]), e03_odo["distance_m"], delta=1e-3)
            self.assertAlmostEqual(float(gd_e03["net_yaw_deg"]), e03_odo["net_yaw_deg"], delta=0.05)
            self.assertAlmostEqual(float(gd_e03["end_x_m"]), e03_odo["end_x_m"], delta=1e-3)
            self.assertAlmostEqual(float(gd_e03["end_y_m"]), e03_odo["end_y_m"], delta=1e-3)

            # --skip-floor omits floor receipt cleanly while --skip-floor + --e03-log-out is rejected
            r10_skip_floor = tmp / "receipt_skip_floor.json"
            p_skip_f = subprocess.run(
                [
                    sys.executable, "-B", str(CLI_SCRIPT),
                    "--bundle", str(z10),
                    "--skip-bench",
                    "--skip-floor",
                    "--max-steps", "30",
                    "--json-out", str(r10_skip_floor),
                ],
                cwd=str(REPO_ROOT),
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(p_skip_f.returncode, 0, f"--skip-floor failed:\n{p_skip_f.stdout}\n{p_skip_f.stderr}")
            rec_skip_f = json.loads(r10_skip_floor.read_text(encoding="utf-8"))
            self.assertTrue(rec_skip_f["ok"])
            self.assertIsNone(rec_skip_f["floor"])

            bad_e03_out = tmp / "should_not_exist_e03.jsonl"
            p_skip_combo = subprocess.run(
                [
                    sys.executable, "-B", str(CLI_SCRIPT),
                    "--bundle", str(z10),
                    "--skip-floor",
                    "--e03-log-out", str(bad_e03_out),
                ],
                cwd=str(REPO_ROOT),
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertNotEqual(p_skip_combo.returncode, 0)
            self.assertIn("--e03-log-out", p_skip_combo.stderr)
            self.assertFalse(bad_e03_out.exists())
            self.assertGreater(rec10["mission"]["mission_log_records"], 2)
            self.assertTrue(r10_log.is_file())
            ml_hdr = json.loads(r10_log.read_text(encoding="utf-8").splitlines()[0])
            self.assertEqual(ml_hdr.get("v"), 1)
            self.assertEqual(ml_hdr.get("log"), "mission")

            # Verify Godot MatchReplay round-trip receipt on 10-entry bundle
            self.assertIsInstance(rec10.get("godot_replay"), dict)
            self.assertTrue(rec10["godot_replay"]["ok"])
            self.assertEqual(rec10["godot_replay"]["source_schema"], "mission-log-v1")
            self.assertGreaterEqual(rec10["godot_replay"]["frames"], 2)
            self.assertTrue(rec10["godot_replay"]["final_phase"])

            # Verify --stage-dir manifest, SHA-256 digests, full lint, and zero host path leakage
            self.assertIsInstance(rec10.get("stage"), dict)
            self.assertTrue(rec10["stage"]["ok"])
            self.assertTrue(rec10["stage"]["lint_ok"])
            self.assertEqual(rec10["stage"]["schema"], "pico2-flash-stage/1")
            self.assertTrue(rec10["stage"]["not_flashed_on_hardware"])
            m10_path = stage10 / "flash_manifest.json"
            self.assertTrue(m10_path.is_file())
            m10_txt = m10_path.read_text(encoding="utf-8")
            for forbidden in ("/workspace", "/home/", "/tmp/", str(stage10), str(REPO_ROOT)):
                self.assertNotIn(forbidden, m10_txt, f"Host path token leaked in flash_manifest.json: {forbidden}")
            m10 = json.loads(m10_txt)
            self.assertEqual(m10["schema"], "pico2-flash-stage/1")
            self.assertTrue(m10["not_flashed_on_hardware"])
            self.assertTrue(m10["lint_ok"])
            self.assertEqual(m10["file_count"], len(m10["files"]))
            self.assertGreaterEqual(m10["file_count"], 30)
            self.assertIn("mpremote", m10["quickstart_commands"]["copy_to_pico2"])
            self.assertIn("main_v2.floor", m10["quickstart_commands"]["floor_e03_repl"])
            self.assertIn("main_v2.mission", m10["quickstart_commands"]["mission_repl"])
            staged_paths10 = {f["path"] for f in m10["files"]}
            self.assertIn("main_v2.py", staged_paths10)
            self.assertIn("config_sim_export.py", staged_paths10)
            self.assertIn("routes/enter.rt", staged_paths10)
            self.assertNotIn("rl_policy_sim_export.py", staged_paths10)
            for fentry in m10["files"]:
                fp = stage10 / fentry["path"]
                self.assertTrue(fp.is_file(), f"Staged file missing: {fentry['path']}")
                raw = fp.read_bytes()
                self.assertEqual(len(raw), fentry["bytes"])
                self.assertEqual(hashlib.sha256(raw).hexdigest(), fentry["sha256"])

            # 11-entry RL bundle -> auto rl mode + --stage-dir + --verify-godot-replay
            r11_json = tmp / "receipt_11.json"
            stage11 = tmp / "stage_11_rl"
            p11 = subprocess.run(
                [
                    sys.executable, "-B", str(CLI_SCRIPT),
                    "--bundle", str(z11),
                    "--mode", "auto",
                    "--max-steps", "60",
                    "--json-out", str(r11_json),
                    "--stage-dir", str(stage11),
                    "--verify-godot-replay",
                ],
                cwd=str(REPO_ROOT),
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(p11.returncode, 0, f"11-entry RL CLI failed:\n{p11.stdout}\n{p11.stderr}")
            rec11 = json.loads(r11_json.read_text(encoding="utf-8"))
            self.assertTrue(rec11["ok"])
            self.assertEqual(rec11["entry_count"], 11)
            self.assertTrue(rec11["has_rl_policy"])
            self.assertEqual(rec11["mode"], "rl")
            self.assertTrue(rec11["lint_ok"])
            self.assertEqual(len(rec11["preflight"]["passed"]), 6)
            self.assertIn("rl_policy", rec11["preflight"]["passed"])
            self.assertTrue(rec11["godot_replay"]["ok"])
            self.assertGreaterEqual(rec11["godot_replay"]["frames"], 2)
            self.assertTrue(rec11["stage"]["ok"])
            self.assertTrue(rec11["stage"]["lint_ok"])
            m11 = json.loads((stage11 / "flash_manifest.json").read_text(encoding="utf-8"))
            staged_paths11 = {f["path"] for f in m11["files"]}
            self.assertIn("rl_policy_sim_export.py", staged_paths11)
            self.assertEqual(m11["file_count"], m10["file_count"] + 1)
            self.assertIn("include_rl=True", m11["quickstart_commands"]["preflight_repl"])
            self.assertIn("mode='rl'", m11["quickstart_commands"]["mission_repl"])

            # Requesting --mode rl on a 10-entry ZIP must fail cleanly
            p_mismatch = subprocess.run(
                [sys.executable, "-B", str(CLI_SCRIPT), "--bundle", str(z10), "--mode", "rl"],
                cwd=str(REPO_ROOT),
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertNotEqual(p_mismatch.returncode, 0)

            # Verify --verify-stage on both 10-entry (route) and 11-entry (rl) staged directories
            for st_dir, exp_mode, exp_has_rl, exp_pf_cnt in (
                (stage10, "route", False, 5),
                (stage11, "rl", True, 6),
            ):
                sv_json = tmp / f"stage_verify_{exp_mode}.json"
                sv_log = tmp / f"stage_mission_{exp_mode}.jsonl"
                sv_e03 = tmp / f"stage_e03_{exp_mode}.jsonl"
                p_sv = subprocess.run(
                    [
                        sys.executable, "-B", str(CLI_SCRIPT),
                        "--verify-stage", str(st_dir),
                        "--mode", "auto",
                        "--max-steps", "60",
                        "--json-out", str(sv_json),
                        "--mission-log-out", str(sv_log),
                        "--e03-log-out", str(sv_e03),
                        "--verify-godot-replay",
                    ],
                    cwd=str(REPO_ROOT),
                    capture_output=True,
                    text=True,
                    check=False,
                )
                self.assertEqual(p_sv.returncode, 0, f"--verify-stage ({exp_mode}) failed:\n{p_sv.stdout}\n{p_sv.stderr}")
                sv_txt = sv_json.read_text(encoding="utf-8")
                for forbidden in ("/workspace", "/home/", "/tmp/", str(st_dir), str(REPO_ROOT)):
                    self.assertNotIn(forbidden, sv_txt, f"Host path leaked in pico2-stage-verify/1: {forbidden}")
                sv_rec = json.loads(sv_txt)
                self.assertTrue(sv_rec["ok"])
                self.assertEqual(sv_rec["schema"], "pico2-stage-verify/1")
                self.assertTrue(sv_rec["synthetic_host_only"])
                self.assertTrue(sv_rec["not_flashed_on_hardware"])
                self.assertTrue(sv_rec["isolated_stage_import"])
                self.assertEqual(sv_rec["mode"], exp_mode)
                self.assertEqual(sv_rec["has_rl_policy"], exp_has_rl)
                self.assertTrue(sv_rec["lint_ok"])
                self.assertEqual(len(sv_rec["preflight"]["passed"]), exp_pf_cnt)
                self.assertEqual(sv_rec["bench"]["outcome"], "completed")
                self.assertIsInstance(sv_rec.get("floor"), dict)
                self.assertEqual(sv_rec["floor"]["summary"]["result"], "completed")
                self.assertGreater(sv_rec["floor"]["records"], 5)
                self.assertIn("dropped", sv_rec["floor"])
                self.assertEqual(sv_rec["floor"]["dropped"], 0)
                self.assertTrue(sv_e03.is_file())
                sv_e03_recs, _ = cbt.load_validated_telemetry([sv_e03])
                self.assertEqual(sv_e03_recs[0].get("mode"), "DRIVE")
                self.assertTrue(sv_rec["mission"]["ok"])
                self.assertTrue(sv_rec["godot_replay"]["ok"])
                self.assertGreaterEqual(sv_rec["godot_replay"]["frames"], 2)
                self.assertTrue(sv_log.is_file())
                # Ensure -B kept stage dir spotless (no __pycache__ created)
                self.assertFalse((st_dir / "__pycache__").exists(), "--verify-stage must not write __pycache__ into stage_dir")

            # Tamper detection: unexpected extra .py file must fail cleanly
            extra_f = stage10 / "unexpected_extra.py"
            extra_f.write_text("X = 1\n", encoding="utf-8")
            p_extra = subprocess.run(
                [sys.executable, "-B", str(CLI_SCRIPT), "--verify-stage", str(stage10), "--skip-bench"],
                cwd=str(REPO_ROOT),
                capture_output=True,
                text=True,
                check=False,
            )
            extra_f.unlink()
            self.assertNotEqual(p_extra.returncode, 0)
            rep_extra = json.loads(p_extra.stdout)
            self.assertFalse(rep_extra["ok"])
            self.assertTrue(any("Unexpected extra file" in e for e in rep_extra["errors"]))

            # Tamper detection: __pycache__/*.pyc and stray *.pyc in stage_dir must fail (no bytecode exemption)
            pycache_dir = stage10 / "__pycache__"
            pycache_dir.mkdir(exist_ok=True)
            pyc_a = pycache_dir / "config.cpython-312.pyc"
            pyc_b = stage10 / "stray.pyc"
            pyc_a.write_bytes(b"pyc-bytes")
            pyc_b.write_bytes(b"pyc-bytes")
            rep_pyc = cli.verify_staged_flash_dir(stage10, run_bench=False, run_floor=False)
            shutil.rmtree(pycache_dir, ignore_errors=True)
            pyc_b.unlink(missing_ok=True)
            self.assertFalse(rep_pyc["ok"])
            self.assertIn("Unexpected extra file in staged directory: __pycache__/config.cpython-312.pyc", rep_pyc["errors"])
            self.assertIn("Unexpected extra file in staged directory: stray.pyc", rep_pyc["errors"])

            # Tamper detection: single-byte flip must fail SHA-256 verification cleanly
            cfg_exp = stage10 / "config_sim_export.py"
            orig_bytes = cfg_exp.read_bytes()
            flipped = bytearray(orig_bytes)
            flipped[-1] ^= 0x01
            cfg_exp.write_bytes(bytes(flipped))
            p_tamp = subprocess.run(
                [sys.executable, "-B", str(CLI_SCRIPT), "--verify-stage", str(stage10), "--skip-bench"],
                cwd=str(REPO_ROOT),
                capture_output=True,
                text=True,
                check=False,
            )
            cfg_exp.write_bytes(orig_bytes)
            self.assertNotEqual(p_tamp.returncode, 0)
            rep_tamp = json.loads(p_tamp.stdout)
            self.assertFalse(rep_tamp["ok"])
            self.assertTrue(any("SHA-256 mismatch" in e for e in rep_tamp["errors"]))

    def test_validate_sim_export_ast_and_aborts_before_subprocess(self) -> None:
        self.assertEqual(
            cli._validate_sim_export_ast(
                pathlib.Path("rl_policy_sim_export.py"),
                'SCHEMA = "rl-policy/1"\nSIGN = -1\nWEIGHTS = (0.1, -0.2)\nPOLICY = {"schema": SCHEMA, "w": WEIGHTS}\n',
            ),
            [],
        )
        for bad_src in (
            "import os\nX = 1\n",
            "from math import sqrt\nX = 1\n",
            "X = __import__('os')\n",
            "X = (lambda: 1)()\n",
            "def f():\n    return 1\n",
            "X = UNDEFINED_NAME\n",
            "A = {'k': 1}\nB = {**A}\n",
            "X = f'{1}'\n",
        ):
            errs = cli._validate_sim_export_ast(pathlib.Path("config_sim_export.py"), bad_src)
            self.assertTrue(errs, f"Expected AST validation failure for:\n{bad_src}")

        with tempfile.TemporaryDirectory() as tmp_dir:
            tmp = pathlib.Path(tmp_dir)
            bad_zip = tmp / "impure_ast.zip"
            with zipfile.ZipFile(bad_zip, "w") as zf:
                for entry in cli.BASE_BUNDLE_ENTRIES:
                    if entry == "config_sim_export.py":
                        zf.writestr(entry, "X = eval('1')\n")
                    elif entry == "field_tables_sim_export.py":
                        zf.writestr(entry, "COUNTS_PER_REV = 280\n")
                    else:
                        zf.writestr(entry, "RT10dummy")

            with mock.patch.object(cli, "_run_isolated_dry_run", side_effect=AssertionError("must not invoke dry-run")):
                rep_zip = cli.verify_flash_bundle_zip(bad_zip)
            self.assertFalse(rep_zip["ok"])
            self.assertTrue(any("non-constant expression" in e for e in rep_zip["errors"]), rep_zip["errors"])

            stage_dir = tmp / "impure_stage"
            stage_dir.mkdir()
            (stage_dir / "routes").mkdir()
            manifest_files = []
            for entry in (*cli.BASE_BUNDLE_ENTRIES, "main_v2.py", "config.py"):
                fp = stage_dir / entry
                fp.parent.mkdir(parents=True, exist_ok=True)
                if entry == "config_sim_export.py":
                    raw = b"X = (lambda: 1)()\n"
                elif entry.endswith(".py"):
                    raw = b"VAL = 1\n"
                else:
                    raw = b"RT10dummy"
                fp.write_bytes(raw)
                manifest_files.append({
                    "path": entry,
                    "bytes": len(raw),
                    "sha256": hashlib.sha256(raw).hexdigest(),
                    "origin": "bundle",
                })
            manifest = {
                "schema": cli.FLASH_STAGE_SCHEMA,
                "file_count": len(manifest_files),
                "files": manifest_files,
            }
            (stage_dir / "flash_manifest.json").write_text(json.dumps(manifest), encoding="utf-8")

            with mock.patch.object(cli, "_run_isolated_dry_run", side_effect=AssertionError("must not invoke dry-run")):
                rep_stage = cli.verify_staged_flash_dir(stage_dir)
            self.assertFalse(rep_stage["ok"])
            self.assertTrue(any("non-constant expression" in e for e in rep_stage["errors"]), rep_stage["errors"])

    def test_floor_failure_and_dropped_gate_e03_copy_and_timeout_handling(self) -> None:
        with tempfile.TemporaryDirectory() as tmp_dir:
            tmp = pathlib.Path(tmp_dir)
            import_dir = tmp / "import_dir"
            import_dir.mkdir()

            for case_name, floor_payload in (
                ("aborted", {"summary": {"result": "aborted"}, "records": 10, "dropped": 0, "calibrated": False}),
                ("zero_records", {"summary": {"result": "completed"}, "records": 0, "dropped": 0, "calibrated": False}),
                ("dropped_nonzero", {"summary": {"result": "completed"}, "records": 10, "dropped": 3, "calibrated": False}),
            ):
                e03_out = tmp / f"e03_{case_name}.jsonl"

                def _fake_subproc(cmd, *, cwd=None, capture_output=None, text=None, check=None, timeout=None):
                    cfg = json.loads(pathlib.Path(cmd[-1]).read_text(encoding="utf-8"))
                    run_out = pathlib.Path(cfg["run_out"])
                    (run_out / "e03-1.jsonl").write_text('{"v":1,"mode":"DRIVE"}\n', encoding="utf-8")
                    payload = {
                        "ok": True,
                        "import_errors": [],
                        "isolated_stage_import": True,
                        "preflight": {"ok": True, "passed": ["battery_voltage"], "failed": [], "skipped": [], "summary": "PASS"},
                        "bench": {"outcome": "completed", "records": 10, "calibrated": False},
                        "floor": floor_payload,
                        "mission": {"ok": True, "reason": "done", "mode": "route", "state": "DONE", "steps": 5, "telemetry_records": 5, "mission_log_records": 2},
                        "mission_log_name": "",
                        "e03_log_name": "e03-1.jsonl",
                    }
                    pathlib.Path(cfg["result_path"]).write_text(json.dumps(payload), encoding="utf-8")
                    return subprocess.CompletedProcess(cmd, 0, stdout="", stderr="")

                with mock.patch.object(cli.subprocess, "run", side_effect=_fake_subproc):
                    res = cli._run_isolated_dry_run(
                        import_dir,
                        mode="route",
                        assigned_box=1,
                        max_steps=10,
                        run_bench=True,
                        has_rl=False,
                        run_floor=True,
                        check_stage_isolation=False,
                        e03_log_out=e03_out,
                    )
                self.assertFalse(res["ok"], f"Expected failure for floor case {case_name}")
                self.assertTrue(any("E03 floor dry-run failed" in e for e in res["errors"]), res["errors"])
                self.assertFalse(e03_out.exists(), f"e03_log_out must not be written when floor fails ({case_name})")

            # Verify TimeoutExpired handling in _run_isolated_dry_run and verify_mission_log_in_godot
            with mock.patch.object(
                cli.subprocess,
                "run",
                side_effect=subprocess.TimeoutExpired(cmd=["python3"], timeout=60),
            ):
                to_res = cli._run_isolated_dry_run(
                    import_dir,
                    mode="route",
                    assigned_box=1,
                    max_steps=10,
                    run_bench=False,
                    has_rl=False,
                    run_floor=False,
                    check_stage_isolation=False,
                )
                self.assertFalse(to_res["ok"])
                self.assertTrue(any("timed out" in e.lower() for e in to_res["errors"]), to_res["errors"])

                dummy_ml = tmp / "ml.jsonl"
                dummy_ml.write_text('{"v":1}\n', encoding="utf-8")
                gd_to = cli.verify_mission_log_in_godot(dummy_ml, godot_bin="/usr/bin/godot4")
                self.assertFalse(gd_to["ok"])
                self.assertIn("timed out", gd_to["error"].lower())

    def test_tampered_bundle_fails_lint_or_manifest_cleanly(self) -> None:
        with tempfile.TemporaryDirectory() as tmp_dir:
            tmp = pathlib.Path(tmp_dir)
            bad_zip = tmp / "bad_bundle.zip"
            with zipfile.ZipFile(bad_zip, "w") as zf:
                zf.writestr("config_sim_export.py", "from pathlib import Path\nX = Path('/')\n")
            rep = cli.verify_flash_bundle_zip(bad_zip)
            self.assertFalse(rep["ok"])
            self.assertFalse(rep["lint_ok"])
            self.assertTrue(any("Missing required bundle entries" in e for e in rep["errors"]))


if __name__ == "__main__":
    unittest.main()
