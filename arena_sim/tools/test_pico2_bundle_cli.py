#!/usr/bin/env python3
"""Pure-stdlib unit tests for arena_sim/tools/pico2_bundle_cli.py (live Godot ZIP -> main_v2 dry-run)."""
from __future__ import annotations

import hashlib
import io
import json
import os
import pathlib
import shutil
import stat
import subprocess
import sys
import tempfile
import unittest
import warnings
import zipfile
from unittest import mock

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
            self.assertEqual(rec10["bench"]["dropped"], 0)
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
            e03_odo = cbt._integrate_drive_odometry(e03_recs, 80.0, 190.0, 1120)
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
            self.assertEqual(rec10["mission"]["mission_log_dropped"], 0)
            self.assertEqual(rec10["mission"]["telemetry_dropped"], 0)
            self.assertEqual(rec10["mission"]["log_errors"], [])
            self.assertGreaterEqual(rec10["mission"]["worst_late_ms"], 0)
            self.assertGreaterEqual(rec10["bench"]["worst_late_ms"], 0)
            self.assertGreaterEqual(rec10["floor"]["worst_late_ms"], 0)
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
                self.assertEqual(sv_rec["bench"]["dropped"], 0)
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
            self._build_valid_stage_dir(
                stage_dir, file_overrides={"config_sim_export.py": b"X = (lambda: 1)()\n"}
            )

            with mock.patch.object(cli, "_run_isolated_dry_run", side_effect=AssertionError("must not invoke dry-run")):
                rep_stage = cli.verify_staged_flash_dir(stage_dir)
            self.assertFalse(rep_stage["ok"])
            self.assertTrue(any("non-constant expression" in e for e in rep_stage["errors"]), rep_stage["errors"])

            # AST Billion Laughs DAG amplification & ast.parse RecursionError must return structured errors (never crash)
            dag_lines = ['A = "' + ("X" * 100) + '"']
            prev = "A"
            for idx_d in range(1, 9):
                cur = f"V{idx_d}"
                dag_lines.append(f"{cur} = ({', '.join([prev] * 10)})")
                prev = cur
            dag_errs = cli._validate_sim_export_ast(pathlib.Path("rl_policy_sim_export.py"), "\n".join(dag_lines) + "\n")
            self.assertTrue(dag_errs, "Expected DAG amplification rejection")

            # AST nesting depth cap: depth MAX_AST_DEPTH (6) passes, depth 7 fails
            ok_depth_src = "X = " + ("[" * cli.MAX_AST_DEPTH) + "1" + ("]" * cli.MAX_AST_DEPTH) + "\n"
            self.assertEqual(cli._validate_sim_export_ast(pathlib.Path("config_sim_export.py"), ok_depth_src), [])
            bad_depth_src = "X = " + ("[" * (cli.MAX_AST_DEPTH + 1)) + "1" + ("]" * (cli.MAX_AST_DEPTH + 1)) + "\n"
            depth_errs = cli._validate_sim_export_ast(pathlib.Path("config_sim_export.py"), bad_depth_src)
            self.assertTrue(any("nesting" in e for e in depth_errs), depth_errs)

            deep_src = "X = " + ("1+" * 20000) + "1\n"
            deep_errs = cli._validate_sim_export_ast(pathlib.Path("config_sim_export.py"), deep_src)
            self.assertTrue(
                any("AST parse limit exceeded" in e for e in deep_errs),
                deep_errs,
            )

    def _make_dry_run_subproc(
        self,
        *,
        returncode: int = 0,
        stdout: str = "",
        stderr: str = "",
        write_result: bool = True,
        raw_result_text: str | None = None,
        run_out_files: dict[str, str] | None = None,
        **payload_overrides: object,
    ):
        def _subproc(cmd, *, cwd=None, capture_output=None, text=None, check=None, timeout=None):
            cfg = json.loads(pathlib.Path(cmd[-1]).read_text(encoding="utf-8"))
            run_out = pathlib.Path(cfg["run_out"])
            if run_out_files:
                for fname, content in run_out_files.items():
                    (run_out / fname).write_text(content, encoding="utf-8")
            if write_result:
                res_p = pathlib.Path(cfg["result_path"])
                if raw_result_text is not None:
                    res_p.write_text(raw_result_text, encoding="utf-8")
                else:
                    payload = {
                        "ok": True,
                        "import_errors": [],
                        "isolated_stage_import": True,
                        "preflight": {"ok": True, "passed": ["battery_voltage"], "failed": [], "skipped": [], "summary": "PASS"},
                        "bench": {"outcome": "completed", "records": 10, "dropped": 0, "calibrated": False},
                        "floor": {"summary": {"result": "completed"}, "records": 10, "dropped": 0, "calibrated": False},
                        "mission": {"ok": True, "reason": "completed", "mode": "route", "state": "DONE", "steps": 5, "telemetry_records": 5, "mission_log_records": 2},
                        "mission_log_name": "",
                        "e03_log_name": "",
                    }
                    payload.update(payload_overrides)
                    res_p.write_text(json.dumps(payload), encoding="utf-8")
            return subprocess.CompletedProcess(cmd, returncode, stdout=stdout, stderr=stderr)
        return _subproc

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
                sub = self._make_dry_run_subproc(
                    floor=floor_payload,
                    e03_log_name="e03-1.jsonl",
                    run_out_files={"e03-1.jsonl": '{"v":1,"mode":"DRIVE"}\n'},
                )
                with mock.patch.object(cli.subprocess, "run", side_effect=sub):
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

    def test_resolve_confined_child_file_rejects_traversal_and_symlinks(self) -> None:
        with tempfile.TemporaryDirectory() as tmp_dir:
            tmp = pathlib.Path(tmp_dir)
            parent = tmp / "run_out"
            parent.mkdir()
            valid = parent / "e03-1.jsonl"
            valid.write_text('{"v":1}\n', encoding="utf-8")
            sub = parent / "sub"
            sub.mkdir()
            (sub / "nested.txt").write_text("x", encoding="utf-8")
            outside = tmp / "secret.txt"
            outside.write_text("secret", encoding="utf-8")
            link_out = parent / "escape.jsonl"
            link_out.symlink_to(outside)
            link_in = parent / "alias.jsonl"
            link_in.symlink_to(valid)

            self.assertEqual(cli._resolve_confined_child_file("e03-1.jsonl", parent), valid)
            for bad_name in ("", ".", "..", "../secret.txt", "/etc/passwd", "sub/nested.txt", "sub\\nested.txt", "missing.jsonl", "escape.jsonl", "alias.jsonl"):
                self.assertIsNone(cli._resolve_confined_child_file(bad_name, parent), f"Expected None for {bad_name!r}")

    def test_pep263_coding_cookie_and_bom_rejected(self) -> None:
        for bad_bytes in (
            b"# -*- coding: latin-1 -*-\nX = 1\n",
            b"# coding: utf-8\nX = 1\n",
            b"\n# coding=utf-8\nX = 1\n",
            b"\xef\xbb\xbfX = 1\n",
        ):
            errs = cli._validate_sim_export_ast(pathlib.Path("config_sim_export.py"), bad_bytes)
            self.assertTrue(errs, f"Expected PEP 263 / BOM failure for {bad_bytes!r}")

        with tempfile.TemporaryDirectory() as tmp_dir:
            tmp = pathlib.Path(tmp_dir)
            cookie_zip = tmp / "cookie.zip"
            with zipfile.ZipFile(cookie_zip, "w") as zf:
                for entry in cli.BASE_BUNDLE_ENTRIES:
                    if entry == "config_sim_export.py":
                        zf.writestr(entry, "# -*- coding: utf-7 -*-\nX = 1\n")
                    elif entry == "field_tables_sim_export.py":
                        zf.writestr(entry, "COUNTS_PER_REV = 280\n")
                    else:
                        zf.writestr(entry, "RT10dummy")

            with mock.patch.object(cli, "_run_isolated_dry_run", side_effect=AssertionError("must not invoke dry-run")):
                rep = cli.verify_flash_bundle_zip(cookie_zip)
            self.assertFalse(rep["ok"])
            self.assertTrue(any("coding cookie" in e.lower() for e in rep["errors"]), rep["errors"])

    def test_11_entry_impure_rl_policy_rejected_in_zip_and_stage(self) -> None:
        with tempfile.TemporaryDirectory() as tmp_dir:
            tmp = pathlib.Path(tmp_dir)
            rl_zip = tmp / "impure_rl.zip"
            with zipfile.ZipFile(rl_zip, "w") as zf:
                for entry in (*cli.BASE_BUNDLE_ENTRIES, cli.RL_BUNDLE_ENTRY):
                    if entry == cli.RL_BUNDLE_ENTRY:
                        zf.writestr(entry, "POLICY = __import__('os').getpid()\n")
                    elif entry.endswith(".py"):
                        zf.writestr(entry, "VAL = 1\n")
                    else:
                        zf.writestr(entry, "RT10dummy")

            with mock.patch.object(cli, "_run_isolated_dry_run", side_effect=AssertionError("must not invoke dry-run")):
                rep_zip = cli.verify_flash_bundle_zip(rl_zip, mode="rl")
            self.assertFalse(rep_zip["ok"])
            self.assertTrue(any("non-constant expression" in e for e in rep_zip["errors"]), rep_zip["errors"])

            stage_dir = tmp / "impure_rl_stage"
            self._build_valid_stage_dir(
                stage_dir,
                include_rl=True,
                file_overrides={cli.RL_BUNDLE_ENTRY: b"import os\nPOLICY = {}\n"},
            )
            with mock.patch.object(cli, "_run_isolated_dry_run", side_effect=AssertionError("must not invoke dry-run")):
                rep_stage = cli.verify_staged_flash_dir(stage_dir, mode="rl")
            self.assertFalse(rep_stage["ok"])
            self.assertTrue(any("rl_policy_sim_export.py" in e for e in rep_stage["errors"]), rep_stage["errors"])

    def _build_valid_stage_dir(
        self,
        stage_dir: pathlib.Path,
        *,
        include_rl: bool = False,
        file_overrides: dict[str, bytes] | None = None,
    ) -> list[dict]:
        overrides = file_overrides or {}
        stage_dir.mkdir(parents=True, exist_ok=True)
        (stage_dir / "routes").mkdir(exist_ok=True)
        manifest_files = []
        bundle_entries = (*cli.BASE_BUNDLE_ENTRIES, cli.RL_BUNDLE_ENTRY) if include_rl else cli.BASE_BUNDLE_ENTRIES
        for entry in bundle_entries:
            fp = stage_dir / entry
            fp.parent.mkdir(parents=True, exist_ok=True)
            if entry in overrides:
                raw = overrides[entry]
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
        for src in sorted(cli.PICO2_DIR.glob("*.py")):
            if src.is_file():
                raw = overrides.get(src.name, src.read_bytes())
                (stage_dir / src.name).write_bytes(raw)
                manifest_files.append({
                    "path": src.name,
                    "bytes": len(raw),
                    "sha256": hashlib.sha256(raw).hexdigest(),
                    "origin": "firmware/pico2",
                })
        (stage_dir / "flash_manifest.json").write_text(
            json.dumps({"schema": cli.FLASH_STAGE_SCHEMA, "file_count": len(manifest_files), "files": manifest_files}),
            encoding="utf-8",
        )
        return manifest_files

    def test_verify_stage_rejects_symlinks_unexpected_dirs_and_tampered_firmware(self) -> None:
        with tempfile.TemporaryDirectory() as tmp_dir:
            tmp = pathlib.Path(tmp_dir)
            stage = tmp / "stage"
            manifest_files = self._build_valid_stage_dir(stage)

            # 1) Symlinked stage_dir itself
            stage_link = tmp / "stage_link"
            stage_link.symlink_to(stage)
            rep_slink = cli.verify_staged_flash_dir(stage_link, run_bench=False, run_floor=False)
            self.assertFalse(rep_slink["ok"])
            self.assertTrue(any("symlink" in e.lower() for e in rep_slink["errors"]), rep_slink["errors"])

            # 2) Symlinked flash_manifest.json
            real_manifest = tmp / "real_manifest.json"
            shutil.move(str(stage / "flash_manifest.json"), str(real_manifest))
            (stage / "flash_manifest.json").symlink_to(real_manifest)
            rep_mlink = cli.verify_staged_flash_dir(stage, run_bench=False, run_floor=False)
            self.assertFalse(rep_mlink["ok"])
            self.assertTrue(any("symlink" in e.lower() for e in rep_mlink["errors"]), rep_mlink["errors"])
            (stage / "flash_manifest.json").unlink()
            shutil.move(str(real_manifest), str(stage / "flash_manifest.json"))

            # 3) Symlinked directory inside stage_dir (cannot be traversed, and lint must NOT run)
            outside_dir = tmp / "outside"
            outside_dir.mkdir()
            (outside_dir / "secret.py").write_text("SECRET = 1\n", encoding="utf-8")
            (stage / "host_tests").symlink_to(outside_dir)
            with mock.patch.object(cli, "_run_micropython_lint", side_effect=AssertionError("must not lint when symlinks exist")):
                rep_dlink = cli.verify_staged_flash_dir(stage, run_bench=False, run_floor=False)
            (stage / "host_tests").unlink()
            self.assertFalse(rep_dlink["ok"])
            self.assertFalse(rep_dlink["lint_ok"])
            self.assertTrue(any("symlink not permitted" in e.lower() for e in rep_dlink["errors"]), rep_dlink["errors"])

            # 3b) Real non-symlink unexpected subdirectory rejected before lint
            (stage / "extra_dir").mkdir()
            with mock.patch.object(cli, "_run_micropython_lint", side_effect=AssertionError("must not lint when unexpected dir exists")):
                rep_edir = cli.verify_staged_flash_dir(stage, run_bench=False, run_floor=False)
            (stage / "extra_dir").rmdir()
            self.assertFalse(rep_edir["ok"])
            self.assertTrue(any("Unexpected directory" in e for e in rep_edir["errors"]), rep_edir["errors"])

            # 3c) Oversized staged file rejected via lstat even when manifest spoofs a tiny byte count
            big_stage = tmp / "big_stage"
            self._build_valid_stage_dir(big_stage)
            with (big_stage / "config_sim_export.py").open("wb") as fh:
                fh.truncate(cli.MAX_ZIP_ENTRY_BYTES + 128)
            rep_big_st = cli.verify_staged_flash_dir(big_stage, run_bench=False, run_floor=False)
            self.assertFalse(rep_big_st["ok"])
            self.assertTrue(any("byte limit" in e for e in rep_big_st["errors"]), rep_big_st["errors"])

            # 3c-2) Aggregate staged files exceeding MAX_ZIP_TOTAL_BYTES rejected even when manifest spoofs small bytes
            tot_stage = tmp / "tot_stage"
            per_file_b = (cli.MAX_ZIP_TOTAL_BYTES // 11) + 4096
            self.assertLessEqual(per_file_b, cli.MAX_ZIP_ENTRY_BYTES)
            tot_overrides = {
                entry: (b"#" + (b"a" * (per_file_b - 2)) + b"\n") if entry.endswith(".py") else (b"R" * per_file_b)
                for entry in (*cli.BASE_BUNDLE_ENTRIES, cli.RL_BUNDLE_ENTRY)
            }
            self._build_valid_stage_dir(tot_stage, include_rl=True, file_overrides=tot_overrides)
            rep_tot_st = cli.verify_staged_flash_dir(tot_stage, run_bench=False, run_floor=False)
            self.assertFalse(rep_tot_st["ok"])
            self.assertTrue(any("total limit" in e for e in rep_tot_st["errors"]), rep_tot_st["errors"])

            # Spoof manifest bytes to 10 on every large entry so read_total_bytes + remaining_total cap must catch it
            tot_mf = json.loads((tot_stage / "flash_manifest.json").read_text(encoding="utf-8"))
            for item in tot_mf["files"]:
                if item["path"] in tot_overrides:
                    item["bytes"] = 10
            (tot_stage / "flash_manifest.json").write_text(json.dumps(tot_mf), encoding="utf-8")
            rep_tot_spoof = cli.verify_staged_flash_dir(tot_stage, run_bench=False, run_floor=False)
            self.assertFalse(rep_tot_spoof["ok"])
            self.assertTrue(any("byte limit" in e for e in rep_tot_spoof["errors"]), rep_tot_spoof["errors"])

            # 3d) CLI rejects --verify-stage combined with --stage-dir or outputs placed inside --verify-stage
            p_conf = subprocess.run(
                [sys.executable, "-B", str(CLI_SCRIPT), "--verify-stage", str(stage), "--stage-dir", str(tmp / "s2")],
                cwd=str(REPO_ROOT),
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertNotEqual(p_conf.returncode, 0)
            self.assertIn("--stage-dir cannot be combined with --verify-stage", p_conf.stderr)

            with self.assertRaises(ValueError):
                cli.verify_staged_flash_dir(stage, mission_log_out=stage / "ml.jsonl")
            with self.assertRaises(ValueError):
                cli.verify_staged_flash_dir(stage, e03_log_out=stage / "e03.jsonl")
            p_vcoloc = subprocess.run(
                [sys.executable, "-B", str(CLI_SCRIPT), "--verify-stage", str(stage), "--json-out", str(stage / "rep.json")],
                cwd=str(REPO_ROOT),
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertNotEqual(p_vcoloc.returncode, 0)
            self.assertIn("cannot be placed inside --verify-stage", p_vcoloc.stderr)

            # 4) Tampered firmware module even when flash_manifest.json SHA-256 is updated to match
            tampered = b"# modified firmware\nX = 1\n"
            (stage / "main_v2.py").write_bytes(tampered)
            for item in manifest_files:
                if item["path"] == "main_v2.py":
                    item["bytes"] = len(tampered)
                    item["sha256"] = hashlib.sha256(tampered).hexdigest()
            (stage / "flash_manifest.json").write_text(
                json.dumps({"schema": cli.FLASH_STAGE_SCHEMA, "file_count": len(manifest_files), "files": manifest_files}),
                encoding="utf-8",
            )
            with mock.patch.object(cli, "_run_isolated_dry_run", side_effect=AssertionError("must not invoke dry-run")):
                rep_fw = cli.verify_staged_flash_dir(stage, run_bench=False, run_floor=False)
            self.assertFalse(rep_fw["ok"])
            self.assertTrue(any("differs from firmware/pico2/main_v2.py" in e for e in rep_fw["errors"]), rep_fw["errors"])

    def test_zip_streaming_caps_and_unsafe_entries_and_godot_id_validation(self) -> None:
        with self.assertRaises(ValueError):
            cli.generate_flash_bundle_from_godot(pathlib.Path("/tmp/unused.zip"), world_id='bad"; push_error("x")')
        with self.assertRaises(ValueError):
            cli.generate_flash_bundle_from_godot(pathlib.Path("/tmp/unused.zip"), controller_mode="bad\nmode")

        with tempfile.TemporaryDirectory() as tmp_dir:
            tmp = pathlib.Path(tmp_dir)
            dup_zip = tmp / "dup.zip"
            with warnings.catch_warnings():
                warnings.simplefilter("ignore", UserWarning)
                with zipfile.ZipFile(dup_zip, "w") as zf:
                    for entry in cli.BASE_BUNDLE_ENTRIES:
                        zf.writestr(entry, "VAL = 1\n" if entry.endswith(".py") else "RT10")
                    zf.writestr("config_sim_export.py", "VAL = 2\n")
            rep_dup = cli.verify_flash_bundle_zip(dup_zip)
            self.assertFalse(rep_dup["ok"])
            self.assertTrue(any("Duplicate ZIP entry" in e for e in rep_dup["errors"]), rep_dup["errors"])

            sym_zip = tmp / "sym.zip"
            with zipfile.ZipFile(sym_zip, "w") as zf:
                for entry in cli.BASE_BUNDLE_ENTRIES:
                    if entry == "config_sim_export.py":
                        zi = zipfile.ZipInfo(entry)
                        zi.create_system = 3
                        zi.external_attr = (stat.S_IFLNK | 0o777) << 16
                        zf.writestr(zi, "/etc/passwd")
                    else:
                        zf.writestr(entry, "VAL = 1\n" if entry.endswith(".py") else "RT10")
            rep_sym = cli.verify_flash_bundle_zip(sym_zip)
            self.assertFalse(rep_sym["ok"])
            self.assertTrue(any("Symlink ZIP entry" in e for e in rep_sym["errors"]), rep_sym["errors"])

            big_zip = tmp / "big.zip"
            with zipfile.ZipFile(big_zip, "w") as zf:
                for entry in cli.BASE_BUNDLE_ENTRIES:
                    if entry == "config_sim_export.py":
                        zf.writestr(entry, "X = '" + ("a" * (cli.MAX_ZIP_ENTRY_BYTES + 100)) + "'\n")
                    else:
                        zf.writestr(entry, "VAL = 1\n" if entry.endswith(".py") else "RT10")
            rep_big = cli.verify_flash_bundle_zip(big_zip)
            self.assertFalse(rep_big["ok"])
            self.assertTrue(rep_big["not_flashed_on_hardware"])
            self.assertTrue(any("byte limit" in e for e in rep_big["errors"]), rep_big["errors"])

            # Path traversal, absolute path, backslash, and directory entries must be rejected WITHOUT running lint
            for bad_case, bad_name in (
                ("traversal", "../escape.py"),
                ("abs_existing_py", str(cli.LINT_SCRIPT)),
                ("backslash", "routes\\enter.rt"),
                ("dir_entry", "routes/"),
            ):
                bad_z = tmp / f"bad_{bad_case}.zip"
                with zipfile.ZipFile(bad_z, "w") as zf:
                    for entry in cli.BASE_BUNDLE_ENTRIES:
                        zf.writestr(entry, "VAL = 1\n" if entry.endswith(".py") else "RT10")
                    zf.writestr(bad_name, "" if bad_name.endswith("/") else "X = 1\n")
                with mock.patch.object(cli, "_run_micropython_lint", side_effect=AssertionError("must not lint invalid zip")):
                    rep_bad = cli.verify_flash_bundle_zip(bad_z)
                self.assertFalse(rep_bad["ok"], bad_case)
                self.assertFalse(rep_bad["lint_ok"], bad_case)

            # 11-entry ZIP where each entry <= MAX_ZIP_ENTRY_BYTES but total > MAX_ZIP_TOTAL_BYTES
            tot_zip = tmp / "total_cap.zip"
            per_entry = (cli.MAX_ZIP_TOTAL_BYTES // 11) + 4096
            self.assertLessEqual(per_entry, cli.MAX_ZIP_ENTRY_BYTES)
            with zipfile.ZipFile(tot_zip, "w", compression=zipfile.ZIP_DEFLATED) as zf:
                for entry in (*cli.BASE_BUNDLE_ENTRIES, cli.RL_BUNDLE_ENTRY):
                    zf.writestr(entry, ("#" + ("a" * (per_entry - 2)) + "\n") if entry.endswith(".py") else (b"R" * per_entry))
            rep_tot = cli.verify_flash_bundle_zip(tot_zip)
            self.assertFalse(rep_tot["ok"])
            self.assertTrue(any("total" in e.lower() and "byte limit" in e.lower() for e in rep_tot["errors"]), rep_tot["errors"])

            # Spoofed small ZipInfo.file_size expanding past MAX_ZIP_ENTRY_BYTES triggers streaming extraction cap
            bomb_zip = tmp / "bomb.zip"
            with zipfile.ZipFile(bomb_zip, "w", compression=zipfile.ZIP_DEFLATED) as zf:
                for entry in cli.BASE_BUNDLE_ENTRIES:
                    zf.writestr(entry, "VAL = 1\n" if entry.endswith(".py") else "RT10")
            orig_open = zipfile.ZipFile.open

            def _streaming_bomb_open(zf_self, name, mode="r", *args, **kwargs):
                fname = name.filename if isinstance(name, zipfile.ZipInfo) else str(name)
                if fname == "config_sim_export.py":
                    return io.BytesIO(b"a" * (cli.MAX_ZIP_ENTRY_BYTES + 4096))
                return orig_open(zf_self, name, mode, *args, **kwargs)

            with mock.patch.object(zipfile.ZipFile, "open", _streaming_bomb_open):
                rep_bomb = cli.verify_flash_bundle_zip(bomb_zip)
            self.assertFalse(rep_bomb["ok"])
            self.assertTrue(any("during extraction" in e for e in rep_bomb["errors"]), rep_bomb["errors"])

    def test_staging_gate_and_stale_file_pruning_and_missing_receipts(self) -> None:
        with tempfile.TemporaryDirectory() as tmp_dir:
            tmp = pathlib.Path(tmp_dir)
            good_zip = tmp / "good_10.zip"
            with zipfile.ZipFile(good_zip, "w") as zf:
                for entry in cli.BASE_BUNDLE_ENTRIES:
                    zf.writestr(entry, "VAL = 1\n" if entry.endswith(".py") else "RT10")

            # 1) Failed dry-run must NOT populate --stage-dir
            gated_stage = tmp / "gated_stage"
            failed_dry = {
                "ok": False,
                "isolated_stage_import": True,
                "preflight": {"ok": False, "passed": [], "failed": ["nudge"], "skipped": [], "summary": "FAIL"},
                "bench": None,
                "floor": None,
                "mission": {"ok": False, "reason": "preflight_failed", "mode": "route", "state": "STOPPED", "steps": 0, "telemetry_records": 0, "mission_log_records": 0},
                "godot_replay": None,
                "errors": ["Preflight failed: nudge"],
            }
            with mock.patch.object(cli, "_run_isolated_dry_run", return_value=failed_dry):
                rep_gated = cli.verify_flash_bundle_zip(good_zip, stage_dir=gated_stage)
            self.assertFalse(rep_gated["ok"])
            self.assertTrue(rep_gated["not_flashed_on_hardware"])
            self.assertIsNone(rep_gated["stage"])
            self.assertFalse(gated_stage.exists())

            # 2) Non-empty non-stage dir, symlink stage dir, file target, and REPO_ROOT/PICO2_DIR must be refused
            unpacked = tmp / "unpacked"
            unpacked.mkdir()
            (unpacked / "routes").mkdir()
            for entry in cli.BASE_BUNDLE_ENTRIES:
                fp = unpacked / entry
                fp.parent.mkdir(parents=True, exist_ok=True)
                fp.write_text("VAL = 1\n" if entry.endswith(".py") else "RT10", encoding="utf-8")

            non_stage = tmp / "unrelated_dir"
            non_stage.mkdir()
            (non_stage / "keep_me.txt").write_text("important", encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "flash_manifest.json"):
                cli.stage_flash_directory(unpacked, non_stage, mode="route", assigned_box=1, has_rl_policy=False)
            self.assertTrue((non_stage / "keep_me.txt").is_file())

            stage_sym = tmp / "stage_sym"
            stage_sym.symlink_to(non_stage)
            with self.assertRaisesRegex(ValueError, "symlink"):
                cli.stage_flash_directory(unpacked, stage_sym, mode="route", assigned_box=1, has_rl_policy=False)
            with self.assertRaisesRegex(ValueError, "not a directory"):
                cli.stage_flash_directory(unpacked, non_stage / "keep_me.txt", mode="route", assigned_box=1, has_rl_policy=False)
            with self.assertRaisesRegex(ValueError, "protected"):
                cli.stage_flash_directory(unpacked, cli.REPO_ROOT, mode="route", assigned_box=1, has_rl_policy=False)

            # Co-located --mission-log-out / --e03-log-out inside --stage-dir rejected via ValueError / CLI
            with self.assertRaisesRegex(ValueError, "stage_dir"):
                cli.verify_flash_bundle_zip(good_zip, stage_dir=gated_stage, mission_log_out=gated_stage / "m.jsonl")
            with self.assertRaisesRegex(ValueError, "stage_dir"):
                cli.verify_flash_bundle_zip(good_zip, stage_dir=gated_stage, e03_log_out=gated_stage / "e.jsonl")
            p_coloc = subprocess.run(
                [sys.executable, "-B", str(CLI_SCRIPT), "--bundle", str(good_zip), "--stage-dir", str(gated_stage), "--json-out", str(gated_stage / "r.json")],
                cwd=str(REPO_ROOT),
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertNotEqual(p_coloc.returncode, 0)
            self.assertIn("cannot be placed inside --stage-dir", p_coloc.stderr)

            # Symlinked --stage-dir in verify_flash_bundle_zip returns structured ok=False receipt (never unhandled ValueError)
            pass_dry = {
                "ok": True,
                "isolated_stage_import": True,
                "preflight": {"ok": True, "passed": ["bus"], "failed": [], "skipped": [], "summary": "ok"},
                "bench": {"outcome": "completed", "records": 5, "dropped": 0, "calibrated": False},
                "floor": {"summary": {"result": "completed"}, "records": 5, "dropped": 0, "calibrated": False},
                "mission": {"ok": True, "reason": "completed", "mode": "route", "state": "DONE", "steps": 5, "telemetry_records": 5, "mission_log_records": 2},
                "godot_replay": None,
                "errors": [],
            }
            with mock.patch.object(cli, "_run_isolated_dry_run", return_value=pass_dry):
                rep_sym_stage = cli.verify_flash_bundle_zip(good_zip, stage_dir=stage_sym)
            self.assertFalse(rep_sym_stage["ok"])
            self.assertTrue(any("symlink" in e.lower() for e in rep_sym_stage["errors"]), rep_sym_stage["errors"])

            # 2b) Reused stage_dir (with valid pico2-flash-stage/1 manifest) prunes stale files/dirs including name collisions
            reused_stage = tmp / "reused_stage"
            reused_stage.mkdir()
            (reused_stage / "flash_manifest.json").write_text(
                json.dumps({"schema": cli.FLASH_STAGE_SCHEMA, "files": []}), encoding="utf-8"
            )
            (reused_stage / cli.RL_BUNDLE_ENTRY).write_text("POLICY = {}\n", encoding="utf-8")
            (reused_stage / "routes").write_text("stale file colliding with routes dir", encoding="utf-8")
            (reused_stage / "stale_dir").mkdir()
            (reused_stage / "stale_dir" / "old.txt").write_text("old", encoding="utf-8")

            s_rep = cli.stage_flash_directory(unpacked, reused_stage, mode="route", assigned_box=1, has_rl_policy=False)
            self.assertTrue(s_rep["ok"])
            self.assertFalse((reused_stage / cli.RL_BUNDLE_ENTRY).exists())
            self.assertFalse((reused_stage / "stale_dir").exists())
            self.assertTrue((reused_stage / "routes").is_dir())

            # 2c) Trailing '..' traversal through non-existent subdirectory into REPO_ROOT or non-stage dir must be refused
            with self.assertRaises(ValueError):
                cli.stage_flash_directory(
                    unpacked, cli.REPO_ROOT / "__nonexistent_probe__" / "..", mode="route", assigned_box=1, has_rl_policy=False
                )
            non_stage_parent = tmp / "precious_dir"
            non_stage_parent.mkdir()
            (non_stage_parent / "keep.txt").write_text("do not delete", encoding="utf-8")
            with self.assertRaises(ValueError):
                cli.stage_flash_directory(
                    unpacked, non_stage_parent / "nonexistent_sub" / "..", mode="route", assigned_box=1, has_rl_policy=False
                )
            self.assertTrue((non_stage_parent / "keep.txt").is_file())
            self.assertFalse((non_stage_parent / "nonexistent_sub").exists())

            # 2d) Relative '.' stage_dir works cleanly without tmp_stage self-deletion
            dot_stage = tmp / "dot_stage"
            dot_stage.mkdir()
            orig_cwd = os.getcwd()
            try:
                os.chdir(dot_stage)
                s_dot_1 = cli.stage_flash_directory(unpacked, pathlib.Path("."), mode="route", assigned_box=1, has_rl_policy=False)
                self.assertTrue(s_dot_1["ok"])
                self.assertTrue((dot_stage / "flash_manifest.json").is_file())
                s_dot_2 = cli.stage_flash_directory(unpacked, pathlib.Path("."), mode="route", assigned_box=1, has_rl_policy=False)
                self.assertTrue(s_dot_2["ok"])
            finally:
                os.chdir(orig_cwd)

            # 2e) Lint failure during re-stage leaves existing stage_dir intact and cleans up .pico2_stage_tmp_*
            prev_manifest = (reused_stage / "flash_manifest.json").read_text(encoding="utf-8")
            with mock.patch.object(cli, "_run_micropython_lint", return_value=(False, "synthetic lint error")):
                s_fail = cli.stage_flash_directory(unpacked, reused_stage, mode="route", assigned_box=1, has_rl_policy=False)
            self.assertFalse(s_fail["ok"])
            self.assertEqual((reused_stage / "flash_manifest.json").read_text(encoding="utf-8"), prev_manifest)
            self.assertEqual(list(tmp.glob(".pico2_stage_tmp_*")), [])

            # 2f) _sanitize_host_paths never corrupts punctuation '.' or '/' or short relative directory names like 'out'
            san = cli._sanitize_host_paths(
                f"Failed to read routes/enter.rt after timeout in pico2_flash_bundle.zip under {tmp}/sub (v1.0).",
                pathlib.Path("pico2_flash_bundle.zip").parent,
                pathlib.Path("out/pico2_flash_bundle.zip").parent,
                pathlib.Path("/tmp").parent,
                tmp,
            )
            self.assertIn("routes/enter.rt", san)
            self.assertIn("timeout", san)
            self.assertIn("pico2_flash_bundle.zip", san)
            self.assertIn("(v1.0).", san)
            self.assertIn("<redacted>/sub", san)
            self.assertNotIn(str(tmp), san)

            # 3) Missing bench/floor receipt when run_bench/run_floor is True fails cleanly, and unwritable log_out returns redacted OSError
            import_dir = tmp / "imp"
            import_dir.mkdir()
            with mock.patch.object(cli.subprocess, "run", side_effect=self._make_dry_run_subproc(bench=None, floor=None)):
                res_missing = cli._run_isolated_dry_run(
                    import_dir,
                    mode="route",
                    assigned_box=1,
                    max_steps=10,
                    run_bench=True,
                    has_rl=False,
                    run_floor=True,
                    check_stage_isolation=False,
                )
            self.assertFalse(res_missing["ok"])
            self.assertTrue(any("E02 bench dry-run did not return a valid receipt" in e for e in res_missing["errors"]))
            self.assertTrue(any("E03 floor dry-run did not return a valid receipt" in e for e in res_missing["errors"]))

            unwritable_dir = tmp / "dir_not_file"
            unwritable_dir.mkdir()
            with mock.patch.object(
                cli.subprocess,
                "run",
                side_effect=self._make_dry_run_subproc(
                    run_out_files={"mission.jsonl": "{}\n", "e03.jsonl": "{}\n"},
                    mission_log_name="mission.jsonl",
                    e03_log_name="e03.jsonl",
                ),
            ):
                res_copy_err = cli._run_isolated_dry_run(
                    import_dir,
                    mode="route",
                    assigned_box=1,
                    max_steps=10,
                    run_bench=True,
                    has_rl=False,
                    run_floor=True,
                    check_stage_isolation=False,
                    mission_log_out=unwritable_dir,
                    e03_log_out=unwritable_dir,
                )
            self.assertFalse(res_copy_err["ok"])
            self.assertTrue(any("Failed to write --mission-log-out" in e for e in res_copy_err["errors"]), res_copy_err["errors"])
            self.assertTrue(any("Failed to write --e03-log-out" in e for e in res_copy_err["errors"]), res_copy_err["errors"])
            for err_line in res_copy_err["errors"]:
                self.assertNotIn(str(tmp), err_line)

    def test_max_steps_bounds_missing_log_outs_and_bench_dropped(self) -> None:
        with tempfile.TemporaryDirectory() as tmp_dir:
            tmp = pathlib.Path(tmp_dir)
            dummy_zip = tmp / "dummy.zip"
            dummy_zip.write_bytes(b"")
            for bad_steps in (0, -1, cli.MAX_DRY_RUN_STEPS + 1):
                with self.assertRaises(ValueError):
                    cli.verify_flash_bundle_zip(dummy_zip, max_steps=bad_steps)
                with self.assertRaises(ValueError):
                    cli.verify_staged_flash_dir(tmp, max_steps=bad_steps)
                p = subprocess.run(
                    [sys.executable, "-B", str(CLI_SCRIPT), "--bundle", str(dummy_zip), "--max-steps", str(bad_steps)],
                    cwd=str(REPO_ROOT),
                    capture_output=True,
                    text=True,
                    check=False,
                )
                self.assertNotEqual(p.returncode, 0)
                self.assertIn("--max-steps", p.stderr)

            import_dir = tmp / "imp"
            import_dir.mkdir()

            with mock.patch.object(
                cli.subprocess,
                "run",
                side_effect=self._make_dry_run_subproc(
                    bench={"outcome": "completed", "records": 10, "dropped": 2, "calibrated": False}
                ),
            ):
                res = cli._run_isolated_dry_run(
                    import_dir,
                    mode="route",
                    assigned_box=1,
                    max_steps=10,
                    run_bench=True,
                    has_rl=False,
                    run_floor=True,
                    check_stage_isolation=False,
                    mission_log_out=tmp / "ml.jsonl",
                    e03_log_out=tmp / "e03.jsonl",
                )
            self.assertFalse(res["ok"])
            self.assertTrue(any("dropped=2" in e for e in res["errors"]), res["errors"])
            self.assertTrue(any("--mission-log-out" in e for e in res["errors"]), res["errors"])
            self.assertTrue(any("--e03-log-out" in e for e in res["errors"]), res["errors"])

    def test_resolve_godot_bin_probes_print_bin_and_path_before_install(self) -> None:
        with tempfile.TemporaryDirectory() as tmp_dir:
            fake_bin = pathlib.Path(tmp_dir) / "godot_fake"
            fake_bin.write_text("#!/bin/sh\nexit 0\n", encoding="utf-8")
            os.chmod(fake_bin, 0o755)
            calls: list[list[str]] = []

            def _fake_run(cmd, *, capture_output=None, text=None, check=None, timeout=None):
                calls.append(list(cmd))
                return subprocess.CompletedProcess(cmd, 0, stdout=f"{fake_bin}\n", stderr="")

            with mock.patch.object(cli.subprocess, "run", side_effect=_fake_run):
                resolved = cli._resolve_godot_bin()
            self.assertEqual(resolved, str(fake_bin))
            self.assertEqual(len(calls), 1)
            self.assertIn("--print-bin", calls[0])

            # Fallback 1: --print-bin fails -> shutil.which("godot") succeeds without running full installer
            which_calls: list[list[str]] = []

            def _print_bin_fail(cmd, *, capture_output=None, text=None, check=None, timeout=None):
                which_calls.append(list(cmd))
                return subprocess.CompletedProcess(cmd, 1, stdout="", stderr="not installed")

            with (
                mock.patch.object(cli.subprocess, "run", side_effect=_print_bin_fail),
                mock.patch.object(cli.shutil, "which", side_effect=lambda name: str(fake_bin) if name == "godot" else None),
            ):
                resolved_which = cli._resolve_godot_bin()
            self.assertEqual(resolved_which, str(fake_bin))
            self.assertEqual(len(which_calls), 1)
            self.assertIn("--print-bin", which_calls[0])

            # Fallback 2: --print-bin fails and PATH has no godot -> install_godot.sh invoked with 600s timeout
            install_calls: list[tuple[list[str], int | None]] = []

            def _install_ok(cmd, *, capture_output=None, text=None, check=None, timeout=None):
                install_calls.append((list(cmd), timeout))
                if "--print-bin" in cmd:
                    return subprocess.CompletedProcess(cmd, 1, stdout="", stderr="")
                return subprocess.CompletedProcess(cmd, 0, stdout=f"{fake_bin}\n", stderr="")

            with (
                mock.patch.object(cli.subprocess, "run", side_effect=_install_ok),
                mock.patch.object(cli.shutil, "which", return_value=None),
            ):
                resolved_install = cli._resolve_godot_bin()
            self.assertEqual(resolved_install, str(fake_bin))
            self.assertEqual(len(install_calls), 2)
            self.assertEqual(install_calls[1][1], cli.INSTALL_GODOT_TIMEOUT_S)
            self.assertEqual(cli.INSTALL_GODOT_TIMEOUT_S, 600)

            def _install_timeout(cmd, *, capture_output=None, text=None, check=None, timeout=None):
                if "--print-bin" in cmd:
                    return subprocess.CompletedProcess(cmd, 1, stdout="", stderr="")
                raise subprocess.TimeoutExpired(cmd, timeout)

            with (
                mock.patch.object(cli.subprocess, "run", side_effect=_install_timeout),
                mock.patch.object(cli.shutil, "which", return_value=None),
            ):
                with self.assertRaisesRegex(RuntimeError, "timed out after 600s"):
                    cli._resolve_godot_bin()

            # Missing bash (OSError) during --print-bin probe still falls back to shutil.which("godot")
            with (
                mock.patch.object(cli.subprocess, "run", side_effect=FileNotFoundError("bash not found")),
                mock.patch.object(cli.shutil, "which", side_effect=lambda name: str(fake_bin) if name == "godot" else None),
            ):
                self.assertEqual(cli._resolve_godot_bin(), str(fake_bin))

            # Test _format_proc_failure combines both streams, redacts roots, and preserves stderr behind verbose stdout
            proc = subprocess.CompletedProcess(["cmd"], 1, stdout="STDOUT_INFO /tmp/root/a", stderr="STDERR_INFO /tmp/root/b")
            formatted = cli._format_proc_failure(proc, pathlib.Path("/tmp/root"))
            self.assertIn("STDERR_INFO <redacted>/b", formatted)
            self.assertIn("STDOUT_INFO <redacted>/a", formatted)

            proc_verbose = subprocess.CompletedProcess(["cmd"], 1, stdout="X" * 800, stderr="CRITICAL_STDERR_TRACEBACK")
            fmt_v = cli._format_proc_failure(proc_verbose)
            self.assertIn("CRITICAL_STDERR_TRACEBACK", fmt_v)
            self.assertLessEqual(len(fmt_v), 400)

    def test_mission_reason_preserved_and_safety_fault_fails_receipt(self) -> None:
        with tempfile.TemporaryDirectory() as tmp_dir:
            tmp = pathlib.Path(tmp_dir)
            import_dir = tmp / "imp"
            import_dir.mkdir()

            with mock.patch.object(
                cli.subprocess,
                "run",
                side_effect=self._make_dry_run_subproc(
                    bench=None,
                    floor=None,
                    mission={"ok": True, "reason": "completed", "mode": "route", "state": "DONE", "steps": 10, "telemetry_records": 10, "mission_log_records": 10},
                ),
            ):
                ok_res = cli._run_isolated_dry_run(
                    import_dir, mode="route", assigned_box=1, max_steps=10,
                    run_bench=False, has_rl=False, run_floor=False, check_stage_isolation=False,
                )
            self.assertTrue(ok_res["ok"], ok_res)
            self.assertEqual(ok_res["mission"]["reason"], "completed")

            ml_out = tmp / "faulted_ml.jsonl"
            with mock.patch.object(
                cli.subprocess,
                "run",
                side_effect=self._make_dry_run_subproc(
                    bench=None,
                    floor=None,
                    mission={"ok": True, "reason": "estop", "mode": "route", "state": "STOPPED", "steps": 10, "telemetry_records": 10, "mission_log_records": 10},
                    mission_log_name="mission-1-log.jsonl",
                    run_out_files={"mission-1-log.jsonl": '{"v":1,"log":"mission"}\n'},
                ),
            ):
                fault_res = cli._run_isolated_dry_run(
                    import_dir, mode="route", assigned_box=1, max_steps=10,
                    run_bench=False, has_rl=False, run_floor=False, check_stage_isolation=False,
                    mission_log_out=ml_out,
                )
            self.assertFalse(fault_res["ok"])
            self.assertFalse(fault_res["mission"]["ok"])
            self.assertEqual(fault_res["mission"]["reason"], "estop")
            self.assertFalse(ml_out.exists(), "mission_log_out must not be written when mission fails with estop")
            self.assertTrue(any("estop" in e for e in fault_res["errors"]), fault_res["errors"])

            # Failure IPC paths: missing result_path, rc=1 host-path redaction, and import_errors gating
            with mock.patch.object(
                cli.subprocess,
                "run",
                side_effect=self._make_dry_run_subproc(write_result=False, returncode=1, stderr=f"boom in {import_dir}/x.py"),
            ):
                res_no_ipc = cli._run_isolated_dry_run(
                    import_dir, mode="route", assigned_box=1, max_steps=10,
                    run_bench=False, has_rl=False, run_floor=False, check_stage_isolation=False,
                )
            self.assertFalse(res_no_ipc["ok"])
            self.assertNotIn(str(import_dir), " ".join(res_no_ipc["errors"]))

            with mock.patch.object(
                cli.subprocess,
                "run",
                side_effect=self._make_dry_run_subproc(
                    returncode=1, ok=False, error=f"failure at {cli.REPO_ROOT}/secret.py"
                ),
            ):
                res_err_ipc = cli._run_isolated_dry_run(
                    import_dir, mode="route", assigned_box=1, max_steps=10,
                    run_bench=False, has_rl=False, run_floor=False, check_stage_isolation=False,
                )
            self.assertFalse(res_err_ipc["ok"])
            self.assertNotIn(str(cli.REPO_ROOT), " ".join(res_err_ipc["errors"]))
            self.assertIn("<redacted>", " ".join(res_err_ipc["errors"]))

            with mock.patch.object(
                cli.subprocess,
                "run",
                side_effect=self._make_dry_run_subproc(
                    bench=None, floor=None, isolated_stage_import=False, import_errors=["Module config resolved outside target directory"]
                ),
            ):
                res_imp_err = cli._run_isolated_dry_run(
                    import_dir, mode="route", assigned_box=1, max_steps=10,
                    run_bench=False, has_rl=False, run_floor=False, check_stage_isolation=True,
                )
            self.assertFalse(res_imp_err["ok"])
            self.assertFalse(res_imp_err["isolated_stage_import"])
            self.assertTrue(any("outside target directory" in e for e in res_imp_err["errors"]))

    def test_mission_log_drops_empty_records_and_log_errors_fail_receipt(self) -> None:
        with tempfile.TemporaryDirectory() as tmp_dir:
            tmp = pathlib.Path(tmp_dir)
            import_dir = tmp / "imp"
            import_dir.mkdir()

            base_mission = {
                "ok": True,
                "reason": "completed",
                "mode": "route",
                "state": "DONE",
                "steps": 10,
                "telemetry_records": 10,
                "telemetry_dropped": 0,
                "mission_log_records": 4,
                "mission_log_dropped": 0,
                "log_errors": [],
                "worst_late_ms": 1,
            }

            with mock.patch.object(
                cli.subprocess,
                "run",
                side_effect=self._make_dry_run_subproc(
                    bench={"outcome": "completed", "records": 10, "dropped": 0, "worst_late_ms": 2, "calibrated": False},
                    floor={"summary": {"result": "completed"}, "records": 10, "dropped": 0, "worst_late_ms": 3, "calibrated": False},
                    mission=dict(base_mission),
                ),
            ):
                ok_res = cli._run_isolated_dry_run(
                    import_dir, mode="route", assigned_box=1, max_steps=10,
                    run_bench=True, has_rl=False, run_floor=True, check_stage_isolation=False,
                )
            self.assertTrue(ok_res["ok"], ok_res)
            self.assertEqual(ok_res["bench"]["worst_late_ms"], 2)
            self.assertEqual(ok_res["floor"]["worst_late_ms"], 3)
            self.assertEqual(ok_res["mission"]["worst_late_ms"], 1)
            self.assertEqual(ok_res["mission"]["telemetry_dropped"], 0)
            self.assertEqual(ok_res["mission"]["log_errors"], [])

            cases = (
                ("mission_log_dropped", {"mission_log_dropped": 1}, "dropped 1 mission log"),
                ("telemetry_dropped", {"telemetry_dropped": 2}, "dropped 2 telemetry"),
                ("empty_mission_log", {"mission_log_records": 0}, "no mission log records"),
                ("flash_write_error", {"log_errors": [f"{import_dir}/mission-1-log.jsonl is incomplete: ENOSPC"]}, "ENOSPC"),
            )
            for label, overrides, expected_substr in cases:
                with self.subTest(case=label):
                    mission_payload = dict(base_mission)
                    mission_payload.update(overrides)
                    ml_out = tmp / f"should_not_write_{label}.jsonl"
                    with mock.patch.object(
                        cli.subprocess,
                        "run",
                        side_effect=self._make_dry_run_subproc(
                            bench=None,
                            floor=None,
                            mission=mission_payload,
                            mission_log_name="mission-1-log.jsonl",
                            run_out_files={"mission-1-log.jsonl": '{"v":1,"log":"mission"}\n'},
                        ),
                    ):
                        res = cli._run_isolated_dry_run(
                            import_dir, mode="route", assigned_box=1, max_steps=10,
                            run_bench=False, has_rl=False, run_floor=False, check_stage_isolation=False,
                            mission_log_out=ml_out,
                        )
                    self.assertFalse(res["ok"], f"{label} unexpectedly passed: {res}")
                    self.assertFalse(res["mission"]["ok"], f"{label} mission.ok should be False: {res}")
                    self.assertFalse(ml_out.exists(), f"{label} must not write --mission-log-out")
                    self.assertTrue(
                        any(expected_substr in e for e in res["errors"]),
                        f"{label} missing {expected_substr!r} in {res['errors']}",
                    )
                    if label == "flash_write_error":
                        self.assertNotIn(str(import_dir), " ".join(res["errors"]))
                        self.assertNotIn(str(import_dir), " ".join(res["mission"]["log_errors"]))
                        self.assertTrue(
                            any("<redacted>" in e for e in res["mission"]["log_errors"]),
                            res["mission"]["log_errors"],
                        )

    def test_python_api_rejects_run_floor_false_with_e03_log_out(self) -> None:
        with tempfile.TemporaryDirectory() as tmp_dir:
            tmp = pathlib.Path(tmp_dir)
            out_e03 = tmp / "e03.jsonl"
            with self.assertRaises(ValueError):
                cli._run_isolated_dry_run(
                    tmp, mode="route", assigned_box=1, max_steps=10,
                    run_bench=False, has_rl=False, run_floor=False, check_stage_isolation=False,
                    e03_log_out=out_e03,
                )
            with self.assertRaises(ValueError):
                cli.verify_staged_flash_dir(tmp, run_floor=False, e03_log_out=out_e03)
            with self.assertRaises(ValueError):
                cli.verify_flash_bundle_zip(tmp / "bundle.zip", run_floor=False, e03_log_out=out_e03)

    def test_godot_helpers_use_external_temp_scripts_and_return_structured_errors(self) -> None:
        with tempfile.TemporaryDirectory() as tmp_dir:
            tmp = pathlib.Path(tmp_dir)
            ml_path = tmp / "mission.jsonl"
            ml_path.write_text('{"v":1,"log":"mission"}\n', encoding="utf-8")

            # Missing Godot binary returns structured failure instead of raising
            with mock.patch.object(cli, "_resolve_godot_bin", side_effect=FileNotFoundError("no godot")):
                rep = cli.verify_mission_log_in_godot(ml_path)
            self.assertFalse(rep["ok"])
            self.assertIn("no godot", rep["error"])

            # External script path must NOT be inside GODOT_PROJECT
            recorded_cmds: list[list[str]] = []

            def _fake_replay_run(cmd, *, capture_output=None, text=None, check=None, timeout=None):
                recorded_cmds.append(list(cmd))
                return subprocess.CompletedProcess(
                    cmd, 0,
                    stdout='REPLAY_JSON:{"ok":true,"source_schema":"mission-log-v1","frames":12,"final_phase":"DONE","laps":3}\n',
                    stderr="",
                )

            with (
                mock.patch.object(cli, "_resolve_godot_bin", return_value="/usr/bin/fake-godot"),
                mock.patch.object(cli.subprocess, "run", side_effect=_fake_replay_run),
            ):
                ok_rep = cli.verify_mission_log_in_godot(ml_path)
            self.assertTrue(ok_rep["ok"], ok_rep)
            self.assertEqual(len(recorded_cmds), 1)
            script_arg = recorded_cmds[0][recorded_cmds[0].index("--script") + 1]
            self.assertFalse(script_arg.startswith("res://"), script_arg)
            self.assertFalse(pathlib.Path(script_arg).resolve().is_relative_to(cli.GODOT_PROJECT.resolve()))

            # A GDScript runtime error ends one function, so Godot can still print a result and exit 0.
            crash = (
                "SCRIPT ERROR: Invalid call. Nonexistent function 'step' in base 'Nil'.\n"
                "          at: RobotConfig.evaluate_gates (res://sim_core/robot_config.gd:572)\n"
            )
            for stdout in ("BUNDLE_B64:UEs=\n", 'REPLAY_JSON:{"ok":true,"frames":12,"final_phase":"DONE"}\n'):
                done = subprocess.CompletedProcess(["godot"], 0, stdout=stdout, stderr=crash)
                with mock.patch.object(cli.subprocess, "run", return_value=done):
                    if stdout.startswith("BUNDLE"):
                        with self.assertRaisesRegex(RuntimeError, r"SCRIPT ERROR: .*robot_config\.gd:572"):
                            cli.generate_flash_bundle_from_godot(tmp / "crashed.zip", godot_bin="/usr/bin/fake-godot")
                        self.assertFalse((tmp / "crashed.zip").exists())
                    else:
                        crash_rep = cli.verify_mission_log_in_godot(ml_path, godot_bin="/usr/bin/fake-godot")
                        self.assertFalse(crash_rep["ok"], crash_rep)
                        self.assertRegex(crash_rep["error"], r"SCRIPT ERROR: .*robot_config\.gd:572")

            # main(--generate-from-godot --json-out ...) catches RuntimeError and writes structured ok=False JSON receipt
            json_out = tmp / "fail_receipt.json"
            with mock.patch.object(cli, "generate_flash_bundle_from_godot", side_effect=RuntimeError("boom from godot")):
                rc = cli.main(["--generate-from-godot", "--json-out", str(json_out)])
            self.assertEqual(rc, 1)
            self.assertTrue(json_out.is_file())
            written = json.loads(json_out.read_text(encoding="utf-8"))
            self.assertFalse(written["ok"])
            self.assertTrue(any("boom from godot" in e for e in written["errors"]), written)


if __name__ == "__main__":
    unittest.main()
