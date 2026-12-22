#!/usr/bin/env python3
"""Pure-stdlib unit tests for arena_sim/tools/pico2_bundle_cli.py (live Godot ZIP -> main_v2 dry-run)."""
from __future__ import annotations

import hashlib
import json
import pathlib
import subprocess
import sys
import tempfile
import unittest
import zipfile

REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
CLI_SCRIPT = REPO_ROOT / "arena_sim" / "tools" / "pico2_bundle_cli.py"

if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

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
            self.assertTrue(r10_e03.is_file())
            from arena_sim.tools import compare_bench_telemetry as cbt
            e03_recs, e03_srcs = cbt.load_validated_telemetry([r10_e03])
            self.assertGreater(len(e03_recs), 5)
            self.assertEqual(e03_recs[0].get("mode"), "DRIVE")
            self.assertEqual(len(e03_srcs), 1)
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
