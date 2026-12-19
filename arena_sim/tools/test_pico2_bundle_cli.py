#!/usr/bin/env python3
"""Pure-stdlib unit tests for arena_sim/tools/pico2_bundle_cli.py (live Godot ZIP -> main_v2 dry-run)."""
from __future__ import annotations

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

            # 10-entry default bundle -> auto route mode via CLI subprocess
            r10_json = tmp / "receipt_10.json"
            r10_log = tmp / "mission_10.jsonl"
            p10 = subprocess.run(
                [
                    sys.executable, "-B", str(CLI_SCRIPT),
                    "--bundle", str(z10),
                    "--mode", "auto",
                    "--max-steps", "60",
                    "--json-out", str(r10_json),
                    "--mission-log-out", str(r10_log),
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
            self.assertGreater(rec10["mission"]["mission_log_records"], 2)
            self.assertTrue(r10_log.is_file())
            ml_hdr = json.loads(r10_log.read_text(encoding="utf-8").splitlines()[0])
            self.assertEqual(ml_hdr.get("v"), 1)
            self.assertEqual(ml_hdr.get("log"), "mission")

            # 11-entry RL bundle -> auto rl mode via CLI subprocess
            r11_json = tmp / "receipt_11.json"
            p11 = subprocess.run(
                [
                    sys.executable, "-B", str(CLI_SCRIPT),
                    "--bundle", str(z11),
                    "--mode", "auto",
                    "--max-steps", "60",
                    "--json-out", str(r11_json),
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

            # Requesting --mode rl on a 10-entry ZIP must fail cleanly
            p_mismatch = subprocess.run(
                [sys.executable, "-B", str(CLI_SCRIPT), "--bundle", str(z10), "--mode", "rl"],
                cwd=str(REPO_ROOT),
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertNotEqual(p_mismatch.returncode, 0)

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
