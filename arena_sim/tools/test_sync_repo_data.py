"""Unit tests for arena_sim/tools/sync_repo_data.py (read-only repo data sync)."""
import hashlib
import json
import pathlib
import sys
import tempfile
import unittest

TOOLS_DIR = pathlib.Path(__file__).resolve().parent
REPO_ROOT = TOOLS_DIR.parents[1]
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

import sync_repo_data


class SyncRepoDataTests(unittest.TestCase):
    def test_build_catalog_schema_and_provenance_purity(self) -> None:
        catalog = sync_repo_data.build_catalog(REPO_ROOT)
        self.assertEqual(catalog["schema"], "arena-sim/catalog/1")

        expected_keys = {
            "schema",
            "provenance",
            "source_hashes",
            "field",
            "worlds",
            "obstacles",
            "sensors",
            "scoring",
            "motor_published",
            "policies",
        }
        self.assertTrue(expected_keys.issubset(set(catalog.keys())))

        serialized = sync_repo_data.serialize_catalog(catalog)
        lowered = serialized.lower()
        for forbidden in ("/workspace/", "/home/vscode/", "/users/", ".step", ".f3d"):
            self.assertNotIn(forbidden, lowered, f"Forbidden token found in catalog: {forbidden}")

        tags = set(catalog["provenance"]["tags"].values())
        for expected_tag in (
            "organizer_cad_june2026",
            "published_spec_not_measured",
            "open_qa_assumption",
            "synthetic_rl_v2",
            "synthetic_rl_v3",
        ):
            self.assertIn(expected_tag, tags)

    def test_worlds_and_experimental_placeholders(self) -> None:
        catalog = sync_repo_data.build_catalog(REPO_ROOT)
        worlds = catalog["worlds"]
        expected_worlds = {
            "world-ccw-line-sq-adv-align",
            "world-ccw-gate-sq-adv-align",
            "world-ccw-line-rd-adv-align",
            "world-ccw-gate-rd-adv-align",
            "world-ccw-line-sq-adv-yaw",
            "world-ccw-line-sq-enf-align",
            "world-cw-line-sq-adv-align",
            "world-ccw-line-sq-adv-small",
        }
        self.assertEqual(set(worlds.keys()), expected_worlds)

        placeholder_worlds = {
            world_id
            for world_id, cfg in worlds.items()
            if cfg.get("experimental_placeholder") is True
        }
        self.assertEqual(
            placeholder_worlds,
            {
                "world-ccw-line-sq-enf-align",
                "world-ccw-line-sq-adv-small",
            },
        )
        for world_id, cfg in worlds.items():
            if world_id not in placeholder_worlds:
                self.assertIs(cfg.get("experimental_placeholder"), False)

    def test_scoring_constants_match_lapmodel_and_gm2_v3(self) -> None:
        catalog = sync_repo_data.build_catalog(REPO_ROOT)
        scoring = catalog["scoring"]
        self.assertEqual(scoring["bonus_s"], 165.0)
        self.assertEqual(scoring["auto_stop_s"], 178.0)
        self.assertEqual(scoring["hard_cap_s"], 180.0)
        self.assertEqual(scoring["exchange_s"], 8.0)

    def test_policies_match_checked_out_weights_and_hashes(self) -> None:
        catalog = sync_repo_data.build_catalog(REPO_ROOT)
        policies = catalog["policies"]

        policy_files = {
            "rl_v2": REPO_ROOT / "derived/rl-v2/trained-weights.json",
            "rl_v3_primary": REPO_ROOT / "derived/rl-v3/world-ccw-line-sq-adv-align/trained-weights.json",
        }
        for policy_id, path in policy_files.items():
            self.assertIn(policy_id, policies)
            raw = path.read_bytes()
            expected_sha = hashlib.sha256(raw).hexdigest()
            expected_weights = json.loads(raw.decode("utf-8"))["weights"]
            entry = policies[policy_id]
            self.assertEqual(len(entry["weights"]), 38)
            self.assertEqual(entry["weights"], expected_weights)
            self.assertEqual(entry["source_sha256"], expected_sha)
            rel_path = path.relative_to(REPO_ROOT).as_posix()
            self.assertEqual(catalog["source_hashes"][rel_path], expected_sha)

    def test_motor_published_matches_pololu_4754(self) -> None:
        catalog = sync_repo_data.build_catalog(REPO_ROOT)
        motor = catalog["motor_published"]
        self.assertEqual(motor["gearbox_d_mm"], 37.0)
        self.assertEqual(motor["gearbox_l_mm"], 70.0)
        self.assertEqual(motor["mass_g"], 205.0)
        self.assertEqual(motor["shaft_d_mm"], 6.0)
        self.assertEqual(motor["shaft_l_mm"], 16.0)
        self.assertEqual(motor["rated_v"], 12.0)
        self.assertEqual(motor["no_load_rpm"], 150.0)
        self.assertEqual(motor["stall_kg_cm"], 27.0)
        self.assertEqual(motor["output_cpr"], 4480)

    def test_deterministic_emit_and_check_offline_round_trip(self) -> None:
        first = sync_repo_data.serialize_catalog(sync_repo_data.build_catalog(REPO_ROOT))
        second = sync_repo_data.serialize_catalog(sync_repo_data.build_catalog(REPO_ROOT))
        self.assertEqual(first, second)

        with tempfile.TemporaryDirectory() as tmp_dir:
            out_path = pathlib.Path(tmp_dir) / "arena-catalog.json"
            rc_emit = sync_repo_data.main(["emit", "--offline", "--out", str(out_path)])
            self.assertEqual(rc_emit, 0)
            self.assertEqual(out_path.read_text(encoding="utf-8"), first)

            rc_check = sync_repo_data.main(["--check", "--offline", "--out", str(out_path)])
            self.assertEqual(rc_check, 0)

            out_path.write_text(first + "\n ", encoding="utf-8")
            rc_stale = sync_repo_data.main(["--check", "--offline", "--out", str(out_path)])
            self.assertNotEqual(rc_stale, 0)

    def test_repo_readmes_preserve_live_simulation_url(self) -> None:
        live_url = "https://dylanstechmann.github.io/roboticThingAvoidance/"
        root_readme = (REPO_ROOT / "README.md").read_text(encoding="utf-8")
        top_lines = "\n".join(root_readme.splitlines()[:35])
        self.assertIn(
            live_url,
            top_lines,
            "Root README.md must keep the live GitHub Pages simulation link near the top of the repo page",
        )
        sim_readme = (REPO_ROOT / "arena_sim/README.md").read_text(encoding="utf-8")
        self.assertIn(
            live_url,
            sim_readme,
            "arena_sim/README.md must keep the live GitHub Pages simulation link",
        )

    def test_qa_variants_and_mechanisms_extended_deterministic(self) -> None:
        catalog = sync_repo_data.build_catalog(REPO_ROOT)
        self.assertIn("qa_variants", catalog)
        self.assertIn("mechanisms_extended", catalog)

        qa = catalog["qa_variants"]
        reading_ids = [item["id"] for item in qa["quadrant_reading_modes"]]
        self.assertEqual(reading_ids, ["offsets", "sixteen_from_wall", "sixteen_from_divider"])
        tag_ids = [item["id"] for item in qa["apriltag_mount_variants"]]
        self.assertEqual(tag_ids, ["pit_post", "east_divider", "west_wall"])
        trigger_ids = [item["id"] for item in qa["start_trigger_modes"]]
        self.assertEqual(trigger_ids, ["flag_raise", "flag_lower", "switch_hold_5s"])
        self.assertEqual(qa["g02_tolerance_options_in"], [0.0, 0.5, 1.0])

        mechs = catalog["mechanisms_extended"]
        self.assertIn("beveled_wedge_roller_scoop", mechs)
        self.assertIn("bore_mandrel_fork", mechs)
        self.assertTrue(mechs["beveled_wedge_roller_scoop"]["bare_floor_capable"])
        self.assertTrue(mechs["bore_mandrel_fork"]["bare_floor_capable"])
        self.assertEqual(mechs["bore_mandrel_fork"]["tire_bore_id_mm"], 40.30)


if __name__ == "__main__":
    unittest.main()
