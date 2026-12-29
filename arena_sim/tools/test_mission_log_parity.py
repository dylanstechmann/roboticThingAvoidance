#!/usr/bin/env python3
"""End-to-end parity tests for Wave 60 exports:
  1. Arena Sim canonical schemas/mission-log-v1.json JSONL export validated against
     software/stockcar/replay.validate() AND replayed via tools/replay-log.py
     (--sensing full and --sensing ranges_only) — read-only interop with software/ & tools/.
  2. Pure-GDScript browser-native binary STL deck export cross-checked in Python
     for closed 2-manifold topology, positive volume, and honest unmeasured header.
"""
from __future__ import annotations

import ast
import base64
import json
import pathlib
import struct
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
import zipfile

REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
PROJECT_DIR = REPO_ROOT / "arena_sim" / "project"
INSTALL_GODOT = REPO_ROOT / "arena_sim" / "tools" / "install_godot.sh"
REPLAY_LOG_TOOL = REPO_ROOT / "tools" / "replay-log.py"
SCHEMA_PATH = REPO_ROOT / "schemas" / "mission-log-v1.json"

sys.path.insert(0, str(REPO_ROOT / "software"))
sys.path.insert(0, str(REPO_ROOT / "arena_sim" / "tools"))

from stockcar import replay  # noqa: E402
import export_compact_deck  # noqa: E402


def _resolve_godot_bin() -> str:
    out = subprocess.check_output(["bash", str(INSTALL_GODOT), "--print-bin"], text=True).strip()
    if not out or not pathlib.Path(out).is_file():
        raise RuntimeError(f"Godot binary unavailable from {INSTALL_GODOT}: {out!r}")
    return out


def _parse_binary_stl_triangles(raw: bytes) -> list[tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]]:
    if len(raw) < 84:
        raise AssertionError(f"STL too short: {len(raw)} bytes")
    tri_count = struct.unpack_from("<I", raw, 80)[0]
    expected = 84 + 50 * tri_count
    if len(raw) != expected:
        raise AssertionError(f"STL byte length {len(raw)} != expected {expected} ({tri_count} tris)")
    tris = []
    off = 84
    for _ in range(tri_count):
        vals = struct.unpack_from("<12fH", raw, off)
        v0 = (vals[3], vals[4], vals[5])
        v1 = (vals[6], vals[7], vals[8])
        v2 = (vals[9], vals[10], vals[11])
        tris.append((v0, v1, v2))
        off += 50
    return tris


class MissionLogAndBrowserStlParityTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls._tmp = tempfile.TemporaryDirectory(prefix="arena_sim_w60_parity_")
        cls.tmp_dir = pathlib.Path(cls._tmp.name)
        cls.log_path = cls.tmp_dir / "mission_log_v1.jsonl"
        cls.stl_round_path = cls.tmp_dir / "round_8_5in_deck.stl"
        cls.stl_square_path = cls.tmp_dir / "square_10in_deck.stl"
        cls.stl_riser_path = cls.tmp_dir / "rear_caster_riser.stl"
        cls.stl_bracket_path = cls.tmp_dir / "scoop_mount_bracket.stl"
        cls.fab_zip_path = cls.tmp_dir / "arena_sim_fab_pack.zip"

        dump_script = cls.tmp_dir / "dump_w60.gd"
        dump_script.write_text(
            f"""extends SceneTree
func _init() -> void:
\tvar cat := ArenaCatalog.load_default()
\tvar w := RulesetWorld.build(cat, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100, "single_plush")
\tvar cfg := RobotConfig.default_config(cat)
\tcfg.apply_patch({{"chassis_id": "round_8_5in", "mechanism_id": "compliant_roller_scoop", "track_mm": 202.0}})
\tvar lay := ArenaLayoutModel.from_world(w)
\tvar mc := MissionController.new()
\tmc.reset(w, cfg, lay, {{"controller_mode": "classical", "contact_aware_lanes": true, "pit_align_entry": true, "catalog": cat}})
\tvar dt := 0.05
\tfor i in range(600):
\t\tvar t_s := float(i + 1) * dt
\t\tvar out := mc.step({{"sim_time_s": t_s, "flag_up": t_s >= 0.65}}, dt)
\t\tif str(out.get("phase", "")) in ["DONE", "STOPPED"]:
\t\t\tbreak
\tvar f_log := FileAccess.open("{cls.log_path.as_posix()}", FileAccess.WRITE)
\tf_log.store_string(mc.export_mission_log_jsonl())
\tf_log.close()

\tvar stl_r := HardwareBridge.build_deck_stl_bytes(cfg)
\tvar f_r := FileAccess.open("{cls.stl_round_path.as_posix()}", FileAccess.WRITE)
\tf_r.store_buffer(stl_r)
\tf_r.close()

\tvar cfg_sq := RobotConfig.default_config(cat)
\tcfg_sq.apply_patch({{"chassis_id": "square_10in", "mechanism_id": "fork_and_54mm_gate", "track_mm": 202.0}})
\tvar stl_s := HardwareBridge.build_deck_stl_bytes(cfg_sq)
\tvar f_s := FileAccess.open("{cls.stl_square_path.as_posix()}", FileAccess.WRITE)
\tf_s.store_buffer(stl_s)
\tf_s.close()

\tvar stl_riser := HardwareBridge.build_caster_riser_stl_bytes(cfg)
\tvar f_ri := FileAccess.open("{cls.stl_riser_path.as_posix()}", FileAccess.WRITE)
\tf_ri.store_buffer(stl_riser)
\tf_ri.close()

\tvar stl_br := HardwareBridge.build_scoop_bracket_stl_bytes(cfg)
\tvar f_br := FileAccess.open("{cls.stl_bracket_path.as_posix()}", FileAccess.WRITE)
\tf_br.store_buffer(stl_br)
\tf_br.close()

\tvar fab_zip := HardwareBridge.build_fabrication_zip_bytes(cfg, "nominal", cat.get_catalog_sha256())
\tvar f_zip := FileAccess.open("{cls.fab_zip_path.as_posix()}", FileAccess.WRITE)
\tf_zip.store_buffer(fab_zip)
\tf_zip.close()
\tquit(0)
""",
            encoding="utf-8",
        )
        godot_bin = _resolve_godot_bin()
        proc = subprocess.run(
            [godot_bin, "--headless", "--path", str(PROJECT_DIR), "--script", str(dump_script)],
            capture_output=True,
            text=True,
            timeout=60,
        )
        if proc.returncode != 0 or "SCRIPT ERROR:" in proc.stderr:
            raise RuntimeError(f"Godot W60 dump failed (rc={proc.returncode}):\n{proc.stdout}\n{proc.stderr}")

    @classmethod
    def tearDownClass(cls) -> None:
        cls._tmp.cleanup()

    def test_mission_log_v1_validates_against_stockcar_replay_and_schema(self) -> None:
        text = self.log_path.read_text(encoding="utf-8")
        header, records = replay.loads(text)
        problems = replay.validate(header, records)
        self.assertEqual(problems, [], f"stockcar.replay.validate reported problems: {problems[:10]}")
        self.assertGreater(len(records), 100, "Expected >100 logged 20 Hz ticks")

        schema = json.loads(SCHEMA_PATH.read_text(encoding="utf-8"))
        req_hdr = set(schema["$defs"]["header"]["required"])
        req_rec = set(schema["$defs"]["record"]["required"])
        self.assertEqual(set(header.keys()), req_hdr)
        for r in records[:25]:
            self.assertEqual(set(r.keys()), req_rec)
            self.assertEqual(len(r["white"]), 8)
            self.assertEqual(len(r["tof"]), 4)
            self.assertTrue(all(isinstance(x, int) and not isinstance(x, bool) for x in r["enc"]))

    def test_tools_replay_log_cli_reruns_exported_jsonl_cleanly(self) -> None:
        for mode in ("full", "ranges_only"):
            proc = subprocess.run(
                [sys.executable, "-I", str(REPLAY_LOG_TOOL), str(self.log_path), "--sensing", mode],
                capture_output=True,
                text=True,
                timeout=30,
            )
            self.assertEqual(proc.returncode, 0, f"tools/replay-log.py --sensing {mode} failed:\n{proc.stdout}\n{proc.stderr}")
            self.assertIn("final estimate:", proc.stdout)
            self.assertIn("updates:", proc.stdout)

    def test_browser_native_gdscript_binary_stls_are_watertight_2_manifold(self) -> None:
        for label, path in (("round_8_5in", self.stl_round_path), ("square_10in", self.stl_square_path)):
            raw = path.read_bytes()
            hdr = raw[:80].decode("ascii", errors="ignore")
            self.assertIn("SYNTHETIC/UNMEASURED", hdr, f"{label} STL header must state synthetic/unmeasured provenance")
            tris = _parse_binary_stl_triangles(raw)
            self.assertGreater(len(tris), 500, f"{label} STL should have >500 triangles")
            check = export_compact_deck.verify_manifold_stl_mesh(tris)
            self.assertTrue(check["watertight_manifold"], f"{label} browser STL failed manifold check: {check}")
            self.assertEqual(check["unpaired_half_edges"], 0, f"{label} STL has boundary edges: {check}")
            self.assertEqual(check["non_manifold_half_edges"], 0, f"{label} STL has non-manifold edges: {check}")
            self.assertGreater(check["volume_mm3"], 100000.0, f"{label} STL volume too small: {check}")
            # Round-trip base64 sanity check
            b64 = base64.b64encode(raw).decode("ascii")
            self.assertEqual(base64.b64decode(b64), raw)

    def test_browser_native_caster_riser_and_scoop_bracket_stls_are_watertight(self) -> None:
        for label, path, min_tris, exp_h in (
            ("rear_caster_riser", self.stl_riser_path, 150, 6.905),
            ("scoop_mount_bracket", self.stl_bracket_path, 200, 5.0),
        ):
            raw = path.read_bytes()
            hdr = raw[:80].decode("ascii", errors="ignore")
            self.assertIn("SYNTHETIC/UNMEASURED", hdr, f"{label} STL header must state synthetic/unmeasured provenance")
            tris = _parse_binary_stl_triangles(raw)
            self.assertGreaterEqual(len(tris), min_tris, f"{label} STL too few triangles: {len(tris)}")
            check = export_compact_deck.verify_manifold_stl_mesh(tris)
            self.assertTrue(check["watertight_manifold"], f"{label} browser STL failed manifold check: {check}")
            self.assertEqual(check["unpaired_half_edges"], 0, f"{label} STL has boundary edges: {check}")
            self.assertEqual(check["non_manifold_half_edges"], 0, f"{label} STL has non-manifold edges: {check}")
            self.assertGreater(check["volume_mm3"], 1500.0, f"{label} STL volume too small: {check}")
            self.assertAlmostEqual(check["bbox_mm"]["z_max_mm"], exp_h, delta=0.8, msg=f"{label} z height mismatch: {check}")

    def test_browser_native_9_file_fabrication_zip_pack(self) -> None:
        raw_zip = self.fab_zip_path.read_bytes()
        self.assertTrue(raw_zip.startswith(b"PK\x03\x04"), "Fabrication pack must start with PKZIP magic")
        with zipfile.ZipFile(self.fab_zip_path, "r") as zf:
            bad = zf.testzip()
            self.assertIsNone(bad, f"PKZIP CRC32 verification failed on entry: {bad}")
            expected_names = {
                "deck.stl",
                "rear_caster_riser.stl",
                "scoop_mount_bracket.stl",
                "deck_drill_template.svg",
                "pico2_wiring_pinout.svg",
                "deck_2d.dxf",
                "compact_deck_fit_report.json",
                "config_sim_export.py",
                "pico2_bench_checklist.md",
            }
            self.assertEqual(set(zf.namelist()), expected_names)

            # Verify all 3 STLs extracted from ZIP are closed watertight 2-manifolds
            for stl_name in ("deck.stl", "rear_caster_riser.stl", "scoop_mount_bracket.stl"):
                tris = _parse_binary_stl_triangles(zf.read(stl_name))
                chk = export_compact_deck.verify_manifold_stl_mesh(tris)
                self.assertTrue(chk["watertight_manifold"], f"ZIP entry {stl_name} failed manifold check: {chk}")
                self.assertEqual(chk["unpaired_half_edges"], 0)
                self.assertEqual(chk["non_manifold_half_edges"], 0)

            # Verify ASCII R12 DXF structure
            dxf_txt = zf.read("deck_2d.dxf").decode("utf-8")
            for token in ("SECTION", "HEADER", "$INSUNITS", "ENTITIES", "POLYLINE", "OUTLINE", "CIRCLE", "HOLES", "EOF"):
                self.assertIn(token, dxf_txt, f"DXF missing token {token}")

            # Verify compact deck fit report JSON schema, R01 / D-shaft parity & pass checks
            fit_rep = json.loads(zf.read("compact_deck_fit_report.json").decode("utf-8"))
            self.assertEqual(fit_rep["schema"], "arena-sim/compact-deck-fit/1")
            self.assertTrue(fit_rep["all_checks_pass"], f"Compact 8.5 in fit report failed checks: {fit_rep}")
            self.assertAlmostEqual(fit_rep["stack"]["caster_riser_mm"], 6.905, places=3)
            self.assertTrue(fit_rep["r01"]["max_start_cube_12in_pass"])
            self.assertEqual(fit_rep["r01"]["min_base_10x10x3_status"], "QA01_COMPACT_STUDY")
            self.assertTrue(fit_rep["d_shaft"]["motor_hub_conflict"])
            self.assertIn("16 mm", fit_rep["d_shaft"]["d_shaft_conflict_note"])
            self.assertTrue(any(c["id"] == "r01-max-start-cube-12in" and c["pass"] for c in fit_rep["checks"]))

            # Cross-exporter CLI vs browser parity on round_8_5in default config
            cli_fit = export_compact_deck.build_deck_spec(export_compact_deck.load_deck_config(None))["fit_report"]
            self.assertEqual(fit_rep["r01"], cli_fit["r01"])
            self.assertEqual(fit_rep["d_shaft"], cli_fit["d_shaft"])

            # Verify both SVGs are well-formed XML
            for svg_name in ("deck_drill_template.svg", "pico2_wiring_pinout.svg"):
                root = ET.fromstring(zf.read(svg_name).decode("utf-8"))
                self.assertTrue(root.tag.endswith("svg"), f"{svg_name} root element not <svg>")

            # Verify config_sim_export.py is syntactically valid Python
            py_src = zf.read("config_sim_export.py").decode("utf-8")
            ast.parse(py_src)
            self.assertIn("WHEEL_RADIUS_M", py_src)

            # Verify honest bench checklist provenance + R01 / D-shaft notes
            md_txt = zf.read("pico2_bench_checklist.md").decode("utf-8")
            self.assertIn("UNMEASURED", md_txt)
            self.assertIn("fit_motor.py", md_txt)
            self.assertIn("R01", md_txt)
            self.assertIn("16.0 mm", md_txt)

    def test_post_bailout_park_bump_awards_zero_blue_pickup_pts(self) -> None:
        script_path = self.tmp_dir / "check_track1a_referee.gd"
        out_path = self.tmp_dir / "track1a_referee.json"
        script_path.write_text(
            f"""extends SceneTree
func _init() -> void:
\tvar cat := ArenaCatalog.load_default()
\tvar w := RulesetWorld.build(cat, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 101, "single_plush")
\tvar cfg := RobotConfig.default_config(cat)
\tvar lay := ArenaLayoutModel.from_world(w)
\tvar mc := MissionController.new()
\tmc.reset(w, cfg, lay, {{"controller_mode": "sensed_recovery", "pit_align_entry": true, "catalog": cat}})
\tmc._phase = "PARK"
\tmc._laps = 3
\tmc._exchange_sm.exchange_result = "bailed out"
\tfor i in range(40):
\t\tmc._t = 85.0 + float(i) * (1.0 / 120.0)
\t\tmc._update_physical_tires({{"blue_tire_carried": true, "blue_tire_source_box": w.assigned_box}}, Vector3(7.0, 9.0, PI), 1.0 / 120.0)
\tvar sc_park := mc.compute_score()
\tvar payload := {{
\t\t"blue_acquired": mc._exchange_sm.blue_acquired,
\t\t"blue_pickup_pts": int(sc_park["blue_pickup_pts"]),
\t\t"blue_revoked": mc._exchange_sm.blue_revoked,
\t}}
\tvar f := FileAccess.open("{out_path.as_posix()}", FileAccess.WRITE)
\tf.store_string(JSON.stringify(payload))
\tf.close()
\tquit(0)
""",
            encoding="utf-8",
        )
        godot_bin = _resolve_godot_bin()
        proc = subprocess.run(
            [godot_bin, "--headless", "--path", str(PROJECT_DIR), "--script", str(script_path)],
            capture_output=True,
            text=True,
            timeout=60,
        )
        self.assertEqual(proc.returncode, 0, f"Track 1A referee script failed:\n{proc.stdout}\n{proc.stderr}")
        self.assertNotIn("SCRIPT ERROR:", proc.stderr)
        res = json.loads(out_path.read_text(encoding="utf-8"))
        self.assertFalse(res["blue_acquired"])
        self.assertEqual(res["blue_pickup_pts"], 0)
        self.assertFalse(res["blue_revoked"])

    def test_dual_fab_exporter_r01_and_d_shaft_parity_square_10in_bare_floor(self) -> None:
        script_path = self.tmp_dir / "check_square10_fit.gd"
        out_path = self.tmp_dir / "square10_fit.json"
        script_path.write_text(
            f"""extends SceneTree
func _init() -> void:
\tvar cat := ArenaCatalog.load_default()
\tvar cfg := RobotConfig.default_config(cat)
\tcfg.apply_patch({{"chassis_id": "square_10in", "mechanism_id": "bore_mandrel_fork", "track_mm": 202.0}})
\tvar f := FileAccess.open("{out_path.as_posix()}", FileAccess.WRITE)
\tf.store_string(HardwareBridge.format_deck_fit_report_json(cfg))
\tf.close()
\tquit(0)
""",
            encoding="utf-8",
        )
        godot_bin = _resolve_godot_bin()
        proc = subprocess.run(
            [godot_bin, "--headless", "--path", str(PROJECT_DIR), "--script", str(script_path)],
            capture_output=True,
            text=True,
            timeout=60,
        )
        self.assertEqual(proc.returncode, 0, f"Square 10in fit report script failed:\n{proc.stdout}\n{proc.stderr}")
        self.assertNotIn("SCRIPT ERROR:", proc.stderr)
        browser_fit = json.loads(out_path.read_text(encoding="utf-8"))
        cli_fit = export_compact_deck.build_deck_spec(
            export_compact_deck.load_deck_config(None, preset="square_10in_bare_floor")
        )["fit_report"]
        self.assertTrue(browser_fit["all_checks_pass"])
        self.assertTrue(cli_fit["all_checks_pass"])
        self.assertEqual(browser_fit["r01"], cli_fit["r01"])
        self.assertEqual(browser_fit["d_shaft"], cli_fit["d_shaft"])
        self.assertEqual(browser_fit["r01"]["min_base_10x10x3_status"], "PASS")


if __name__ == "__main__":
    unittest.main()
