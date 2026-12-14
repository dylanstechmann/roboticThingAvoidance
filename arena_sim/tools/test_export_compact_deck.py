#!/usr/bin/env python3
"""Unit and geometry verification tests for arena_sim/tools/export_compact_deck.py."""
from __future__ import annotations

import json
import pathlib
import struct
import tempfile
import unittest

from arena_sim.tools import export_compact_deck as ecd


class ExportCompactDeckTests(unittest.TestCase):
    def test_default_round_8_5in_bundle_is_watertight_and_passes_all_checks(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            out_dir = pathlib.Path(td) / "deck_out"
            res = ecd.export_bundle(out_dir)

            self.assertTrue(res["all_checks_pass"])
            mv = res["mesh_verification"]
            self.assertTrue(mv["watertight_manifold"])
            self.assertEqual(mv["unpaired_half_edges"], 0)
            self.assertEqual(mv["non_manifold_half_edges"], 0)
            self.assertGreater(mv["triangle_count"], 400)
            self.assertGreater(mv["volume_mm3"], 100000.0)

            # Bounding box fits strictly inside 8.5 in (215.9 mm) diameter and 5.0 mm thickness
            bb = mv["bbox_mm"]
            self.assertLessEqual(bb["x_max_mm"] - bb["x_min_mm"], 216.0)
            self.assertLessEqual(bb["y_max_mm"] - bb["y_min_mm"], 216.0)
            self.assertAlmostEqual(bb["z_min_mm"], 0.0, places=3)
            self.assertAlmostEqual(bb["z_max_mm"], 5.0, places=3)

            # Binary STL file size matches exact 84 + 50 * N specification
            stl_bytes = pathlib.Path(res["stl"]).read_bytes()
            tri_cnt = struct.unpack("<I", stl_bytes[80:84])[0]
            self.assertEqual(tri_cnt, mv["triangle_count"])
            self.assertEqual(len(stl_bytes), 84 + 50 * tri_cnt)

            # True-scale 1:1 SVG contains mm dimensions, 100.0 mm check bar, and unmeasured disclaimer
            svg_txt = pathlib.Path(res["svg"]).read_text(encoding="utf-8")
            self.assertIn('calibration_bar_100mm', svg_txt)
            self.assertIn('x1="-50.000"', svg_txt)
            self.assertIn('x2="50.000"', svg_txt)
            self.assertIn("100.0 mm SCALE CHECK BAR", svg_txt)
            self.assertIn("SYNTHETIC / UNMEASURED TEMPLATE", svg_txt)

            # ASCII R12 DXF contains OUTLINE and HOLES layers with EOF
            dxf_txt = pathlib.Path(res["dxf"]).read_text(encoding="utf-8")
            self.assertIn("OUTLINE", dxf_txt)
            self.assertIn("HOLES", dxf_txt)
            self.assertIn("POLYLINE", dxf_txt)
            self.assertIn("CIRCLE", dxf_txt)
            self.assertTrue(dxf_txt.strip().endswith("EOF"))

            # Fit report matches shaft-down stack-up (28.6 mm top, 6.91 mm riser, 19.8 mm motor gap) + R01 / D-shaft parity
            fit = json.loads(pathlib.Path(res["fit_report"]).read_text(encoding="utf-8"))
            self.assertEqual(fit["schema"], "arena-sim/compact-deck-fit/1")
            self.assertAlmostEqual(fit["deck"]["top_above_floor_mm"], 28.6, places=2)
            self.assertAlmostEqual(fit["stack"]["caster_riser_mm"], 6.91, places=2)
            self.assertAlmostEqual(fit["lateral"]["motor_gap_mm"], 19.8, places=2)
            self.assertTrue(fit["r01"]["max_start_cube_12in_pass"])
            self.assertEqual(fit["r01"]["min_base_10x10x3_status"], "QA01_COMPACT_STUDY")
            self.assertTrue(fit["d_shaft"]["motor_hub_conflict"])
            self.assertIn("16 mm", fit["d_shaft"]["d_shaft_conflict_note"])
            self.assertIn("22 mm", fit["d_shaft"]["d_shaft_conflict_note"])
            self.assertTrue(any(c["id"] == "r01-max-start-cube-12in" and c["pass"] for c in fit["checks"]))
            self.assertTrue(fit["all_checks_pass"])

            # Checklist references E02/E03, fit_motor.py, riser STL, wiring SVG, R01 & D-shaft
            chk_txt = pathlib.Path(res["checklist"]).read_text(encoding="utf-8")
            self.assertIn("fit_motor.py", chk_txt)
            self.assertIn("100.0 mm", chk_txt)
            self.assertIn("rear_caster_riser.stl", chk_txt)
            self.assertIn("pico2_wiring_pinout.svg", chk_txt)
            self.assertIn("R01", chk_txt)
            self.assertIn("16.0 mm", chk_txt)

            # Wave 55: Watertight rear caster riser STL (6.91 mm) & scoop mount bracket STL (5.0 mm)
            rmv = res["riser_mesh_verification"]
            self.assertTrue(rmv["watertight_manifold"])
            self.assertEqual(rmv["unpaired_half_edges"], 0)
            self.assertEqual(rmv["non_manifold_half_edges"], 0)
            self.assertAlmostEqual(rmv["bbox_mm"]["z_max_mm"], 6.91, places=2)
            r_bytes = pathlib.Path(res["riser_stl"]).read_bytes()
            self.assertEqual(len(r_bytes), 84 + 50 * rmv["triangle_count"])

            bmv = res["bracket_mesh_verification"]
            self.assertTrue(bmv["watertight_manifold"])
            self.assertEqual(bmv["unpaired_half_edges"], 0)
            self.assertEqual(bmv["non_manifold_half_edges"], 0)
            self.assertAlmostEqual(bmv["bbox_mm"]["z_max_mm"], 5.0, places=3)
            b_bytes = pathlib.Path(res["bracket_stl"]).read_bytes()
            self.assertEqual(len(b_bytes), 84 + 50 * bmv["triangle_count"])

            # Wave 55: Provisional Pico 2 (RP2350) wiring schematic SVG matches firmware/pico2/config.py pins
            w_svg = pathlib.Path(res["wiring_svg"]).read_text(encoding="utf-8")
            self.assertIn("<svg ", w_svg)
            self.assertIn("PROVISIONAL / UNVALIDATED", w_svg)
            self.assertIn("5V -&gt; 3.3V", w_svg.replace("->", "-&gt;"))
            for gp in ("GP4", "GP5", "GP6", "GP7", "GP8", "GP9", "GP10", "GP11", "GP12", "GP13", "GP14", "GP15", "GP16", "GP17", "GP26", "GP27", "GP28"):
                self.assertIn(gp, w_svg)

    def test_motor_gap_fail_on_190mm_and_square_10in_watertight(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            cfg_path = pathlib.Path(td) / "sq190.json"
            cfg_path.write_text(
                json.dumps({
                    "schema": "robot-config/1",
                    "chassis_id": "square_10in",
                    "motor_id": "pololu_4754_70to1",
                    "wheel_id": "80mm_rubber",
                    "mechanism_id": "fork_and_54mm_gate",
                    "track_mm": 190.0,
                }),
                encoding="utf-8",
            )
            out_dir = pathlib.Path(td) / "out_sq"
            res = ecd.export_bundle(out_dir, config_path=cfg_path)
            self.assertTrue(res["mesh_verification"]["watertight_manifold"])
            self.assertFalse(res["all_checks_pass"])
            fit = json.loads(pathlib.Path(res["fit_report"]).read_text(encoding="utf-8"))
            gap_chk = [c for c in fit["checks"] if c["id"] == "motor-body-gap"][0]
            self.assertAlmostEqual(gap_chk["value_mm"], 7.8, places=2)
            self.assertFalse(gap_chk["pass"])
            self.assertEqual(fit["r01"]["min_base_10x10x3_status"], "PASS")
            self.assertTrue(fit["r01"]["max_start_cube_12in_pass"])
            self.assertTrue(fit["d_shaft"]["motor_hub_conflict"])

    def test_square_10in_bare_floor_preset_passes_r01_and_watertight_stls(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            out_dir = pathlib.Path(td) / "out_sq_bf"
            res = ecd.export_bundle(out_dir, preset="square_10in_bare_floor")
            self.assertTrue(res["all_checks_pass"])
            self.assertTrue(res["mesh_verification"]["watertight_manifold"])
            self.assertTrue(res["riser_mesh_verification"]["watertight_manifold"])
            self.assertTrue(res["bracket_mesh_verification"]["watertight_manifold"])
            fit = json.loads(pathlib.Path(res["fit_report"]).read_text(encoding="utf-8"))
            self.assertEqual(fit["chassis_id"], "square_10in")
            self.assertEqual(fit["mechanism_id"], "bore_mandrel_fork")
            self.assertEqual(fit["r01"]["min_base_10x10x3_status"], "PASS")
            self.assertTrue(fit["r01"]["max_start_cube_12in_pass"])
            self.assertAlmostEqual(fit["r01"]["start_cube_length_in"], 11.59, places=2)
            self.assertAlmostEqual(fit["lateral"]["motor_gap_mm"], 19.8, places=2)
            chk_txt = pathlib.Path(res["checklist"]).read_text(encoding="utf-8")
            self.assertIn("PASS", chk_txt)
            self.assertIn("12.0 x 12.0 x 12.0 in", chk_txt)


if __name__ == "__main__":
    unittest.main()
