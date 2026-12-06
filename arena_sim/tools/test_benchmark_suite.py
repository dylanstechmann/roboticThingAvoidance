#!/usr/bin/env python3
"""Unit tests for arena_sim/tools/benchmark_suite.py."""

from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from arena_sim.tools import benchmark_suite as bs


SAMPLE_OUTPUT_WITH_HOTSPOTS = """Godot Engine v4.7.2.stable.official.ed1daf0bf - https://godotengine.org
HOTSPOT seed=101 kind=wall t=7.60 lap=0 phase=LAP x=67.10 y=18.20 yaw_deg=-2.0
HOTSPOT seed=101 kind=wall t=12.80 lap=0 phase=LAP x=85.10 y=40.00 yaw_deg=146.0
HOTSPOT seed=101 kind=vehicle t=15.00 lap=0 phase=LAP x=62.00 y=13.50 yaw_deg=1.5
RESULT seed=101 t=77.2 phase=DONE stop= laps=3 exch=done parked=true park_ov=94% recoveries=0 longest_still_s=0.0 lv=0 pts=340/390 wc=[12, 0, 0] vc=[5, 0, 0] preset=single_plush
"""

SAMPLE_LEGACY_OUTPUT = (
    "RESULT seed=102 t=67.8 phase=DONE stop= laps=3 exch=done parked=true "
    "recoveries=0 longest_still_s=0.0 lv=0 pts=390/390 wc=[0, 0, 0] vc=[0, 0, 0] preset=single_plush\n"
)


class BenchmarkSuiteTests(unittest.TestCase):
    def test_parse_seeds_ranges_lists_dedup_and_validation(self) -> None:
        self.assertEqual(bs.parse_seeds("100-103"), [100, 101, 102, 103])
        self.assertEqual(bs.parse_seeds("100, 102, 100, 104-105"), [100, 102, 104, 105])
        for bad in ["", "105-100", "abc", "100,,101", "-5", "100-101-102"]:
            with self.assertRaises(ValueError, msg=f"Should reject {bad!r}"):
                bs.parse_seeds(bad)

    def test_classify_arena_zone_covers_all_field_regions(self) -> None:
        self.assertEqual(bs.classify_arena_zone(7.0, 9.0, "PARK"), "pit_lane_boxes")
        self.assertEqual(bs.classify_arena_zone(28.0, 9.0, "TO_PIT"), "west_channel_doorways")
        self.assertEqual(bs.classify_arena_zone(40.0, 20.0, "LAP"), "west_hairpin")
        self.assertEqual(bs.classify_arena_zone(85.0, 40.0, "LAP"), "east_hairpin")
        self.assertEqual(bs.classify_arena_zone(60.0, 7.2, "LAP"), "low_straight_south_wall")
        self.assertEqual(bs.classify_arena_zone(67.0, 18.2, "LAP"), "low_straight_center_divider")
        self.assertEqual(bs.classify_arena_zone(62.0, 13.0, "LAP"), "low_straight_mid")
        self.assertEqual(bs.classify_arena_zone(71.0, 41.6, "LAP"), "high_straight_north_wall")
        self.assertEqual(bs.classify_arena_zone(58.0, 29.8, "LAP"), "high_straight_center_divider")
        self.assertEqual(bs.classify_arena_zone(58.0, 35.0, "LAP"), "high_straight_mid")

    def test_parse_sweep_output_modern_and_legacy_formats(self) -> None:
        ep = bs.parse_sweep_output(SAMPLE_OUTPUT_WITH_HOTSPOTS)
        self.assertEqual(ep.seed, 101)
        self.assertAlmostEqual(ep.sim_time_s, 77.2, places=3)
        self.assertEqual(ep.phase, "DONE")
        self.assertTrue(ep.parked)
        self.assertEqual(ep.park_overlap_pct, 94)
        self.assertEqual(ep.total_pts, 340)
        self.assertEqual(ep.wall_contacts, [12, 0, 0])
        self.assertEqual(ep.vehicle_contacts, [5, 0, 0])
        self.assertEqual(len(ep.hotspots), 3)
        self.assertEqual(ep.hotspots[0].zone, "low_straight_center_divider")
        self.assertEqual(ep.hotspots[1].zone, "east_hairpin")

        ep_legacy = bs.parse_sweep_output(SAMPLE_LEGACY_OUTPUT)
        self.assertEqual(ep_legacy.seed, 102)
        self.assertEqual(ep_legacy.park_overlap_pct, 0)
        self.assertEqual(ep_legacy.total_pts, 390)

        # Multi-word exchange_result ("bailed out") & multi-word stop_reason ("human contact")
        multi_word_out = (
            "RESULT seed=100 t=84.8 phase=STOPPED stop=human contact laps=3 exch=bailed out "
            "parked=true park_ov=82% recoveries=0 longest_still_s=6.0 lv=0 pts=300/390 "
            "wc=[0, 0, 65] vc=[80, 30, 25] preset=single_plush\n"
        )
        ep_mw = bs.parse_sweep_output(multi_word_out)
        self.assertEqual(ep_mw.stop_reason, "human contact")
        self.assertEqual(ep_mw.exchange_result, "bailed out")
        self.assertEqual(ep_mw.park_overlap_pct, 82)
        self.assertEqual(ep_mw.total_pts, 300)

        with self.assertRaises(ValueError):
            bs.parse_sweep_output("no result here\n")

    def test_build_sweep_cmd_and_presets(self) -> None:
        spec = bs.SuiteSpec(
            label="custom",
            world_id="world-cw-line-sq-adv-align",
            obstacle_preset="single_plush",
            seeds=(100, 101),
            mode="classical",
            chassis_id="round_10in",
            mechanism_id="compliant_roller_scoop",
            motor_id="high_speed_50to1",
            wheel_id="80mm_rubber",
            sensor_suite_id="tof_9ray_wide_plus_cam",
            track_mm=202.0,
            divider_variant="v3_1x2_on_edge_actual",
            wall_thickness_in=0.75,
            noise_profile="bench_conservative",
            trace_contacts=True,
        )
        cmd = bs.build_sweep_cmd("/usr/bin/godot", spec, 101)
        self.assertIn("--seed=101", cmd)
        self.assertIn("--world=world-cw-line-sq-adv-align", cmd)
        self.assertIn("--track-mm=202.000", cmd)
        self.assertIn("--divider=v3_1x2_on_edge_actual", cmd)
        self.assertIn("--wall-in=0.750", cmd)
        self.assertIn("--noise-profile=bench_conservative", cmd)
        self.assertIn("--sensor-suite=tof_9ray_wide_plus_cam", cmd)
        self.assertIn("--trace-contacts", cmd)

        self.assertEqual(len(bs.build_preset_suites("quick")), 2)
        self.assertEqual(len(bs.build_preset_suites("core")), 5)
        self.assertEqual(len(bs.build_preset_suites("all8")), 8)
        showcase = bs.build_preset_suites("showcase")
        self.assertEqual(len(showcase), 5)
        self.assertEqual([s.label for s in showcase], ["demo_rl_cem", "demo_sensed", "demo_cw", "demo_round_scoop", "demo_4pack"])
        self.assertEqual(showcase[3].chassis_id, "round_10in")
        self.assertEqual(showcase[3].track_mm, 202.0)
        noise_audit = bs.build_preset_suites("noise_audit")
        self.assertEqual(len(noise_audit), 4)
        self.assertEqual([s.noise_profile for s in noise_audit], ["nominal", "bench_conservative", "harsh_floor", "bench_conservative"])
        compact_audit = bs.build_preset_suites("compact_audit")
        self.assertEqual(len(compact_audit), 7)
        self.assertTrue(all(s.chassis_id == "round_8_5in" and s.track_mm == 202.0 for s in compact_audit))
        with self.assertRaises(ValueError):
            bs.build_preset_suites("nonexistent")

    def test_run_suites_parallel_aggregation_crn_compare_and_atomic_json(self) -> None:
        spec = bs.SuiteSpec("ccw_cls", "world-ccw-line-sq-adv-align", "single_plush", (100, 101, 102), "classical", trace_contacts=True)

        def fake_base(_spec: bs.SuiteSpec, seed: int) -> bs.EpisodeResult:
            scores = {100: 365, 101: 270, 102: 390}
            wcs = {100: [0, 0, 0], 101: [10, 5, 5], 102: [0, 0, 0]}
            return bs.EpisodeResult(
                seed=seed,
                sim_time_s=70.0 + seed - 100,
                phase="DONE",
                stop_reason="",
                laps=3,
                exchange_result="done",
                parked=True,
                park_overlap_pct=96,
                recoveries=0,
                longest_still_s=0.0,
                line_violations=0,
                total_pts=scores[seed],
                wall_contacts=wcs[seed],
                vehicle_contacts=[0, 0, 0],
                obstacle_preset="single_plush",
                hotspots=[bs.HotspotEvent(seed, "wall", 7.0, 0, "LAP", 67.0, 18.2, -3.0, "low_straight_center_divider")]
                if seed == 101
                else [],
            )

        def fake_cand(_spec: bs.SuiteSpec, seed: int) -> bs.EpisodeResult:
            ep = fake_base(_spec, seed)
            if seed == 101:
                ep.total_pts = 340
                ep.wall_contacts = [0, 0, 0]
            return ep

        base_rep = bs.run_suites([spec], workers=2, episode_runner=fake_base)
        cand_rep = bs.run_suites([spec], workers=3, episode_runner=fake_cand)
        self.assertIn("not a physically measured", base_rep["provenance"]["project_framing"].lower())
        self.assertEqual(base_rep["suites"][0]["done"], 3)
        self.assertEqual(base_rep["suites"][0]["zero_wall_contacts"], 2)
        self.assertEqual(cand_rep["suites"][0]["zero_wall_contacts"], 3)
        self.assertEqual(base_rep["suites"][0]["top_wall_hotspots"][0]["zone_phase"], "low_straight_center_divider (LAP)")

        crn = bs.compare_reports(base_rep, cand_rep)
        self.assertEqual(len(crn), 1)
        self.assertEqual(crn[0]["paired_seeds"], 3)
        self.assertEqual(crn[0]["wins"], 1)
        self.assertEqual(crn[0]["ties"], 2)
        self.assertEqual(crn[0]["losses"], 0)
        self.assertEqual(crn[0]["wc0_delta"], 1)
        self.assertAlmostEqual(crn[0]["mean_delta"], 70.0 / 3.0, places=1)

        md = bs.format_markdown_report(cand_rep, crn_rows=crn)
        self.assertIn("Synthetic 120 Hz Jolt Benchmark Summary", md)
        self.assertIn("Paired CRN Comparison vs Baseline", md)
        self.assertIn("+23.3", md)

        with tempfile.TemporaryDirectory() as td:
            out_p = Path(td) / "report.json"
            bs.write_json_atomic(out_p, cand_rep)
            loaded = json.loads(out_p.read_text(encoding="utf-8"))
            self.assertEqual(loaded["provenance"]["schema"], "arena-sim/benchmark-report/1")
            self.assertEqual(len(loaded["suites"][0]["episodes"]), 3)

            csv_p = Path(td) / "sub" / "report.csv"
            bs.write_csv_atomic(csv_p, cand_rep)
            csv_lines = csv_p.read_text(encoding="utf-8").strip().splitlines()
            self.assertEqual(len(csv_lines), 4)
            self.assertTrue(csv_lines[0].startswith("suite,seed,world_id,obstacle_preset,controller_mode,"))
            self.assertTrue(csv_lines[1].endswith(",synthetic_120hz_jolt_not_hardware"))
            self.assertIn(",365,96,done,", csv_lines[1])

            md_p = Path(td) / "sub" / "cand.md"
            bs.write_text_atomic(md_p, bs.format_markdown_report(cand_rep, crn_rows=crn))
            md_txt = md_p.read_text(encoding="utf-8")
            self.assertIn("Synthetic 120 Hz Jolt Benchmark Summary", md_txt)
            self.assertIn("Paired CRN Comparison vs Baseline", md_txt)


if __name__ == "__main__":
    unittest.main()
