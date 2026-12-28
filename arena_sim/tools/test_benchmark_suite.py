#!/usr/bin/env python3
"""Unit tests for arena_sim/tools/benchmark_suite.py."""

from __future__ import annotations

import contextlib
import csv
import importlib.util
import io
import json
import subprocess
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from arena_sim.tools import benchmark_suite as bs

_ANALYZE_E04_PATH = Path(__file__).resolve().parents[2] / "tools" / "analyze_e04_v10.py"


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

    def test_exchange_trace_groups_by_seed_and_preserves_legacy_results(self) -> None:
        frame = {"seed": 101, "event": "align_entry", "heading_error_deg": 1.25}
        result = {"seed": 101, "event": "result", "rail_support": "both_rails"}
        traced_lines = "".join(f"EXCH_JSON {json.dumps(row)}\n" for row in (frame, result))
        traced, legacy = bs.parse_multi_seed_sweep_output(
            traced_lines + SAMPLE_OUTPUT_WITH_HOTSPOTS + SAMPLE_LEGACY_OUTPUT
        )
        self.assertEqual(traced.exchange_trace, [frame, result])
        self.assertEqual(len(traced.hotspots), 3)
        self.assertEqual(legacy.exchange_trace, [])
        with self.assertRaisesRegex(ValueError, "without RESULT"):
            bs.parse_multi_seed_sweep_output(SAMPLE_LEGACY_OUTPUT + traced_lines)

    def test_aggregate_exchange_trace_uses_physical_pickup_and_support(self) -> None:
        traced = bs.parse_sweep_output(SAMPLE_OUTPUT_WITH_HOTSPOTS)
        traced.exchange_trace = [
            {"event": "premature_close"},
            {
                "event": "result",
                "rail_support": "one_rail",
                "physical_pickup": False,
                "failure_class": "premature_close",
                "false_park": False,
                "tipped": False,
            },
        ]
        spec = bs.SuiteSpec("fork", "world", "single_plush", (101,), trace_exchange=True)
        report = bs.aggregate_suite(spec, [traced])
        self.assertEqual(report["exch_done"], 1)
        diagnostics = report["exchange_diagnostics"]
        self.assertEqual(diagnostics["physical_pickup"], 0)
        self.assertEqual(diagnostics["by_rail_support"], {"one_rail": {"n": 1, "done": 1, "physical_pickup": 0}})
        self.assertEqual(diagnostics["failed_seeds_by_class"], {"premature_close": [101]})
        self.assertEqual(diagnostics["events"]["premature_close"], 1)
        traced.exchange_trace.pop()
        with self.assertRaisesRegex(ValueError, "Invalid exchange trace result for seed 101"):
            bs.aggregate_suite(spec, [traced])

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
            trace_exchange=True,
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
        self.assertIn("--trace-exchange", cmd)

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

    def test_parse_multi_seed_sweep_output_groups_hotspots_by_seed(self) -> None:
        multi_out = (
            "Godot Engine v4.7.2.stable.official.ed1daf0bf - https://godotengine.org\n"
            "HOTSPOT seed=100 kind=wall t=7.60 lap=0 phase=LAP x=67.10 y=18.20 yaw_deg=-2.0\n"
            "HOTSPOT seed=100 kind=vehicle t=12.40 lap=0 phase=LAP x=62.00 y=13.50 yaw_deg=1.5\n"
            "RESULT seed=100 t=82.0 phase=DONE stop= laps=3 exch=done parked=true park_ov=75% "
            "recoveries=0 longest_still_s=0.0 lv=0 pts=365/390 wc=[0, 0, 0] vc=[463, 0, 0] preset=single_plush\n"
            "HOTSPOT seed=101 kind=wall t=14.10 lap=1 phase=LAP x=85.10 y=40.00 yaw_deg=146.0\n"
            "RESULT seed=101 t=77.2 phase=DONE stop= laps=3 exch=done parked=true park_ov=94% "
            "recoveries=0 longest_still_s=0.0 lv=0 pts=340/390 wc=[12, 0, 0] vc=[5, 0, 0] preset=single_plush\n"
            "RESULT seed=102 t=67.8 phase=DONE stop= laps=3 exch=done parked=true park_ov=100% "
            "recoveries=0 longest_still_s=0.0 lv=0 pts=390/390 wc=[0, 0, 0] vc=[0, 0, 0] preset=single_plush\n"
        )
        eps = bs.parse_multi_seed_sweep_output(multi_out)
        self.assertEqual([ep.seed for ep in eps], [100, 101, 102])
        self.assertEqual(len(eps[0].hotspots), 2)
        self.assertEqual(eps[0].hotspots[0].kind, "wall")
        self.assertEqual(eps[0].hotspots[1].kind, "vehicle")
        self.assertEqual(len(eps[1].hotspots), 1)
        self.assertEqual(eps[1].hotspots[0].zone, "east_hairpin")
        self.assertEqual(len(eps[2].hotspots), 0)
        self.assertEqual(eps[2].total_pts, 390)

        with self.assertRaises(ValueError):
            bs.parse_multi_seed_sweep_output("no result lines\n")

    def test_a_script_error_during_a_sweep_is_not_scored(self) -> None:
        spec = bs.SuiteSpec("probe", "world-ccw-line-sq-adv-align", "single_plush", (101,))
        crash = (
            "SCRIPT ERROR: Invalid call. Nonexistent function 'step' in base 'Nil'.\n"
            "          at: _physics_process (res://scripts/main.gd:120)\n"
        )

        def finished(stdout: str, stderr: str, code: int = 0) -> subprocess.CompletedProcess[str]:
            return subprocess.CompletedProcess(["godot"], code, stdout, stderr)

        with mock.patch.object(bs.subprocess, "run", return_value=finished(SAMPLE_OUTPUT_WITH_HOTSPOTS, "")):
            self.assertEqual([ep.seed for ep in bs._run_godot_seed_batch("godot", spec, (101,), 5.0)], [101])
        # The episode still printed a RESULT line and exited 0, but part of it never ran.
        with mock.patch.object(bs.subprocess, "run", return_value=finished(SAMPLE_OUTPUT_WITH_HOTSPOTS, crash)):
            with self.assertRaisesRegex(RuntimeError, r"seeds=101 hit a script error(.|\n)*main\.gd:120"):
                bs._run_godot_seed_batch("godot", spec, (101,), 5.0)
        with mock.patch.object(bs.subprocess, "run", return_value=finished("", "boom", 1)):
            with self.assertRaisesRegex(RuntimeError, r"failed \(rc=1\):\nboom"):
                bs._run_godot_seed_batch("godot", spec, (101,), 5.0)
        with mock.patch.object(bs.subprocess, "run", return_value=finished("", crash)):
            with self.assertRaisesRegex(RuntimeError, "E04 DOE for .* hit a script error"):
                bs._run_e04_concept_godot("godot", bs.build_default_e04_concepts()[0], 5.0)

    def test_build_multi_seed_sweep_cmd_and_partitioning(self) -> None:
        spec = bs.SuiteSpec("s", "world-ccw-line-sq-adv-align", "single_plush", (100, 101, 102, 103, 104))
        cmd_one = bs.build_multi_seed_sweep_cmd("/usr/bin/godot", spec, (100,))
        self.assertIn("--seed=100", cmd_one)
        self.assertFalse(any(tok.startswith("--seeds=") for tok in cmd_one))

        cmd_many = bs.build_multi_seed_sweep_cmd("/usr/bin/godot", spec, (100, 101, 102))
        self.assertIn("--seeds=100,101,102", cmd_many)
        self.assertFalse(any(tok.startswith("--seed=") for tok in cmd_many))

        chunks = bs._partition_seeds((100, 101, 102, 103, 104), 4)
        self.assertEqual(chunks, [(100, 101), (102,), (103,), (104,)])

    def test_e04_doe_csv_formatting_and_analyze_e04_v10_validation(self) -> None:
        concepts = bs.build_default_e04_concepts(tire_mass_g=78.0, tire_ground_mu=0.65)
        self.assertTrue(any(c.pit_fixture_enabled for c in concepts), "Includes 14 mm Pit Rails concept")
        self.assertTrue(any(not c.pit_fixture_enabled for c in concepts), "Includes 0 mm Bare Floor concept")

        cmd_rails = bs.build_e04_doe_cmd("/usr/bin/godot", concepts[0])
        self.assertIn("--e04-doe", cmd_rails)
        self.assertIn("--e04-pit-fixture=true", cmd_rails)
        self.assertIn("--mechanism=fork_and_54mm_gate", cmd_rails)

        def fake_concept_runner(c_spec: bs.E04ConceptSpec) -> list[bs.E04TrialResult]:
            lines: list[str] = []
            for cell, lat_mm, lon_mm, yaw_deg, reps in bs.E04_DOE_CELLS:
                for rep in reps:
                    ok = "true" if c_spec.pit_fixture_enabled else "false"
                    lines.append(
                        f"E04_RESULT concept={c_spec.concept} cell={cell} lat_mm={lat_mm:.1f} "
                        f"lon_mm={lon_mm:.1f} yaw_deg={yaw_deg:.1f} repeat={rep} "
                        f"acquired={ok} retained={ok} released={ok} bailout_clean=true cycle_time_s=4.20"
                    )
            return bs.parse_e04_output("\n".join(lines), c_spec)

        report = bs.run_e04_doe(concepts=concepts[:2], workers=2, concept_runner=fake_concept_runner)
        self.assertEqual(len(report["trials"]), 100)
        self.assertTrue(report["concepts"][0]["e04_pass"])
        self.assertFalse(report["concepts"][1]["e04_pass"])

        csv_text = report["csv"]
        rows = list(csv.DictReader(io.StringIO(csv_text)))
        self.assertEqual(len(rows), 100)
        for req_col in (
            "concept",
            "cell",
            "lateral_offset_mm",
            "longitudinal_offset_mm",
            "approach_yaw_deg",
            "acquired",
            "retained_after_shake",
            "released_in_box",
        ):
            self.assertIn(req_col, rows[0])

        # Validate directly against read-only tools/analyze_e04_v10.py
        spec_mod = importlib.util.spec_from_file_location("analyze_e04_v10", str(_ANALYZE_E04_PATH))
        assert spec_mod is not None and spec_mod.loader is not None
        analyze_mod = importlib.util.module_from_spec(spec_mod)
        spec_mod.loader.exec_module(analyze_mod)

        with tempfile.TemporaryDirectory() as td:
            csv_path = Path(td) / "e04.csv"
            bs.write_text_atomic(csv_path, csv_text)
            with contextlib.redirect_stdout(io.StringIO()):
                analyzed = analyze_mod.main(str(csv_path))

        rails_key = concepts[0].concept
        bare_key = concepts[1].concept
        self.assertEqual(analyzed[rails_key]["runs"], 50)
        self.assertEqual(len(analyzed[rails_key]["per_cell"]), 10)
        self.assertTrue(analyzed[rails_key]["e04_pass"])
        self.assertEqual(analyzed[bare_key]["runs"], 50)
        self.assertFalse(analyzed[bare_key]["e04_pass"])

        md = bs.format_e04_markdown(report)
        self.assertIn("Virtual E04 50-Run Tire-Handling DOE Summary", md)
        self.assertIn("14 mm Rails", md)
        self.assertIn("0 mm Bare Floor", md)

    def test_pin_cores_partitioning_and_taskset_wrapping(self) -> None:
        self.assertEqual(bs.parse_cpu_spec("0-3,8,10-11"), [0, 1, 2, 3, 8, 10, 11])
        self.assertEqual(bs.format_cpu_list([0, 1, 2, 3, 8, 10, 11]), "0-3,8,10-11")
        self.assertEqual(bs.resolve_worker_core_slices(4, "off", list(range(16))), [])
        self.assertEqual(bs.resolve_worker_core_slices(1, "auto", list(range(16))), [])
        slices_4 = bs.resolve_worker_core_slices(4, "auto", list(range(16)))
        self.assertEqual(slices_4, [(0, 1, 2, 3), (4, 5, 6, 7), (8, 9, 10, 11), (12, 13, 14, 15)])
        slices_explicit = bs.resolve_worker_core_slices(2, "0,2,4,6")
        self.assertEqual(slices_explicit, [(0, 2), (4, 6)])
        wrapped = bs.wrap_cmd_with_core_affinity(["/usr/bin/godot", "--headless"], (4, 5, 6, 7), taskset_bin="/usr/bin/taskset")
        self.assertEqual(wrapped, ["/usr/bin/taskset", "-c", "4-7", "/usr/bin/godot", "--headless"])
        unwrapped = bs.wrap_cmd_with_core_affinity(["/usr/bin/godot", "--headless"], (4, 5), taskset_bin="")
        self.assertEqual(unwrapped, ["/usr/bin/godot", "--headless"])
        parsed_args = bs.build_arg_parser().parse_args(["--pin-cores=auto"])
        self.assertEqual(parsed_args.pin_cores, "auto")
        default_args = bs.build_arg_parser().parse_args([])
        self.assertEqual(default_args.pin_cores, "single")
        self.assertEqual(bs.resolve_worker_core_slices(1, "single", list(range(16))), [(0,)])
        self.assertEqual(bs.resolve_worker_core_slices(4, "single", list(range(16))), [(0,), (1,), (2,), (3,)])
        self.assertEqual(bs.resolve_worker_core_slices(4, "1-per-worker", list(range(16))), [(0,), (1,), (2,), (3,)])
        self.assertEqual(bs.resolve_worker_core_slices(3, "single:2,4,6,8"), [(2,), (4,), (6,)])
        self.assertEqual(bs.resolve_worker_core_slices(4, "single", [0, 1]), [(0,), (1,)])
        wrapped_single = bs.wrap_cmd_with_core_affinity(["/usr/bin/godot", "--headless"], (3,), taskset_bin="/usr/bin/taskset")
        self.assertEqual(wrapped_single, ["/usr/bin/taskset", "-c", "3", "/usr/bin/godot", "--headless"])

    def test_wave3_cli_flags_and_cmd_propagation(self) -> None:
        parser = bs.build_arg_parser()
        args = parser.parse_args([
            "--world", "world-ccw-line-sq-enf-align",
            "--mode", "sensed_recovery",
            "--pit-fixture=false",
            "--tire-mass-g", "95",
            "--tire-mu", "0.45",
            "--g02-tol", "1.0",
            "--quadrant", "sixteen_from_wall",
            "--tag-mount", "west_wall",
            "--realistic-i2c-tof",
            "--reflectance-scuff",
            "--sensed-rl",
            "--start-trigger", "flag_lower",
            "--pico2-loop",
            "--pocket-sensor",
        ])
        self.assertEqual(args.pit_fixture, "false")
        self.assertAlmostEqual(args.tire_mass_g, 95.0, places=3)
        self.assertAlmostEqual(args.tire_mu, 0.45, places=3)
        self.assertAlmostEqual(args.g02_tol, 1.0, places=3)
        self.assertEqual(args.quadrant, "sixteen_from_wall")
        self.assertEqual(args.tag_mount, "west_wall")
        self.assertTrue(args.realistic_i2c_tof)
        self.assertTrue(args.reflectance_scuff)
        self.assertTrue(args.sensed_rl)
        self.assertEqual(args.start_trigger, "flag_lower")
        self.assertTrue(args.pico2_loop)
        self.assertTrue(args.pocket_sensor)

        spec = bs.SuiteSpec(
            label="wave3_parity",
            world_id="world-ccw-line-sq-enf-align",
            obstacle_preset="single_plush",
            seeds=(100, 101),
            mode="sensed_recovery",
            pit_fixture_enabled=False,
            tire_mass_g=95.0,
            tire_ground_mu=0.45,
            g02_tolerance_in=1.0,
            quadrant_reading_mode="sixteen_from_wall",
            apriltag_mount_variant="west_wall",
            realistic_i2c_tof=True,
            reflectance_scuff=True,
            sensed_rl=True,
            start_trigger_mode="flag_lower",
            pico2_loop=True,
            pocket_sensor=True,
        )
        cmd = bs.build_multi_seed_sweep_cmd("/usr/bin/godot", spec, (100, 101))
        self.assertIn("--pit-fixture=false", cmd)
        self.assertIn("--tire-mass-g=95.000", cmd)
        self.assertIn("--tire-mu=0.450", cmd)
        self.assertIn("--g02-tol=1.000", cmd)
        self.assertIn("--quadrant=sixteen_from_wall", cmd)
        self.assertIn("--tag-mount=west_wall", cmd)
        self.assertIn("--realistic-i2c-tof=true", cmd)
        self.assertIn("--reflectance-scuff=true", cmd)
        self.assertIn("--sensed-rl=true", cmd)
        self.assertIn("--start-trigger=flag_lower", cmd)
        self.assertIn("--pico2-loop=true", cmd)
        self.assertIn("--pocket-sensor=true", cmd)

    def test_wave0_multiseed_subviewport_isolation_and_worker_equivalence(self) -> None:
        sweep_src = (Path(__file__).resolve().parent / "live_mission_sweep.gd").read_text(encoding="utf-8")
        self.assertIn("_sweep_viewport.own_world_3d = true", sweep_src)
        self.assertIn("UPDATE_DISABLED", sweep_src)
        # Ensure _need_apply_seed transition does not return early skipping tick 1
        marker = "if not _apply_sweep_config(_seed):"
        idx = sweep_src.index(marker)
        block = sweep_src[idx : idx + 120]
        self.assertEqual(block.count("return false"), 1, "Only failure exit should return early in _need_apply_seed")

        # Across workers=1, 4, 16 on 4 seeds, batching partitions cover the exact same seed set
        spec = bs.SuiteSpec(label="w0", world_id="world-ccw-line-sq-adv-align", obstacle_preset="single_plush", seeds=(100, 101, 102, 103))
        seen_cmds: dict[int, list[int]] = {}
        for workers in (1, 4, 16):
            chunks = bs._partition_seeds(spec.seeds, 1 if workers == 1 else min(workers, len(spec.seeds)))
            flat = [s for ch in chunks for s in ch]
            seen_cmds[workers] = sorted(flat)
            self.assertEqual(len(flat), len(spec.seeds))
        self.assertEqual(seen_cmds[1], seen_cmds[4])
        self.assertEqual(seen_cmds[4], seen_cmds[16])


if __name__ == "__main__":
    unittest.main()
