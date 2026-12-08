class_name MainBatchCem
extends RefCounted

## Browser Batch Sweep / Paired-CRN Duel, in-browser 120 Hz Jolt seed
## verification queue seam, and Browser CEM trainer orchestration.

const BATCH_SWEEP_MAX_SEEDS: int = 25
const BATCH_SWEEP_DT_S: float = 0.05
const BATCH_SWEEP_TICKS_PER_FRAME: int = 120
const BATCH_SWEEP_MAX_TICKS_PER_SEED: int = 3700
const CEM_TRAIN_TICKS_PER_FRAME: int = 120
const MAX_CEM_SNAPSHOTS: int = 8

var cem_trainer: BrowserCemTrainer = BrowserCemTrainer.new()
var cem_snapshots: Array[Dictionary] = []
var selected_cem_snapshot_id: String = ""

var batch_active: bool = false
var _batch_seeds: Array[int] = []
var _batch_index: int = 0
var _batch_label: String = ""
var _batch_noise_profile: String = "nominal"
var _batch_world_id: String = ""
var _batch_divider_variant: String = "cad_1x1"
var _batch_wall_thickness_in: float = 1.0
var _batch_obstacle_preset: String = "single_plush"
var _batch_controller_mode: String = "classical"
var _batch_chassis_id: String = "square_10in"
var _batch_track_mm: float = 190.0
var _batch_cfg_snapshot: RobotConfig = null
var _batch_worker_mc: MissionController = null
var _batch_worker_t: float = 0.0
var _batch_worker_ticks: int = 0
var _batch_prev_wc_sum: int = 0
var _batch_prev_vc_sum: int = 0
var _batch_results: Array[Dictionary] = []
var _batch_contact_points: Array[Dictionary] = []
var _batch_is_duel: bool = false
var _batch_ctrl_b: String = ""
var _batch_duel_source_policy_id: String = ""
var _batch_duel_source_policy_id_a: String = ""
var _batch_duel_policy_json_a: String = ""
var _batch_duel_policy_json_b: String = ""
var _batch_side_b: bool = false
var _batch_results_b: Array[Dictionary] = []

# Item 4 seam: In-browser 120 Hz Jolt seed verification queue state
var jolt_verify_active: bool = false
var _jolt_verify_queue: Array[int] = []
var _jolt_verify_results: Dictionary = {}


func step_active_budgets(main: Node) -> void:
	if batch_active:
		step_batch_sweep_budget(main, BATCH_SWEEP_TICKS_PER_FRAME)
	if cem_trainer != null and cem_trainer.is_active():
		step_browser_cem_budget(main, CEM_TRAIN_TICKS_PER_FRAME)


func start_batch_sweep(
	main: Node,
	seeds_raw: Variant = null,
	noise_profile_id: String = "",
	label: String = ""
) -> Dictionary:
	var catalog = main._catalog
	var world = main._world
	var robot_cfg = main._robot_cfg
	if catalog == null or world == null or robot_cfg == null:
		return {"ok": false, "error": "Simulator not initialized yet"}

	var parsed_seeds := _parse_seed_list(seeds_raw, [100, 101, 102, 103, 104])
	var prof := str(main._hardware_noise_profile)
	if not noise_profile_id.strip_edges().is_empty():
		prof = HardwareNoiseProfile.normalize_profile_id(noise_profile_id)

	_batch_seeds = parsed_seeds
	_batch_index = 0
	_batch_noise_profile = prof
	_batch_label = label.strip_edges() if not label.strip_edges().is_empty() else ("%d-Seed %s" % [parsed_seeds.size(), prof])
	_batch_world_id = world.world_id
	_batch_divider_variant = world.divider_variant
	_batch_wall_thickness_in = world.wall_thickness_in
	_batch_obstacle_preset = world.obstacle_preset
	_batch_controller_mode = "classical" if str(main._controller_mode) == "manual_teleop" else str(main._controller_mode)
	_batch_chassis_id = robot_cfg.chassis_id
	_batch_track_mm = robot_cfg.track_mm
	_batch_cfg_snapshot = robot_cfg.clone()
	_batch_results.clear()
	_batch_results_b.clear()
	_batch_contact_points.clear()
	_jolt_verify_results.clear()
	_batch_is_duel = false
	_batch_ctrl_b = ""
	_batch_duel_source_policy_id = ""
	_batch_duel_source_policy_id_a = ""
	_batch_duel_policy_json_a = ""
	_batch_duel_policy_json_b = ""
	_batch_side_b = false
	_batch_worker_mc = null
	batch_active = true
	prepare_next_batch_seed(main)
	main._hud_dirty = true
	if main.hud != null:
		main.hud.refresh_from_diagnostics(main.get_diagnostics())
	main._push_js_bridge_state()
	return {"ok": true, "state": get_batch_sweep_state()}


func start_batch_duel(
	main: Node,
	ctrl_a: String = "",
	ctrl_b: String = "rl_compact_8_5_policy",
	seeds_raw: Variant = null,
	noise_profile_id: String = "",
	label: String = "",
	policy_json_a: String = "",
	policy_json_b: String = "",
	source_policy_id_a: String = "",
	source_policy_id_b: String = ""
) -> Dictionary:
	var catalog = main._catalog
	var world = main._world
	var robot_cfg = main._robot_cfg
	if catalog == null or world == null or robot_cfg == null:
		return {"ok": false, "error": "Simulator not initialized yet"}

	var eff_a := ctrl_a.strip_edges()
	if eff_a.is_empty():
		eff_a = "classical" if str(main._controller_mode) == "manual_teleop" else str(main._controller_mode)
	var eff_b := ctrl_b.strip_edges()
	if eff_b.is_empty():
		eff_b = "rl_compact_8_5_policy" if eff_a != "rl_compact_8_5_policy" else "sensed_recovery"
	if not (eff_a in MissionController.VALID_MODES) or eff_a == "manual_teleop":
		return {"ok": false, "error": "Unsupported duel controller A: %s" % eff_a}
	if not (eff_b in MissionController.VALID_MODES) or eff_b == "manual_teleop":
		return {"ok": false, "error": "Unsupported duel controller B: %s" % eff_b}

	var parsed_seeds := _parse_seed_list(seeds_raw, [100, 101, 102, 103, 104])
	var prof := str(main._hardware_noise_profile)
	if not noise_profile_id.strip_edges().is_empty():
		prof = HardwareNoiseProfile.normalize_profile_id(noise_profile_id)

	_batch_seeds = parsed_seeds
	_batch_index = 0
	_batch_noise_profile = prof
	_batch_label = label.strip_edges() if not label.strip_edges().is_empty() else ("Duel %s vs %s (%d)" % [eff_a, eff_b, parsed_seeds.size()])
	_batch_world_id = world.world_id
	_batch_divider_variant = world.divider_variant
	_batch_wall_thickness_in = world.wall_thickness_in
	_batch_obstacle_preset = world.obstacle_preset
	_batch_controller_mode = eff_a
	_batch_ctrl_b = eff_b
	_batch_duel_source_policy_id = source_policy_id_b
	_batch_duel_source_policy_id_a = source_policy_id_a
	_batch_duel_policy_json_a = policy_json_a
	_batch_duel_policy_json_b = policy_json_b
	_batch_is_duel = true
	_batch_side_b = false
	_batch_chassis_id = robot_cfg.chassis_id
	_batch_track_mm = robot_cfg.track_mm
	_batch_cfg_snapshot = robot_cfg.clone()
	_batch_results.clear()
	_batch_results_b.clear()
	_batch_contact_points.clear()
	_batch_worker_mc = null
	batch_active = true
	prepare_next_batch_seed(main)
	main._hud_dirty = true
	if main.hud != null:
		main.hud.refresh_from_diagnostics(main.get_diagnostics())
	main._push_js_bridge_state()
	return {"ok": true, "state": get_batch_duel_state()}


func cancel_batch_sweep(main: Node) -> Dictionary:
	batch_active = false
	_batch_worker_mc = null
	jolt_verify_active = false
	_jolt_verify_queue.clear()
	main._hud_dirty = true
	if main.hud != null:
		main.hud.refresh_from_diagnostics(main.get_diagnostics())
	main._push_js_bridge_state()
	return {"ok": true, "state": get_batch_sweep_state()}


func verify_batch_seeds_in_jolt(main: Node, seeds_raw: Variant = null, _opts: Dictionary = {}) -> Dictionary:
	var fallback_seeds: Array[int] = _batch_seeds.duplicate() if not _batch_seeds.is_empty() else ([100] as Array[int])
	var queued := _parse_seed_list(seeds_raw, fallback_seeds)
	if queued.is_empty():
		return {"ok": false, "error": "No valid seeds provided for 120 Hz Jolt verification"}
	_jolt_verify_queue = queued
	jolt_verify_active = true
	main._push_js_bridge_state()
	return {
		"ok": true,
		"queued_seeds": _jolt_verify_queue.duplicate(),
		"active": jolt_verify_active,
		"results": _jolt_verify_results.duplicate(true),
	}


func prepare_next_batch_seed(main: Node) -> void:
	if _batch_index >= _batch_seeds.size():
		batch_active = false
		_batch_worker_mc = null
		return
	var cur_seed := _batch_seeds[_batch_index]
	var w := RulesetWorld.build(
		main._catalog,
		_batch_world_id,
		_batch_divider_variant,
		_batch_wall_thickness_in,
		cur_seed,
		_batch_obstacle_preset
	)
	var lay := ArenaLayoutModel.from_world(w)
	var hw_realized := HardwareNoiseProfile.sample_realization(_batch_noise_profile, cur_seed)
	var active_ctrl := _batch_ctrl_b if (_batch_is_duel and _batch_side_b) else _batch_controller_mode
	var mc := MissionController.new()
	var live_mission = main._mission
	if active_ctrl == "custom_rl_policy":
		var snap_json := ""
		if _batch_is_duel and not _batch_side_b and not _batch_duel_policy_json_a.is_empty():
			snap_json = _batch_duel_policy_json_a
		elif _batch_is_duel and _batch_side_b and not _batch_duel_policy_json_b.is_empty():
			snap_json = _batch_duel_policy_json_b
		if not snap_json.is_empty():
			mc.load_custom_policy_json(snap_json)
		elif live_mission != null and live_mission.has_custom_policy():
			mc._custom_policy_weights = live_mission._custom_policy_weights.duplicate()
			mc._custom_policy_arch = live_mission._custom_policy_arch
			mc._custom_policy_hidden_dim = live_mission._custom_policy_hidden_dim
			mc._custom_policy_meta = live_mission._custom_policy_meta.duplicate(true)
	mc.reset(w, _batch_cfg_snapshot, lay, {
		"controller_mode": active_ctrl,
		"physical_exchange": bool(main._physical_exchange),
		"contact_aware_lanes": true,
		"pit_align_entry": true,
		"sensor_noise": _batch_noise_profile != "nominal",
		"hardware_noise": hw_realized,
		"sensor_seed": cur_seed,
		"catalog": main._catalog,
	})
	_batch_worker_mc = mc
	_batch_worker_t = 0.0
	_batch_worker_ticks = 0
	_batch_prev_wc_sum = 0
	_batch_prev_vc_sum = 0


func step_batch_sweep_budget(main: Node, max_ticks: int = BATCH_SWEEP_TICKS_PER_FRAME) -> Dictionary:
	if not batch_active:
		return get_batch_sweep_state()
	var budget := maxi(1, max_ticks)
	var finished_any := false
	while batch_active and budget > 0:
		if _batch_worker_mc == null:
			prepare_next_batch_seed(main)
			if not batch_active or _batch_worker_mc == null:
				break
		_batch_worker_t += BATCH_SWEEP_DT_S
		_batch_worker_ticks += 1
		budget -= 1
		var step_out := _batch_worker_mc.step({
			"sim_time_s": _batch_worker_t,
			"flag_up": _batch_worker_t >= 0.60,
		}, BATCH_SWEEP_DT_S)
		var sc_live: Dictionary = step_out.get("score_breakdown", {})
		var wc_arr: Array = sc_live.get("wall_contacts", [0, 0, 0])
		var vc_arr: Array = sc_live.get("vehicle_contacts", [0, 0, 0])
		var wc_sum := int(wc_arr[0]) + int(wc_arr[1]) + int(wc_arr[2])
		var vc_sum := int(vc_arr[0]) + int(vc_arr[1]) + int(vc_arr[2])
		var pose_v: Vector3 = step_out.get("pose_in", Vector3.ZERO)
		if wc_sum > _batch_prev_wc_sum and _batch_contact_points.size() < 400:
			_batch_contact_points.append({"x_in": snappedf(pose_v.x, 0.1), "y_in": snappedf(pose_v.y, 0.1), "kind": "wall", "seed": _batch_seeds[_batch_index]})
		if vc_sum > _batch_prev_vc_sum and _batch_contact_points.size() < 400:
			_batch_contact_points.append({"x_in": snappedf(pose_v.x, 0.1), "y_in": snappedf(pose_v.y, 0.1), "kind": "vehicle", "seed": _batch_seeds[_batch_index]})
		_batch_prev_wc_sum = wc_sum
		_batch_prev_vc_sum = vc_sum

		var ph := str(step_out.get("phase", ""))
		if ph in ["DONE", "STOPPED"] or _batch_worker_ticks >= BATCH_SWEEP_MAX_TICKS_PER_SEED:
			var final_sc := _batch_worker_mc.compute_score()
			var fwc: Array = final_sc.get("wall_contacts", [0, 0, 0])
			var fvc: Array = final_sc.get("vehicle_contacts", [0, 0, 0])
			var wc_laps := (1 if int(fwc[0]) > 0 else 0) + (1 if int(fwc[1]) > 0 else 0) + (1 if int(fwc[2]) > 0 else 0)
			var vc_laps := (1 if int(fvc[0]) > 0 else 0) + (1 if int(fvc[1]) > 0 else 0) + (1 if int(fvc[2]) > 0 else 0)
			var rec_item := {
				"seed": _batch_seeds[_batch_index],
				"phase": ph if not ph.is_empty() else "TIMEOUT",
				"stop_reason": str(step_out.get("stop_reason", "")),
				"laps": int(step_out.get("laps", 0)),
				"total_pts": int(final_sc.get("total_pts", 0)),
				"sim_time_s": snappedf(_batch_worker_t, 0.1),
				"wc_laps": wc_laps,
				"vc_laps": vc_laps,
				"line_violations": int(final_sc.get("line_violations", 0)),
				"exchange_result": str(_batch_worker_mc._exchange_result),
				"parked": bool(_batch_worker_mc._parked),
			}
			if _batch_is_duel and _batch_side_b:
				_batch_results_b.append(rec_item)
				_batch_side_b = false
				_batch_index += 1
			elif _batch_is_duel:
				_batch_results.append(rec_item)
				_batch_side_b = true
			else:
				_batch_results.append(rec_item)
				_batch_index += 1
			_batch_worker_mc = null
			finished_any = true
			prepare_next_batch_seed(main)

	if finished_any:
		if not batch_active and _batch_is_duel:
			record_cem_snapshot_duel_result()
		if main.sensor_overlay != null:
			main.sensor_overlay.set_batch_heatmap_points(_batch_contact_points)
		main._hud_dirty = true
		if main.hud != null:
			main.hud.refresh_from_diagnostics(main.get_diagnostics())
		main._push_js_bridge_state()
	return get_batch_sweep_state()


func get_batch_sweep_contacts() -> Array[Dictionary]:
	return _batch_contact_points.duplicate(true)


func get_batch_sweep_state() -> Dictionary:
	var total := _batch_seeds.size()
	var completed := _batch_results.size()
	var done_cnt := 0
	var wc0_cnt := 0
	var perf_cnt := 0
	var lv_sum := 0
	var pts_arr: Array[int] = []
	var pts_sum := 0.0
	var time_sum := 0.0
	var min_pts := 390
	var max_pts := 0
	for r in _batch_results:
		var p := int(r.get("total_pts", 0))
		pts_arr.append(p)
		pts_sum += float(p)
		min_pts = mini(min_pts, p)
		max_pts = maxi(max_pts, p)
		if str(r.get("phase", "")) == "DONE":
			done_cnt += 1
			time_sum += float(r.get("sim_time_s", 0.0))
		if int(r.get("wc_laps", 0)) == 0:
			wc0_cnt += 1
		if p >= 390:
			perf_cnt += 1
		lv_sum += int(r.get("line_violations", 0))
	pts_arr.sort()
	var med_pts := 0.0
	if not pts_arr.is_empty():
		var mid := pts_arr.size() / 2
		med_pts = float(pts_arr[mid]) if (pts_arr.size() % 2 == 1) else (0.5 * float(pts_arr[mid - 1] + pts_arr[mid]))
	var mean_pts := snappedf(pts_sum / float(completed), 0.1) if completed > 0 else 0.0
	var avg_t := snappedf(time_sum / float(done_cnt), 0.1) if done_cnt > 0 else 0.0
	return {
		"active": batch_active,
		"label": _batch_label,
		"completed": completed,
		"total": total,
		"progress_frac": (float(completed) / float(total)) if total > 0 else 0.0,
		"world_id": _batch_world_id,
		"obstacle_preset": _batch_obstacle_preset,
		"controller_mode": _batch_controller_mode,
		"chassis_id": _batch_chassis_id,
		"track_mm": snappedf(_batch_track_mm, 0.1),
		"noise_profile": _batch_noise_profile,
		"summary": {
			"done": done_cnt,
			"wc0": wc0_cnt,
			"perfect_390": perf_cnt,
			"mean_pts": mean_pts,
			"median_pts": snappedf(med_pts, 0.1),
			"min_pts": min_pts if completed > 0 else 0,
			"max_pts": max_pts if completed > 0 else 0,
			"avg_time_s": avg_t,
			"line_violations": lv_sum,
		},
		"results": _batch_results.duplicate(true),
		"contact_count": _batch_contact_points.size(),
		"jolt_verify_active": jolt_verify_active,
		"jolt_verify_results": _jolt_verify_results.duplicate(true),
		"provenance": "Browser 20 Hz fast-kinematics synthetic sweep — not physically measured hardware; use arena_sim/tools/benchmark_suite.py for 120 Hz 3D Jolt.",
	}


func export_batch_sweep_csv() -> String:
	var st := get_batch_sweep_state()
	var lines: Array[String] = [
		"seed,world_id,obstacle_preset,controller_mode,chassis_id,track_mm,noise_profile,phase,laps,total_pts,sim_time_s,wc_laps,vc_laps,line_violations,exchange_result,parked,provenance"
	]
	for r in (st.get("results", []) as Array):
		var rd: Dictionary = r as Dictionary
		lines.append(
			"%d,%s,%s,%s,%s,%.1f,%s,%s,%d,%d,%.1f,%d,%d,%d,%s,%s,browser_20hz_fast_kinematics_synthetic_not_hardware" % [
				int(rd.get("seed", 0)),
				str(st.get("world_id", "")),
				str(st.get("obstacle_preset", "")),
				str(st.get("controller_mode", "")),
				str(st.get("chassis_id", "")),
				float(st.get("track_mm", 0.0)),
				str(st.get("noise_profile", "nominal")),
				str(rd.get("phase", "")),
				int(rd.get("laps", 0)),
				int(rd.get("total_pts", 0)),
				float(rd.get("sim_time_s", 0.0)),
				int(rd.get("wc_laps", 0)),
				int(rd.get("vc_laps", 0)),
				int(rd.get("line_violations", 0)),
				str(rd.get("exchange_result", "")),
				"true" if bool(rd.get("parked", false)) else "false",
			]
		)
	return "\n".join(lines) + "\n"


func export_batch_sweep_markdown() -> String:
	var st := get_batch_sweep_state()
	var sm: Dictionary = st.get("summary", {})
	var n := int(st.get("completed", 0))
	var lines: Array[String] = [
		"### Browser 20 Hz Fast-Kinematics Multi-Seed Sweep (Synthetic — Not Physical Hardware)",
		"",
		"- **Config:** `%s` · `%s` · `%s` · `%s` (`%.1f mm`) · noise=`%s`" % [
			str(st.get("world_id", "")),
			str(st.get("obstacle_preset", "")),
			str(st.get("controller_mode", "")),
			str(st.get("chassis_id", "")),
			float(st.get("track_mm", 0.0)),
			str(st.get("noise_profile", "nominal")),
		],
		"- **Summary (%d/%d seeds):** DONE `%d/%d` · `wc=0`: `%d/%d` · `390/390`: `%d/%d` · Mean **`%.1f/390`** · Median `%.1f` · Avg `%.1fs` · LV `%d`" % [
			n,
			int(st.get("total", 0)),
			int(sm.get("done", 0)),
			n,
			int(sm.get("wc0", 0)),
			n,
			int(sm.get("perfect_390", 0)),
			n,
			float(sm.get("mean_pts", 0.0)),
			float(sm.get("median_pts", 0.0)),
			float(sm.get("avg_time_s", 0.0)),
			int(sm.get("line_violations", 0)),
		],
		"",
		"| Seed | Phase | Laps | Score | Time | W-Laps | V-Laps | Exch | Parked |",
		"| ---: | --- | ---: | ---: | ---: | ---: | ---: | --- | --- |",
	]
	for r in (st.get("results", []) as Array):
		var rd: Dictionary = r as Dictionary
		lines.append(
			"| %d | %s | %d | %d/390 | %.1fs | %d | %d | %s | %s |" % [
				int(rd.get("seed", 0)),
				str(rd.get("phase", "")),
				int(rd.get("laps", 0)),
				int(rd.get("total_pts", 0)),
				float(rd.get("sim_time_s", 0.0)),
				int(rd.get("wc_laps", 0)),
				int(rd.get("vc_laps", 0)),
				str(rd.get("exchange_result", "")),
				"yes" if bool(rd.get("parked", false)) else "no",
			]
		)
	lines.append("")
	lines.append("> _Note: Fast browser 20 Hz kinematics surrogate (not physically measured hardware); run `arena_sim/tools/benchmark_suite.py` for full 120 Hz 3D Jolt benchmarks._")
	return "\n".join(lines) + "\n"


func get_batch_duel_state() -> Dictionary:
	var total_pairs := _batch_seeds.size() if _batch_is_duel else 0
	var comp_pairs := mini(_batch_results.size(), _batch_results_b.size()) if _batch_is_duel else 0
	var pairs: Array[Dictionary] = []
	var sum_a := 0.0
	var sum_b := 0.0
	var time_a := 0.0
	var time_b := 0.0
	var done_a := 0
	var done_b := 0
	var wc0_a := 0
	var wc0_b := 0
	var perf_a := 0
	var perf_b := 0
	var wins_b := 0
	var ties := 0
	var losses_b := 0
	for i in range(comp_pairs):
		var ra: Dictionary = _batch_results[i]
		var rb: Dictionary = _batch_results_b[i]
		var pa := int(ra.get("total_pts", 0))
		var pb := int(rb.get("total_pts", 0))
		var ta := float(ra.get("sim_time_s", 0.0))
		var tb := float(rb.get("sim_time_s", 0.0))
		sum_a += float(pa)
		sum_b += float(pb)
		if str(ra.get("phase", "")) == "DONE":
			done_a += 1
			time_a += ta
		if str(rb.get("phase", "")) == "DONE":
			done_b += 1
			time_b += tb
		if int(ra.get("wc_laps", 0)) == 0:
			wc0_a += 1
		if int(rb.get("wc_laps", 0)) == 0:
			wc0_b += 1
		if pa >= 390:
			perf_a += 1
		if pb >= 390:
			perf_b += 1
		var winner := "tie"
		if pb > pa:
			wins_b += 1
			winner = "B"
		elif pb < pa:
			losses_b += 1
			winner = "A"
		else:
			ties += 1
		pairs.append({
			"seed": int(ra.get("seed", 0)),
			"pts_a": pa,
			"pts_b": pb,
			"delta_pts": pb - pa,
			"time_a": ta,
			"time_b": tb,
			"winner": winner,
		})
	var mean_a := snappedf(sum_a / float(comp_pairs), 0.1) if comp_pairs > 0 else 0.0
	var mean_b := snappedf(sum_b / float(comp_pairs), 0.1) if comp_pairs > 0 else 0.0
	var total_runs := total_pairs * 2
	var done_runs := (_batch_results.size() + _batch_results_b.size()) if _batch_is_duel else 0
	return {
		"is_duel": _batch_is_duel,
		"active": batch_active and _batch_is_duel,
		"label": _batch_label if _batch_is_duel else "",
		"world_id": _batch_world_id,
		"obstacle_preset": _batch_obstacle_preset,
		"chassis_id": _batch_chassis_id,
		"track_mm": snappedf(_batch_track_mm, 0.1),
		"noise_profile": _batch_noise_profile,
		"controller_a": _batch_controller_mode if _batch_is_duel else "",
		"controller_b": _batch_ctrl_b if _batch_is_duel else "",
		"source_policy_id": _batch_duel_source_policy_id if _batch_is_duel else "",
		"source_policy_id_a": _batch_duel_source_policy_id_a if _batch_is_duel else "",
		"completed_pairs": comp_pairs,
		"total_pairs": total_pairs,
		"progress_frac": (float(done_runs) / float(total_runs)) if total_runs > 0 else 0.0,
		"mean_a": mean_a,
		"mean_b": mean_b,
		"delta_mean": snappedf(mean_b - mean_a, 0.1),
		"wins_b": wins_b,
		"ties": ties,
		"losses_b": losses_b,
		"done_a": done_a,
		"done_b": done_b,
		"wc0_a": wc0_a,
		"wc0_b": wc0_b,
		"perfect_a": perf_a,
		"perfect_b": perf_b,
		"avg_time_a": snappedf(time_a / float(done_a), 0.1) if done_a > 0 else 0.0,
		"avg_time_b": snappedf(time_b / float(done_b), 0.1) if done_b > 0 else 0.0,
		"pairs": pairs,
		"provenance": "Browser 20 Hz paired-CRN fast-kinematics duel (synthetic surrogate — not physically measured hardware; use arena_sim/tools/benchmark_suite.py for 120 Hz 3D Jolt).",
	}


func export_batch_duel_markdown() -> String:
	var d := get_batch_duel_state()
	var n := int(d.get("completed_pairs", 0))
	var ca := str(d.get("controller_a", "A"))
	var cb := str(d.get("controller_b", "B"))
	var lines: Array[String] = [
		"### Browser 20 Hz Paired-CRN Controller Duel (Synthetic — Not Physical Hardware)",
		"",
		"- **Arena & Robot:** `%s` · `%s` · `%s` (`%.1f mm`) · noise=`%s`" % [
			str(d.get("world_id", "")),
			str(d.get("obstacle_preset", "")),
			str(d.get("chassis_id", "")),
			float(d.get("track_mm", 0.0)),
			str(d.get("noise_profile", "nominal")),
		],
		"- **A (`%s`) vs B (`%s`) over %d/%d paired CRN seeds:** Mean **%.1f** vs **%.1f** (**%+.1f pts**) · W/T/L (for B): **`%d/%d/%d`** · `390/390`: `%d` vs `%d` · Avg t: `%.1fs` vs `%.1fs`" % [
			ca,
			cb,
			n,
			int(d.get("total_pairs", 0)),
			float(d.get("mean_a", 0.0)),
			float(d.get("mean_b", 0.0)),
			float(d.get("delta_mean", 0.0)),
			int(d.get("wins_b", 0)),
			int(d.get("ties", 0)),
			int(d.get("losses_b", 0)),
			int(d.get("perfect_a", 0)),
			int(d.get("perfect_b", 0)),
			float(d.get("avg_time_a", 0.0)),
			float(d.get("avg_time_b", 0.0)),
		],
		"",
		"| Seed | A (%s) | B (%s) | Δ (B-A) | A Time | B Time | Winner |" % [ca, cb],
		"| ---: | ---: | ---: | ---: | ---: | ---: | --- |",
	]
	for p in (d.get("pairs", []) as Array):
		var pd := p as Dictionary
		lines.append(
			"| %d | %d/390 | %d/390 | %+d | %.1fs | %.1fs | %s |" % [
				int(pd.get("seed", 0)),
				int(pd.get("pts_a", 0)),
				int(pd.get("pts_b", 0)),
				int(pd.get("delta_pts", 0)),
				float(pd.get("time_a", 0.0)),
				float(pd.get("time_b", 0.0)),
				str(pd.get("winner", "tie")),
			]
		)
	lines.append("")
	lines.append("> _Note: Fast browser 20 Hz kinematics surrogate (not physically measured hardware); run `arena_sim/tools/benchmark_suite.py --compare` for full 120 Hz 3D Jolt CRN comparisons._")
	return "\n".join(lines) + "\n"


func start_browser_cem_train(
	main: Node,
	generations: int = 4,
	pop_size: int = 8,
	train_seeds: Variant = null,
	master_seed: int = 42,
	preset_id: String = ""
) -> Dictionary:
	if cem_trainer == null:
		cem_trainer = BrowserCemTrainer.new()
	var opts: Dictionary = {
		"generations": generations,
		"pop_size": pop_size,
		"master_seed": master_seed,
		"physical_exchange": bool(main._physical_exchange),
		"robot_config_sha256": main.get_robot_config_sha256(),
	}
	if train_seeds is Array and not (train_seeds as Array).is_empty():
		opts["train_seeds"] = train_seeds
	elif preset_id.strip_edges().is_empty():
		opts["train_seeds"] = [0, 1]
	if not preset_id.strip_edges().is_empty():
		opts["preset_id"] = preset_id.strip_edges()
	var res := cem_trainer.start(main._catalog, main._world, main._robot_cfg, opts)
	if bool(res.get("ok", false)):
		_batch_duel_source_policy_id = ""
		_batch_duel_source_policy_id_a = ""
	main._hud_dirty = true
	if main.hud != null:
		main.hud.refresh_from_diagnostics(main.get_diagnostics())
	main._push_js_bridge_state()
	return res


func start_browser_cem_preset(
	main: Node,
	preset_id: String = "quick_demo",
	master_seed: int = 42
) -> Dictionary:
	var pdef := BrowserCemTrainer.get_preset(preset_id)
	if pdef.is_empty():
		return {"ok": false, "error": "Unknown browser CEM preset '%s' (expected quick_demo, multi_seed_gen, or deep_generalize)" % preset_id}
	return start_browser_cem_train(
		main,
		int(pdef.get("generations", 4)),
		int(pdef.get("pop_size", 8)),
		(pdef.get("train_seeds", [0, 1]) as Array).duplicate(),
		master_seed,
		str(pdef.get("id", preset_id))
	)


func find_cem_snapshot_idx(policy_id: String) -> int:
	var target := policy_id.strip_edges()
	for i in range(cem_snapshots.size()):
		if str(cem_snapshots[i].get("policy_id", "")) == target:
			return i
	return -1


func store_current_cem_snapshot() -> Dictionary:
	if cem_trainer == null or not cem_trainer.has_policy():
		return {}
	var st := cem_trainer.get_state()
	var hist: Array = st.get("history", []) as Array
	if hist.is_empty():
		return {}
	var pjson := cem_trainer.export_policy_json()
	if pjson.is_empty():
		return {}
	var pid := str(st.get("policy_id", ""))
	if pid.is_empty():
		return {}
	var entry := {
		"policy_id": pid,
		"preset_id": str(st.get("preset_id", "custom")),
		"preset_label": str(st.get("preset_label", "Custom")),
		"world_id": str(st.get("world_id", "")),
		"chassis_id": str(st.get("chassis_id", "")),
		"train_seeds": (st.get("train_seeds", [0, 1]) as Array).duplicate(),
		"generations": int(st.get("generations", 0)),
		"pop_size": int(st.get("pop_size", 0)),
		"master_seed": int(st.get("master_seed", 42)),
		"best_score": float(st.get("best_score", 0.0)),
		"best_fitness": float(st.get("best_fitness", 0.0)),
		"best_done_rate": float(st.get("best_done_rate", 0.0)),
		"policy_json": pjson,
		"eval_summary": {},
	}
	var existing_i := find_cem_snapshot_idx(pid)
	if existing_i >= 0:
		entry["eval_summary"] = (cem_snapshots[existing_i].get("eval_summary", {}) as Dictionary).duplicate(true)
		cem_snapshots[existing_i] = entry
	else:
		cem_snapshots.append(entry)
		while cem_snapshots.size() > MAX_CEM_SNAPSHOTS:
			cem_snapshots.remove_at(0)
	selected_cem_snapshot_id = pid
	return entry


func record_cem_snapshot_duel_result() -> void:
	if _batch_duel_source_policy_id.is_empty():
		return
	var idx := find_cem_snapshot_idx(_batch_duel_source_policy_id)
	if idx < 0:
		return
	var d := get_batch_duel_state()
	if int(d.get("completed_pairs", 0)) <= 0:
		return
	var opp := _batch_duel_source_policy_id_a if not _batch_duel_source_policy_id_a.is_empty() else str(d.get("controller_a", "classical"))
	cem_snapshots[idx]["eval_summary"] = {
		"opponent": opp,
		"completed_pairs": int(d.get("completed_pairs", 0)),
		"mean_a": float(d.get("mean_a", 0.0)),
		"mean_b": float(d.get("mean_b", 0.0)),
		"delta_mean": float(d.get("delta_mean", 0.0)),
		"wins_b": int(d.get("wins_b", 0)),
		"ties": int(d.get("ties", 0)),
		"losses_b": int(d.get("losses_b", 0)),
		"pairs": (d.get("pairs", []) as Array).duplicate(true),
	}


func list_browser_cem_snapshots(main: Node) -> Array[Dictionary]:
	var out: Array[Dictionary] = []
	var world: RulesetWorld = main._world as RulesetWorld
	var cfg: RobotConfig = main._robot_cfg as RobotConfig
	var cur_world: String = str(world.world_id) if world != null else ""
	var cur_chassis: String = str(cfg.chassis_id) if cfg != null else ""
	for snap in cem_snapshots:
		var pid := str(snap.get("policy_id", ""))
		var snap_w := str(snap.get("world_id", ""))
		var snap_c := str(snap.get("chassis_id", ""))
		out.append({
			"policy_id": pid,
			"selected": pid == selected_cem_snapshot_id,
			"preset_id": str(snap.get("preset_id", "custom")),
			"preset_label": str(snap.get("preset_label", "Custom")),
			"world_id": snap_w,
			"chassis_id": snap_c,
			"world_mismatch": (not snap_w.is_empty()) and (not cur_world.is_empty()) and (snap_w != cur_world),
			"chassis_mismatch": (not snap_c.is_empty()) and (not cur_chassis.is_empty()) and (snap_c != cur_chassis),
			"train_seeds": (snap.get("train_seeds", []) as Array).duplicate(),
			"generations": int(snap.get("generations", 0)),
			"pop_size": int(snap.get("pop_size", 0)),
			"master_seed": int(snap.get("master_seed", 42)),
			"best_score": float(snap.get("best_score", 0.0)),
			"best_fitness": float(snap.get("best_fitness", 0.0)),
			"best_done_rate": float(snap.get("best_done_rate", 0.0)),
			"eval_summary": (snap.get("eval_summary", {}) as Dictionary).duplicate(true),
		})
	return out


func select_browser_cem_snapshot(main: Node, policy_id: String, load_live: bool = true) -> Dictionary:
	var idx := find_cem_snapshot_idx(policy_id)
	if idx < 0:
		return {"ok": false, "error": "Unknown browser CEM snapshot '%s'" % policy_id}
	var snap: Dictionary = cem_snapshots[idx]
	selected_cem_snapshot_id = str(snap.get("policy_id", ""))
	var snap_w := str(snap.get("world_id", ""))
	var snap_c := str(snap.get("chassis_id", ""))
	var world: RulesetWorld = main._world as RulesetWorld
	var cfg: RobotConfig = main._robot_cfg as RobotConfig
	var cur_w: String = str(world.world_id) if world != null else ""
	var cur_c: String = str(cfg.chassis_id) if cfg != null else ""
	var w_mis: bool = (not snap_w.is_empty()) and (not cur_w.is_empty()) and (snap_w != cur_w)
	var c_mis: bool = (not snap_c.is_empty()) and (not cur_c.is_empty()) and (snap_c != cur_c)
	var load_res := {"ok": true, "policy_id": selected_cem_snapshot_id}
	if load_live:
		load_res = main.import_rl_policy_json(str(snap.get("policy_json", "")))
		if not bool(load_res.get("ok", false)):
			return load_res
		if main.hud != null and not bool(main._headless_stepping):
			var mis_note := ""
			if c_mis or w_mis:
				mis_note = " [note: trained on %s / %s]" % [snap_c, snap_w]
			main.hud.show_toast("Switched live RL policy to snapshot %s (synthetic 20 Hz CEM).%s" % [selected_cem_snapshot_id, mis_note], false)
	else:
		main._hud_dirty = true
		if main.hud != null:
			main.hud.refresh_from_diagnostics(main.get_diagnostics())
		main._push_js_bridge_state()
	return {
		"ok": true,
		"policy_id": selected_cem_snapshot_id,
		"loaded_live": load_live,
		"world_mismatch": w_mis,
		"chassis_mismatch": c_mis,
		"snapshots": list_browser_cem_snapshots(main),
	}


func _parse_disjoint_eval_seeds(seeds_raw: Variant, blocked_seeds: Array) -> Dictionary:
	var eval_seeds: Array[int] = []
	if seeds_raw is Array:
		for sv in (seeds_raw as Array):
			if _is_finite_num(sv):
				var si := clampi(int(roundf(float(sv))), 0, 999999)
				if si in blocked_seeds:
					return {"ok": false, "error": "Held-out eval seed %d overlaps browser CEM train seeds; use unseen seeds (100-104)" % si}
				if not (si in eval_seeds) and eval_seeds.size() < BATCH_SWEEP_MAX_SEEDS:
					eval_seeds.append(si)
	elif seeds_raw is String and not str(seeds_raw).strip_edges().is_empty():
		for tok in str(seeds_raw).split(",", false):
			var clean := tok.strip_edges()
			if clean.is_valid_int():
				var si := clampi(int(clean), 0, 999999)
				if si in blocked_seeds:
					return {"ok": false, "error": "Held-out eval seed %d overlaps browser CEM train seeds; use unseen seeds (100-104)" % si}
				if not (si in eval_seeds) and eval_seeds.size() < BATCH_SWEEP_MAX_SEEDS:
					eval_seeds.append(si)
	if eval_seeds.is_empty():
		eval_seeds = [100, 101, 102, 103, 104]
	return {"ok": true, "seeds": eval_seeds}


func duel_browser_cem_snapshots(
	main: Node,
	policy_id_a: String,
	policy_id_b: String,
	seeds_raw: Variant = null,
	noise_profile_id: String = ""
) -> Dictionary:
	if cem_trainer != null and cem_trainer.is_active():
		return {"ok": false, "error": "Browser CEM training is still running — wait for completion or cancel first"}
	var idx_a := find_cem_snapshot_idx(policy_id_a)
	var idx_b := find_cem_snapshot_idx(policy_id_b)
	if idx_a < 0:
		return {"ok": false, "error": "Unknown snapshot A '%s'" % policy_id_a}
	if idx_b < 0:
		return {"ok": false, "error": "Unknown snapshot B '%s'" % policy_id_b}
	if idx_a == idx_b:
		return {"ok": false, "error": "Choose two distinct browser CEM policy snapshots to compare"}
	var clean_noise := noise_profile_id.strip_edges()
	if not clean_noise.is_empty() and not HardwareNoiseProfile.is_valid_profile(clean_noise):
		return {"ok": false, "error": "Unknown hardware noise profile '%s'" % clean_noise}
	var snap_a: Dictionary = cem_snapshots[idx_a]
	var snap_b: Dictionary = cem_snapshots[idx_b]
	var blocked: Array = []
	for sv in (snap_a.get("train_seeds", []) as Array):
		blocked.append(int(sv))
	for sv in (snap_b.get("train_seeds", []) as Array):
		if not (int(sv) in blocked):
			blocked.append(int(sv))
	var parsed := _parse_disjoint_eval_seeds(seeds_raw, blocked)
	if not bool(parsed.get("ok", false)):
		return parsed
	var eval_seeds: Array[int] = parsed["seeds"] as Array[int]
	var pid_a := str(snap_a.get("policy_id", ""))
	var pid_b := str(snap_b.get("policy_id", ""))
	var world: RulesetWorld = main._world as RulesetWorld
	var cfg: RobotConfig = main._robot_cfg as RobotConfig
	var cur_w: String = str(world.world_id) if world != null else ""
	var cur_c: String = str(cfg.chassis_id) if cfg != null else ""
	var w_mis: bool = (
		(not str(snap_a.get("world_id", "")).is_empty() and str(snap_a.get("world_id", "")) != cur_w)
		or (not str(snap_b.get("world_id", "")).is_empty() and str(snap_b.get("world_id", "")) != cur_w)
	)
	var c_mis: bool = (
		(not str(snap_a.get("chassis_id", "")).is_empty() and str(snap_a.get("chassis_id", "")) != cur_c)
		or (not str(snap_b.get("chassis_id", "")).is_empty() and str(snap_b.get("chassis_id", "")) != cur_c)
	)
	selected_cem_snapshot_id = pid_b
	var duel_res := start_batch_duel(
		main,
		"custom_rl_policy",
		"custom_rl_policy",
		eval_seeds,
		clean_noise,
		"Snapshot Duel: %s vs %s (Held-Out)" % [pid_a, pid_b],
		str(snap_a.get("policy_json", "")),
		str(snap_b.get("policy_json", "")),
		pid_a,
		pid_b
	)
	if bool(duel_res.get("ok", false)):
		duel_res["policy_id_a"] = pid_a
		duel_res["policy_id_b"] = pid_b
		duel_res["eval_seeds"] = eval_seeds.duplicate()
		duel_res["world_mismatch"] = w_mis
		duel_res["chassis_mismatch"] = c_mis
		duel_res["state"] = get_batch_duel_state()
		if main.hud != null and not bool(main._headless_stepping):
			main.hud.show_toast("Started paired-CRN snapshot duel: %s vs %s on unseen seeds %s (20 Hz synthetic)." % [pid_a, pid_b, str(eval_seeds)], false)
	return duel_res


func cancel_browser_cem_train(main: Node) -> Dictionary:
	if cem_trainer != null:
		cem_trainer.cancel()
		store_current_cem_snapshot()
	main._hud_dirty = true
	if main.hud != null:
		main.hud.refresh_from_diagnostics(main.get_diagnostics())
	main._push_js_bridge_state()
	return {"ok": true, "state": get_browser_cem_state()}


func step_browser_cem_budget(main: Node, max_ticks: int = CEM_TRAIN_TICKS_PER_FRAME) -> Dictionary:
	if cem_trainer == null or not cem_trainer.is_active():
		return get_browser_cem_state()
	var step_res := cem_trainer.step_budget(max_ticks)
	if bool(step_res.get("changed", false)):
		var st_d: Dictionary = step_res.get("state", {}) as Dictionary
		if bool(st_d.get("finished", false)):
			store_current_cem_snapshot()
		main._hud_dirty = true
		if main.hud != null:
			main.hud.refresh_from_diagnostics(main.get_diagnostics())
			if bool(st_d.get("finished", false)) and not bool(main._headless_stepping):
				main.hud.show_toast(
					"Browser CEM finished (%d gen): Best %.1f/390 — saved snapshot (%d total)." % [
						int(st_d.get("generations", 0)),
						float(st_d.get("best_score", 0.0)),
						cem_snapshots.size(),
					],
					false
				)
		main._push_js_bridge_state()
	return step_res.get("state", {}) as Dictionary


func get_browser_cem_state() -> Dictionary:
	if cem_trainer == null:
		return {"active": false, "finished": false, "has_policy": false, "available_presets": BrowserCemTrainer.list_presets()}
	return cem_trainer.get_state()


func export_browser_cem_policy_json() -> String:
	var idx := find_cem_snapshot_idx(selected_cem_snapshot_id)
	if idx >= 0:
		return str(cem_snapshots[idx].get("policy_json", ""))
	if cem_trainer == null or not cem_trainer.has_policy():
		return ""
	return cem_trainer.export_policy_json()


func load_browser_cem_policy(main: Node) -> Dictionary:
	var idx := find_cem_snapshot_idx(selected_cem_snapshot_id)
	var json_txt := ""
	if idx >= 0:
		json_txt = str(cem_snapshots[idx].get("policy_json", ""))
	elif cem_trainer != null and cem_trainer.has_policy():
		store_current_cem_snapshot()
		json_txt = cem_trainer.export_policy_json()
	if json_txt.is_empty():
		return {"ok": false, "error": "No trained browser CEM policy available yet"}
	var res: Dictionary = main.import_rl_policy_json(json_txt)
	if bool(res.get("ok", false)) and main.hud != null and not bool(main._headless_stepping):
		main.hud.show_toast("Loaded browser-trained CEM policy (%s) into live 3D Jolt & RL Inspector." % str(res.get("policy_id", "browser_cem")), false)
	return res


func duel_browser_cem_vs_classical(
	main: Node,
	seeds_raw: Variant = null,
	noise_profile_id: String = ""
) -> Dictionary:
	if cem_trainer != null and cem_trainer.is_active():
		return {"ok": false, "error": "Browser CEM training is still running — wait for completion or cancel first"}
	var snap_idx := find_cem_snapshot_idx(selected_cem_snapshot_id)
	var train_seeds_arr: Array = []
	var policy_json := ""
	var pid := ""
	if snap_idx >= 0:
		var sn: Dictionary = cem_snapshots[snap_idx]
		train_seeds_arr = sn.get("train_seeds", []) as Array
		policy_json = str(sn.get("policy_json", ""))
		pid = str(sn.get("policy_id", ""))
	else:
		if cem_trainer == null or not cem_trainer.has_policy():
			return {"ok": false, "error": "No trained browser CEM policy available yet — train a policy first"}
		var cem_st := cem_trainer.get_state()
		var cem_hist: Array = cem_st.get("history", []) as Array
		if cem_hist.is_empty():
			return {"ok": false, "error": "No completed browser CEM generation yet — let at least 1 generation finish"}
		store_current_cem_snapshot()
		train_seeds_arr = cem_st.get("train_seeds", []) as Array
		policy_json = cem_trainer.export_policy_json()
		pid = str(cem_st.get("policy_id", ""))

	var clean_noise := noise_profile_id.strip_edges()
	if not clean_noise.is_empty() and not HardwareNoiseProfile.is_valid_profile(clean_noise):
		return {"ok": false, "error": "Unknown hardware noise profile '%s'" % clean_noise}
	var parsed := _parse_disjoint_eval_seeds(seeds_raw, train_seeds_arr)
	if not bool(parsed.get("ok", false)):
		return parsed
	var eval_seeds: Array[int] = parsed["seeds"] as Array[int]

	var load_res: Dictionary = main.import_rl_policy_json(policy_json)
	if not bool(load_res.get("ok", false)):
		return load_res
	var resolved_pid := str(load_res.get("policy_id", pid))
	var duel_res := start_batch_duel(
		main,
		"classical",
		"custom_rl_policy",
		eval_seeds,
		clean_noise,
		"Browser CEM vs Classical (Held-Out Eval)",
		"",
		policy_json,
		"",
		resolved_pid
	)
	if bool(duel_res.get("ok", false)):
		duel_res["policy_id"] = resolved_pid
		duel_res["eval_seeds"] = eval_seeds.duplicate()
		duel_res["state"] = get_batch_duel_state()
		if main.hud != null and not bool(main._headless_stepping):
			main.hud.show_toast("Started held-out paired-CRN A/B duel: Classical vs Browser CEM on unseen eval seeds %s." % str(eval_seeds), false)
	return duel_res


func _parse_seed_list(seeds_raw: Variant, default_seeds: Array[int]) -> Array[int]:
	var parsed_seeds: Array[int] = []
	if seeds_raw is Array:
		for sv in (seeds_raw as Array):
			if _is_finite_num(sv):
				var si := clampi(int(roundf(float(sv))), 0, 999999)
				if not (si in parsed_seeds):
					parsed_seeds.append(si)
					if parsed_seeds.size() >= BATCH_SWEEP_MAX_SEEDS:
						break
	elif seeds_raw is String and not str(seeds_raw).strip_edges().is_empty():
		for tok in str(seeds_raw).split(",", false):
			var clean := tok.strip_edges()
			if clean.is_valid_int():
				var si := clampi(int(clean), 0, 999999)
				if not (si in parsed_seeds):
					parsed_seeds.append(si)
					if parsed_seeds.size() >= BATCH_SWEEP_MAX_SEEDS:
						break
	if parsed_seeds.is_empty():
		return default_seeds.duplicate()
	return parsed_seeds


static func _is_finite_num(v: Variant) -> bool:
	return (typeof(v) == TYPE_INT or typeof(v) == TYPE_FLOAT) and is_finite(float(v))
