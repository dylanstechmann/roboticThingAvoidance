class_name MainExportFacade
extends RefCounted

## Run-ledger CSV/MD, save/restore JSON, URL query parse/build, demo scenario
## presets, telemetry export, and fabrication/firmware ZIP dispatch for Main.

const DEMO_SCENARIOS: Dictionary = {
	"rl_cem_single": {
		"label": "RL CEM (Single Plush)",
		"toast": "Demo: 3D-safe RL CEM policy on Single Plush (seed 108, 202 mm mule).",
		"params": {"world": "world-ccw-line-sq-adv-align", "seed": "108", "obs": "single_plush", "ctrl": "rl_single_plush_policy", "profile": "mule_202", "cam": "orbit", "speed": "2", "paused": "0"},
	},
	"sensed_map_live": {
		"label": "Sensed Map (ToF+EKF)",
		"toast": "Demo: Online ToF VehicleMap + 3D magenta Sensed Map wireframes (seed 102).",
		"params": {"world": "world-ccw-line-sq-adv-align", "seed": "102", "obs": "single_plush", "ctrl": "sensed_recovery", "profile": "mule_202", "cam": "orbit", "speed": "2", "paused": "0"},
		"overlays": {"sensed_map": true, "tof_rays": true},
	},
	"cw_tangential": {
		"label": "CW Tangential Race",
		"toast": "Demo: Clockwise arena with tangential pit routing & CW floor chevrons (seed 102).",
		"params": {"world": "world-cw-line-sq-adv-align", "seed": "102", "obs": "single_plush", "ctrl": "classical", "profile": "mule_202", "cam": "orbit", "speed": "2", "paused": "0"},
	},
	"round_scoop_fpv": {
		"label": "Round+Scoop FPV",
		"toast": "Demo: Round 10 in + Roller Scoop 202 mm in Onboard FPV (live AprilTag lock).",
		"params": {"world": "world-ccw-line-sq-adv-align", "seed": "102", "obs": "single_plush", "ctrl": "rl_single_plush_policy", "profile": "round_scoop_202", "cam": "onboard", "speed": "1", "paused": "0"},
	},
	"guide_4pack_stress": {
		"label": "4-Pack Stress Box",
		"toast": "Demo: Build Guide p.11 oversized 8.55 x 8.2 in 4-pack obstacle stress test.",
		"params": {"world": "world-ccw-line-sq-adv-align", "seed": "100", "obs": "guide_4pack", "ctrl": "classical", "profile": "baseline_190", "cam": "orbit", "speed": "2", "paused": "0"},
	},
	"compact_8_5_round": {
		"label": "Compact 8.5\" 390",
		"toast": "Demo: QA01-contingent 8.5 in compact chassis (202 mm track) + dedicated bidirectional compact RL CEM policy on seed 104.",
		"params": {"world": "world-ccw-line-sq-adv-align", "seed": "104", "obs": "single_plush", "ctrl": "rl_compact_8_5_policy", "profile": "compact_round_8_5", "cam": "orbit", "speed": "2", "paused": "0"},
	},
}

const AUTO_IMPORT_KIND_LABELS: Dictionary = {
	"arena_sim_save": "Scenario Save (arena-sim/save/1)",
	"arena_sim_replay": "Match Replay (arena-sim/replay/1)",
	"rl_policy": "RL Policy (rl-policy)",
	"caliper_or_motor_bench": "Caliper / Motor Bench",
	"motor_calibration_v1": "Motor Calibration (motor-calibration/v1)",
	"e02_telemetry_jsonl": "E02 Motor Bench Telemetry (JSONL)",
	"e03_drive_jsonl": "E03 Floor Drive Telemetry (JSONL)",
	"mission_log_v1": "Mission Log (mission-log-v1)",
	"oversized": "Oversized File",
	"empty": "Empty File",
	"unknown": "Unknown Format",
	"io_error": "File Read Error",
}


static func csv_escape(raw: String) -> String:
	if raw.find(",") >= 0 or raw.find("\"") >= 0 or raw.find("\n") >= 0 or raw.find("\r") >= 0:
		return "\"" + raw.replace("\"", "\"\"") + "\""
	return raw


static func format_run_ledger_csv(history: Array) -> String:
	var lines: PackedStringArray = PackedStringArray([
		"run_num,world_id,obstacle_preset,seed,controller_mode,chassis_id,mechanism_id,track_mm,phase,stop_reason,sim_time_s,laps,total_pts,park_overlap_pct,wall_contact_laps,vehicle_contact_laps,line_violations,stall_recoveries,provenance"
	])
	for item in history:
		if not (item is Dictionary):
			continue
		var r: Dictionary = item as Dictionary
		var row: PackedStringArray = PackedStringArray([
			str(int(r.get("run_num", 0))),
			csv_escape(str(r.get("world_id", ""))),
			csv_escape(str(r.get("obstacle_preset", ""))),
			str(int(r.get("seed", 0))),
			csv_escape(str(r.get("controller_mode", ""))),
			csv_escape(str(r.get("chassis_id", ""))),
			csv_escape(str(r.get("mechanism_id", ""))),
			"%.1f" % float(r.get("track_mm", 190.0)),
			csv_escape(str(r.get("phase", ""))),
			csv_escape(str(r.get("stop_reason", ""))),
			"%.1f" % float(r.get("sim_time_s", 0.0)),
			str(int(r.get("laps", 0))),
			str(int(r.get("total_pts", 0))),
			str(int(r.get("park_overlap_pct", 0))),
			str(int(r.get("wall_contact_laps", 0))),
			str(int(r.get("vehicle_contact_laps", 0))),
			str(int(r.get("line_violations", 0))),
			str(int(r.get("stall_recoveries", 0))),
			"synthetic_120hz_jolt_not_hardware",
		])
		lines.append(",".join(row))
	return "\n".join(lines) + "\n"


static func format_run_ledger_markdown(history: Array) -> String:
	var lines: PackedStringArray = PackedStringArray([
		"### Arena Sim Session Run Ledger (Synthetic 120 Hz Jolt — Not Physical Hardware)",
		"",
		"| Run | World | Seed | Controller | Build | Phase | Score | Δ vs #1 | Time | Park | W/V Laps | Rec |",
		"| --- | --- | ---: | --- | --- | --- | ---: | ---: | ---: | ---: | --- | ---: |",
	])
	if history.is_empty():
		lines.append("| — | *(no completed runs yet)* | — | — | — | — | — | — | — | — | — | — |")
		return "\n".join(lines) + "\n"
	var base_pts := int((history[0] as Dictionary).get("total_pts", 0)) if history[0] is Dictionary else 0
	var first_row := true
	for item in history:
		if not (item is Dictionary):
			continue
		var r: Dictionary = item as Dictionary
		var pts := int(r.get("total_pts", 0))
		var delta_str := "—"
		if not first_row:
			var dp := pts - base_pts
			delta_str = ("+%d" % dp) if dp > 0 else ("%d" % dp)
		first_row = false
		var wid_short := str(r.get("world_id", "")).trim_prefix("world-")
		var build_str := "%s / %.0fmm" % [str(r.get("chassis_id", "square_10in")), float(r.get("track_mm", 190.0))]
		lines.append(
			"| `#%d` | `%s` | %d | `%s` | `%s` | %s | %d/390 | %s | %.1fs | %d%% | %d/%d | %d |" % [
				int(r.get("run_num", 0)),
				wid_short,
				int(r.get("seed", 0)),
				str(r.get("controller_mode", "")),
				build_str,
				str(r.get("phase", "")),
				pts,
				delta_str,
				float(r.get("sim_time_s", 0.0)),
				int(r.get("park_overlap_pct", 0)),
				int(r.get("wall_contact_laps", 0)),
				int(r.get("vehicle_contact_laps", 0)),
				int(r.get("stall_recoveries", 0)),
			]
		)
	return "\n".join(lines) + "\n"


static func parse_query_string(query: String) -> Dictionary:
	var out: Dictionary = {}
	var cleaned := query.strip_edges()
	if cleaned.begins_with("?") or cleaned.begins_with("#"):
		cleaned = cleaned.substr(1)
	if cleaned.is_empty():
		return out
	for part in cleaned.split("&", false):
		var eq_idx := part.find("=")
		var raw_k := part if eq_idx < 0 else part.substr(0, eq_idx)
		var raw_v := "" if eq_idx < 0 else part.substr(eq_idx + 1)
		var k := raw_k.replace("+", " ").uri_decode().strip_edges().to_lower()
		var v := raw_v.replace("+", " ").uri_decode().strip_edges()
		if not k.is_empty():
			out[k] = v
	return out


func apply_demo_scenario(main: Node, demo_id: String) -> Dictionary:
	var key := demo_id.strip_edges().to_lower()
	if not DEMO_SCENARIOS.has(key):
		return {"ok": false, "error": "Unknown demo scenario: %s" % demo_id}
	var spec: Dictionary = DEMO_SCENARIOS[key] as Dictionary
	var params: Dictionary = spec.get("params", {}) as Dictionary
	main.set_build_mode(false)
	main.set_exploded_factor(0.0)
	var res := apply_url_params(main, params)
	if spec.has("overlays") and spec["overlays"] is Dictionary:
		main.set_overlay_flags(spec["overlays"] as Dictionary)
	if main.hud != null:
		main.hud.set_active_demo_highlight(key)
		main.hud.show_toast(str(spec.get("toast", "Loaded demo scenario.")), false)
	return {"ok": true, "demo_id": key, "applied": res.get("applied", [])}


func apply_url_params(main: Node, params: Dictionary) -> Dictionary:
	var applied: Array[String] = []
	var ignored: Array[String] = []
	if params.is_empty():
		return {"ok": true, "applied": applied, "ignored": ignored}

	# 0. Optional curated demo scenario base (explicit params below can still override it)
	if params.has("demo"):
		var req_demo := str(params.get("demo", "")).strip_edges().to_lower()
		if DEMO_SCENARIOS.has(req_demo):
			var dspec: Dictionary = DEMO_SCENARIOS[req_demo] as Dictionary
			apply_url_params(main, dspec.get("params", {}) as Dictionary)
			if dspec.has("overlays") and dspec["overlays"] is Dictionary:
				main.set_overlay_flags(dspec["overlays"] as Dictionary)
			if main.hud != null:
				main.hud.set_active_demo_highlight(req_demo)
			applied.append("demo=%s" % req_demo)
		else:
			ignored.append("demo")

	# 1. World and/or eval seed
	var has_world := params.has("world")
	var has_seed := params.has("seed")
	var world = main._world
	var catalog = main._catalog
	var target_world: String = world.world_id if world != null else "world-ccw-line-sq-adv-align"
	var target_seed: int = world.seed if world != null else 100
	var world_seed_changed := false
	if has_world:
		var req_w := str(params.get("world", "")).strip_edges()
		if catalog != null and catalog.has_world(req_w):
			target_world = req_w
			world_seed_changed = true
			applied.append("world=%s" % req_w)
		else:
			ignored.append("world")
	if has_seed:
		var raw_s := str(params.get("seed", "")).strip_edges()
		if raw_s.is_valid_int():
			var parsed_s := clampi(int(raw_s), 0, 999)
			target_seed = parsed_s
			world_seed_changed = true
			applied.append("seed=%d" % parsed_s)
		else:
			ignored.append("seed")
	if world_seed_changed:
		main.set_world(target_world, target_seed)

	# 2. Obstacle scale preset
	if params.has("obs") or params.has("obstacle"):
		var obs_key := "obs" if params.has("obs") else "obstacle"
		var req_obs := str(params.get(obs_key, "")).strip_edges().to_lower()
		if not (req_obs in ["single_plush", "guide_4pack", "world_default"]) and obs_key == "obs" and params.has("obstacle"):
			obs_key = "obstacle"
			req_obs = str(params.get("obstacle", "")).strip_edges().to_lower()
		if req_obs in ["single_plush", "guide_4pack", "world_default"]:
			main.set_obstacle_preset(req_obs)
			applied.append("%s=%s" % [obs_key, req_obs])
		else:
			if params.has("obs"):
				ignored.append("obs")
			if params.has("obstacle"):
				ignored.append("obstacle")

	var fixture_param_supplied := params.has("pit_fixture") or params.has("pit_rails")

	# 3. Quick build profile
	if params.has("profile"):
		var req_prof := str(params.get("profile", "")).strip_edges().to_lower()
		match req_prof:
			"baseline_190":
				main.apply_robot_patch({"chassis_id": "square_10in", "motor_id": "pololu_4754_70to1", "wheel_id": "80mm_rubber", "mechanism_id": "fork_and_54mm_gate", "track_mm": 190.0, "source_voltage_v": 12.0})
				applied.append("profile=baseline_190")
			"mule_202":
				main.apply_robot_patch({"chassis_id": "square_10in", "motor_id": "pololu_4754_70to1", "wheel_id": "80mm_rubber", "mechanism_id": "fork_and_54mm_gate", "track_mm": 202.0, "source_voltage_v": 12.0})
				applied.append("profile=mule_202")
			"round_scoop_202":
				main.apply_robot_patch({"chassis_id": "round_10in", "motor_id": "pololu_4754_70to1", "wheel_id": "80mm_rubber", "mechanism_id": "compliant_roller_scoop", "track_mm": 202.0, "source_voltage_v": 12.0})
				applied.append("profile=round_scoop_202")
			"compact_round_8_5":
				main.apply_robot_patch({"chassis_id": "round_8_5in", "motor_id": "pololu_4754_70to1", "wheel_id": "80mm_rubber", "mechanism_id": "compliant_roller_scoop", "track_mm": 202.0, "source_voltage_v": 12.0})
				applied.append("profile=compact_round_8_5")
			"bare_wedge_202":
				main.apply_robot_patch({"chassis_id": "square_10in", "motor_id": "pololu_4754_70to1", "wheel_id": "80mm_rubber", "mechanism_id": "beveled_wedge_roller_scoop", "track_mm": 202.0, "source_voltage_v": 12.0})
				main.set_pit_fixture_enabled(false)
				applied.append("profile=bare_wedge_202")
				if not fixture_param_supplied:
					applied.append("pit_fixture=0")
			"bare_mandrel_202":
				main.apply_robot_patch({"chassis_id": "square_10in", "motor_id": "pololu_4754_70to1", "wheel_id": "80mm_rubber", "mechanism_id": "bore_mandrel_fork", "track_mm": 202.0, "source_voltage_v": 12.0})
				main.set_pit_fixture_enabled(false)
				applied.append("profile=bare_mandrel_202")
				if not fixture_param_supplied:
					applied.append("pit_fixture=0")
			_:
				ignored.append("profile")

	if params.has("chassis"):
		var req_ch := str(params.get("chassis", "")).strip_edges().to_lower()
		if req_ch in RobotConfig.list_chassis_presets():
			main.apply_robot_patch({"chassis_id": req_ch})
			applied.append("chassis=%s" % req_ch)
		else:
			ignored.append("chassis")

	if params.has("motor"):
		var req_mot := str(params.get("motor", "")).strip_edges().to_lower()
		if req_mot in RobotConfig.list_motor_presets():
			main.apply_robot_patch({"motor_id": req_mot})
			applied.append("motor=%s" % req_mot)
		else:
			ignored.append("motor")

	if params.has("wheel"):
		var req_wh := str(params.get("wheel", "")).strip_edges().to_lower()
		if req_wh in RobotConfig.list_wheel_presets():
			main.apply_robot_patch({"wheel_id": req_wh})
			applied.append("wheel=%s" % req_wh)
		else:
			ignored.append("wheel")

	if params.has("mech"):
		var req_mech := str(params.get("mech", "")).strip_edges().to_lower()
		if req_mech in RobotConfig.list_mechanism_presets():
			main.apply_robot_patch({"mechanism_id": req_mech})
			applied.append("mech=%s" % req_mech)
		else:
			ignored.append("mech")

	var custom_robot_patch := {}
	if params.has("chassis_shape"):
		var req_cs := str(params.get("chassis_shape", "")).strip_edges().to_lower()
		if req_cs in ["square", "round"]:
			custom_robot_patch["chassis_shape"] = req_cs
			applied.append("chassis_shape=%s" % req_cs)
		else:
			ignored.append("chassis_shape")
	if params.has("chassis_w"):
		var raw_cw := str(params.get("chassis_w", "")).strip_edges()
		if raw_cw.is_valid_float() and float(raw_cw) >= 4.0 and float(raw_cw) <= 16.0:
			custom_robot_patch["chassis_width_in"] = float(raw_cw)
			applied.append("chassis_w=%s" % raw_cw)
		else:
			ignored.append("chassis_w")
	if params.has("chassis_l"):
		var raw_cl := str(params.get("chassis_l", "")).strip_edges()
		if raw_cl.is_valid_float() and float(raw_cl) >= 4.0 and float(raw_cl) <= 16.0:
			custom_robot_patch["chassis_length_in"] = float(raw_cl)
			applied.append("chassis_l=%s" % raw_cl)
		else:
			ignored.append("chassis_l")
	if params.has("chassis_mass"):
		var raw_cm := str(params.get("chassis_mass", "")).strip_edges()
		if raw_cm.is_valid_float() and float(raw_cm) >= 0.1 and float(raw_cm) <= 3.0:
			custom_robot_patch["chassis_mass_kg"] = float(raw_cm)
			applied.append("chassis_mass=%s" % raw_cm)
		else:
			ignored.append("chassis_mass")
	if params.has("wheel_d"):
		var raw_wd := str(params.get("wheel_d", "")).strip_edges()
		if raw_wd.is_valid_float() and float(raw_wd) >= 30.0 and float(raw_wd) <= 140.0:
			custom_robot_patch["wheel_diameter_mm"] = float(raw_wd)
			applied.append("wheel_d=%s" % raw_wd)
		else:
			ignored.append("wheel_d")
	if params.has("mu"):
		var raw_u := str(params.get("mu", "")).strip_edges()
		if raw_u.is_valid_float() and float(raw_u) >= 0.10 and float(raw_u) <= 1.20:
			custom_robot_patch["surface_mu"] = float(raw_u)
			applied.append("mu=%s" % raw_u)
		else:
			ignored.append("mu")
	if params.has("track_mm"):
		var raw_trk := str(params.get("track_mm", "")).strip_edges()
		if raw_trk.is_valid_float() and float(raw_trk) >= 120.0 and float(raw_trk) <= 260.0:
			custom_robot_patch["track_mm"] = float(raw_trk)
			applied.append("track_mm=%s" % raw_trk)
		else:
			ignored.append("track_mm")
	if params.has("motor_rpm") or params.has("motor_cal"):
		var mrpm_key := "motor_rpm" if params.has("motor_rpm") else "motor_cal"
		var raw_mrpm := str(params.get(mrpm_key, "")).strip_edges()
		if not (raw_mrpm.is_valid_float() and float(raw_mrpm) >= 10.0 and float(raw_mrpm) <= 5000.0) and mrpm_key == "motor_rpm" and params.has("motor_cal"):
			mrpm_key = "motor_cal"
			raw_mrpm = str(params.get("motor_cal", "")).strip_edges()
		if raw_mrpm.is_valid_float() and float(raw_mrpm) >= 10.0 and float(raw_mrpm) <= 5000.0:
			custom_robot_patch["motor_no_load_rpm"] = float(raw_mrpm)
			applied.append("%s=%s" % [mrpm_key, raw_mrpm])
		else:
			if params.has("motor_rpm"):
				ignored.append("motor_rpm")
			if params.has("motor_cal"):
				ignored.append("motor_cal")
	if params.has("bus_v"):
		var raw_bv := str(params.get("bus_v", "")).strip_edges()
		if raw_bv.is_valid_float() and float(raw_bv) >= 3.0 and float(raw_bv) <= 48.0:
			custom_robot_patch["source_voltage_v"] = float(raw_bv)
			applied.append("bus_v=%s" % raw_bv)
		else:
			ignored.append("bus_v")
	if params.has("k_rpm_l"):
		var raw_kl := str(params.get("k_rpm_l", "")).strip_edges()
		if raw_kl.is_valid_float() and float(raw_kl) >= 0.0 and float(raw_kl) <= 5000.0:
			custom_robot_patch["k_rpm_per_duty_l"] = float(raw_kl)
			applied.append("k_rpm_l=%s" % raw_kl)
		else:
			ignored.append("k_rpm_l")
	if params.has("k_rpm_r"):
		var raw_kr := str(params.get("k_rpm_r", "")).strip_edges()
		if raw_kr.is_valid_float() and float(raw_kr) >= 0.0 and float(raw_kr) <= 5000.0:
			custom_robot_patch["k_rpm_per_duty_r"] = float(raw_kr)
			applied.append("k_rpm_r=%s" % raw_kr)
		else:
			ignored.append("k_rpm_r")
	if params.has("db_l"):
		var raw_dbl := str(params.get("db_l", "")).strip_edges()
		if raw_dbl.is_valid_float() and float(raw_dbl) >= 0.0 and float(raw_dbl) <= 0.5:
			custom_robot_patch["deadband_duty_l"] = float(raw_dbl)
			applied.append("db_l=%s" % raw_dbl)
		else:
			ignored.append("db_l")
	if params.has("db_r"):
		var raw_dbr := str(params.get("db_r", "")).strip_edges()
		if raw_dbr.is_valid_float() and float(raw_dbr) >= 0.0 and float(raw_dbr) <= 0.5:
			custom_robot_patch["deadband_duty_r"] = float(raw_dbr)
			applied.append("db_r=%s" % raw_dbr)
		else:
			ignored.append("db_r")
	if params.has("tau_l"):
		var raw_tl := str(params.get("tau_l", "")).strip_edges()
		if raw_tl.is_valid_float() and float(raw_tl) >= 0.0 and float(raw_tl) <= 2.0:
			custom_robot_patch["tau_s_l"] = float(raw_tl)
			applied.append("tau_l=%s" % raw_tl)
		else:
			ignored.append("tau_l")
	if params.has("tau_r"):
		var raw_tr := str(params.get("tau_r", "")).strip_edges()
		if raw_tr.is_valid_float() and float(raw_tr) >= 0.0 and float(raw_tr) <= 2.0:
			custom_robot_patch["tau_s_r"] = float(raw_tr)
			applied.append("tau_r=%s" % raw_tr)
		else:
			ignored.append("tau_r")
	if not custom_robot_patch.is_empty():
		main.apply_robot_patch(custom_robot_patch)

	# 4. Controller mode
	var ctrl_key := "ctrl" if params.has("ctrl") else ("controller" if params.has("controller") else "")
	if not ctrl_key.is_empty():
		var req_ctrl := str(params.get(ctrl_key, "")).strip_edges().to_lower()
		if req_ctrl in ["classical", "sensed_recovery", "rl_single_plush_policy", "rl_compact_8_5_policy", "rl_mlp_sensed_pico2_policy", "rl_v2_policy", "rl_v3_primary_policy", "manual_teleop"]:
			main.set_controller(req_ctrl)
			applied.append("ctrl=%s" % req_ctrl)
		else:
			ignored.append(ctrl_key)

	# 5. Top-level preset
	if params.has("preset"):
		var req_pre := str(params.get("preset", "")).strip_edges().to_lower()
		if req_pre in ["run_match", "swap_parts", "exploded_assembly", "soft_contact_bench", "edit_arena", "drive_manually"]:
			main.apply_preset(req_pre)
			applied.append("preset=%s" % req_pre)
		else:
			ignored.append("preset")

	# 6. Camera mode (applied after preset so ?preset=run_match&cam=onboard works cleanly)
	var cam_key := "cam" if params.has("cam") else ("camera" if params.has("camera") else "")
	if not cam_key.is_empty():
		var req_cam := str(params.get(cam_key, "")).strip_edges().to_lower()
		if req_cam in ["orbit", "chase", "onboard", "walk"]:
			main.set_camera_mode(req_cam)
			applied.append("cam=%s" % req_cam)
		else:
			ignored.append(cam_key)

	# 7. Sim speed multiplier
	if params.has("speed"):
		var raw_sp := str(params.get("speed", "")).strip_edges()
		if raw_sp.is_valid_float():
			var sp_v := float(raw_sp)
			if sp_v >= 0.25 and sp_v <= 8.0:
				main.set_sim_speed(sp_v)
				applied.append("speed=%s" % raw_sp)
			else:
				ignored.append("speed")
		else:
			ignored.append("speed")

	# 8. Paused toggle
	if params.has("paused"):
		var raw_p := str(params.get("paused", "")).strip_edges().to_lower()
		if raw_p in ["1", "true", "yes"]:
			main.set_paused(true)
			applied.append("paused=1")
		elif raw_p in ["0", "false", "no"]:
			main.set_paused(false)
			applied.append("paused=0")
		else:
			ignored.append("paused")

	# 9. Item 22 collision-safe Wave 2-4 share params (apply-only: never touches ?mode=st|mt; URL sync re-appends the tab's mode)
	if params.has("noise"):
		var req_n := str(params.get("noise", "")).strip_edges().to_lower()
		if HardwareNoiseProfile.is_valid_profile(req_n):
			main.set_hardware_noise_profile(req_n)
			applied.append("noise=%s" % req_n)
		else:
			ignored.append("noise")

	if params.has("divider"):
		var req_div := str(params.get("divider", "")).strip_edges().to_lower()
		var valid_divs := RulesetWorld.list_divider_variants(catalog) if catalog != null else (["cad_1x1", "v3_1x2_on_edge_actual", "v3_1x2_flat_actual"] as Array[String])
		if req_div in valid_divs:
			main.set_divider_variant(req_div)
			applied.append("divider=%s" % req_div)
		else:
			ignored.append("divider")

	if params.has("wall_in"):
		var raw_w := str(params.get("wall_in", "")).strip_edges()
		if raw_w.is_valid_float():
			var wv := float(raw_w)
			if wv >= 0.5 and wv <= 2.0:
				main.set_wall_thickness(wv)
				applied.append("wall_in=%s" % raw_w)
			else:
				ignored.append("wall_in")
		else:
			ignored.append("wall_in")

	if params.has("sensors"):
		var req_s := str(params.get("sensors", "")).strip_edges().to_lower()
		if req_s in RobotConfig.list_sensor_presets():
			main.apply_robot_patch({"sensor_suite_id": req_s})
			applied.append("sensors=%s" % req_s)
		else:
			ignored.append("sensors")

	if params.has("pit_fixture") or params.has("pit_rails"):
		var pf_key := "pit_fixture" if params.has("pit_fixture") else "pit_rails"
		var raw_pf := str(params.get(pf_key, "")).strip_edges().to_lower()
		if not (raw_pf in ["1", "true", "yes", "0", "false", "no"]) and pf_key == "pit_fixture" and params.has("pit_rails"):
			pf_key = "pit_rails"
			raw_pf = str(params.get("pit_rails", "")).strip_edges().to_lower()
		if raw_pf in ["1", "true", "yes"]:
			main.set_pit_fixture_enabled(true)
			applied.append("%s=1" % pf_key)
		elif raw_pf in ["0", "false", "no"]:
			main.set_pit_fixture_enabled(false)
			applied.append("%s=0" % pf_key)
		else:
			if params.has("pit_fixture"):
				ignored.append("pit_fixture")
			if params.has("pit_rails"):
				ignored.append("pit_rails")

	if params.has("g02_tol"):
		var raw_g02 := str(params.get("g02_tol", "")).strip_edges()
		if raw_g02.is_valid_float():
			var gv := float(raw_g02)
			if gv >= 0.0 and gv <= 1.0:
				main.set_g02_tolerance_in(gv)
				applied.append("g02_tol=%s" % raw_g02)
			else:
				ignored.append("g02_tol")
		else:
			ignored.append("g02_tol")

	if params.has("sensed_rl") or params.has("rl_obs"):
		var sr_key := "sensed_rl" if params.has("sensed_rl") else "rl_obs"
		var raw_sr := str(params.get(sr_key, "")).strip_edges().to_lower()
		if not (raw_sr in ["1", "true", "yes", "0", "false", "no"]) and sr_key == "sensed_rl" and params.has("rl_obs"):
			sr_key = "rl_obs"
			raw_sr = str(params.get("rl_obs", "")).strip_edges().to_lower()
		if raw_sr in ["1", "true", "yes"]:
			main.set_sensed_rl_enabled(true)
			applied.append("%s=1" % sr_key)
		elif raw_sr in ["0", "false", "no"]:
			main.set_sensed_rl_enabled(false)
			applied.append("%s=0" % sr_key)
		else:
			if params.has("sensed_rl"):
				ignored.append("sensed_rl")
			if params.has("rl_obs"):
				ignored.append("rl_obs")

	if params.has("tire_mass_g") or params.has("tire_mass"):
		var tm_key := "tire_mass_g" if params.has("tire_mass_g") else "tire_mass"
		var raw_tm := str(params.get(tm_key, "")).strip_edges()
		if not (raw_tm.is_valid_float() and float(raw_tm) >= 60.0 and float(raw_tm) <= 160.0) and tm_key == "tire_mass_g" and params.has("tire_mass"):
			tm_key = "tire_mass"
			raw_tm = str(params.get("tire_mass", "")).strip_edges()
		if raw_tm.is_valid_float() and float(raw_tm) >= 60.0 and float(raw_tm) <= 160.0:
			main.set_tire_mass_g(float(raw_tm))
			applied.append("%s=%s" % [tm_key, raw_tm])
		else:
			if params.has("tire_mass_g"):
				ignored.append("tire_mass_g")
			if params.has("tire_mass"):
				ignored.append("tire_mass")

	if params.has("tire_mu"):
		var raw_mu := str(params.get("tire_mu", "")).strip_edges()
		if raw_mu.is_valid_float():
			var muv := float(raw_mu)
			if muv >= 0.35 and muv <= 0.90:
				main.set_tire_ground_mu(muv)
				applied.append("tire_mu=%s" % raw_mu)
			else:
				ignored.append("tire_mu")
		else:
			ignored.append("tire_mu")

	if params.has("start_trigger") or params.has("qa08"):
		var st_key := "start_trigger" if params.has("start_trigger") else "qa08"
		var raw_st := str(params.get(st_key, "")).strip_edges().to_lower()
		if not (raw_st in MissionController.VALID_START_TRIGGER_MODES) and st_key == "start_trigger" and params.has("qa08"):
			st_key = "qa08"
			raw_st = str(params.get("qa08", "")).strip_edges().to_lower()
		if raw_st in MissionController.VALID_START_TRIGGER_MODES:
			main.set_start_trigger_mode(raw_st)
			applied.append("%s=%s" % [st_key, raw_st])
		else:
			if params.has("start_trigger"):
				ignored.append("start_trigger")
			if params.has("qa08"):
				ignored.append("qa08")

	if params.has("pico2_loop") or params.has("pico2"):
		var pl_key := "pico2_loop" if params.has("pico2_loop") else "pico2"
		var raw_pl := str(params.get(pl_key, "")).strip_edges().to_lower()
		if not (raw_pl in ["1", "true", "yes", "0", "false", "no"]) and pl_key == "pico2_loop" and params.has("pico2"):
			pl_key = "pico2"
			raw_pl = str(params.get("pico2", "")).strip_edges().to_lower()
		if raw_pl in ["1", "true", "yes"]:
			main.set_pico2_firmware_loop_enabled(true)
			applied.append("%s=1" % pl_key)
		elif raw_pl in ["0", "false", "no"]:
			main.set_pico2_firmware_loop_enabled(false)
			applied.append("%s=0" % pl_key)
		else:
			if params.has("pico2_loop"):
				ignored.append("pico2_loop")
			if params.has("pico2"):
				ignored.append("pico2")

	var sensor_toggle_patch := {}
	if params.has("scuff"):
		var raw_sc := str(params.get("scuff", "")).strip_edges().to_lower()
		if raw_sc in ["1", "true", "yes"]:
			sensor_toggle_patch["reflectance_scuff_dropout"] = true
			applied.append("scuff=1")
		elif raw_sc in ["0", "false", "no"]:
			sensor_toggle_patch["reflectance_scuff_dropout"] = false
			applied.append("scuff=0")
		else:
			ignored.append("scuff")
	if params.has("i2c_tof") or params.has("i2c"):
		var i2c_key := "i2c_tof" if params.has("i2c_tof") else "i2c"
		var raw_i2c := str(params.get(i2c_key, "")).strip_edges().to_lower()
		if not (raw_i2c in ["1", "true", "yes", "0", "false", "no"]) and i2c_key == "i2c_tof" and params.has("i2c"):
			i2c_key = "i2c"
			raw_i2c = str(params.get("i2c", "")).strip_edges().to_lower()
		if raw_i2c in ["1", "true", "yes"]:
			sensor_toggle_patch["realistic_i2c_tof"] = true
			applied.append("%s=1" % i2c_key)
		elif raw_i2c in ["0", "false", "no"]:
			sensor_toggle_patch["realistic_i2c_tof"] = false
			applied.append("%s=0" % i2c_key)
		else:
			if params.has("i2c_tof"):
				ignored.append("i2c_tof")
			if params.has("i2c"):
				ignored.append("i2c")
	if not sensor_toggle_patch.is_empty():
		main.set_sensor_realism_options(sensor_toggle_patch)

	if params.has("quadrant") or params.has("quadrant_mode"):
		var q_key := "quadrant" if params.has("quadrant") else "quadrant_mode"
		var raw_q := str(params.get(q_key, "")).strip_edges().to_lower()
		if not (raw_q in RulesetWorld.list_quadrant_reading_modes()) and q_key == "quadrant" and params.has("quadrant_mode"):
			q_key = "quadrant_mode"
			raw_q = str(params.get("quadrant_mode", "")).strip_edges().to_lower()
		if raw_q in RulesetWorld.list_quadrant_reading_modes():
			main.set_quadrant_reading_mode(raw_q)
			applied.append("%s=%s" % [q_key, raw_q])
		else:
			if params.has("quadrant"):
				ignored.append("quadrant")
			if params.has("quadrant_mode"):
				ignored.append("quadrant_mode")

	if params.has("tag_mount"):
		var raw_tmnt := str(params.get("tag_mount", "")).strip_edges().to_lower()
		if raw_tmnt in RulesetWorld.list_apriltag_mount_variants():
			main.set_apriltag_mount_variant(raw_tmnt)
			applied.append("tag_mount=%s" % raw_tmnt)
		else:
			ignored.append("tag_mount")

	return {"ok": true, "applied": applied, "ignored": ignored}


func build_share_query(main: Node) -> String:
	var parts: Array[String] = []
	var world = main._world
	var cfg = main._robot_cfg
	var wid: String = world.world_id if world != null else "world-ccw-line-sq-adv-align"
	var sd: int = world.seed if world != null else 100
	var cam_m: String = main.camera_rig.get_mode() if main.camera_rig != null else "orbit"
	parts.append("world=%s" % wid.uri_encode())
	parts.append("seed=%d" % sd)
	parts.append("obs=%s" % str(main._obstacle_preset).uri_encode())
	parts.append("ctrl=%s" % str(main._controller_mode).uri_encode())
	parts.append("cam=%s" % cam_m.uri_encode())
	parts.append("noise=%s" % str(main._hardware_noise_profile).uri_encode())
	if world != null:
		parts.append("divider=%s" % str(world.divider_variant).uri_encode())
		parts.append("wall_in=%.2f" % float(world.wall_thickness_in))
		parts.append("pit_fixture=%d" % (1 if bool(world.pit_fixture_enabled) else 0))
		if float(world.g02_tolerance_in) > 1e-4:
			parts.append("g02_tol=%.2f" % float(world.g02_tolerance_in))
		if absf(float(world.tire_mass_g) - 78.0) > 0.1:
			parts.append("tire_mass_g=%.1f" % float(world.tire_mass_g))
		if absf(float(world.tire_ground_mu) - 0.65) > 0.005:
			parts.append("tire_mu=%.2f" % float(world.tire_ground_mu))
		if str(world.quadrant_reading_mode) != "offsets":
			parts.append("quadrant=%s" % str(world.quadrant_reading_mode).uri_encode())
		if str(world.apriltag_mount_variant) != "pit_post":
			parts.append("tag_mount=%s" % str(world.apriltag_mount_variant).uri_encode())
	if bool(main.get("_sensed_rl_enabled")):
		parts.append("sensed_rl=1")
	if bool(main.get("_pico2_firmware_loop_enabled")):
		parts.append("pico2_loop=1")
	if bool(main.get("_reflectance_scuff_dropout")):
		parts.append("scuff=1")
	if bool(main.get("_realistic_i2c_tof")):
		parts.append("i2c_tof=1")
	var st_m := str(main.get("_start_trigger_mode")) if main.get("_start_trigger_mode") != null else "flag_raise"
	if st_m != "flag_raise":
		parts.append("start_trigger=%s" % st_m.uri_encode())
	if cfg != null:
		parts.append("sensors=%s" % str(cfg.sensor_suite_id).uri_encode())
		var ch_def: Dictionary = RobotConfig.CHASSIS_PRESETS.get(cfg.chassis_id, {}) as Dictionary
		var wh_def: Dictionary = RobotConfig.WHEEL_PRESETS.get(cfg.wheel_id, {}) as Dictionary
		var mot_def: Dictionary = RobotConfig.MOTOR_PRESETS.get(cfg.motor_id, {}) as Dictionary
		var ch_mass_nom := float(ch_def.get("chassis_mass_kg", cfg.chassis_mass_kg))
		var ch_w_nom := float(ch_def.get("chassis_width_in", cfg.chassis_width_in))
		var ch_l_nom := float(ch_def.get("chassis_length_in", cfg.chassis_length_in))
		var wh_d_nom := float(wh_def.get("wheel_diameter_mm", cfg.wheel_diameter_mm))
		var wh_mu_nom := float(wh_def.get("surface_mu", cfg.surface_mu))
		var mot_rpm_nom := float(mot_def.get("motor_no_load_rpm", cfg.motor_no_load_rpm))
		var mot_v_nom := float(mot_def.get("motor_voltage_v", cfg.source_voltage_v))
		var stock_drivetrain: bool = (
			cfg.motor_id == "pololu_4754_70to1"
			and cfg.wheel_id == "80mm_rubber"
			and absf(cfg.chassis_mass_kg - ch_mass_nom) <= 0.005
			and absf(cfg.chassis_width_in - ch_w_nom) <= 0.01
			and absf(cfg.chassis_length_in - ch_l_nom) <= 0.01
			and absf(cfg.wheel_diameter_mm - wh_d_nom) <= 0.1
			and absf(cfg.surface_mu - wh_mu_nom) <= 0.005
			and absf(cfg.motor_no_load_rpm - mot_rpm_nom) <= 0.1
			and absf(cfg.source_voltage_v - mot_v_nom) <= 0.05
			and not cfg.has_asymmetric_motor_calibration()
		)
		var matched_prof := false
		if stock_drivetrain:
			if cfg.chassis_id == "round_8_5in" and cfg.mechanism_id == "compliant_roller_scoop" and absf(cfg.track_mm - 202.0) < 0.2:
				parts.append("profile=compact_round_8_5")
				matched_prof = true
			elif cfg.chassis_id == "round_10in" and cfg.mechanism_id == "compliant_roller_scoop" and absf(cfg.track_mm - 202.0) < 0.2:
				parts.append("profile=round_scoop_202")
				matched_prof = true
			elif cfg.chassis_id == "square_10in" and cfg.mechanism_id == "beveled_wedge_roller_scoop" and absf(cfg.track_mm - 202.0) < 0.2:
				parts.append("profile=bare_wedge_202")
				matched_prof = true
			elif cfg.chassis_id == "square_10in" and cfg.mechanism_id == "bore_mandrel_fork" and absf(cfg.track_mm - 202.0) < 0.2:
				parts.append("profile=bare_mandrel_202")
				matched_prof = true
			elif cfg.chassis_id == "square_10in" and cfg.mechanism_id == "fork_and_54mm_gate" and absf(cfg.track_mm - 202.0) < 0.2:
				parts.append("profile=mule_202")
				matched_prof = true
		if not matched_prof:
			if cfg.chassis_id != "square_10in":
				parts.append("chassis=%s" % str(cfg.chassis_id).uri_encode())
			if cfg.chassis_id == "custom" or absf(cfg.chassis_width_in - ch_w_nom) > 0.01 or absf(cfg.chassis_length_in - ch_l_nom) > 0.01 or absf(cfg.chassis_mass_kg - ch_mass_nom) > 0.005:
				if cfg.chassis_id == "custom":
					parts.append("chassis_shape=%s" % str(cfg.chassis_shape).uri_encode())
				parts.append("chassis_w=%.2f" % float(cfg.chassis_width_in))
				parts.append("chassis_l=%.2f" % float(cfg.chassis_length_in))
				parts.append("chassis_mass=%.3f" % float(cfg.chassis_mass_kg))
			if cfg.motor_id != "pololu_4754_70to1":
				parts.append("motor=%s" % str(cfg.motor_id).uri_encode())
			if cfg.motor_id == "custom" or absf(cfg.motor_no_load_rpm - mot_rpm_nom) > 0.1:
				parts.append("motor_rpm=%.1f" % float(cfg.motor_no_load_rpm))
			if absf(cfg.source_voltage_v - mot_v_nom) > 0.05:
				parts.append("bus_v=%.2f" % float(cfg.source_voltage_v))
			if absf(cfg.k_rpm_per_duty_l) > 1e-4:
				parts.append("k_rpm_l=%.3f" % float(cfg.k_rpm_per_duty_l))
			if absf(cfg.k_rpm_per_duty_r) > 1e-4:
				parts.append("k_rpm_r=%.3f" % float(cfg.k_rpm_per_duty_r))
			if absf(cfg.deadband_duty_l) > 1e-5:
				parts.append("db_l=%.4f" % float(cfg.deadband_duty_l))
			if absf(cfg.deadband_duty_r) > 1e-5:
				parts.append("db_r=%.4f" % float(cfg.deadband_duty_r))
			if absf(cfg.tau_s_l) > 1e-5:
				parts.append("tau_l=%.4f" % float(cfg.tau_s_l))
			if absf(cfg.tau_s_r) > 1e-5:
				parts.append("tau_r=%.4f" % float(cfg.tau_s_r))
			if cfg.wheel_id != "80mm_rubber":
				parts.append("wheel=%s" % str(cfg.wheel_id).uri_encode())
			if cfg.wheel_id == "custom" or absf(cfg.wheel_diameter_mm - wh_d_nom) > 0.1 or absf(cfg.surface_mu - wh_mu_nom) > 0.005:
				parts.append("wheel_d=%.1f" % float(cfg.wheel_diameter_mm))
				parts.append("mu=%.2f" % float(cfg.surface_mu))
			if absf(cfg.track_mm - 190.0) > 0.1:
				parts.append("track_mm=%.1f" % float(cfg.track_mm))
			if cfg.mechanism_id != "fork_and_54mm_gate":
				parts.append("mech=%s" % str(cfg.mechanism_id).uri_encode())
	var sim_sp := float(main._sim_speed)
	if not is_equal_approx(sim_sp, 1.0):
		var sp_txt := ("%.1f" % sim_sp) if sim_sp < 1.0 else ("%d" % int(roundf(sim_sp)))
		parts.append("speed=%s" % sp_txt)
	return "?" + "&".join(parts)


func export_soft_contact_json(main: Node, provenance_notice: String) -> String:
	var catalog = main._catalog
	var cfg = main._robot_cfg
	var payload := {
		"schema": "arena-sim/soft-contact-snapshot/1",
		"catalog_sha256": catalog.get_catalog_sha256() if catalog != null else "",
		"robot_config_sha256": main.get_robot_config_sha256(),
		"robot_config": cfg.to_dict() if cfg != null else {},
		"soft_contact_state": main.get_soft_contact_state(),
		"provenance_notice": provenance_notice,
	}
	return JSON.stringify(payload, "  ")


func export_robot_config_json(main: Node) -> String:
	var cfg = main._robot_cfg
	if cfg == null:
		return "{}"
	return JSON.stringify(to_json_safe(cfg.to_dict()), "\t")


func export_save_json(main: Node, provenance_notice: String) -> String:
	var layout = main._layout
	if layout == null:
		return "{}"
	var cfg = main._robot_cfg
	var meta := {
		"robot_config": cfg.to_dict() if cfg != null else {},
		"controller_mode": str(main._controller_mode),
		"hardware_noise_profile": str(main._hardware_noise_profile),
		"physical_exchange": bool(main._physical_exchange),
		"movable_plush": bool(main._movable_plush),
		"visual_tier": str(main._visual_tier),
		"quality_preset": str(main._quality_preset),
		"camera_mode": main.camera_rig.get_mode() if main.camera_rig != null else "orbit",
		"overlay_flags": main.get_overlay_flags(),
		"exploded_factor": float(main._exploded_factor),
		"pit_fixture_enabled": bool(main.get("_pit_fixture_enabled")) if main.get("_pit_fixture_enabled") != null else true,
		"tire_mass_g": float(main.get("_tire_mass_g")) if main.get("_tire_mass_g") != null else 78.0,
		"tire_ground_mu": float(main.get("_tire_ground_mu")) if main.get("_tire_ground_mu") != null else 0.65,
		"g02_tolerance_in": float(main.get("_g02_tolerance_in")) if main.get("_g02_tolerance_in") != null else 0.0,
		"quadrant_reading_mode": str(main.get("_quadrant_reading_mode")) if main.get("_quadrant_reading_mode") != null else "offsets",
		"apriltag_mount_variant": str(main.get("_apriltag_mount_variant")) if main.get("_apriltag_mount_variant") != null else "pit_post",
		"start_trigger_mode": str(main.get("_start_trigger_mode")) if main.get("_start_trigger_mode") != null else "flag_raise",
		"sensed_rl_enabled": bool(main.get("_sensed_rl_enabled")),
		"pico2_firmware_loop_enabled": bool(main.get("_pico2_firmware_loop_enabled")),
		"reflectance_scuff_dropout": bool(main.get("_reflectance_scuff_dropout")),
		"realistic_i2c_tof": bool(main.get("_realistic_i2c_tof")),
		"provenance_notice": provenance_notice,
	}
	return JSON.stringify(to_json_safe(layout.export_save_v1(meta)), "\t")


func import_save_json(main: Node, text: String) -> Dictionary:
	if text.length() > SimImportGuards.MAX_IMPORT_BYTES:
		return {"ok": false, "error": "Save JSON exceeds 10 MiB safety limit"}
	if text.strip_edges().is_empty():
		return {"ok": false, "error": "Save JSON text cannot be empty"}
	var json := JSON.new()
	if json.parse(text) != OK or not (json.data is Dictionary):
		return {"ok": false, "error": "Invalid save JSON at line %d: %s" % [json.get_error_line(), json.get_error_message()]}
	return import_save_dict(main, json.data as Dictionary)


func import_save_dict(main: Node, data: Dictionary) -> Dictionary:
	var imp_res: Dictionary = main._layout.import_save_v1(data, main._catalog)
	if not bool(imp_res.get("ok", false)):
		return {"ok": false, "error": str(imp_res.get("error", "Import failed"))}
	if main.build_mode != null:
		main.build_mode.clear_undo_history()

	var new_world := imp_res.get("world", null) as RulesetWorld
	if new_world != null:
		main._world = new_world
		main._obstacle_preset = new_world.obstacle_preset
	var new_cfg := imp_res.get("robot_config", null) as RobotConfig
	if new_cfg != null:
		main._robot_cfg = new_cfg
	if main.mujoco_bridge != null and main._robot_cfg != null:
		main.mujoco_bridge.update_robot_config(main._robot_cfg)
	if data.has("physical_exchange") and typeof(data["physical_exchange"]) == TYPE_BOOL:
		main._physical_exchange = bool(data["physical_exchange"])
	if data.has("movable_plush") and typeof(data["movable_plush"]) == TYPE_BOOL:
		main._movable_plush = bool(data["movable_plush"])
	if data.has("controller_mode") and str(data["controller_mode"]) in MissionController.VALID_MODES:
		main._controller_mode = str(data["controller_mode"])
	if data.has("hardware_noise_profile") and HardwareNoiseProfile.is_valid_profile(str(data["hardware_noise_profile"])):
		main._hardware_noise_profile = HardwareNoiseProfile.normalize_profile_id(str(data["hardware_noise_profile"]))
	if data.has("visual_tier") and data["visual_tier"] is String:
		main._visual_tier = AssetLibrary.normalize_visual_tier(str(data["visual_tier"]))
		if main._asset_library != null:
			main._asset_library.set_visual_tier(main._visual_tier)
	if data.has("quality_preset") and data["quality_preset"] is String:
		main._quality_preset = str(data["quality_preset"]).strip_edges().to_lower()
	if data.has("overlay_flags") and data["overlay_flags"] is Dictionary:
		var saved_flags: Dictionary = data["overlay_flags"]
		if saved_flags.has("ekf_ghost"):
			main._ekf_ghost_visible = bool(saved_flags["ekf_ghost"])
		if saved_flags.has("sizing_box"):
			main._sizing_box_visible = bool(saved_flags["sizing_box"])
		if main.sensor_overlay != null:
			main.sensor_overlay.set_flags(saved_flags)
	if data.has("exploded_factor") and is_finite_num(data["exploded_factor"]):
		main._exploded_factor = clampf(float(data["exploded_factor"]), 0.0, 1.0)
	if data.has("camera_mode") and str(data["camera_mode"]) in CameraRig.VALID_MODES and main.camera_rig != null:
		main.camera_rig.set_mode(str(data["camera_mode"]))
	if data.has("pit_fixture_enabled"):
		main._pit_fixture_enabled = bool(data["pit_fixture_enabled"])
	if data.has("tire_mass_g") and is_finite_num(data["tire_mass_g"]):
		main._tire_mass_g = clampf(float(data["tire_mass_g"]), 60.0, 160.0)
	if data.has("tire_ground_mu") and is_finite_num(data["tire_ground_mu"]):
		main._tire_ground_mu = clampf(float(data["tire_ground_mu"]), 0.35, 0.90)
	if data.has("g02_tolerance_in") and is_finite_num(data["g02_tolerance_in"]):
		main._g02_tolerance_in = clampf(float(data["g02_tolerance_in"]), 0.0, 1.0)
	if data.has("quadrant_reading_mode"):
		main._quadrant_reading_mode = str(data["quadrant_reading_mode"])
	if data.has("apriltag_mount_variant"):
		main._apriltag_mount_variant = str(data["apriltag_mount_variant"])
	if data.has("start_trigger_mode"):
		main._start_trigger_mode = str(data["start_trigger_mode"])
	if data.has("sensed_rl_enabled"):
		main._sensed_rl_enabled = bool(data["sensed_rl_enabled"])
	if data.has("pico2_firmware_loop_enabled"):
		main._pico2_firmware_loop_enabled = bool(data["pico2_firmware_loop_enabled"])
	if data.has("reflectance_scuff_dropout"):
		main._reflectance_scuff_dropout = bool(data["reflectance_scuff_dropout"])
	if data.has("realistic_i2c_tof"):
		main._realistic_i2c_tof = bool(data["realistic_i2c_tof"])
	if main._world != null and main._catalog != null:
		var rebuilt_w := RulesetWorld.build(
			main._catalog,
			main._world.world_id,
			main._world.divider_variant,
			main._world.wall_thickness_in,
			main._world.seed,
			main._world.obstacle_preset,
			main.build_world_options()
		)
		if rebuilt_w != null:
			main._world = rebuilt_w
	main.clear_virtual_bench_caches()
	if main.mujoco_bridge != null:
		main.mujoco_bridge.update_robot_config(main._robot_cfg)
		main.mujoco_bridge.update_tire_overrides(main._tire_mass_g, main._tire_ground_mu)

	main._rebuild_simulation_state(true, true, true)
	return {
		"ok": true,
		"error": "",
		"world_id": main._world.world_id if main._world != null else "",
		"item_count": main._layout.get_items().size(),
	}


func export_run_telemetry_json(main: Node, provenance_notice: String) -> String:
	var diag: Dictionary = main.get_diagnostics()
	var last_out: Dictionary = main._last_mission_out
	var payload := {
		"schema": "arena-sim/telemetry/1",
		"provenance_notice": provenance_notice,
		"disclaimer": "Synthetic simulation telemetry only — not physical hardware measurements or competition qualification.",
		"world_id": diag.get("world_id", ""),
		"experimental_placeholder": diag.get("experimental_placeholder", false),
		"placeholder_reason": diag.get("placeholder_reason", ""),
		"divider_variant": diag.get("divider_variant", "cad_1x1"),
		"wall_thickness_in": diag.get("wall_thickness_in", 1.0),
		"obstacle_preset": diag.get("obstacle_preset", "single_plush"),
		"seed": diag.get("seed", 100),
		"seed_split": diag.get("seed_split", "eval"),
		"assigned_box": diag.get("assigned_box", 1),
		"box_source": str(diag.get("box_source", "")),
		"catalog_sha256": diag.get("catalog_sha256", ""),
		"controller_mode": diag.get("controller_mode", "classical"),
		"hardware_noise_profile": diag.get("hardware_noise_profile", "nominal"),
		"hardware_noise_realized": diag.get("hardware_noise_realized", {}),
		"physical_exchange": diag.get("physical_exchange", true),
		"movable_plush": diag.get("movable_plush", true),
		"sim_time_s": diag.get("sim_time_s", 0.0),
		"sim_ticks": diag.get("sim_ticks", 0),
		"phase": diag.get("phase", "WAIT_START"),
		"stop_reason": diag.get("stop_reason", ""),
		"stall_recoveries": diag.get("stall_recoveries", 0),
		"laps": diag.get("laps", 0),
		"pose_in": diag.get("pose_in", [0.0, 0.0, 0.0]),
		"ekf_pose_in": diag.get("ekf_pose_in", [0.0, 0.0, 0.0]),
		"score_breakdown": diag.get("score_breakdown", {}),
		"ekf_errors": diag.get("ekf_errors", {}),
		"events": last_out.get("events", {}),
		"band_crossings": last_out.get("band_crossings", []),
		"gates": diag.get("gates", {}),
		"robot_config": diag.get("robot_config", {}),
		"robot_config_sha256": diag.get("robot_config_sha256", ""),
		"custom_policy_meta": diag.get("custom_policy_meta", {}),
		"clearance_warnings": diag.get("clearance_warnings", []),
		"clearance_margins": diag.get("clearance_margins", {}),
		"soft_contact_state": diag.get("soft_contact_state", {}),
		"session_run_history": main._run_history.duplicate(true),
	}
	return JSON.stringify(to_json_safe(payload), "\t")


func _apply_parsed_caliper_or_bench(main: Node, parsed: Dictionary, notify_ui: bool = true) -> Dictionary:
	if not bool(parsed.get("ok", false)):
		return parsed
	var r_patch: Dictionary = (parsed.get("robot_patch", {}) as Dictionary).duplicate(true)
	var motor_cal_d: Dictionary = parsed.get("motor_calibration", {}) as Dictionary
	if motor_cal_d.has("robot_config_patch") and (motor_cal_d["robot_config_patch"] is Dictionary):
		var lr_p := motor_cal_d["robot_config_patch"] as Dictionary
		for lr_k in lr_p.keys():
			r_patch[lr_k] = lr_p[lr_k]
	var obs_sz: Variant = parsed.get("obstacle_size_in", null)
	if not r_patch.is_empty():
		var p_res: Dictionary = main.apply_robot_patch(r_patch)
		if not bool(p_res.get("ok", false)):
			return p_res
	var obs_updated := 0
	if obs_sz is Vector2:
		var osz := obs_sz as Vector2
		var o_res: Dictionary = main.resize_all_obstacles(osz.x, osz.y, false)
		if bool(o_res.get("ok", false)):
			obs_updated = int(o_res.get("updated_count", 0))
	var cfg = main._robot_cfg
	var out := {
		"ok": true,
		"schema": str(parsed.get("schema", "")),
		"source_kind": str(parsed.get("source_kind", parsed.get("schema", ""))),
		"summary": str(parsed.get("summary", "")),
		"robot_patch": r_patch,
		"motor_calibration": motor_cal_d,
		"obstacles_updated": obs_updated,
		"gates": cfg.evaluate_gates() if cfg != null else {},
		"robot_config": cfg.to_dict() if cfg != null else {},
	}
	if notify_ui and main.hud != null:
		main.hud.show_toast("Imported %s (%s)." % [str(parsed.get("schema", "bench")), str(parsed.get("summary", "applied"))], false)
	return out


func import_caliper_bench_json(main: Node, text: String, notify_ui: bool = true) -> Dictionary:
	var parsed := HardwareBridge.parse_caliper_or_bench_json(text, main._robot_cfg)
	return _apply_parsed_caliper_or_bench(main, parsed, notify_ui)


func import_caliper_bench_parsed(main: Node, parsed_data: Variant, notify_ui: bool = true) -> Dictionary:
	var parsed := HardwareBridge.parse_caliper_or_bench_parsed(parsed_data, main._robot_cfg)
	return _apply_parsed_caliper_or_bench(main, parsed, notify_ui)


static func _normalize_import_opts(raw: Dictionary) -> Dictionary:
	var out := raw.duplicate(false)
	var aliases := {
		"suppressErrorToast": "suppress_error_toast",
		"notifyUi": "notify_ui",
		"oversizedBytes": "oversized_bytes",
		"applySuggestedTrack": "apply_suggested_track",
		"referenceYawDeg": "reference_yaw_deg",
	}
	for camel in aliases.keys():
		var snake := str(aliases[camel])
		if out.has(camel) and (not out.has(snake) or out[snake] == null):
			out[snake] = out[camel]
	return out


static func _opt_bool(opts: Dictionary, key: String, default_val: bool) -> bool:
	if opts.has(key) and opts[key] is bool:
		return opts[key] as bool
	return default_val


static func _e03_display_summary(out: Dictionary, has_fault_or_gap: bool) -> String:
	if has_fault_or_gap:
		var ws := str(out.get("warning_summary", "")).strip_edges()
		if not ws.is_empty():
			return ws
	return str(out.get("summary", "ok"))


func import_e03_drive_jsonl(main: Node, text: String = "", opts: Dictionary = {}) -> Dictionary:
	if text.length() > SimImportGuards.MAX_IMPORT_BYTES:
		return {"ok": false, "error": "Import file exceeds 10 MiB safety limit"}
	var norm_opts := _normalize_import_opts(opts)
	var cfg = main._robot_cfg
	var res := HardwareBridge.analyze_e03_drive_jsonl(text, cfg, norm_opts)
	if not bool(res.get("ok", false)):
		return res
	var suppress_error_toast := _opt_bool(norm_opts, "suppress_error_toast", false)
	var notify_ui := _opt_bool(norm_opts, "notify_ui", true)
	var req_apply := _opt_bool(norm_opts, "apply_suggested_track", false)
	var safety_d: Dictionary = res.get("safety", {}) as Dictionary
	var estop_trig := bool(safety_d.get("estop_triggered", false))
	var stop_reasons: Array = safety_d.get("stop_reasons", []) as Array
	var stop_reason_overflow := int(safety_d.get("stop_reason_overflow", 0))
	var seq_gaps := int(res.get("seq_gaps", 0))
	var has_fault_or_gap := estop_trig or not stop_reasons.is_empty() or stop_reason_overflow > 0 or seq_gaps > 0
	var applied_track := false
	var track_apply_reason := "not_requested"
	var track_apply_error := ""
	if req_apply:
		# Keep metrics from interrupted trials for diagnosis, but don't apply their fit.
		if has_fault_or_gap:
			track_apply_reason = "fault_or_gap"
		elif not res.has("suggested_track_mm"):
			track_apply_reason = "no_suggested_track"
		else:
			var sug := float(res["suggested_track_mm"])
			if not is_finite(sug) or sug < 120.0 or sug > 260.0:
				track_apply_reason = "out_of_range"
			else:
				var p_res: Dictionary = main.apply_robot_patch({"track_mm": sug})
				applied_track = bool(p_res.get("ok", false))
				if applied_track:
					track_apply_reason = "applied"
				else:
					track_apply_reason = "patch_rejected"
					track_apply_error = SimImportGuards.sanitize_echo_token(str(p_res.get("error", "patch rejected")))
	var out := res.duplicate(true)
	out["apply_requested"] = req_apply
	out["applied_suggested_track"] = applied_track
	out["track_apply_reason"] = track_apply_reason
	out["track_apply_error"] = track_apply_error
	out["has_fault_or_gap"] = has_fault_or_gap
	var stored := out.duplicate(true)
	stored.erase("robot_config")
	main._last_virtual_e03_analysis = stored
	main._virtual_e03_rev += 1
	out["robot_config"] = main._robot_cfg.to_dict() if main._robot_cfg != null else {}
	main._refresh_overlays_and_hud(true)
	if notify_ui and main.hud != null:
		if has_fault_or_gap and suppress_error_toast:
			main.hud.hide_toast()
		else:
			var display_summ := _e03_display_summary(out, has_fault_or_gap)
			main.hud.show_toast(
				"Analyzed E03 DRIVE log (Swap Parts → Bench Fit Editor): %s" % display_summ,
				has_fault_or_gap
			)
	return out


func _notify_auto_import_ui(
	main: Node,
	msg: String,
	filename: String = "",
	show_toast_flag: bool = true,
	is_error_tone: bool = false,
	hide_stale_toast: bool = false
) -> void:
	if main.hud == null:
		return
	var prefix := ("[%s] " % filename) if not filename.is_empty() else ""
	var full_msg := prefix + msg
	main.hud.set_save_status_text(full_msg, is_error_tone)
	if show_toast_flag:
		main.hud.show_toast(full_msg, is_error_tone)
	elif hide_stale_toast:
		main.hud.hide_toast()


func _reject_auto_import(
	main: Node,
	detected_kind: String,
	base_name: String,
	err_msg: String,
	notify_ui: bool,
	suppress_error_toast: bool
) -> Dictionary:
	if notify_ui:
		_notify_auto_import_ui(
			main,
			"Rejected: %s" % err_msg,
			base_name,
			not suppress_error_toast,
			true,
			suppress_error_toast
		)
	return {
		"ok": false,
		"detected_kind": detected_kind,
		"detected_kind_label": str(AUTO_IMPORT_KIND_LABELS.get(detected_kind, detected_kind)),
		"filename": base_name,
		"error": err_msg,
	}


func import_auto_detect_file_path(main: Node, path: String, opts: Dictionary = {}) -> Dictionary:
	var clean_path := path.strip_edges()
	var base_name := SimImportGuards.sanitize_echo_token(clean_path.get_file())
	var norm_opts := _normalize_import_opts(opts)
	var suppress_error_toast := _opt_bool(norm_opts, "suppress_error_toast", false)
	var notify_ui := _opt_bool(norm_opts, "notify_ui", true)
	if main == null or not main.has_method("import_auto_detect_text"):
		return {
			"ok": false,
			"detected_kind": "io_error",
			"detected_kind_label": str(AUTO_IMPORT_KIND_LABELS.get("io_error", "io_error")),
			"filename": base_name,
			"error": "Main importer unavailable",
		}
	if clean_path.is_empty():
		return _reject_auto_import(main, "io_error", base_name, "File path cannot be empty", notify_ui, suppress_error_toast)
	var f := FileAccess.open(clean_path, FileAccess.READ)
	if f == null:
		var open_err := FileAccess.get_open_error()
		var err_open := "Unable to open selected file (%s): %s" % [error_string(open_err), base_name]
		return _reject_auto_import(main, "io_error", base_name, err_open, notify_ui, suppress_error_toast)
	var file_len := int(f.get_length())
	if file_len > SimImportGuards.MAX_IMPORT_BYTES:
		f.close()
		return _reject_auto_import(main, "oversized", base_name, "Import file exceeds 10 MiB safety limit", notify_ui, suppress_error_toast)
	var raw_bytes := f.get_buffer(file_len)
	f.close()
	var raw_text := raw_bytes.get_string_from_utf8().trim_prefix("\uFEFF")
	return main.import_auto_detect_text(raw_text, clean_path, norm_opts)


func import_auto_detect_text(
	main: Node,
	text: String,
	filename: String = "",
	opts_or_notify: Variant = {},
	extra_opts: Dictionary = {}
) -> Dictionary:
	var base_name := SimImportGuards.sanitize_echo_token(filename.get_file())
	var raw_opts: Dictionary = extra_opts if (opts_or_notify is bool) else (opts_or_notify as Dictionary if (opts_or_notify is Dictionary) else {})
	var norm_opts := _normalize_import_opts(raw_opts)
	var default_notify := (opts_or_notify as bool) if (opts_or_notify is bool) else true
	var suppress_error_toast := _opt_bool(norm_opts, "suppress_error_toast", false)
	var eff_notify_ui := _opt_bool(norm_opts, "notify_ui", default_notify)
	var ov_raw: Variant = norm_opts.get("oversized_bytes", 0)
	var oversized_bytes := int(round(float(ov_raw))) if ((ov_raw is int) or ((ov_raw is float) and is_finite(float(ov_raw)))) else 0
	if text.length() > SimImportGuards.MAX_IMPORT_BYTES or (text.is_empty() and oversized_bytes > SimImportGuards.MAX_IMPORT_BYTES):
		return _reject_auto_import(main, "oversized", base_name, "Import file exceeds 10 MiB safety limit", eff_notify_ui, suppress_error_toast)
	var cleaned := text.trim_prefix("\uFEFF").strip_edges()
	if cleaned.is_empty():
		return _reject_auto_import(main, "empty", base_name, "Import file or text cannot be empty", eff_notify_ui, suppress_error_toast)

	var detected_kind := ""
	var parsed_root: Variant = null
	var jp := JSON.new()
	if jp.parse(cleaned) == OK:
		var parsed: Variant = jp.data
		if parsed is Array:
			detected_kind = "motor_calibration_v1"
			parsed_root = parsed
		elif parsed is Dictionary:
			var d := parsed as Dictionary
			var raw_sch: Variant = d.get("schema", "")
			var sch := (raw_sch as String).strip_edges() if raw_sch is String else ""
			if sch == "arena-sim/save/1":
				detected_kind = "arena_sim_save"
				parsed_root = d
			elif sch == "arena-sim/replay/1":
				detected_kind = "arena_sim_replay"
				parsed_root = d
			elif sch == "rl-policy/1" or sch == "rl-policy/2":
				detected_kind = "rl_policy"
				parsed_root = d
			elif (
				sch == HardwareBridge.CALIPER_BENCH_SCHEMA
				or sch == HardwareBridge.MOTOR_CALIBRATION_SCHEMA
				or d.has("left")
				or d.has("right")
				or d.has("k_rpm_per_duty")
			):
				detected_kind = "caliper_or_motor_bench"
				parsed_root = d
			elif sch.is_empty() and HardwareBridge.is_telemetry_v1_record(d) and (str(d.get("log", "")) == "mission" or d.has("mode") or d.has("cmd") or d.has("duty_l")):
				detected_kind = HardwareBridge.classify_telemetry_jsonl(cleaned)
			else:
				var safe_sch := SimImportGuards.sanitize_echo_token(sch)
				var expected_list := "arena-sim/save/1, arena-sim/replay/1, rl-policy/1|2, caliper-bench/1, or motor-calibration/v1"
				var sch_err := (
					"Missing 'schema' field in JSON object for auto-import (expected %s)" % expected_list
					if safe_sch.is_empty()
					else "Unsupported JSON schema '%s' for auto-import (expected %s)" % [safe_sch, expected_list]
				)
				d = {}
				parsed = null
				jp = null
				return _reject_auto_import(main, "unknown", base_name, sch_err, eff_notify_ui, suppress_error_toast)
		else:
			parsed = null
			jp = null
			return _reject_auto_import(
				main,
				"unknown",
				base_name,
				"JSON root must be an object or motor-calibration array",
				eff_notify_ui,
				suppress_error_toast
			)
		parsed = null
	else:
		detected_kind = HardwareBridge.classify_telemetry_jsonl(cleaned)
	jp = null

	var sub_importer_toasted := false
	var res: Dictionary = {}
	if not detected_kind.is_empty():
		match detected_kind:
			"motor_calibration_v1", "caliper_or_motor_bench":
				res = import_caliper_bench_parsed(main, parsed_root, eff_notify_ui)
				sub_importer_toasted = eff_notify_ui and bool(res.get("ok", false))
			"arena_sim_save":
				res = import_save_dict(main, parsed_root as Dictionary)
			"arena_sim_replay":
				res = main._replay_ghost.import_replay_dict(main, parsed_root as Dictionary, eff_notify_ui)
				sub_importer_toasted = eff_notify_ui and bool(res.get("ok", false))
			"rl_policy":
				if main._mission == null:
					res = {"ok": false, "error": "MissionController unavailable"}
				else:
					res = main._finalize_loaded_rl_policy(main._mission.load_custom_policy_dict(parsed_root as Dictionary))
			"mission_log_v1":
				res = main.import_mission_log_jsonl(cleaned, eff_notify_ui)
				sub_importer_toasted = eff_notify_ui and bool(res.get("ok", false))
			"e03_drive_jsonl":
				res = import_e03_drive_jsonl(main, cleaned, {"suppress_error_toast": suppress_error_toast, "notify_ui": eff_notify_ui})
				sub_importer_toasted = eff_notify_ui and bool(res.get("ok", false))
			"e02_telemetry_jsonl":
				res = _apply_parsed_caliper_or_bench(main, HardwareBridge.apply_e02_telemetry_jsonl(cleaned, main._robot_cfg), eff_notify_ui)
				sub_importer_toasted = eff_notify_ui and bool(res.get("ok", false))
	parsed_root = null

	if detected_kind.is_empty():
		return _reject_auto_import(
			main,
			"unknown",
			base_name,
			"Unrecognized JSON or JSONL file format (expected save, replay, rl-policy, caliper/motor-cal, E02 BENCH JSONL, E03 DRIVE JSONL, or mission-log-v1)",
			eff_notify_ui,
			suppress_error_toast
		)

	var kind_lbl := str(AUTO_IMPORT_KIND_LABELS.get(detected_kind, detected_kind))
	var out := res.duplicate(true)
	out["detected_kind"] = detected_kind
	out["detected_kind_label"] = kind_lbl
	out["filename"] = base_name
	if eff_notify_ui:
		var ok := bool(out.get("ok", false))
		var has_fault_or_gap := bool(out.get("has_fault_or_gap", false))
		var is_err_tone := (not ok) or has_fault_or_gap
		var show_t := (not sub_importer_toasted) and ((not is_err_tone) or (not suppress_error_toast))
		var hide_stale := suppress_error_toast and is_err_tone
		if ok:
			var status_msg := "Auto-imported %s cleanly." % kind_lbl
			if detected_kind == "e03_drive_jsonl":
				var track_tag := "[track applied]" if bool(out.get("applied_suggested_track", false)) else "[display-only]"
				var display_summ := _e03_display_summary(out, has_fault_or_gap)
				status_msg = "Auto-imported %s %s (Swap Parts → Bench Fit Editor): %s" % [
					kind_lbl,
					track_tag,
					display_summ,
				]
			_notify_auto_import_ui(main, status_msg, base_name, show_t, has_fault_or_gap, hide_stale)
		else:
			_notify_auto_import_ui(
				main,
				"Rejected %s: %s" % [kind_lbl, str(out.get("error", "import failed"))],
				base_name,
				show_t,
				true,
				hide_stale
			)
	return out


func export_caliper_bench_json(main: Node) -> String:
	var obs_sz := Vector2(5.0, 4.2)
	if main._layout != null:
		var obs_list: Array = main._layout.get_plush_obstacles()
		if not obs_list.is_empty():
			var o0: Dictionary = obs_list[0]
			obs_sz = Vector2(float(o0.get("length_in", 5.0)), float(o0.get("width_in", 4.2)))
	return HardwareBridge.format_caliper_bench_json(main._robot_cfg, obs_sz)


func export_pico2_config_py(main: Node) -> String:
	var cat_sha: String = main._catalog.get_catalog_sha256() if main._catalog != null else ""
	return HardwareBridge.format_pico2_config_py(main._robot_cfg, str(main._hardware_noise_profile), cat_sha)


func export_firmware_params_json(main: Node) -> String:
	var cat_sha: String = main._catalog.get_catalog_sha256() if main._catalog != null else ""
	var payload := HardwareBridge.build_firmware_params_v1(main._robot_cfg, str(main._hardware_noise_profile), cat_sha)
	return JSON.stringify(to_json_safe(payload), "\t")


func export_fabrication_zip_bytes(main: Node) -> PackedByteArray:
	var cat_sha: String = main._catalog.get_catalog_sha256() if main._catalog != null else ""
	return HardwareBridge.build_fabrication_zip_bytes(main._robot_cfg, str(main._hardware_noise_profile), cat_sha)


func export_fabrication_zip_base64(main: Node) -> String:
	var cat_sha: String = main._catalog.get_catalog_sha256() if main._catalog != null else ""
	return HardwareBridge.build_fabrication_zip_base64(main._robot_cfg, str(main._hardware_noise_profile), cat_sha)


func export_pico2_flash_bundle_zip_bytes(main: Node, include_rl_policy: bool = false) -> PackedByteArray:
	var cat_sha: String = main._catalog.get_catalog_sha256() if main._catalog != null else ""
	return HardwareBridge.build_pico2_flash_bundle_zip_bytes(
		main._world,
		main._robot_cfg,
		main._mission,
		str(main._hardware_noise_profile),
		cat_sha,
		include_rl_policy
	)


func export_pico2_flash_bundle_zip_base64(main: Node, include_rl_policy: bool = false) -> String:
	var cat_sha: String = main._catalog.get_catalog_sha256() if main._catalog != null else ""
	return HardwareBridge.build_pico2_flash_bundle_zip_base64(
		main._world,
		main._robot_cfg,
		main._mission,
		str(main._hardware_noise_profile),
		cat_sha,
		include_rl_policy
	)


func run_virtual_e02_e03_bench(main: Node, opts: Dictionary = {}) -> Dictionary:
	return HardwareBridge.run_virtual_e02_e03_bench(main._robot_cfg, opts)


func run_virtual_bench_preflight(main: Node, opts: Dictionary = {}) -> Dictionary:
	return HardwareBridge.run_virtual_bench_preflight(main._world, main._robot_cfg, main._mission, opts)


const VAULT_STORAGE_KEY: String = "arena_sim_vault_v1"

func build_workspace_vault_dict(main: Node, provenance_notice: String) -> Dictionary:
	var snaps: Array = []
	var sel_id := ""
	if main._batch_cem != null:
		snaps = main._batch_cem.export_cem_snapshots_for_vault()
		sel_id = str(main._batch_cem.selected_cem_snapshot_id)
	elif main.has_method("list_browser_cem_snapshots"):
		snaps = main.list_browser_cem_snapshots()
	return {
		"schema": "arena-sim/browser-vault/1",
		"save_json": export_save_json(main, provenance_notice),
		"run_history": main._run_history.duplicate(true),
		"caliper_bench_json": export_caliper_bench_json(main),
		"cem_snapshots": snaps,
		"selected_cem_snapshot_id": sel_id,
	}


func serialize_workspace_vault_json(main: Node, provenance_notice: String) -> String:
	return JSON.stringify(to_json_safe(build_workspace_vault_dict(main, provenance_notice)), "\t")


func apply_workspace_vault_dict(main: Node, vault: Dictionary) -> Dictionary:
	if vault.is_empty():
		return {"ok": false, "error": "Empty workspace vault"}
	var save_txt := str(vault.get("save_json", ""))
	if not save_txt.is_empty():
		var imp := import_save_json(main, save_txt)
		if not bool(imp.get("ok", false)):
			return imp
	var rh_raw: Variant = vault.get("run_history", [])
	if rh_raw is Array:
		main._run_history.clear()
		for item in (rh_raw as Array):
			if item is Dictionary:
				main._run_history.append((item as Dictionary).duplicate(true))
	var restored_snaps := 0
	if main._batch_cem != null and vault.has("cem_snapshots"):
		restored_snaps = main._batch_cem.restore_cem_snapshots_from_vault(
			main,
			vault.get("cem_snapshots", []),
			str(vault.get("selected_cem_snapshot_id", ""))
		)
	var cal_txt := str(vault.get("caliper_bench_json", ""))
	return {
		"ok": true,
		"restored_runs": main._run_history.size(),
		"restored_snapshots": restored_snaps,
		"has_caliper_json": not cal_txt.is_empty(),
	}


func restore_workspace_vault_json(main: Node, raw_json: String) -> Dictionary:
	if raw_json.strip_edges().is_empty():
		return {"ok": false, "error": "No saved workspace vault data found"}
	var json := JSON.new()
	if json.parse(raw_json) != OK or not (json.data is Dictionary):
		return {"ok": false, "error": "Invalid workspace vault JSON"}
	return apply_workspace_vault_dict(main, json.data as Dictionary)


static func build_local_storage_save_js(payload_json: String, storage_key: String = VAULT_STORAGE_KEY) -> String:
	var key_q := JSON.stringify(storage_key)
	var val_q := JSON.stringify(payload_json)
	return "(function(){ try { if (!window.localStorage) { return JSON.stringify({ok:false,blocked:true,error:'unavailable'}); } window.localStorage.setItem(%s, %s); return JSON.stringify({ok:true,blocked:false,bytes:%d}); } catch (_e) { return JSON.stringify({ok:false,blocked:true,error:String(_e)}); } })()" % [key_q, val_q, payload_json.length()]


static func build_local_storage_load_js(storage_key: String = VAULT_STORAGE_KEY) -> String:
	var key_q := JSON.stringify(storage_key)
	return "(function(){ try { if (!window.localStorage) { return JSON.stringify({ok:false,blocked:true,data:''}); } var v = window.localStorage.getItem(%s); return JSON.stringify({ok:true,blocked:false,exists:(v!==null && v!==''),data:(v||'')}); } catch (_e) { return JSON.stringify({ok:false,blocked:true,exists:false,data:'',error:String(_e)}); } })()" % [key_q]


static func build_local_storage_clear_js(storage_key: String = VAULT_STORAGE_KEY) -> String:
	var key_q := JSON.stringify(storage_key)
	return "(function(){ try { if (!window.localStorage) { return JSON.stringify({ok:false,blocked:true}); } window.localStorage.removeItem(%s); return JSON.stringify({ok:true,blocked:false}); } catch (_e) { return JSON.stringify({ok:false,blocked:true,error:String(_e)}); } })()" % [key_q]


static func build_local_storage_has_js(storage_key: String = VAULT_STORAGE_KEY) -> String:
	var key_q := JSON.stringify(storage_key)
	return "(function(){ try { if (!window.localStorage) { return false; } var v = window.localStorage.getItem(%s); return (v !== null && v !== ''); } catch (_e) { return false; } })()" % [key_q]


func maybe_record_run_history(main: Node, max_run_history: int) -> void:
	if bool(main._run_recorded_this_match) or int(main._sim_ticks) <= 0 or main._mission == null:
		return
	var last_out: Dictionary = main._last_mission_out
	var ph := str(last_out.get("phase", ""))
	if not (ph in ["DONE", "STOPPED"]):
		return
	main._run_recorded_this_match = true
	main._run_history_seq = int(main._run_history_seq) + 1
	var sc: Dictionary = last_out.get("score_breakdown", {})
	var wc_arr: Array = sc.get("wall_contacts", [0, 0, 0])
	var vc_arr: Array = sc.get("vehicle_contacts", [0, 0, 0])
	var w_laps := 0
	var v_laps := 0
	for c in wc_arr:
		if int(c) > 0:
			w_laps += 1
	for c in vc_arr:
		if int(c) > 0:
			v_laps += 1
	var world = main._world
	var cfg = main._robot_cfg
	var rec := {
		"run_num": int(main._run_history_seq),
		"world_id": world.world_id if world != null else "",
		"obstacle_preset": str(main._obstacle_preset),
		"seed": world.seed if world != null else 100,
		"controller_mode": str(main._controller_mode),
		"chassis_id": cfg.chassis_id if cfg != null else "square_10in",
		"mechanism_id": cfg.mechanism_id if cfg != null else "fork_and_54mm_gate",
		"track_mm": snappedf(cfg.track_mm, 0.1) if cfg != null else 190.0,
		"phase": ph,
		"stop_reason": str(last_out.get("stop_reason", "")),
		"sim_time_s": snappedf(float(main._sim_time_s), 0.1),
		"laps": int(last_out.get("laps", 0)),
		"total_pts": int(sc.get("total_pts", 0)),
		"park_overlap_pct": int(roundf(float(sc.get("park_overlap_frac", 0.0)) * 100.0)),
		"wall_contact_laps": w_laps,
		"vehicle_contact_laps": v_laps,
		"line_violations": int(sc.get("line_violations", 0)),
		"stall_recoveries": int(last_out.get("stall_recoveries", 0)),
		"min_wall_clearance_in": float((last_out.get("clearance_margins", {}) as Dictionary).get("min_wall_in", -1.0)),
		"min_veh_clearance_in": float((last_out.get("clearance_margins", {}) as Dictionary).get("min_veh_in", -1.0)),
	}
	main._run_history.append(rec)
	if main._run_history.size() > max_run_history:
		main._run_history.remove_at(0)
	var cached_g: Dictionary = main._build_current_replay_ghost_dict("completed", "")
	if not cached_g.is_empty():
		main._last_completed_ghost = cached_g
	if main.hud != null and not bool(main._headless_stepping):
		var pts_i := int(rec["total_pts"])
		var t_s := float(rec["sim_time_s"])
		if ph == "DONE":
			var ov_pct := int(rec["park_overlap_pct"])
			var bonus_txt := ", +30 speed bonus" if int(sc.get("speed_bonus_pts", 0)) > 0 else ""
			var perf_txt := " (PERFECT 390!)" if pts_i >= 390 else ""
			main.hud.show_toast("Match DONE — %d/390 pts%s in %.1fs (Park %d%%%s)." % [pts_i, perf_txt, t_s, ov_pct, bonus_txt], false)
		else:
			var sr := str(rec["stop_reason"])
			var sr_txt := (" (%s)" % sr) if not sr.is_empty() else ""
			main.hud.show_toast("Match STOPPED%s — %d/390 pts at %.1fs." % [sr_txt, pts_i, t_s], true)


func build_minimap_data(main: Node) -> Dictionary:
	var rig = main.robot_rig
	var arena = main.arena_builder
	var overlay = main.sensor_overlay
	var layout = main._layout
	var world = main._world
	var cfg = main._robot_cfg
	var last_out: Dictionary = main._last_mission_out
	var pose_v: Vector3 = rig.get_pose_in() if (rig != null and is_instance_valid(rig)) else Vector3.ZERO
	var ekf_p: Vector3 = main._get_active_ekf_pose_in(pose_v)
	var obs_arr: Array[Dictionary] = []
	if arena != null:
		for po in arena.get_live_plush_obstacles():
			if po is Dictionary:
				var d: Dictionary = po as Dictionary
				obs_arr.append({
					"x": snappedf(float(d.get("cx_in", 0.0)), 0.1),
					"y": snappedf(float(d.get("cy_in", 0.0)), 0.1),
					"l": snappedf(float(d.get("length_in", 5.0)), 0.1),
					"w": snappedf(float(d.get("width_in", 4.2)), 0.1),
					"yaw": snappedf(float(d.get("yaw_rad", 0.0)), 0.01),
				})
	var hum_arr: Array[Dictionary] = []
	if layout != null:
		for hd in layout.get_human_discs():
			if hd is Dictionary:
				var hdict: Dictionary = hd as Dictionary
				hum_arr.append({
					"x": snappedf(float(hdict.get("cx_in", 0.0)), 0.1),
					"y": snappedf(float(hdict.get("cy_in", 0.0)), 0.1),
					"r": snappedf(float(hdict.get("radius_in", 5.0)), 0.1),
				})
	var sv_arr: Array[Dictionary] = []
	var raw_sv: Variant = last_out.get("sensed_vehicles", [])
	var ctrl_m_str := str(main._controller_mode)
	var show_sensed_clusters := (ctrl_m_str == "sensed_recovery") or (bool(main.get("_sensed_rl_enabled")) and MissionController._is_rl_mode(ctrl_m_str))
	if raw_sv is Array and show_sensed_clusters:
		for sv in (raw_sv as Array):
			if sv is Dictionary:
				var sd: Dictionary = sv as Dictionary
				sv_arr.append({
					"x": snappedf(float(sd.get("cx_in", 0.0)), 0.1),
					"y": snappedf(float(sd.get("cy_in", 0.0)), 0.1),
					"l": snappedf(float(sd.get("length_in", 5.0)), 0.1),
					"w": snappedf(float(sd.get("width_in", 4.2)), 0.1),
					"yaw": snappedf(float(sd.get("yaw_rad", 0.0)), 0.01),
				})
	var plan_arr: Array = []
	var raw_plan: Variant = last_out.get("planned_path_in", last_out.get("planned_path", PackedVector2Array()))
	if raw_plan is PackedVector2Array:
		var pp: PackedVector2Array = raw_plan as PackedVector2Array
		var p_step := maxi(1, int(ceilf(float(pp.size()) / 48.0)))
		for i in range(0, pp.size(), p_step):
			plan_arr.append([snappedf(pp[i].x, 0.1), snappedf(pp[i].y, 0.1)])
	var trail_arr: Array = []
	var ekf_trail_arr: Array = []
	var pins_arr: Array[Dictionary] = []
	if overlay != null:
		var tp: PackedVector2Array = overlay.get_trail_points()
		var t_step := maxi(1, int(ceilf(float(tp.size()) / 64.0)))
		for i in range(0, tp.size(), t_step):
			trail_arr.append([snappedf(tp[i].x, 0.1), snappedf(tp[i].y, 0.1)])
		if bool(main._ekf_ghost_visible) or bool(main._replay_active):
			var etp: PackedVector2Array = overlay.get_ekf_trail_points()
			var et_step := maxi(1, int(ceilf(float(etp.size()) / 64.0)))
			for i in range(0, etp.size(), et_step):
				ekf_trail_arr.append([snappedf(etp[i].x, 0.1), snappedf(etp[i].y, 0.1)])
		var raw_pins: Array = overlay.get_contact_pins()
		var start_p := maxi(0, raw_pins.size() - 40)
		for i in range(start_p, raw_pins.size()):
			var pin: Dictionary = raw_pins[i]
			var pv: Vector2 = pin.get("pos", Vector2.ZERO) as Vector2
			pins_arr.append({"x": snappedf(pv.x, 0.1), "y": snappedf(pv.y, 0.1), "kind": str(pin.get("kind", "vehicle"))})
	var ref_ghost_trail_arr: Array = []
	var ref_ghost_pose_arr: Array = []
	var ref_ghost_rad_in: float = 4.25
	var ref_ghost: Dictionary = main._reference_ghost
	if bool(main._reference_ghost_visible) and not ref_ghost.is_empty():
		var rg_pts: PackedVector2Array = ref_ghost.get("trail_points", PackedVector2Array()) as PackedVector2Array
		var rg_step := maxi(1, int(ceilf(float(rg_pts.size()) / 64.0)))
		for i in range(0, rg_pts.size(), rg_step):
			ref_ghost_trail_arr.append([snappedf(rg_pts[i].x, 0.1), snappedf(rg_pts[i].y, 0.1)])
		var active_t_mm := float(main._replay_play_time_s) if bool(main._replay_active) else float(main._sim_time_s)
		var matched_mm := MatchReplay.sample_ghost_at_time(ref_ghost, active_t_mm)
		if matched_mm.has("pose_in") and matched_mm["pose_in"] is Vector3:
			var gp_mm: Vector3 = matched_mm["pose_in"] as Vector3
			ref_ghost_pose_arr = [snappedf(gp_mm.x, 0.1), snappedf(gp_mm.y, 0.1), snappedf(gp_mm.z, 0.01)]
		var rg_ch := str(ref_ghost.get("chassis_id", ""))
		var rg_w_def := 8.5 if rg_ch.contains("8_5") else 10.0
		ref_ghost_rad_in = 0.5 * float(ref_ghost.get("chassis_width_in", rg_w_def))
	var sc_d: Dictionary = last_out.get("score_breakdown", {}) as Dictionary
	var pit_div_out: Dictionary = to_json_safe(world.pit_divider_in) if world != null else {}
	var ctr_div_out: Dictionary = to_json_safe(world.center_divider_in) if world != null else {}
	if world != null and world.g02_tolerance_in > 0.0:
		for pb in world.get_physical_barriers_readonly():
			if pb is Dictionary:
				var pbd := pb as Dictionary
				var pb_id := str(pbd.get("id", ""))
				if pb_id == "pit_divider":
					pit_div_out = to_json_safe(pbd)
				elif pb_id == "center_divider":
					ctr_div_out = to_json_safe(pbd)
	var parked_flag := bool(sc_d.get("parked", false)) or int(sc_d.get("park_pts", 0)) > 0 or (str(last_out.get("phase", "")) == "DONE" and float(sc_d.get("park_overlap_frac", 0.0)) >= 0.5)
	return {
		"robot_pose": [snappedf(pose_v.x, 0.1), snappedf(pose_v.y, 0.1), snappedf(pose_v.z, 0.01)],
		"ekf_pose": [snappedf(ekf_p.x, 0.1), snappedf(ekf_p.y, 0.1), snappedf(ekf_p.z, 0.01)],
		"chassis_shape": cfg.chassis_shape if cfg != null else "square",
		"chassis_w_in": snappedf(cfg.chassis_width_in, 0.05) if cfg != null else 10.0,
		"chassis_l_in": snappedf(cfg.chassis_length_in, 0.05) if cfg != null else 10.0,
		"assigned_box": int(last_out.get("assigned_box", last_out.get("resolved_box", world.assigned_box if world != null else 1))),
		"box_source": str(last_out.get("box_source", "")),
		"parked": parked_flag,
		"direction": world.direction if world != null else "ccw",
		"obstacles": obs_arr,
		"human_discs": hum_arr,
		"sensed_vehicles": sv_arr,
		"planned_path": plan_arr,
		"driven_trail": trail_arr,
		"ekf_trail": ekf_trail_arr,
		"reference_ghost_trail": ref_ghost_trail_arr,
		"reference_ghost_pose": ref_ghost_pose_arr,
		"reference_ghost_radius_in": snappedf(ref_ghost_rad_in, 0.02),
		"contact_pins": pins_arr,
		"pit_fixture_enabled": world.pit_fixture_enabled if world != null else true,
		"checker_band": to_json_safe(world.checker_band_in) if world != null else {},
		"pit_boxes": to_json_safe(world.pit_boxes_in) if world != null else {},
		"start_box": to_json_safe(world.start_box_in) if world != null else {},
		"pit_divider": pit_div_out,
		"center_divider": ctr_div_out,
	}


static func is_finite_num(v: Variant) -> bool:
	return (typeof(v) == TYPE_INT or typeof(v) == TYPE_FLOAT) and is_finite(float(v))


static func to_json_safe(v: Variant) -> Variant:
	if v is Vector3:
		var vec := v as Vector3
		return [vec.x, vec.y, vec.z]
	if v is Vector2:
		var vec2 := v as Vector2
		return [vec2.x, vec2.y]
	if v is PackedVector2Array:
		var out_pv2: Array = []
		for p in (v as PackedVector2Array):
			out_pv2.append([p.x, p.y])
		return out_pv2
	if v is Color:
		return (v as Color).to_html(true)
	if v is Dictionary:
		var out_d: Dictionary = {}
		for k in (v as Dictionary).keys():
			out_d[str(k)] = to_json_safe((v as Dictionary)[k])
		return out_d
	if v is Array:
		var out_a: Array = []
		for item in (v as Array):
			out_a.append(to_json_safe(item))
		return out_a
	return v
