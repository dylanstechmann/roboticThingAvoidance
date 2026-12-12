class_name MainReplayGhost
extends RefCounted

## Replay capture, snapshot backup/restore, frame application, counterfactual
## fork_replay_live seam, reference ghost pinning, and split-delta comparison.


func export_replay_json(main: Node) -> String:
	if main._replay == null:
		return "{}"
	var cm_exp: Dictionary = main._last_mission_out.get("clearance_margins", {}) as Dictionary
	var world = main._world
	var cfg = main._robot_cfg
	var meta := {
		"world_id": world.world_id if world != null else "world-ccw-line-sq-adv-align",
		"seed": world.seed if world != null else 100,
		"obstacle_preset": str(main._obstacle_preset),
		"controller_mode": str(main._controller_mode),
		"chassis_id": cfg.chassis_id if cfg != null else "square_10in",
		"chassis_width_in": snappedf(cfg.chassis_width_in, 0.01) if cfg != null else 10.0,
		"track_mm": snappedf(cfg.track_mm, 0.1) if cfg != null else 190.0,
		"hardware_noise_profile": str(main._hardware_noise_profile),
		"min_wall_clearance_in": float(cm_exp.get("min_wall_in", -1.0)),
		"min_veh_clearance_in": float(cm_exp.get("min_veh_in", -1.0)),
	}
	return JSON.stringify(main._to_json_safe(main._replay.export_replay_dict(meta)), "\t")


func import_replay_json(main: Node, json_text: String) -> Dictionary:
	if main._replay == null:
		return {"ok": false, "error": "Replay recorder unavailable"}
	var cleaned := json_text.strip_edges()
	if cleaned.is_empty():
		return {"ok": false, "error": "Replay JSON text cannot be empty"}
	var jp := JSON.new()
	if jp.parse(cleaned) != OK or not (jp.data is Dictionary):
		return {"ok": false, "error": "Invalid replay JSON at line %d: %s" % [jp.get_error_line(), jp.get_error_message()]}
	var imported_rep := MatchReplay.new()
	var res: Dictionary = imported_rep.import_replay_dict(jp.data as Dictionary)
	if not bool(res.get("ok", false)):
		return res
	if main._live_replay_backup == null and main._imported_replay_meta.is_empty():
		main._live_replay_backup = main._replay
	main._replay = imported_rep
	var imp_meta: Dictionary = (res.get("meta", {}) as Dictionary).duplicate(true) if (res.get("meta", null) is Dictionary) else {}
	imp_meta["source"] = "replay"
	main._imported_replay_meta = imp_meta
	var act_res: Dictionary = set_replay_active(main, true)
	if bool(act_res.get("ok", false)):
		scrub_replay_index(main, 0)
	main._refresh_overlays_and_hud(true)
	if main.hud != null:
		var sm: Dictionary = res.get("summary", {}) as Dictionary
		main.hud.show_toast("Loaded replay (%d frames, %.1fs)." % [int(sm.get("frame_count", 0)), float(sm.get("duration_s", 0.0))], false)
	return res


func import_mission_log_jsonl(main: Node, jsonl_text: String) -> Dictionary:
	if main._replay == null:
		return {"ok": false, "error": "Replay recorder unavailable"}
	var imported_rep := MatchReplay.new()
	var res: Dictionary = imported_rep.import_mission_log_jsonl(jsonl_text, main._robot_cfg, main._world)
	if not bool(res.get("ok", false)):
		return res
	if main._live_replay_backup == null and main._imported_replay_meta.is_empty():
		main._live_replay_backup = main._replay
	main._replay = imported_rep
	var world = main._world
	var cfg = main._robot_cfg
	main._imported_replay_meta = {
		"source": "mission_log",
		"world_id": world.world_id if world != null else "",
		"seed": world.seed if world != null else 100,
		"obstacle_preset": str(main._obstacle_preset),
		"controller_mode": "mission_log_ekf",
		"chassis_id": cfg.chassis_id if cfg != null else "square_10in",
		"chassis_width_in": snappedf(cfg.chassis_width_in, 0.01) if cfg != null else 10.0,
	}
	var act_res: Dictionary = set_replay_active(main, true)
	if bool(act_res.get("ok", false)):
		scrub_replay_index(main, 0)
	main._refresh_overlays_and_hud(true)
	if main.hud != null:
		var sm: Dictionary = res.get("summary", {}) as Dictionary
		main.hud.show_toast(
			"Loaded mission-log-v1 (%d frames, %.1fs, %s) — EKF-reconstructed 3D replay." % [
				int(sm.get("frame_count", 0)),
				float(sm.get("duration_s", 0.0)),
				str(res.get("final_phase", "WAIT_START")),
			],
			false
		)
	return res


func build_current_replay_ghost_dict(main: Node, source_tag: String, custom_label: String = "") -> Dictionary:
	if main._replay == null or main._replay.get_frame_count() < 2:
		return {}
	var meta: Dictionary = {}
	if not main._imported_replay_meta.is_empty() and (bool(main._replay_active) or source_tag in ["replay", "mission_log"]):
		meta = main._imported_replay_meta.duplicate(true)
		meta["source"] = str(meta.get("source", source_tag))
	else:
		var cm_cur: Dictionary = main._last_mission_out.get("clearance_margins", {}) as Dictionary
		var sc_cur: Dictionary = main._last_mission_out.get("score_breakdown", {}) as Dictionary
		var w_laps := 0
		var v_laps := 0
		for wc_v in (sc_cur.get("wall_contacts", [0, 0, 0]) as Array):
			if int(wc_v) > 0:
				w_laps += 1
		for vc_v in (sc_cur.get("vehicle_contacts", [0, 0, 0]) as Array):
			if int(vc_v) > 0:
				v_laps += 1
		var rsum: Dictionary = main._replay.get_summary()
		var w_cnt := maxi(w_laps, int(rsum.get("wall_event_count", 0)))
		var v_cnt := maxi(v_laps, int(rsum.get("vehicle_event_count", 0)))
		var world = main._world
		var cfg = main._robot_cfg
		meta = {
			"source": source_tag,
			"world_id": world.world_id if world != null else "world-ccw-line-sq-adv-align",
			"seed": world.seed if world != null else 100,
			"obstacle_preset": str(main._obstacle_preset),
			"controller_mode": str(main._controller_mode),
			"chassis_id": cfg.chassis_id if cfg != null else "square_10in",
			"chassis_width_in": snappedf(cfg.chassis_width_in, 0.01) if cfg != null else 10.0,
			"hardware_noise_profile": str(main._hardware_noise_profile),
			"score_total": int(sc_cur.get("total_pts", 0)),
			"final_phase": str(main._last_mission_out.get("phase", "")),
			"laps": int(main._last_mission_out.get("laps", 0)),
			"wall_contacts": w_cnt,
			"vehicle_contacts": v_cnt,
			"min_wall_clearance_in": float(cm_cur.get("min_wall_in", -1.0)),
			"min_veh_clearance_in": float(cm_cur.get("min_veh_in", -1.0)),
		}
	if not custom_label.strip_edges().is_empty():
		meta["label"] = custom_label.strip_edges()
	return main._replay.build_reference_ghost_snapshot(meta, 1.0)


func pin_reference_ghost(main: Node, label: String = "") -> Dictionary:
	var src := "replay" if bool(main._replay_active) else ("completed" if str(main._last_mission_out.get("phase", "")) in ["DONE", "STOPPED"] else "live")
	var snap := build_current_replay_ghost_dict(main, src, label)
	if snap.is_empty() and not main._last_completed_ghost.is_empty():
		snap = main._last_completed_ghost.duplicate(true)
		if not label.strip_edges().is_empty():
			snap["label"] = label.strip_edges()
	if snap.is_empty():
		return {"ok": false, "error": "No recorded or imported trajectory available to pin yet — run or import a match first"}
	main._reference_ghost = snap
	main._reference_ghost_visible = true
	if main.sensor_overlay != null:
		main.sensor_overlay.set_flag("reference_ghost", true)
	main._refresh_overlays_and_hud(true)
	if main.hud != null and not bool(main._headless_stepping):
		main.hud.show_toast("Pinned reference ghost: %s" % str(main._reference_ghost.get("label", "Reference")), false)
	return {
		"ok": true,
		"label": str(main._reference_ghost.get("label", "")),
		"comparison": get_reference_ghost_comparison(main),
	}


func clear_reference_ghost(main: Node) -> Dictionary:
	main._reference_ghost.clear()
	main._reference_ghost_visible = false
	if main.sensor_overlay != null:
		main.sensor_overlay.set_flag("reference_ghost", false)
		main.sensor_overlay.clear_reference_ghost()
	main._refresh_overlays_and_hud(true)
	if main.hud != null and not bool(main._headless_stepping):
		main.hud.show_toast("Cleared reference ghost comparison overlay.", false)
	return {"ok": true, "reference_ghost_pinned": false, "reference_ghost_visible": false}


func set_reference_ghost_visible(main: Node, enabled: bool) -> Dictionary:
	if enabled and main._reference_ghost.is_empty():
		main._reference_ghost_visible = false
		if main.sensor_overlay != null:
			main.sensor_overlay.set_flag("reference_ghost", false)
		main._refresh_overlays_and_hud(true)
		return {"ok": false, "error": "No reference ghost pinned yet — pin a completed or imported run first", "reference_ghost_visible": false}
	main._reference_ghost_visible = enabled and not main._reference_ghost.is_empty()
	if main.sensor_overlay != null:
		main.sensor_overlay.set_flag("reference_ghost", main._reference_ghost_visible)
	main._refresh_overlays_and_hud(true)
	return {
		"ok": true,
		"reference_ghost_pinned": not main._reference_ghost.is_empty(),
		"reference_ghost_visible": main._reference_ghost_visible,
		"comparison": get_reference_ghost_comparison(main),
	}


func get_reference_ghost_comparison(main: Node) -> Dictionary:
	if main._reference_ghost.is_empty():
		return {
			"pinned": false,
			"visible": false,
			"label": "",
		}
	var cur_dict: Dictionary = {}
	var world: RulesetWorld = main._world as RulesetWorld
	var cfg: RobotConfig = main._robot_cfg as RobotConfig
	var imp_meta: Dictionary = main._imported_replay_meta
	if bool(main._replay_active) and main._replay != null and main._replay.get_frame_count() > 0:
		var rep_idx := int(main._replay_index)
		var fr: Dictionary = main._replay.get_frame(rep_idx)
		var rsum: Dictionary = main._replay.get_summary()
		var wc_up := 0
		var vc_up := 0
		for ev in main._replay.get_contact_events():
			if int(ev.get("frame_idx", 0)) <= rep_idx:
				if str(ev.get("kind", "")) == "gray_wall":
					wc_up += 1
				elif str(ev.get("kind", "")) == "vehicle":
					vc_up += 1
		var mw_r := float(imp_meta.get("min_wall_clearance_in", -1.0)) if not imp_meta.is_empty() else float((main._last_mission_out.get("clearance_margins", {}) as Dictionary).get("min_wall_in", -1.0))
		var mv_r := float(imp_meta.get("min_veh_clearance_in", -1.0)) if not imp_meta.is_empty() else float((main._last_mission_out.get("clearance_margins", {}) as Dictionary).get("min_veh_in", -1.0))
		var cur_w_id: String = str(imp_meta.get("world_id", "")) if not imp_meta.is_empty() else (str(world.world_id) if world != null else "")
		var cur_seed_v: int = int(imp_meta.get("seed", world.seed if world != null else 100)) if (not imp_meta.is_empty() and imp_meta.has("seed")) else (int(world.seed) if world != null else 100)
		var cur_obs_v: String = str(imp_meta.get("obstacle_preset", "")) if not imp_meta.is_empty() else str(main._obstacle_preset)
		var cur_ch_v: String = str(imp_meta.get("chassis_id", "")) if not imp_meta.is_empty() else (str(cfg.chassis_id) if cfg != null else "square_10in")
		var cur_ctrl_v: String = str(imp_meta.get("controller_mode", "")) if not imp_meta.is_empty() else str(main._controller_mode)
		cur_dict = {
			"sim_time_s": float(fr.get("time_s", float(main._replay_play_time_s))),
			"score_total": int(fr.get("score_total", 0)),
			"phase": str(fr.get("phase", "")),
			"pose_in": fr.get("pose_in", Vector3.ZERO),
			"wall_contacts": wc_up if rep_idx < main._replay.get_frame_count() - 1 else int(rsum.get("wall_event_count", wc_up)),
			"vehicle_contacts": vc_up if rep_idx < main._replay.get_frame_count() - 1 else int(rsum.get("vehicle_event_count", vc_up)),
			"min_wall_clearance_in": mw_r,
			"min_veh_clearance_in": mv_r,
			"world_id": cur_w_id,
			"seed": cur_seed_v,
			"obstacle_preset": cur_obs_v,
			"chassis_id": cur_ch_v,
			"controller_mode": cur_ctrl_v,
		}
	else:
		var sc: Dictionary = main._last_mission_out.get("score_breakdown", {}) as Dictionary
		var cm: Dictionary = main._last_mission_out.get("clearance_margins", {}) as Dictionary
		var rsum_l: Dictionary = main._replay.get_summary() if (main._replay != null and imp_meta.is_empty()) else {}
		var w_laps := 0
		var v_laps := 0
		for wc_v in (sc.get("wall_contacts", [0, 0, 0]) as Array):
			if int(wc_v) > 0:
				w_laps += 1
		for vc_v in (sc.get("vehicle_contacts", [0, 0, 0]) as Array):
			if int(vc_v) > 0:
				v_laps += 1
		var rig = main.robot_rig
		var pose_cur: Vector3 = rig.get_pose_in() if (rig != null and is_instance_valid(rig)) else (main._last_mission_out.get("pose_in", Vector3.ZERO) as Vector3)
		cur_dict = {
			"sim_time_s": float(main._sim_time_s),
			"score_total": int(sc.get("total_pts", 0)),
			"phase": str(main._last_mission_out.get("phase", "WAIT_START")),
			"pose_in": pose_cur,
			"wall_contacts": maxi(w_laps, int(rsum_l.get("wall_event_count", 0))),
			"vehicle_contacts": maxi(v_laps, int(rsum_l.get("vehicle_event_count", 0))),
			"min_wall_clearance_in": float(cm.get("min_wall_in", -1.0)),
			"min_veh_clearance_in": float(cm.get("min_veh_in", -1.0)),
			"world_id": world.world_id if world != null else "",
			"seed": world.seed if world != null else 100,
			"obstacle_preset": str(main._obstacle_preset),
			"chassis_id": cfg.chassis_id if cfg != null else "square_10in",
			"controller_mode": str(main._controller_mode),
		}
	return MatchReplay.compute_split_delta(main._reference_ghost, cur_dict, bool(main._reference_ghost_visible))


func set_replay_active(main: Node, enabled: bool) -> Dictionary:
	if main._replay == null or main._replay.get_frame_count() <= 0:
		if enabled:
			return {"ok": false, "error": "No recorded replay frames available yet"}
		main._replay_active = false
		main._replay_playing = false
		return {"ok": true, "replay_active": false, "replay_index": 0}

	if enabled == bool(main._replay_active):
		return {"ok": true, "replay_active": bool(main._replay_active), "replay_index": int(main._replay_index)}

	if enabled:
		main._replay_was_paused = bool(main._paused)
		capture_replay_live_snapshot(main)
		main._pause_step_ticks_remaining = 0
		main._paused = true
		main._apply_pause_physics_state(true)
		Engine.time_scale = 1.0
		Engine.max_physics_steps_per_frame = 8
		main._replay_active = true
		main._replay_playing = false
		main._replay_index = clampi(main._replay.get_frame_count() - 1, 0, main._replay.get_frame_count() - 1)
		var f0: Dictionary = main._replay.get_frame(int(main._replay_index))
		main._replay_play_time_s = float(f0.get("time_s", 0.0))
		apply_replay_frame(main, int(main._replay_index))
		main._refresh_overlays_and_hud(true)
		return {
			"ok": true,
			"replay_active": true,
			"replay_index": int(main._replay_index),
			"replay_summary": main._replay.get_summary(),
		}

	main._replay_active = false
	main._replay_playing = false
	if main._live_replay_backup != null:
		main._replay = main._live_replay_backup
		main._live_replay_backup = null
	main._imported_replay_meta.clear()
	restore_replay_live_snapshot(main)
	main._replay_live_snapshot.clear()
	var target_paused := bool(main._replay_was_paused)
	main._paused = not target_paused
	main.set_paused(target_paused)
	return {"ok": true, "replay_active": false, "replay_index": int(main._replay_index)}


func scrub_replay_index(main: Node, idx: int) -> Dictionary:
	if main._replay == null or main._replay.get_frame_count() <= 0:
		return {"ok": false, "error": "No recorded replay frames available yet"}
	if not bool(main._replay_active):
		var enter_res := set_replay_active(main, true)
		if not bool(enter_res.get("ok", false)):
			return enter_res
	main._replay_index = clampi(idx, 0, main._replay.get_frame_count() - 1)
	var fr: Dictionary = main._replay.get_frame(int(main._replay_index))
	main._replay_play_time_s = float(fr.get("time_s", 0.0))
	apply_replay_frame(main, int(main._replay_index))
	main._refresh_overlays_and_hud(true)
	return {
		"ok": true,
		"replay_active": true,
		"replay_index": int(main._replay_index),
		"frame": summarize_replay_frame(fr),
	}


func jump_replay_contact(main: Node, direction: int = 1) -> Dictionary:
	if main._replay == null or main._replay.get_frame_count() <= 0:
		return {"ok": false, "error": "No recorded replay frames available yet"}
	var cur_idx: int = int(main._replay_index) if bool(main._replay_active) else (-1 if direction >= 0 else main._replay.get_frame_count())
	var target_idx: int = main._replay.find_adjacent_contact_frame(cur_idx, direction)
	if target_idx < 0:
		if main.hud != null:
			main.hud.show_toast("No gray-wall or plush vehicle contacts recorded in this run.", false)
		return {"ok": false, "error": "No contact events recorded", "contact_event_count": 0}
	main._replay_playing = false
	return scrub_replay_index(main, target_idx)


func jump_replay_event(main: Node, direction: int = 1) -> Dictionary:
	if main._replay == null or main._replay.get_frame_count() <= 0:
		return {"ok": false, "error": "No recorded replay frames available yet"}
	var cur_idx: int = int(main._replay_index) if bool(main._replay_active) else (-1 if direction >= 0 else main._replay.get_frame_count())
	var target_idx: int = main._replay.find_adjacent_event_frame(cur_idx, direction)
	if target_idx < 0:
		if main.hud != null:
			main.hud.show_toast("No milestone or contact events recorded in this run.", false)
		return {"ok": false, "error": "No timeline events recorded", "marker_count": 0}
	main._replay_playing = false
	return scrub_replay_index(main, target_idx)


func set_replay_playing(main: Node, playing: bool) -> Dictionary:
	if playing:
		if not bool(main._replay_active):
			var enter_res := set_replay_active(main, true)
			if not bool(enter_res.get("ok", false)):
				return enter_res
		if main._replay != null and main._replay.get_frame_count() > 1 and int(main._replay_index) >= main._replay.get_frame_count() - 1:
			main._replay_index = 0
			var f0: Dictionary = main._replay.get_frame(0)
			main._replay_play_time_s = float(f0.get("time_s", 0.0))
			apply_replay_frame(main, 0)
	main._replay_playing = playing and bool(main._replay_active)
	main._refresh_overlays_and_hud(true)
	return {"ok": true, "replay_playing": bool(main._replay_playing), "replay_index": int(main._replay_index)}


func set_replay_speed(main: Node, speed: float) -> Dictionary:
	if not is_finite(speed) or speed <= 0.0:
		return {"ok": false, "error": "Replay speed must be positive and finite"}
	main._replay_speed = clampf(speed, 0.25, 4.0)
	main._refresh_overlays_and_hud(true)
	return {"ok": true, "replay_speed": float(main._replay_speed)}


func fork_replay_live(main: Node, frame_idx: int = -1, new_controller_mode: String = "") -> Dictionary:
	if main._replay == null or main._replay.get_frame_count() <= 0:
		return {"ok": false, "error": "No recorded replay frames available to fork"}
	if not bool(main._replay_active) and frame_idx < 0:
		return {"ok": false, "error": "Activate replay scrubber before forking live"}

	var req_mode := new_controller_mode.strip_edges()
	if not req_mode.is_empty():
		if not (req_mode in MissionController.VALID_MODES):
			return {"ok": false, "error": "Unknown controller mode '%s'" % new_controller_mode}
		if req_mode == "custom_rl_policy" and (main._mission == null or not main._mission.has_custom_policy()):
			return {"ok": false, "error": "No custom RL policy loaded"}

	var idx := clampi(frame_idx if frame_idx >= 0 else int(main._replay_index), 0, main._replay.get_frame_count() - 1)
	var fr: Dictionary = main._replay.get_frame(idx)
	if fr.is_empty():
		return {"ok": false, "error": "Selected replay frame is empty"}

	# Auto-pin the full original run as the Reference Ghost BEFORE truncating
	if main._replay.get_frame_count() >= 2:
		pin_reference_ghost(main, "Forked Reference")

	# Truncate active replay buffer to frames 0..idx so new live ticks append seamlessly
	main._replay.truncate_after(idx)

	main._replay_active = false
	main._replay_playing = false
	main._live_replay_backup = null
	main._imported_replay_meta.clear()
	main._replay_live_snapshot.clear()
	main._saved_body_velocities.clear()
	main._replay_index = idx
	main._replay_play_time_s = float(fr.get("time_s", 0.0))

	# Unfreeze Jolt bodies BEFORE restoring exact frame poses and velocities
	main._paused = false
	main._pause_step_ticks_remaining = 0
	main._sim_accum = 0.0
	main._apply_pause_physics_state(false)
	Engine.time_scale = float(main._sim_speed)
	Engine.max_physics_steps_per_frame = maxi(8, int(ceilf(float(main._sim_speed) * 4.0)))

	apply_replay_frame(main, idx, true)

	if not req_mode.is_empty():
		main._controller_mode = req_mode
		if main._mission != null:
			main._mission.controller_mode = req_mode
			main._mission._route_planner.controller_mode = req_mode

	var cur_pose: Vector3 = fr.get("pose_in", Vector3.ZERO) as Vector3
	if main.robot_rig != null and is_instance_valid(main.robot_rig):
		cur_pose = main.robot_rig.get_pose_in()
	main._last_mission_out = _rebuild_last_mission_out(main, cur_pose)

	main._refresh_overlays_and_hud(true)
	if main.hud != null and not bool(main._headless_stepping):
		main.hud.show_toast(
			"Forked live 120 Hz from %.2fs (%s) — Reference Ghost pinned." % [
				float(main._sim_time_s),
				str(main._controller_mode),
			],
			false
		)
	var cp_v: Variant = fr.get("checkpoint", {})
	var has_cp := (cp_v is Dictionary) and not (cp_v as Dictionary).is_empty()
	return {
		"ok": true,
		"forked_index": idx,
		"sim_time_s": float(main._sim_time_s),
		"controller_mode": str(main._controller_mode),
		"replay_frame_count": main._replay.get_frame_count(),
		"reference_ghost_pinned": not main._reference_ghost.is_empty(),
		"reference_ghost_visible": bool(main._reference_ghost_visible),
		"checkpoint_restored": has_cp,
	}


func step_replay_playback(main: Node, real_dt: float) -> bool:
	if bool(main._replay_active) and bool(main._replay_playing) and main._replay != null and main._replay.get_frame_count() > 1:
		main._replay_play_time_s = float(main._replay_play_time_s) + real_dt * float(main._replay_speed)
		var dur_s: float = main._replay.get_duration_s()
		if float(main._replay_play_time_s) >= dur_s:
			main._replay_play_time_s = dur_s
			main._replay_index = main._replay.get_frame_count() - 1
			main._replay_playing = false
		else:
			main._replay_index = main._replay.find_frame_for_time(float(main._replay_play_time_s))
		apply_replay_frame(main, int(main._replay_index))
		return true
	return false


func capture_replay_live_snapshot(main: Node) -> void:
	var snap: Dictionary = {}
	var rig = main.robot_rig
	var arena = main.arena_builder
	var overlay = main.sensor_overlay
	if rig != null and is_instance_valid(rig):
		var rsnap: Dictionary = rig.get_state_snapshot()
		snap["pose_in"] = rsnap.get("pose_in", Vector3.ZERO)
		snap["wheel_angles"] = rsnap.get("wheel_angles_rad", Vector2.ZERO)
		snap["lift_m"] = float(rsnap.get("lift_height_m", 0.0))
		snap["gate_open"] = float(rsnap.get("gate_open", 0.0))
		snap["flag_up"] = bool(main._mission._flag_servo_up) if main._mission != null else false
		snap["robot_xf"] = rig.global_transform if rig.is_inside_tree() else rig.transform
		var rid_r: int = rig.get_instance_id()
		if main._saved_body_velocities.has(rid_r):
			var vpr: Array = main._saved_body_velocities[rid_r]
			snap["robot_lin_vel"] = vpr[0]
			snap["robot_ang_vel"] = vpr[1]
		else:
			snap["robot_lin_vel"] = rig.linear_velocity
			snap["robot_ang_vel"] = rig.angular_velocity
	if arena != null:
		snap["start_flag_up"] = arena.is_start_flag_up()
		var rt: RigidBody3D = arena.get_red_tire()
		if rt != null and is_instance_valid(rt):
			snap["red_xf"] = rt.global_transform if rt.is_inside_tree() else rt.transform
			snap["red_lin_vel"] = rt.linear_velocity
			snap["red_ang_vel"] = rt.angular_velocity
		var bt: RigidBody3D = arena.get_blue_tire()
		if bt != null and is_instance_valid(bt):
			snap["blue_xf"] = bt.global_transform if bt.is_inside_tree() else bt.transform
			snap["blue_lin_vel"] = bt.linear_velocity
			snap["blue_ang_vel"] = bt.angular_velocity
		var plush_xfs: Array[Transform3D] = []
		var plush_lvs: Array[Vector3] = []
		var plush_avs: Array[Vector3] = []
		for pb in arena.get_plush_bodies():
			if pb != null and is_instance_valid(pb):
				plush_xfs.append(pb.global_transform if pb.is_inside_tree() else pb.transform)
				plush_lvs.append(pb.linear_velocity)
				plush_avs.append(pb.angular_velocity)
		snap["plush_xfs"] = plush_xfs
		snap["plush_lin_vels"] = plush_lvs
		snap["plush_ang_vels"] = plush_avs
	if overlay != null:
		snap["trail_points"] = overlay.get_trail_points().duplicate()
		snap["ekf_trail_points"] = overlay.get_ekf_trail_points().duplicate()
	if main._mission != null and main._mission._telemetry_log != null:
		var mlog_backup: Array[Dictionary] = []
		for rec_v in main._mission._telemetry_log.mlog_records:
			if rec_v is Dictionary:
				mlog_backup.append((rec_v as Dictionary).duplicate(true))
		snap["mlog_records"] = mlog_backup
		snap["mlog_header"] = main._mission._telemetry_log.mlog_header.duplicate(true)
	snap["ekf_pose_in"] = main._last_mission_out.get("ekf_pose_in", snap.get("pose_in", Vector3.ZERO))
	snap["last_mission_out"] = (main._last_mission_out as Dictionary).duplicate(true)
	snap["checkpoint"] = _capture_full_checkpoint(main)
	main._replay_live_snapshot = snap


func restore_replay_live_snapshot(main: Node) -> void:
	var snap: Dictionary = main._replay_live_snapshot
	if snap.is_empty():
		return
	var rig = main.robot_rig
	var arena = main.arena_builder
	var overlay = main.sensor_overlay
	var cp_v: Variant = snap.get("checkpoint", {})
	if cp_v is Dictionary and not (cp_v as Dictionary).is_empty():
		_restore_full_checkpoint(main, cp_v as Dictionary)
	if main._mission != null and main._mission._telemetry_log != null:
		if snap.has("mlog_header") and (snap["mlog_header"] is Dictionary):
			main._mission._telemetry_log.mlog_header = (snap["mlog_header"] as Dictionary).duplicate(true)
		if snap.has("mlog_records") and (snap["mlog_records"] is Array):
			var restored_recs: Array[Dictionary] = []
			for rec_v in (snap["mlog_records"] as Array):
				if rec_v is Dictionary:
					restored_recs.append((rec_v as Dictionary).duplicate(true))
			main._mission._telemetry_log.mlog_records = restored_recs
	if rig != null and is_instance_valid(rig):
		rig.apply_replay_pose(
			snap.get("pose_in", rig.get_pose_in()) as Vector3,
			snap.get("wheel_angles", Vector2.ZERO) as Vector2,
			float(snap.get("lift_m", 0.0)),
			float(snap.get("gate_open", 0.0)),
			bool(snap.get("flag_up", false))
		)
		if snap.has("robot_xf"):
			main._teleport_rigid_body(rig, snap["robot_xf"] as Transform3D)
		_snap_robot_mechanisms(rig)
	if arena != null:
		if snap.has("start_flag_up"):
			arena.set_start_flag_up(bool(snap["start_flag_up"]))
		arena.set_active_pit_box_parked(bool(main._mission._parked) if main._mission != null else false)
		if snap.has("red_xf"):
			main._teleport_rigid_body(arena.get_red_tire(), snap["red_xf"] as Transform3D)
		if snap.has("blue_xf"):
			main._teleport_rigid_body(arena.get_blue_tire(), snap["blue_xf"] as Transform3D)
		var pxfs: Array = snap.get("plush_xfs", [])
		var bodies: Array = arena.get_plush_bodies()
		for i in range(mini(pxfs.size(), bodies.size())):
			if pxfs[i] is Transform3D:
				main._teleport_rigid_body(bodies[i], pxfs[i] as Transform3D)
	if overlay != null and snap.has("trail_points"):
		overlay.set_trail_points(
			snap.get("trail_points", PackedVector2Array()) as PackedVector2Array,
			snap.get("ekf_trail_points", PackedVector2Array()) as PackedVector2Array
		)
	if rig != null and is_instance_valid(rig):
		rig.update_ekf_ghost(
			snap.get("ekf_pose_in", rig.get_pose_in()) as Vector3,
			bool(main._ekf_ghost_visible)
		)
	if snap.has("last_mission_out") and (snap["last_mission_out"] is Dictionary):
		main._last_mission_out = (snap["last_mission_out"] as Dictionary).duplicate(true)


func apply_replay_frame(main: Node, idx: int, restore_velocities: bool = false) -> void:
	if main._replay == null or main._replay.get_frame_count() <= 0:
		return
	var fr: Dictionary = main._replay.get_frame(idx)
	if fr.is_empty():
		return
	var rig = main.robot_rig
	var arena = main.arena_builder
	var overlay = main.sensor_overlay
	var cp_v: Variant = fr.get("checkpoint", {})
	var cp: Dictionary = (cp_v as Dictionary) if (cp_v is Dictionary) else {}
	var pose_in: Vector3 = fr.get("pose_in", Vector3.ZERO) as Vector3
	var ekf_pose: Vector3 = fr.get("ekf_pose_in", pose_in) as Vector3

	if not cp.is_empty():
		_restore_full_checkpoint(main, cp)
	elif restore_velocities:
		main._sim_time_s = float(fr.get("time_s", main._sim_time_s))
		if main._mission != null:
			main._mission._t = float(fr.get("time_s", main._mission._t))
			main._mission._sim_pose_in = pose_in
			main._mission._prev_pose_in = pose_in
			var f_ph := str(fr.get("phase", ""))
			if f_ph in MissionController.PHASE_ORDER:
				main._mission._phase = f_ph
				main._mission._set_route_for_phase(f_ph)
			main._mission._laps = int(fr.get("laps", main._mission._laps))
			main._mission._ekf.init_pose(ekf_pose)

	if rig != null and is_instance_valid(rig):
		rig.apply_replay_pose(
			pose_in,
			fr.get("wheel_angles", Vector2.ZERO) as Vector2,
			float(fr.get("lift_m", 0.0)),
			float(fr.get("gate_open", 0.0)),
			bool(fr.get("flag_up", false))
		)
		var rxf_v: Variant = fr.get("robot_xf", Transform3D.IDENTITY)
		var eff_rxf: Transform3D
		if rxf_v is Transform3D and (rxf_v as Transform3D) != Transform3D.IDENTITY:
			eff_rxf = rxf_v as Transform3D
		else:
			var surf_y: float = arena.get_arena_surface_y() if arena != null else ArenaBuilder.ARENA_SURFACE_Y
			eff_rxf = Transform3D(Basis(Vector3.UP, pose_in.z), ArenaBuilder.arena_in_to_world(pose_in.x, pose_in.y, 0.0, surf_y))
		var r_lv: Vector3 = (fr.get("robot_lin_vel", Vector3.ZERO) as Vector3) if restore_velocities else Vector3.ZERO
		var r_av: Vector3 = (fr.get("robot_ang_vel", Vector3.ZERO) as Vector3) if restore_velocities else Vector3.ZERO
		_set_rigid_body_pose_and_vel(rig, eff_rxf, r_lv, r_av)
		_snap_robot_mechanisms(rig)
		rig.update_ekf_ghost(
			ekf_pose,
			bool(main._ekf_ghost_visible) or bool(main._replay_active)
		)

	if overlay != null:
		var trails: Dictionary = main._replay.get_trails_up_to(idx)
		overlay.set_trail_points(
			trails.get("ground_truth", PackedVector2Array()) as PackedVector2Array,
			trails.get("ekf", PackedVector2Array()) as PackedVector2Array
		)

	if arena != null:
		if fr.has("start_flag_up"):
			arena.set_start_flag_up(bool(fr.get("start_flag_up", false)))
		arena.set_active_pit_box_parked(bool(main._mission._parked) if main._mission != null else false)
		var rxf: Variant = fr.get("red_xf", Transform3D.IDENTITY)
		if rxf is Transform3D and (rxf as Transform3D) != Transform3D.IDENTITY:
			var red_lv: Vector3 = (fr.get("red_lin_vel", Vector3.ZERO) as Vector3) if restore_velocities else Vector3.ZERO
			var red_av: Vector3 = (fr.get("red_ang_vel", Vector3.ZERO) as Vector3) if restore_velocities else Vector3.ZERO
			_set_rigid_body_pose_and_vel(arena.get_red_tire(), rxf as Transform3D, red_lv, red_av)
		var bxf: Variant = fr.get("blue_xf", Transform3D.IDENTITY)
		if bxf is Transform3D and (bxf as Transform3D) != Transform3D.IDENTITY:
			var blue_lv: Vector3 = (fr.get("blue_lin_vel", Vector3.ZERO) as Vector3) if restore_velocities else Vector3.ZERO
			var blue_av: Vector3 = (fr.get("blue_ang_vel", Vector3.ZERO) as Vector3) if restore_velocities else Vector3.ZERO
			_set_rigid_body_pose_and_vel(arena.get_blue_tire(), bxf as Transform3D, blue_lv, blue_av)
		var pxfs: Array = fr.get("plush_xfs", [])
		var plvs: Array = fr.get("plush_lin_vels", [])
		var pavs: Array = fr.get("plush_ang_vels", [])
		var bodies: Array = arena.get_plush_bodies()
		for i in range(mini(pxfs.size(), bodies.size())):
			if pxfs[i] is Transform3D:
				var pb: RigidBody3D = bodies[i]
				var allow_vel := restore_velocities and pb != null and is_instance_valid(pb) and not pb.freeze
				var p_lv: Vector3 = (plvs[i] as Vector3) if (allow_vel and i < plvs.size() and plvs[i] is Vector3) else Vector3.ZERO
				var p_av: Vector3 = (pavs[i] as Vector3) if (allow_vel and i < pavs.size() and pavs[i] is Vector3) else Vector3.ZERO
				_set_rigid_body_pose_and_vel(pb, pxfs[i] as Transform3D, p_lv, p_av)

	if not cp.is_empty():
		main._last_mission_out = _rebuild_last_mission_out(main, pose_in)


func record_replay_sample(
	main: Node,
	pose_in: Vector3,
	wheel_angles: Vector2,
	lift_m: float,
	gate_open: float,
	flag_up: bool,
	wall_contact: bool,
	vehicle_contact: bool,
	ekf_pose_in: Variant = null
) -> void:
	if main._replay == null:
		return
	var cur_phase := str(main._last_mission_out.get("phase", "WAIT_START"))
	if not main._replay.should_record_sample(float(main._sim_time_s), cur_phase, wall_contact, vehicle_contact):
		return

	var robot_xf := Transform3D.IDENTITY
	var robot_lv := Vector3.ZERO
	var robot_av := Vector3.ZERO
	var rig = main.robot_rig
	if rig != null and is_instance_valid(rig):
		robot_xf = rig.global_transform if rig.is_inside_tree() else rig.transform
		var rid_r: int = rig.get_instance_id()
		if rig.freeze and main._saved_body_velocities.has(rid_r):
			var vpr: Array = main._saved_body_velocities[rid_r]
			robot_lv = vpr[0]
			robot_av = vpr[1]
		else:
			robot_lv = rig.linear_velocity
			robot_av = rig.angular_velocity
		if bool(main._headless_stepping) and robot_lv.length_squared() < 1e-10 and main._mission != null:
			var vx_m := float(main._mission._sim_vx_m_s)
			var vy_m := float(main._mission._sim_vy_m_s)
			var wz := float(main._mission._sim_w_rad_s)
			if absf(vx_m) > 1e-5 or absf(vy_m) > 1e-5 or absf(wz) > 1e-5:
				var c := cos(pose_in.z)
				var s := sin(pose_in.z)
				robot_lv = Vector3(vx_m * c - vy_m * s, 0.0, -(vx_m * s + vy_m * c))
				robot_av = Vector3(0.0, wz, 0.0)

	var red_xf := Transform3D.IDENTITY
	var red_lv := Vector3.ZERO
	var red_av := Vector3.ZERO
	var blue_xf := Transform3D.IDENTITY
	var blue_lv := Vector3.ZERO
	var blue_av := Vector3.ZERO
	var plush_xfs: Array[Transform3D] = []
	var plush_lvs: Array[Vector3] = []
	var plush_avs: Array[Vector3] = []
	var start_flag := false
	var arena = main.arena_builder
	if arena != null:
		start_flag = arena.is_start_flag_up()
		var rt: RigidBody3D = arena.get_red_tire()
		if rt != null and is_instance_valid(rt):
			red_xf = rt.global_transform if rt.is_inside_tree() else rt.transform
			red_lv = rt.linear_velocity
			red_av = rt.angular_velocity
		var bt: RigidBody3D = arena.get_blue_tire()
		if bt != null and is_instance_valid(bt):
			blue_xf = bt.global_transform if bt.is_inside_tree() else bt.transform
			blue_lv = bt.linear_velocity
			blue_av = bt.angular_velocity
		for pb in arena.get_plush_bodies():
			if pb != null and is_instance_valid(pb):
				plush_xfs.append(pb.global_transform if pb.is_inside_tree() else pb.transform)
				plush_lvs.append(pb.linear_velocity)
				plush_avs.append(pb.angular_velocity)
	var sc: Dictionary = main._last_mission_out.get("score_breakdown", {}) as Dictionary
	var eff_ekf: Vector3 = (ekf_pose_in as Vector3) if (ekf_pose_in is Vector3) else (main._last_mission_out.get("ekf_pose_in", pose_in) as Vector3)
	var extra := {
		"robot_xf": robot_xf,
		"robot_lin_vel": robot_lv,
		"robot_ang_vel": robot_av,
		"red_lin_vel": red_lv,
		"red_ang_vel": red_av,
		"blue_lin_vel": blue_lv,
		"blue_ang_vel": blue_av,
		"plush_lin_vels": plush_lvs,
		"plush_ang_vels": plush_avs,
		"start_flag_up": start_flag,
		"checkpoint": _capture_full_checkpoint(main),
	}
	main._replay.record_sample(
		float(main._sim_time_s),
		pose_in,
		wheel_angles,
		lift_m,
		gate_open,
		flag_up,
		cur_phase,
		int(main._last_mission_out.get("laps", 0)),
		int(sc.get("total_pts", 0)),
		float(sc.get("park_overlap_frac", 0.0)),
		red_xf,
		blue_xf,
		plush_xfs,
		wall_contact,
		vehicle_contact,
		eff_ekf,
		extra
	)


static func _snap_robot_mechanisms(rig: Variant) -> void:
	if rig == null or not is_instance_valid(rig):
		return
	rig._sync_mechanism_transforms(true)


static func _set_rigid_body_pose_and_vel(
	body: RigidBody3D,
	xf: Transform3D,
	lin_vel: Vector3,
	ang_vel: Vector3
) -> void:
	if body == null or not is_instance_valid(body):
		return
	body.transform = xf
	body.linear_velocity = lin_vel
	body.angular_velocity = ang_vel
	body.sleeping = false
	if body.is_inside_tree():
		body.global_transform = xf
		PhysicsServer3D.body_set_state(body.get_rid(), PhysicsServer3D.BODY_STATE_TRANSFORM, xf)
		PhysicsServer3D.body_set_state(body.get_rid(), PhysicsServer3D.BODY_STATE_LINEAR_VELOCITY, lin_vel)
		PhysicsServer3D.body_set_state(body.get_rid(), PhysicsServer3D.BODY_STATE_ANGULAR_VELOCITY, ang_vel)
		PhysicsServer3D.body_set_state(body.get_rid(), PhysicsServer3D.BODY_STATE_SLEEPING, false)


static func _to_v2(v: Variant, fallback: Vector2 = Vector2.ZERO) -> Vector2:
	if v is Vector2:
		return v as Vector2
	if v is Array and (v as Array).size() >= 2:
		var a := v as Array
		return Vector2(float(a[0]), float(a[1]))
	return fallback


static func _to_v3(v: Variant, fallback: Vector3 = Vector3.ZERO) -> Vector3:
	if v is Vector3:
		return v as Vector3
	if v is Array and (v as Array).size() >= 3:
		var a := v as Array
		return Vector3(float(a[0]), float(a[1]), float(a[2]))
	return fallback


static func _to_v2i(v: Variant, fallback: Vector2i = Vector2i.ZERO) -> Vector2i:
	if v is Vector2i:
		return v as Vector2i
	if v is Array and (v as Array).size() >= 2:
		var a := v as Array
		return Vector2i(int(a[0]), int(a[1]))
	return fallback


static func _to_i64(v: Variant, fallback: int = 0) -> int:
	if v is int:
		return int(v)
	if v is float:
		return int(v)
	if v is String:
		return (v as String).to_int()
	return fallback


static func _capture_ekf_checkpoint(ekf: EkfEstimator) -> Dictionary:
	if ekf == null:
		return {}
	var p_flat: Array[float] = []
	for row in ekf._P:
		if row is Array:
			for val in (row as Array):
				p_flat.append(float(val))
	return {
		"x": ekf._x.duplicate(),
		"P": p_flat,
		"before": ekf._before,
		"after": ekf._after,
		"line_updates": ekf.line_updates,
		"line_skipped": ekf.line_skipped,
		"bias_updates": ekf.bias_updates,
		"range_updates": ekf.range_updates,
		"range_rejected": ekf.range_rejected,
		"err_sq": ekf._err_sq,
		"err_n": ekf._err_n,
		"err_max_in": ekf._err_max_in,
		"head_err_max_rad": ekf._head_err_max_rad,
		"wheel_radius_in": ekf.wheel_radius_in,
		"counts_per_rev": ekf.counts_per_rev,
		"matching_mode": ekf.matching_mode,
		"use_stillness": ekf.use_stillness,
	}


static func _restore_ekf_checkpoint(ekf: EkfEstimator, d: Dictionary) -> void:
	if ekf == null or d.is_empty():
		return
	var x_in: Variant = d.get("x", null)
	if x_in is Array and (x_in as Array).size() >= 4:
		var xa := x_in as Array
		ekf._x = [float(xa[0]), float(xa[1]), float(xa[2]), float(xa[3])]
	var p_in: Variant = d.get("P", null)
	if p_in is Array and (p_in as Array).size() >= 16:
		var pf := p_in as Array
		ekf._P = [
			[float(pf[0]), float(pf[1]), float(pf[2]), float(pf[3])],
			[float(pf[4]), float(pf[5]), float(pf[6]), float(pf[7])],
			[float(pf[8]), float(pf[9]), float(pf[10]), float(pf[11])],
			[float(pf[12]), float(pf[13]), float(pf[14]), float(pf[15])],
		]
	ekf._before = _to_v3(d.get("before", Vector3.ZERO))
	ekf._after = _to_v3(d.get("after", Vector3.ZERO))
	ekf.line_updates = int(d.get("line_updates", 0))
	ekf.line_skipped = int(d.get("line_skipped", 0))
	ekf.bias_updates = int(d.get("bias_updates", 0))
	ekf.range_updates = int(d.get("range_updates", 0))
	ekf.range_rejected = int(d.get("range_rejected", 0))
	ekf._err_sq = float(d.get("err_sq", 0.0))
	ekf._err_n = int(d.get("err_n", 0))
	ekf._err_max_in = float(d.get("err_max_in", 0.0))
	ekf._head_err_max_rad = float(d.get("head_err_max_rad", 0.0))
	ekf.wheel_radius_in = float(d.get("wheel_radius_in", ekf.wheel_radius_in))
	ekf.counts_per_rev = int(d.get("counts_per_rev", ekf.counts_per_rev))
	ekf.matching_mode = str(d.get("matching_mode", ekf.matching_mode))
	ekf.use_stillness = bool(d.get("use_stillness", ekf.use_stillness))


static func _capture_vmap_checkpoint(vmap: SensorSuite.VehicleMap) -> Dictionary:
	if vmap == null:
		return {}
	var cls_out: Array[Dictionary] = []
	for c in vmap.clusters:
		var pts_copy: Array = []
		for pv in (c.get("points", []) as Array):
			pts_copy.append(pv)
		var pw_copy: Array = []
		for wv in (c.get("point_weights", []) as Array):
			pw_copy.append(float(wv))
		var pd_copy: Array = []
		for dv in (c.get("point_dirs", []) as Array):
			pd_copy.append(dv)
		cls_out.append({
			"cx": float(c.get("cx", 0.0)),
			"cy": float(c.get("cy", 0.0)),
			"sx": float(c.get("sx", 0.0)),
			"sy": float(c.get("sy", 0.0)),
			"dir_sx": float(c.get("dir_sx", 0.0)),
			"dir_sy": float(c.get("dir_sy", 0.0)),
			"min_x": float(c.get("min_x", 0.0)),
			"max_x": float(c.get("max_x", 0.0)),
			"min_y": float(c.get("min_y", 0.0)),
			"max_y": float(c.get("max_y", 0.0)),
			"count": int(c.get("count", 0)),
			"clear_hits": int(c.get("clear_hits", 0)),
			"points": pts_copy,
			"point_weights": pw_copy,
			"point_dirs": pd_copy,
		})
	return {
		"last_pose_in": vmap.last_pose_in,
		"clusters": cls_out,
	}


static func _restore_vmap_checkpoint(vmap: SensorSuite.VehicleMap, d: Dictionary) -> void:
	if vmap == null or d.is_empty():
		return
	vmap.last_pose_in = _to_v3(d.get("last_pose_in", Vector3.ZERO))
	var out_cls: Array[Dictionary] = []
	var raw_cls: Variant = d.get("clusters", [])
	if raw_cls is Array:
		for c_v in (raw_cls as Array):
			if not (c_v is Dictionary):
				continue
			var c := c_v as Dictionary
			var pts: Array = []
			for pv in (c.get("points", []) as Array):
				pts.append(_to_v2(pv))
			var pws: Array = []
			for wv in (c.get("point_weights", []) as Array):
				pws.append(float(wv))
			var pds: Array = []
			for dv in (c.get("point_dirs", []) as Array):
				pds.append(_to_v2(dv))
			out_cls.append({
				"cx": float(c.get("cx", 0.0)),
				"cy": float(c.get("cy", 0.0)),
				"sx": float(c.get("sx", 0.0)),
				"sy": float(c.get("sy", 0.0)),
				"dir_sx": float(c.get("dir_sx", 0.0)),
				"dir_sy": float(c.get("dir_sy", 0.0)),
				"min_x": float(c.get("min_x", 0.0)),
				"max_x": float(c.get("max_x", 0.0)),
				"min_y": float(c.get("min_y", 0.0)),
				"max_y": float(c.get("max_y", 0.0)),
				"count": int(c.get("count", 0)),
				"clear_hits": int(c.get("clear_hits", 0)),
				"points": pts,
				"point_weights": pws,
				"point_dirs": pds,
			})
	vmap.clusters = out_cls
	vmap._version += 1
	vmap._cached_veh_ver = -1


static func _capture_full_checkpoint(main: Node) -> Dictionary:
	var cp: Dictionary = {
		"sim_time_s": float(main._sim_time_s),
		"sim_ticks": int(main._sim_ticks),
		"tire_contact_settle_ticks": int(main._tire_contact_settle_ticks),
		"manual_flag_override": int(main._manual_flag_override),
		"manual_lift_target_m": float(main._manual_lift_target_m),
		"manual_gate_open": float(main._manual_gate_open),
		"run_recorded_this_match": bool(main._run_recorded_this_match),
		"controller_mode": str(main._controller_mode),
	}
	var rig = main.robot_rig
	if rig != null and is_instance_valid(rig):
		cp["rig"] = {
			"wheel_angles_rad": rig._wheel_angles_rad,
			"encoder_angles_rad": rig._encoder_angles_rad,
			"encoder_tick_accum": rig._encoder_tick_accum,
			"encoder_ticks": rig._encoder_ticks,
			"last_encoder_delta": rig._last_encoder_delta,
			"roller_angle_rad": float(rig._roller_angle_rad),
			"current_lift_m": float(rig._current_lift_m),
			"current_gate_open": float(rig._current_gate_open),
			"victory_flag_up": bool(rig._victory_flag_up),
			"victory_flag_blend": float(rig._victory_flag_blend),
			"cmd_v": float(rig._cmd_v),
			"cmd_w": float(rig._cmd_w),
			"cmd_lift_target_m": float(rig._cmd_lift_target_m),
			"cmd_gate_target_open": float(rig._cmd_gate_target_open),
			"prev_v_m_s": float(rig._prev_v_m_s),
			"prev_duty_lr": rig._prev_duty_lr,
			"energy_mwh": float(rig._energy_mwh),
			"thermal_delta_t_c": float(rig._thermal_delta_t_c),
			"lift_stalled": bool(rig._lift_stalled),
			"gate_stalled": bool(rig._gate_stalled),
			"last_lift_load_n": float(rig._last_lift_load_n),
			"carried_tire_mass_kg": float(rig._carried_tire_mass_kg),
			"effective_com_local_m": rig._effective_com_local_m,
		}
	var mc: MissionController = main._mission
	if mc == null:
		return cp
	var votes_cp: Dictionary = {}
	for vk in mc._tag_votes.keys():
		votes_cp[str(vk)] = int(mc._tag_votes[vk])
	var wb_cp: Array = []
	for wb in mc._last_white_bits:
		wb_cp.append(bool(wb))
	cp["mc"] = {
		"controller_mode": mc.controller_mode,
		"sensed_rl_enabled": mc.sensed_rl_enabled,
		"start_trigger_mode": mc.start_trigger_mode,
		"pico2_firmware_loop_enabled": mc.pico2_firmware_loop_enabled,
		"phase": mc._phase,
		"t": mc._t,
		"t0": mc._t0,
		"start_kind": mc._start_kind,
		"laps": mc._laps,
		"finish_s": mc._finish_s,
		"odometry_m": mc._odometry_m,
		"lap_ref_odo_m": mc._lap_ref_odo_m,
		"flag_down_frames": mc._flag_down_frames,
		"flag_down_s": mc._flag_down_s,
		"flag_up_frames": mc._flag_up_frames,
		"flag_up_s": mc._flag_up_s,
		"flag_armed": mc._flag_armed,
		"flag_servo_up": mc._flag_servo_up,
		"tag_votes": votes_cp,
		"resolved_box": mc._resolved_box,
		"box_source": mc._box_source,
		"green_start": mc._green_start,
		"early_start": mc._early_start,
		"entered": mc._entered,
		"parked": mc._parked,
		"park_overlap_frac": mc._park_overlap_frac,
		"human_abort": mc._human_abort,
		"stop_reason": mc._stop_reason,
		"wall_contacts": mc._wall_contacts.duplicate(),
		"pit_wall_contacts": mc._pit_wall_contacts.duplicate(),
		"vehicle_contacts": mc._vehicle_contacts.duplicate(),
		"contact_cooldown_s": mc._contact_cooldown_s,
		"line_violations": mc._line_violations,
		"was_on_straight_white": mc._was_on_straight_white,
		"events": mc._events.duplicate(true),
		"band_crossings": mc._band_crossings.duplicate(true),
		"last_v_cmd": mc._last_v_cmd,
		"last_w_cmd": mc._last_w_cmd,
		"prev_pose_in": mc._prev_pose_in,
		"sim_pose_in": mc._sim_pose_in,
		"sim_v_in_s": mc._sim_v_in_s,
		"sim_vx_m_s": mc._sim_vx_m_s,
		"sim_vy_m_s": mc._sim_vy_m_s,
		"sim_w_rad_s": mc._sim_w_rad_s,
		"sim_lift_m": mc._sim_lift_m,
		"sim_gate_open": mc._sim_gate_open,
		"sim_wheel_travel_in": mc._sim_wheel_travel_in,
		"sim_enc_counts": mc._sim_enc_counts,
		"sim_enc_accum": mc._sim_enc_accum,
		"sim_last_enc_delta": mc._sim_last_enc_delta,
		"sim_prev_duty_lr": mc._sim_prev_duty_lr,
		"sim_energy_mwh": mc._sim_energy_mwh,
		"sim_thermal_delta_t_c": mc._sim_thermal_delta_t_c,
		"sim_wall_contact_tick": mc._sim_wall_contact_tick,
		"sim_pit_wall_contact_tick": mc._sim_pit_wall_contact_tick,
		"sim_vehicle_contact_tick": mc._sim_vehicle_contact_tick,
		"sim_red_tire_pos_in": mc._sim_red_tire_pos_in,
		"sim_blue_tire_pos_in": mc._sim_blue_tire_pos_in,
		"sim_blue_tire_source_box": mc._sim_blue_tire_source_box,
		"sim_blue_tire_in_intake": mc._sim_blue_tire_in_intake,
		"last_white_bits": wb_cp,
		"has_prev_white": mc._has_prev_white,
		"oracle_reads_count": mc._oracle_reads_count,
		"last_cam_read": mc._last_cam_read.duplicate(true),
		"last_encoder_delta_step": mc._last_encoder_delta_step,
		"sensed_v_in_s": mc._sensed_v_in_s,
		"sensed_w_rad_s": mc._sensed_w_rad_s,
		"prev_sensed_v_in_s": mc._prev_sensed_v_in_s,
		"sensed_contact_cooldown_s": mc._sensed_contact_cooldown_s,
		"sensed_stall_contact_s": mc._sensed_stall_contact_s,
		"sensed_wall_contact_tick": mc._sensed_wall_contact_tick,
		"sensed_vehicle_contact_tick": mc._sensed_vehicle_contact_tick,
		"i2c_tof_accum_s": mc._i2c_tof_accum_s,
		"i2c_tof_fresh": mc._i2c_tof_fresh,
		"i2c_wall_cached_sample": mc._i2c_wall_cached_sample.duplicate(),
		"pico2_shaper_speed_m_s": mc._pico2_shaper_speed_m_s,
		"pico2_shaper_yaw_rad_s": mc._pico2_shaper_yaw_rad_s,
		"pico2_pi_int_l": mc._pico2_pi_int_l,
		"pico2_pi_int_r": mc._pico2_pi_int_r,
		"pico2_pi_out_l": mc._pico2_pi_out_l,
		"pico2_pi_out_r": mc._pico2_pi_out_r,
		"pico2_last_duty_l": mc._pico2_last_duty_l,
		"pico2_last_duty_r": mc._pico2_last_duty_r,
		"pico2_last_target_rpm_l": mc._pico2_last_target_rpm_l,
		"pico2_last_target_rpm_r": mc._pico2_last_target_rpm_r,
		"pico2_enc_accum": mc._pico2_enc_accum,
		"pico2_enc_counts": mc._pico2_enc_counts,
		"pico2_accum_s": mc._pico2_accum_s,
		"pico2_carry_enc": mc._pico2_carry_enc,
		"pico2_tick_count": mc._pico2_tick_count,
		"pico2_prev_phase": mc._pico2_prev_phase,
		"pico2_prev_rec_phase": mc._pico2_prev_rec_phase,
		"pico2_prev_exch_sub": mc._pico2_prev_exch_sub,
		"rng_seed": str(mc._sensor_rng.seed) if mc._sensor_rng != null else "100",
		"rng_state": str(mc._sensor_rng.state) if mc._sensor_rng != null else "0",
	}
	cp["ekf"] = _capture_ekf_checkpoint(mc._ekf)
	cp["vmap"] = _capture_vmap_checkpoint(mc._vmap)

	var rp: MissionRoutePlanner = mc._route_planner
	if rp != null:
		var routes_pts: Dictionary = {}
		for rk in rp.routes.keys():
			var r_obj: Variant = rp.routes[rk]
			if r_obj != null:
				routes_pts[str(rk)] = r_obj.pts
		cp["routes_pts"] = routes_pts
		cp["rp"] = {
			"route_name": rp.route_name,
			"route_index": rp.route_index,
			"route_done": rp.route_done,
			"cw_merge_y": rp.cw_merge_y,
			"pit_stage": rp.pit_stage,
			"exit_pit_replanned": rp.exit_pit_replanned,
			"exit_pit_cleared_rails": rp.exit_pit_cleared_rails,
			"to_pit_replanned": rp.to_pit_replanned,
			"stall_spot_count": rp.stall_spot_count,
			"lane_flip_ids": rp.lane_flip_ids.duplicate(true),
			"replanned_vehicle_count": rp.replanned_vehicle_count,
			"replan_count": rp.replan_count,
			"last_sensed_replan_t": rp.last_sensed_replan_t,
			"last_sensed_centers": rp.last_sensed_centers.duplicate(true),
			"last_ekf_cov_xy_trace": rp.last_ekf_cov_xy_trace,
			"last_cov_inflate_in": rp.last_cov_inflate_in,
			"oracle_reads_count": rp.oracle_reads_count,
			"lap_length_in": rp.lap_length_in,
		}

	var ex: MissionExchangeSm = mc._exchange_sm
	if ex != null:
		cp["ex"] = {
			"resolved_box": ex.resolved_box,
			"exchange_started_s": ex.exchange_started_s,
			"exchange_attempt": ex.exchange_attempt,
			"align_retries": ex.align_retries,
			"exchange_result": ex.exchange_result,
			"exchange_subphase": ex.exchange_subphase,
			"subphase_t": ex.subphase_t,
			"fork_stage_motion": ex.fork_stage_motion,
			"fork_stage_y": ex.fork_stage_y,
			"fork_lateral_y": ex.fork_lateral_y,
			"fork_lateral_direction": ex.fork_lateral_direction,
			"fork_recenter_reverse": ex.fork_recenter_reverse,
			"fork_retry_start_x": ex.fork_retry_start_x,
			"fork_align_deadline_s": ex.fork_align_deadline_s,
			"fork_settle_s": ex.fork_settle_s,
			"fork_stall_s": ex.fork_stall_s,
			"fork_stale_s": ex.fork_stale_s,
			"fork_acquisition_complete": ex.fork_acquisition_complete,
			"blue_close_reason": ex.blue_close_reason,
			"blue_retry_reason": ex.blue_retry_reason,
			"exchange_drop_anchor_in": ex.exchange_drop_anchor_in,
			"red_tire_carried": ex.red_tire_carried,
			"red_dropped": ex.red_dropped,
			"red_drop_location": ex.red_drop_location,
			"red_tire_last_pos_in": ex.red_tire_last_pos_in,
			"blue_tire_carried": ex.blue_tire_carried,
			"blue_acquired": ex.blue_acquired,
			"blue_source_location": ex.blue_source_location,
			"blue_revoked": ex.blue_revoked,
			"oracle_reads_count": ex.oracle_reads_count,
			"referee_reads_count": ex.referee_reads_count,
		}

	var wd: MissionWatchdog = mc._watchdog
	if wd != null:
		cp["wd"] = {
			"stall_anchor_pos": wd.stall_anchor_pos,
			"stall_anchor_heading": wd.stall_anchor_heading,
			"stall_anchor_t": wd.stall_anchor_t,
			"trans_stall_anchor_pos": wd.trans_stall_anchor_pos,
			"trans_stall_t": wd.trans_stall_t,
			"recovery_phase": wd.recovery_phase,
			"recovery_t": wd.recovery_t,
			"recovery_v": wd.recovery_v,
			"recovery_w": wd.recovery_w,
			"last_rev_stuck": wd.last_rev_stuck,
			"rev_stuck_streak": wd.rev_stuck_streak,
			"last_recovery_w_sign": wd.last_recovery_w_sign,
			"stall_recoveries": wd.stall_recoveries,
			"stall_spot": wd.stall_spot,
			"stall_spot_count": wd.stall_spot_count,
			"tipped_t": wd.tipped_t,
			"oracle_reads_count": wd.oracle_reads_count,
		}

	var tl: MissionTelemetryLog = mc._telemetry_log
	if tl != null:
		var pw_cp: Array = []
		for wb2 in tl.mlog_prev_white:
			pw_cp.append(bool(wb2))
		cp["tl"] = {
			"mlog_dt_accum": tl.mlog_dt_accum,
			"mlog_enc_frac": tl.mlog_enc_frac,
			"mlog_enc_accum": tl.mlog_enc_accum,
			"mlog_gyro_sum": tl.mlog_gyro_sum,
			"mlog_gyro_cnt": tl.mlog_gyro_cnt,
			"mlog_prev_white": pw_cp,
			"mlog_has_prev_white": tl.mlog_has_prev_white,
			"mlog_last_wall_tof": tl.mlog_last_wall_tof.duplicate(),
			"mlog_pending_obs": tl.mlog_pending_obs.duplicate(true),
			"min_wall_clearance_in": tl.min_wall_clearance_in,
			"min_veh_clearance_in": tl.min_veh_clearance_in,
			"min_wall_phase": tl.min_wall_phase,
			"min_veh_phase": tl.min_veh_phase,
			"mlog_record_count": tl.mlog_records.size(),
		}

	return cp


static func _restore_full_checkpoint(main: Node, cp: Dictionary) -> void:
	if cp.is_empty():
		return
	main._sim_time_s = float(cp.get("sim_time_s", main._sim_time_s))
	main._sim_ticks = int(cp.get("sim_ticks", main._sim_ticks))
	main._tire_contact_settle_ticks = int(cp.get("tire_contact_settle_ticks", 0))
	main._manual_flag_override = int(cp.get("manual_flag_override", -1))
	main._manual_lift_target_m = float(cp.get("manual_lift_target_m", main._manual_lift_target_m))
	main._manual_gate_open = float(cp.get("manual_gate_open", main._manual_gate_open))
	main._run_recorded_this_match = bool(cp.get("run_recorded_this_match", false))
	var cp_ctrl := str(cp.get("controller_mode", ""))
	if not cp_ctrl.is_empty() and cp_ctrl in MissionController.VALID_MODES:
		main._controller_mode = cp_ctrl

	var rig = main.robot_rig
	var rig_v: Variant = cp.get("rig", null)
	if rig != null and is_instance_valid(rig) and rig_v is Dictionary:
		var rd := rig_v as Dictionary
		rig._wheel_angles_rad = _to_v2(rd.get("wheel_angles_rad", rig._wheel_angles_rad))
		rig._encoder_angles_rad = _to_v2(rd.get("encoder_angles_rad", rig._encoder_angles_rad))
		rig._encoder_tick_accum = _to_v2(rd.get("encoder_tick_accum", rig._encoder_tick_accum))
		rig._encoder_ticks = _to_v2i(rd.get("encoder_ticks", rig._encoder_ticks))
		rig._last_encoder_delta = _to_v2(rd.get("last_encoder_delta", rig._last_encoder_delta))
		rig._roller_angle_rad = float(rd.get("roller_angle_rad", rig._roller_angle_rad))
		rig._current_lift_m = float(rd.get("current_lift_m", rig._current_lift_m))
		rig._current_gate_open = float(rd.get("current_gate_open", rig._current_gate_open))
		rig._victory_flag_up = bool(rd.get("victory_flag_up", rig._victory_flag_up))
		rig._victory_flag_blend = float(rd.get("victory_flag_blend", rig._victory_flag_blend))
		rig._cmd_v = float(rd.get("cmd_v", 0.0))
		rig._cmd_w = float(rd.get("cmd_w", 0.0))
		rig._cmd_lift_target_m = float(rd.get("cmd_lift_target_m", rig._current_lift_m))
		rig._cmd_gate_target_open = float(rd.get("cmd_gate_target_open", rig._current_gate_open))
		rig._prev_v_m_s = float(rd.get("prev_v_m_s", 0.0))
		rig._prev_duty_lr = _to_v2(rd.get("prev_duty_lr", Vector2.ZERO))
		rig._energy_mwh = float(rd.get("energy_mwh", 0.0))
		rig._thermal_delta_t_c = float(rd.get("thermal_delta_t_c", 0.0))
		rig._lift_stalled = bool(rd.get("lift_stalled", false))
		rig._gate_stalled = bool(rd.get("gate_stalled", false))
		rig._last_lift_load_n = float(rd.get("last_lift_load_n", 0.0))
		rig._carried_tire_mass_kg = float(rd.get("carried_tire_mass_kg", 0.0))
		rig._effective_com_local_m = _to_v3(rd.get("effective_com_local_m", rig._base_com_local_m))
		rig.center_of_mass = rig._effective_com_local_m

	var mc: MissionController = main._mission
	if mc == null:
		return
	var mc_v: Variant = cp.get("mc", null)
	if mc_v is Dictionary:
		var md := mc_v as Dictionary
		mc.controller_mode = str(md.get("controller_mode", mc.controller_mode))
		mc.sensed_rl_enabled = bool(md.get("sensed_rl_enabled", mc.sensed_rl_enabled))
		mc.start_trigger_mode = str(md.get("start_trigger_mode", mc.start_trigger_mode))
		mc.pico2_firmware_loop_enabled = bool(md.get("pico2_firmware_loop_enabled", mc.pico2_firmware_loop_enabled))
		mc._phase = str(md.get("phase", mc._phase))
		mc._t = float(md.get("t", mc._t))
		mc._t0 = float(md.get("t0", mc._t0))
		mc._start_kind = str(md.get("start_kind", ""))
		mc._laps = int(md.get("laps", 0))
		mc._finish_s = float(md.get("finish_s", -1.0))
		mc._odometry_m = float(md.get("odometry_m", 0.0))
		mc._lap_ref_odo_m = float(md.get("lap_ref_odo_m", 0.0))
		mc._flag_down_frames = int(md.get("flag_down_frames", 0))
		mc._flag_down_s = float(md.get("flag_down_s", 0.0))
		mc._flag_up_frames = int(md.get("flag_up_frames", 0))
		mc._flag_up_s = float(md.get("flag_up_s", 0.0))
		mc._flag_armed = bool(md.get("flag_armed", false))
		mc._flag_servo_up = bool(md.get("flag_servo_up", false))
		mc._tag_votes.clear()
		var tv_raw: Variant = md.get("tag_votes", {})
		if tv_raw is Dictionary:
			for vk in (tv_raw as Dictionary).keys():
				mc._tag_votes[int(vk)] = int((tv_raw as Dictionary)[vk])
		mc._resolved_box = int(md.get("resolved_box", 1))
		mc._box_source = str(md.get("box_source", ""))
		mc._green_start = bool(md.get("green_start", false))
		mc._early_start = bool(md.get("early_start", false))
		mc._entered = bool(md.get("entered", false))
		mc._parked = bool(md.get("parked", false))
		mc._park_overlap_frac = float(md.get("park_overlap_frac", 0.0))
		mc._human_abort = bool(md.get("human_abort", false))
		mc._stop_reason = str(md.get("stop_reason", ""))
		var wc_in: Array = md.get("wall_contacts", [0, 0, 0]) as Array
		mc._wall_contacts = [
			int(wc_in[0]) if wc_in.size() > 0 else 0,
			int(wc_in[1]) if wc_in.size() > 1 else 0,
			int(wc_in[2]) if wc_in.size() > 2 else 0,
		]
		var pwc_in: Array = md.get("pit_wall_contacts", [0, 0, 0]) as Array
		mc._pit_wall_contacts = [
			int(pwc_in[0]) if pwc_in.size() > 0 else 0,
			int(pwc_in[1]) if pwc_in.size() > 1 else 0,
			int(pwc_in[2]) if pwc_in.size() > 2 else 0,
		]
		var vc_in: Array = md.get("vehicle_contacts", [0, 0, 0]) as Array
		mc._vehicle_contacts = [
			int(vc_in[0]) if vc_in.size() > 0 else 0,
			int(vc_in[1]) if vc_in.size() > 1 else 0,
			int(vc_in[2]) if vc_in.size() > 2 else 0,
		]
		mc._contact_cooldown_s = float(md.get("contact_cooldown_s", 0.0))
		mc._line_violations = int(md.get("line_violations", 0))
		mc._was_on_straight_white = bool(md.get("was_on_straight_white", false))
		mc._events = (md.get("events", {}) as Dictionary).duplicate(true)
		var bc_out: Array[Dictionary] = []
		for bce in (md.get("band_crossings", []) as Array):
			if bce is Dictionary:
				bc_out.append((bce as Dictionary).duplicate(true))
		mc._band_crossings = bc_out
		mc._last_v_cmd = float(md.get("last_v_cmd", 0.0))
		mc._last_w_cmd = float(md.get("last_w_cmd", 0.0))
		mc._prev_pose_in = _to_v3(md.get("prev_pose_in", Vector3.ZERO))
		mc._sim_pose_in = _to_v3(md.get("sim_pose_in", Vector3.ZERO))
		mc._sim_v_in_s = float(md.get("sim_v_in_s", 0.0))
		mc._sim_vx_m_s = float(md.get("sim_vx_m_s", 0.0))
		mc._sim_vy_m_s = float(md.get("sim_vy_m_s", 0.0))
		mc._sim_w_rad_s = float(md.get("sim_w_rad_s", 0.0))
		mc._sim_lift_m = float(md.get("sim_lift_m", 0.045))
		mc._sim_gate_open = float(md.get("sim_gate_open", 0.0))
		mc._sim_wheel_travel_in = _to_v2(md.get("sim_wheel_travel_in", Vector2.ZERO))
		mc._sim_enc_counts = _to_v2i(md.get("sim_enc_counts", Vector2i.ZERO))
		mc._sim_enc_accum = _to_v2(md.get("sim_enc_accum", Vector2.ZERO))
		mc._sim_last_enc_delta = _to_v2(md.get("sim_last_enc_delta", Vector2.ZERO))
		mc._sim_prev_duty_lr = _to_v2(md.get("sim_prev_duty_lr", Vector2.ZERO))
		mc._sim_energy_mwh = float(md.get("sim_energy_mwh", 0.0))
		mc._sim_thermal_delta_t_c = float(md.get("sim_thermal_delta_t_c", 0.0))
		mc._sim_wall_contact_tick = bool(md.get("sim_wall_contact_tick", false))
		mc._sim_pit_wall_contact_tick = bool(md.get("sim_pit_wall_contact_tick", false))
		mc._sim_vehicle_contact_tick = bool(md.get("sim_vehicle_contact_tick", false))
		mc._sim_red_tire_pos_in = _to_v2(md.get("sim_red_tire_pos_in", Vector2.ZERO))
		mc._sim_blue_tire_pos_in = _to_v2(md.get("sim_blue_tire_pos_in", Vector2.ZERO))
		mc._sim_blue_tire_source_box = int(md.get("sim_blue_tire_source_box", 1))
		mc._sim_blue_tire_in_intake = bool(md.get("sim_blue_tire_in_intake", false))
		var wb_out: Array[bool] = []
		for wbv in (md.get("last_white_bits", []) as Array):
			wb_out.append(bool(wbv))
		mc._last_white_bits = wb_out
		mc._has_prev_white = bool(md.get("has_prev_white", false))
		mc._oracle_reads_count = int(md.get("oracle_reads_count", 0))
		mc._last_cam_read = (md.get("last_cam_read", {}) as Dictionary).duplicate(true)
		mc._sensed_blue_tire_est_in = _to_v2(md.get("sensed_blue_tire_est_in", Vector2.ZERO))
		mc._has_sensed_blue_tire_est = bool(md.get("has_sensed_blue_tire_est", false))
		mc._blue_tire_est_observed_at_s = float(md.get("blue_tire_est_observed_at_s", -1.0))
		mc._last_encoder_delta_step = _to_v2(md.get("last_encoder_delta_step", Vector2.ZERO))
		mc._sensed_v_in_s = float(md.get("sensed_v_in_s", 0.0))
		mc._sensed_w_rad_s = float(md.get("sensed_w_rad_s", 0.0))
		mc._prev_sensed_v_in_s = float(md.get("prev_sensed_v_in_s", 0.0))
		mc._sensed_contact_cooldown_s = float(md.get("sensed_contact_cooldown_s", 0.0))
		mc._sensed_stall_contact_s = float(md.get("sensed_stall_contact_s", 0.0))
		mc._sensed_wall_contact_tick = bool(md.get("sensed_wall_contact_tick", false))
		mc._sensed_vehicle_contact_tick = bool(md.get("sensed_vehicle_contact_tick", false))
		mc._i2c_tof_accum_s = float(md.get("i2c_tof_accum_s", 1.0))
		mc._i2c_tof_fresh = bool(md.get("i2c_tof_fresh", true))
		mc._i2c_wall_cached_sample = (md.get("i2c_wall_cached_sample", [null, null, null, null]) as Array).duplicate()
		mc._pico2_shaper_speed_m_s = float(md.get("pico2_shaper_speed_m_s", 0.0))
		mc._pico2_shaper_yaw_rad_s = float(md.get("pico2_shaper_yaw_rad_s", 0.0))
		mc._pico2_pi_int_l = float(md.get("pico2_pi_int_l", 0.0))
		mc._pico2_pi_int_r = float(md.get("pico2_pi_int_r", 0.0))
		mc._pico2_pi_out_l = float(md.get("pico2_pi_out_l", 0.0))
		mc._pico2_pi_out_r = float(md.get("pico2_pi_out_r", 0.0))
		mc._pico2_last_duty_l = float(md.get("pico2_last_duty_l", 0.0))
		mc._pico2_last_duty_r = float(md.get("pico2_last_duty_r", 0.0))
		mc._pico2_last_target_rpm_l = float(md.get("pico2_last_target_rpm_l", 0.0))
		mc._pico2_last_target_rpm_r = float(md.get("pico2_last_target_rpm_r", 0.0))
		mc._pico2_enc_accum = _to_v2(md.get("pico2_enc_accum", Vector2.ZERO))
		mc._pico2_enc_counts = _to_v2i(md.get("pico2_enc_counts", Vector2i.ZERO))
		mc._pico2_accum_s = float(md.get("pico2_accum_s", 0.0))
		mc._pico2_carry_enc = _to_v2(md.get("pico2_carry_enc", Vector2.ZERO))
		mc._pico2_tick_count = int(md.get("pico2_tick_count", 0))
		var ctx_wd := {}
		var cp_wd_v: Variant = cp.get("wd", null)
		if cp_wd_v is Dictionary:
			ctx_wd = cp_wd_v as Dictionary
		var ctx_ex := {}
		var cp_ex_v: Variant = cp.get("ex", null)
		if cp_ex_v is Dictionary:
			ctx_ex = cp_ex_v as Dictionary
		mc._pico2_prev_phase = str(md.get("pico2_prev_phase", md.get("phase", "")))
		mc._pico2_prev_rec_phase = str(md.get("pico2_prev_rec_phase", ctx_wd.get("recovery_phase", "")))
		mc._pico2_prev_exch_sub = str(md.get("pico2_prev_exch_sub", md.get("exchange_subphase", ctx_ex.get("exchange_subphase", ""))))
		if mc._sensor_rng == null:
			mc._sensor_rng = RandomNumberGenerator.new()
		if md.has("rng_seed"):
			mc._sensor_rng.seed = _to_i64(md["rng_seed"], 100)
		if md.has("rng_state"):
			mc._sensor_rng.state = _to_i64(md["rng_state"], mc._sensor_rng.state)

	var ekf_v: Variant = cp.get("ekf", null)
	if ekf_v is Dictionary:
		_restore_ekf_checkpoint(mc._ekf, ekf_v as Dictionary)
	var vmap_v: Variant = cp.get("vmap", null)
	if vmap_v is Dictionary:
		_restore_vmap_checkpoint(mc._vmap, vmap_v as Dictionary)

	var rp: MissionRoutePlanner = mc._route_planner
	var rp_v: Variant = cp.get("rp", null)
	if rp != null and rp_v is Dictionary:
		var rpd := rp_v as Dictionary
		rp.route_name = str(rpd.get("route_name", rp.route_name))
		rp.route_index = int(rpd.get("route_index", 0))
		rp.route_done = bool(rpd.get("route_done", false))
		rp.cw_merge_y = float(rpd.get("cw_merge_y", 31.5))
		rp.pit_stage = str(rpd.get("pit_stage", ""))
		rp.exit_pit_replanned = bool(rpd.get("exit_pit_replanned", false))
		rp.exit_pit_cleared_rails = bool(rpd.get("exit_pit_cleared_rails", false))
		rp.to_pit_replanned = bool(rpd.get("to_pit_replanned", false))
		rp.stall_spot_count = int(rpd.get("stall_spot_count", 0))
		rp.lane_flip_ids = (rpd.get("lane_flip_ids", {}) as Dictionary).duplicate(true)
		rp.replanned_vehicle_count = int(rpd.get("replanned_vehicle_count", 0))
		rp.replan_count = int(rpd.get("replan_count", 0))
		rp.last_sensed_replan_t = float(rpd.get("last_sensed_replan_t", -10.0))
		rp.last_sensed_centers = (rpd.get("last_sensed_centers", {}) as Dictionary).duplicate(true)
		rp.last_ekf_cov_xy_trace = float(rpd.get("last_ekf_cov_xy_trace", 0.0))
		rp.last_cov_inflate_in = float(rpd.get("last_cov_inflate_in", 0.0))
		rp.oracle_reads_count = int(rpd.get("oracle_reads_count", 0))
		rp.lap_length_in = float(rpd.get("lap_length_in", rp.lap_length_in))
		var rpts_v: Variant = cp.get("routes_pts", null)
		if rpts_v is Dictionary and not (rpts_v as Dictionary).is_empty():
			var rpts_d := rpts_v as Dictionary
			rp.routes.clear()
			for rk in rpts_d.keys():
				if rpts_d[rk] is PackedVector2Array:
					rp.routes[str(rk)] = MissionController.RoutePath.new(rpts_d[rk] as PackedVector2Array)
		elif rp.routes.is_empty():
			rp.build_routes()

	var ex: MissionExchangeSm = mc._exchange_sm
	var ex_v: Variant = cp.get("ex", null)
	if ex != null and ex_v is Dictionary:
		var exd := ex_v as Dictionary
		ex.resolved_box = int(exd.get("resolved_box", mc._resolved_box))
		ex.exchange_started_s = float(exd.get("exchange_started_s", -1.0))
		ex.exchange_attempt = int(exd.get("exchange_attempt", 0))
		ex.align_retries = int(exd.get("align_retries", 0))
		ex.exchange_result = str(exd.get("exchange_result", ""))
		ex.exchange_subphase = str(exd.get("exchange_subphase", "none"))
		ex.subphase_t = float(exd.get("subphase_t", 0.0))
		ex.fork_stage_motion = str(exd.get("fork_stage_motion", "back_x"))
		ex.fork_stage_y = float(exd.get("fork_stage_y", 0.0))
		ex.fork_lateral_y = float(exd.get("fork_lateral_y", 0.0))
		ex.fork_lateral_direction = float(exd.get("fork_lateral_direction", 0.0))
		ex.fork_recenter_reverse = bool(exd.get("fork_recenter_reverse", false))
		ex.fork_retry_start_x = float(exd.get("fork_retry_start_x", mc._ekf.get_pose_in().x))
		ex.fork_align_deadline_s = float(exd.get("fork_align_deadline_s", 3.0))
		ex.fork_settle_s = float(exd.get("fork_settle_s", 0.0))
		ex.fork_stall_s = float(exd.get("fork_stall_s", 0.0))
		ex.fork_stale_s = float(exd.get("fork_stale_s", 0.0))
		ex.fork_acquisition_complete = bool(exd.get("fork_acquisition_complete", false))
		ex.blue_close_reason = str(exd.get("blue_close_reason", ""))
		ex.blue_retry_reason = str(exd.get("blue_retry_reason", ""))
		ex.exchange_drop_anchor_in = _to_v2(exd.get("exchange_drop_anchor_in", Vector2.ZERO))
		ex.red_tire_carried = bool(exd.get("red_tire_carried", true))
		ex.red_dropped = bool(exd.get("red_dropped", false))
		ex.red_drop_location = str(exd.get("red_drop_location", "none"))
		ex.red_tire_last_pos_in = _to_v2(exd.get("red_tire_last_pos_in", Vector2.ZERO))
		ex.blue_tire_carried = bool(exd.get("blue_tire_carried", false))
		ex.blue_acquired = bool(exd.get("blue_acquired", false))
		ex.blue_source_location = str(exd.get("blue_source_location", "none"))
		ex.blue_revoked = bool(exd.get("blue_revoked", false))
		ex.oracle_reads_count = int(exd.get("oracle_reads_count", 0))
		ex.referee_reads_count = int(exd.get("referee_reads_count", 0))

	var wd: MissionWatchdog = mc._watchdog
	var wd_v: Variant = cp.get("wd", null)
	if wd != null and wd_v is Dictionary:
		var wdd := wd_v as Dictionary
		wd.stall_anchor_pos = _to_v2(wdd.get("stall_anchor_pos", Vector2.ZERO))
		wd.stall_anchor_heading = float(wdd.get("stall_anchor_heading", 0.0))
		wd.stall_anchor_t = float(wdd.get("stall_anchor_t", 0.0))
		wd.trans_stall_anchor_pos = _to_v2(wdd.get("trans_stall_anchor_pos", Vector2.ZERO))
		wd.trans_stall_t = float(wdd.get("trans_stall_t", 0.0))
		wd.recovery_phase = str(wdd.get("recovery_phase", ""))
		wd.recovery_t = float(wdd.get("recovery_t", 0.0))
		wd.recovery_v = float(wdd.get("recovery_v", -0.35))
		wd.recovery_w = float(wdd.get("recovery_w", 0.0))
		wd.last_rev_stuck = bool(wdd.get("last_rev_stuck", false))
		wd.rev_stuck_streak = int(wdd.get("rev_stuck_streak", 0))
		wd.last_recovery_w_sign = float(wdd.get("last_recovery_w_sign", 1.0))
		wd.stall_recoveries = int(wdd.get("stall_recoveries", 0))
		wd.stall_spot = _to_v2(wdd.get("stall_spot", Vector2.ZERO))
		wd.stall_spot_count = int(wdd.get("stall_spot_count", 0))
		wd.tipped_t = float(wdd.get("tipped_t", 0.0))
		wd.oracle_reads_count = int(wdd.get("oracle_reads_count", 0))

	var tl: MissionTelemetryLog = mc._telemetry_log
	var tl_v: Variant = cp.get("tl", null)
	if tl != null and tl_v is Dictionary:
		var tld := tl_v as Dictionary
		tl.mlog_dt_accum = float(tld.get("mlog_dt_accum", 0.0))
		tl.mlog_enc_frac = _to_v2(tld.get("mlog_enc_frac", Vector2.ZERO))
		tl.mlog_enc_accum = _to_v2i(tld.get("mlog_enc_accum", Vector2i.ZERO))
		tl.mlog_gyro_sum = float(tld.get("mlog_gyro_sum", 0.0))
		tl.mlog_gyro_cnt = int(tld.get("mlog_gyro_cnt", 0))
		var pw_out: Array[bool] = []
		for wbv2 in (tld.get("mlog_prev_white", []) as Array):
			pw_out.append(bool(wbv2))
		tl.mlog_prev_white = pw_out
		tl.mlog_has_prev_white = bool(tld.get("mlog_has_prev_white", false))
		tl.mlog_last_wall_tof = (tld.get("mlog_last_wall_tof", [null, null, null, null]) as Array).duplicate()
		tl.mlog_pending_obs = (tld.get("mlog_pending_obs", {}) as Dictionary).duplicate(true)
		tl.min_wall_clearance_in = float(tld.get("min_wall_clearance_in", INF))
		tl.min_veh_clearance_in = float(tld.get("min_veh_clearance_in", INF))
		tl.min_wall_phase = str(tld.get("min_wall_phase", ""))
		tl.min_veh_phase = str(tld.get("min_veh_phase", ""))
		var rec_cnt := maxi(0, int(tld.get("mlog_record_count", tl.mlog_records.size())))
		if tl.mlog_records.size() > rec_cnt:
			tl.mlog_records = tl.mlog_records.slice(0, rec_cnt)


static func _rebuild_last_mission_out(main: Node, cur_pose: Vector3) -> Dictionary:
	var mc: MissionController = main._mission
	if mc == null:
		return (main._last_mission_out as Dictionary).duplicate(true)
	var planned_pts := PackedVector2Array()
	if not mc._route_name.is_empty() and mc._routes.has(mc._route_name):
		planned_pts = (mc._routes[mc._route_name] as MissionController.RoutePath).pts
	var ekf_pose := mc._ekf.get_pose_in()
	var sensed_vehicles := mc._vmap.vehicles()
	var clearance_margins_payload := mc.get_clearance_margins()
	var zero_oracle_audit_payload := mc.get_zero_oracle_audit()
	var plush_live := mc._sim_plush_live.duplicate(true)
	return {
		"diag_suppressed": false,
		"v_cmd": mc._last_v_cmd,
		"w_cmd": mc._last_w_cmd,
		"lift_target_m": mc._sim_lift_m,
		"gate_target_open": mc._sim_gate_open,
		"phase": mc._phase,
		"exchange_subphase": mc._exchange_subphase,
		"score_breakdown": mc.compute_score(),
		"events": mc._events.duplicate(true),
		"events_count": mc._events.size(),
		"events_live_count": mc._events.size(),
		"planned_path_in": planned_pts,
		"ekf_pose_in": ekf_pose,
		"ekf_cov_xy_trace": mc._ekf.get_covariance_xy_trace(),
		"ekf_errors": mc._ekf.get_errors(cur_pose, false),
		"tof_hits": [],
		"tof_hits_count": 0,
		"sensed_vehicles": sensed_vehicles,
		"sensed_vehicles_count": (sensed_vehicles as Array).size(),
		"camera_read": mc._last_cam_read.duplicate(true),
		"human_abort": mc._human_abort,
		"stop_reason": mc._stop_reason,
		"stall_recoveries": mc._stall_recoveries,
		"recovery_phase": mc._recovery_phase,
		"line_violations": mc._line_violations,
		"laps": mc._laps,
		"assigned_box": mc._resolved_box,
		"box_source": mc._box_source,
		"pose_in": cur_pose,
		"odometry_m": mc._odometry_m,
		"band_crossings": mc._band_crossings.duplicate(true),
		"band_crossings_count": mc._band_crossings.size(),
		"band_crossings_live_count": mc._band_crossings.size(),
		"plush_obstacles_live": plush_live,
		"plush_obstacles_live_count": plush_live.size(),
		"clearance_margins": clearance_margins_payload,
		"clearance_margins_count": clearance_margins_payload.size(),
		"zero_oracle_audit": zero_oracle_audit_payload,
		"zero_oracle_audit_count": zero_oracle_audit_payload.size(),
	}


static func summarize_replay_frame(fr: Dictionary) -> Dictionary:
	if fr.is_empty():
		return {}
	var p: Vector3 = fr.get("pose_in", Vector3.ZERO) as Vector3
	return {
		"time_s": snappedf(float(fr.get("time_s", 0.0)), 0.01),
		"pose_in": [snappedf(p.x, 0.01), snappedf(p.y, 0.01), snappedf(p.z, 0.001)],
		"phase": str(fr.get("phase", "WAIT_START")),
		"laps": int(fr.get("laps", 0)),
		"score_total": int(fr.get("score_total", 0)),
		"park_overlap_frac": snappedf(float(fr.get("park_overlap_frac", 0.0)), 0.001),
		"wall_contact": bool(fr.get("wall_contact", false)),
		"vehicle_contact": bool(fr.get("vehicle_contact", false)),
	}
