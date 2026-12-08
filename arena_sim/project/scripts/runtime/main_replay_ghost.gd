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


func fork_replay_live(main: Node) -> Dictionary:
	if main._replay == null or main._replay.get_frame_count() <= 0:
		return {"ok": false, "error": "No recorded replay frames available to fork"}
	if not bool(main._replay_active):
		return {"ok": false, "error": "Activate replay scrubber before forking live"}
	var idx := clampi(int(main._replay_index), 0, main._replay.get_frame_count() - 1)
	var fr: Dictionary = main._replay.get_frame(idx)
	if fr.is_empty():
		return {"ok": false, "error": "Selected replay frame is empty"}
	pin_reference_ghost(main, "Forked Reference")
	main._replay_active = false
	main._replay_playing = false
	if main._live_replay_backup != null:
		main._replay = main._live_replay_backup
		main._live_replay_backup = null
	main._imported_replay_meta.clear()
	apply_replay_frame(main, idx)
	main._replay_live_snapshot.clear()
	main._sim_time_s = float(fr.get("time_s", main._sim_time_s))
	main._paused = false
	main._apply_pause_physics_state(false)
	main._refresh_overlays_and_hud(true)
	return {"ok": true, "forked_index": idx, "sim_time_s": float(main._sim_time_s)}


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
	if arena != null:
		snap["start_flag_up"] = arena.is_start_flag_up()
		var rt: RigidBody3D = arena.get_red_tire()
		if rt != null and is_instance_valid(rt):
			snap["red_xf"] = rt.global_transform if rt.is_inside_tree() else rt.transform
		var bt: RigidBody3D = arena.get_blue_tire()
		if bt != null and is_instance_valid(bt):
			snap["blue_xf"] = bt.global_transform if bt.is_inside_tree() else bt.transform
		var plush_xfs: Array[Transform3D] = []
		for pb in arena.get_plush_bodies():
			if pb != null and is_instance_valid(pb):
				plush_xfs.append(pb.global_transform if pb.is_inside_tree() else pb.transform)
		snap["plush_xfs"] = plush_xfs
	if overlay != null:
		snap["trail_points"] = overlay.get_trail_points().duplicate()
		snap["ekf_trail_points"] = overlay.get_ekf_trail_points().duplicate()
	snap["ekf_pose_in"] = main._last_mission_out.get("ekf_pose_in", snap.get("pose_in", Vector3.ZERO))
	main._replay_live_snapshot = snap


func restore_replay_live_snapshot(main: Node) -> void:
	var snap: Dictionary = main._replay_live_snapshot
	if snap.is_empty():
		return
	var rig = main.robot_rig
	var arena = main.arena_builder
	var overlay = main.sensor_overlay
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
	if arena != null:
		if snap.has("start_flag_up"):
			arena.set_start_flag_up(bool(snap["start_flag_up"]))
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


func apply_replay_frame(main: Node, idx: int) -> void:
	if main._replay == null or main._replay.get_frame_count() <= 0:
		return
	var fr: Dictionary = main._replay.get_frame(idx)
	if fr.is_empty():
		return
	var rig = main.robot_rig
	var arena = main.arena_builder
	var overlay = main.sensor_overlay
	if rig != null and is_instance_valid(rig):
		rig.apply_replay_pose(
			fr.get("pose_in", Vector3.ZERO) as Vector3,
			fr.get("wheel_angles", Vector2.ZERO) as Vector2,
			float(fr.get("lift_m", 0.0)),
			float(fr.get("gate_open", 0.0)),
			bool(fr.get("flag_up", false))
		)
		rig.update_ekf_ghost(
			fr.get("ekf_pose_in", fr.get("pose_in", Vector3.ZERO)) as Vector3,
			bool(main._ekf_ghost_visible) or bool(main._replay_active)
		)
	if overlay != null:
		var trails: Dictionary = main._replay.get_trails_up_to(idx)
		overlay.set_trail_points(
			trails.get("ground_truth", PackedVector2Array()) as PackedVector2Array,
			trails.get("ekf", PackedVector2Array()) as PackedVector2Array
		)
	if arena != null:
		var rxf: Variant = fr.get("red_xf", Transform3D.IDENTITY)
		if rxf is Transform3D and (rxf as Transform3D) != Transform3D.IDENTITY:
			main._teleport_rigid_body(arena.get_red_tire(), rxf as Transform3D)
		var bxf: Variant = fr.get("blue_xf", Transform3D.IDENTITY)
		if bxf is Transform3D and (bxf as Transform3D) != Transform3D.IDENTITY:
			main._teleport_rigid_body(arena.get_blue_tire(), bxf as Transform3D)
		var pxfs: Array = fr.get("plush_xfs", [])
		var bodies: Array = arena.get_plush_bodies()
		for i in range(mini(pxfs.size(), bodies.size())):
			if pxfs[i] is Transform3D:
				main._teleport_rigid_body(bodies[i], pxfs[i] as Transform3D)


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
	var red_xf := Transform3D.IDENTITY
	var blue_xf := Transform3D.IDENTITY
	var plush_xfs: Array[Transform3D] = []
	var arena = main.arena_builder
	if arena != null:
		var rt: RigidBody3D = arena.get_red_tire()
		if rt != null and is_instance_valid(rt):
			red_xf = rt.global_transform if rt.is_inside_tree() else rt.transform
		var bt: RigidBody3D = arena.get_blue_tire()
		if bt != null and is_instance_valid(bt):
			blue_xf = bt.global_transform if bt.is_inside_tree() else bt.transform
		for pb in arena.get_plush_bodies():
			if pb != null and is_instance_valid(pb):
				plush_xfs.append(pb.global_transform if pb.is_inside_tree() else pb.transform)
	var sc: Dictionary = main._last_mission_out.get("score_breakdown", {}) as Dictionary
	var eff_ekf: Vector3 = (ekf_pose_in as Vector3) if (ekf_pose_in is Vector3) else (main._last_mission_out.get("ekf_pose_in", pose_in) as Vector3)
	main._replay.record_sample(
		float(main._sim_time_s),
		pose_in,
		wheel_angles,
		lift_m,
		gate_open,
		flag_up,
		str(main._last_mission_out.get("phase", "WAIT_START")),
		int(main._last_mission_out.get("laps", 0)),
		int(sc.get("total_pts", 0)),
		float(sc.get("park_overlap_frac", 0.0)),
		red_xf,
		blue_xf,
		plush_xfs,
		wall_contact,
		vehicle_contact,
		eff_ekf
	)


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
