class_name MainDiagnosticsBuilder
extends RefCounted
## Extracted diagnostics snapshot builder, camera summary helper, and headless
## sweep configuration loader for Main.
##
## Preserves all field keys, types, and public contracts on Main while keeping
## main.gd focused on lifecycle orchestration.


static func apply_headless_sweep_config(main: Node, opts: Dictionary) -> Dictionary:
	if main._catalog == null or not main._catalog.is_valid() or main._robot_cfg == null or main._mission == null:
		return {"ok": false, "error": "Simulator not initialized yet"}

	var wid := str(opts.get("world_id", opts.get("world", main._world.world_id if main._world != null else main._catalog.get_default_world_id()))).strip_edges()
	if not main._catalog.has_world(wid):
		return {"ok": false, "error": "Unknown world_id '%s'" % wid}

	var eff_seed := int(opts.get("seed", main._world.seed if main._world != null else 100))
	var eff_div := str(opts.get("divider_variant", opts.get("divider", main._world.divider_variant if main._world != null else "cad_1x1"))).strip_edges()
	var eff_wall := float(opts.get("wall_thickness_in", opts.get("wall_in", main._world.wall_thickness_in if main._world != null else 1.0)))
	var eff_preset := str(opts.get("obstacle_preset", opts.get("obs", main._obstacle_preset))).strip_edges().to_lower()
	if not (eff_preset in RulesetWorld.VALID_OBSTACLE_PRESETS):
		return {"ok": false, "error": "Unknown obstacle_preset '%s'" % eff_preset}

	var norm_noise: String = main._hardware_noise_profile
	var raw_noise := str(opts.get("noise_profile", opts.get("hardware_noise_profile", ""))).strip_edges()
	if not raw_noise.is_empty():
		if not HardwareNoiseProfile.is_valid_profile(raw_noise):
			return {"ok": false, "error": "Unknown hardware noise profile '%s'" % raw_noise}
		norm_noise = HardwareNoiseProfile.normalize_profile_id(raw_noise)

	var patch := {}
	if opts.get("robot_patch", null) is Dictionary:
		patch = (opts["robot_patch"] as Dictionary).duplicate(true)
	for pk in ["chassis_id", "mechanism_id", "motor_id", "wheel_id", "sensor_suite_id", "track_mm", "chassis_width_in", "chassis_length_in", "chassis_mass_kg", "wheel_diameter_mm", "surface_mu"]:
		if opts.has(pk) and not patch.has(pk):
			patch[pk] = opts[pk]

	var candidate_cfg: RobotConfig = main._robot_cfg.clone()
	if not patch.is_empty():
		var pres := candidate_cfg.apply_patch(patch)
		if not bool(pres.get("ok", false)):
			return pres

	var policy_json := str(opts.get("policy_json", ""))
	if policy_json.is_empty() and opts.has("policy_path"):
		var ppath := str(opts.get("policy_path", "")).strip_edges()
		if not ppath.is_empty():
			if not FileAccess.file_exists(ppath):
				return {"ok": false, "error": "Policy file not found: %s" % ppath}
			policy_json = FileAccess.get_file_as_string(ppath)
			if policy_json.is_empty():
				return {"ok": false, "error": "Policy file is empty: %s" % ppath}

	var target_ctrl: String = main._controller_mode
	var has_ctrl_opt := opts.has("controller_mode") or opts.has("controller") or opts.has("mode")
	if has_ctrl_opt:
		target_ctrl = str(opts.get("controller_mode", opts.get("controller", opts.get("mode", "")))).strip_edges()
		if policy_json.is_empty() and not (target_ctrl in MissionController.VALID_MODES):
			return {"ok": false, "error": "Unknown controller mode '%s'" % target_ctrl}

	var next_world := RulesetWorld.build(main._catalog, wid, eff_div, eff_wall, eff_seed, eff_preset, main._build_world_options())
	if next_world == null:
		return {"ok": false, "error": "Failed to build world '%s'" % wid}

	if not policy_json.is_empty():
		var lres: Dictionary = main._mission.load_custom_policy_json(policy_json)
		if not bool(lres.get("ok", false)):
			return lres
		main._controller_mode = "custom_rl_policy"
	elif has_ctrl_opt:
		main._controller_mode = target_ctrl

	main._obstacle_preset = eff_preset
	main._world = next_world
	main._layout = ArenaLayoutModel.from_world(main._world)
	main._robot_cfg = candidate_cfg
	main._hardware_noise_profile = norm_noise
	if opts.has("physical_exchange"):
		main._physical_exchange = bool(opts["physical_exchange"])
	if opts.has("movable_plush"):
		main._movable_plush = bool(opts["movable_plush"])
	if bool(main._headless_sweep_mode) or str(opts.get("visual_tier", "")).strip_edges().to_lower() == "tier0":
		main._visual_tier = "tier0"
		if main._asset_library != null:
			main._asset_library.set_visual_tier("tier0")
	if main.build_mode != null:
		main.build_mode.clear_undo_history()
	if main.mujoco_bridge != null:
		main.mujoco_bridge.update_robot_config(main._robot_cfg)

	main._rebuild_simulation_state(true, true, true)
	return {
		"ok": true,
		"world_id": main._world.world_id,
		"seed": main._world.seed,
		"obstacle_preset": main._obstacle_preset,
		"controller_mode": main._controller_mode,
		"hardware_noise_profile": main._hardware_noise_profile,
		"visual_tier": main._visual_tier,
	}


static func build_diagnostics(main: Node, provenance_notice: String, soft_contact_benches: Array) -> Dictionary:
	var snap: Dictionary = main.robot_rig.get_state_snapshot() if main.robot_rig != null else {}
	var pose_v: Vector3 = snap.get("pose_in", main._last_mission_out.get("pose_in", Vector3.ZERO))
	var ekf_v: Vector3 = main._get_active_ekf_pose_in(pose_v)
	var score_bd: Dictionary = main._last_mission_out.get("score_breakdown", main._mission.compute_score() if main._mission != null else {})
	var ekf_errs: Dictionary = main._last_mission_out.get("ekf_errors", {})
	var gates: Dictionary = main._robot_cfg.evaluate_gates() if main._robot_cfg != null else {}
	var mujoco_p: Dictionary = main._robot_cfg.to_mujoco_params({
		"pit_fixture_enabled": main._pit_fixture_enabled,
		"tire_mass_g": main._tire_mass_g,
		"tire_ground_mu": main._tire_ground_mu,
	}) if main._robot_cfg != null else {}
	var warnings: Array = main.build_mode.get_clearance_warnings() if main.build_mode != null else []

	var pitch_rad := 0.0
	var roll_rad := 0.0
	if main.robot_rig != null and is_instance_valid(main.robot_rig):
		var rb: Basis = main.robot_rig.global_basis if main.robot_rig.is_inside_tree() else main.robot_rig.transform.basis
		pitch_rad = asin(clampf(rb.x.y, -1.0, 1.0))
		roll_rad = asin(clampf(-rb.z.y, -1.0, 1.0))
	var raw_tof_hits: Variant = main._last_mission_out.get("tof_hits", [])
	var tof_hits_arr: Array = (raw_tof_hits as Array).duplicate(true) if (raw_tof_hits is Array) else []
	var ldf_raw: Variant = snap.get("last_drive_forces", {})
	var ldf: Dictionary = (ldf_raw as Dictionary) if (ldf_raw is Dictionary) else {}
	var raw_bus_v := float(ldf.get("bus_v", 0.0))
	var nom_bus_v := float(main._robot_cfg.source_voltage_v) if main._robot_cfg != null else 12.0
	var bus_v_out := raw_bus_v if raw_bus_v > 0.1 else nom_bus_v
	var zero_oracle_audit: Dictionary = main._mission.get_zero_oracle_audit() if (main._mission != null and main._mission.has_method("get_zero_oracle_audit")) else {}
	var qual_card: Dictionary = MissionTelemetryLog.build_qual_card_summary(main._run_history)

	return {
		"ready": main.is_ready,
		"provenance_notice": provenance_notice,
		"catalog_sha256": main._catalog.get_catalog_sha256() if main._catalog != null else "",
		"world_id": main._world.world_id if main._world != null else "",
		"world_description": main._world.description if main._world != null else "",
		"experimental_placeholder": main._world.experimental_placeholder if main._world != null else false,
		"placeholder_reason": main._world.placeholder_reason if main._world != null else "",
		"divider_variant": main._world.divider_variant if main._world != null else "cad_1x1",
		"wall_thickness_in": main._world.wall_thickness_in if main._world != null else 1.0,
		"obstacle_preset": main._world.obstacle_preset if main._world != null else main._obstacle_preset,
		"seed": main._world.seed if main._world != null else 100,
		"seed_split": main._world.seed_split if main._world != null else "eval",
		"assigned_box": int(main._last_mission_out.get("assigned_box", main._world.assigned_box if main._world != null else 1)),
		"box_source": str(main._last_mission_out.get("box_source", "")),
		"controller_mode": main._controller_mode,
		"custom_policy_loaded": main._mission.has_custom_policy() if main._mission != null else false,
		"custom_policy_meta": main._mission.get_custom_policy_meta() if main._mission != null else {},
		"robot_config_sha256": main.get_robot_config_sha256(),
		"physical_exchange": main._physical_exchange,
		"movable_plush": main._movable_plush,
		"paused": main._paused,
		"sim_speed": main._sim_speed,
		"sim_time_s": snappedf(float(main._sim_time_s), 0.0001),
		"sim_ticks": main._sim_ticks,
		"phase": str(main._last_mission_out.get("phase", "WAIT_START")),
		"stop_reason": str(main._last_mission_out.get("stop_reason", "")),
		"stall_recoveries": int(main._last_mission_out.get("stall_recoveries", 0)),
		"recovery_phase": str(main._last_mission_out.get("recovery_phase", "")),
		"exchange_subphase": str(main._last_mission_out.get("exchange_subphase", "none")),
		"laps": int(main._last_mission_out.get("laps", 0)),
		"events": (main._last_mission_out.get("events", {}) as Dictionary).duplicate() if (main._last_mission_out.get("events", {}) is Dictionary) else {},
		"score_breakdown": score_bd,
		"ekf_errors": ekf_errs,
		"pose_in": [pose_v.x, pose_v.y, pose_v.z],
		"ekf_pose_in": [ekf_v.x, ekf_v.y, ekf_v.z],
		"robot_state": {
			"v_in_s": float(snap.get("v_in_s", 0.0)),
			"w_rad_s": float(snap.get("w_rad_s", 0.0)),
			"tilt_deg": float(snap.get("tilt_deg", 0.0)),
			"pitch_rad": snappedf(pitch_rad, 0.0001),
			"roll_rad": snappedf(roll_rad, 0.0001),
			"lift_height_m": float(snap.get("lift_height_m", 0.0)),
			"gate_open": float(snap.get("gate_open", 0.0)),
			"bus_v": snappedf(bus_v_out, 0.01),
			"current_a": snappedf(float(ldf.get("current_a", 0.0)), 0.01),
			"slip_ratio": snappedf(float(ldf.get("slip_ratio", 0.0)), 0.001),
			"red_tire_carried": bool(snap.get("red_tire_carried", false)),
			"blue_tire_carried": bool(snap.get("blue_tire_carried", false)),
			"wall_contact": bool(snap.get("wall_contact", false)),
			"vehicle_contact": bool(snap.get("vehicle_contact", false)),
			"human_contact": bool(snap.get("human_contact", false)),
		},
		"robot_config": main._robot_cfg.to_dict() if main._robot_cfg != null else {},
		"gates": gates,
		"mujoco_params": mujoco_p,
		"camera_mode": main.camera_rig.get_mode() if main.camera_rig != null else "orbit",
		"orbit_viewpoint": main.camera_rig.get_orbit_viewpoint() if main.camera_rig != null else "overview",
		"lighting_mood": main.arena_builder.get_lighting_mood() if main.arena_builder != null else "studio_bright",
		"walk_perspective": main.camera_rig.get_walk_perspective() if main.camera_rig != null else "first_person",
		"overlay_flags": main.get_overlay_flags(),
		"exploded_factor": main.robot_rig.get_exploded_factor() if main.robot_rig != null else main._exploded_factor,
		"sizing_box_visible": main.robot_rig.is_sizing_box_visible() if main.robot_rig != null else main._sizing_box_visible,
		"ekf_ghost_visible": main._ekf_ghost_visible,
		"visual_tier": main._visual_tier,
		"tier1_loaded_count": main._asset_library.get_tier1_loaded_count() if main._asset_library != null else 0,
		"quality_preset": main._quality_preset,
		"build_mode_active": main.build_mode.is_active() if main.build_mode != null else false,
		"build_selected_kind": main.build_mode.get_selected_kind() if main.build_mode != null else "plush_guide",
		"build_selected_id": main.build_mode.get_selected_id() if main.build_mode != null else "",
		"build_item_count": main._layout.get_items().size() if main._layout != null else 0,
		"build_undo_count": main.build_mode.get_undo_count() if main.build_mode != null else 0,
		"build_redo_count": main.build_mode.get_redo_count() if main.build_mode != null else 0,
		"clearance_warnings": warnings,
		"active_preset": main._active_preset,
		"active_drawer": main._active_drawer,
		"mobile_touch_visible": main.hud.is_touch_controls_visible() if main.hud != null else false,
		"start_flag_up": main.arena_builder.is_start_flag_up() if main.arena_builder != null else false,
		"orphan_node_count": int(Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)),
		"soft_contact_slot_ready": main.mujoco_bridge != null,
		"soft_contact_state": main.get_soft_contact_state(),
		"run_history": main._run_history.duplicate(true),
		"driven_trail_points": main.sensor_overlay.get_trail_point_count() if main.sensor_overlay != null else 0,
		"ekf_trail_points": main.sensor_overlay.get_ekf_trail_point_count() if main.sensor_overlay != null else 0,
		"planned_path_chevrons": main.sensor_overlay.get_planned_path_chevron_count() if main.sensor_overlay != null else 0,
		"contact_pin_count": main.sensor_overlay.get_contact_pin_count() if main.sensor_overlay != null else 0,
		"pip_fpv_enabled": main._pip_fpv_enabled,
		"minimap_enabled": main._minimap_enabled,
		"minimap_data": main._build_minimap_data() if main._minimap_enabled else {},
		"replay_active": main._replay_active,
		"replay_playing": main._replay_playing,
		"replay_index": main._replay_index,
		"replay_speed": main._replay_speed,
		"replay_summary": main._replay.get_summary() if main._replay != null else {},
		"replay_markers": main._replay.get_timeline_markers() if (main._replay_active and main._replay != null) else [],
		"replay_phase_spans": main._replay.get_phase_spans() if (main._replay_active and main._replay != null) else [],
		"replay_frame": main._summarize_replay_frame(main._replay.get_frame(main._replay_index)) if (main._replay_active and main._replay != null and main._replay.get_frame_count() > 0) else {},
		"reference_ghost_pinned": not main._reference_ghost.is_empty(),
		"reference_ghost_visible": main._reference_ghost_visible,
		"reference_ghost_comparison": main.get_reference_ghost_comparison(),
		"hardware_noise_profile": main._hardware_noise_profile,
		"hardware_noise_realized": main._hardware_noise_realized.duplicate(true),
		"sensed_vehicle_count": int(main._last_mission_out.get("sensed_vehicles_count", (main._last_mission_out.get("sensed_vehicles", []) as Array).size() if (main._last_mission_out.get("sensed_vehicles", []) is Array) else 0)),
		"camera_read": summarize_camera_read(main),
		"tof_hits": tof_hits_arr,
		"batch_sweep": main.get_batch_sweep_state(),
		"batch_duel": main.get_batch_duel_state(),
		"browser_cem": main._batch_cem.get_browser_cem_state(main),
		"browser_cem_snapshots": main.list_browser_cem_snapshots(),
		"selected_cem_snapshot_id": main._batch_cem.selected_cem_snapshot_id,
		"policy_inspection": main._mission.get_policy_inspection() if main._mission != null else {},
		"bundled_rl_summary": main._mission.get_bundled_rl_summary() if main._mission != null else {},
		"clearance_margins": main._last_mission_out.get("clearance_margins", main._mission.get_clearance_margins() if main._mission != null else {}),
		"pit_fixture_enabled": main._pit_fixture_enabled,
		"tire_mass_g": snappedf(float(main._tire_mass_g), 0.1),
		"tire_ground_mu": snappedf(float(main._tire_ground_mu), 0.01),
		"g02_tolerance_in": snappedf(float(main._g02_tolerance_in), 0.05),
		"quadrant_reading_mode": main._quadrant_reading_mode,
		"apriltag_mount_variant": main._apriltag_mount_variant,
		"start_trigger_mode": main._start_trigger_mode,
		"sensed_rl_enabled": main._sensed_rl_enabled,
		"pico2_firmware_loop_enabled": main._pico2_firmware_loop_enabled,
		"reflectance_scuff_dropout": main._reflectance_scuff_dropout,
		"realistic_i2c_tof": main._realistic_i2c_tof,
		"zero_oracle_audit": zero_oracle_audit,
		"qual_card_summary": qual_card,
		"audio_enabled": main._audio_enabled,
		"audio_state": main.procedural_audio.get_state() if main.procedural_audio != null else {"enabled": main._audio_enabled},
		"adaptive_fps_governor": main._adaptive_fps_governor,
		"adaptive_governor_tier": main._adaptive_governor_tier,
		"adaptive_frame_ms_ema": snappedf(float(main._adaptive_frame_ms_ema), 0.1),
		"vault_auto_restored": main._vault_auto_restored,
		"vault_has_saved": main._vault_has_saved,
		"vault_status": main._vault_last_status,
		"soft_contact_benches": soft_contact_benches.duplicate(),
		"energy_mwh": snappedf(float(ldf.get("energy_mwh", 0.0)), 0.01),
		"thermal_delta_t_c": snappedf(float(ldf.get("thermal_delta_t_c", 0.0)), 0.01),
		"virtual_preflight": main._last_virtual_preflight.duplicate(true),
		"virtual_e03_analysis": main._last_virtual_e03_analysis.duplicate(true),
	}


static func summarize_camera_read(main: Node) -> Dictionary:
	var cr_raw: Variant = main._last_mission_out.get("camera_read", {})
	var cr: Dictionary = cr_raw as Dictionary if cr_raw is Dictionary else {}
	return {
		"tag_visible": bool(cr.get("tag_visible", false)),
		"tag_id": int(cr.get("tag_id", 0)),
		"tag_range_in": snappedf(float(cr.get("tag_range_in", -1.0)), 0.01),
		"tag_bearing_rad": snappedf(float(cr.get("tag_bearing_rad", 0.0)), 0.001),
		"tag_cos_incidence": snappedf(float(cr.get("tag_cos_incidence", 1.0)), 0.0001),
		"tag_apparent_width_mm": snappedf(float(cr.get("tag_apparent_width_mm", 0.0)), 0.01),
		"tag_occluded": bool(cr.get("tag_occluded", false)),
		"tag_occlusion_reason": str(cr.get("tag_occlusion_reason", "")),
		"tag_foreshortened_lost": bool(cr.get("tag_foreshortened_lost", false)),
		"flag_visible": bool(cr.get("flag_visible", false)),
		"flag_up": bool(cr.get("flag_up", false)),
		"flag_occluded": bool(cr.get("flag_occluded", false)),
		"motion_blur_active": bool(cr.get("motion_blur_active", false)),
		"motion_blur_dropped": bool(cr.get("motion_blur_dropped", false)),
	}
