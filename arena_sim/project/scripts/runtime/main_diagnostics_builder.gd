class_name MainDiagnosticsBuilder
extends RefCounted
## Extracted diagnostics snapshot builder and camera summary helper for Main.
##
## Preserves all field keys, types, and public contracts on Main while keeping
## main.gd focused on lifecycle orchestration.


static func build_diagnostics(main: Node, provenance_notice: String, soft_contact_benches: Array) -> Dictionary:
	var world: RulesetWorld = main._world
	var cfg: RobotConfig = main._robot_cfg
	var mission: MissionController = main._mission
	var layout: ArenaLayoutModel = main._layout
	var catalog: ArenaCatalog = main._catalog
	var rig: RobotRig3D = main.robot_rig
	var arena: ArenaBuilder = main.arena_builder
	var cam_rig: CameraRig = main.camera_rig
	var bm: BuildModeController = main.build_mode
	var overlay: SensorOverlay3D = main.sensor_overlay
	var replay: MatchReplay = main._replay
	var last_out: Dictionary = main._last_mission_out
	var batch_cem: MainBatchCem = main._batch_cem
	var asset_lib: AssetLibrary = main._asset_library
	var hud_ctl: HudController = main.hud

	var snap: Dictionary = rig.get_state_snapshot() if rig != null else {}
	var pose_v: Vector3 = snap.get("pose_in", last_out.get("pose_in", Vector3.ZERO))
	var ekf_v: Vector3 = main._get_active_ekf_pose_in(pose_v)
	var score_bd: Dictionary = last_out.get("score_breakdown", mission.compute_score() if mission != null else {})
	var ekf_errs: Dictionary = last_out.get("ekf_errors", {})
	var gates: Dictionary = cfg.evaluate_gates() if cfg != null else {}
	var mujoco_p: Dictionary = cfg.to_mujoco_params({
		"pit_fixture_enabled": main._pit_fixture_enabled,
		"tire_mass_g": main._tire_mass_g,
		"tire_ground_mu": main._tire_ground_mu,
	}) if cfg != null else {}
	var warnings: Array = bm.get_clearance_warnings() if bm != null else []

	var pitch_rad := 0.0
	var roll_rad := 0.0
	if rig != null and is_instance_valid(rig):
		var rb: Basis = rig.global_basis if rig.is_inside_tree() else rig.transform.basis
		pitch_rad = asin(clampf(rb.x.y, -1.0, 1.0))
		roll_rad = asin(clampf(-rb.z.y, -1.0, 1.0))
	var raw_tof_hits: Variant = last_out.get("tof_hits", [])
	var tof_hits_arr: Array = (raw_tof_hits as Array).duplicate(true) if (raw_tof_hits is Array) else []
	var ldf_raw: Variant = snap.get("last_drive_forces", {})
	var ldf: Dictionary = (ldf_raw as Dictionary) if (ldf_raw is Dictionary) else {}
	var raw_bus_v := float(ldf.get("bus_v", 0.0))
	var nom_bus_v := float(cfg.source_voltage_v) if cfg != null else 12.0
	var bus_v_out := raw_bus_v if raw_bus_v > 0.1 else nom_bus_v
	var zero_oracle_audit: Dictionary = mission.get_zero_oracle_audit() if (mission != null and mission.has_method("get_zero_oracle_audit")) else {}
	var qual_card: Dictionary = MissionTelemetryLog.build_qual_card_summary(main._run_history)

	return {
		"ready": main.is_ready,
		"provenance_notice": provenance_notice,
		"catalog_sha256": catalog.get_catalog_sha256() if catalog != null else "",
		"world_id": world.world_id if world != null else "",
		"world_description": world.description if world != null else "",
		"experimental_placeholder": world.experimental_placeholder if world != null else false,
		"placeholder_reason": world.placeholder_reason if world != null else "",
		"divider_variant": world.divider_variant if world != null else "cad_1x1",
		"wall_thickness_in": world.wall_thickness_in if world != null else 1.0,
		"obstacle_preset": world.obstacle_preset if world != null else main._obstacle_preset,
		"seed": world.seed if world != null else 100,
		"seed_split": world.seed_split if world != null else "eval",
		"assigned_box": int(last_out.get("assigned_box", world.assigned_box if world != null else 1)),
		"box_source": str(last_out.get("box_source", "")),
		"controller_mode": main._controller_mode,
		"custom_policy_loaded": mission.has_custom_policy() if mission != null else false,
		"custom_policy_meta": mission.get_custom_policy_meta() if mission != null else {},
		"robot_config_sha256": main.get_robot_config_sha256(),
		"physical_exchange": main._physical_exchange,
		"movable_plush": main._movable_plush,
		"paused": main._paused,
		"sim_speed": main._sim_speed,
		"sim_time_s": snappedf(float(main._sim_time_s), 0.0001),
		"sim_ticks": main._sim_ticks,
		"phase": str(last_out.get("phase", "WAIT_START")),
		"stop_reason": str(last_out.get("stop_reason", "")),
		"stall_recoveries": int(last_out.get("stall_recoveries", 0)),
		"recovery_phase": str(last_out.get("recovery_phase", "")),
		"exchange_subphase": str(last_out.get("exchange_subphase", "none")),
		"laps": int(last_out.get("laps", 0)),
		"events": (last_out.get("events", {}) as Dictionary).duplicate() if (last_out.get("events", {}) is Dictionary) else {},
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
		"robot_config": cfg.to_dict() if cfg != null else {},
		"gates": gates,
		"mujoco_params": mujoco_p,
		"camera_mode": cam_rig.get_mode() if cam_rig != null else "orbit",
		"orbit_viewpoint": cam_rig.get_orbit_viewpoint() if cam_rig != null else "overview",
		"lighting_mood": arena.get_lighting_mood() if arena != null else "studio_bright",
		"walk_perspective": cam_rig.get_walk_perspective() if cam_rig != null else "first_person",
		"overlay_flags": main.get_overlay_flags(),
		"exploded_factor": rig.get_exploded_factor() if rig != null else main._exploded_factor,
		"sizing_box_visible": rig.is_sizing_box_visible() if rig != null else main._sizing_box_visible,
		"ekf_ghost_visible": main._ekf_ghost_visible,
		"visual_tier": main._visual_tier,
		"tier1_loaded_count": asset_lib.get_tier1_loaded_count() if asset_lib != null else 0,
		"quality_preset": main._quality_preset,
		"build_mode_active": bm.is_active() if bm != null else false,
		"build_selected_kind": bm.get_selected_kind() if bm != null else "plush_guide",
		"build_selected_id": bm.get_selected_id() if bm != null else "",
		"build_item_count": layout.get_items().size() if layout != null else 0,
		"build_undo_count": bm.get_undo_count() if bm != null else 0,
		"build_redo_count": bm.get_redo_count() if bm != null else 0,
		"clearance_warnings": warnings,
		"active_preset": main._active_preset,
		"active_drawer": main._active_drawer,
		"mobile_touch_visible": hud_ctl.is_touch_controls_visible() if hud_ctl != null else false,
		"start_flag_up": arena.is_start_flag_up() if arena != null else false,
		"orphan_node_count": int(Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)),
		"soft_contact_slot_ready": main.mujoco_bridge != null,
		"soft_contact_state": main.get_soft_contact_state(),
		"run_history": main._run_history.duplicate(true),
		"driven_trail_points": overlay.get_trail_point_count() if overlay != null else 0,
		"ekf_trail_points": overlay.get_ekf_trail_point_count() if overlay != null else 0,
		"planned_path_chevrons": overlay.get_planned_path_chevron_count() if overlay != null else 0,
		"contact_pin_count": overlay.get_contact_pin_count() if overlay != null else 0,
		"pip_fpv_enabled": main._pip_fpv_enabled,
		"minimap_enabled": main._minimap_enabled,
		"minimap_data": main._build_minimap_data() if main._minimap_enabled else {},
		"replay_active": main._replay_active,
		"replay_playing": main._replay_playing,
		"replay_index": main._replay_index,
		"replay_speed": main._replay_speed,
		"replay_summary": replay.get_summary() if replay != null else {},
		"replay_markers": replay.get_timeline_markers() if (main._replay_active and replay != null) else [],
		"replay_phase_spans": replay.get_phase_spans() if (main._replay_active and replay != null) else [],
		"replay_frame": main._summarize_replay_frame(replay.get_frame(main._replay_index)) if (main._replay_active and replay != null and replay.get_frame_count() > 0) else {},
		"reference_ghost_pinned": not main._reference_ghost.is_empty(),
		"reference_ghost_visible": main._reference_ghost_visible,
		"reference_ghost_comparison": main.get_reference_ghost_comparison(),
		"hardware_noise_profile": main._hardware_noise_profile,
		"hardware_noise_realized": main._hardware_noise_realized.duplicate(true),
		"sensed_vehicle_count": int(last_out.get("sensed_vehicles_count", (last_out.get("sensed_vehicles", []) as Array).size() if (last_out.get("sensed_vehicles", []) is Array) else 0)),
		"camera_read": summarize_camera_read(main),
		"tof_hits": tof_hits_arr,
		"batch_sweep": main.get_batch_sweep_state(),
		"batch_duel": main.get_batch_duel_state(),
		"browser_cem": batch_cem.get_browser_cem_state(main),
		"browser_cem_snapshots": main.list_browser_cem_snapshots(),
		"selected_cem_snapshot_id": batch_cem.selected_cem_snapshot_id,
		"policy_inspection": mission.get_policy_inspection() if mission != null else {},
		"bundled_rl_summary": mission.get_bundled_rl_summary() if mission != null else {},
		"clearance_margins": last_out.get("clearance_margins", mission.get_clearance_margins() if mission != null else {}),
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
		"virtual_e03_rev": int(main._virtual_e03_rev),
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
