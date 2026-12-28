extends RefCounted


func run(t: TestHarness) -> void:
	await _test_main_boot_presets_toggles_and_swaps(t)
	await _test_save_roundtrip_telemetry_rl_and_mobile_touch(t)
	await _test_browser_cem_rate_copy(t)
	await _test_badges_bom_build_sync_paused_walk_and_js_bridge(t)
	await _test_fix_round_1_regressions(t)


func _test_main_boot_presets_toggles_and_swaps(t: TestHarness) -> void:
	var base_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)
	var packed := ResourceLoader.load("res://scenes/main.tscn") as PackedScene
	t.assert_not_null(packed, "scenes/main.tscn loads cleanly")
	if packed == null:
		return

	var inst := packed.instantiate()
	t.assert_not_null(inst, "scenes/main.tscn instantiates")
	if inst == null:
		return

	t.tree.root.add_child(inst)
	await t.tree.physics_frame
	await t.tree.physics_frame

	t.assert_true(inst.has_method("get_diagnostics"), "Main root script attached with get_diagnostics()")
	if not inst.has_method("get_diagnostics"):
		t.tree.root.remove_child(inst)
		inst.free()
		return

	var main := inst
	var diag0: Dictionary = main.get_diagnostics()
	t.assert_true(bool(diag0.get("ready", false)), "Main diagnostics ready == true on boot")
	t.assert_eq(str(diag0.get("camera_mode", "")), "orbit", "default camera mode is orbit")
	t.assert_eq(str(diag0.get("world_id", "")), "world-ccw-line-sq-adv-align", "default world_id matches catalog")
	t.assert_eq(str(diag0.get("obstacle_preset", "")), "single_plush", "interactive boot defaults to single_plush (~5.0 x 4.2 in)")
	var bad_preset_obs: Dictionary = main.set_obstacle_preset("not_a_preset")
	t.assert_false(bool(bad_preset_obs.get("ok", true)), "invalid obstacle_preset rejected atomically")
	t.assert_eq(str(main.get_diagnostics().get("obstacle_preset", "")), "single_plush", "rejected obstacle_preset preserves single_plush")
	var set_4p: Dictionary = main.set_obstacle_preset("guide_4pack")
	t.assert_true(bool(set_4p.get("ok", false)), "set_obstacle_preset('guide_4pack') succeeds")
	t.assert_eq(str(main.get_diagnostics().get("obstacle_preset", "")), "guide_4pack", "diagnostics reflect guide_4pack")
	var b_single: Variant = main.invoke_bridge_method("setObstaclePreset", ["single_plush"])
	t.assert_true(b_single is Dictionary and bool((b_single as Dictionary).get("ok", false)), "JS bridge setObstaclePreset('single_plush') succeeds")
	t.assert_eq(str(main.get_diagnostics().get("obstacle_preset", "")), "single_plush", "bridge restores single_plush")
	t.assert_eq(str(diag0.get("active_drawer", "err")), "", "HUD drawer collapsed on boot so center 3D arena is clear")
	t.assert_true(bool(diag0.get("soft_contact_slot_ready", false)), "Soft-contact bench slot wired to MuJoCoBridge")
	var sc0: Dictionary = diag0.get("soft_contact_state", {})
	t.assert_false(bool(sc0.get("worker_started", true)), "Soft-contact WASM worker stays unstarted (lazy) at boot")
	var prov := str(diag0.get("provenance_notice", "")).to_lower()
	t.assert_contains(prov, "hobby", "provenance notice states personal hobby/learning framing")
	t.assert_contains(prov, "not", "provenance notice discloses non-qualification")
	# Wave 2-5 boot defaults & R01 compliance gates
	t.assert_true(bool(diag0.get("pit_fixture_enabled", false)), "Wave 2-5 boot default: pit_fixture_enabled == true")
	t.assert_near(float(diag0.get("g02_tolerance_in", -1.0)), 0.0, 1e-4, "Wave 2-5 boot default: g02_tolerance_in == 0.0")
	t.assert_false(bool(diag0.get("audio_enabled", true)), "Wave 2-5 boot default: audio_enabled == false")
	t.assert_false(bool(diag0.get("sensed_rl_enabled", true)), "Wave 2-5 boot default: sensed_rl_enabled == false")
	t.assert_false(bool(diag0.get("adaptive_fps_governor", true)), "Wave 2-5 boot default: adaptive_fps_governor == false")
	t.assert_false(bool(diag0.get("vault_auto_restored", true)), "Wave 2-5 boot default: vault_auto_restored == false")
	t.assert_near(float(diag0.get("tire_mass_g", 0.0)), 78.0, 0.11, "Wave 2-5 boot default: tire_mass_g == 78.0")
	var gates0: Dictionary = diag0.get("gates", {})
	t.assert_true(bool(gates0.get("r01_max_start_cube_12in_pass", false)), "Wave 2-5 boot R01: r01_max_start_cube_12in_pass == true")
	t.assert_eq(str(gates0.get("r01_min_base_10x10x3_status", "")), "PASS", "Wave 2-5 boot R01: r01_min_base_10x10x3_status == PASS")
	var zoa0: Dictionary = diag0.get("zero_oracle_audit", {})
	t.assert_false(bool(zoa0.get("active", true)), "Wave 2-5 boot default: zero_oracle_audit.active == false on classical")
	t.assert_eq(str(zoa0.get("sensor_pipeline", "")), "oracle_pose_plus_layout", "Wave 2-5 boot default: classical sensor_pipeline")

	var hud := main.get_node_or_null("HudLayer") as HudController
	t.assert_not_null(hud, "Main scene contains HudLayer (HudController)")
	var cam_rig := main.get_node_or_null("CameraRig") as CameraRig
	t.assert_not_null(cam_rig, "Main scene contains CameraRig")
	var overlay := main.get_node_or_null("SensorOverlay3D") as SensorOverlay3D
	t.assert_not_null(overlay, "Main scene contains SensorOverlay3D")
	var build_mode := main.get_node_or_null("BuildModeController") as BuildModeController
	t.assert_not_null(build_mode, "Main scene contains BuildModeController")
	var robot := main.get_node_or_null("RobotRig3D") as RobotRig3D
	t.assert_not_null(robot, "Main scene contains RobotRig3D")
	var arena := main.get_node_or_null("ArenaBuilder") as ArenaBuilder
	t.assert_not_null(arena, "Main scene contains ArenaBuilder")

	# 1. All 6 one-tap presets
	var preset_expectations := {
		"swap_parts": {"drawer": "parts", "cam": "orbit", "build": false, "exploded": 0.0},
		"exploded_assembly": {"drawer": "assembly", "cam": "orbit", "build": false, "exploded": 1.0},
		"soft_contact_bench": {"drawer": "soft_contact", "cam": "orbit", "build": false, "exploded": 0.0},
		"edit_arena": {"drawer": "build", "cam": "orbit", "build": true, "exploded": 0.0, "paused": true},
		"drive_manually": {"drawer": "", "cam": "chase", "build": false, "exploded": 0.0, "ctrl": "manual_teleop", "paused": false},
		"run_match": {"drawer": "", "cam": "orbit", "build": false, "exploded": 0.0, "ctrl": "classical", "paused": false},
	}
	for pid in ["swap_parts", "exploded_assembly", "soft_contact_bench", "edit_arena", "drive_manually", "run_match"]:
		var pres_res: Dictionary = main.apply_preset(pid)
		t.assert_true(bool(pres_res.get("ok", false)), "preset '%s' applies cleanly" % pid)
		var d: Dictionary = main.get_diagnostics()
		var exp: Dictionary = preset_expectations[pid]
		t.assert_eq(str(d.get("active_drawer", "")), str(exp["drawer"]), "preset '%s' sets active_drawer" % pid)
		t.assert_eq(str(d.get("camera_mode", "")), str(exp["cam"]), "preset '%s' sets camera_mode" % pid)
		t.assert_eq(bool(d.get("build_mode_active", false)), bool(exp["build"]), "preset '%s' sets build_mode_active" % pid)
		t.assert_near(float(d.get("exploded_factor", -1.0)), float(exp["exploded"]), 1e-4, "preset '%s' sets exploded_factor" % pid)
		if exp.has("ctrl"):
			t.assert_eq(str(d.get("controller_mode", "")), str(exp["ctrl"]), "preset '%s' sets controller_mode" % pid)
		if exp.has("paused"):
			t.assert_eq(bool(d.get("paused", false)), bool(exp["paused"]), "preset '%s' sets paused" % pid)

	var bad_preset: Dictionary = main.apply_preset("nonexistent_preset")
	t.assert_false(bool(bad_preset.get("ok", true)), "unknown preset returns ok == false")

	# 2. Review Focus #3: Step 60 ticks in each autonomous mode, then swap parts mid-run
	for auto_mode in ["classical", "sensed_recovery", "rl_single_plush_policy", "rl_compact_8_5_policy", "rl_mlp_sensed_pico2_policy", "rl_v2_policy", "rl_v3_primary_policy"]:
		main.set_world("world-ccw-line-sq-adv-align", 100)
		var ctrl_res: Dictionary = main.set_controller(auto_mode)
		t.assert_true(bool(ctrl_res.get("ok", false)), "set_controller('%s') succeeds" % auto_mode)
		main.step_headless_ticks(60)
		var d_step: Dictionary = main.get_diagnostics()
		t.assert_eq(int(d_step.get("sim_ticks", 0)), 60, "%s stepped 60 ticks" % auto_mode)
		t.assert_gt(float(d_step.get("sim_time_s", 0.0)), 0.45, "%s sim_time_s > 0.45s after 60 ticks" % auto_mode)
		t.assert_ne(str(d_step.get("phase", "WAIT_START")), "WAIT_START", "%s exited WAIT_START after 60 ticks" % auto_mode)
		var p_arr: Array = d_step.get("pose_in", [0.0, 0.0, 0.0])
		t.assert_eq(p_arr.size(), 3, "%s pose_in has 3 elements" % auto_mode)
		for idx in range(3):
			t.assert_false(is_nan(float(p_arr[idx])) or is_inf(float(p_arr[idx])), "%s pose_in[%d] finite" % [auto_mode, idx])

	# Live mid-run swap after 60 ticks
	var swap_res: Dictionary = main.apply_robot_patch({
		"chassis_id": "round_10in",
		"motor_id": "high_speed_50to1",
		"mechanism_id": "compliant_roller_scoop",
	})
	t.assert_true(bool(swap_res.get("ok", false)), "mid-run apply_robot_patch succeeds")
	var d_after_swap: Dictionary = main.get_diagnostics()
	t.assert_near(float(d_after_swap.get("sim_time_s", 99.0)), 0.0, 1e-6, "mid-run part swap resets sim_time_s to 0")
	t.assert_eq(int(d_after_swap.get("sim_ticks", -1)), 0, "mid-run part swap resets sim_ticks to 0")
	t.assert_eq(str(d_after_swap.get("phase", "")), "WAIT_START", "mid-run part swap resets phase to WAIT_START")
	t.assert_eq(int((d_after_swap.get("score_breakdown", {}) as Dictionary).get("total_pts", -1)), 0, "mid-run part swap resets score to 0")
	t.assert_near(float((d_after_swap.get("ekf_errors", {}) as Dictionary).get("rms_position_error_in", 99.0)), 0.0, 1e-4, "mid-run part swap resets EKF RMS error")
	var rc_after: Dictionary = d_after_swap.get("robot_config", {})
	t.assert_eq(str(rc_after.get("chassis_id", "")), "round_10in", "swapped chassis_id persisted")
	t.assert_eq(str(rc_after.get("motor_id", "")), "high_speed_50to1", "swapped motor_id persisted")
	t.assert_eq(str(rc_after.get("mechanism_id", "")), "compliant_roller_scoop", "swapped mechanism_id persisted")

	# Continue stepping after swap -> finite poses
	main.step_headless_ticks(60)
	var d_post_swap: Dictionary = main.get_diagnostics()
	t.assert_eq(int(d_post_swap.get("sim_ticks", 0)), 60, "stepping continues cleanly after mid-run swap")
	t.assert_ne(str(d_post_swap.get("phase", "WAIT_START")), "WAIT_START", "robot runs cleanly after mid-run swap")

	# Reject invalid patch atomically
	var bad_patch: Dictionary = main.apply_robot_patch({"chassis_mass_kg": 0.0})
	t.assert_false(bool(bad_patch.get("ok", true)), "invalid patch rejected atomically")
	t.assert_eq(str((main.get_diagnostics().get("robot_config", {}) as Dictionary).get("chassis_id", "")), "round_10in", "failed patch preserves round_10in")

	# 3. Exchange mode, Movable Plush, Exploded Assembly, World placeholder badges, Tiers & Cameras
	main.set_exchange_mode(false)
	var d_timed: Dictionary = main.get_diagnostics()
	t.assert_false(bool(d_timed.get("physical_exchange", true)), "timed parity toggle sets physical_exchange == false")
	t.assert_null(arena.get_red_tire(), "timed parity removes physical red tire")
	main.set_exchange_mode(true)
	t.assert_true(bool(main.get_diagnostics().get("physical_exchange", false)), "physical exchange toggle restores physical_exchange == true")
	t.assert_not_null(arena.get_red_tire(), "physical exchange respawns physical red tire")

	main.set_movable_plush(false)
	t.assert_false(bool(main.get_diagnostics().get("movable_plush", true)), "movable_plush=false updated in diagnostics")
	for pb in arena.get_plush_bodies():
		t.assert_true(pb.freeze, "movable_plush=false freezes plush RigidBody3D")
	main.set_movable_plush(true)
	t.assert_true(bool(main.get_diagnostics().get("movable_plush", false)), "movable_plush=true updated in diagnostics")
	for pb in arena.get_plush_bodies():
		t.assert_false(pb.freeze, "movable_plush=true unfreezes plush RigidBody3D")

	main.set_exploded_factor(1.0)
	t.assert_near(float(main.get_diagnostics().get("exploded_factor", 0.0)), 1.0, 1e-4, "exploded factor updates to 1.0")
	t.assert_near(robot.get_exploded_factor(), 1.0, 1e-4, "RobotRig3D exploded factor == 1.0")
	main.set_exploded_factor(0.0)
	t.assert_near(float(main.get_diagnostics().get("exploded_factor", 1.0)), 0.0, 1e-4, "exploded factor restores to 0.0")

	for exp_world in ["world-ccw-line-sq-enf-align", "world-ccw-line-sq-adv-small"]:
		main.set_world(exp_world, 105)
		var dw: Dictionary = main.get_diagnostics()
		t.assert_true(bool(dw.get("experimental_placeholder", false)), "%s flagged experimental_placeholder" % exp_world)
		if hud != null:
			t.assert_true(hud.is_experimental_badge_visible(), "HUD shows experimental placeholder badge on %s" % exp_world)

	main.set_world("world-cw-line-sq-adv-align", 101)
	t.assert_false(bool(main.get_diagnostics().get("experimental_placeholder", true)), "CW world not experimental")
	if hud != null:
		t.assert_false(hud.is_experimental_badge_visible(), "HUD hides experimental badge on non-placeholder world")

	main.set_visual_tier("tier0")
	t.assert_eq(str(main.get_diagnostics().get("visual_tier", "")), "tier0", "visual tier switches to tier0")
	main.set_visual_tier("tier1")
	t.assert_eq(str(main.get_diagnostics().get("visual_tier", "")), "tier1", "visual tier restores to tier1")

	main.set_quality_preset("low")
	t.assert_eq(str(main.get_diagnostics().get("quality_preset", "")), "low", "quality preset switches to low")
	main.set_quality_preset("high")
	t.assert_eq(str(main.get_diagnostics().get("quality_preset", "")), "high", "quality preset switches to high")

	for cmode in ["chase", "onboard", "walk", "orbit"]:
		main.set_camera_mode(cmode)
		t.assert_eq(str(main.get_diagnostics().get("camera_mode", "")), cmode, "camera mode switches to %s" % cmode)

	# Pause & speed controls preserve camera responsiveness and restore cleanly
	main.set_paused(true)
	t.assert_true(bool(main.get_diagnostics().get("paused", false)), "paused == true")
	await t.tree.physics_frame
	main.set_paused(false)
	t.assert_false(bool(main.get_diagnostics().get("paused", true)), "paused == false")
	main.set_sim_speed(4.0)
	t.assert_near(float(main.get_diagnostics().get("sim_speed", 1.0)), 4.0, 1e-4, "sim_speed switches to 4.0x")
	main.set_sim_speed(1.0)

	# Wave 12 UX: NextSeedBtn eval-seed stepping, RunSinglePlushRlBtn one-tap activation, ScoreBreakdown mode/preset, and R reset hotkey
	main.set_world("world-ccw-line-sq-adv-align", 100)
	var prev_seed_btn := hud.find_child("PrevSeedBtn", true, false) as Button
	t.assert_not_null(prev_seed_btn, "PrevSeedBtn present in World & Run tab")
	if prev_seed_btn != null:
		prev_seed_btn.pressed.emit()
		t.assert_eq(int(main.get_diagnostics().get("seed", -1)), 119, "PrevSeedBtn wraps eval seed 100 -> 119")
		prev_seed_btn.pressed.emit()
		t.assert_eq(int(main.get_diagnostics().get("seed", -1)), 118, "PrevSeedBtn steps eval seed 119 -> 118")
		main.set_world("world-ccw-line-sq-adv-align", 100)

	var next_seed_btn := hud.find_child("NextSeedBtn", true, false) as Button
	t.assert_not_null(next_seed_btn, "NextSeedBtn present in World & Run tab")
	if next_seed_btn != null:
		next_seed_btn.pressed.emit()
		t.assert_eq(int(main.get_diagnostics().get("seed", -1)), 101, "NextSeedBtn advances seed 100 -> 101")
		main.set_world("world-ccw-line-sq-adv-align", 119)
		next_seed_btn.pressed.emit()
		t.assert_eq(int(main.get_diagnostics().get("seed", -1)), 100, "NextSeedBtn wraps eval seed 119 -> 100")

	var cal_chk := hud.find_child("CaliperCheck_0", true, false) as CheckBox
	t.assert_not_null(cal_chk, "CaliperCheck_0 present in Assembly & BOM tab")
	if cal_chk != null:
		t.assert_eq(cal_chk.get_theme_font_size("font_size"), 12, "CaliperCheck_0 uses normalized 12px font size")

	var d_init: Dictionary = main.get_diagnostics()
	t.assert_true(d_init.has("events") and (d_init["events"] is Dictionary), "get_diagnostics exposes mission events dictionary")
	var lbl_sc_init := hud.find_child("ScoreBreakdownLabel", true, false) as RichTextLabel
	if lbl_sc_init != null:
		t.assert_contains(lbl_sc_init.text, "Splits: L1 -- | L2 -- | Exch -- | L3 --", "ScoreBreakdownLabel renders initial lap-split timing")
		t.assert_contains(lbl_sc_init.text, "<165s:", "ScoreBreakdownLabel renders <165s speed-bonus headroom")
		var d_splits := d_init.duplicate(true)
		d_splits["sim_time_s"] = 64.5
		d_splits["events"] = {"lap_1": 16.2, "lap_2": 32.8, "exchange_done": 48.1, "lap_3": 61.2}
		var sc_copy: Dictionary = (d_splits.get("score_breakdown", {}) as Dictionary).duplicate(true)
		sc_copy["speed_bonus_pts"] = 30
		sc_copy["final_parking_pts"] = 15
		sc_copy["park_overlap_frac"] = 0.92
		d_splits["score_breakdown"] = sc_copy
		hud.refresh_from_diagnostics(d_splits)
		t.assert_contains(lbl_sc_init.text, "Park: +15 (92%)", "ScoreBreakdownLabel renders GM2 V3.1 pit-box overlap percentage")
		t.assert_contains(lbl_sc_init.text, "Splits: L1 16.2s | L2 32.8s | Exch 48.1s | L3 61.2s | <165s: LOCKED (61.2s)", "ScoreBreakdownLabel renders completed lap splits and LOCKED speed bonus")

	var run_rl_btn := hud.find_child("RunSinglePlushRlBtn", true, false) as Button
	t.assert_not_null(run_rl_btn, "RunSinglePlushRlBtn present in Save & RL tab")
	if run_rl_btn != null:
		main.set_obstacle_preset("guide_4pack")
		main.set_controller("classical")
		run_rl_btn.pressed.emit()
		var d_rl: Dictionary = main.get_diagnostics()
		t.assert_eq(str(d_rl.get("obstacle_preset", "")), "single_plush", "RunSinglePlushRlBtn switches obstacle_preset to single_plush")
		t.assert_eq(str(d_rl.get("controller_mode", "")), "rl_single_plush_policy", "RunSinglePlushRlBtn activates rl_single_plush_policy")
		var lbl_sc := hud.find_child("ScoreBreakdownLabel", true, false) as RichTextLabel
		t.assert_not_null(lbl_sc, "ScoreBreakdownLabel present")
		if lbl_sc != null:
			t.assert_contains(lbl_sc.text, "rl_single_plush_policy", "ScoreBreakdownLabel shows active controller mode")
			t.assert_contains(lbl_sc.text, "single_plush", "ScoreBreakdownLabel shows active obstacle preset")

	main.set_build_mode(false)
	main.step_headless_ticks(30)
	t.assert_eq(int(main.get_diagnostics().get("sim_ticks", 0)), 30, "stepped 30 ticks before R reset hotkey")
	t.assert_gt(int(main.get_diagnostics().get("driven_trail_points", 0)), 0, "step_headless_ticks records driven_trail points")
	var r_ev := InputEventKey.new()
	r_ev.keycode = KEY_R
	r_ev.pressed = true
	t.assert_true(bool(main._handle_hotkey(r_ev)), "KEY_R handled outside Build Mode")
	t.assert_eq(int(main.get_diagnostics().get("sim_ticks", -1)), 0, "KEY_R outside Build Mode resets sim_ticks to 0")
	t.assert_eq(int(main.get_diagnostics().get("driven_trail_points", -1)), 0, "reset_match clears driven_trail points")

	# Wave 17 UX: [/] eval-seed hotkeys outside Build Mode, OverlayChk_driven_trail, and Session Run Ledger
	main.set_world("world-ccw-line-sq-adv-align", 100)
	var br_r := InputEventKey.new()
	br_r.keycode = KEY_BRACKETRIGHT
	br_r.pressed = true
	t.assert_true(bool(main._handle_hotkey(br_r)), "KEY_BRACKETRIGHT handled outside Build Mode")
	t.assert_eq(int(main.get_diagnostics().get("seed", -1)), 101, "KEY_BRACKETRIGHT steps eval seed 100 -> 101")
	var br_l := InputEventKey.new()
	br_l.keycode = KEY_BRACKETLEFT
	br_l.pressed = true
	t.assert_true(bool(main._handle_hotkey(br_l)), "KEY_BRACKETLEFT handled outside Build Mode")
	t.assert_eq(int(main.get_diagnostics().get("seed", -1)), 100, "KEY_BRACKETLEFT steps eval seed 101 -> 100")

	var chk_trail := hud.find_child("OverlayChk_driven_trail", true, false) as CheckBox
	t.assert_not_null(chk_trail, "OverlayChk_driven_trail checkbox present in World & Run tab")
	var lbl_hist := hud.find_child("RunHistoryLabel", true, false) as RichTextLabel
	var clr_hist := hud.find_child("ClearLedgerBtn", true, false) as Button
	t.assert_not_null(lbl_hist, "RunHistoryLabel present in Session Run Ledger card")
	t.assert_not_null(clr_hist, "ClearLedgerBtn present in Session Run Ledger card")
	if lbl_hist != null and clr_hist != null:
		main._sim_ticks = 120
		main._sim_time_s = 67.8
		main._last_mission_out["phase"] = "DONE"
		main._last_mission_out["laps"] = 3
		main._last_mission_out["score_breakdown"] = {"total_pts": 390, "wall_contacts": [0, 0, 0], "vehicle_contacts": [0, 0, 0], "line_violations": 0}
		main._maybe_record_run_history()
		main._maybe_record_run_history()
		var d_hist: Dictionary = main.get_diagnostics()
		var hist_arr: Array = d_hist.get("run_history", [])
		t.assert_eq(hist_arr.size(), 1, "Session Run Ledger records completed run exactly once per match")
		hud.refresh_from_diagnostics(d_hist)
		t.assert_contains(lbl_hist.text, "#1 | ccw-line-sq #100", "RunHistoryLabel renders logged run summary row")
		t.assert_contains(lbl_hist.text, "390/390", "RunHistoryLabel renders logged score")
		# Wave 22: Second run shows delta vs #1 and [BEST] marker on highest-scoring run
		main._run_recorded_this_match = false
		main._sim_time_s = 61.4
		main._last_mission_out["score_breakdown"] = {"total_pts": 320, "wall_contacts": [0, 0, 0], "vehicle_contacts": [1, 0, 0], "line_violations": 0}
		main._maybe_record_run_history()
		hud.refresh_from_diagnostics(main.get_diagnostics())
		t.assert_contains(lbl_hist.text, "(-70, -6.4s)", "Session Run Ledger displays score & time delta vs Run #1")
		t.assert_contains(lbl_hist.text, "390/390 [BEST]", "Session Run Ledger tags highest-scoring run [BEST]")
		var telem_j: Variant = JSON.parse_string(main.export_run_telemetry_json())
		t.assert_true(telem_j is Dictionary and (telem_j as Dictionary).has("session_run_history"), "telemetry export includes session_run_history")
		t.assert_true(telem_j is Dictionary and (telem_j as Dictionary).has("soft_contact_state"), "telemetry export includes soft_contact_state")
		var chk_smap := hud.find_child("OverlayChk_sensed_map", true, false) as CheckBox
		t.assert_not_null(chk_smap, "OverlayChk_sensed_map present in World & Run Overlays")
		clr_hist.pressed.emit()
		t.assert_eq((main.get_diagnostics().get("run_history", []) as Array).size(), 0, "ClearLedgerBtn clears Session Run Ledger")

	# Wave 19 UX: TopSpeedButton quick cycle (1x -> 2x -> 4x -> 8x -> 0.5x -> 1x) & +/- speed hotkeys
	var spd_btn := hud.find_child("TopSpeedButton", true, false) as Button
	t.assert_not_null(spd_btn, "TopSpeedButton present in top Pit-Wall bar")
	if spd_btn != null:
		main.set_sim_speed(1.0)
		hud.refresh_from_diagnostics(main.get_diagnostics())
		t.assert_eq(spd_btn.text, "1x", "TopSpeedButton displays 1x initially")
		var expected_cycle := [[2.0, "2x"], [4.0, "4x"], [8.0, "8x"], [0.5, "0.5x"], [1.0, "1x"]]
		for step_pair in expected_cycle:
			spd_btn.pressed.emit()
			hud.refresh_from_diagnostics(main.get_diagnostics())
			t.assert_near(float(main.get_diagnostics().get("sim_speed", 0.0)), float(step_pair[0]), 1e-4, "TopSpeedButton cycles to %s" % str(step_pair[1]))
			t.assert_eq(spd_btn.text, str(step_pair[1]), "TopSpeedButton label updates to %s" % str(step_pair[1]))
	var plus_ev := InputEventKey.new()
	plus_ev.keycode = KEY_EQUAL
	plus_ev.pressed = true
	t.assert_true(bool(main._handle_hotkey(plus_ev)), "KEY_EQUAL handled outside Build Mode")
	t.assert_near(float(main.get_diagnostics().get("sim_speed", 0.0)), 2.0, 1e-4, "KEY_EQUAL steps sim_speed 1.0 -> 2.0")
	var minus_ev := InputEventKey.new()
	minus_ev.keycode = KEY_MINUS
	minus_ev.pressed = true
	t.assert_true(bool(main._handle_hotkey(minus_ev)), "KEY_MINUS handled outside Build Mode")
	t.assert_near(float(main.get_diagnostics().get("sim_speed", 0.0)), 1.0, 1e-4, "KEY_MINUS steps sim_speed 2.0 -> 1.0")
	var b_clr: Variant = main.invoke_bridge_method("clearRunHistory", [])
	t.assert_true(bool((b_clr as Dictionary).get("ok", false)), "bridge clearRunHistory succeeds")

	# Wave 28 UX: TopCameraButton cycles orbit -> chase -> onboard -> walk -> orbit cleanly
	var top_cam_btn := hud.find_child("TopCameraButton", true, false) as Button
	t.assert_not_null(top_cam_btn, "Wave 28: TopCameraButton present in top Pit-Wall bar")
	if top_cam_btn != null:
		main.set_camera_mode("orbit")
		t.assert_eq(top_cam_btn.text, "Cam: Orbit", "Wave 28: TopCameraButton displays Cam: Orbit")
		top_cam_btn.pressed.emit()
		t.assert_eq(str(main.get_diagnostics().get("camera_mode", "")), "chase", "Wave 28: TopCameraButton click 1 switches to chase")
		t.assert_eq(top_cam_btn.text, "Cam: Chase", "Wave 28: TopCameraButton displays Cam: Chase")
		top_cam_btn.pressed.emit()
		t.assert_eq(str(main.get_diagnostics().get("camera_mode", "")), "onboard", "Wave 28: TopCameraButton click 2 switches to onboard FPV")
		t.assert_eq(top_cam_btn.text, "Cam: FPV", "Wave 28: TopCameraButton displays Cam: FPV")
		top_cam_btn.pressed.emit()
		t.assert_eq(str(main.get_diagnostics().get("camera_mode", "")), "walk", "Wave 28: TopCameraButton click 3 switches to walk")
		t.assert_eq(top_cam_btn.text, "Cam: Walk", "Wave 28: TopCameraButton displays Cam: Walk")
		top_cam_btn.pressed.emit()
		t.assert_eq(str(main.get_diagnostics().get("camera_mode", "")), "orbit", "Wave 28: TopCameraButton click 4 wraps back to orbit")
		t.assert_eq(top_cam_btn.text, "Cam: Orbit", "Wave 28: TopCameraButton wraps label back to Cam: Orbit")

	# Wave 29 UX: HelpModalOverlay opens via TopHelpButton or H/? hotkey and closes cleanly via Esc or Close button
	var top_help_btn := hud.find_child("TopHelpButton", true, false) as Button
	var help_modal := hud.find_child("HelpModalOverlay", true, false) as ColorRect
	var help_body := hud.find_child("HelpModalBody", true, false) as RichTextLabel
	var help_close_btn := hud.find_child("HelpModalCloseBtn", true, false) as Button
	t.assert_not_null(top_help_btn, "Wave 29: TopHelpButton present in top Pit-Wall bar")
	t.assert_not_null(help_modal, "Wave 29: HelpModalOverlay present in HUD")
	t.assert_not_null(help_body, "Wave 29: HelpModalBody present in HelpModalOverlay")
	t.assert_not_null(help_close_btn, "Wave 29: HelpModalCloseBtn present in HelpModalOverlay")
	if top_help_btn != null and help_modal != null and help_body != null and help_close_btn != null:
		t.assert_false(hud.is_help_modal_visible(), "Wave 29: HelpModalOverlay starts hidden")
		top_help_btn.pressed.emit()
		t.assert_true(hud.is_help_modal_visible(), "Wave 29: TopHelpButton opens HelpModalOverlay")
		t.assert_contains(help_body.text, "390 Robot Points", "Wave 29: HelpModalBody includes GM2 V3.1 390-pt scoring summary")
		t.assert_contains(help_body.text, "Onboard FPV", "Wave 29: HelpModalBody includes camera quick reference")
		t.assert_contains(help_body.text.to_lower(), "not physically measured", "Wave 29: HelpModalBody includes honest non-hardware provenance")
		var esc_ev := InputEventKey.new()
		esc_ev.keycode = KEY_ESCAPE
		esc_ev.pressed = true
		t.assert_true(bool(main._handle_hotkey(esc_ev)), "Wave 29: KEY_ESCAPE handled while HelpModalOverlay is open")
		t.assert_false(hud.is_help_modal_visible(), "Wave 29: KEY_ESCAPE closes HelpModalOverlay")
		var h_ev := InputEventKey.new()
		h_ev.keycode = KEY_H
		h_ev.pressed = true
		t.assert_true(bool(main._handle_hotkey(h_ev)), "Wave 29: KEY_H toggles HelpModalOverlay open")
		t.assert_true(hud.is_help_modal_visible(), "Wave 29: HelpModalOverlay visible after KEY_H")
		help_close_btn.pressed.emit()
		t.assert_false(hud.is_help_modal_visible(), "Wave 29: HelpModalCloseBtn closes HelpModalOverlay")

	# Wave 30 UX: Shareable URL deep-link parsing, strict validation, round-trip query builder, and CopyShareLinkBtn
	var parsed_q := Main.parse_query_string("?world=world-cw-line-sq-adv-align&seed=104&obs=guide_4pack&ctrl=rl_single_plush_policy&cam=onboard&profile=round_scoop_202&speed=2&bogus=xyz")
	t.assert_eq(str(parsed_q.get("world", "")), "world-cw-line-sq-adv-align", "Wave 30: parse_query_string extracts world")
	t.assert_eq(str(parsed_q.get("seed", "")), "104", "Wave 30: parse_query_string extracts seed")
	t.assert_eq(str(parsed_q.get("profile", "")), "round_scoop_202", "Wave 30: parse_query_string extracts profile")
	var apply_res: Dictionary = main.apply_url_params(parsed_q)
	t.assert_true(bool(apply_res.get("ok", false)), "Wave 30: apply_url_params returns ok=true")
	var d_url: Dictionary = main.get_diagnostics()
	t.assert_eq(str(d_url.get("world_id", "")), "world-cw-line-sq-adv-align", "Wave 30: deep-link applies world")
	t.assert_eq(int(d_url.get("seed", 0)), 104, "Wave 30: deep-link applies seed")
	t.assert_eq(str(d_url.get("obstacle_preset", "")), "guide_4pack", "Wave 30: deep-link applies obstacle preset")
	t.assert_eq(str(d_url.get("controller_mode", "")), "rl_single_plush_policy", "Wave 30: deep-link applies controller")
	t.assert_eq(str(d_url.get("camera_mode", "")), "onboard", "Wave 30: deep-link applies camera")
	t.assert_near(float(d_url.get("sim_speed", 0.0)), 2.0, 1e-4, "Wave 30: deep-link applies sim speed")
	t.assert_eq(str((d_url.get("robot_config", {}) as Dictionary).get("chassis_id", "")), "round_10in", "Wave 30: deep-link profile applies round_10in")
	var share_q: String = str(main.build_share_query())
	t.assert_contains(share_q, "world=world-cw-line-sq-adv-align", "Wave 30: build_share_query includes world")
	t.assert_contains(share_q, "seed=104", "Wave 30: build_share_query includes seed")
	t.assert_contains(share_q, "ctrl=rl_single_plush_policy", "Wave 30: build_share_query includes controller")
	t.assert_contains(share_q, "profile=round_scoop_202", "Wave 30: build_share_query includes matching profile")
	t.assert_contains(share_q, "speed=2", "Wave 30: build_share_query includes non-default speed")
	var bad_url_res: Dictionary = main.apply_url_params({"world": "no_such_world", "cam": "bogus_cam", "speed": "999", "profile": "bad"})
	t.assert_true(bool(bad_url_res.get("ok", false)), "Wave 30: invalid deep-link params ignored safely")
	t.assert_eq(str(main.get_diagnostics().get("world_id", "")), "world-cw-line-sq-adv-align", "Wave 30: invalid world param leaves active world intact")
	var copy_btn := hud.find_child("CopyShareLinkBtn", true, false) as Button
	t.assert_not_null(copy_btn, "Wave 30: CopyShareLinkBtn present in Save & RL tab")
	if copy_btn != null:
		copy_btn.pressed.emit()
		t.assert_contains(hud.build_share_url(), "https://dylanstechmann.github.io/roboticThingAvoidance/?world=", "Wave 30: CopyShareLinkBtn builds canonical GitHub Pages share URL")
	var b_q: Variant = main.invoke_bridge_method("getShareQuery", [])
	t.assert_contains(str(b_q), "seed=104", "Wave 30: bridge getShareQuery returns live share query")
	# Restore clean default state
	main.apply_url_params({"world": "world-ccw-line-sq-adv-align", "seed": "100", "obs": "single_plush", "ctrl": "classical", "profile": "baseline_190", "cam": "orbit", "speed": "1"})

	# Wave 31 UX: 0/Home camera reset hotkey + BuildResetLayoutBtn + bridge parity
	var zero_ev := InputEventKey.new()
	zero_ev.keycode = KEY_0
	zero_ev.pressed = true
	t.assert_true(bool(main._handle_hotkey(zero_ev)), "Wave 31: KEY_0 handled to re-center active camera")
	var b_rcam: Variant = main.invoke_bridge_method("resetCamera", [])
	t.assert_true(bool((b_rcam as Dictionary).get("ok", false)), "Wave 31: bridge resetCamera succeeds")
	var base_items := int(main.get_diagnostics().get("build_item_count", 0))
	main.apply_preset("edit_arena")
	main.place_build_item("plush_guide", 62.0, 16.5, 0.0)
	t.assert_eq(int(main.get_diagnostics().get("build_item_count", 0)), base_items + 1, "Wave 31: custom item added in Build Mode")
	var rst_layout_btn := hud.find_child("BuildResetLayoutBtn", true, false) as Button
	t.assert_not_null(rst_layout_btn, "Wave 31: BuildResetLayoutBtn present in Edit Arena tab")
	if rst_layout_btn != null:
		rst_layout_btn.pressed.emit()
		var d_rst: Dictionary = main.get_diagnostics()
		t.assert_eq(int(d_rst.get("build_item_count", -1)), base_items, "Wave 31: BuildResetLayoutBtn restores baseline item count")
		t.assert_true(bool(d_rst.get("build_mode_active", false)), "Wave 31: BuildResetLayoutBtn keeps Build Mode active")
	var b_rlay: Variant = main.invoke_bridge_method("resetBuildLayout", [])
	t.assert_true(bool((b_rlay as Dictionary).get("ok", false)), "Wave 31: bridge resetBuildLayout succeeds")
	main.apply_preset("run_match")

	# Wave 32 UX: Session Run Ledger RFC 4180 CSV export + ExportLedgerCsvBtn + bridge exportRunLedgerCsv
	var sample_csv: String = Main.format_run_ledger_csv([
		{
			"run_num": 1,
			"world_id": "world-ccw-line-sq-adv-align",
			"obstacle_preset": "single_plush",
			"seed": 102,
			"controller_mode": "rl_single_plush_policy",
			"chassis_id": "round_10in",
			"mechanism_id": "compliant_roller_scoop",
			"track_mm": 202.0,
			"phase": "DONE",
			"stop_reason": "clean, quoted",
			"sim_time_s": 56.9,
			"laps": 3,
			"total_pts": 390,
			"park_overlap_pct": 82,
			"wall_contact_laps": 0,
			"vehicle_contact_laps": 0,
			"line_violations": 0,
			"stall_recoveries": 0,
		}
	])
	t.assert_contains(sample_csv, "run_num,world_id,obstacle_preset,seed,controller_mode", "Wave 32: CSV has standard header row")
	t.assert_contains(sample_csv, "\"clean, quoted\"", "Wave 32: CSV escapes commas per RFC 4180")
	t.assert_contains(sample_csv, "202.0,DONE", "Wave 32: CSV includes track_mm and phase")
	t.assert_contains(sample_csv, "synthetic_120hz_jolt_not_hardware", "Wave 32: CSV includes honest non-hardware provenance column")
	var exp_csv_btn := hud.find_child("ExportLedgerCsvBtn", true, false) as Button
	t.assert_not_null(exp_csv_btn, "Wave 32: ExportLedgerCsvBtn present in World & Run Session Run Ledger")
	if exp_csv_btn != null:
		exp_csv_btn.pressed.emit()
	var b_csv: Variant = main.invoke_bridge_method("exportRunLedgerCsv", [])
	t.assert_contains(str(b_csv), "run_num,world_id,", "Wave 32: bridge exportRunLedgerCsv returns CSV header")

	# Wave 33 UX: Real-Jolt frame-by-frame pause stepping (. / Shift+. / WorldStepBtn / stepPausedTicks)
	var step_btn := hud.find_child("WorldStepBtn", true, false) as Button
	t.assert_not_null(step_btn, "Wave 33: WorldStepBtn present in World & Run simulation controls")
	main.set_paused(true)
	var ticks_before := int(main.get_diagnostics().get("sim_ticks", 0))
	var sp_res: Dictionary = main.step_paused_ticks(4)
	t.assert_true(bool(sp_res.get("ok", false)) and int(sp_res.get("queued_ticks", 0)) == 4, "Wave 33: step_paused_ticks(4) queues 4 Jolt ticks")
	for _pf in range(6):
		await t.tree.physics_frame
	var d_after_step: Dictionary = main.get_diagnostics()
	t.assert_eq(int(d_after_step.get("sim_ticks", 0)), ticks_before + 4, "Wave 33: step_paused_ticks(4) advances exactly 4 real Jolt ticks")
	t.assert_true(bool(d_after_step.get("paused", false)), "Wave 33: simulation remains paused after queued ticks complete")
	var dot_ev := InputEventKey.new()
	dot_ev.keycode = KEY_PERIOD
	dot_ev.shift_pressed = true
	dot_ev.pressed = true
	t.assert_true(bool(main._handle_hotkey(dot_ev)), "Wave 33: Shift+. hotkey queues single Jolt tick while paused")
	await t.tree.physics_frame
	await t.tree.physics_frame
	t.assert_eq(int(main.get_diagnostics().get("sim_ticks", 0)), ticks_before + 5, "Wave 33: Shift+. advances exactly 1 real Jolt tick")
	var b_sp: Variant = main.invoke_bridge_method("stepPausedTicks", [2])
	t.assert_true(bool((b_sp as Dictionary).get("ok", false)), "Wave 33: bridge stepPausedTicks succeeds")
	main.set_paused(false)

	# Wave 34 UX: Quick Showcase Demos (?demo= + DemoBtn_* + bridge) & Soft Bench JSON snapshot export
	var demo_fpv_btn := hud.find_child("DemoBtn_round_scoop_fpv", true, false) as Button
	var world_copy_btn := hud.find_child("WorldCopyShareLinkBtn", true, false) as Button
	t.assert_not_null(demo_fpv_btn, "Wave 34: DemoBtn_round_scoop_fpv present in World & Run")
	t.assert_not_null(world_copy_btn, "Wave 36: WorldCopyShareLinkBtn present in World & Run demos card")
	if demo_fpv_btn != null:
		demo_fpv_btn.pressed.emit()
		var d_demo: Dictionary = main.get_diagnostics()
		t.assert_eq(str(d_demo.get("camera_mode", "")), "onboard", "Wave 34: Round+Scoop FPV demo activates onboard camera")
		t.assert_eq(str(d_demo.get("controller_mode", "")), "rl_single_plush_policy", "Wave 34: Round+Scoop FPV demo activates rl_single_plush_policy")
		t.assert_eq(str((d_demo.get("robot_config", {}) as Dictionary).get("chassis_id", "")), "round_10in", "Wave 34: Round+Scoop FPV demo applies round_10in chassis")
	if world_copy_btn != null:
		world_copy_btn.pressed.emit()
	# Wave 36 UX: Symmetric 2x3 mobile touch pad (? Help button) + responsive HelpModalCard for 390x844 portrait
	var touch_help_btn := hud.find_child("TouchHelpBtn", true, false) as Button
	var help_card := hud.find_child("HelpModalCard", true, false) as PanelContainer
	var help_body_w36 := hud.find_child("HelpModalBody", true, false) as RichTextLabel
	t.assert_not_null(touch_help_btn, "Wave 36: TouchHelpBtn fills 6th slot of 2x3 mobile touch pad")
	t.assert_not_null(help_card, "Wave 36: HelpModalCard present")
	if help_body_w36 != null:
		t.assert_contains(help_body_w36.text, "?demo=", "Wave 36: HelpModalBody documents ?demo= deep-links")
	if touch_help_btn != null and help_card != null:
		hud.apply_responsive_mobile_layout(Vector2(390.0, 844.0))
		t.assert_lt(help_card.custom_minimum_size.x, 370.0, "Wave 36: HelpModalCard clamps cleanly within 390px iOS portrait width")
		touch_help_btn.pressed.emit()
		t.assert_true(hud.is_help_modal_visible(), "Wave 36: TouchHelpBtn opens HelpModalOverlay on touch devices")
		touch_help_btn.pressed.emit()
		t.assert_false(hud.is_help_modal_visible(), "Wave 36: TouchHelpBtn toggles HelpModalOverlay closed")
		hud.apply_responsive_mobile_layout(Vector2(1280.0, 720.0))
		t.assert_near(help_card.custom_minimum_size.x, 560.0, 1.0, "Wave 36: HelpModalCard restores 560px width on desktop")
	var demo_url: Dictionary = main.apply_url_params({"demo": "cw_tangential"})
	t.assert_true(bool(demo_url.get("ok", false)), "Wave 34: ?demo=cw_tangential applies via apply_url_params")
	t.assert_eq(str(main.get_diagnostics().get("world_id", "")), "world-cw-line-sq-adv-align", "Wave 34: ?demo=cw_tangential switches to CW world")
	var bad_demo: Dictionary = main.apply_demo_scenario("no_such_demo")
	t.assert_false(bool(bad_demo.get("ok", true)), "Wave 34: unknown demo scenario rejected cleanly")
	var sb_exp_btn := hud.find_child("SoftBenchExportJsonBtn", true, false) as Button
	t.assert_not_null(sb_exp_btn, "Wave 34: SoftBenchExportJsonBtn present in Soft Bench tab")
	var sb_json_str: String = str(main.invoke_bridge_method("exportSoftContactJson", []))
	t.assert_contains(sb_json_str, "arena-sim/soft-contact-snapshot/1", "Wave 34: exportSoftContactJson returns schema v1")
	t.assert_contains(sb_json_str.to_lower(), "not a physically measured", "Wave 34: exportSoftContactJson includes honest provenance notice")
	t.assert_contains(sb_json_str, "nominal_reference", "Wave 35: exportSoftContactJson includes verified nominal_reference")
	t.assert_contains(sb_json_str, "delta_vs_nominal", "Wave 35: exportSoftContactJson includes delta_vs_nominal")
	# Wave 35 UX: StatusToast & LiveModePill center over unobstructed left viewport when SideDrawer is open (zero overlap)
	hud.apply_responsive_mobile_layout(Vector2(1280.0, 720.0))
	main.set_camera_mode("onboard")
	hud.set_active_drawer("soft_contact")
	hud.show_toast("Wave 35 overlap check", false)
	var toast_box := hud.find_child("StatusToast", true, false) as PanelContainer
	var drawer_box := hud.find_child("SideDrawer", true, false) as PanelContainer
	var pill_box := hud.find_child("LiveModePill", true, false) as PanelContainer
	var sb_readout := hud.find_child("SoftBenchReadoutLabel", true, false) as RichTextLabel
	t.assert_not_null(toast_box, "Wave 35: StatusToast present")
	t.assert_not_null(drawer_box, "Wave 35: SideDrawer present")
	if toast_box != null and drawer_box != null and pill_box != null:
		var drawer_left_x := 1280.0 + drawer_box.offset_left
		var toast_right_x := 640.0 + toast_box.offset_right
		var pill_right_x := 640.0 + pill_box.offset_right
		t.assert_lt(toast_right_x, drawer_left_x - 4.0, "Wave 35: StatusToast has zero horizontal overlap with open SideDrawer")
		t.assert_lt(pill_right_x, drawer_left_x - 4.0, "Wave 35: LiveModePill has zero horizontal overlap with open SideDrawer")
		hud.set_active_drawer("")
		t.assert_near(toast_box.offset_left + toast_box.offset_right, 0.0, 0.5, "Wave 35: StatusToast re-centers when SideDrawer closes")
		t.assert_near(pill_box.offset_left + pill_box.offset_right, 0.0, 0.5, "Wave 35: LiveModePill re-centers when SideDrawer closes")
	if sb_readout != null:
		main.reset_soft_contact_bench()
		t.assert_contains(sb_readout.text, "Nominal Ref:", "Wave 35: SoftBenchReadoutLabel displays verified MuJoCo 4.1.0 Nominal Ref at rest")
		main.step_soft_contact_bench({"lift_force_n": 8.0, "gate_force_n": 28.0}, 100, true)
		t.assert_contains(sb_readout.text, "Delta vs MuJoCo Nominal:", "Wave 35: SoftBenchReadoutLabel displays live Delta vs MuJoCo Nominal after stepping")
		main.reset_soft_contact_bench()
	# Wave 37 UX: Build Mode multi-step Undo (place -> rotate -> delete -> reset_build_layout -> Undo / Ctrl+Z)
	main.set_world("world-ccw-line-sq-adv-align", 100)
	main.set_build_mode(true)
	var base_items_w37: int = int(main.get_diagnostics().get("build_item_count", 0))
	var undo_btn_w37 := hud.find_child("BuildUndoBtn", true, false) as Button
	t.assert_not_null(undo_btn_w37, "Wave 37: BuildUndoBtn present in Edit Arena tab")
	if undo_btn_w37 != null:
		t.assert_true(undo_btn_w37.disabled, "Wave 37: BuildUndoBtn starts disabled on clean layout")
	var placed_w37: Dictionary = main.place_build_item("human_disc", 60.0, 14.0, 0.0)
	t.assert_true(bool(placed_w37.get("ok", false)), "Wave 37: place human_disc succeeds")
	t.assert_eq(int(main.get_diagnostics().get("build_item_count", 0)), base_items_w37 + 1, "Wave 37: item count incremented after place")
	t.assert_eq(int(main.get_diagnostics().get("build_undo_count", 0)), 1, "Wave 37: build_undo_count == 1 after place")
	if undo_btn_w37 != null:
		t.assert_false(undo_btn_w37.disabled, "Wave 37: BuildUndoBtn enables after edit")
		t.assert_contains(undo_btn_w37.text, "Undo (1)", "Wave 37: BuildUndoBtn displays Undo (1)")
	main.delete_selected_build_item()
	t.assert_eq(int(main.get_diagnostics().get("build_item_count", 0)), base_items_w37, "Wave 37: delete removes placed item")
	t.assert_eq(int(main.get_diagnostics().get("build_undo_count", 0)), 2, "Wave 37: build_undo_count == 2 after delete")
	var cz_ev := InputEventKey.new()
	cz_ev.keycode = KEY_Z
	cz_ev.ctrl_pressed = true
	cz_ev.pressed = true
	t.assert_true(bool(main._handle_hotkey(cz_ev)), "Wave 37: Ctrl+Z hotkey triggers undo_build_edit in Build Mode")
	t.assert_eq(int(main.get_diagnostics().get("build_item_count", 0)), base_items_w37 + 1, "Wave 37: Ctrl+Z restores deleted item")
	main.reset_build_layout()
	t.assert_eq(int(main.get_diagnostics().get("build_item_count", 0)), base_items_w37, "Wave 37: reset_build_layout restores baseline")
	var u_rst: Variant = main.invoke_bridge_method("undoBuildEdit", [])
	t.assert_true(bool((u_rst as Dictionary).get("ok", false)), "Wave 37: bridge undoBuildEdit undoes Reset Layout")
	t.assert_eq(int(main.get_diagnostics().get("build_item_count", 0)), base_items_w37 + 1, "Wave 37: undoing Reset Layout brings back edited item")
	main.undo_build_edit()
	t.assert_eq(int(main.get_diagnostics().get("build_item_count", 0)), base_items_w37, "Wave 37: final undo returns to baseline")
	t.assert_eq(int(main.get_diagnostics().get("build_undo_count", 0)), 0, "Wave 37: build_undo_count returns to 0")
	# Wave 38 UX: Build Mode Redo (Ctrl+Y / Ctrl+Shift+Z / BuildRedoBtn / redoBuildEdit) & Esc closes SideDrawer
	var redo_btn_w38 := hud.find_child("BuildRedoBtn", true, false) as Button
	t.assert_not_null(redo_btn_w38, "Wave 38: BuildRedoBtn present in Edit Arena tab")
	t.assert_eq(int(main.get_diagnostics().get("build_redo_count", 0)), 2, "Wave 38: build_redo_count == 2 after 2 undos")
	if redo_btn_w38 != null:
		t.assert_false(redo_btn_w38.disabled, "Wave 38: BuildRedoBtn enables after undo")
		t.assert_contains(redo_btn_w38.text, "Redo (2)", "Wave 38: BuildRedoBtn displays Redo (2)")
	var cy_ev := InputEventKey.new()
	cy_ev.keycode = KEY_Y
	cy_ev.ctrl_pressed = true
	cy_ev.pressed = true
	t.assert_true(bool(main._handle_hotkey(cy_ev)), "Wave 38: Ctrl+Y triggers redo_build_edit in Build Mode")
	t.assert_eq(int(main.get_diagnostics().get("build_item_count", 0)), base_items_w37 + 1, "Wave 38: Ctrl+Y restores undone placement")
	var r_rst: Variant = main.invoke_bridge_method("redoBuildEdit", [])
	t.assert_true(bool((r_rst as Dictionary).get("ok", false)), "Wave 38: bridge redoBuildEdit re-applies Reset Layout")
	t.assert_eq(int(main.get_diagnostics().get("build_item_count", 0)), base_items_w37, "Wave 38: redo Reset Layout returns to baseline")
	t.assert_eq(int(main.get_diagnostics().get("build_redo_count", 0)), 0, "Wave 38: redo stack empty after redoing all edits")
	hud.set_active_drawer("build")
	hud.set_help_modal_visible(true)
	var esc_w38 := InputEventKey.new()
	esc_w38.keycode = KEY_ESCAPE
	esc_w38.pressed = true
	t.assert_true(bool(main._handle_hotkey(esc_w38)), "Wave 38: first Esc closes HelpModalOverlay")
	t.assert_false(hud.is_help_modal_visible(), "Wave 38: HelpModalOverlay closed after first Esc")
	t.assert_eq(hud.get_active_drawer(), "build", "Wave 38: SideDrawer stays open after closing HelpModalOverlay")
	t.assert_true(bool(main._handle_hotkey(esc_w38)), "Wave 38: second Esc closes open SideDrawer")
	t.assert_eq(hud.get_active_drawer(), "", "Wave 38: SideDrawer dismissed on Esc")
	# Wave 39 UX: Build Mode Arrow-key precision nudge (0.5 in / Shift 0.1 in) & Ctrl+D Duplicate (Undo/Redo integrated)
	var dup_place: Dictionary = main.place_build_item("plush_single", 58.0, 14.0, 15.0)
	t.assert_true(bool(dup_place.get("ok", false)), "Wave 39: place item for nudge/duplicate test")
	var ar_ev := InputEventKey.new()
	ar_ev.keycode = KEY_RIGHT
	ar_ev.pressed = true
	t.assert_true(bool(main._handle_hotkey(ar_ev)), "Wave 39: Right Arrow nudges selected item +0.5 in X")
	t.assert_near(float(main.build_mode.get_selected_item().get("cx_in", 0.0)), 58.5, 0.01, "Wave 39: Right Arrow moved cx_in to 58.5")
	var ar_fine := InputEventKey.new()
	ar_fine.keycode = KEY_UP
	ar_fine.shift_pressed = true
	ar_fine.pressed = true
	t.assert_true(bool(main._handle_hotkey(ar_fine)), "Wave 39: Shift+Up Arrow fine-nudges selected item +0.1 in Y")
	t.assert_near(float(main.build_mode.get_selected_item().get("cy_in", 0.0)), 14.1, 0.01, "Wave 39: Shift+Up moved cy_in to 14.1")
	var cnt_pre_dup: int = int(main.get_diagnostics().get("build_item_count", 0))
	var cd_ev := InputEventKey.new()
	cd_ev.keycode = KEY_D
	cd_ev.ctrl_pressed = true
	cd_ev.pressed = true
	t.assert_true(bool(main._handle_hotkey(cd_ev)), "Wave 39: Ctrl+D duplicates selected Build Mode item")
	t.assert_eq(int(main.get_diagnostics().get("build_item_count", 0)), cnt_pre_dup + 1, "Wave 39: item count incremented after Ctrl+D duplicate")
	t.assert_near(float(main.build_mode.get_selected_item().get("cx_in", 0.0)), 60.5, 0.01, "Wave 39: duplicated item offset +2.0 in X cleanly")
	var b_nudge: Variant = main.invoke_bridge_method("nudgeSelectedBuildItem", [-0.5, 0.0])
	t.assert_true(bool((b_nudge as Dictionary).get("ok", false)), "Wave 39: bridge nudgeSelectedBuildItem succeeds")
	var b_dup: Variant = main.invoke_bridge_method("duplicateSelectedBuildItem", [1.0, 0.0])
	t.assert_true(bool((b_dup as Dictionary).get("ok", false)), "Wave 39: bridge duplicateSelectedBuildItem succeeds")
	# Wave 40 UX: Tab/Shift+Tab Build Mode selection cycling, Run Ledger Markdown export & Copy Markdown button
	var tab_ev := InputEventKey.new()
	tab_ev.keycode = KEY_TAB
	tab_ev.pressed = true
	var prev_sel_w40: String = main.build_mode.get_selected_id()
	t.assert_true(bool(main._handle_hotkey(tab_ev)), "Wave 40: Tab cycles Build Mode item selection forward")
	var next_sel_w40: String = main.build_mode.get_selected_id()
	t.assert_true(not next_sel_w40.is_empty() and next_sel_w40 != prev_sel_w40, "Wave 40: Tab moved selection to a different arena item")
	var stab_ev := InputEventKey.new()
	stab_ev.keycode = KEY_TAB
	stab_ev.shift_pressed = true
	stab_ev.pressed = true
	t.assert_true(bool(main._handle_hotkey(stab_ev)), "Wave 40: Shift+Tab cycles Build Mode selection backward")
	t.assert_eq(main.build_mode.get_selected_id(), prev_sel_w40, "Wave 40: Shift+Tab returns to previous selected item")
	var b_cyc: Variant = main.invoke_bridge_method("cycleBuildSelection", [1])
	t.assert_true(bool((b_cyc as Dictionary).get("ok", false)), "Wave 40: bridge cycleBuildSelection succeeds")
	var copy_md_btn_w40 := hud.find_child("CopyLedgerMdBtn", true, false) as Button
	t.assert_not_null(copy_md_btn_w40, "Wave 40: CopyLedgerMdBtn present in Session Run Ledger")
	var md_sample: String = Main.format_run_ledger_markdown([
		{"run_num": 1, "world_id": "world-ccw-line-sq-adv-align", "seed": 100, "controller_mode": "classical", "chassis_id": "square_10in", "track_mm": 190.0, "phase": "DONE", "total_pts": 340, "sim_time_s": 81.2, "park_overlap_pct": 92, "wall_contact_laps": 1, "vehicle_contact_laps": 0, "stall_recoveries": 0},
		{"run_num": 2, "world_id": "world-ccw-line-sq-adv-align", "seed": 100, "controller_mode": "rl_single_plush_policy", "chassis_id": "round_10in", "track_mm": 202.0, "phase": "DONE", "total_pts": 390, "sim_time_s": 61.5, "park_overlap_pct": 98, "wall_contact_laps": 0, "vehicle_contact_laps": 0, "stall_recoveries": 0},
	])
	t.assert_contains(md_sample, "Synthetic 120 Hz Jolt — Not Physical Hardware", "Wave 40: Markdown Run Ledger includes honest provenance")
	t.assert_contains(md_sample, "| `#2` | `ccw-line-sq-adv-align` | 100 | `rl_single_plush_policy` | `round_10in / 202mm` | DONE | 390/390 | +50 | 61.5s | 98% | 0/0 | 0 |", "Wave 40: Markdown Run Ledger renders exact A/B delta (+50)")
	var b_md: String = str(main.invoke_bridge_method("exportRunLedgerMarkdown", []))
	t.assert_contains(b_md, "Arena Sim Session Run Ledger", "Wave 40: bridge exportRunLedgerMarkdown returns Markdown table")
	# Wave 41 UX: Real-time toast auto-dismiss timer (independent of Engine.time_scale) & active demo highlight
	hud.show_toast("Wave 41 auto-dismiss check", false, 0.35)
	var toast_w41 := hud.find_child("StatusToast", true, false) as PanelContainer
	t.assert_not_null(toast_w41, "Wave 41: StatusToast present")
	if toast_w41 != null:
		t.assert_true(toast_w41.visible, "Wave 41: StatusToast visible immediately after show_toast")
		var prev_ts := Engine.time_scale
		Engine.time_scale = 8.0
		hud._process(0.8) # real_dt clamped to 0.1s at 8x speed -> 0.25s remaining
		t.assert_true(toast_w41.visible, "Wave 41: toast remains visible at 8x time_scale (uses unscaled wall time)")
		Engine.time_scale = prev_ts
		for _i in range(5):
			hud._process(0.1)
		t.assert_false(toast_w41.visible, "Wave 41: StatusToast auto-dismisses cleanly after duration elapses")
		t.assert_near(toast_w41.modulate.a, 1.0, 0.01, "Wave 41: StatusToast resets alpha to 1.0 after auto-dismiss")

	# Wave 42: Exact GM2 V3.1 HelpModal scoring table, ScoreBreakdown loss line, and 1-click Caliper Apply-All resize + undo
	var help_body_w42 := hud.find_child("HelpModalBody", true, false) as RichTextLabel
	if help_body_w42 != null:
		t.assert_contains(help_body_w42.text, "+30[/b] Speed bonus < 165 s", "Wave 42: HelpModalBody states exact GM2 V3.1 +30 speed bonus")
		t.assert_contains(help_body_w42.text, "+15/lap (45 max)", "Wave 42: HelpModalBody states exact GM2 V3.1 +15/lap gray wall bonus")
		t.assert_contains(help_body_w42.text, "+25/lap (75 max)", "Wave 42: HelpModalBody states exact GM2 V3.1 +25/lap vehicle bonus")
	var resz_all_btn := hud.find_child("BuildResizeAllBtn", true, false) as Button
	t.assert_not_null(resz_all_btn, "Wave 42: BuildResizeAllBtn present in Edit Arena drawer")
	var cal_res: Variant = main.invoke_bridge_method("resizeAllObstacles", [4.8, 3.9])
	t.assert_true(bool((cal_res as Dictionary).get("ok", false)), "Wave 42: bridge resizeAllObstacles succeeds")
	t.assert_eq(int((cal_res as Dictionary).get("updated_count", 0)), main._layout.get_plush_obstacles().size(), "Wave 42: resizeAllObstacles updates all plush obstacles")
	for obs_cal in main._layout.get_plush_obstacles():
		t.assert_near(float(obs_cal.get("length_in", 0.0)), 4.8, 1e-4, "Wave 42: caliper length applied to every obstacle")
		t.assert_near(float(obs_cal.get("width_in", 0.0)), 3.9, 1e-4, "Wave 42: caliper width applied to every obstacle")
	var undo_cal: Variant = main.invoke_bridge_method("undoBuildEdit", [])
	t.assert_true(bool((undo_cal as Dictionary).get("ok", false)), "Wave 42: Ctrl+Z undo restores all obstacles atomically after resizeAllObstacles")
	main.apply_demo_scenario("rl_cem_single")
	var demo_rl_btn := hud.find_child("DemoBtn_rl_cem_single", true, false) as Button
	if demo_rl_btn != null:
		t.assert_true(bool(demo_rl_btn.get_meta("chip_filled", false)), "Wave 41: active Quick Showcase Demo button highlights as filled")
	# Wave 43: Compact Round 8.5" (202mm) Quick Profile & Showcase Demo + share-query round-trip
	var prof_85_btn := hud.find_child("QuickProfileBtn_compact_round_8_5", true, false) as Button
	var demo_85_btn := hud.find_child("DemoBtn_compact_8_5_round", true, false) as Button
	t.assert_not_null(prof_85_btn, "Wave 43: QuickProfileBtn_compact_round_8_5 present in Swap Parts")
	t.assert_not_null(demo_85_btn, "Wave 43: DemoBtn_compact_8_5_round present in World & Run")
	var d85_res: Dictionary = main.apply_demo_scenario("compact_8_5_round")
	t.assert_true(bool(d85_res.get("ok", false)), "Wave 43: compact_8_5_round demo scenario loads cleanly")
	var d85_diag: Dictionary = main.get_diagnostics()
	var d85_rc: Dictionary = d85_diag.get("robot_config", {})
	t.assert_eq(str(d85_rc.get("chassis_id", "")), "round_8_5in", "Wave 43: compact_8_5_round sets round_8_5in chassis")
	t.assert_eq(str(d85_diag.get("controller_mode", "")), "rl_compact_8_5_policy", "Wave 47: compact_8_5_round activates dedicated rl_compact_8_5_policy")
	t.assert_contains(main.build_share_query(), "profile=compact_round_8_5", "Wave 43: share query encodes profile=compact_round_8_5")
	t.assert_contains(main.build_share_query(), "ctrl=rl_compact_8_5_policy", "Wave 47: share query encodes ctrl=rl_compact_8_5_policy")

	# Wave 44: PiP Onboard FPV SubViewport hygiene, 20 Hz MatchReplay recording/scrubbing/contact-jumping & live restore
	var pip_vp := hud.get_pip_fpv_viewport()
	t.assert_not_null(pip_vp, "Wave 44: HudController creates PipFpvViewport SubViewport")
	t.assert_false(hud.is_pip_fpv_visible(), "Wave 44: PiP FPV defaults OFF on boot")
	if pip_vp != null:
		t.assert_eq(int(pip_vp.render_target_update_mode), int(SubViewport.UPDATE_DISABLED), "Wave 44: hidden PiP SubViewport stays UPDATE_DISABLED (zero extra GPU cost)")
	var pip_on_res: Dictionary = main.invoke_bridge_method("setPipFpvEnabled", [true])
	t.assert_true(bool(pip_on_res.get("ok", false)) and bool(pip_on_res.get("pip_fpv_enabled", false)), "Wave 44: bridge setPipFpvEnabled(true) succeeds")
	main.set_camera_mode("orbit")
	t.assert_true(hud.is_pip_fpv_visible(), "Wave 44: PiP FPV becomes visible in Orbit camera when enabled")
	main.set_camera_mode("onboard")
	t.assert_false(hud.is_pip_fpv_visible(), "Wave 44: PiP FPV auto-hides when main camera is already Onboard FPV")
	if pip_vp != null:
		t.assert_eq(int(pip_vp.render_target_update_mode), int(SubViewport.UPDATE_DISABLED), "Wave 44: auto-hidden PiP SubViewport returns to UPDATE_DISABLED")
	main.set_camera_mode("orbit")
	main.invoke_bridge_method("setPipFpvEnabled", [false])
	t.assert_false(hud.is_pip_fpv_visible(), "Wave 44: PiP FPV hides again when toggled OFF")

	# Standalone MatchReplay unit assertions (20 Hz sampling, rising-edge contacts, adjacent contact jump)
	var mr := MatchReplay.new()
	var empty_xfs: Array[Transform3D] = []
	mr.record_sample(0.0, Vector3(19.5, 39.0, 0.0), Vector2.ZERO, 0.04, 0.0, false, "WAIT_START", 0, 0, 0.0, Transform3D.IDENTITY, Transform3D.IDENTITY, empty_xfs, false, false)
	mr.record_sample(0.05, Vector3(22.0, 39.0, 0.0), Vector2(0.4, 0.4), 0.04, 0.0, false, "ENTER", 0, 10, 0.0, Transform3D.IDENTITY, Transform3D.IDENTITY, empty_xfs, true, false)
	mr.record_sample(0.10, Vector3(24.0, 39.0, 0.0), Vector2(0.8, 0.8), 0.04, 0.0, false, "ENTER", 0, 10, 0.0, Transform3D.IDENTITY, Transform3D.IDENTITY, empty_xfs, true, false)
	mr.record_sample(0.15, Vector3(26.0, 39.0, 0.0), Vector2(1.2, 1.2), 0.04, 0.0, false, "LAP", 0, 35, 0.0, Transform3D.IDENTITY, Transform3D.IDENTITY, empty_xfs, false, true)
	var mr_sum := mr.get_summary()
	t.assert_eq(int(mr_sum.get("frame_count", 0)), 4, "Wave 44: MatchReplay records 4 frames at 20 Hz")
	t.assert_eq(int(mr_sum.get("contact_event_count", 0)), 2, "Wave 44: MatchReplay indexes rising-edge contacts only (not sustained)")
	t.assert_eq(mr.find_adjacent_contact_frame(0, 1), 1, "Wave 44: next contact from frame 0 jumps to gray_wall frame 1")
	t.assert_eq(mr.find_adjacent_contact_frame(1, 1), 3, "Wave 44: next contact from frame 1 jumps to vehicle frame 3")
	t.assert_eq(mr.find_adjacent_contact_frame(3, -1), 1, "Wave 44: prev contact from frame 3 jumps back to frame 1")

	# End-to-end Main replay enter -> scrub -> play/speed -> exit live pose restore
	main.reset_match()
	main.step_headless_ticks(120)
	var pre_rep_pose: Vector3 = main.robot_rig.get_pose_in()
	var rep_sum_live: Dictionary = main.get_diagnostics().get("replay_summary", {})
	t.assert_gt(int(rep_sum_live.get("frame_count", 0)), 10, "Wave 44: stepping match populates MatchReplay frames")
	var rep_enter: Dictionary = main.invoke_bridge_method("setReplayActive", [true])
	t.assert_true(bool(rep_enter.get("ok", false)) and bool(rep_enter.get("replay_active", false)), "Wave 44: setReplayActive(true) enters replay mode")
	t.assert_true(hud.is_replay_bar_visible(), "Wave 44: ReplayScrubberBar becomes visible in replay mode")
	var rep_scrub: Dictionary = main.invoke_bridge_method("scrubReplayIndex", [0])
	t.assert_true(bool(rep_scrub.get("ok", false)) and int(rep_scrub.get("replay_index", -1)) == 0, "Wave 44: scrubReplayIndex(0) scrubs to start frame")
	var scrubbed_pose: Vector3 = main.robot_rig.get_pose_in()
	t.assert_near(scrubbed_pose.x, 19.479, 0.25, "Wave 44: scrubbing to frame 0 repositions RobotRig3D to start box")
	var rep_sp: Dictionary = main.invoke_bridge_method("setReplaySpeed", [0.5])
	t.assert_near(float(rep_sp.get("replay_speed", 0.0)), 0.5, 1e-4, "Wave 44: setReplaySpeed(0.5) updates playback speed")
	var rep_exit: Dictionary = main.invoke_bridge_method("setReplayActive", [false])
	t.assert_true(bool(rep_exit.get("ok", false)) and not bool(rep_exit.get("replay_active", true)), "Wave 44: setReplayActive(false) exits replay cleanly")
	t.assert_false(hud.is_replay_bar_visible(), "Wave 44: ReplayScrubberBar hides on replay exit")
	var post_rep_pose: Vector3 = main.robot_rig.get_pose_in()
	t.assert_near(post_rep_pose.x, pre_rep_pose.x, 0.05, "Wave 44: exiting replay restores exact live robot X pose")
	t.assert_near(post_rep_pose.y, pre_rep_pose.y, 0.05, "Wave 44: exiting replay restores exact live robot Y pose")

	# Wave 45: Deterministic sim-to-real hardware noise profiles, caliper/fit_motor bench import & Pico 2 export
	var h_nom := HardwareNoiseProfile.sample_realization("nominal", 100)
	t.assert_true(bool(h_nom.get("is_nominal", false)), "Wave 45: nominal profile reports is_nominal == true")
	t.assert_near(float(h_nom.get("voltage_drop_v", 9.0)), 0.0, 1e-6, "Wave 45: nominal has zero voltage drop")
	t.assert_near(float(h_nom.get("surface_mu_scale", 0.0)), 1.0, 1e-6, "Wave 45: nominal preserves exact surface_mu")
	var h_bc_a := HardwareNoiseProfile.sample_realization("bench_conservative", 104)
	var h_bc_b := HardwareNoiseProfile.sample_realization("bench_conservative", 104)
	var h_hf := HardwareNoiseProfile.sample_realization("harsh_floor", 104)
	t.assert_false(bool(h_bc_a.get("is_nominal", true)), "Wave 45: bench_conservative is non-nominal")
	t.assert_near(float(h_bc_a.get("gyro_bias_rad_s", 0.0)), float(h_bc_b.get("gyro_bias_rad_s", 1.0)), 1e-6, "Wave 45: noise realization is deterministic for identical seed")
	t.assert_gt(float(h_hf.get("voltage_drop_v", 0.0)), float(h_bc_a.get("voltage_drop_v", 0.0)), "Wave 45: harsh_floor has stronger voltage sag than bench_conservative")

	var hn_bad: Dictionary = main.invoke_bridge_method("setHardwareNoiseProfile", ["nonexistent_noise"])
	t.assert_false(bool(hn_bad.get("ok", true)), "Wave 45: unknown hardware noise profile rejected")
	var hn_ok: Dictionary = main.invoke_bridge_method("setHardwareNoiseProfile", ["bench_conservative"])
	t.assert_true(bool(hn_ok.get("ok", false)) and str(hn_ok.get("hardware_noise_profile", "")) == "bench_conservative", "Wave 45: setHardwareNoiseProfile('bench_conservative') activates cleanly")
	var telem_w45: String = main.export_run_telemetry_json()
	t.assert_contains(telem_w45, "\"hardware_noise_profile\": \"bench_conservative\"", "Wave 45: telemetry JSON records active hardware_noise_profile")
	main.invoke_bridge_method("setHardwareNoiseProfile", ["nominal"])

	# Caliper & fit_motor.py motor-calibration/v1 atomic JSON import
	var bad_bench: Dictionary = main.invoke_bridge_method("importCaliperBenchJson", ["{\"schema\":\"caliper-bench/1\",\"robot\":{\"track_mm\":9999}}"])
	t.assert_false(bool(bad_bench.get("ok", true)), "Wave 45: out-of-range caliper-bench/1 rejected atomically")
	var fm_json := JSON.stringify({"schema": "motor-calibration/v1", "side": "left", "k_rpm_per_duty": 148.0, "deadband_duty": 0.05, "tau_s": 0.06, "rms_residual_rpm": 1.4})
	var fm_res: Dictionary = main.invoke_bridge_method("importCaliperBenchJson", [fm_json])
	t.assert_true(bool(fm_res.get("ok", false)) and str(fm_res.get("schema", "")) == "motor-calibration/v1", "Wave 45: fit_motor.py motor-calibration/v1 imports cleanly")
	t.assert_near(float((fm_res.get("robot_config", {}) as Dictionary).get("motor_no_load_rpm", 0.0)), 140.6, 0.2, "Wave 45: motor-calibration/v1 maps k_rpm*(1-deadband) into motor_no_load_rpm")
	var cal_bench_res: Dictionary = main.invoke_bridge_method("importCaliperBenchJson", [HardwareBridge.sample_caliper_bench_json()])
	t.assert_true(bool(cal_bench_res.get("ok", false)) and int(cal_bench_res.get("obstacles_updated", 0)) > 0, "Wave 45: caliper-bench/1 sample applies robot and obstacle measurements")

	# Pico 2 firmware parameter export parity (202 mm mule)
	main.apply_robot_patch({"chassis_id": "square_10in", "motor_id": "pololu_4754_70to1", "wheel_id": "80mm_rubber", "track_mm": 202.0})
	var pico_py: String = str(main.invoke_bridge_method("exportPico2ConfigPy", []))
	t.assert_contains(pico_py, "UNVALIDATED simulation-derived starting values", "Wave 45: Pico 2 Python export includes honest unvalidated warning")
	t.assert_contains(pico_py, "COUNTS_PER_OUTPUT_REV = 1120", "Wave 45: Pico 2 export matches firmware/pico2/config.py x1 PIO count (1120)")
	t.assert_contains(pico_py, "AUTO_STOP_MS = 178000", "Wave 45: Pico 2 export preserves 178000 ms auto-stop")
	t.assert_contains(pico_py, "START_STATIC_MS = 5000", "Wave 45: Pico 2 export preserves 5000 ms static start")
	t.assert_contains(pico_py, "WHEEL_RADIUS_M = 0.0400", "Wave 45: Pico 2 export matches 0.0400 m wheel radius")
	t.assert_contains(pico_py, "HALF_TRACK_M = 0.1010", "Wave 45: Pico 2 export matches 0.1010 m mule half-track")
	var fw_json_s: String = str(main.invoke_bridge_method("exportFirmwareParamsJson", []))
	t.assert_contains(fw_json_s, "\"arena-sim/firmware-params/1\"", "Wave 45: firmware params export uses arena-sim/firmware-params/1 schema")

	# Wave 48: Pit-Wall 4-channel Telemetry Sparklines & Non-Blocking Browser Batch Sweep Lab
	var chart: TelemetryChartPanel = hud.get_telemetry_chart()
	t.assert_not_null(chart, "Wave 48: HudController mounts TelemetryChartPanel in World & Run")
	if chart != null:
		chart.clear_samples()
		for si in range(160):
			chart.push_sample(float(si) * 0.1, 10.0 + sin(float(si) * 0.2) * 4.0, 11.8 - float(si) * 0.005, 0.12, 0.25)
		t.assert_eq(chart.get_sample_count(), TelemetryChartPanel.MAX_SAMPLES, "Wave 48: TelemetryChartPanel caps rolling window at 150 samples (15 s @ 10 Hz)")
		var latest_c: Dictionary = chart.get_latest_values()
		t.assert_gt(float(latest_c.get("bus_v", 0.0)), 10.0, "Wave 48: TelemetryChartPanel tracks finite bus voltage")
		chart.push_sample(0.1, 0.0, 12.0, 0.0, 0.0)
		t.assert_eq(chart.get_sample_count(), 1, "Wave 48: TelemetryChartPanel auto-clears on match time rewind")
	var rs_w48: Dictionary = main.get_diagnostics().get("robot_state", {})
	t.assert_true(rs_w48.has("bus_v") and rs_w48.has("current_a") and rs_w48.has("slip_ratio"), "Wave 48: robot_state exposes bus_v, current_a, and slip_ratio")
	t.assert_gt(float(rs_w48.get("bus_v", 0.0)), 8.0, "Wave 48: robot_state bus_v starts near nominal battery voltage")

	var bs_start: Dictionary = main.invoke_bridge_method("startBatchSweep", [[100, 101], "nominal", "Test 2-Seed"])
	t.assert_true(bool(bs_start.get("ok", false)), "Wave 48: startBatchSweep starts cleanly via bridge")
	t.assert_true(bool((bs_start.get("state", {}) as Dictionary).get("active", false)), "Wave 48: batch sweep is active after start")
	for _bk in range(60):
		var bst: Dictionary = main.step_batch_sweep_budget(200)
		if not bool(bst.get("active", false)):
			break
	var bs_done: Dictionary = main.invoke_bridge_method("getBatchSweepState", [])
	t.assert_false(bool(bs_done.get("active", true)), "Wave 48: 2-seed batch sweep completes within frame budget")
	t.assert_eq(int(bs_done.get("completed", 0)), 2, "Wave 48: batch sweep completed both requested seeds (100, 101)")
	t.assert_eq(int((bs_done.get("summary", {}) as Dictionary).get("done", 0)), 2, "Wave 48: both batch sweep seeds reached DONE")
	t.assert_gt(float((bs_done.get("summary", {}) as Dictionary).get("mean_pts", 0.0)), 250.0, "Wave 48: batch sweep computes valid mean GM2 score")
	var bs_csv: String = str(main.invoke_bridge_method("exportBatchSweepCsv", []))
	t.assert_contains(bs_csv, "browser_80hz_fast_kinematics_synthetic_not_hardware", "Wave 48: batch sweep CSV includes honest 80 Hz synthetic provenance")
	var bs_md: String = str(main.invoke_bridge_method("exportBatchSweepMarkdown", []))
	t.assert_contains(bs_md, "Browser 80 Hz (4x substepped 2.5D, 20 Hz control) Fast-Kinematics Multi-Seed Sweep", "Wave 48: batch sweep Markdown includes honest header")
	main.invoke_bridge_method("startBatchSweep", [[100, 101, 102], "harsh_floor", "Cancel Test"])
	var bs_can: Dictionary = main.invoke_bridge_method("cancelBatchSweep", [])
	t.assert_true(bool(bs_can.get("ok", false)) and not bool((bs_can.get("state", {}) as Dictionary).get("active", true)), "Wave 48: cancelBatchSweep stops active sweep cleanly")

	# Pico2-rate sweep provenance: 200 Hz state/CSV/Markdown/HUD
	main.set_pico2_firmware_loop_enabled(true)
	var pico_start: Dictionary = main.invoke_bridge_method("startBatchSweep", [[100], "nominal", "Pico2 Rate"])
	t.assert_true(bool(pico_start.get("ok", false)), "Pico2 rate: startBatchSweep starts cleanly with pico2 loop enabled")
	for _pk in range(30):
		var pst: Dictionary = main.step_batch_sweep_budget(200)
		if not bool(pst.get("active", false)):
			break
	var pico_done: Dictionary = main.invoke_bridge_method("getBatchSweepState", [])
	t.assert_false(bool(pico_done.get("active", true)), "Pico2 rate: 1-seed sweep completes within frame budget")
	t.assert_eq(int(pico_done.get("surrogate_physics_hz", 0)), 200, "Pico2 rate: sweep state reports surrogate_physics_hz == 200")
	var pico_csv: String = str(main.invoke_bridge_method("exportBatchSweepCsv", []))
	t.assert_contains(pico_csv, "browser_200hz_fast_kinematics_synthetic_not_hardware", "Pico2 rate: CSV provenance records 200 Hz synthetic fast kinematics")
	var pico_md: String = str(main.invoke_bridge_method("exportBatchSweepMarkdown", []))
	t.assert_contains(pico_md, "200 Hz (10x substepped pico2, 20 Hz control)", "Pico2 rate: Markdown header records 10x substepped pico2")
	var pico_sum_lbl := hud.find_child("BatchSweepSummaryLabel", true, false) as RichTextLabel
	t.assert_not_null(pico_sum_lbl, "Pico2 rate: BatchSweepSummaryLabel present")
	if pico_sum_lbl != null:
		hud.refresh_from_diagnostics(main.get_diagnostics())
		t.assert_contains(pico_sum_lbl.text, "200 Hz (pico2)", "Pico2 rate: HUD summary reports 200 Hz (pico2)")

	# Mid-sweep pico2 disable keeps the rate snapshotted at sweep start
	var pico2_start: Dictionary = main.invoke_bridge_method("startBatchSweep", [[100], "nominal", "Pico2 Toggle Invariance"])
	t.assert_true(bool(pico2_start.get("ok", false)), "Pico2 toggle: second sweep starts with pico2 loop still enabled")
	var pico2_mid: Dictionary = main.step_batch_sweep_budget(30)
	t.assert_true(bool(pico2_mid.get("active", false)), "Pico2 toggle: sweep remains active after small mid-run budget")
	main.set_pico2_firmware_loop_enabled(false)
	for _p2k in range(30):
		var p2st: Dictionary = main.step_batch_sweep_budget(200)
		if not bool(p2st.get("active", false)):
			break
	var pico2_done: Dictionary = main.invoke_bridge_method("getBatchSweepState", [])
	t.assert_false(bool(pico2_done.get("active", true)), "Pico2 toggle: sweep completes after mid-run disable")
	t.assert_eq(int(pico2_done.get("surrogate_physics_hz", 0)), 200, "Pico2 toggle: mid-sweep disable preserves surrogate_physics_hz == 200")
	var pico2_csv: String = str(main.invoke_bridge_method("exportBatchSweepCsv", []))
	t.assert_contains(pico2_csv, "browser_200hz", "Pico2 toggle: CSV provenance stays browser_200hz after mid-sweep disable")
	main.set_pico2_firmware_loop_enabled(false)

	# Wave 49: FPV Reticle Overlay (PiP + Onboard), Camera Viewpoints, Lighting Mood & Contact Heatmap checkbox
	var pip_ret := hud.find_child("PipFpvReticleOverlay", true, false) as FpvReticleOverlay
	var onb_ret := hud.find_child("OnboardFpvReticleOverlay", true, false) as FpvReticleOverlay
	t.assert_not_null(pip_ret, "Wave 49: PipFpvReticleOverlay mounted over PiP FPV")
	t.assert_not_null(onb_ret, "Wave 49: OnboardFpvReticleOverlay mounted for full-screen Onboard FPV")
	if onb_ret != null:
		main.set_camera_mode("orbit")
		hud.refresh_from_diagnostics(main.get_diagnostics())
		t.assert_false(onb_ret.visible, "Wave 49: OnboardFpvReticleOverlay hidden in orbit mode")
		main.set_camera_mode("onboard")
		hud.refresh_from_diagnostics(main.get_diagnostics())
		t.assert_true(onb_ret.visible, "Wave 49: OnboardFpvReticleOverlay visible in onboard FPV mode")
		onb_ret.update_reticle({"tag_visible": true, "tag_id": 2, "tag_range_in": 18.5, "tag_bearing_rad": 0.15, "flag_visible": true, "flag_up": true}, 1.0, 12.0)
		var rst: Dictionary = onb_ret.get_reticle_state()
		t.assert_true(bool(rst.get("tag_visible", false)) and int(rst.get("tag_id", 0)) == 2, "Wave 49: FpvReticleOverlay tracks live AprilTag lock-on")
	var vp_res: Dictionary = main.invoke_bridge_method("setOrbitViewpoint", ["pit_exchange"])
	t.assert_true(bool(vp_res.get("ok", false)) and str(vp_res.get("orbit_viewpoint", "")) == "pit_exchange", "Wave 49: setOrbitViewpoint('pit_exchange') works via bridge")
	var lm_res: Dictionary = main.invoke_bridge_method("setLightingMood", ["pit_contrast"])
	t.assert_true(bool(lm_res.get("ok", false)) and str(lm_res.get("lighting_mood", "")) == "pit_contrast", "Wave 49: setLightingMood('pit_contrast') works via bridge")
	main.invoke_bridge_method("setLightingMood", ["studio_bright"])
	main.invoke_bridge_method("setOrbitViewpoint", ["overview"])
	var chk_hm := hud.find_child("OverlayChk_contact_heatmap", true, false) as CheckBox
	t.assert_not_null(chk_hm, "Wave 49: OverlayChk_contact_heatmap checkbox present in World & Run")

	# Wave 50: In-app 1:1 printable deck drill SVG export (Assembly & BOM + JS bridge)
	var exp_svg_btn := hud.find_child("ExportDeckDrillSvgBtn", true, false) as Button
	t.assert_not_null(exp_svg_btn, "Wave 50: ExportDeckDrillSvgBtn present in Assembly & BOM drawer")
	var svg_sq := str(main.invoke_bridge_method("exportDeckDrillSvg", []))
	t.assert_contains(svg_sq, "<svg ", "Wave 50: exportDeckDrillSvg returns valid SVG document")
	t.assert_contains(svg_sq, "calibration_bar_100mm", "Wave 50: drill SVG includes exact 100.0 mm calibration check bar")
	t.assert_contains(svg_sq, "SYNTHETIC / UNMEASURED TEMPLATE", "Wave 50: drill SVG carries honest unmeasured disclaimer")
	t.assert_contains(svg_sq, "square_10in", "Wave 50: drill SVG reflects active chassis_id")
	main.apply_robot_patch({"chassis_id": "round_8_5in", "mechanism_id": "compliant_roller_scoop", "track_mm": 202.0})
	var svg_r85 := str(main.invoke_bridge_method("exportDeckDrillSvg", []))
	t.assert_contains(svg_r85, "round_8_5in", "Wave 50: drill SVG updates dynamically for compact round_8_5in deck")
	t.assert_contains(svg_r85, "track=202.0 mm", "Wave 50: drill SVG reflects 202.0 mm compact track")
	main.apply_robot_patch({"chassis_id": "square_10in", "mechanism_id": "fork_and_54mm_gate", "track_mm": 190.0})

	# Wave 54: 2D Tactical Minimap HUD & MatchReplay JSON export/import round-trip + atomic reject
	var mm_panel := hud.find_child("MinimapPanel", true, false) as PanelContainer
	var mm_canvas := hud.find_child("TacticalMinimapPanel", true, false) as TacticalMinimapPanel
	t.assert_not_null(mm_panel, "Wave 54: MinimapPanel mounted in HUD")
	t.assert_not_null(mm_canvas, "Wave 54: TacticalMinimapPanel pure-draw control mounted")
	if mm_panel != null and mm_canvas != null:
		t.assert_false(mm_panel.visible, "Wave 54: MinimapPanel starts hidden by default")
		var mm_on: Dictionary = main.invoke_bridge_method("setMinimapEnabled", [true])
		t.assert_true(bool(mm_on.get("ok", false)) and bool(mm_on.get("minimap_enabled", false)), "Wave 54: setMinimapEnabled(true) works via bridge")
		hud.refresh_from_diagnostics(main.get_diagnostics())
		t.assert_true(mm_panel.visible, "Wave 54: MinimapPanel becomes visible when enabled on desktop")
		var mstate := mm_canvas.get_minimap_state()
		t.assert_true(mstate.has("robot_pose") and mstate.has("obstacles"), "Wave 54: TacticalMinimapPanel receives live robot_pose & obstacles")
		main.invoke_bridge_method("setMinimapEnabled", [false])
		hud.refresh_from_diagnostics(main.get_diagnostics())
		t.assert_false(mm_panel.visible, "Wave 54: MinimapPanel hides cleanly on setMinimapEnabled(false)")

	main.invoke_bridge_method("stepTicks", [30])
	var rep_json := str(main.invoke_bridge_method("exportReplayJson", []))
	t.assert_contains(rep_json, "arena-sim/replay/1", "Wave 54: exportReplayJson returns arena-sim/replay/1 schema")
	t.assert_contains(rep_json, "Synthetic 20 Hz Arena Sim replay", "Wave 54: replay export carries honest synthetic provenance")
	var bad_rep: Dictionary = main.invoke_bridge_method("importReplayJson", ["{\"schema\":\"arena-sim/replay/99\",\"frames\":[]}"])
	t.assert_false(bool(bad_rep.get("ok", true)), "Wave 54: corrupt replay schema rejected atomically")
	var good_rep: Dictionary = main.invoke_bridge_method("importReplayJson", [rep_json])
	t.assert_true(bool(good_rep.get("ok", false)), "Wave 54: valid arena-sim/replay/1 JSON imports cleanly")
	t.assert_gt(int((good_rep.get("summary", {}) as Dictionary).get("frame_count", 0)), 0, "Wave 54: imported replay preserves recorded frames")
	main.set_replay_active(false)

	# Wave 55: Provisional Pico 2 wiring pinout SVG export (Assembly & BOM + JS bridge)
	var exp_wire_btn := hud.find_child("ExportPico2WiringSvgBtn", true, false) as Button
	t.assert_not_null(exp_wire_btn, "Wave 55: ExportPico2WiringSvgBtn present in Assembly & BOM drawer")
	var wire_svg := str(main.invoke_bridge_method("exportPico2WiringSvg", []))
	t.assert_contains(wire_svg, "<svg ", "Wave 55: exportPico2WiringSvg returns valid SVG document")
	t.assert_contains(wire_svg, "PROVISIONAL / UNVALIDATED", "Wave 55: wiring SVG carries honest provisional disclaimer")
	t.assert_contains(wire_svg, "GP6", "Wave 55: wiring SVG documents GP6 encoder pin")
	t.assert_contains(wire_svg, "GP28", "Wave 55: wiring SVG documents GP28 battery ADC pin")

	# Wave 59: Browser Paired-CRN A/B Controller Duel & Live RL Policy Inspector
	var duel_opt := hud.find_child("BatchDuelTargetOption", true, false) as OptionButton
	var duel_btn := hud.find_child("BatchDuel5Btn", true, false) as Button
	var duel_md_btn := hud.find_child("CopyDuelMdBtn", true, false) as Button
	var rl_insp := hud.get_rl_inspector_panel()
	t.assert_not_null(duel_opt, "Wave 59: BatchDuelTargetOption present in World & Run batch card")
	t.assert_not_null(duel_btn, "Wave 59: BatchDuel5Btn present in World & Run batch card")
	t.assert_not_null(duel_md_btn, "Wave 59: CopyDuelMdBtn present in World & Run batch card")
	t.assert_not_null(rl_insp, "Wave 59: RlInspectorPanel present in Save & RL tab")
	main.set_controller("rl_compact_8_5_policy")
	main.invoke_bridge_method("stepTicks", [12])
	hud.refresh_from_diagnostics(main.get_diagnostics())
	if rl_insp != null:
		var insp_d := rl_insp.get_inspection()
		t.assert_true(bool(insp_d.get("is_rl_active", false)), "Wave 59: RlInspectorPanel reflects active RL policy")
		t.assert_eq((insp_d.get("obs", []) as Array).size(), 18, "Wave 59: RlInspectorPanel displays all 18 normalized inputs")
	var bad_duel: Dictionary = main.invoke_bridge_method("startBatchDuel", ["classical", "manual_teleop", [100], "nominal", ""])
	t.assert_false(bool(bad_duel.get("ok", true)), "Wave 59: startBatchDuel rejects manual_teleop opponent")
	var duel_start: Dictionary = main.invoke_bridge_method("startBatchDuel", ["classical", "rl_single_plush_policy", [100, 101], "nominal", "Test Duel"])
	t.assert_true(bool(duel_start.get("ok", false)), "Wave 59: startBatchDuel launches paired-CRN duel cleanly")
	for _dk in range(120):
		var dst: Dictionary = main.step_batch_sweep_budget(200)
		if not bool(dst.get("active", false)):
			break
	var duel_done: Dictionary = main.invoke_bridge_method("getBatchDuelState", [])
	t.assert_false(bool(duel_done.get("active", true)), "Wave 59: 2-seed paired-CRN duel completes within frame budget")
	t.assert_true(bool(duel_done.get("is_duel", false)), "Wave 59: getBatchDuelState reports is_duel=true")
	t.assert_eq(int(duel_done.get("completed_pairs", 0)), 2, "Wave 59: paired-CRN duel completed both seeds (100, 101)")
	t.assert_eq(int(duel_done.get("wins_b", 0)) + int(duel_done.get("ties", 0)) + int(duel_done.get("losses_b", 0)), 2, "Wave 59: W+T+L sums to completed_pairs")
	var duel_md := str(main.invoke_bridge_method("exportBatchDuelMarkdown", []))
	t.assert_contains(duel_md, "Paired-CRN Controller Duel", "Wave 59: duel Markdown carries honest paired-CRN header")
	t.assert_contains(duel_md, "rl_single_plush_policy", "Wave 59: duel Markdown names controller B")
	hud.refresh_from_diagnostics(main.get_diagnostics())

	# Wave 60: Browser-native binary STL download & canonical schemas/mission-log-v1.json JSONL export
	var exp_stl_btn := hud.find_child("ExportDeckStlBtn", true, false) as Button
	var exp_mlog_btn := hud.find_child("ExportMissionLogBtn", true, false) as Button
	t.assert_not_null(exp_stl_btn, "Wave 60: ExportDeckStlBtn present in Assembly & BOM drawer")
	t.assert_not_null(exp_mlog_btn, "Wave 60: ExportMissionLogBtn present in Save & RL drawer")
	var stl_b64 := str(main.invoke_bridge_method("exportDeckStlBase64", []))
	t.assert_gt(stl_b64.length(), 1000, "Wave 60: exportDeckStlBase64 returns non-empty binary STL payload")
	var stl_raw := Marshalls.base64_to_raw(stl_b64)
	var stl_chk := HardwareBridge.verify_stl_watertight(stl_raw)
	t.assert_true(bool(stl_chk.get("watertight", false)), "Wave 60: bridge exportDeckStlBase64 decodes to watertight binary STL")

	main.set_controller("classical")
	main.invoke_bridge_method("stepTicks", [36])
	var mlog_jsonl := str(main.invoke_bridge_method("exportMissionLogJsonl", []))
	var mlog_lines := mlog_jsonl.split("\n", false)
	t.assert_gt(mlog_lines.size(), 2, "Wave 60: exportMissionLogJsonl returns header + records")
	var hdr_parsed: Variant = JSON.parse_string(mlog_lines[0])
	t.assert_true(hdr_parsed is Dictionary, "Wave 60: mission-log-v1 header parses as JSON object")
	if hdr_parsed is Dictionary:
		var hd := hdr_parsed as Dictionary
		t.assert_eq(int(hd.get("v", 0)), 1, "Wave 60: mission-log header v == 1")
		t.assert_eq(str(hd.get("log", "")), "mission", "Wave 60: mission-log header log == 'mission'")
		t.assert_eq(str(hd.get("sensing", "")), "full", "Wave 60: mission-log header sensing == 'full'")
	var rec_parsed: Variant = JSON.parse_string(mlog_lines[1])
	t.assert_true(rec_parsed is Dictionary, "Wave 60: mission-log-v1 record parses as JSON object")
	if rec_parsed is Dictionary:
		var rd := rec_parsed as Dictionary
		t.assert_eq(int(rd.get("seq", -1)), 0, "Wave 60: first mission-log record has seq == 0")
		t.assert_eq((rd.get("white", []) as Array).size(), 8, "Wave 60: mission-log record has 8 reflectance bits")
		t.assert_eq((rd.get("tof", []) as Array).size(), 4, "Wave 60: mission-log record has 4 wall ToF slots")
		t.assert_eq((rd.get("enc", []) as Array).size(), 2, "Wave 60: mission-log record has 2 encoder count deltas")

	# Wave 63: Interactive ReplayTimelineBar + canonical schemas/mission-log-v1.json 3D replay import
	var imp_mlog_btn := hud.find_child("ImportMissionLogBtn", true, false) as Button
	var prev_ev_btn := hud.find_child("ReplayPrevEventBtn", true, false) as Button
	var next_ev_btn := hud.find_child("ReplayNextEventBtn", true, false) as Button
	var tl_bar: ReplayTimelineBar = hud.get_replay_timeline_bar()
	t.assert_not_null(imp_mlog_btn, "Wave 63: ImportMissionLogBtn present in Save & RL drawer")
	t.assert_not_null(prev_ev_btn, "Wave 63: ReplayPrevEventBtn present in ReplayScrubberBar")
	t.assert_not_null(next_ev_btn, "Wave 63: ReplayNextEventBtn present in ReplayScrubberBar")
	t.assert_not_null(tl_bar, "Wave 63: ReplayTimelineBar mounted inside ReplayScrubberBar")
	var bad_mlog_res: Dictionary = main.invoke_bridge_method("importMissionLogJsonl", ["{\"v\":2,\"log\":\"bad\"}\n{}"]) as Dictionary
	t.assert_false(bool(bad_mlog_res.get("ok", true)), "Wave 63: malformed mission-log-v1 JSONL is rejected atomically")
	var good_mlog_res: Dictionary = main.invoke_bridge_method("importMissionLogJsonl", [mlog_jsonl]) as Dictionary
	t.assert_true(bool(good_mlog_res.get("ok", false)), "Wave 63: canonical mission-log-v1 JSONL imports into 3D EKF replay cleanly")
	t.assert_eq(str(good_mlog_res.get("source_schema", "")), "mission-log-v1", "Wave 63: import reports source_schema == 'mission-log-v1'")
	var rep_diag_63: Dictionary = main.get_diagnostics()
	t.assert_true(bool(rep_diag_63.get("replay_active", false)), "Wave 63: importing mission-log-v1 activates ReplayScrubberBar")
	var rmarkers_63: Array = rep_diag_63.get("replay_markers", []) as Array
	var rspans_63: Array = rep_diag_63.get("replay_phase_spans", []) as Array
	t.assert_gt(rspans_63.size(), 0, "Wave 63: diagnostics include replay_phase_spans during active replay")
	t.assert_true(rmarkers_63 is Array, "Wave 63: diagnostics include replay_markers array")
	if tl_bar != null:
		var tl_sum: Dictionary = tl_bar.get_last_render_summary()
		t.assert_gt(int(tl_sum.get("frame_count", 0)), 1, "Wave 63: ReplayTimelineBar synced with imported mission-log frame count")
		t.assert_eq(int(tl_sum.get("phase_span_count", 0)), rspans_63.size(), "Wave 63: ReplayTimelineBar tracks phase spans")
	# Synthetic multi-phase mission-log-v1 import exercises lap/exchange/park markers & jumpReplayEvent
	var synth_mlog := "\n".join(PackedStringArray([
		"{\"v\":1,\"log\":\"mission\",\"sensing\":\"full\",\"start_pose\":[20.0,39.0,0.0]}",
		"{\"v\":1,\"seq\":0,\"t_s\":0.00,\"enc\":[0,0],\"gyro\":0.0,\"white\":[false,false,false,false,false,false,false,false],\"changes\":[],\"tof\":[null,null,null,null],\"obs\":{}}",
		"{\"v\":1,\"seq\":1,\"t_s\":0.05,\"enc\":[12,12],\"gyro\":0.0,\"white\":[false,false,false,false,false,false,false,false],\"changes\":[],\"tof\":[null,null,null,null],\"obs\":{\"flag_up\":true}}",
		"{\"v\":1,\"seq\":2,\"t_s\":0.10,\"enc\":[12,12],\"gyro\":0.0,\"white\":[false,false,false,false,false,false,false,false],\"changes\":[],\"tof\":[null,null,null,null],\"obs\":{\"checker_crossing\":true}}",
		"{\"v\":1,\"seq\":3,\"t_s\":0.15,\"enc\":[12,12],\"gyro\":0.0,\"white\":[false,false,false,false,false,false,false,false],\"changes\":[],\"tof\":[null,null,null,null],\"obs\":{\"checker_crossing\":true}}",
		"{\"v\":1,\"seq\":4,\"t_s\":0.20,\"enc\":[12,12],\"gyro\":0.0,\"white\":[false,false,false,false,false,false,false,false],\"changes\":[],\"tof\":[null,null,null,null],\"obs\":{\"checker_crossing\":true}}",
		"{\"v\":1,\"seq\":5,\"t_s\":0.25,\"enc\":[10,10],\"gyro\":0.0,\"white\":[false,false,false,false,false,false,false,false],\"changes\":[],\"tof\":[null,null,null,null],\"obs\":{\"at_pit_box\":true}}",
		"{\"v\":1,\"seq\":6,\"t_s\":0.30,\"enc\":[0,0],\"gyro\":0.0,\"white\":[false,false,false,false,false,false,false,false],\"changes\":[],\"tof\":[null,null,null,null],\"obs\":{\"exchange_done\":true}}",
		"{\"v\":1,\"seq\":7,\"t_s\":0.35,\"enc\":[10,10],\"gyro\":0.0,\"white\":[false,false,false,false,false,false,false,false],\"changes\":[],\"tof\":[null,null,null,null],\"obs\":{\"checker_crossing\":true}}",
		"{\"v\":1,\"seq\":8,\"t_s\":0.40,\"enc\":[10,10],\"gyro\":0.0,\"white\":[false,false,false,false,false,false,false,false],\"changes\":[],\"tof\":[null,null,null,null],\"obs\":{\"checker_crossing\":true}}",
		"{\"v\":1,\"seq\":9,\"t_s\":0.45,\"enc\":[5,5],\"gyro\":0.0,\"white\":[false,false,false,false,false,false,false,false],\"changes\":[],\"tof\":[null,null,null,null],\"obs\":{\"in_assigned_box\":true}}",
	])) + "\n"
	var synth_res: Dictionary = main.invoke_bridge_method("importMissionLogJsonl", [synth_mlog]) as Dictionary
	t.assert_true(bool(synth_res.get("ok", false)), "Wave 63: synthetic full-lifecycle mission-log-v1 imports cleanly")
	t.assert_eq(str(synth_res.get("final_phase", "")), "DONE", "Wave 63: supervisor transitions reach DONE on complete mission-log-v1")
	t.assert_eq(int(synth_res.get("laps", 0)), 3, "Wave 63: supervisor tracks 3 completed laps from checker_crossing obs")
	var jmp_res: Dictionary = main.invoke_bridge_method("jumpReplayEvent", [1]) as Dictionary
	t.assert_true(bool(jmp_res.get("ok", false)) and int(jmp_res.get("replay_index", 0)) > 0, "Wave 63: jumpReplayEvent advances to first timeline milestone marker")
	main.set_replay_active(false)

	# Wave 64: Complete browser-native 3-part printable STL fabrication pack (Deck + Caster Riser + Scoop Bracket)
	var exp_riser_btn := hud.find_child("ExportCasterRiserStlBtn", true, false) as Button
	var exp_scoop_btn := hud.find_child("ExportScoopBracketStlBtn", true, false) as Button
	t.assert_not_null(exp_riser_btn, "Wave 64: ExportCasterRiserStlBtn present in Assembly & BOM drawer")
	t.assert_not_null(exp_scoop_btn, "Wave 64: ExportScoopBracketStlBtn present in Assembly & BOM drawer")
	var riser_b64 := str(main.invoke_bridge_method("exportCasterRiserStlBase64", []))
	var scoop_b64 := str(main.invoke_bridge_method("exportScoopBracketStlBase64", []))
	t.assert_gt(riser_b64.length(), 400, "Wave 64: exportCasterRiserStlBase64 returns non-empty binary STL")
	t.assert_gt(scoop_b64.length(), 400, "Wave 64: exportScoopBracketStlBase64 returns non-empty binary STL")
	var riser_chk := HardwareBridge.verify_stl_watertight(Marshalls.base64_to_raw(riser_b64))
	var scoop_chk := HardwareBridge.verify_stl_watertight(Marshalls.base64_to_raw(scoop_b64))
	t.assert_true(bool(riser_chk.get("watertight", false)), "Wave 64: browser rear_caster_riser.stl is watertight closed 2-manifold")
	t.assert_true(bool(scoop_chk.get("watertight", false)), "Wave 64: browser scoop_mount_bracket.stl is watertight closed 2-manifold")

	# Wave 65: Interactive Workbench Calibration Overrides (Bench Fit editor + caliper-bench/1 export round-trip)
	var bench_tog := hud.find_child("BenchCalToggleBtn", true, false) as Button
	var bench_panel := hud.find_child("BenchCalPanel", true, false) as VBoxContainer
	var bench_wheel_sp := hud.find_child("BenchWheelDiaSpin", true, false) as SpinBox
	var bench_mu_sp := hud.find_child("BenchMuSpin", true, false) as SpinBox
	var bench_apply_btn := hud.find_child("ApplyBenchFitBtn", true, false) as Button
	var bench_exp_btn := hud.find_child("ExportBenchJsonBtn", true, false) as Button
	var bench_rst_btn := hud.find_child("ResetBenchNominalBtn", true, false) as Button
	t.assert_not_null(bench_tog, "Wave 65: BenchCalToggleBtn present in Swap Parts drawer")
	t.assert_not_null(bench_panel, "Wave 65: BenchCalPanel present in Swap Parts drawer")
	t.assert_false(bench_panel.visible, "Wave 65: BenchCalPanel starts collapsed by default")
	t.assert_not_null(bench_wheel_sp, "Wave 65: BenchWheelDiaSpin present")
	t.assert_not_null(bench_mu_sp, "Wave 65: BenchMuSpin present")
	t.assert_not_null(bench_apply_btn, "Wave 65: ApplyBenchFitBtn present")
	t.assert_not_null(bench_exp_btn, "Wave 65: ExportBenchJsonBtn present")
	t.assert_not_null(bench_rst_btn, "Wave 65: ResetBenchNominalBtn present")
	var bench_json_str := str(main.invoke_bridge_method("exportCaliperBenchJson", []))
	var bench_parsed := HardwareBridge.parse_caliper_or_bench_json(bench_json_str)
	t.assert_true(bool(bench_parsed.get("ok", false)), "Wave 65: exportCaliperBenchJson round-trips cleanly through parse_caliper_or_bench_json")
	t.assert_eq(str(bench_parsed.get("schema", "")), "caliper-bench/1", "Wave 65: exported bench JSON uses schema caliper-bench/1")
	if bench_wheel_sp != null and bench_mu_sp != null and bench_apply_btn != null and bench_rst_btn != null:
		bench_wheel_sp.value = 80.4
		bench_mu_sp.value = 0.42
		bench_apply_btn.pressed.emit()
		var after_cal: Dictionary = main.get_diagnostics().get("robot_config", {})
		t.assert_near(float(after_cal.get("wheel_diameter_mm", 0.0)), 80.4, 0.05, "Wave 65: ApplyBenchFitBtn applies custom wheel OD to RobotConfig")
		t.assert_near(float(after_cal.get("surface_mu", 0.0)), 0.42, 0.01, "Wave 65: ApplyBenchFitBtn applies custom surface_mu to RobotConfig")
		bench_rst_btn.pressed.emit()
		var after_rst: Dictionary = main.get_diagnostics().get("robot_config", {})
		t.assert_near(float(after_rst.get("wheel_diameter_mm", 0.0)), 80.0, 0.05, "Wave 65: ResetBenchNominalBtn restores wheel OD to nominal 80.0 mm")
		t.assert_near(float(after_rst.get("surface_mu", 0.0)), 0.35, 0.01, "Wave 65: ResetBenchNominalBtn restores surface_mu to nominal 0.35")

	main.reset_build_layout()
	main.set_build_mode(false)
	main.apply_url_params({"world": "world-ccw-line-sq-adv-align", "seed": "100", "obs": "single_plush", "ctrl": "classical", "profile": "baseline_190", "cam": "orbit", "speed": "1"})

	# Wave 75: Live 2D Parametric CAD Deck Blueprint Preview inside Assembly & BOM tab
	var bp_panel := hud.get_deck_blueprint_panel()
	t.assert_not_null(bp_panel, "Wave 75: DeckBlueprintPanel mounted in Assembly & BOM tab")
	main.set_active_drawer("assembly")
	await t.tree.process_frame
	if bp_panel != null:
		var bp_sq := bp_panel.get_blueprint_summary()
		t.assert_eq(str(bp_sq.get("chassis_id", "")), "square_10in", "Wave 75: blueprint starts synced with baseline square_10in")
		t.assert_near(float(bp_sq.get("width_mm", 0.0)), 254.0, 0.2, "Wave 75: baseline deck width is 254.0 mm")
		t.assert_near(float(bp_sq.get("track_mm", 0.0)), 190.0, 0.2, "Wave 75: baseline track width is 190.0 mm")
		t.assert_near(float(bp_sq.get("caster_riser_mm", 0.0)), 6.905, 0.02, "Wave 75: baseline caster riser height is 6.905 mm")
		t.assert_gt(float(bp_sq.get("min_ligament_mm", 0.0)), 4.0, "Wave 75: baseline hole ligament >= 4.0 mm")
		t.assert_false(bool(bp_sq.get("all_checks_pass", true)), "Wave 75: 190 mm track fails motor-gap check cleanly on blueprint")
		t.assert_near(float(bp_sq.get("calibration_bar_mm", 0.0)), 100.0, 1e-4, "Wave 75: blueprint includes 100 mm calibration bar")
		t.assert_contains(str(bp_sq.get("synthetic_notice", "")), "SYNTHETIC / UNMEASURED", "Wave 75: blueprint includes honest synthetic/unmeasured notice")
		var hk_sq: Dictionary = bp_sq.get("hole_kind_counts", {}) as Dictionary
		t.assert_eq(int(hk_sq.get("estop", 0)), 1, "Wave 75: blueprint tags E-stop bore")
		t.assert_gt(int(hk_sq.get("motor", 0)), 0, "Wave 75: blueprint tags motor bracket holes")
		t.assert_gt(int(hk_sq.get("caster", 0)), 0, "Wave 75: blueprint tags rear caster holes")
		t.assert_gt(int(hk_sq.get("pico", 0)), 0, "Wave 75: blueprint tags Pico 2 standoff holes")

		# Swap to compact 8.5 in round + scoop @ 202 mm -> blueprint refreshes dynamically to PASS
		main.apply_robot_patch({"chassis_id": "round_8_5in", "mechanism_id": "compliant_roller_scoop", "track_mm": 202.0})
		await t.tree.process_frame
		var bp_r85: Dictionary = main.invoke_bridge_method("getDeckBlueprintSummary", []) as Dictionary
		t.assert_eq(str(bp_r85.get("chassis_id", "")), "round_8_5in", "Wave 75: blueprint refreshes dynamically to round_8_5in")
		t.assert_eq(str(bp_r85.get("chassis_shape", "")), "round", "Wave 75: blueprint reflects round outer contour")
		t.assert_near(float(bp_r85.get("width_mm", 0.0)), 215.9, 0.2, "Wave 75: round_8_5in deck width updates to 215.9 mm")
		t.assert_near(float(bp_r85.get("track_mm", 0.0)), 202.0, 0.2, "Wave 75: track width updates to 202.0 mm")
		t.assert_true(bool(bp_r85.get("all_checks_pass", false)), "Wave 75: round_8_5in @ 202 mm passes all fit checks on blueprint")
		t.assert_true(bool(bp_r85.get("has_pickup", false)), "Wave 75: blueprint renders front intake cutout for compliant_roller_scoop")
		t.assert_gt(int(bp_r85.get("outer_vertex_count", 0)), 30, "Wave 75: round deck emits smooth multi-vertex arc contour")

		# Switch mechanism to none_race_only -> intake cutout & skid holes clear dynamically
		main.apply_robot_patch({"mechanism_id": "none_race_only"})
		await t.tree.process_frame
		var bp_race := bp_panel.get_blueprint_summary()
		t.assert_false(bool(bp_race.get("has_pickup", true)), "Wave 75: blueprint removes intake cutout under none_race_only")
		t.assert_eq(int((bp_race.get("hole_kind_counts", {}) as Dictionary).get("skid", 0)), 0, "Wave 75: blueprint removes front skid holes under none_race_only")

		# Wave 75 edge cases: cache invalidation on hub_offset_mm & negative caster riser on 60mm_high_grip
		main.apply_robot_patch({"chassis_id": "round_8_5in", "mechanism_id": "compliant_roller_scoop", "track_mm": 202.0, "wheel_id": "60mm_high_grip"})
		await t.tree.process_frame
		var bp_w60 := bp_panel.get_blueprint_summary()
		t.assert_lt(float(bp_w60.get("caster_riser_mm", 1.0)), 0.0, "Wave 75: 60mm_high_grip yields negative caster riser height")
		t.assert_false(bool(bp_w60.get("caster_riser_pass", true)), "Wave 75: negative caster riser marks caster_riser_pass=false")
		t.assert_false(bool(bp_w60.get("all_checks_pass", true)), "Wave 75: negative caster riser marks all_checks_pass=false")
		main.apply_robot_patch({"wheel_id": "80mm_rubber", "track_mm": 202.0, "hub_offset_mm": 30.0})
		await t.tree.process_frame
		var bp_hub := bp_panel.get_blueprint_summary()
		t.assert_false(bool(bp_hub.get("motor_gap_pass", true)), "Wave 75: hub_offset_mm change invalidates blueprint cache and updates motor_gap_pass")

		# Wave 75 interactive _gui_input: hover hole, click-select/deselect hole, canvas grid toggle, header non-toggle, mouse exit
		main.apply_robot_patch({"wheel_id": "80mm_rubber", "track_mm": 202.0, "hub_offset_mm": 21.1})
		await t.tree.process_frame
		bp_panel.queue_redraw()
		await t.tree.process_frame
		var bp_int := bp_panel.get_blueprint_summary()
		var s_idx := int(bp_int.get("sample_hole_index", -1))
		t.assert_true(s_idx >= 0, "Wave 75: blueprint exposes valid sample_hole_index for interaction")
		var s_local := bp_panel.get_hole_local_position(s_idx)
		var ev_move := InputEventMouseMotion.new()
		ev_move.position = s_local
		bp_panel._gui_input(ev_move)
		t.assert_eq(int(bp_panel.get_blueprint_summary().get("hovered_hole_index", -1)), s_idx, "Wave 75: mouse hover over hole highlights matching hole index")
		var ev_click_h := InputEventMouseButton.new()
		ev_click_h.button_index = MOUSE_BUTTON_LEFT
		ev_click_h.pressed = true
		ev_click_h.position = s_local
		bp_panel._gui_input(ev_click_h)
		t.assert_eq(int(bp_panel.get_blueprint_summary().get("selected_hole_index", -1)), s_idx, "Wave 75: left-click on hole selects matching hole index")
		# Swapping mechanism clears stale hole selection
		main.apply_robot_patch({"mechanism_id": "none_race_only"})
		await t.tree.process_frame
		t.assert_eq(int(bp_panel.get_blueprint_summary().get("selected_hole_index", -2)), -1, "Wave 75: swapping mechanism resets stale selected_hole_index")
		# Clicking inside empty canvas toggles grid; clicking header does NOT toggle grid
		var grid_before := bool(bp_panel.get_blueprint_summary().get("show_grid", true))
		var ev_click_hdr := InputEventMouseButton.new()
		ev_click_hdr.button_index = MOUSE_BUTTON_LEFT
		ev_click_hdr.pressed = true
		ev_click_hdr.position = Vector2(20.0, 8.0)
		bp_panel._gui_input(ev_click_hdr)
		t.assert_eq(bool(bp_panel.get_blueprint_summary().get("show_grid", true)), grid_before, "Wave 75: clicking header outside canvas does not toggle grid")
		var ev_click_cv := InputEventMouseButton.new()
		ev_click_cv.button_index = MOUSE_BUTTON_LEFT
		ev_click_cv.pressed = true
		ev_click_cv.position = Vector2(18.0, 42.0)
		bp_panel._gui_input(ev_click_cv)
		t.assert_eq(bool(bp_panel.get_blueprint_summary().get("show_grid", true)), not grid_before, "Wave 75: clicking empty canvas toggles blueprint grid")
		bp_panel.set_show_grid(true)
		bp_panel._notification(Control.NOTIFICATION_MOUSE_EXIT)
		t.assert_eq(int(bp_panel.get_blueprint_summary().get("hovered_hole_index", -2)), -1, "Wave 75: NOTIFICATION_MOUSE_EXIT clears hovered hole")

		# Wave 80: Interactive 2D Blueprint Click-to-Measure, Physical-Footprint Overlays & Tolerance Summary
		main.apply_robot_patch({"chassis_id": "round_8_5in", "mechanism_id": "compliant_roller_scoop", "track_mm": 202.0, "wheel_id": "80mm_rubber", "hub_offset_mm": 21.1})
		await t.tree.process_frame
		bp_panel.queue_redraw()
		await t.tree.process_frame
		var bp_80_init: Dictionary = main.invoke_bridge_method("getDeckBlueprintSummary", []) as Dictionary
		var tol_80: Dictionary = bp_80_init.get("tolerance_checks", {}) as Dictionary
		t.assert_eq(str(tol_80.get("overall_status", "")), "PASS", "Wave 80: round_8_5in @ 202mm passes all blueprint tolerance checks")
		t.assert_gt(float(tol_80.get("edge_ligament_mm", 0.0)), 2.5, "Wave 80: tolerance summary tracks hole-to-edge ligament > 2.5 mm")
		t.assert_gt(float(tol_80.get("hole_ligament_mm", 0.0)), 2.0, "Wave 80: tolerance summary tracks hole-to-hole ligament > 2.0 mm")
		t.assert_gt(float(tol_80.get("sizing_box_margin_mm", 0.0)), 30.0, "Wave 80: 8.5 in round deck has > 30 mm margin inside 254 mm box")
		# Toggle physical-footprint overlays & measure mode via JS bridge
		var opts_80: Dictionary = main.invoke_bridge_method("setDeckBlueprintOptions", [{"measure_mode": true, "show_motor_bodies": true, "show_sizing_box": true, "show_wheel_sweep": true}]) as Dictionary
		t.assert_true(bool(opts_80.get("ok", false)), "Wave 80: setDeckBlueprintOptions toggles physical envelopes & measure mode")
		var bp_80_opt: Dictionary = opts_80.get("summary", {}) as Dictionary
		t.assert_true(bool(bp_80_opt.get("measure_mode", false)), "Wave 80: measure_mode active")
		t.assert_true(bool(bp_80_opt.get("show_motor_bodies", false)), "Wave 80: motor bodies envelope active")
		t.assert_true(bool(bp_80_opt.get("show_sizing_box", false)), "Wave 80: 254 mm sizing-box boundary active")
		# Real _gui_input click-to-measure across two distinct holes
		bp_panel.queue_redraw()
		await t.tree.process_frame
		var idx_a80 := int(bp_panel.get_blueprint_summary().get("sample_hole_index", -1))
		var idx_b80 := int(bp_panel.get_blueprint_summary().get("sample_hole_b_index", -1))
		t.assert_true(idx_a80 >= 0 and idx_b80 >= 0 and idx_a80 != idx_b80, "Wave 80: blueprint provides two distinct sample holes for click-to-measure")
		var ev_m1 := InputEventMouseButton.new()
		ev_m1.button_index = MOUSE_BUTTON_LEFT
		ev_m1.pressed = true
		ev_m1.position = bp_panel.get_hole_local_position(idx_a80)
		bp_panel._gui_input(ev_m1)
		var ev_m2 := InputEventMouseButton.new()
		ev_m2.button_index = MOUSE_BUTTON_LEFT
		ev_m2.pressed = true
		ev_m2.position = bp_panel.get_hole_local_position(idx_b80)
		bp_panel._gui_input(ev_m2)
		var meas_80: Dictionary = bp_panel.get_blueprint_summary().get("measurement", {}) as Dictionary
		t.assert_true(bool(meas_80.get("active", false)), "Wave 80: clicking two holes in measure mode activates measurement callout")
		t.assert_eq(str(meas_80.get("kind", "")), "hole_to_hole", "Wave 80: click-to-measure snaps both endpoints to holes (hole_to_hole)")
		t.assert_gt(float(meas_80.get("center_dist_mm", 0.0)), 10.0, "Wave 80: hole-to-hole center distance > 10 mm")
		t.assert_lt(float(meas_80.get("ligament_mm", 999.0)), float(meas_80.get("center_dist_mm", 0.0)), "Wave 80: edge-to-edge ligament subtracts both hole radii")
		# Programmatic point-to-point & invalid hole rejection + clear
		var p2p_80 := bp_panel.measure_points_mm(Vector2(-30.0, 0.0), Vector2(30.0, 80.0))
		t.assert_true(bool(p2p_80.get("ok", false)), "Wave 80: point-to-point measurement succeeds")
		t.assert_near(float((p2p_80.get("measurement", {}) as Dictionary).get("center_dist_mm", 0.0)), 100.0, 0.2, "Wave 80: 60-80-100 mm point-to-point distance exact")
		var bad_mh: Dictionary = main.invoke_bridge_method("measureDeckBlueprintHoles", [0, 0]) as Dictionary
		t.assert_false(bool(bad_mh.get("ok", true)), "Wave 80: measureDeckBlueprintHoles rejects identical hole indices")
		var ok_mh: Dictionary = main.invoke_bridge_method("measureDeckBlueprintHoles", [idx_a80, idx_b80]) as Dictionary
		t.assert_true(bool(ok_mh.get("ok", false)), "Wave 80: measureDeckBlueprintHoles succeeds via bridge")
		var tol_lbl_80 := hud.find_child("BlueprintToleranceLabel", true, false) as Label
		t.assert_not_null(tol_lbl_80, "Wave 80: BlueprintToleranceLabel mounted in Assembly & BOM")
		if tol_lbl_80 != null:
			t.assert_contains(tol_lbl_80.text, "Tol PASS", "Wave 80: tolerance label summarizes PASS status")
			t.assert_contains(tol_lbl_80.text, "synthetic", "Wave 80: tolerance label preserves honest synthetic template disclaimer")
		var clr_m80: Dictionary = main.invoke_bridge_method("clearDeckBlueprintMeasurement", []) as Dictionary
		t.assert_true(bool(clr_m80.get("ok", false)) and not bool(((clr_m80.get("summary", {}) as Dictionary).get("measurement", {}) as Dictionary).get("active", true)), "Wave 80: clearDeckBlueprintMeasurement clears active dimension line")
		# Wave 81b hardening: same-hole double-click ignored, empty-canvas point-to-point does not toggle grid, immediate transform update & wide-track sizing-box margin consistency
		var pre_sb_pos: Array = bp_panel.get_blueprint_summary().get("sample_hole_global_pos", []) as Array
		var sb_off_res: Dictionary = main.invoke_bridge_method("setDeckBlueprintOptions", [{"measure_mode": true, "show_sizing_box": false}]) as Dictionary
		var post_sb_pos: Array = ((sb_off_res.get("summary", {}) as Dictionary).get("sample_hole_global_pos", []) as Array)
		t.assert_true(pre_sb_pos.size() == 2 and post_sb_pos.size() == 2 and (absf(float(pre_sb_pos[0]) - float(post_sb_pos[0])) > 0.2 or absf(float(pre_sb_pos[1]) - float(post_sb_pos[1])) > 0.2), "Wave 81b: setDeckBlueprintOptions immediately updates hole coordinates without stale frame lag")
		var ev_dup1 := InputEventMouseButton.new()
		ev_dup1.button_index = MOUSE_BUTTON_LEFT
		ev_dup1.pressed = true
		ev_dup1.position = bp_panel.get_hole_local_position(idx_a80)
		bp_panel._gui_input(ev_dup1)
		bp_panel._gui_input(ev_dup1)
		var meas_dup: Dictionary = bp_panel.get_blueprint_summary().get("measurement", {}) as Dictionary
		t.assert_false(bool(meas_dup.get("active", true)), "Wave 81b: clicking the same hole twice in measure mode does not create a degenerate 0 mm measurement")
		t.assert_true(bool(meas_dup.get("has_a", false)) and not bool(meas_dup.get("has_b", true)), "Wave 81b: same-hole click retains anchor A waiting for distinct B")
		bp_panel.clear_measurement()
		var grid_before_p2p := bool(bp_panel.get_blueprint_summary().get("show_grid", true))
		var cv_rect_81b: Array = bp_panel.get_blueprint_summary().get("canvas_global_rect", [0.0, 0.0, 100.0, 100.0]) as Array
		var g_bp_rect := bp_panel.get_global_rect()
		var cv_loc_x := float(cv_rect_81b[0]) - g_bp_rect.position.x
		var cv_loc_y := float(cv_rect_81b[1]) - g_bp_rect.position.y
		var ev_pt1 := InputEventMouseButton.new()
		ev_pt1.button_index = MOUSE_BUTTON_LEFT
		ev_pt1.pressed = true
		ev_pt1.position = Vector2(cv_loc_x + 14.0, cv_loc_y + 24.0)
		var ev_pt2 := InputEventMouseButton.new()
		ev_pt2.button_index = MOUSE_BUTTON_LEFT
		ev_pt2.pressed = true
		ev_pt2.position = Vector2(cv_loc_x + float(cv_rect_81b[2]) - 14.0, cv_loc_y + 24.0)
		bp_panel._gui_input(ev_pt1)
		bp_panel._gui_input(ev_pt2)
		var bp_after_p2p := bp_panel.get_blueprint_summary()
		t.assert_eq(bool(bp_after_p2p.get("show_grid", false)), grid_before_p2p, "Wave 81b: empty-canvas clicks in measure mode do not toggle grid")
		var m_p2p_gui: Dictionary = bp_after_p2p.get("measurement", {}) as Dictionary
		t.assert_true(bool(m_p2p_gui.get("active", false)) and str(m_p2p_gui.get("kind", "")) == "point_to_point", "Wave 81b: clicking two empty points in measure mode produces point_to_point distance")
		t.assert_gt(float(m_p2p_gui.get("center_dist_mm", 0.0)), 20.0, "Wave 81b: GUI point-to-point distance > 20 mm")
		# Wide track exceeding 254 mm outer wheel span -> sizing_box_pass=false AND sizing_box_margin_mm < 0
		var cfg_wide := RobotConfig.default_config(null)
		cfg_wide.apply_patch({"chassis_id": "round_8_5in", "mechanism_id": "none_race_only", "track_mm": 250.0, "wheel_id": "80mm_rubber"})
		var g_wide := HardwareBridge.build_deck_geometry(cfg_wide)
		var tol_wide: Dictionary = g_wide.get("tolerance_checks", {}) as Dictionary
		t.assert_false(bool(tol_wide.get("sizing_box_pass", true)), "Wave 81b: 250mm track + 13.5mm wheel fails 254mm sizing box")
		t.assert_lt(float(tol_wide.get("sizing_box_margin_mm", 99.0)), 0.0, "Wave 81b: sizing_box_margin_mm is negative when outer wheel span exceeds 254mm")
		t.assert_false(bool(g_wide.get("has_pickup", true)), "Wave 81b: none_race_only blueprint omits front pickup cutout")
		main.invoke_bridge_method("clearDeckBlueprintMeasurement", [])
		main.invoke_bridge_method("setDeckBlueprintOptions", [{"measure_mode": false, "show_motor_bodies": false, "show_sizing_box": false, "show_wheel_sweep": true}])

		# Wave 73 replay EKF consistency: minimap/diagnostics/set_overlay_flags stay synced to active replay frame and restore on exit
		main.set_active_drawer("")
		main.set_minimap_enabled(true)
		var rep_payload := {
			"schema": "arena-sim/replay/1",
			"frames": [
				{"time_s": 0.0, "pose_in": [20.0, 39.0, 0.0], "ekf_pose_in": [21.5, 38.2, 0.05], "phase": "ENTER", "laps": 0, "score_total": 10},
				{"time_s": 0.5, "pose_in": [34.0, 39.0, 0.0], "ekf_pose_in": [35.4, 38.6, 0.02], "phase": "LAP", "laps": 0, "score_total": 35},
			],
		}
		var imp_rep: Dictionary = main.import_replay_json(JSON.stringify(rep_payload))
		t.assert_true(bool(imp_rep.get("ok", false)), "Wave 73: import_replay_json enters replay mode cleanly")
		main.scrub_replay_index(0)
		main.set_overlay_flags({"ekf_ghost": false})
		var d_rep: Dictionary = main.get_diagnostics()
		var rep_ekf_diag: Array = d_rep.get("ekf_pose_in", [0.0, 0.0, 0.0]) as Array
		var mm_rep: Dictionary = d_rep.get("minimap_data", {}) as Dictionary
		var mm_ekf: Array = mm_rep.get("ekf_pose", [0.0, 0.0, 0.0]) as Array
		t.assert_near(float(rep_ekf_diag[0]), 21.5, 0.05, "Wave 73: replay diagnostics ekf_pose_in tracks scrubbed frame 0 (not stale live pose)")
		t.assert_near(float(mm_ekf[0]), 21.5, 0.15, "Wave 73: replay minimap ekf_pose tracks scrubbed frame 0 (not stale live pose)")
		main.set_replay_active(false)
		main.set_overlay_flags({"ekf_ghost": true})
		main.set_minimap_enabled(false)

		# Restore baseline after blueprint & replay checks
		main.apply_url_params({"world": "world-ccw-line-sq-adv-align", "seed": "100", "obs": "single_plush", "ctrl": "classical", "profile": "baseline_190", "cam": "orbit", "speed": "1"})
		main.set_active_drawer("")

	# Wave 24 UX: LiveModePill cockpit telemetry auto-shows in Manual Drive & Walk Camera, hides in Autonomous Orbit and Mobile Touch
	var mode_pill := hud.find_child("LiveModePill", true, false) as PanelContainer
	var mode_pill_lbl := hud.find_child("LiveModePillLabel", true, false) as Label
	t.assert_not_null(mode_pill, "LiveModePill present in HUD")
	t.assert_not_null(mode_pill_lbl, "LiveModePillLabel present in HUD")
	if mode_pill != null and mode_pill_lbl != null:
		main.apply_preset("run_match")
		t.assert_false(mode_pill.visible, "LiveModePill stays hidden during autonomous Orbit Run Match")
		main.apply_preset("drive_manually")
		t.assert_true(mode_pill.visible, "LiveModePill appears in Manual Drive mode")
		t.assert_contains(mode_pill_lbl.text, "MANUAL DRIVE", "LiveModePill shows MANUAL DRIVE telemetry")
		t.assert_contains(mode_pill_lbl.text, "Lift:", "LiveModePill shows fork lift height in mm")
		t.assert_contains(mode_pill_lbl.text, "Gate:", "LiveModePill shows 54 mm gate state")
		t.assert_contains(mode_pill_lbl.text, "Carry:", "Wave 27: LiveModePill shows live tire carry status in Manual Drive")
		# Wave 27: LiveModePill shows Onboard FPV telemetry & AprilTag lock readout in Onboard camera
		main.apply_preset("run_match")
		main.set_camera_mode("onboard")
		t.assert_true(mode_pill.visible, "Wave 27: LiveModePill appears in Onboard FPV camera mode")
		t.assert_contains(mode_pill_lbl.text, "ONBOARD FPV", "Wave 27: LiveModePill shows ONBOARD FPV telemetry")
		t.assert_contains(mode_pill_lbl.text, "Tag:", "Wave 27: LiveModePill shows AprilTag lock readout in Onboard FPV")
		var d_fpv: Dictionary = main.get_diagnostics()
		t.assert_true(d_fpv.get("camera_read", null) is Dictionary, "Wave 27: diagnostics exposes camera_read dictionary")
		var cr_fpv: Dictionary = d_fpv.get("camera_read", {})
		t.assert_true(cr_fpv.has("tag_visible") and cr_fpv.has("tag_id") and cr_fpv.has("tag_range_in"), "Wave 27: camera_read includes tag_visible/tag_id/tag_range_in")
		# Synthetic AprilTag lock check on HUD pill
		var lock_diag: Dictionary = d_fpv.duplicate(true)
		lock_diag["camera_read"] = {"tag_visible": true, "tag_id": 2, "tag_range_in": 18.4, "flag_visible": false, "flag_up": false}
		hud.refresh_from_diagnostics(lock_diag)
		t.assert_contains(mode_pill_lbl.text, "ID #2 (18.4 in)", "Wave 27: Onboard FPV pill displays locked AprilTag ID and range")
		main.set_camera_mode("walk")
		t.assert_true(mode_pill.visible, "LiveModePill remains visible in Walk Camera")
		t.assert_contains(mode_pill_lbl.text, "WORKSHOP WALK", "LiveModePill shows WORKSHOP WALK controls in Walk Camera")
		hud.set_touch_controls_forced(true)
		hud.refresh_from_diagnostics(main.get_diagnostics())
		t.assert_false(mode_pill.visible, "LiveModePill auto-hides when mobile touch controls are visible")
		hud.set_touch_controls_forced(false)
		main.apply_preset("run_match")
		t.assert_false(mode_pill.visible, "LiveModePill hides again upon returning to autonomous Run Match")

	# Wave 78: Reference Ghost Run Comparison & Split-Delta Overlay (OFF at boot, persists across reset, live & replay split-delta)
	var d_w78_boot: Dictionary = main.get_diagnostics()
	t.assert_false(bool(d_w78_boot.get("reference_ghost_pinned", true)), "Wave 78: reference_ghost_pinned is false at boot")
	t.assert_false(bool(d_w78_boot.get("reference_ghost_visible", true)), "Wave 78: reference_ghost_visible is false at boot")
	t.assert_false(bool((d_w78_boot.get("overlay_flags", {}) as Dictionary).get("reference_ghost", true)), "Wave 78: overlay_flags.reference_ghost is false at boot")
	var btn_pin_rg := hud.find_child("PinRefGhostBtn", true, false) as Button
	var btn_tog_rg := hud.find_child("ToggleRefGhostBtn", true, false) as Button
	var btn_clr_rg := hud.find_child("ClearRefGhostBtn", true, false) as Button
	var lbl_rg_delta := hud.find_child("RefGhostDeltaLabel", true, false) as RichTextLabel
	var btn_rep_pin := hud.find_child("ReplayPinRefBtn", true, false) as Button
	var chk_rg_ov := hud.find_child("OverlayChk_reference_ghost", true, false) as CheckBox
	t.assert_not_null(btn_pin_rg, "Wave 78: PinRefGhostBtn present in Pit-Wall World & Run")
	t.assert_not_null(btn_tog_rg, "Wave 78: ToggleRefGhostBtn present in Pit-Wall World & Run")
	t.assert_not_null(btn_clr_rg, "Wave 78: ClearRefGhostBtn present in Pit-Wall World & Run")
	t.assert_not_null(lbl_rg_delta, "Wave 78: RefGhostDeltaLabel present in Pit-Wall World & Run")
	t.assert_not_null(btn_rep_pin, "Wave 78: ReplayPinRefBtn present in ReplayScrubberBar")
	t.assert_not_null(chk_rg_ov, "Wave 78: OverlayChk_reference_ghost checkbox present")
	var vis_unpinned: Dictionary = main.invoke_bridge_method("setReferenceGhostVisible", [true]) as Dictionary
	t.assert_false(bool(vis_unpinned.get("ok", true)), "Wave 78: enabling reference ghost before pinning rejects cleanly")
	# Import a multi-frame replay with contact & clearance metadata, then pin it as Reference Ghost
	var ref_replay_78 := {
		"schema": "arena-sim/replay/1",
		"meta": {
			"world_id": "world-ccw-line-sq-adv-align",
			"seed": 100,
			"controller_mode": "classical",
			"chassis_id": "square_10in",
			"min_wall_clearance_in": 0.45,
			"min_veh_clearance_in": 0.30,
		},
		"frames": [
			{"time_s": 0.0, "pose_in": [19.5, 39.0, 0.0], "phase": "WAIT_START", "laps": 0, "score_total": 0, "wall_contact": false, "vehicle_contact": false},
			{"time_s": 0.5, "pose_in": [34.0, 26.0, -0.5], "phase": "ENTER", "laps": 0, "score_total": 35, "wall_contact": false, "vehicle_contact": false},
			{"time_s": 1.0, "pose_in": [52.0, 12.0, 0.0], "phase": "LAP", "laps": 1, "score_total": 110, "wall_contact": false, "vehicle_contact": true},
			{"time_s": 1.5, "pose_in": [72.0, 12.0, 0.0], "phase": "DONE", "laps": 3, "score_total": 365, "wall_contact": false, "vehicle_contact": false},
		],
	}
	var imp_78: Dictionary = main.invoke_bridge_method("importReplayJson", [JSON.stringify(ref_replay_78)]) as Dictionary
	t.assert_true(bool(imp_78.get("ok", false)), "Wave 78: imported replay ready to pin as reference ghost")
	var pin_78: Dictionary = main.invoke_bridge_method("pinReferenceGhost", ["Baseline Ref"]) as Dictionary
	t.assert_true(bool(pin_78.get("ok", false)), "Wave 78: pinReferenceGhost pins imported replay cleanly")
	t.assert_eq(str(pin_78.get("label", "")), "Baseline Ref", "Wave 78: pinReferenceGhost stores custom label")
	var cmp_78_rep: Dictionary = main.invoke_bridge_method("getReferenceGhostComparison", []) as Dictionary
	t.assert_true(bool(cmp_78_rep.get("pinned", false)) and bool(cmp_78_rep.get("visible", false)), "Wave 78: pinned reference ghost activates overlay and comparison state")
	t.assert_eq(int(cmp_78_rep.get("ref_score_total", 0)), 365, "Wave 78: reference ghost records ref_score_total=365")
	t.assert_eq(int(cmp_78_rep.get("ref_total_contacts", 0)), 1, "Wave 78: reference ghost records contact count=1")
	t.assert_near(float(cmp_78_rep.get("ref_min_wall_in", -1.0)), 0.45, 1e-3, "Wave 78: reference ghost preserves min_wall_clearance_in")
	t.assert_near(float(cmp_78_rep.get("ref_min_veh_in", -1.0)), 0.30, 1e-3, "Wave 78: reference ghost preserves min_veh_clearance_in")
	# Exit replay without reset -> live replay buffer & contact counts are restored uncontaminated by imported replay
	main.set_replay_active(false)
	var live_after_exit: Dictionary = main.invoke_bridge_method("getReferenceGhostComparison", []) as Dictionary
	t.assert_eq(int(live_after_exit.get("cur_total_contacts", -1)), 0, "Wave 81b: exiting imported replay restores clean live replay buffer without leaking imported contacts")
	main.reset_match()
	main.invoke_bridge_method("stepTicks", [60])
	var cmp_78_live: Dictionary = main.invoke_bridge_method("getReferenceGhostComparison", []) as Dictionary
	t.assert_true(bool(cmp_78_live.get("pinned", false)), "Wave 78: pinned reference ghost persists across reset_match()")
	t.assert_false(bool(cmp_78_live.get("scenario_mismatch", true)), "Wave 81b: matching world/seed/obstacles has scenario_mismatch=false")
	t.assert_true(cmp_78_live.has("score_delta") and cmp_78_live.has("time_delta_s") and cmp_78_live.has("contact_count_delta"), "Wave 78: live split-delta includes score_delta, time_delta_s, and contact_count_delta")
	t.assert_eq((cmp_78_live.get("ghost_pose_in", []) as Array).size(), 3, "Wave 78: live split-delta exposes interpolated ghost_pose_in")
	hud.refresh_from_diagnostics(main.get_diagnostics())
	if lbl_rg_delta != null:
		t.assert_contains(lbl_rg_delta.text, "Baseline Ref", "Wave 78: Pit-Wall split-delta readout displays pinned reference label")
		t.assert_contains(lbl_rg_delta.text, "Score Δ:", "Wave 78: Pit-Wall split-delta readout displays Score Δ")
		t.assert_contains(lbl_rg_delta.text, "Time Δ:", "Wave 78: Pit-Wall split-delta readout displays Time Δ")
		t.assert_contains(lbl_rg_delta.text, "Min Clear Δ:", "Wave 78: Pit-Wall split-delta readout displays Min Clear Δ")
		t.assert_contains(lbl_rg_delta.text, "Contacts Δ:", "Wave 78: Pit-Wall split-delta readout displays Contacts Δ")
	# Wave 81b: cross-world/cross-seed/cross-chassis mismatch warning & preserved ghost chassis radius
	main.set_world("world-cw-line-sq-adv-align", 102)
	main.apply_robot_patch({"chassis_id": "round_8_5in", "track_mm": 202.0})
	var cmp_mis: Dictionary = main.invoke_bridge_method("getReferenceGhostComparison", []) as Dictionary
	t.assert_true(bool(cmp_mis.get("world_mismatch", false)), "Wave 81b: cross-world reference ghost sets world_mismatch=true")
	t.assert_true(bool(cmp_mis.get("seed_mismatch", false)), "Wave 81b: cross-seed reference ghost sets seed_mismatch=true")
	t.assert_true(bool(cmp_mis.get("chassis_mismatch", false)), "Wave 81b: cross-chassis reference ghost sets chassis_mismatch=true")
	t.assert_true(bool(cmp_mis.get("scenario_mismatch", false)), "Wave 81b: cross-world/seed sets scenario_mismatch=true")
	t.assert_near(float(cmp_mis.get("ref_chassis_width_in", 0.0)), 10.0, 0.05, "Wave 81b: reference ghost preserves original 10.0 in chassis width after live swap to 8.5 in")
	hud.refresh_from_diagnostics(main.get_diagnostics())
	if lbl_rg_delta != null:
		t.assert_contains(lbl_rg_delta.text, "Mismatch", "Wave 81b: Pit-Wall RefGhostDeltaLabel warns on scenario mismatch")
	# Legacy replay without clearance metadata + timestamp exceeding ref duration -> no NaN, clean n/a
	var legacy_ref_78 := {
		"schema": "arena-sim/replay/1",
		"meta": {"world_id": "world-cw-line-sq-adv-align", "seed": 102, "controller_mode": "classical", "chassis_id": "round_8_5in"},
		"frames": [
			{"time_s": 0.0, "pose_in": [19.5, 39.0, 0.0], "phase": "WAIT_START", "laps": 0, "score_total": 0},
			{"time_s": 0.4, "pose_in": [28.0, 34.0, -0.2], "phase": "ENTER", "laps": 0, "score_total": 10, "wall_contact": true},
		],
	}
	main.invoke_bridge_method("importReplayJson", [JSON.stringify(legacy_ref_78)])
	main.invoke_bridge_method("pinReferenceGhost", ["Legacy NoClear"])
	main.set_replay_active(false)
	main.reset_match()
	main.invoke_bridge_method("stepTicks", [120])
	var cmp_leg_78: Dictionary = main.invoke_bridge_method("getReferenceGhostComparison", []) as Dictionary
	t.assert_false(bool(cmp_leg_78.get("has_wall_clearance_delta", true)), "Wave 81b: legacy replay without clearances reports has_wall_clearance_delta=false")
	t.assert_gt(float(cmp_leg_78.get("time_delta_s", -99.0)), 0.0, "Wave 81b: live time exceeding reference duration produces positive time_delta_s")
	t.assert_true(is_finite(float(cmp_leg_78.get("spatial_gap_in", NAN))), "Wave 81b: post-duration spatial_gap_in remains finite")
	# Restore baseline world/seed/chassis
	main.set_world("world-ccw-line-sq-adv-align", 100)
	main.apply_robot_patch({"chassis_id": "square_10in", "track_mm": 190.0})
	# Hide & clear reference ghost cleanly
	var hide_78: Dictionary = main.invoke_bridge_method("setReferenceGhostVisible", [false]) as Dictionary
	t.assert_true(bool(hide_78.get("ok", false)) and not bool(hide_78.get("reference_ghost_visible", true)), "Wave 78: setReferenceGhostVisible(false) hides 3D ghost while keeping pin")
	var clr_78: Dictionary = main.invoke_bridge_method("clearReferenceGhost", []) as Dictionary
	t.assert_true(bool(clr_78.get("ok", false)) and not bool(clr_78.get("reference_ghost_pinned", true)), "Wave 78: clearReferenceGhost clears pin and disables overlay")

	# Wave 20 UX: High-contrast procedural CheckBox theme icons, 0.05 in BuildSize precision, and live PARK (XX%) top bar readout
	var hud_root := hud.find_child("HudRoot", true, false) as Control
	t.assert_not_null(hud_root, "HudRoot control present")
	if hud_root != null:
		t.assert_not_null(hud_root.theme, "HudRoot has procedural HUD Theme attached")
		if hud_root.theme != null:
			var ic_off := hud_root.theme.get_icon("unchecked", "CheckBox")
			var ic_on := hud_root.theme.get_icon("checked", "CheckBox")
			t.assert_not_null(ic_off, "HUD Theme defines crisp CheckBox unchecked icon")
			t.assert_not_null(ic_on, "HUD Theme defines crisp CheckBox checked icon")
			if ic_off != null and ic_on != null:
				t.assert_eq(ic_off.get_size(), Vector2(16.0, 16.0), "CheckBox unchecked icon is 16x16")
				t.assert_eq(ic_on.get_size(), Vector2(16.0, 16.0), "CheckBox checked icon is 16x16")
	var b_sz_l := hud.find_child("BuildSizeLSpin", true, false) as SpinBox
	var b_sz_w := hud.find_child("BuildSizeWSpin", true, false) as SpinBox
	t.assert_not_null(b_sz_l, "BuildSizeLSpin found")
	t.assert_not_null(b_sz_w, "BuildSizeWSpin found")
	if b_sz_l != null and b_sz_w != null:
		t.assert_near(b_sz_l.step, 0.05, 1e-6, "BuildSizeLSpin uses 0.05 in precision (displays 8.55 cleanly)")
		t.assert_near(b_sz_w.step, 0.05, 1e-6, "BuildSizeWSpin uses 0.05 in precision")
	var top_st_lbl := hud.find_child("TopStatusLabel", true, false) as Label
	if top_st_lbl != null:
		var d_park: Dictionary = main.get_diagnostics().duplicate(true)
		d_park["phase"] = "PARK"
		var sc_p: Dictionary = (d_park.get("score_breakdown", {}) as Dictionary).duplicate(true)
		sc_p["park_overlap_frac"] = 0.88
		d_park["score_breakdown"] = sc_p
		hud.refresh_from_diagnostics(d_park)
		t.assert_contains(top_st_lbl.text, "PARK (88%)", "TopStatusLabel displays live GM2 V3.1 pit-box overlap during PARK phase")

	t.tree.root.remove_child(inst)
	inst.free()
	t.assert_near(Engine.time_scale, 1.0, 1e-6, "Engine.time_scale restored to 1.0 on exit")
	var end_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)
	t.assert_eq(int(end_orphans), int(base_orphans), "Main + HudController lifecycle leaks zero orphan nodes")


func _test_save_roundtrip_telemetry_rl_and_mobile_touch(t: TestHarness) -> void:
	var base_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)
	var packed := ResourceLoader.load("res://scenes/main.tscn") as PackedScene
	if packed == null:
		return
	var main := packed.instantiate()
	t.tree.root.add_child(main)
	await t.tree.physics_frame

	if not main.has_method("export_save_json"):
		t.fail("Main missing export_save_json()")
		t.tree.root.remove_child(main)
		main.free()
		return

	var hud := main.get_node_or_null("HudLayer") as HudController
	var bm := main.get_node_or_null("BuildModeController") as BuildModeController

	# 1. Build Mode custom placement + modified RobotConfig -> export_save_json -> import_save_json round-trip
	main.set_visual_tier("tier0")
	main.set_quality_preset("low")
	main.set_overlay_flags({"tof_rays": true, "ekf_ghost": false, "sizing_box": true})
	main.apply_robot_patch({"chassis_id": "round_10in", "wheel_id": "90mm_wide", "track_mm": 220.0})
	main.set_build_mode(true)
	var p_item: Dictionary = main.place_build_item("human_disc", 38.0, 24.0, 0.0)
	t.assert_true(bool(p_item.get("ok", false)), "place_build_item('human_disc') succeeds")
	var p_tight: Dictionary = main.place_build_item("plush_guide", 62.0, 12.25, 0.0)
	t.assert_true(bool(p_tight.get("ok", false)), "tight plush_guide places in Build Mode")
	t.assert_gt((main.get_diagnostics().get("clearance_warnings", []) as Array).size(), 0, "tight plush generates live clearance warning")

	var saved_json: String = main.export_save_json()
	t.assert_contains(saved_json, "\"arena-sim/save/1\"", "export_save_json contains arena-sim/save/1 schema")

	# Mutate away to different world, tier, quality & square chassis
	main.set_world("world-cw-line-sq-adv-align", 107)
	main.set_visual_tier("tier1")
	main.set_quality_preset("high")
	main.set_overlay_flags({"tof_rays": false, "ekf_ghost": true, "sizing_box": false})
	main.apply_robot_patch({"chassis_id": "square_10in", "wheel_id": "80mm_rubber", "track_mm": 190.0})
	var expected_item_count := int(main.get_diagnostics().get("build_item_count", 0))

	# Corrupt saves must fail atomically without mutating current state (Review Focus #2)
	for bad_json in ["{corrupt", "{\"schema\":\"bad/9\"}", "{\"schema\":\"arena-sim/save/1\",\"world_id\":\"nope\",\"items\":[]}"]:
		var bad_imp: Dictionary = main.import_save_json(bad_json)
		t.assert_false(bool(bad_imp.get("ok", true)), "corrupt save rejected atomically")
		var d_keep: Dictionary = main.get_diagnostics()
		t.assert_eq(str(d_keep.get("world_id", "")), "world-cw-line-sq-adv-align", "world_id preserved on rejected save")
		t.assert_eq(str((d_keep.get("robot_config", {}) as Dictionary).get("chassis_id", "")), "square_10in", "chassis preserved on rejected save")
		t.assert_eq(int(d_keep.get("build_item_count", -1)), expected_item_count, "build items preserved on rejected save")

	# Valid import restores round_10in, 90mm_wide, world-ccw-line-sq-adv-align, and custom human_disc
	var ok_imp: Dictionary = main.import_save_json(saved_json)
	t.assert_true(bool(ok_imp.get("ok", false)), "valid import_save_json succeeds")
	var d_restored: Dictionary = main.get_diagnostics()
	t.assert_eq(str(d_restored.get("world_id", "")), "world-ccw-line-sq-adv-align", "save restores world_id")
	t.assert_eq(str(d_restored.get("visual_tier", "")), "tier0", "save restores visual_tier")
	t.assert_eq(str(d_restored.get("quality_preset", "")), "low", "save restores quality_preset")
	var ov_restored: Dictionary = d_restored.get("overlay_flags", {})
	t.assert_false(bool(ov_restored.get("ekf_ghost", true)), "save restores ekf_ghost == false")
	t.assert_true(bool(ov_restored.get("sizing_box", false)), "save restores sizing_box == true")
	var rc_restored: Dictionary = d_restored.get("robot_config", {})
	t.assert_eq(str(rc_restored.get("chassis_id", "")), "round_10in", "save restores round_10in chassis")
	t.assert_eq(str(rc_restored.get("wheel_id", "")), "90mm_wide", "save restores 90mm_wide wheel")
	if bm != null:
		t.assert_gt((bm.get_clearance_warnings() as Array).size(), 0, "restored layout preserves tight clearance warning")

	# 2. RobotConfig JSON export & RL policy import (valid + corrupt rejection)
	var cfg_json: String = main.export_robot_config_json()
	t.assert_contains(cfg_json, "\"robot-config/1\"", "export_robot_config_json emits robot-config/1")

	var custom_weights: Array = []
	for i in range(38):
		custom_weights.append(0.05 if i % 2 == 0 else -0.02)
	var valid_rl_json := JSON.stringify({
		"schema": "rl-policy/1",
		"policy_id": "test_hud_custom",
		"training_world_id": "world-ccw-line-sq-adv-align",
		"robot_config_sha256": "abc123",
		"weights": custom_weights,
	})
	var rl_ok: Dictionary = main.import_rl_policy_json(valid_rl_json)
	t.assert_true(bool(rl_ok.get("ok", false)), "import_rl_policy_json loads valid 38-weight policy")
	t.assert_eq(str(main.get_diagnostics().get("controller_mode", "")), "custom_rl_policy", "import activates custom_rl_policy")

	var rl_bad: Dictionary = main.import_rl_policy_json(JSON.stringify({"schema": "rl-policy/1", "weights": custom_weights.slice(0, 37)}))
	t.assert_false(bool(rl_bad.get("ok", true)), "import_rl_policy_json rejects 37 weights atomically")
	t.assert_true(bool(main.get_diagnostics().get("custom_policy_loaded", false)), "prior valid policy remains loaded")

	# 3. Run Telemetry JSON export
	main.step_headless_ticks(60)
	var telem_str: String = main.export_run_telemetry_json()
	var parsed_telem: Variant = JSON.parse_string(telem_str)
	t.assert_true(parsed_telem is Dictionary, "export_run_telemetry_json produces valid JSON object")
	if parsed_telem is Dictionary:
		var td: Dictionary = parsed_telem
		t.assert_eq(str(td.get("world_id", "")), "world-ccw-line-sq-adv-align", "telemetry includes world_id")
		t.assert_false(str(td.get("catalog_sha256", "")).is_empty(), "telemetry includes catalog_sha256")
		t.assert_true(td.get("score_breakdown", null) is Dictionary, "telemetry includes score_breakdown")
		t.assert_true(td.get("ekf_errors", null) is Dictionary, "telemetry includes ekf_errors")
		var disc := str(td.get("provenance_notice", "")).to_lower()
		t.assert_contains(disc, "not", "telemetry includes non-qualification notice")

	# 4. Mobile Touch HUD forced activation & portrait responsive layout
	t.assert_not_null(hud, "HudController available for touch HUD test")
	if hud != null:
		hud.set_touch_controls_forced(true)
		t.assert_true(hud.is_touch_controls_visible(), "set_touch_controls_forced(true) activates mobile touch HUD")
		t.assert_true(bool(main.get_diagnostics().get("mobile_touch_visible", false)), "diagnostics reflects mobile_touch_visible == true")
		var portrait_active := hud.apply_responsive_mobile_layout(Vector2(430.0, 932.0))
		t.assert_true(portrait_active, "portrait iPhone viewport activates portrait touch layout")
		hud.set_touch_controls_forced(false)
		t.assert_false(hud.is_touch_controls_visible(), "set_touch_controls_forced(false) hides mobile touch HUD")

	t.tree.root.remove_child(main)
	main.free()
	var end_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)
	t.assert_eq(int(end_orphans), int(base_orphans), "save/telemetry/touch workflow leaks zero orphan nodes")


func _test_browser_cem_rate_copy(t: TestHarness) -> void:
	var base_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)
	var packed := ResourceLoader.load("res://scenes/main.tscn") as PackedScene
	if packed == null:
		return
	var main := packed.instantiate()
	t.tree.root.add_child(main)
	await t.tree.physics_frame

	var hud := main.get_node_or_null("HudLayer") as HudController
	t.assert_not_null(hud, "Rate copy: HudLayer present for Save & RL rate copy checks")
	if hud == null:
		t.tree.root.remove_child(main)
		main.free()
		return
	var train_btn := hud.find_child("BrowserCemTrainBtn", true, false) as Button
	var status_lbl := hud.find_child("BrowserCemStatusLabel", true, false) as Label
	var snapshots_lbl := hud.find_child("BrowserCemSnapshotsLabel", true, false) as Label
	var toast_box := hud.find_child("StatusToast", true, false) as PanelContainer
	var toast_lbl: Label = (toast_box.get_child(0) as Label) if toast_box != null and toast_box.get_child_count() > 0 else null
	var chart := hud.get_cem_fitness_chart_panel()
	t.assert_not_null(train_btn, "Rate copy: BrowserCemTrainBtn present")
	t.assert_not_null(status_lbl, "Rate copy: BrowserCemStatusLabel present")
	t.assert_not_null(snapshots_lbl, "Rate copy: BrowserCemSnapshotsLabel present")
	t.assert_not_null(toast_lbl, "Rate copy: StatusToastLabel present")
	t.assert_not_null(chart, "Rate copy: CemFitnessChartPanel present")

	# boot / legacy-unavailable state: safe 80 Hz default before any trainer state exists
	if status_lbl != null:
		t.assert_contains(status_lbl.text, "80 Hz (4x substepped 2.5D, 20 Hz control)", "Rate copy: idle status defaults to the 80 Hz description")
	if snapshots_lbl != null:
		t.assert_contains(snapshots_lbl.text, "80 Hz 2.5D", "Rate copy: idle snapshot status defaults to the 80 Hz 2.5D label")
	if chart != null:
		t.assert_contains(str(chart.get_chart_summary().get("caption", "")), "Synthetic 80 Hz 2.5D / 20 Hz CEM", "Rate copy: empty chart state defaults to the 80 Hz 2.5D caption")

	# Legacy partial and empty browser_cem payloads still format through the structured rate helpers.
	var refs_hud: Dictionary = hud.get("_refs") as Dictionary
	var save_rl_tab := hud.get("_save_rl_tab") as HudSaveRlTab
	t.assert_not_null(save_rl_tab, "Rate copy: Save & RL presenter available for legacy payload checks")
	if save_rl_tab != null:
		save_rl_tab.refresh({"browser_cem": {"physics_hz": 200}, "browser_cem_snapshots": [], "selected_cem_snapshot_id": ""}, main, refs_hud)
		if status_lbl != null:
			t.assert_contains(status_lbl.text, "on synthetic 200 Hz (10x substepped pico2, 20 Hz control)", "Rate copy: partial legacy browser_cem {physics_hz:200} labels idle status at 200 Hz pico2")
		if snapshots_lbl != null:
			t.assert_contains(snapshots_lbl.text, "Session snapshots (synthetic 200 Hz pico2)", "Rate copy: partial legacy browser_cem {physics_hz:200} labels the empty snapshot status at 200 Hz pico2")
		if chart != null:
			t.assert_contains(str(chart.get_chart_summary().get("caption", "")), "Synthetic 200 Hz pico2 / 20 Hz CEM", "Rate copy: partial legacy browser_cem {physics_hz:200} labels the empty chart at 200 Hz pico2")
		save_rl_tab.refresh({"browser_cem": {}, "browser_cem_snapshots": [], "selected_cem_snapshot_id": ""}, main, refs_hud)
		if status_lbl != null:
			t.assert_contains(status_lbl.text, "on synthetic 80 Hz (4x substepped 2.5D, 20 Hz control)", "Rate copy: empty legacy browser_cem {} falls back to the 80 Hz idle status")
		if snapshots_lbl != null:
			t.assert_contains(snapshots_lbl.text, "Session snapshots (synthetic 80 Hz 2.5D)", "Rate copy: empty legacy browser_cem {} falls back to the 80 Hz empty snapshot status")
		if chart != null:
			t.assert_contains(str(chart.get_chart_summary().get("caption", "")), "Synthetic 80 Hz 2.5D / 20 Hz CEM", "Rate copy: empty legacy browser_cem {} falls back to the 80 Hz empty chart caption")

	# Idle copy follows the pending pico2 setting before any trainer exists, including toggles while idle.
	main.set_pico2_firmware_loop_enabled(true)
	hud.refresh_from_diagnostics(main.get_diagnostics())
	if status_lbl != null:
		t.assert_contains(status_lbl.text, "on synthetic 200 Hz (10x substepped pico2, 20 Hz control)", "Rate copy: idle status follows pending pico2 before the first start")
	if snapshots_lbl != null:
		t.assert_contains(snapshots_lbl.text, "200 Hz pico2", "Rate copy: idle snapshot status follows pending pico2 before the first start")
	if chart != null:
		t.assert_contains(str(chart.get_chart_summary().get("caption", "")), "Synthetic 200 Hz pico2 / 20 Hz CEM", "Rate copy: idle chart follows pending pico2 before the first start")
	main.set_pico2_firmware_loop_enabled(false)
	hud.refresh_from_diagnostics(main.get_diagnostics())
	if status_lbl != null:
		t.assert_contains(status_lbl.text, "on synthetic 80 Hz (4x substepped 2.5D, 20 Hz control)", "Rate copy: idle status returns to the pending 80 Hz setting")
	main.set_pico2_firmware_loop_enabled(true)
	hud.refresh_from_diagnostics(main.get_diagnostics())
	if status_lbl != null:
		t.assert_contains(status_lbl.text, "on synthetic 200 Hz (10x substepped pico2, 20 Hz control)", "Rate copy: idle status follows pico2 toggled back on while idle")

	# pico2 loop: visible copy must follow the actual 200 Hz trainer state
	main.set_pico2_firmware_loop_enabled(true)
	if train_btn != null:
		train_btn.pressed.emit()
	await t.tree.process_frame
	var st_200: Dictionary = main.get_browser_cem_state()
	t.assert_eq(int(st_200.get("physics_hz", 0)), 200, "Rate copy: pico2 UI start exposes physics_hz == 200")
	hud.refresh_from_diagnostics(main.get_diagnostics())
	if status_lbl != null:
		t.assert_contains(status_lbl.text, "200 Hz (10x substepped pico2, 20 Hz control)", "Rate copy: active status derives the pico2 200 Hz description")
	if snapshots_lbl != null:
		t.assert_contains(snapshots_lbl.text, "200 Hz pico2", "Rate copy: empty snapshot status derives the pico2 200 Hz label")
	if chart != null:
		t.assert_contains(str(chart.get_chart_summary().get("caption", "")), "Synthetic 200 Hz pico2 / 20 Hz CEM", "Rate copy: chart caption derives the pico2 200 Hz label")
	if toast_lbl != null:
		t.assert_contains(toast_lbl.text, "Started synthetic 200 Hz (10x substepped pico2, 20 Hz control)", "Rate copy: start toast derives the pico2 200 Hz description")
	main.cancel_browser_cem_train()

	# Cancelling before any completed evaluation leaves no actual run to describe: pending settings win.
	main.set_pico2_firmware_loop_enabled(false)
	hud.refresh_from_diagnostics(main.get_diagnostics())
	t.assert_eq(int(main.get_browser_cem_state().get("completed_evals", -1)), 0, "Rate copy: idle cancel keeps zero completed evaluations")
	if status_lbl != null:
		t.assert_contains(status_lbl.text, "Paused/Stopped — synthetic 80 Hz (4x substepped 2.5D, 20 Hz control) · Best", "Rate copy: cancelled idle status follows pending 80 Hz after a 200 Hz start")
	if snapshots_lbl != null:
		t.assert_contains(snapshots_lbl.text, "Session snapshots (synthetic 80 Hz 2.5D)", "Rate copy: cancelled idle snapshot status follows pending 80 Hz")
	if chart != null:
		t.assert_contains(str(chart.get_chart_summary().get("caption", "")), "Synthetic 80 Hz 2.5D / 20 Hz CEM", "Rate copy: cancelled idle chart follows pending 80 Hz")

	# default: 80 Hz description returns and remains the safe fallback
	main.set_pico2_firmware_loop_enabled(false)
	hud.refresh_from_diagnostics(main.get_diagnostics())
	if train_btn != null:
		train_btn.pressed.emit()
	await t.tree.process_frame
	var st_80: Dictionary = main.get_browser_cem_state()
	t.assert_eq(int(st_80.get("physics_hz", 0)), 80, "Rate copy: default UI start exposes physics_hz == 80")
	hud.refresh_from_diagnostics(main.get_diagnostics())
	if status_lbl != null:
		t.assert_contains(status_lbl.text, "80 Hz (4x substepped 2.5D, 20 Hz control)", "Rate copy: active status returns to the default 80 Hz description")
	if snapshots_lbl != null:
		t.assert_contains(snapshots_lbl.text, "80 Hz 2.5D", "Rate copy: empty snapshot status returns to the default 80 Hz 2.5D label")
	if chart != null:
		t.assert_contains(str(chart.get_chart_summary().get("caption", "")), "Synthetic 80 Hz 2.5D / 20 Hz CEM", "Rate copy: chart caption returns to the default 80 Hz 2.5D label")
	if toast_lbl != null:
		t.assert_contains(toast_lbl.text, "Started synthetic 80 Hz (4x substepped 2.5D, 20 Hz control)", "Rate copy: start toast returns to the default 80 Hz description")
	main.cancel_browser_cem_train()

	# Done and Paused/Stopped formatting must place the rate and score arguments correctly.
	if save_rl_tab != null:
		save_rl_tab.refresh({
			"browser_cem": {
				"active": false,
				"finished": true,
				"has_policy": true,
				"physics_hz": 200,
				"generations": 3,
				"best_score": 250.5,
				"best_fitness": 120.0,
				"best_done_rate": 0.5,
				"history": [{}],
			},
			"browser_cem_snapshots": [],
			"selected_cem_snapshot_id": "",
		}, main, refs_hud)
		if status_lbl != null:
			t.assert_contains(status_lbl.text, "Done — 3 gen · synthetic 200 Hz (10x substepped pico2, 20 Hz control) · Best", "Rate copy: Done status puts the frozen rate in the generation slot")
			t.assert_contains(status_lbl.text, "Best 250.5/390 (fit 120.0, DONE 50%)", "Rate copy: Done status puts score, fitness, and DONE percent in order")
		save_rl_tab.refresh({
			"browser_cem": {
				"active": false,
				"finished": false,
				"has_policy": true,
				"physics_hz": 80,
				"best_score": 123.5,
				"best_fitness": 70.0,
				"history": [{}],
			},
			"browser_cem_snapshots": [],
			"selected_cem_snapshot_id": "",
		}, main, refs_hud)
		if status_lbl != null:
			t.assert_contains(status_lbl.text, "Paused/Stopped — synthetic 80 Hz (4x substepped 2.5D, 20 Hz control) · Best", "Rate copy: Paused/Stopped status puts the frozen rate in the rate slot")
			t.assert_contains(status_lbl.text, "Best 123.5/390 (fit 70.0) available to Load.", "Rate copy: Paused/Stopped status puts score and fitness in order")
	hud.refresh_from_diagnostics(main.get_diagnostics())

	t.tree.root.remove_child(main)
	main.free()
	var end_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)
	t.assert_eq(int(end_orphans), int(base_orphans), "Rate copy test leaks zero orphan nodes")


func _test_badges_bom_build_sync_paused_walk_and_js_bridge(t: TestHarness) -> void:
	var base_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)
	var packed := ResourceLoader.load("res://scenes/main.tscn") as PackedScene
	if packed == null:
		return
	var main := packed.instantiate()
	t.tree.root.add_child(main)
	await t.tree.physics_frame

	var hud := main.get_node_or_null("HudLayer") as HudController
	var bm := main.get_node_or_null("BuildModeController") as BuildModeController
	var cam := main.get_node_or_null("CameraRig") as CameraRig

	# 1. HUD Sizing Box + 8 mm Motor Gap PASS/FAIL badges & dynamic BOM table updates
	var lbl_box := hud.find_child("PartsSizingBoxBadgeLabel", true, false) as Label
	var lbl_gap := hud.find_child("PartsMotorGapBadgeLabel", true, false) as Label
	var lbl_top_gap := hud.find_child("TopGateMotorGapBadge", true, false) as Label
	var lbl_bom := hud.find_child("BomTableLabel", true, false) as RichTextLabel
	t.assert_not_null(lbl_box, "PartsSizingBoxBadgeLabel present in HUD")
	t.assert_not_null(lbl_gap, "PartsMotorGapBadgeLabel present in HUD")
	t.assert_not_null(lbl_bom, "BomTableLabel present in HUD")

	# Default track 190 mm fails 8 mm motor gap (7.80 mm), one-tap AutoFixMotorGapBtn widens to 202 mm (PASS) and hides itself
	var fix_gap_btn := hud.find_child("AutoFixMotorGapBtn", true, false) as Button
	t.assert_not_null(fix_gap_btn, "AutoFixMotorGapBtn present in Swap Parts tab")
	t.assert_contains(lbl_gap.text, "FAIL", "190 mm track fails 8 mm motor gap in HUD badge")
	t.assert_contains(lbl_top_gap.text, "FAIL", "top bar motor gap badge reports FAIL at 190 mm track")
	if fix_gap_btn != null:
		t.assert_true(fix_gap_btn.visible, "AutoFixMotorGapBtn visible when motor_gap_pass is false")
		fix_gap_btn.pressed.emit()
		t.assert_near(float((main.get_diagnostics().get("robot_config", {}) as Dictionary).get("track_mm", 0.0)), 202.0, 1e-4, "AutoFixMotorGapBtn widens track to 202.0 mm")
		t.assert_false(fix_gap_btn.visible, "AutoFixMotorGapBtn hides automatically once motor_gap_pass is true")
	main.apply_robot_patch({"track_mm": 200.0})
	t.assert_contains(lbl_gap.text, "PASS", "200 mm track flips 8 mm motor gap badge to PASS")
	t.assert_contains(lbl_top_gap.text, "PASS", "top bar motor gap badge reports PASS at 200 mm track")
	t.assert_contains(lbl_bom.text, "track 200.0 mm", "BOM table updates dynamically with track width")
	t.assert_contains(lbl_bom.text, "open_source_parametric", "BOM honestly marks open-source parametric parts")

	# Wave 23: One-tap Quick Build Profiles in Swap Parts (Baseline 190mm, Mule Square 202mm, Round + Scoop 202mm)
	var qp_base := hud.find_child("QuickProfileBtn_baseline_190", true, false) as Button
	var qp_mule := hud.find_child("QuickProfileBtn_mule_202", true, false) as Button
	var qp_round := hud.find_child("QuickProfileBtn_round_scoop_202", true, false) as Button
	t.assert_not_null(qp_base, "QuickProfileBtn_baseline_190 present")
	t.assert_not_null(qp_mule, "QuickProfileBtn_mule_202 present")
	t.assert_not_null(qp_round, "QuickProfileBtn_round_scoop_202 present")
	if qp_base != null and qp_mule != null and qp_round != null:
		qp_round.pressed.emit()
		var d_rnd: Dictionary = main.get_diagnostics()
		var rc_rnd: Dictionary = d_rnd.get("robot_config", {})
		t.assert_eq(str(rc_rnd.get("chassis_id", "")), "round_10in", "Round + Scoop 202mm sets round_10in chassis")
		t.assert_eq(str(rc_rnd.get("mechanism_id", "")), "compliant_roller_scoop", "Round + Scoop 202mm sets compliant_roller_scoop")
		t.assert_near(float(rc_rnd.get("track_mm", 0.0)), 202.0, 1e-4, "Round + Scoop 202mm sets 202 mm track")
		t.assert_true(bool((d_rnd.get("gates", {}) as Dictionary).get("motor_gap_pass", false)), "Round + Scoop 202mm passes 8 mm motor gap")
		qp_mule.pressed.emit()
		var rc_mule: Dictionary = main.get_diagnostics().get("robot_config", {})
		t.assert_eq(str(rc_mule.get("chassis_id", "")), "square_10in", "Mule Square 202mm sets square_10in")
		t.assert_near(float(rc_mule.get("track_mm", 0.0)), 202.0, 1e-4, "Mule Square 202mm keeps 202 mm track")
		qp_base.pressed.emit()
		var d_bs: Dictionary = main.get_diagnostics()
		t.assert_near(float((d_bs.get("robot_config", {}) as Dictionary).get("track_mm", 0.0)), 190.0, 1e-4, "Baseline 190mm restores 190 mm track")
		t.assert_false(bool((d_bs.get("gates", {}) as Dictionary).get("motor_gap_pass", true)), "Baseline 190mm restores motor_gap_pass=false")

	# Bare-floor quick profiles keep custom Build Mode items and undo history across their fixture disable.
	var bare_floor_btn := hud.find_child("QuickProfileBtn_bare_wedge_202", true, false) as Button
	t.assert_not_null(bare_floor_btn, "v12 layout preservation: QuickProfileBtn_bare_wedge_202 present")
	if bare_floor_btn != null:
		main.set_pit_fixture_enabled(true)
		main.build_mode.set_selected_kind("plush_guide")
		var qp_plush: Dictionary = main.build_mode.place_at_arena_in(Vector2(62.0, 12.25), 15.0)
		t.assert_true(bool(qp_plush.get("ok", false)), "quick-profile layout preservation: custom plush places")
		main.build_mode.set_selected_kind("pit_rail")
		var qp_rail: Dictionary = main.build_mode.place_at_arena_in(Vector2(8.0, 20.0), 15.0)
		t.assert_true(bool(qp_rail.get("ok", false)), "quick-profile layout preservation: custom rail places")
		var qp_items: Array = main._layout.snapshot_items().get("items", [])
		var qp_undo := int(main.get_diagnostics().get("build_undo_count", 0))
		main.step_headless_ticks(10)
		bare_floor_btn.pressed.emit()
		await t.tree.physics_frame
		t.assert_false(bool(main.get_diagnostics().get("pit_fixture_enabled", true)), "bare-floor quick profile disables the fixture")
		t.assert_eq(int(main.get_diagnostics().get("build_item_count", 0)), qp_items.size(), "quick-profile fixture change keeps custom items")
		t.assert_eq(main._layout.snapshot_items().get("items", []) as Array, qp_items, "quick-profile fixture change keeps item ids/poses/yaws")
		t.assert_eq(int(main.get_diagnostics().get("build_undo_count", 0)), qp_undo, "quick-profile fixture change keeps undo history")
		bare_floor_btn.pressed.emit()
		await t.tree.physics_frame
		t.assert_eq(int(main.get_diagnostics().get("build_item_count", 0)), qp_items.size(), "repeated bare-floor quick profile keeps custom items")
		t.assert_eq(int(main.get_diagnostics().get("build_undo_count", 0)), qp_undo, "repeated bare-floor quick profile keeps undo history")
		var qp_undo_res: Dictionary = main.undo_build_edit()
		t.assert_true(bool(qp_undo_res.get("ok", false)), "undo works after quick-profile fixture rebuild")
		t.assert_eq(int(main.get_diagnostics().get("build_item_count", 0)), qp_items.size() - 1, "undo removes the custom rail after quick-profile rebuild")

	# Wave 25: Markdown Build Sheet & Pre-Build Caliper Checklist export in Assembly & BOM
	var exp_md_btn := hud.find_child("ExportBuildSheetBtn", true, false) as Button
	var chk0 := hud.find_child("CaliperCheck_0", true, false) as CheckBox
	t.assert_not_null(exp_md_btn, "ExportBuildSheetBtn present in Assembly & BOM tab")
	t.assert_not_null(chk0, "CaliperCheck_0 present in Assembly & BOM tab")
	if exp_md_btn != null and chk0 != null:
		chk0.button_pressed = true
		exp_md_btn.pressed.emit()
		var md_sheet: String = hud.build_markdown_build_sheet()
		t.assert_contains(md_sheet, "# Arena Sim Robot Build Sheet", "build sheet has Markdown title")
		t.assert_contains(md_sheet, "- [x] ", "build sheet marks checked caliper checklist items [x]")
		t.assert_contains(md_sheet, "- [ ] ", "build sheet marks unchecked caliper checklist items [ ]")
		t.assert_contains(md_sheet, "10 in Sizing Box", "build sheet includes 10 in Sizing Box compliance gate")
		t.assert_contains(md_sheet, "Motor Gap", "build sheet includes 8 mm Motor Gap compliance gate")
		t.assert_contains(md_sheet.to_lower(), "not a physically measured", "build sheet includes non-qualification notice")
		chk0.button_pressed = false
	# A gate that was never evaluated must not be printed as passed.
	var md_no_gates := HudAssemblyTab.new().build_markdown_build_sheet({})
	t.assert_contains(md_no_gates, "10 in Sizing Box: **FAIL**", "build sheet without gate results does not claim PASS")

	# Wave 26: Soft Bench one-tap Nominal Test restores nominal commands and clears overload hazards
	main.apply_preset("soft_contact_bench")
	var sb_over := hud.find_child("SoftBenchOverloadBtn", true, false) as Button
	var sb_nom := hud.find_child("SoftBenchNominalBtn", true, false) as Button
	t.assert_not_null(sb_over, "SoftBenchOverloadBtn present")
	t.assert_not_null(sb_nom, "SoftBenchNominalBtn present")
	if sb_over != null and sb_nom != null:
		sb_over.pressed.emit()
		t.assert_true(bool((main.get_soft_contact_state() as Dictionary).get("hazard_triggered", false)), "SoftBenchOverloadBtn fires overload hazard")
		sb_nom.pressed.emit()
		t.assert_false(bool((main.get_soft_contact_state() as Dictionary).get("hazard_triggered", true)), "SoftBenchNominalBtn resets to nominal command with zero hazards")
	main.apply_preset("run_match")

	# Oversize chassis 11.0 in fails 10 in sizing box badge
	main.apply_robot_patch({"chassis_id": "custom", "chassis_width_in": 11.0, "chassis_length_in": 10.0})
	t.assert_contains(lbl_box.text, "FAIL", "11.0 in chassis flips 10 in Sizing Box badge to FAIL")
	main.apply_robot_patch({"chassis_id": "square_10in", "track_mm": 190.0})

	# 2. BuildModeController layout_changed & selection_changed refresh HUD readout directly
	var lbl_sel := hud.find_child("BuildSelectedLabel", true, false) as RichTextLabel
	var lbl_warn := hud.find_child("BuildWarningsLabel", true, false) as RichTextLabel
	t.assert_not_null(lbl_sel, "BuildSelectedLabel present in HUD")
	t.assert_not_null(lbl_warn, "BuildWarningsLabel present in HUD")

	main.apply_preset("edit_arena")
	var placed := bm.place_at_arena_in(Vector2(62.0, 13.0), 0.0)
	t.assert_true(bool(placed.get("ok", false)), "BuildModeController placed item directly")
	var item_id := str((placed.get("item", {}) as Dictionary).get("id", ""))
	t.assert_contains(lbl_sel.text, item_id, "selection_changed updated HUD BuildSelectedLabel")
	bm.rotate_selected(30.0)
	t.assert_contains(lbl_sel.text, "30.0 deg", "layout_changed after rotate refreshed HUD yaw readout")
	bm.resize_selected(Vector2(10.0, 9.0))
	t.assert_contains(lbl_sel.text, "10.00 x 9.00 in", "layout_changed after resize refreshed HUD dimensions")
	t.assert_contains(lbl_warn.text, "Clearance Warnings", "layout_changed refreshed tight-corridor warnings in HUD")

	# 3. Paused simulation preserves Walk Camera responsiveness at 1x real time
	main.apply_preset("run_match")
	main.set_camera_mode("walk")
	main.set_paused(true)
	var walk_body := cam.get_walk_body()
	var walk_pos0 := walk_body.position
	var sim_t0 := float(main.get_diagnostics().get("sim_time_s", 0.0))
	hud.set_touch_controls_forced(true)
	var touch_up := hud.find_child("TouchDir_up", true, false) as Button
	t.assert_not_null(touch_up, "TouchDir_up button present")
	if touch_up != null:
		touch_up.button_down.emit()
		for _f in range(6):
			await t.tree.process_frame
		touch_up.button_up.emit()
	var walk_pos1 := walk_body.position
	var sim_t1 := float(main.get_diagnostics().get("sim_time_s", 0.0))
	t.assert_gt(walk_pos0.distance_to(walk_pos1), 0.02, "walk camera moves even while simulation is paused")
	t.assert_near(sim_t1, sim_t0, 1e-6, "paused sim_time_s stays frozen while walking")
	hud.set_touch_controls_forced(false)
	main.set_paused(false)

	# 4. JS bridge dispatcher parity (invoke_bridge_method)
	t.assert_true(bool(main.invoke_bridge_method("setDividerVariant", ["v3_1x2_on_edge_actual"]).get("ok", false)), "bridge setDividerVariant succeeds")
	t.assert_true(bool(main.invoke_bridge_method("setWallThickness", [0.75]).get("ok", false)), "bridge setWallThickness succeeds")
	var b_patch: Variant = main.invoke_bridge_method("applyRobotPatch", ['{"chassis_id":"round_10in","track_mm":210.0}'])
	t.assert_true(bool((b_patch as Dictionary).get("ok", false)), "bridge applyRobotPatch accepts JSON string")
	var b_ov: Variant = main.invoke_bridge_method("setOverlayFlags", [{"planned_path": true, "sizing_box": true}])
	t.assert_true(bool((b_ov as Dictionary).get("ok", false)), "bridge setOverlayFlags accepts Dictionary")
	var b_step: Variant = main.invoke_bridge_method("stepTicks", [30])
	t.assert_eq(int((b_step as Dictionary).get("sim_ticks", 0)), 30, "bridge stepTicks(30) advances 30 ticks")
	var b_bad: Variant = main.invoke_bridge_method("noSuchMethod", [])
	t.assert_false(bool((b_bad as Dictionary).get("ok", true)), "bridge rejects unknown method")

	# Wave 69: Pure-GDScript ASCII R12 DXF, Fit Report JSON & 9-file Fabrication Pack (.zip)
	var btn_zip := hud.find_child("ExportFabPackZipBtn", true, false) as Button
	var btn_dxf := hud.find_child("ExportDeckDxfBtn", true, false) as Button
	t.assert_not_null(btn_zip, "Wave 69: ExportFabPackZipBtn present in Assembly & BOM")
	t.assert_not_null(btn_dxf, "Wave 69: ExportDeckDxfBtn present in Assembly & BOM")
	var dxf_txt := str(main.invoke_bridge_method("exportDeckDxf", []))
	t.assert_contains(dxf_txt, "$INSUNITS", "Wave 69: DXF R12 contains $INSUNITS header")
	t.assert_contains(dxf_txt, "POLYLINE", "Wave 69: DXF R12 contains OUTLINE POLYLINE")
	t.assert_contains(dxf_txt, "CIRCLE", "Wave 69: DXF R12 contains HOLES CIRCLE entities")
	var fit_txt := str(main.invoke_bridge_method("exportDeckFitReportJson", []))
	var fit_parsed: Variant = JSON.parse_string(fit_txt)
	t.assert_true(fit_parsed is Dictionary, "Wave 69: exportDeckFitReportJson returns valid JSON object")
	if fit_parsed is Dictionary:
		t.assert_eq(str((fit_parsed as Dictionary).get("schema", "")), "arena-sim/compact-deck-fit/1", "Wave 69: fit report schema matches")
	var zip_b64 := str(main.invoke_bridge_method("exportFabricationZipBase64", []))
	var zip_bytes := Marshalls.base64_to_raw(zip_b64)
	t.assert_gt(zip_bytes.size(), 40000, "Wave 69: 9-file fabrication ZIP exceeds 40 KB (got %d B)" % zip_bytes.size())
	t.assert_eq(zip_bytes[0], 0x50, "Wave 69: ZIP byte 0 is 'P'")
	t.assert_eq(zip_bytes[1], 0x4B, "Wave 69: ZIP byte 1 is 'K'")
	t.assert_eq(zip_bytes[2], 0x03, "Wave 69: ZIP byte 2 is 0x03")
	t.assert_eq(zip_bytes[3], 0x04, "Wave 69: ZIP byte 3 is 0x04")
	var zip_entries := HardwareBridge.list_zip_entries(zip_bytes)
	t.assert_eq(zip_entries.size(), HardwareBridge.FABRICATION_ZIP_FILENAMES.size(), "Wave 69: ZIP central directory lists all 9 fabrication files")
	for zname in HardwareBridge.FABRICATION_ZIP_FILENAMES:
		t.assert_true(zip_entries.has(zname), "Wave 69: ZIP archive contains entry '%s'" % zname)

	t.tree.root.remove_child(main)
	main.free()
	var end_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)
	t.assert_eq(int(end_orphans), int(base_orphans), "extended HUD/build/paused-walk/bridge workflow leaks zero orphan nodes")


func _test_fix_round_1_regressions(t: TestHarness) -> void:
	var base_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)
	var packed := ResourceLoader.load("res://scenes/main.tscn") as PackedScene
	if packed == null:
		return
	var main := packed.instantiate()
	t.tree.root.add_child(main)
	await t.tree.physics_frame

	var hud := main.get_node_or_null("HudLayer") as HudController
	var bm := main.get_node_or_null("BuildModeController") as BuildModeController
	var arena := main.get_node_or_null("ArenaBuilder") as ArenaBuilder
	var robot := main.get_node_or_null("RobotRig3D") as RobotRig3D

	# Finding #1: Pending Swap-Parts and Build-Resize edits survive 10 Hz HUD refreshes until Apply
	main.apply_preset("swap_parts")
	var ch_opt := hud.find_child("ChassisOption", true, false) as OptionButton
	var ch_w := hud.find_child("ChassisWidthSpin", true, false) as SpinBox
	var ch_l := hud.find_child("ChassisLengthSpin", true, false) as SpinBox
	var ch_m := hud.find_child("ChassisMassSpin", true, false) as SpinBox
	var wh_d := hud.find_child("WheelDiaSpin", true, false) as SpinBox
	var trk := hud.find_child("TrackMmSpin", true, false) as SpinBox
	var mu_sp := hud.find_child("SurfaceMuSpin", true, false) as SpinBox
	var apply_ch := hud.find_child("ApplyChassisBtn", true, false) as Button
	var apply_wh := hud.find_child("ApplyWheelsBtn", true, false) as Button
	t.assert_not_null(ch_opt, "ChassisOption found")
	t.assert_not_null(apply_ch, "ApplyChassisBtn found")
	t.assert_not_null(apply_wh, "ApplyWheelsBtn found")

	var custom_idx := -1
	for i in range(ch_opt.item_count):
		if ch_opt.get_item_text(i) == "custom":
			custom_idx = i
			break
	t.assert_true(custom_idx >= 0, "ChassisOption includes 'custom'")
	ch_opt.select(custom_idx)
	ch_opt.item_selected.emit(custom_idx)
	ch_w.value = 9.25
	ch_l.value = 9.50
	ch_m.value = 0.44
	wh_d.value = 72.0
	trk.value = 206.0
	mu_sp.value = 0.48

	for _r in range(5):
		hud.refresh_from_diagnostics(main.get_diagnostics())
		await t.tree.process_frame

	t.assert_eq(ch_opt.selected, custom_idx, "pending 'custom' ChassisOption selection survives 10 Hz refreshes")
	t.assert_near(ch_w.value, 9.25, 1e-4, "pending ChassisWidthSpin edit survives refreshes")
	t.assert_near(ch_l.value, 9.50, 1e-4, "pending ChassisLengthSpin edit survives refreshes")
	t.assert_near(ch_m.value, 0.44, 1e-4, "pending ChassisMassSpin edit survives refreshes")
	t.assert_near(wh_d.value, 72.0, 1e-4, "pending WheelDiaSpin edit survives refreshes")
	t.assert_near(trk.value, 206.0, 1e-4, "pending TrackMmSpin edit survives refreshes")
	t.assert_near(mu_sp.value, 0.48, 1e-4, "pending SurfaceMuSpin edit survives refreshes")

	apply_ch.pressed.emit()
	apply_wh.pressed.emit()
	var rc_applied: Dictionary = main.get_diagnostics().get("robot_config", {})
	t.assert_eq(str(rc_applied.get("chassis_id", "")), "custom", "ApplyChassisBtn applies 'custom' chassis")
	t.assert_near(float(rc_applied.get("chassis_width_in", 0.0)), 9.25, 1e-4, "ApplyChassisBtn applies width 9.25")
	t.assert_near(float(rc_applied.get("track_mm", 0.0)), 206.0, 1e-4, "ApplyWheelsBtn applies track 206.0")

	main.apply_preset("edit_arena")
	var b_placed := bm.place_at_arena_in(Vector2(62.0, 13.0), 0.0)
	t.assert_true(bool(b_placed.get("ok", false)), "placed Build Mode item for resize pending-edit test")
	var sz_l := hud.find_child("BuildSizeLSpin", true, false) as SpinBox
	var sz_w := hud.find_child("BuildSizeWSpin", true, false) as SpinBox
	var resz_btn := hud.find_child("BuildResizeBtn", true, false) as Button
	t.assert_not_null(sz_l, "BuildSizeLSpin found")
	t.assert_not_null(resz_btn, "BuildResizeBtn found")
	sz_l.value = 11.5
	sz_w.value = 7.25
	bm.rotate_selected(15.0)
	for _r in range(5):
		hud.refresh_from_diagnostics(main.get_diagnostics())
		await t.tree.process_frame
	t.assert_near(sz_l.value, 11.5, 1e-4, "pending BuildSizeLSpin edit survives rotate + refreshes")
	t.assert_near(sz_w.value, 7.25, 1e-4, "pending BuildSizeWSpin edit survives rotate + refreshes")
	resz_btn.pressed.emit()
	var sel_after: Dictionary = bm.get_selected_item()
	t.assert_near(float(sel_after.get("length_in", 0.0)), 11.5, 1e-4, "BuildResizeBtn commits pending length")
	t.assert_near(float(sel_after.get("width_in", 0.0)), 7.25, 1e-4, "BuildResizeBtn commits pending width")

	# Finding #2a: Under none_race_only, Build Mode edit stages RedSpareTire off-robot at (6.0, 40.0)
	main.set_world("world-ccw-line-sq-adv-align", 100)
	main.apply_robot_patch({"chassis_id": "square_10in", "mechanism_id": "none_race_only"})
	main.apply_preset("edit_arena")
	main.place_build_item("plush_guide", 58.0, 16.5, 0.0)
	var red_none := arena.get_red_tire()
	t.assert_not_null(red_none, "RedSpareTire exists under none_race_only physical exchange")
	if red_none != null:
		var r_in_none := ArenaBuilder.world_to_arena_in(red_none.global_position, arena.get_arena_surface_y())
		t.assert_lt(Vector2(r_in_none.x, r_in_none.y).distance_to(Vector2(6.0, 40.0)), 1.0, "none_race_only Build edit keeps RedSpareTire staged at (6, 40)")

	# Finding #2b: Mid-run Build Mode edit keeps carried RedSpareTire seated, refreshes routes, and resumes cleanly
	main.set_world("world-ccw-line-sq-adv-align", 100)
	main.apply_robot_patch({"chassis_id": "square_10in", "mechanism_id": "fork_and_54mm_gate"})
	main.apply_preset("run_match")
	for _s in range(25):
		main.step_headless_ticks(60)
		if str(main.get_diagnostics().get("phase", "")) == "LAP":
			break
	var d_lap: Dictionary = main.get_diagnostics()
	t.assert_eq(str(d_lap.get("phase", "")), "LAP", "reached LAP phase cleanly before mid-run Build edit")
	var path_before: PackedVector2Array = (main._last_mission_out.get("planned_path_in", PackedVector2Array()) as PackedVector2Array).duplicate()

	main.apply_preset("edit_arena")
	t.assert_true(bool(main.get_diagnostics().get("paused", false)), "edit_arena pauses simulation cleanly")
	var mid_place: Dictionary = main.place_build_item("plush_guide", 62.0, 16.5, 0.0)
	t.assert_true(bool(mid_place.get("ok", false)), "mid-run Build Mode item placement succeeds")

	var red_mid := arena.get_red_tire()
	t.assert_not_null(red_mid, "RedSpareTire exists after mid-run Build Mode edit")
	if red_mid != null:
		var pocket_origin := robot.get_tire_pocket_transform().origin
		t.assert_lt(red_mid.global_position.distance_to(pocket_origin), 0.03, "mid-run Build edit keeps RedSpareTire seated in robot pocket")
	t.assert_false(main._mission._red_dropped, "mid-run Build edit does not falsely trigger red_dropped")
	var path_after: PackedVector2Array = main._last_mission_out.get("planned_path_in", PackedVector2Array()) as PackedVector2Array
	t.assert_gt(path_after.size(), 20, "mid-run Build edit refreshes planned_path_in")
	var path_changed := (path_before.size() != path_after.size())
	if not path_changed:
		for pi in range(path_after.size()):
			if path_before[pi].distance_to(path_after[pi]) > 0.25:
				path_changed = true
				break
	t.assert_true(path_changed, "mid-run Build edit replans LAP route around newly placed obstacle")

	main.set_paused(false)
	for _pf in range(6):
		await t.tree.physics_frame
	t.assert_false(main._mission._red_dropped, "resuming after mid-run Build edit does not trigger spurious red_dropped")

	# Item 5: Mouse button release cleared in _input() even if HUD consumes _unhandled_input
	for btn_idx in [MOUSE_BUTTON_LEFT, MOUSE_BUTTON_RIGHT, MOUSE_BUTTON_MIDDLE]:
		var press_ev := InputEventMouseButton.new()
		press_ev.button_index = btn_idx
		press_ev.pressed = true
		press_ev.position = Vector2(200.0, 200.0)
		main._unhandled_input(press_ev)
	t.assert_true(main._left_drag_active, "LMB press activates _left_drag_active")
	t.assert_true(main._right_drag_active, "RMB press activates _right_drag_active")
	t.assert_true(main._middle_drag_active, "MMB press activates _middle_drag_active")
	for btn_idx in [MOUSE_BUTTON_LEFT, MOUSE_BUTTON_RIGHT, MOUSE_BUTTON_MIDDLE]:
		var rel_ev := InputEventMouseButton.new()
		rel_ev.button_index = btn_idx
		rel_ev.pressed = false
		rel_ev.position = Vector2(20.0, 20.0)
		main._input(rel_ev)
	t.assert_false(main._left_drag_active, "_input(LMB release) clears _left_drag_active")
	t.assert_false(main._right_drag_active, "_input(RMB release) clears _right_drag_active")
	t.assert_false(main._middle_drag_active, "_input(MMB release) clears _middle_drag_active")

	t.tree.root.remove_child(main)
	main.free()

	# Finding #3 & Final Fix Wave #1: Responsive portrait scaling + 390x844 & 430x932 mobile bounds
	t.assert_near(HudController.compute_responsive_content_scale(Vector2(1280.0, 720.0)), 1.0, 1e-4, "1280x720 desktop keeps content_scale_factor=1.0")
	t.assert_near(HudController.compute_responsive_content_scale(Vector2(430.0, 932.0)), 1280.0 / 430.0, 1e-3, "430x932 portrait scales logical width to 430 CSS px")
	t.assert_near(HudController.compute_responsive_content_scale(Vector2(390.0, 844.0)), 1280.0 / 390.0, 1e-3, "390x844 portrait scales logical width to 390 CSS px")

	var cat := ArenaCatalog.load_default()
	var sv := SubViewport.new()
	sv.name = "MobilePortraitSubViewport"
	sv.size = Vector2i(430, 932)
	sv.render_target_update_mode = SubViewport.UPDATE_ALWAYS
	t.tree.root.add_child(sv)

	var mob_hud := HudController.new()
	sv.add_child(mob_hud)
	mob_hud.setup(null, cat, null)
	mob_hud.set_touch_controls_forced(true)

	var top_bar := mob_hud.find_child("TopPitWallBar", true, false) as PanelContainer
	var bottom_bar := mob_hud.find_child("BottomProvenanceBar", true, false) as PanelContainer
	var dpad_panel := mob_hud.find_child("MobileDpadPanel", true, false) as PanelContainer
	var act_panel := mob_hud.find_child("MobileActionPanel", true, false) as PanelContainer
	var side_drawer := mob_hud.find_child("SideDrawer", true, false) as PanelContainer
	t.assert_not_null(top_bar, "mobile HUD contains TopPitWallBar")
	t.assert_not_null(bottom_bar, "mobile HUD contains BottomProvenanceBar")
	t.assert_not_null(dpad_panel, "mobile HUD contains MobileDpadPanel")
	t.assert_not_null(act_panel, "mobile HUD contains MobileActionPanel")
	t.assert_not_null(side_drawer, "SideDrawer present in HUD")

	for port_sz in [Vector2(430.0, 932.0), Vector2(390.0, 844.0)]:
		sv.size = Vector2i(int(port_sz.x), int(port_sz.y))
		var is_port := mob_hud.apply_responsive_mobile_layout(port_sz)
		t.assert_true(is_port, "%dx%d mobile HUD selects portrait layout" % [int(port_sz.x), int(port_sz.y)])
		t.assert_true(mob_hud._compact_top_bar, "%dx%d mobile HUD activates compact top bar" % [int(port_sz.x), int(port_sz.y)])
		var m_cam_btn := mob_hud.find_child("TopCameraButton", true, false) as Button
		if m_cam_btn != null:
			t.assert_false(m_cam_btn.visible, "%dx%d TopCameraButton auto-hides in compact portrait (dedicated touch Cam button shown)" % [int(port_sz.x), int(port_sz.y)])
		var m_help_btn := mob_hud.find_child("TopHelpButton", true, false) as Button
		if m_help_btn != null:
			t.assert_false(m_help_btn.visible, "%dx%d TopHelpButton auto-hides in compact portrait" % [int(port_sz.x), int(port_sz.y)])
		t.assert_true(mob_hud.is_touch_controls_visible(), "%dx%d touch controls visible when drawer closed" % [int(port_sz.x), int(port_sz.y)])
		for _lf in range(4):
			await t.tree.process_frame

		if top_bar != null:
			var tb_rect := top_bar.get_global_rect()
			t.assert_true(tb_rect.position.x >= 0.0 and tb_rect.end.x <= port_sz.x + 0.5, "TopPitWallBar fits horizontally within %d px (end=%.1f)" % [int(port_sz.x), tb_rect.end.x])
			t.assert_gt(tb_rect.size.y, 44.0, "TopPitWallBar wraps vertically on %d px portrait viewport (h=%.1f)" % [int(port_sz.x), tb_rect.size.y])
			for bname in [
				"PresetBtn_run_match",
				"PresetBtn_swap_parts",
				"PresetBtn_exploded_assembly",
				"PresetBtn_soft_contact_bench",
				"PresetBtn_edit_arena",
				"PresetBtn_drive_manually",
				"TopPauseButton",
				"TopSpeedButton",
				"TopResetButton",
				"TopDrawerToggleButton",
			]:
				var tb_btn := mob_hud.find_child(bname, true, false) as Button
				t.assert_not_null(tb_btn, "top bar button '%s' found" % bname)
				if tb_btn != null:
					var brect := tb_btn.get_global_rect()
					t.assert_true(tb_btn.visible and brect.size.x > 10.0, "mobile top button '%s' rendered with non-zero width" % bname)
					t.assert_true(brect.position.x >= 0.0 and brect.end.x <= port_sz.x + 0.5, "mobile top button '%s' stays inside %d px (end=%.1f)" % [bname, int(port_sz.x), brect.end.x])
		if bottom_bar != null:
			var bb_rect := bottom_bar.get_global_rect()
			t.assert_true(bb_rect.end.x <= port_sz.x + 0.5, "BottomProvenanceBar fits within %d px (end=%.1f)" % [int(port_sz.x), bb_rect.end.x])
		if dpad_panel != null and act_panel != null:
			var d_rect := dpad_panel.get_global_rect()
			var a_rect := act_panel.get_global_rect()
			t.assert_true(d_rect.position.x >= 0.0 and a_rect.end.x <= port_sz.x + 0.5, "%dx%d touch panels stay inside horizontal bounds (d0=%.1f, a1=%.1f)" % [int(port_sz.x), int(port_sz.y), d_rect.position.x, a_rect.end.x])
			t.assert_lt(d_rect.end.x + 8.0, a_rect.position.x, "%dx%d MobileDpadPanel & MobileActionPanel have zero overlap (d_end=%.1f < a_start=%.1f)" % [int(port_sz.x), int(port_sz.y), d_rect.end.x, a_rect.position.x])
			if bottom_bar != null:
				var bb_top := bottom_bar.get_global_rect().position.y
				t.assert_lt(d_rect.end.y, bb_top + 0.5, "%dx%d Dpad stays above BottomProvenanceBar" % [int(port_sz.x), int(port_sz.y)])
				t.assert_lt(a_rect.end.y, bb_top + 0.5, "%dx%d ActionPanel stays above BottomProvenanceBar" % [int(port_sz.x), int(port_sz.y)])
		for tbtn_name in [
			"TouchDir_up",
			"TouchDir_down",
			"TouchDir_left",
			"TouchDir_right",
			"TouchLiftUpBtn",
			"TouchLiftDnBtn",
			"TouchGateBtn",
			"TouchCamBtn",
			"TouchPauseBtn",
		]:
			var tbtn := mob_hud.find_child(tbtn_name, true, false) as Button
			t.assert_not_null(tbtn, "touch button '%s' found" % tbtn_name)
			if tbtn != null:
				var tr := tbtn.get_global_rect()
				t.assert_true(tr.size.x >= 44.0 and tr.size.y >= 44.0, "%dx%d touch button '%s' >= 44x44 logical px (got %.1fx%.1f)" % [int(port_sz.x), int(port_sz.y), tbtn_name, tr.size.x, tr.size.y])

		# Opening SideDrawer hides bottom touch controls on narrow portrait viewports so there is zero collision
		for p_did in ["soft_contact", "assembly"]:
			mob_hud.set_active_drawer(p_did)
			await t.tree.process_frame
			await t.tree.process_frame
			t.assert_false(mob_hud.is_touch_controls_visible(), "%dx%d touch controls hidden while SideDrawer '%s' is open" % [int(port_sz.x), int(port_sz.y), p_did])
			if side_drawer != null:
				var sd_p_rect := side_drawer.get_global_rect()
				t.assert_true(sd_p_rect.position.x >= 0.0 and sd_p_rect.end.x <= port_sz.x + 0.5, "%dx%d SideDrawer '%s' fits horizontally" % [int(port_sz.x), int(port_sz.y), p_did])
				var p_stack: Array[Node] = [side_drawer]
				var p_max_end := sd_p_rect.position.x
				while not p_stack.is_empty():
					var p_cur: Node = p_stack.pop_back()
					if p_cur is Control and p_cur != side_drawer and (p_cur as Control).is_visible_in_tree():
						var p_cr := (p_cur as Control).get_global_rect()
						if p_cr.size.x > 0.0:
							p_max_end = maxf(p_max_end, p_cr.end.x)
					for p_ch in p_cur.get_children():
						p_stack.append(p_ch)
				t.assert_true(
					p_max_end <= sd_p_rect.end.x + 1.0,
					"%dx%d SideDrawer '%s' zero horizontal overflow (max_end=%.1f <= %.1f)" % [int(port_sz.x), int(port_sz.y), p_did, p_max_end, sd_p_rect.end.x]
				)
		mob_hud.set_active_drawer("")
		await t.tree.process_frame
		t.assert_true(mob_hud.is_touch_controls_visible(), "%dx%d touch controls restore after closing SideDrawer" % [int(port_sz.x), int(port_sz.y)])
		var m_prov := mob_hud.find_child("BottomProvenanceLabel", true, false) as Label
		t.assert_not_null(m_prov, "%dx%d BottomProvenanceLabel present" % [int(port_sz.x), int(port_sz.y)])
		if m_prov != null:
			t.assert_eq(m_prov.text, HudController.PROVENANCE_NOTICE_COMPACT, "%dx%d uses compact non-clipping provenance notice" % [int(port_sz.x), int(port_sz.y)])
		var m_status := mob_hud.find_child("TopStatusLabel", true, false) as Label
		if m_status != null:
			mob_hud.refresh_from_diagnostics({"world_id": "world-ccw-line-sq-adv-align", "sim_time_s": 1.6, "phase": "ENTER", "laps": 0, "score_breakdown": {"total_pts": 10}})
			t.assert_contains(m_status.text, "ccw-line-sq | 1.6s | ENTER | L0 | 10/390", "%dx%d TopStatusLabel uses compact non-clipping telemetry format" % [int(port_sz.x), int(port_sz.y)])

	# Verify 1280x720 desktop layout keeps TopStatusLabel spacious & uncrushed + Soft Bench buttons above fold
	sv.size = Vector2i(1280, 720)
	mob_hud.set_touch_controls_forced(false)
	mob_hud.apply_responsive_mobile_layout(Vector2(1280.0, 720.0))
	for _df in range(3):
		await t.tree.process_frame
	var d_prov := mob_hud.find_child("BottomProvenanceLabel", true, false) as Label
	if d_prov != null:
		t.assert_eq(d_prov.text, HudController.PROVENANCE_NOTICE, "1280x720 desktop restores full provenance notice")
	if top_bar != null:
		var d_rect := top_bar.get_global_rect()
		t.assert_true(d_rect.end.x <= 1280.5, "TopPitWallBar fits within 1280 px desktop width")
		t.assert_lt(d_rect.size.y, 92.0, "TopPitWallBar stays slim (< 92 px) on 1280x720 desktop")
		var d_status := mob_hud.find_child("TopStatusLabel", true, false) as Label
		if d_status != null:
			t.assert_gt(d_status.size.x, 500.0, "TopStatusLabel spans > 500 px cleanly on 1280x720 desktop")

	# Verify every SideDrawer tab fits horizontally within SideDrawer without clipping
	if side_drawer != null:
		for did in ["world", "parts", "assembly", "build", "soft_contact", "save_rl"]:
			mob_hud.set_active_drawer(did)
			await t.tree.process_frame
			await t.tree.process_frame
			var sd_rect := side_drawer.get_global_rect()
			t.assert_true(sd_rect.end.x <= 1280.5, "SideDrawer '%s' stays within 1280 px" % did)
			var stack: Array[Node] = [side_drawer]
			var max_end_x := sd_rect.position.x
			while not stack.is_empty():
				var cur: Node = stack.pop_back()
				if cur is Control and cur != side_drawer and (cur as Control).is_visible_in_tree():
					var cr := (cur as Control).get_global_rect()
					if cr.size.x > 0.0:
						max_end_x = maxf(max_end_x, cr.end.x)
				for ch in cur.get_children():
					stack.append(ch)
			t.assert_true(
				max_end_x <= sd_rect.end.x + 1.0,
				"SideDrawer '%s' contents fit inside drawer width (max_end=%.1f <= drawer_end=%.1f)" % [did, max_end_x, sd_rect.end.x]
			)
		# Wave 81: switching drawer tabs resets shared ScrollContainer back to top (scroll_vertical == 0)
		mob_hud.set_active_drawer("world")
		await t.tree.process_frame
		var sd_scroll := side_drawer.find_child("DrawerScroll", true, false) as ScrollContainer
		if sd_scroll == null:
			for sc_cand in side_drawer.find_children("*", "ScrollContainer", true, false):
				if sc_cand is ScrollContainer:
					sd_scroll = sc_cand as ScrollContainer
					break
		t.assert_not_null(sd_scroll, "Wave 81: SideDrawer contains ScrollContainer")
		if sd_scroll != null:
			sd_scroll.scroll_vertical = 420
			mob_hud.set_active_drawer("assembly")
			await t.tree.process_frame
			t.assert_eq(sd_scroll.scroll_vertical, 0, "Wave 81: switching SideDrawer tab resets scroll_vertical to 0")
		mob_hud.set_active_drawer("")

	# v12 Wave 5: QA02/QA03 unswapped labels, Bare-Floor Mandrel 202mm quick profile, 80 Hz surrogate copy & 20 Hz replay preserved
	var mandrel_btn := mob_hud.find_child("QuickProfileBtn_bare_mandrel_202", true, false) as Button
	t.assert_not_null(mandrel_btn, "v12 Wave 5: QuickProfileBtn_bare_mandrel_202 exists in Swap Parts")
	var wedge_btn := mob_hud.find_child("QuickProfileBtn_bare_wedge_202", true, false) as Button
	t.assert_not_null(wedge_btn, "v12 Wave 5: QuickProfileBtn_bare_wedge_202 exists in Swap Parts")
	if mandrel_btn != null:
		t.assert_eq(mandrel_btn.text, "Bare-Floor Mandrel 202mm", "v12 Wave 5: QuickProfileBtn_bare_mandrel_202 has expected label")
		# v12 Wave 5: bare-floor mandrel quick profile must also clear the pit fixture
		var mandrel_main := packed.instantiate()
		t.assert_not_null(mandrel_main, "v12 Wave 5: fresh Main for bare-floor mandrel pit-clear check")
		if mandrel_main != null:
			t.tree.root.add_child(mandrel_main)
			# Lifecycle: let the added Main finish two physics frames before rebinding the HUD to it
			await t.tree.physics_frame
			await t.tree.physics_frame
			mob_hud.setup(mandrel_main, cat, null)
			t.assert_true(mob_hud._main == mandrel_main, "v12 Wave 5: HUD rebinds _main to the mandrel Main")
			mandrel_main.set_pit_fixture_enabled(true)
			t.assert_true(bool(mandrel_main.get_diagnostics().get("pit_fixture_enabled", false)), "v12 Wave 5: pit fixture enabled before pressing bare-floor mandrel")
			mandrel_btn.pressed.emit()
			await t.tree.process_frame
			var mandrel_diag_w5: Dictionary = mandrel_main.get_diagnostics()
			t.assert_false(bool(mandrel_diag_w5.get("pit_fixture_enabled", true)), "v12 Wave 5: bare-floor mandrel profile clears pit fixture")
			var mandrel_rc := mandrel_diag_w5.get("robot_config", {}) as Dictionary
			t.assert_eq(str(mandrel_rc.get("mechanism_id", "")), "bore_mandrel_fork", "v12 Wave 5: bare-floor mandrel profile still applies bore_mandrel_fork mechanism")
			t.assert_near(float(mandrel_rc.get("track_mm", 0.0)), 202.0, 1e-4, "v12 Wave 5: bare-floor mandrel profile still applies 202 mm track")
			t.tree.root.remove_child(mandrel_main)
			mandrel_main.free()
			# HUD is already rebound to null; one frame lets it settle against the freed Main
			mob_hud.setup(null, cat, null)
			await t.tree.physics_frame
	if wedge_btn != null:
		t.assert_eq(wedge_btn.text, "Bare-Floor Wedge 202mm", "v12 Wave 5: QuickProfileBtn_bare_wedge_202 has expected label")
		# v12 Wave 5: bare-floor wedge quick profile must clear the pit fixture too (parity with mandrel)
		var wedge_main := packed.instantiate()
		t.assert_not_null(wedge_main, "v12 Wave 5: fresh Main for bare-floor wedge pit-clear check")
		if wedge_main != null:
			t.tree.root.add_child(wedge_main)
			await t.tree.physics_frame
			await t.tree.physics_frame
			mob_hud.setup(wedge_main, cat, null)
			wedge_main.set_pit_fixture_enabled(true)
			t.assert_true(bool(wedge_main.get_diagnostics().get("pit_fixture_enabled", false)), "v12 Wave 5: pit fixture enabled before pressing bare-floor wedge")
			wedge_btn.pressed.emit()
			await t.tree.process_frame
			var wedge_diag_w5: Dictionary = wedge_main.get_diagnostics()
			t.assert_false(wedge_main._pit_fixture_enabled, "v12 Wave 5: bare-floor wedge profile clears pit fixture (private flag)")
			t.assert_false(bool(wedge_diag_w5.get("pit_fixture_enabled", true)), "v12 Wave 5: bare-floor wedge profile clears pit fixture (diagnostics)")
			var wedge_rc := wedge_diag_w5.get("robot_config", {}) as Dictionary
			t.assert_eq(str(wedge_rc.get("mechanism_id", "")), "beveled_wedge_roller_scoop", "v12 Wave 5: bare-floor wedge profile applies beveled_wedge_roller_scoop mechanism")
			t.assert_near(float(wedge_rc.get("track_mm", 0.0)), 202.0, 1e-4, "v12 Wave 5: bare-floor wedge profile applies 202 mm track")
			t.tree.root.remove_child(wedge_main)
			wedge_main.free()
			mob_hud.setup(null, cat, null)
			await t.tree.physics_frame
			t.assert_true(mob_hud._main == null, "v12 Wave 5: HUD rebinds _main to null after the wedge Main is freed")
	var q_opt := mob_hud.find_child("QuadrantReadingOption", true, false)
	var t_opt := mob_hud.find_child("ApriltagMountOption", true, false)
	t.assert_not_null(q_opt, "v12 Wave 5: QuadrantReadingOption exists")
	t.assert_not_null(t_opt, "v12 Wave 5: ApriltagMountOption exists")
	if q_opt != null and q_opt.get_parent() != null:
		var q_lbl := q_opt.get_parent().get_child(0) as Label
		t.assert_not_null(q_lbl, "v12 Wave 5: QuadrantReadingOption row has label")
		if q_lbl != null:
			t.assert_eq(q_lbl.text, "QA03 Quadrants:", "v12 Wave 5: QuadrantReadingOption labeled QA03 Quadrants")
	if t_opt != null and t_opt.get_parent() != null:
		var t_lbl := t_opt.get_parent().get_child(0) as Label
		t.assert_not_null(t_lbl, "v12 Wave 5: ApriltagMountOption row has label")
		if t_lbl != null:
			t.assert_eq(t_lbl.text, "QA02 Tag Mount:", "v12 Wave 5: ApriltagMountOption labeled QA02 Tag Mount")
	# v12 Wave 5: refresh must map each QA key to its own option (no QA02/QA03 swap)
	# Default-index preset: both options start at 0, so a QA03-only wrong-key read would land on 0 here
	if q_opt is OptionButton:
		(q_opt as OptionButton).select(0)
	if t_opt is OptionButton:
		(t_opt as OptionButton).select(0)
	var qa_diag_w5 := {
		"world_id": "world-ccw-line-sq-adv-align",
		"pit_fixture_enabled": true,
		"g02_tolerance_in": 0.0,
		"quadrant_reading_mode": "sixteen_from_divider",
		"apriltag_mount_variant": "east_divider",
	}
	mob_hud.refresh_from_diagnostics(qa_diag_w5)
	# Distinct NON-ZERO indices (2 vs 1) prove each QA key drives its own option instead of a colliding index
	var qm_val_w5 := "sixteen_from_divider"
	var am_val_w5 := "east_divider"
	var qm_idx_w5 := Main.VALID_QUADRANT_MODES.find(qm_val_w5)
	var am_idx_w5 := Main.VALID_APRILTAG_MOUNTS.find(am_val_w5)
	t.assert_eq(qm_idx_w5, 2, "v12 Wave 5: quadrant_reading_mode sixteen_from_divider index is 2")
	t.assert_eq(am_idx_w5, 1, "v12 Wave 5: apriltag_mount_variant east_divider index is 1")
	t.assert_ne(qm_idx_w5, am_idx_w5, "v12 Wave 5: QA03/QA02 refresh indices no longer collide")
	if q_opt is OptionButton:
		var q_sel_w5 := (q_opt as OptionButton).selected
		t.assert_eq(q_sel_w5, qm_idx_w5, "v12 Wave 5: QuadrantReadingOption selects quadrant_reading_mode index (QA02/QA03 keys unswapped)")
		if q_sel_w5 >= 0:
			t.assert_eq((q_opt as OptionButton).get_item_text(q_sel_w5), qm_val_w5, "v12 Wave 5: QuadrantReadingOption selected text equals sixteen_from_divider (no stale/out-of-range selection)")
	if t_opt is OptionButton:
		var t_sel_w5 := (t_opt as OptionButton).selected
		t.assert_eq(t_sel_w5, am_idx_w5, "v12 Wave 5: ApriltagMountOption selects apriltag_mount_variant index (QA02/QA03 keys unswapped)")
		if t_sel_w5 >= 0:
			t.assert_eq((t_opt as OptionButton).get_item_text(t_sel_w5), am_val_w5, "v12 Wave 5: ApriltagMountOption selected text equals east_divider (no stale/out-of-range selection)")
	var rep_btn_w5 := mob_hud.find_child("ReplayToggleBtn", true, false) as Button
	t.assert_not_null(rep_btn_w5, "v12 Wave 5: ReplayToggleBtn exists")
	if rep_btn_w5 != null:
		t.assert_contains(rep_btn_w5.tooltip_text, "20 Hz Match Replay", "v12 Wave 5: 20 Hz Match Replay tooltip preserved")
	var bs_lbl_w5 := mob_hud.find_child("BatchSweepSummaryLabel", true, false) as RichTextLabel
	t.assert_not_null(bs_lbl_w5, "v12 Wave 5: BatchSweepSummaryLabel exists")
	if bs_lbl_w5 != null:
		t.assert_contains(bs_lbl_w5.text, "80 Hz default (4x substepped 2.5D)", "v12 Wave 5: BatchSweepSummaryLabel accurately reports 80 Hz default (4x substepped 2.5D) surrogate")
	var bw_lbl_w5 := mob_hud.find_child("BuildWarningsLabel", true, false) as RichTextLabel
	t.assert_not_null(bw_lbl_w5, "v12 Wave 5: BuildWarningsLabel exists")
	if bw_lbl_w5 != null:
		mob_hud.refresh_from_diagnostics({"pit_fixture_enabled": true, "g02_tolerance_in": 0.0, "quadrant_reading_mode": "offsets"})
		t.assert_contains(bw_lbl_w5.text, "QA03: offsets", "v12 Wave 5: BuildWarningsLabel reports QA03 quadrant reading mode")
		t.assert_false(bw_lbl_w5.text.contains("QA02: offsets"), "v12 Wave 5: BuildWarningsLabel no longer swaps QA02 for quadrant reading mode")

	t.tree.root.remove_child(sv)
	sv.free()

	var end_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)
	t.assert_eq(int(end_orphans), int(base_orphans), "Fix Round 1 tests leak zero orphan nodes")
