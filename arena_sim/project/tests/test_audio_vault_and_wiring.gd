extends RefCounted

const ProceduralAudioScript := preload("res://scripts/runtime/procedural_audio.gd")


func run(t: TestHarness) -> void:
	var tree: SceneTree = t.tree
	t.assert_not_null(tree, "TestHarness tree provided")
	if tree == null:
		return

	var orphan_before := int(Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT))

	var packed: PackedScene = load("res://scenes/main.tscn") as PackedScene
	t.assert_not_null(packed, "res://scenes/main.tscn loads")
	if packed == null:
		return
	var main: Main = packed.instantiate() as Main
	t.assert_not_null(main, "Main scene instantiates")
	if main == null:
		return
	tree.root.add_child(main)
	await tree.process_frame
	await tree.process_frame

	# 1. Boot defaults strictly preserved
	var boot_diag: Dictionary = main.get_diagnostics()
	var boot_rc: Dictionary = boot_diag.get("robot_config", {}) as Dictionary
	t.assert_eq(str(boot_rc.get("chassis_id", "")), "square_10in", "Boot chassis_id preserved")
	t.assert_eq(str(boot_diag.get("world_id", "")), "world-ccw-line-sq-adv-align", "Boot world_id preserved")
	t.assert_eq(str(boot_diag.get("obstacle_preset", "")), "single_plush", "Boot obstacle_preset preserved")
	t.assert_true(bool(boot_diag.get("pit_fixture_enabled", false)), "Boot pit_fixture_enabled is true (14 mm rails)")
	t.assert_near(float(boot_diag.get("g02_tolerance_in", -1.0)), 0.0, 0.001, "Boot g02_tolerance_in is 0.0")
	t.assert_eq(str(boot_diag.get("hardware_noise_profile", "")), "nominal", "Boot hardware_noise_profile preserved")
	t.assert_eq(str(boot_diag.get("lighting_mood", "")), "studio_bright", "Boot lighting_mood preserved")
	t.assert_eq(str(boot_diag.get("active_drawer", "bad")), "", "Boot active_drawer is empty")
	t.assert_false(bool(boot_diag.get("audio_enabled", true)), "Boot audio_enabled is false (muted)")
	t.assert_false(bool(boot_diag.get("sensed_rl_enabled", true)), "Boot sensed_rl_enabled is false")
	t.assert_false(bool(boot_diag.get("adaptive_fps_governor", true)), "Boot adaptive_fps_governor is false")
	t.assert_false(bool(boot_diag.get("vault_auto_restored", true)), "Boot vault_auto_restored is false")
	t.assert_contains(boot_diag.get("soft_contact_benches", []) as Array, "flat_floor_tire_acquisition_bench", "soft_contact_benches includes flat_floor_tire_acquisition_bench")
	var diag_benches: Array = boot_diag.get("soft_contact_benches", []) as Array
	t.assert_eq(diag_benches, SoftContactSolverAdapter.BENCH_ORDER, "soft_contact_benches matches SoftContactSolverAdapter.BENCH_ORDER exactly")
	for bench_id in diag_benches:
		var open_res: Dictionary = main.open_soft_contact_bench(str(bench_id))
		t.assert_true(bool(open_res.get("ok", false)), "open_soft_contact_bench accepts %s" % str(bench_id))
	main.open_soft_contact_bench(SoftContactSolverAdapter.BENCH_ORDER[0])

	# 2. ProceduralAudio muted at boot, U hotkey toggle, safe synthesis under headless
	t.assert_not_null(main.procedural_audio, "ProceduralAudio created on Main")
	if main.procedural_audio != null:
		t.assert_false(main.procedural_audio.enabled, "ProceduralAudio muted at boot")
		var ke_u := InputEventKey.new()
		ke_u.keycode = KEY_U
		ke_u.pressed = true
		t.assert_true(main._handle_hotkey(ke_u), "U hotkey handled")
		t.assert_true(bool(main.get_diagnostics().get("audio_enabled", false)), "U hotkey enables telemetry audio")
		main.procedural_audio.update_telemetry({
			"left_pwm": 0.72,
			"right_pwm": 0.68,
			"speed_ips": 18.0,
			"slip_ratio": 0.25,
			"wall_contact": true,
			"lap_count": 1,
			"flag_raised": true,
		})
		var gen_n: int = main.procedural_audio.step_audio(256)
		var a_st: Dictionary = main.procedural_audio.get_state()
		t.assert_eq(gen_n, 256, "ProceduralAudio synthesized 256 frames")
		t.assert_gt(float(a_st.get("last_peak", 0.0)), 0.0, "ProceduralAudio peak > 0 when enabled")
		main._handle_hotkey(ke_u)
		t.assert_false(bool(main.get_diagnostics().get("audio_enabled", true)), "Second U hotkey mutes telemetry audio")

	# 3. Gamepad deadzone-filtered teleop + F hotkey preserved for gate
	var gp_dead: Dictionary = main.apply_gamepad_sample(0.10, -0.12, 0.0, 0.0, false, false, 0.16)
	t.assert_near(float(gp_dead.get("v_cmd", 1.0)), 0.0, 1e-5, "Gamepad deadzone zeros v_cmd")
	t.assert_near(float(gp_dead.get("w_cmd", 1.0)), 0.0, 1e-5, "Gamepad deadzone zeros w_cmd")
	var gp_live: Dictionary = main.apply_gamepad_sample(0.75, -0.60, 0.60, 0.0, true, false, 0.16)
	t.assert_gt(float(gp_live.get("v_cmd", 0.0)), 0.5, "Gamepad drive forward outside deadzone")
	t.assert_lt(float(gp_live.get("w_cmd", 0.0)), -0.4, "Gamepad steer outside deadzone")
	t.assert_gt(float(gp_live.get("gate_open", 0.0)), 0.5, "Gamepad A button opens 54 mm gate")

	main.set_controller("manual_teleop")
	t.assert_true(InputMap.has_action("toggle_gate"), "InputMap preserves toggle_gate action (F)")
	var ke_f := InputEventKey.new()
	ke_f.keycode = KEY_F
	ke_f.physical_keycode = KEY_F
	ke_f.pressed = true
	var gate_before := float(main._manual_gate_open)
	t.assert_true(InputMap.event_is_action(ke_f, "toggle_gate"), "KEY_F still mapped to toggle_gate")
	t.assert_true(main._handle_hotkey(ke_f), "KEY_F toggles manual gate in manual_teleop")
	t.assert_ne(float(main._manual_gate_open), gate_before, "Manual gate toggled by F")
	main.set_controller("classical")

	# 4. Opt-in browser vault & SecurityError try/catch guard + Share URL params (?mode=st untouched)
	for snippet in [
		MainExportFacade.build_local_storage_save_js("{\"test\":1}"),
		MainExportFacade.build_local_storage_load_js(),
		MainExportFacade.build_local_storage_clear_js(),
		MainExportFacade.build_local_storage_has_js(),
	]:
		t.assert_contains(snippet, "try {", "localStorage JS wrapped in try")
		t.assert_contains(snippet, "catch (_e)", "localStorage JS catches SecurityError")

	var save_v: Dictionary = main.save_workspace_to_vault()
	t.assert_true(bool(save_v.get("ok", false)), "save_workspace_to_vault succeeds")
	t.assert_true(bool(main.get_vault_state().get("has_saved", false)), "vault reports saved")
	main.set_world("world-ccw-line-sq-adv-align", 109)
	main.set_pit_fixture_enabled(false)
	var rest_v: Dictionary = main.restore_workspace_from_vault()
	t.assert_true(bool(rest_v.get("ok", false)), "restore_workspace_from_vault succeeds")
	var d_after_rest: Dictionary = main.get_diagnostics()
	t.assert_eq(int(d_after_rest.get("seed", -1)), 100, "vault restored seed 100")
	t.assert_true(bool(d_after_rest.get("pit_fixture_enabled", false)), "vault restored pit_fixture_enabled=true")
	main.clear_workspace_vault()
	t.assert_false(bool(main.get_vault_state().get("has_saved", true)), "clear_workspace_vault clears saved state")

	var sensor_list: Array = RobotConfig.list_sensor_presets()
	var alt_sensor: String = str(sensor_list[1]) if sensor_list.size() > 1 else "tof_5ray_plus_cam"
	var url_res: Dictionary = main._export_facade.apply_url_params(main, {
		"mode": "st",
		"noise": "harsh_floor",
		"divider": "v3_1x2_on_edge_actual",
		"wall_in": "0.75",
		"sensors": alt_sensor,
		"pit_fixture": "0",
	})
	t.assert_true(bool(url_res.get("ok", false)), "apply_url_params handles Wave 2-4 params + reserved ?mode=st")
	var share_q: String = main.build_share_query()
	t.assert_false(share_q.contains("mode="), "build_share_query never emits ?mode=")
	# 4b. MainJsBridge.merge_reserved_mode keeps the active tab's reserved ?mode across URL sync
	t.assert_eq(MainJsBridge.merge_reserved_mode("noise=harsh_floor", "?noise=harsh_floor"), "noise=harsh_floor", "merge_reserved_mode leaves share query unchanged when mode is absent")
	t.assert_eq(MainJsBridge.merge_reserved_mode("noise=harsh_floor", ""), "noise=harsh_floor", "merge_reserved_mode leaves share query unchanged for an empty search")
	t.assert_eq(MainJsBridge.merge_reserved_mode("", "?mode=st"), "mode=st", "merge_reserved_mode restores mode into an empty share query")
	t.assert_eq(MainJsBridge.merge_reserved_mode("noise=harsh_floor&wall_in=0.75", "mode=st"), "noise=harsh_floor&wall_in=0.75&mode=st", "merge_reserved_mode joins a search without a leading separator using &")
	var dup_mode_q: String = MainJsBridge.merge_reserved_mode("mode=old&noise=harsh_floor&mode=older", "?mode=st")
	t.assert_eq(dup_mode_q, "noise=harsh_floor&mode=st", "merge_reserved_mode replaces every duplicate mode")
	t.assert_eq(dup_mode_q.count("mode="), 1, "merge_reserved_mode emits mode exactly once")
	t.assert_eq(MainJsBridge.merge_reserved_mode("", "?mode=st%2Frl"), "mode=st%2Frl", "merge_reserved_mode URI-encodes the mode value")
	# 4c. MainJsBridge.resolve_sync_search trusts only a String eval result
	t.assert_eq(MainJsBridge.resolve_sync_search("?mode=st", "?mode=old"), "?mode=st", "resolve_sync_search returns a String search unchanged")
	t.assert_eq(MainJsBridge.resolve_sync_search(null, "?mode=st"), "?mode=st", "resolve_sync_search falls back to last_query for null")
	t.assert_eq(MainJsBridge.resolve_sync_search(7, "?mode=st"), "?mode=st", "resolve_sync_search falls back to last_query for an int")
	t.assert_eq(MainJsBridge.resolve_sync_search({"mode": "st"}, "?mode=st"), "?mode=st", "resolve_sync_search falls back to last_query for a Dictionary")
	t.assert_eq(MainJsBridge.merge_reserved_mode("noise=x", MainJsBridge.resolve_sync_search(null, "?mode=st")), "noise=x&mode=st", "null sync eval still restores the last synced mode")
	t.assert_eq(MainJsBridge.merge_reserved_mode("a=1", "?MODE=st"), "a=1&mode=st", "merge_reserved_mode matches an uppercase mode key")
	t.assert_eq(MainJsBridge.merge_reserved_mode("a=1", "?%6Dode=st"), "a=1&mode=st", "merge_reserved_mode matches a URI-encoded mode key")
	# 4d. MainJsBridge.build_synced_search composes share query + reserved mode
	t.assert_eq(MainJsBridge.build_synced_search("noise=x", "?mode=st", "?mode=old"), "noise=x&mode=st", "build_synced_search prefers the String eval search")
	t.assert_eq(MainJsBridge.build_synced_search("noise=x", null, "?mode=st"), "noise=x&mode=st", "build_synced_search falls back to last_query for null eval")
	t.assert_eq(MainJsBridge.build_synced_search("a=1", "?mode=a+b", ""), "a=1&mode=a%20b", "build_synced_search decodes + as space and re-encodes")
	t.assert_eq(MainJsBridge.build_synced_search("a=1", "?mode=a%2Bb", ""), "a=1&mode=a%2Bb", "build_synced_search preserves a literal encoded plus")
	for expected_tok in ["noise=harsh_floor", "divider=v3_1x2_on_edge_actual", "wall_in=0.75", "sensors=%s" % alt_sensor, "pit_fixture=0"]:
		t.assert_contains(share_q, expected_tok, "build_share_query includes %s" % expected_tok)
	main.set_pit_fixture_enabled(true)
	main.set_hardware_noise_profile("nominal")
	main.set_divider_variant("cad_1x1")
	main.set_wall_thickness(1.0)
	main.apply_robot_patch({"sensor_suite_id": "tof_5ray_plus_cam"})

	# 5. Minimap dynamic geometry + click focus
	main.set_minimap_enabled(true)
	var mm: Dictionary = main._build_minimap_data()
	for req_k in ["checker_band", "pit_boxes", "start_box", "pit_divider", "center_divider"]:
		var val: Variant = mm.get(req_k, null)
		var non_empty := ((val is Dictionary) and not (val as Dictionary).is_empty()) or ((val is Array) and not (val as Array).is_empty())
		t.assert_true(non_empty, "minimap_data has %s" % req_k)
	var foc: Dictionary = main.focus_camera_from_minimap(Vector2(64.0, 20.0), true)
	t.assert_true(bool(foc.get("ok", false)), "focus_camera_from_minimap succeeds")
	main.set_minimap_enabled(false)

	# 6. Replay Fork Live K hotkey
	for _i in range(4):
		await tree.physics_frame
	main.set_replay_active(true)
	var ke_k := InputEventKey.new()
	ke_k.keycode = KEY_K
	ke_k.pressed = true
	t.assert_true(main._handle_hotkey(ke_k), "K hotkey triggers Fork Live in replay mode")
	t.assert_false(bool(main.get_diagnostics().get("replay_active", true)), "Fork Live exits replay into live physics")

	# 7. Item 4 verify_batch_seeds_in_jolt (isolated 120 Hz SubViewport worker)
	main.start_batch_sweep([100], "nominal", "test_1seed")
	main.step_batch_sweep_budget(4000)
	var jv_res: Dictionary = main.verify_batch_seeds_in_jolt([100], {"max_ticks": 180})
	t.assert_true(bool(jv_res.get("ok", false)), "verify_batch_seeds_in_jolt queues seed 100")
	for _t in range(200):
		await tree.physics_frame
		if not main._batch_cem.jolt_verify_active:
			break
	var bs_state: Dictionary = main.get_batch_sweep_state()
	var jv_map: Dictionary = bs_state.get("jolt_verify_results", {}) as Dictionary
	t.assert_true(jv_map.has(100), "Jolt verify results include seed 100")
	if jv_map.has(100):
		t.assert_not_null((jv_map[100] as Dictionary).get("jolt_120hz_score", null), "Jolt seed 100 has jolt_120hz_score")
	t.assert_contains(main.export_batch_sweep_markdown(), "120 Hz 3D Jolt Verification vs 80 Hz Surrogate", "Markdown export includes Jolt verification table")

	# 8. Waves 2-4 Toggles, Bare-Floor Mechanisms, Adaptive FPS, Pico 2 Bundle & Virtual E02/E03
	main.set_controller("rl_single_plush_policy")
	var srl_res: Dictionary = main.set_sensed_rl_enabled(true)
	var zoa: Dictionary = srl_res.get("zero_oracle_audit", {}) as Dictionary
	t.assert_true(bool(zoa.get("sensed_rl_enabled", false)) and bool(zoa.get("controller_oracle_free", false)), "Zero-Oracle Audit PASS when sensed_rl_enabled=true")
	main.set_sensed_rl_enabled(false)
	main.set_controller("classical")

	main.set_adaptive_fps_governor(true)
	for _g in range(12):
		main._step_adaptive_fps_governor(0.045)
	t.assert_gt(float(main.get_diagnostics().get("adaptive_governor_tier", 0)), 0.5, "Adaptive FPS governor steps down under >28 ms frames")
	main.set_adaptive_fps_governor(false)

	main.set_g02_tolerance_in(0.5)
	main.set_quadrant_reading_mode("sixteen_from_wall")
	main.set_apriltag_mount_variant("east_divider")
	main.set_start_trigger_mode("switch_hold_5s")
	main.set_pico2_firmware_loop_enabled(true)
	main.set_sensor_realism_options({"reflectance_scuff_dropout": true, "realistic_i2c_tof": true})
	var diag_w: Dictionary = main.get_diagnostics()
	t.assert_near(float(diag_w.get("g02_tolerance_in", 0.0)), 0.5, 0.01, "g02_tolerance_in updated")
	t.assert_eq(str(diag_w.get("quadrant_reading_mode", "")), "sixteen_from_wall", "quadrant_reading_mode updated")
	t.assert_eq(str(diag_w.get("apriltag_mount_variant", "")), "east_divider", "apriltag_mount_variant updated")
	t.assert_eq(str(diag_w.get("start_trigger_mode", "")), "switch_hold_5s", "start_trigger_mode updated")
	t.assert_true(bool(diag_w.get("pico2_firmware_loop_enabled", false)), "pico2_firmware_loop_enabled updated")
	t.assert_true(bool(diag_w.get("reflectance_scuff_dropout", false)), "reflectance_scuff_dropout updated")
	t.assert_true(bool(diag_w.get("realistic_i2c_tof", false)), "realistic_i2c_tof updated")

	for bare_mech in ["beveled_wedge_roller_scoop", "bore_mandrel_fork"]:
		var mr: Dictionary = main.apply_robot_patch({"mechanism_id": bare_mech})
		t.assert_true(bool(mr.get("ok", false)), "Bare-floor mechanism %s selectable" % bare_mech)

	var fab_b64: String = main.export_fabrication_zip_base64()
	var pico_b64: String = main.export_pico2_flash_bundle_zip_base64()
	t.assert_gt(float(fab_b64.length()), 100.0, "9-file fabrication ZIP intact")
	t.assert_gt(float(pico_b64.length()), 100.0, "Pico 2 Flash Bundle ZIP exported")
	t.assert_ne(fab_b64, pico_b64, "Pico 2 Flash Bundle distinct from 9-file Fabrication ZIP")
	var e02_e03: Dictionary = main.run_virtual_e02_e03_bench({})
	t.assert_false(e02_e03.is_empty(), "Virtual E02/E03 bench returned metrics")
	if main.hud != null:
		var e_btn := main.hud.find_child("VirtualE02E03BenchBtn", true, false) as Button
		var e_lbl := main.hud.find_child("VirtualE02E03ResultLabel", true, false) as Label
		t.assert_not_null(e_btn, "VirtualE02E03BenchBtn exists in HudPartsTab")
		t.assert_not_null(e_lbl, "VirtualE02E03ResultLabel exists in HudPartsTab")
		if e_btn != null and e_lbl != null:
			e_btn.pressed.emit()
			t.assert_contains(e_lbl.text, "Virtual Lab (Synthetic): E02", "VirtualE02E03BenchBtn updates label cleanly without type error")
			t.assert_contains(e_lbl.text, "steps", "VirtualE02E03ResultLabel displays e02_steps count")
		var pf_btn := main.hud.find_child("RunVirtualPreflightBtn", true, false) as Button
		t.assert_not_null(pf_btn, "RunVirtualPreflightBtn exists in HudPartsTab")
		if pf_btn != null and e_lbl != null:
			pf_btn.pressed.emit()
			t.assert_contains(e_lbl.text, "Virtual Preflight (Synthetic): PASS (6/6)", "RunVirtualPreflightBtn updates label cleanly")
			t.assert_contains(e_lbl.text, "BUS:PASS", "RunVirtualPreflightBtn displays BUS:PASS token")
			t.assert_contains(e_lbl.text, "ROUTES:PASS", "RunVirtualPreflightBtn displays ROUTES:PASS token")
			var pf_diag: Dictionary = main.get_diagnostics().get("virtual_preflight", {})
			t.assert_true(bool(pf_diag.get("ok", false)), "get_diagnostics exposes virtual_preflight.ok")
			t.assert_eq((pf_diag.get("passed", []) as Array).size(), 6, "get_diagnostics virtual_preflight records 6 passed checks")
		var chk_rl := main.hud.find_child("Pico2IncludeRlPolicyCheck", true, false) as CheckButton
		var zip_btn := main.hud.find_child("Pico2FlashBundleBtn", true, false) as Button
		t.assert_not_null(chk_rl, "Pico2IncludeRlPolicyCheck exists in HudSaveRlTab")
		if chk_rl != null:
			t.assert_false(chk_rl.button_pressed, "Pico2IncludeRlPolicyCheck defaults OFF to preserve 10-entry ZIP")
			if zip_btn != null:
				chk_rl.button_pressed = true
				t.assert_contains(zip_btn.tooltip_text, "11 files", "Toggling RL include updates Flash Bundle tooltip to 11 files")
				chk_rl.button_pressed = false
				t.assert_contains(zip_btn.tooltip_text, "10 files", "Untoggling RL include restores Flash Bundle tooltip to 10 files")
		var imp_bench_btn := main.hud.find_child("ImportBenchJsonBtn", true, false) as Button
		t.assert_not_null(imp_bench_btn, "ImportBenchJsonBtn exists in HudSaveRlTab")
		if imp_bench_btn != null:
			t.assert_contains(imp_bench_btn.tooltip_text, "JSONL", "ImportBenchJsonBtn tooltip advertises raw E02 JSONL auto-fit")
		var load_file_btn := main.hud.find_child("LoadLocalFileBtn", true, false) as Button
		t.assert_not_null(load_file_btn, "LoadLocalFileBtn exists in HudSaveRlTab")
		if load_file_btn != null:
			t.assert_contains(load_file_btn.tooltip_text, ".jsonl", "LoadLocalFileBtn tooltip advertises JSON/JSONL auto-import")

	# 8b. Direct E02 telemetry-v1 JSONL auto-fit import via Import Bench JSON and JS bridge
	var raw_e02_jsonl: String = main.export_virtual_e02_jsonl()
	t.assert_true(raw_e02_jsonl.contains("\"mode\":\"BENCH\""), "export_virtual_e02_jsonl emits telemetry-v1 BENCH records")
	main.apply_robot_patch({"motor_id": "pololu_4754_70to1"})
	var e02_bench_imp: Dictionary = main.import_caliper_bench_json(raw_e02_jsonl)
	t.assert_true(bool(e02_bench_imp.get("ok", false)), "import_caliper_bench_json auto-fits raw E02 telemetry-v1 JSONL")
	t.assert_eq(str(e02_bench_imp.get("source_kind", "")), "e02_telemetry_jsonl", "import_caliper_bench_json tags source_kind=e02_telemetry_jsonl")
	t.assert_gt(float((e02_bench_imp.get("robot_config", {}) as Dictionary).get("k_rpm_per_duty_l", 0.0)), 100.0, "E02 JSONL auto-fit sets k_rpm_per_duty_l")
	t.assert_gt(float((e02_bench_imp.get("robot_config", {}) as Dictionary).get("k_rpm_per_duty_r", 0.0)), 100.0, "E02 JSONL auto-fit sets k_rpm_per_duty_r")
	main.apply_robot_patch({"motor_id": "pololu_4754_70to1"})
	var e02_js_imp: Variant = main.invoke_bridge_method("importE02TelemetryJsonl", [raw_e02_jsonl])
	t.assert_true((e02_js_imp is Dictionary) and bool((e02_js_imp as Dictionary).get("ok", false)), "invoke_bridge_method dispatches importE02TelemetryJsonl")
	t.assert_gt(float(((e02_js_imp as Dictionary).get("robot_config", {}) as Dictionary).get("k_rpm_per_duty_l", 0.0)), 100.0, "importE02TelemetryJsonl applies fitted k_rpm_per_duty_l")
	main.apply_robot_patch({"motor_id": "pololu_4754_70to1"})

	# 8c. Unified smart file auto-detect import across all 6 formats + rejection paths
	for _s in range(12):
		await tree.physics_frame
	var ad_save_json: String = main.export_save_json()
	var ad_replay_json: String = main.export_replay_json()
	var ad_caliper_json: String = main.export_caliper_bench_json()
	var ad_mlog_jsonl: String = main.export_mission_log_jsonl()
	var ad_rl_json: String = FileAccess.get_file_as_string("res://data/rl_single_plush_cem.json")
	var ad_r_save: Dictionary = main.import_auto_detect_text(ad_save_json, "demo_save.json")
	t.assert_true(bool(ad_r_save.get("ok", false)), "auto-detect imports arena-sim/save/1")
	t.assert_eq(str(ad_r_save.get("detected_kind", "")), "arena_sim_save", "auto-detect tags arena_sim_save")
	t.assert_eq(str(ad_r_save.get("filename", "")), "demo_save.json", "auto-detect echoes basename")
	var ad_r_rep: Dictionary = main.import_auto_detect_text(ad_replay_json, "run_replay.json")
	t.assert_true(bool(ad_r_rep.get("ok", false)), "auto-detect imports arena-sim/replay/1")
	t.assert_eq(str(ad_r_rep.get("detected_kind", "")), "arena_sim_replay", "auto-detect tags arena_sim_replay")
	main.set_replay_active(false)
	var ad_r_rl: Dictionary = main.import_auto_detect_text(ad_rl_json, "rl_policy.json")
	t.assert_true(bool(ad_r_rl.get("ok", false)), "auto-detect imports rl-policy/1")
	t.assert_eq(str(ad_r_rl.get("detected_kind", "")), "rl_policy", "auto-detect tags rl_policy")
	var ad_r_cal: Dictionary = main.import_auto_detect_text(ad_caliper_json, "caliper.json")
	t.assert_true(bool(ad_r_cal.get("ok", false)), "auto-detect imports caliper-bench/1")
	t.assert_eq(str(ad_r_cal.get("detected_kind", "")), "caliper_or_motor_bench", "auto-detect tags caliper_or_motor_bench")
	var ad_r_e02: Variant = main.invoke_bridge_method("importAutoDetectFile", [raw_e02_jsonl, "dir/e02-1.jsonl"])
	t.assert_true((ad_r_e02 is Dictionary) and bool((ad_r_e02 as Dictionary).get("ok", false)), "bridge importAutoDetectFile imports E02 JSONL")
	t.assert_eq(str((ad_r_e02 as Dictionary).get("detected_kind", "")), "e02_telemetry_jsonl", "bridge importAutoDetectFile tags e02_telemetry_jsonl")
	t.assert_eq(str((ad_r_e02 as Dictionary).get("filename", "")), "e02-1.jsonl", "bridge importAutoDetectFile strips directory prefix")
	var ad_r_mlog: Dictionary = main.import_auto_detect_text(ad_mlog_jsonl, "mission-1.jsonl")
	t.assert_true(bool(ad_r_mlog.get("ok", false)), "auto-detect imports mission-log-v1 JSONL")
	t.assert_eq(str(ad_r_mlog.get("detected_kind", "")), "mission_log_v1", "auto-detect tags mission_log_v1")
	main.set_replay_active(false)
	var raw_e03_jsonl: String = main.export_virtual_e03_jsonl()
	var track_before_e03 := float(main.get_robot_config().track_mm)
	var ad_r_e03: Dictionary = main.import_auto_detect_text(raw_e03_jsonl, "e03-1.jsonl")
	t.assert_true(bool(ad_r_e03.get("ok", false)), "auto-detect analyzes E03 DRIVE JSONL")
	t.assert_eq(str(ad_r_e03.get("detected_kind", "")), "e03_drive_jsonl", "auto-detect tags e03_drive_jsonl")
	t.assert_gt(float(ad_r_e03.get("straight_distance_m", 0.0)), 0.5, "E03 DRIVE analysis reports straight_distance_m")
	t.assert_gt(absf(float(ad_r_e03.get("spin_net_yaw_deg", 0.0))), 180.0, "E03 DRIVE analysis reports spin_net_yaw_deg")
	t.assert_near(float(main.get_robot_config().track_mm), track_before_e03, 0.001, "E03 auto-import does not mutate track_mm by default")
	var spin_yaw_e03 := float(ad_r_e03.get("spin_net_yaw_deg", 360.0))
	var ref_yaw_e03 := spin_yaw_e03 * 0.9
	var expected_sug_track := snappedf(track_before_e03 * (spin_yaw_e03 / ref_yaw_e03), 0.01)
	var e03_ref_res: Variant = main.invoke_bridge_method("importE03DriveJsonl", [raw_e03_jsonl, {"reference_yaw_deg": ref_yaw_e03, "apply_suggested_track": false}])
	t.assert_true((e03_ref_res is Dictionary) and bool((e03_ref_res as Dictionary).get("ok", false)), "bridge importE03DriveJsonl handles non-equal reference_yaw_deg")
	t.assert_true((e03_ref_res as Dictionary).has("suggested_track_mm"), "E03 analysis computes suggested_track_mm when non-equal reference_yaw_deg given")
	t.assert_near(float((e03_ref_res as Dictionary).get("suggested_track_mm", 0.0)), expected_sug_track, 0.05, "suggested_track_mm scales with (spin_yaw / ref_yaw)")
	t.assert_gt(absf(float((e03_ref_res as Dictionary).get("suggested_track_mm", 0.0)) - track_before_e03), 10.0, "suggested_track_mm differs meaningfully (>10mm) from track_mm")
	t.assert_eq(str((e03_ref_res as Dictionary).get("track_apply_reason", "")), "not_requested", "track_apply_reason=not_requested when apply_suggested_track=false")

	# 8d. E03 apply_suggested_track in-range / out-of-range / opposite-sign / straight-only / diagnostics & JS bridge
	var ref_yaw_in_range := spin_yaw_e03 * 0.92
	var e03_apply_ok: Dictionary = main.import_e03_drive_jsonl(raw_e03_jsonl, {"reference_yaw_deg": ref_yaw_in_range, "apply_suggested_track": true})
	t.assert_true(bool(e03_apply_ok.get("ok", false)), "E03 apply_suggested_track in-range succeeds")
	t.assert_true(bool(e03_apply_ok.get("applied_suggested_track", false)), "E03 apply_suggested_track mutates track_mm when in [120, 260]")
	t.assert_eq(str(e03_apply_ok.get("track_apply_reason", "")), "applied", "track_apply_reason=applied when in-range")
	t.assert_near(float(main.get_robot_config().track_mm), float(e03_apply_ok.get("suggested_track_mm", 0.0)), 0.02, "RobotConfig.track_mm updated to suggested_track_mm")
	var e_lbl_chk := main.hud.find_child("VirtualE02E03ResultLabel", true, false) as Label if main.hud != null else null
	if e_lbl_chk != null:
		t.assert_contains(e_lbl_chk.text, "[track applied]", "VirtualE02E03ResultLabel shows [track applied] when track mutated")

	var diag_e03: Dictionary = main.get_diagnostics().get("virtual_e03_analysis", {}) as Dictionary
	t.assert_false(diag_e03.is_empty(), "get_diagnostics().virtual_e03_analysis populated after E03 import")
	t.assert_false(diag_e03.has("robot_config"), "virtual_e03_analysis strips nested robot_config")
	t.assert_eq(str(diag_e03.get("track_apply_reason", "")), "applied", "virtual_e03_analysis records track_apply_reason")
	var js_e03_state: Dictionary = main._build_js_bridge_state()
	t.assert_true(js_e03_state.has("virtualE03Analysis"), "JS bridge state exposes virtualE03Analysis")
	var js_e03_d: Dictionary = js_e03_state.get("virtualE03Analysis", {}) as Dictionary
	t.assert_false(js_e03_d.is_empty(), "JS bridge virtualE03Analysis populated")
	t.assert_false(js_e03_d.has("robot_config"), "JS bridge virtualE03Analysis strips nested robot_config")

	var track_pre_oor := float(main.get_robot_config().track_mm)
	var e03_oor: Dictionary = main.import_e03_drive_jsonl(raw_e03_jsonl, {"reference_yaw_deg": spin_yaw_e03 * 0.4, "apply_suggested_track": true})
	t.assert_true(bool(e03_oor.get("ok", false)), "E03 out-of-range track analysis succeeds without mutation")
	t.assert_false(bool(e03_oor.get("applied_suggested_track", true)), "E03 out-of-range (>260mm) does not apply track")
	t.assert_eq(str(e03_oor.get("track_apply_reason", "")), "out_of_range", "track_apply_reason=out_of_range when suggested > 260")
	t.assert_near(float(main.get_robot_config().track_mm), track_pre_oor, 0.001, "track_mm preserved on out-of-range")

	var e03_opp: Dictionary = main.import_e03_drive_jsonl(raw_e03_jsonl, {"reference_yaw_deg": -spin_yaw_e03, "apply_suggested_track": true})
	t.assert_true(bool(e03_opp.get("ok", false)), "E03 opposite-sign reference_yaw_deg analysis succeeds")
	t.assert_false(e03_opp.has("suggested_track_mm"), "E03 opposite-sign reference_yaw_deg omits suggested_track_mm")
	t.assert_false(bool(e03_opp.get("applied_suggested_track", true)), "opposite-sign does not apply track")
	t.assert_eq(str(e03_opp.get("track_apply_reason", "")), "no_suggested_track", "opposite-sign sets track_apply_reason=no_suggested_track")
	t.assert_near(float(main.get_robot_config().track_mm), track_pre_oor, 0.001, "track_mm preserved on opposite-sign reference_yaw_deg")

	var straight_e03_jsonl := str(e02_e03.get("e03_straight_jsonl", ""))
	var e03_straight_res: Dictionary = main.import_e03_drive_jsonl(straight_e03_jsonl, {"reference_yaw_deg": 360.0, "apply_suggested_track": true})
	t.assert_true(bool(e03_straight_res.get("ok", false)), "Straight-only E03 log analyzes cleanly")
	t.assert_false(e03_straight_res.has("suggested_track_mm"), "Straight-only E03 log omits suggested_track_mm")
	t.assert_eq(str(e03_straight_res.get("track_apply_reason", "")), "no_suggested_track", "Straight-only E03 sets track_apply_reason=no_suggested_track")

	# Faults must block an explicit track update even when the spin fit is in range.
	var clean_e03_lines := raw_e03_jsonl.strip_edges().split("\n", false)
	var first_e03_record := JSON.parse_string(clean_e03_lines[0]) as Dictionary
	for fault_kind in ["estop", "stop reason", "sequence gap", "missing head"]:
		var fault_lines := clean_e03_lines.duplicate()
		match fault_kind:
			"estop":
				fault_lines[0] = JSON.stringify(first_e03_record.merged({"estop": true}, true))
			"stop reason":
				fault_lines[0] = JSON.stringify(first_e03_record.merged({"stop_reason": "driver_fault"}, true))
			"sequence gap":
				fault_lines.remove_at(1)
			"missing head":
				fault_lines = fault_lines.slice(3)
		var flagged_fit: Dictionary = main.import_e03_drive_jsonl("\n".join(fault_lines), {
			"reference_yaw_deg": spin_yaw_e03 * 1.08,
			"apply_suggested_track": true,
			"notify_ui": false,
		})
		var candidate := float(flagged_fit.get("suggested_track_mm", 0.0))
		t.assert_true(candidate >= 120.0 and candidate <= 260.0, "%s fixture has an in-range E03 fit" % fault_kind)
		t.assert_gt(absf(candidate - track_pre_oor), 5.0, "%s fixture would change the track if applied" % fault_kind)
		t.assert_true(bool(flagged_fit.get("ok", false)), "%s E03 still produces diagnostic analysis" % fault_kind)
		t.assert_true(bool(flagged_fit.get("has_fault_or_gap", false)), "%s E03 is flagged" % fault_kind)
		if fault_kind in ["sequence gap", "missing head"]:
			t.assert_eq(int(flagged_fit.get("seq_gaps", -1)), 1, "%s E03 reports exactly one gap" % fault_kind)
		t.assert_false(bool(flagged_fit.get("applied_suggested_track", true)), "%s E03 does not apply the fit" % fault_kind)
		t.assert_eq(str(flagged_fit.get("track_apply_reason", "")), "fault_or_gap", "%s E03 explains why the track was not applied" % fault_kind)
		t.assert_near(float(main.get_robot_config().track_mm), track_pre_oor, 0.001, "%s E03 preserves RobotConfig.track_mm" % fault_kind)
	var flagged_diag: Dictionary = main.get_diagnostics().get("virtual_e03_analysis", {}) as Dictionary
	t.assert_eq(str(flagged_diag.get("track_apply_reason", "")), "fault_or_gap", "E03 diagnostics preserve the blocked track status")
	if e_lbl_chk != null:
		t.assert_contains(e_lbl_chk.text, "[track skipped: fault_or_gap]", "VirtualE02E03ResultLabel displays [track skipped: fault_or_gap]")
		t.assert_eq(e_lbl_chk.get_theme_color("font_color"), HudThemeHelpers.COL_RED_TEXT, "Blocked fault_or_gap track update keeps COL_RED_TEXT")

	# Fault on a skipped IDLE line (with contiguous seq, zero seq_gaps) still blocks track mutation
	var idle_fault_lines := PackedStringArray([
		"{\"v\":1,\"seq\":0,\"t_ms\":0,\"mode\":\"IDLE\",\"enc\":[0,0],\"cmd\":[0,0],\"rpm\":[0,0],\"estop\":true,\"stop_reason\":null}"
	])
	for ci in range(clean_e03_lines.size()):
		var c_rec := JSON.parse_string(clean_e03_lines[ci]) as Dictionary
		c_rec["seq"] = ci + 1
		idle_fault_lines.append(JSON.stringify(c_rec))
	var idle_fault_res: Dictionary = main.import_e03_drive_jsonl("\n".join(idle_fault_lines), {
		"reference_yaw_deg": spin_yaw_e03 * 1.08,
		"apply_suggested_track": true,
		"notify_ui": false,
	})
	t.assert_true(bool(idle_fault_res.get("ok", false)), "IDLE-estop E03 log still produces diagnostic analysis")
	t.assert_eq(int(idle_fault_res.get("seq_gaps", -1)), 0, "IDLE-estop fixture isolates estop with seq_gaps=0")
	t.assert_true(bool(idle_fault_res.get("has_fault_or_gap", false)), "IDLE-estop E03 is flagged")
	t.assert_false(bool(idle_fault_res.get("applied_suggested_track", true)), "IDLE-estop E03 does not apply track")
	t.assert_eq(str(idle_fault_res.get("track_apply_reason", "")), "fault_or_gap", "IDLE-estop sets track_apply_reason=fault_or_gap")
	t.assert_near(float(main.get_robot_config().track_mm), track_pre_oor, 0.001, "IDLE-estop preserves RobotConfig.track_mm")

	# Precedence: fault_or_gap takes precedence over no_suggested_track and out_of_range, while apply=false stays not_requested
	var estop_only_lines := clean_e03_lines.duplicate()
	estop_only_lines[0] = JSON.stringify(first_e03_record.merged({"estop": true}, true))
	var estop_only_jsonl := "\n".join(estop_only_lines)
	var fault_no_ref: Dictionary = main.import_e03_drive_jsonl(estop_only_jsonl, {"apply_suggested_track": true, "notify_ui": false})
	t.assert_eq(str(fault_no_ref.get("track_apply_reason", "")), "fault_or_gap", "fault_or_gap precedes no_suggested_track")
	var fault_oor: Dictionary = main.import_e03_drive_jsonl(estop_only_jsonl, {"reference_yaw_deg": spin_yaw_e03 * 0.4, "apply_suggested_track": true, "notify_ui": false})
	t.assert_eq(str(fault_oor.get("track_apply_reason", "")), "fault_or_gap", "fault_or_gap precedes out_of_range")
	var fault_not_req: Dictionary = main.import_e03_drive_jsonl(estop_only_jsonl, {"reference_yaw_deg": spin_yaw_e03 * 1.08, "apply_suggested_track": false, "notify_ui": false})
	t.assert_false(bool(fault_not_req.get("apply_requested", true)), "apply_suggested_track=false records apply_requested=false on faulted log")
	t.assert_eq(str(fault_not_req.get("track_apply_reason", "")), "not_requested", "apply_suggested_track=false stays not_requested on faulted log")

	# Auto-import never forwards track mutation options even on a clean E03 log; direct E03 strips UTF-8 BOM
	var auto_no_mut: Variant = main.invoke_bridge_method("importAutoDetectFile", [
		raw_e03_jsonl,
		"clean_e03.jsonl",
		{"referenceYawDeg": spin_yaw_e03 * 1.08, "applySuggestedTrack": true, "notifyUi": false},
	])
	t.assert_true((auto_no_mut is Dictionary) and bool((auto_no_mut as Dictionary).get("ok", false)), "importAutoDetectFile clean E03 succeeds")
	t.assert_false(bool((auto_no_mut as Dictionary).get("applied_suggested_track", true)), "importAutoDetectFile ignores applySuggestedTrack")
	t.assert_eq(str((auto_no_mut as Dictionary).get("track_apply_reason", "")), "not_requested", "importAutoDetectFile keeps track_apply_reason=not_requested")
	t.assert_near(float(main.get_robot_config().track_mm), track_pre_oor, 0.001, "importAutoDetectFile never mutates track_mm")
	var bom_direct_e03: Dictionary = main.import_e03_drive_jsonl("\uFEFF" + raw_e03_jsonl, {"notify_ui": false})
	t.assert_true(bool(bom_direct_e03.get("ok", false)), "Direct import_e03_drive_jsonl strips leading UTF-8 BOM")

	# Clearing virtual_e03_analysis on robot patch, noise profile, and save import
	main.apply_robot_patch({"track_mm": track_before_e03})
	t.assert_true((main.get_diagnostics().get("virtual_e03_analysis", {}) as Dictionary).is_empty(), "apply_robot_patch clears virtual_e03_analysis")
	main.import_e03_drive_jsonl(raw_e03_jsonl, {})
	t.assert_false((main.get_diagnostics().get("virtual_e03_analysis", {}) as Dictionary).is_empty(), "virtual_e03_analysis repopulated before noise clear check")
	main.set_hardware_noise_profile("harsh_floor")
	t.assert_true((main.get_diagnostics().get("virtual_e03_analysis", {}) as Dictionary).is_empty(), "set_hardware_noise_profile clears virtual_e03_analysis")
	main.set_hardware_noise_profile("nominal")
	main.import_e03_drive_jsonl(raw_e03_jsonl, {})
	main.import_save_json(ad_save_json)
	t.assert_true((main.get_diagnostics().get("virtual_e03_analysis", {}) as Dictionary).is_empty(), "import_save_json clears virtual_e03_analysis")

	# 8e. Malformed E03 inputs, telemetry-v1 routing past IDLE, fault/seq-gap detection, and >MAX_IMPORT_BYTES
	var bad_v_jsonl := "{\"v\":2,\"seq\":0,\"t_ms\":0,\"mode\":\"DRIVE\",\"enc\":[0,0],\"cmd\":[0,0],\"rpm\":[0,0]}\n{\"v\":2,\"seq\":1,\"t_ms\":20,\"mode\":\"DRIVE\",\"enc\":[10,10],\"cmd\":[10,10],\"rpm\":[10,10]}\n"
	var bad_v_res: Dictionary = main.import_e03_drive_jsonl(bad_v_jsonl, {})
	t.assert_false(bool(bad_v_res.get("ok", true)), "E03 rejects v!=1 records")
	var bad_enc_jsonl := "{\"v\":1,\"seq\":0,\"t_ms\":0,\"mode\":\"DRIVE\",\"cmd\":[0,0],\"rpm\":[0,0]}\n{\"v\":1,\"seq\":1,\"t_ms\":20,\"mode\":\"DRIVE\",\"enc\":[10,10],\"cmd\":[10,10],\"rpm\":[10,10]}\n"
	var bad_enc_res: Dictionary = main.import_e03_drive_jsonl(bad_enc_jsonl, {})
	t.assert_false(bool(bad_enc_res.get("ok", true)), "E03 rejects missing enc")
	t.assert_contains(str(bad_enc_res.get("error", "")), "enc", "Missing enc error names 'enc'")
	var bad_cmd_jsonl := "{\"v\":1,\"seq\":0,\"t_ms\":0,\"mode\":\"DRIVE\",\"enc\":[0,0],\"cmd\":[\"nan\",0],\"rpm\":[0,0]}\n{\"v\":1,\"seq\":1,\"t_ms\":20,\"mode\":\"DRIVE\",\"enc\":[10,10],\"cmd\":[10,10],\"rpm\":[10,10]}\n"
	var bad_cmd_res: Dictionary = main.import_e03_drive_jsonl(bad_cmd_jsonl, {})
	t.assert_false(bool(bad_cmd_res.get("ok", true)), "E03 rejects non-finite cmd")
	t.assert_contains(str(bad_cmd_res.get("error", "")), "cmd", "Non-finite cmd error names 'cmd'")
	var bad_rpm_jsonl := "{\"v\":1,\"seq\":0,\"t_ms\":0,\"mode\":\"DRIVE\",\"enc\":[0,0],\"cmd\":[0,0],\"rpm\":[0,\"bad\"]}\n{\"v\":1,\"seq\":1,\"t_ms\":20,\"mode\":\"DRIVE\",\"enc\":[10,10],\"cmd\":[10,10],\"rpm\":[10,10]}\n"
	var bad_rpm_res: Dictionary = main.import_e03_drive_jsonl(bad_rpm_jsonl, {})
	t.assert_false(bool(bad_rpm_res.get("ok", true)), "E03 rejects non-finite rpm")
	t.assert_contains(str(bad_rpm_res.get("error", "")), "rpm", "Non-finite rpm error names 'rpm'")
	var one_rec_jsonl := "{\"v\":1,\"seq\":0,\"t_ms\":0,\"mode\":\"DRIVE\",\"enc\":[0,0],\"cmd\":[0,0],\"rpm\":[0,0]}\n"
	var one_rec_res: Dictionary = main.import_e03_drive_jsonl(one_rec_jsonl, {})
	t.assert_false(bool(one_rec_res.get("ok", true)), "E03 rejects < 2 DRIVE records")
	var bad_line2_jsonl := "{\"v\":1,\"seq\":0,\"t_ms\":0,\"mode\":\"DRIVE\",\"enc\":[0,0],\"cmd\":[0,0],\"rpm\":[0,0]}\n{broken_json_line2\n"
	var bad_line2_res: Dictionary = main.import_e03_drive_jsonl(bad_line2_jsonl, {})
	t.assert_false(bool(bad_line2_res.get("ok", true)), "E03 rejects malformed JSON line 2")
	t.assert_contains(str(bad_line2_res.get("error", "")), "line 2", "E03 parse error includes 1-based line number")

	var ws_oversized := "   " + " ".repeat(HardwareBridge.MAX_IMPORT_BYTES + 64)
	var over_auto: Dictionary = main.import_auto_detect_text(ws_oversized, "too_big.json")
	t.assert_false(bool(over_auto.get("ok", true)), "import_auto_detect_text rejects > MAX_IMPORT_BYTES")
	t.assert_eq(str(over_auto.get("detected_kind", "")), "oversized", "MAX_IMPORT_BYTES check runs before strip_edges()")
	t.assert_eq(str(over_auto.get("detected_kind_label", "")), "Oversized File", "oversized sets detected_kind_label")
	var over_e03: Dictionary = main.import_e03_drive_jsonl(ws_oversized, {})
	t.assert_false(bool(over_e03.get("ok", true)), "import_e03_drive_jsonl rejects > MAX_IMPORT_BYTES")
	var over_e02: Dictionary = main.fit_and_apply_virtual_e02_motor_cal(ws_oversized)
	t.assert_false(bool(over_e02.get("ok", true)), "fit_and_apply_virtual_e02_motor_cal rejects > MAX_IMPORT_BYTES before strip_edges()")
	var over_save: Dictionary = main.import_save_json(ws_oversized)
	t.assert_false(bool(over_save.get("ok", true)), "import_save_json rejects > MAX_IMPORT_BYTES before strip_edges()")
	var over_rep: Dictionary = main.import_replay_json(ws_oversized)
	t.assert_false(bool(over_rep.get("ok", true)), "import_replay_json rejects > MAX_IMPORT_BYTES before strip_edges()")
	var over_mlog: Dictionary = main.import_mission_log_jsonl(ws_oversized)
	t.assert_false(bool(over_mlog.get("ok", true)), "import_mission_log_jsonl rejects > MAX_IMPORT_BYTES before strip_edges()")
	var over_rl: Dictionary = main.import_rl_policy_json(ws_oversized)
	t.assert_false(bool(over_rl.get("ok", true)), "import_rl_policy_json rejects > MAX_IMPORT_BYTES before strip_edges()")
	var over_bridge: Variant = main.invoke_bridge_method("importAutoDetectFile", [ws_oversized, "dir/a\tb\nc\r" + "x".repeat(80) + ".json"])
	t.assert_true((over_bridge is Dictionary) and not bool((over_bridge as Dictionary).get("ok", true)), "JS bridge rejects > MAX_IMPORT_BYTES")
	if over_bridge is Dictionary:
		var ob_fname := str((over_bridge as Dictionary).get("filename", ""))
		t.assert_true(ob_fname.length() <= 64, "JS bridge oversized filename truncated <= 64 chars")
		t.assert_false(ob_fname.contains("\t") or ob_fname.contains("\n") or ob_fname.contains("\r"), "JS bridge oversized filename strips control chars")

	var idle_prefixed_e02 := "{\"v\":1,\"seq\":0,\"t_ms\":0,\"mode\":\"IDLE\",\"enc\":[0,0],\"cmd\":[0,0],\"rpm\":[0,0]}\n" + raw_e02_jsonl
	var idle_e02_res: Dictionary = main.import_auto_detect_text(idle_prefixed_e02, "idle_then_bench.jsonl")
	t.assert_true(bool(idle_e02_res.get("ok", false)), "auto-detect scans past IDLE to route E02 BENCH JSONL")
	t.assert_eq(str(idle_e02_res.get("detected_kind", "")), "e02_telemetry_jsonl", "IDLE-prefixed E02 classified as e02_telemetry_jsonl")
	main.apply_robot_patch({"motor_id": "pololu_4754_70to1"})

	var bad_e02_v_jsonl := "{\"v\":2,\"seq\":0,\"t_ms\":0,\"mode\":\"BENCH\",\"cmd\":[0.5,0.5],\"rpm\":[70,70]}\n"
	var bad_e02_v_res: Dictionary = HardwareBridge.fit_motor_calibration_from_jsonl(bad_e02_v_jsonl)
	t.assert_false(bool(bad_e02_v_res.get("ok", true)), "E02 fit rejects v != 1 records")
	var bad_e02_line2_jsonl := "{\"v\":1,\"seq\":0,\"t_ms\":0,\"mode\":\"BENCH\",\"cmd\":[0.5,0.5],\"rpm\":[70,70]}\n{broken_json_line2\n"
	var bad_e02_line2_res: Dictionary = HardwareBridge.fit_motor_calibration_from_jsonl(bad_e02_line2_jsonl)
	t.assert_false(bool(bad_e02_line2_res.get("ok", true)), "E02 fit rejects malformed JSON line 2")
	t.assert_contains(str(bad_e02_line2_res.get("error", "")), "line 2", "E02 parse error includes 1-based line 2")

	var idle_prefixed_e03 := "{\"v\":1,\"seq\":0,\"t_ms\":0,\"mode\":\"IDLE\",\"enc\":[0,0],\"cmd\":[0,0],\"rpm\":[0,0]}\n" + raw_e03_jsonl
	var idle_e03_res: Dictionary = main.import_auto_detect_text(idle_prefixed_e03, "idle_then_drive.jsonl")
	t.assert_true(bool(idle_e03_res.get("ok", false)), "auto-detect scans past IDLE to route E03 DRIVE JSONL")
	t.assert_eq(str(idle_e03_res.get("detected_kind", "")), "e03_drive_jsonl", "IDLE-prefixed E03 classified as e03_drive_jsonl")
	t.assert_eq(int(idle_e03_res.get("skipped_non_drive_records", -1)), 1, "E03 counts skipped IDLE/BENCH record")

	var drive_to_bench: Dictionary = HardwareBridge.parse_caliper_or_bench_json(raw_e03_jsonl, main.get_robot_config())
	t.assert_false(bool(drive_to_bench.get("ok", true)), "parse_caliper_or_bench_json rejects DRIVE JSONL")
	t.assert_contains(str(drive_to_bench.get("error", "")), "DRIVE", "DRIVE->bench error gives actionable hint")

	var fault_gap_jsonl := (
		"{\"v\":1,\"seq\":0,\"t_ms\":0,\"mode\":\"IDLE\",\"enc\":[0,0],\"cmd\":[0,0],\"rpm\":[0,0],\"estop\":false,\"stop_reason\":null}\n"
		+ "{\"v\":1,\"seq\":1,\"t_ms\":20,\"mode\":\"DRIVE\",\"enc\":[0,0],\"cmd\":[50,50],\"rpm\":[48,49],\"estop\":false,\"stop_reason\":null}\n"
		+ "{\"v\":1,\"seq\":3,\"t_ms\":60,\"mode\":\"DRIVE\",\"enc\":[40,40],\"cmd\":[0,0],\"rpm\":[0,0],\"estop\":true,\"stop_reason\":\"ESTOP_PRESSED\"}\n"
	)
	var fault_res: Dictionary = main.import_e03_drive_jsonl(fault_gap_jsonl, {})
	t.assert_true(bool(fault_res.get("ok", false)), "E03 fault/gap log analyzes cleanly")
	var safety_res: Dictionary = fault_res.get("safety", {}) as Dictionary
	t.assert_true(bool(safety_res.get("estop_triggered", false)), "E03 safety.estop_triggered=true")
	t.assert_contains(safety_res.get("stop_reasons", []) as Array, "ESTOP_PRESSED", "E03 safety.stop_reasons records ESTOP_PRESSED")
	t.assert_eq(int(fault_res.get("seq_gaps", -1)), 1, "E03 detects seq gap 1->3")
	t.assert_eq(int(fault_res.get("skipped_non_drive_records", -1)), 1, "E03 counts skipped IDLE row")
	t.assert_contains(str(fault_res.get("summary", "")), "WARN:", "E03 summary includes WARN token on fault/gap")
	var summ_str := str(fault_res.get("summary", ""))
	t.assert_lt(summ_str.find("WARN: seq_gaps=1"), summ_str.find("WARN: estop="), "WARN: seq_gaps emitted before stop-reasons summary")
	if e_lbl_chk != null:
		t.assert_eq(e_lbl_chk.get_theme_color("font_color"), HudThemeHelpers.COL_RED_TEXT, "Fault/gap styles VirtualE02E03ResultLabel with COL_RED_TEXT")

	# Cap distinct stop_reasons at 16 + deduplicated distinct overflow count
	var many_stops_lines := PackedStringArray()
	for s_idx in range(20):
		var sr_tok := "STOP_%02d_%s" % [s_idx, "R".repeat(80)]
		var seq_i := s_idx * 2 if s_idx == 19 else s_idx
		many_stops_lines.append("{\"v\":1,\"seq\":%d,\"t_ms\":%d,\"mode\":\"DRIVE\",\"enc\":[%d,%d],\"cmd\":[50,50],\"rpm\":[48,49],\"estop\":false,\"stop_reason\":\"%s\"}" % [
			seq_i, s_idx * 20, s_idx * 10, s_idx * 10, sr_tok
		])
	for dup_idx in range(4):
		var dup_seq := 39 + dup_idx
		many_stops_lines.append("{\"v\":1,\"seq\":%d,\"t_ms\":%d,\"mode\":\"DRIVE\",\"enc\":[%d,%d],\"cmd\":[50,50],\"rpm\":[48,49],\"estop\":false,\"stop_reason\":\"STOP_16_%s\"}" % [
			dup_seq, (20 + dup_idx) * 20, (20 + dup_idx) * 10, (20 + dup_idx) * 10, "R".repeat(80)
		])
	var many_stops_res: Dictionary = HardwareBridge.analyze_e03_drive_jsonl("\n".join(many_stops_lines), main.get_robot_config(), {})
	t.assert_true(bool(many_stops_res.get("ok", false)), "20-stop-reason E03 log analyzes cleanly")
	var ms_safety: Dictionary = many_stops_res.get("safety", {}) as Dictionary
	var ms_reasons: Array = ms_safety.get("stop_reasons", []) as Array
	t.assert_eq(ms_reasons.size(), 16, "E03 caps distinct safety.stop_reasons at 16")
	t.assert_eq(int(ms_safety.get("stop_reason_overflow", 0)), 4, "E03 deduplicates repeated overflowing stop_reasons (overflow=4, not 8)")
	for ms_r in ms_reasons:
		t.assert_true(str(ms_r).length() <= 64, "Each sanitized stop_reason <= 64 chars")
	var ms_sum := str(many_stops_res.get("summary", ""))
	t.assert_contains(ms_sum, "+4 more", "E03 summary includes +4 more overflow token")
	t.assert_lt(ms_sum.find("WARN: seq_gaps=1"), ms_sum.find("WARN: estop="), "WARN: seq_gaps precedes capped stops summary")

	# Non-boolean estop & null JSON/opts Variant guards must reject cleanly without cast errors
	var bad_estop_null := "{\"v\":1,\"seq\":0,\"t_ms\":0,\"mode\":\"DRIVE\",\"enc\":[0,0],\"cmd\":[50,50],\"rpm\":[48,49],\"estop\":null}\n{\"v\":1,\"seq\":1,\"t_ms\":20,\"mode\":\"DRIVE\",\"enc\":[10,10],\"cmd\":[50,50],\"rpm\":[48,49],\"estop\":false}\n"
	var bad_estop_res: Dictionary = HardwareBridge.analyze_e03_drive_jsonl(bad_estop_null, main.get_robot_config(), {})
	t.assert_false(bool(bad_estop_res.get("ok", true)), "E03 rejects null estop cleanly")
	t.assert_contains(str(bad_estop_res.get("error", "")), "estop", "E03 null estop error mentions estop")
	var bad_estop_str := "{\"v\":1,\"seq\":0,\"t_ms\":0,\"mode\":\"DRIVE\",\"enc\":[0,0],\"cmd\":[50,50],\"rpm\":[48,49],\"estop\":\"false\"}\n{\"v\":1,\"seq\":1,\"t_ms\":20,\"mode\":\"DRIVE\",\"enc\":[10,10],\"cmd\":[50,50],\"rpm\":[48,49],\"estop\":false}\n"
	var bad_estop_str_res: Dictionary = HardwareBridge.analyze_e03_drive_jsonl(bad_estop_str, main.get_robot_config(), {})
	t.assert_false(bool(bad_estop_str_res.get("ok", true)), "E03 rejects string estop cleanly")

	# Non-string stop_reason and missing/malformed seq must be rejected so they cannot bypass fault_or_gap
	var track_before_malformed := float(main.get_robot_config().track_mm)
	for bad_sr_case in [
		["int stop_reason", 123],
		["bool stop_reason", true],
		["array stop_reason", ["estop"]],
	]:
		var bad_sr_lines := clean_e03_lines.duplicate()
		bad_sr_lines[0] = JSON.stringify(first_e03_record.merged({"stop_reason": bad_sr_case[1]}, true))
		var bad_sr_res: Dictionary = main.import_e03_drive_jsonl("\n".join(bad_sr_lines), {
			"reference_yaw_deg": spin_yaw_e03 * 1.08,
			"apply_suggested_track": true,
			"notify_ui": false,
		})
		t.assert_false(bool(bad_sr_res.get("ok", true)), "E03 rejects %s" % str(bad_sr_case[0]))
		t.assert_contains(str(bad_sr_res.get("error", "")), "stop_reason", "%s error names stop_reason" % str(bad_sr_case[0]))
	for bad_seq_case in [
		["null seq", null],
		["string seq", "bad"],
		["negative seq", -1],
		["fractional seq", 1.5],
		["large fractional seq", 100000.5],
		["huge seq", 1e30],
	]:
		var bad_seq_lines := clean_e03_lines.duplicate()
		bad_seq_lines[0] = JSON.stringify(first_e03_record.merged({"seq": bad_seq_case[1]}, true))
		var bad_seq_res: Dictionary = main.import_e03_drive_jsonl("\n".join(bad_seq_lines), {
			"reference_yaw_deg": spin_yaw_e03 * 1.08,
			"apply_suggested_track": true,
			"notify_ui": false,
		})
		t.assert_false(bool(bad_seq_res.get("ok", true)), "E03 rejects %s" % str(bad_seq_case[0]))
		t.assert_contains(str(bad_seq_res.get("error", "")), "seq", "%s error names seq" % str(bad_seq_case[0]))
	var missing_seq_rec := first_e03_record.duplicate(true)
	missing_seq_rec.erase("seq")
	var missing_seq_lines := clean_e03_lines.duplicate()
	missing_seq_lines[0] = JSON.stringify(missing_seq_rec)
	var missing_seq_res: Dictionary = main.import_e03_drive_jsonl("\n".join(missing_seq_lines), {
		"reference_yaw_deg": spin_yaw_e03 * 1.08,
		"apply_suggested_track": true,
		"notify_ui": false,
	})
	t.assert_false(bool(missing_seq_res.get("ok", true)), "E03 rejects missing seq")
	t.assert_contains(str(missing_seq_res.get("error", "")), "seq", "missing seq error names seq")
	t.assert_near(float(main.get_robot_config().track_mm), track_before_malformed, 0.001, "Malformed stop_reason/seq inputs never mutate track_mm")

	var checklist_md := HardwareBridge.format_pico2_bench_checklist_md(main.get_robot_config())
	t.assert_contains(checklist_md, "fault_or_gap", "pico2_bench_checklist.md documents fault_or_gap E03 track guard")

	var null_v_res: Dictionary = main.import_auto_detect_text("{\"v\":null,\"mode\":\"DRIVE\"}", "null_v.json", {"suppressErrorToast": null, "oversizedBytes": null, "notifyUi": null})
	t.assert_false(bool(null_v_res.get("ok", true)), "import_auto_detect_text handles null v and null opts cleanly")

	# 8f. apply_headless_sweep_config() moved onto Main & atomic rejection
	var sw_ok: Dictionary = main.apply_headless_sweep_config({
		"world_id": "world-cw-line-sq-adv-align",
		"seed": 105,
		"controller_mode": "classical",
		"robot_patch": {"track_mm": 202.0},
	})
	t.assert_true(bool(sw_ok.get("ok", false)), "main.apply_headless_sweep_config applies valid sweep config")
	t.assert_eq(str(main.get_diagnostics().get("world_id", "")), "world-cw-line-sq-adv-align", "apply_headless_sweep_config updates world_id")
	t.assert_eq(int(main.get_diagnostics().get("seed", -1)), 105, "apply_headless_sweep_config updates seed")
	var sw_bad: Dictionary = main.apply_headless_sweep_config({
		"world_id": "nonexistent-world-xyz",
		"seed": 999,
	})
	t.assert_false(bool(sw_bad.get("ok", true)), "apply_headless_sweep_config rejects unknown world_id")
	t.assert_eq(str(main.get_diagnostics().get("world_id", "")), "world-cw-line-sq-adv-align", "Invalid sweep config preserves existing world_id atomically")
	t.assert_eq(int(main.get_diagnostics().get("seed", -1)), 105, "Invalid sweep config preserves existing seed atomically")
	t.assert_false(main.has_method("_summarize_camera_read"), "Zero-caller _summarize_camera_read removed from Main")

	# 8g. UI wiring for AutoImportTextBtn, LoadLocalFileBtn, lbl_save_status, StatusToast, suppressErrorToast & token sanitization
	t.assert_not_null(main.hud, "Main.hud is attached for UI wiring checks")
	if main.hud != null:
		var auto_btn := main.hud.find_child("AutoImportTextBtn", true, false) as Button
		var load_btn := main.hud.find_child("LoadLocalFileBtn", true, false) as Button
		var edit_box := main.hud.find_child("SaveRlJsonTextEdit", true, false) as TextEdit
		var save_lbl := main.hud.find_child("SaveStatusLabel", true, false) as Label
		var toast_panel := main.hud.find_child("StatusToast", true, false) as PanelContainer
		t.assert_not_null(auto_btn, "AutoImportTextBtn exists in HudSaveRlTab")
		t.assert_not_null(edit_box, "SaveRlJsonTextEdit exists in HudSaveRlTab")
		t.assert_not_null(save_lbl, "SaveStatusLabel exists in HudSaveRlTab")
		t.assert_not_null(toast_panel, "StatusToast exists in HudController")
		if edit_box != null:
			t.assert_contains(edit_box.placeholder_text, "E02/E03", "SaveRlJsonTextEdit placeholder mentions E02/E03")
		if auto_btn != null and edit_box != null and save_lbl != null:
			edit_box.text = raw_e03_jsonl
			auto_btn.pressed.emit()
			t.assert_contains(save_lbl.text, "Swap Parts → Bench Fit Editor", "AutoImportTextBtn updates lbl_save_status with Swap Parts readout hint")
			t.assert_contains(save_lbl.text, "[display-only]", "AutoImportTextBtn updates lbl_save_status with [display-only]")
		if load_btn != null and edit_box != null and save_lbl != null:
			edit_box.text = ad_mlog_jsonl
			load_btn.pressed.emit()
			main.set_replay_active(false)
			t.assert_contains(save_lbl.text, "Mission Log", "LoadLocalFileBtn headless fallback updates lbl_save_status for mission_log_v1")
			main.import_auto_detect_text(ad_save_json, "s.json")
			t.assert_contains(save_lbl.text, "Scenario Save", "lbl_save_status updated for arena_sim_save")
			main.import_auto_detect_text(ad_replay_json, "r.json")
			main.set_replay_active(false)
			t.assert_contains(save_lbl.text, "Match Replay", "lbl_save_status updated for arena_sim_replay")
			main.import_auto_detect_text(ad_rl_json, "p.json")
			t.assert_contains(save_lbl.text, "RL Policy", "lbl_save_status updated for rl_policy")
			main.import_auto_detect_text(ad_caliper_json, "c.json")
			t.assert_contains(save_lbl.text, "Caliper / Motor Bench", "lbl_save_status updated for caliper_or_motor_bench")
			main.import_auto_detect_text(raw_e02_jsonl, "e2.jsonl")
			t.assert_contains(save_lbl.text, "E02 Motor Bench Telemetry", "lbl_save_status updated for e02_telemetry_jsonl")
			main.apply_robot_patch({"motor_id": "pololu_4754_70to1"})
		if toast_panel != null and save_lbl != null:
			main.hud.hide_toast()
			var sup_raw: Variant = main.invoke_bridge_method("importAutoDetectFile", ["{\"schema\":\"bad\t\n" + "X".repeat(120) + "\"}", "very_long_" + "a".repeat(80) + ".json", {"suppressErrorToast": true}])
			t.assert_true(sup_raw is Dictionary, "importAutoDetectFile with suppressErrorToast returns Dictionary")
			var sup_res: Dictionary = sup_raw as Dictionary
			t.assert_false(bool(sup_res.get("ok", true)), "suppressErrorToast still returns ok=false on invalid schema")
			t.assert_false(toast_panel.visible, "suppressErrorToast=true suppresses Godot StatusToast")
			t.assert_true(str(sup_res.get("filename", "")).length() <= 64, "Echoed filename sanitized/truncated <= 64 chars")
			t.assert_false(str(sup_res.get("error", "")).contains("\t"), "Sanitized schema token strips control chars")
			t.assert_false(str(sup_res.get("error", "")).contains("X".repeat(65)), "Echoed schema token truncated <= 64 chars")
			t.assert_contains(save_lbl.text, "Rejected", "suppressErrorToast=true still updates lbl_save_status")
			t.assert_eq(save_lbl.get_theme_color("font_color"), HudThemeHelpers.COL_RED_TEXT, "Rejected auto-import styles SaveStatusLabel with COL_RED_TEXT")

			# Subsequent non-error HUD action resets SaveStatusLabel color from COL_RED_TEXT back to COL_CYAN
			var chk_rl_reset := main.hud.find_child("Pico2IncludeRlPolicyCheck", true, false) as CheckButton
			if chk_rl_reset != null:
				chk_rl_reset.button_pressed = true
				t.assert_eq(save_lbl.get_theme_color("font_color"), HudThemeHelpers.COL_CYAN, "Pico2IncludeRlPolicyCheck toggle resets SaveStatusLabel color to COL_CYAN")
				chk_rl_reset.button_pressed = false

			# Faulted E03 via importAutoDetectFile honors suppressErrorToast (clearing stale toast) and keeps toast visible when unsuppressed
			main.hud.show_toast("STALE_TOAST_BEFORE_SUPPRESSED_E03", false)
			var fault_ad_raw: Variant = main.invoke_bridge_method("importAutoDetectFile", [fault_gap_jsonl, "faulted_e03.jsonl", {"suppressErrorToast": true}])
			t.assert_true((fault_ad_raw is Dictionary) and bool((fault_ad_raw as Dictionary).get("ok", false)), "Faulted E03 importAutoDetectFile succeeds")
			if fault_ad_raw is Dictionary:
				var fad := fault_ad_raw as Dictionary
				t.assert_true(bool(fad.get("has_fault_or_gap", false)), "Faulted E03 exposes has_fault_or_gap=true")
				t.assert_eq(str(fad.get("detected_kind_label", "")), "E03 Floor Drive Telemetry (JSONL)", "E03 exposes detected_kind_label")
			t.assert_false(toast_panel.visible, "suppressErrorToast=true clears stale toast and suppresses Godot StatusToast for faulted E03")
			t.assert_eq(save_lbl.get_theme_color("font_color"), HudThemeHelpers.COL_RED_TEXT, "Faulted E03 auto-import styles SaveStatusLabel with COL_RED_TEXT")
			t.assert_contains(save_lbl.text, "Swap Parts → Bench Fit Editor): WARN:", "Faulted E03 SaveStatusLabel hoists WARN details immediately after Bench Fit Editor hint")

			# Unsuppressed faulted E03 auto-import MUST keep StatusToast visible (regression guard for _notify_auto_import_ui)
			main.hud.hide_toast()
			var fault_unsup_ad: Dictionary = main.import_auto_detect_text(fault_gap_jsonl, "faulted_desktop.jsonl", {"suppressErrorToast": false})
			t.assert_true(bool(fault_unsup_ad.get("ok", false)), "Unsuppressed faulted E03 auto-import succeeds")
			t.assert_true(toast_panel.visible, "Unsuppressed faulted E03 auto-import keeps Godot StatusToast visible")
			var fault_toast_lbl := toast_panel.get_child(0) as Label if toast_panel.get_child_count() > 0 else null
			if fault_toast_lbl != null:
				t.assert_contains(fault_toast_lbl.text, "Swap Parts → Bench Fit Editor): WARN:", "Faulted E03 Godot StatusToast hoists WARN details immediately after Bench Fit Editor label")

			# Direct import_e03_drive_jsonl with suppress_error_toast=true clears an already-visible stale toast
			main.hud.show_toast("STALE_BEFORE_DIRECT_E03", false)
			var direct_sup_e03: Dictionary = main.import_e03_drive_jsonl(fault_gap_jsonl, {"suppress_error_toast": true})
			t.assert_true(bool(direct_sup_e03.get("ok", false)), "Direct suppressed faulted E03 import succeeds")
			t.assert_false(toast_panel.visible, "Direct import_e03_drive_jsonl with suppress_error_toast=true clears stale toast")

			# ExportBenchJsonBtn in HudPartsTab exports valid caliper-bench/1 JSON
			var exp_bench_btn := main.hud.find_child("ExportBenchJsonBtn", true, false) as Button
			t.assert_not_null(exp_bench_btn, "ExportBenchJsonBtn exists in HudPartsTab")
			if exp_bench_btn != null and edit_box != null:
				edit_box.text = ""
				exp_bench_btn.pressed.emit()
				t.assert_contains(edit_box.text, "\"caliper-bench/1\"", "ExportBenchJsonBtn populates SaveRlJsonTextEdit with caliper-bench/1 JSON")
				t.assert_eq(save_lbl.get_theme_color("font_color"), HudThemeHelpers.COL_CYAN, "ExportBenchJsonBtn resets SaveStatusLabel to COL_CYAN")

			# Real >240-char error reaches StatusToast and gets clamped to exact 240 chars ending with "..."
			var long_save_err := JSON.stringify({"schema": "arena-sim/save/1", "world_id": "bad_" + "w".repeat(280), "items": []})
			var unsup_res: Dictionary = main.import_auto_detect_text(long_save_err, "bad_" + "z".repeat(40) + ".json", {"suppressErrorToast": false})
			t.assert_false(bool(unsup_res.get("ok", true)), "unsuppressed >240-char save error fails")
			t.assert_true(toast_panel.visible, "suppressErrorToast=false displays Godot StatusToast")
			var toast_lbl := toast_panel.get_child(0) as Label if toast_panel.get_child_count() > 0 else null
			t.assert_not_null(toast_lbl, "StatusToast contains Label child")
			if toast_lbl != null:
				t.assert_eq(toast_lbl.text.length(), 240, "StatusToast text clamped to exact 240 chars on >240-char error")
				t.assert_true(toast_lbl.text.ends_with("..."), "StatusToast clamped text ends with '...'")
				# Word boundary at index 240 must still preserve '...' ellipsis
				main.hud.show_toast("a".repeat(239) + " " + "b".repeat(20), true)
				t.assert_eq(toast_lbl.text.length(), 240, "StatusToast keeps exact 240 chars when space falls at index 239/240")
				t.assert_true(toast_lbl.text.ends_with("..."), "StatusToast keeps '...' when space falls at index 239/240")
			main.hud.hide_toast()

			# oversizedBytes metadata branch via invoke_bridge_method (suppressErrorToast=true)
			var ov_raw: Variant = main.invoke_bridge_method("importAutoDetectFile", ["", "dir/big\tfile_" + "a".repeat(80) + ".json", {"suppressErrorToast": true, "oversizedBytes": HardwareBridge.MAX_IMPORT_BYTES + 64}])
			t.assert_true(ov_raw is Dictionary, "importAutoDetectFile oversizedBytes returns Dictionary")
			if ov_raw is Dictionary:
				var ov_d := ov_raw as Dictionary
				t.assert_false(bool(ov_d.get("ok", true)), "oversizedBytes returns ok=false")
				t.assert_eq(str(ov_d.get("detected_kind", "")), "oversized", "oversizedBytes sets detected_kind=oversized")
				t.assert_eq(str(ov_d.get("detected_kind_label", "")), "Oversized File", "oversizedBytes sets detected_kind_label")
				t.assert_true(str(ov_d.get("filename", "")).length() <= 64, "oversizedBytes truncates filename <= 64 chars")
				t.assert_false(str(ov_d.get("filename", "")).contains("\t"), "oversizedBytes strips control chars from filename")
			t.assert_false(toast_panel.visible, "oversizedBytes with suppressErrorToast=true suppresses StatusToast")
			t.assert_contains(save_lbl.text, "Rejected", "oversizedBytes updates SaveStatusLabel")
			t.assert_eq(save_lbl.get_theme_color("font_color"), HudThemeHelpers.COL_RED_TEXT, "oversizedBytes styles SaveStatusLabel with COL_RED_TEXT")

			# BenchTrackSpin accepts up to 260.0 mm matching TrackMmSpin and E03 track bounds
			var bench_track_spin := main.hud.find_child("BenchTrackSpin", true, false) as SpinBox
			t.assert_not_null(bench_track_spin, "BenchTrackSpin exists in HudPartsTab")
			if bench_track_spin != null:
				t.assert_eq(bench_track_spin.max_value, 260.0, "BenchTrackSpin max_value is 260.0 mm")
				main.apply_robot_patch({"track_mm": 255.0})
				t.assert_true(is_equal_approx(bench_track_spin.value, 255.0), "BenchTrackSpin syncs 255.0 mm without clamping at 240")
				main.apply_robot_patch({"track_mm": track_before_e03})

			# Manual ImportRlBtn displays rl-policy/2 when loading an MLP policy
			var import_rl_btn := main.hud.find_child("ImportRlBtn", true, false) as Button
			var mlp_policy_txt := FileAccess.get_file_as_string("res://data/rl_mlp_sensed_pico2_cem.json")
			t.assert_not_null(import_rl_btn, "ImportRlBtn exists in HudSaveRlTab")
			t.assert_false(mlp_policy_txt.is_empty(), "Bundled rl_mlp_sensed_pico2_cem.json is readable")
			if import_rl_btn != null and edit_box != null and not mlp_policy_txt.is_empty():
				edit_box.text = mlp_policy_txt
				import_rl_btn.pressed.emit()
				t.assert_contains(save_lbl.text, "rl-policy/2", "ImportRlBtn displays rl-policy/2 for MLP policy")
				t.assert_false(save_lbl.text.contains("rl-policy/1"), "ImportRlBtn does not hardcode rl-policy/1 for MLP policy")
				main.hud.hide_toast()

			# set_save_status_text clamps >240-char strings and reflected caliper keys are sanitized; SampleBenchJsonBtn clears error tone
			main.hud.set_save_status_text("R".repeat(400), true)
			t.assert_eq(save_lbl.text.length(), 240, "SaveStatusLabel clamps >240-char text to exact 240 chars")
			t.assert_true(save_lbl.text.ends_with("..."), "SaveStatusLabel clamped text ends with '...'")
			var bad_key_cal := JSON.stringify({"schema": "caliper-bench/1", "robot": {"K".repeat(300): 1.0}})
			var bad_key_res: Dictionary = HardwareBridge.parse_caliper_or_bench_json(bad_key_cal, main.get_robot_config())
			t.assert_false(bool(bad_key_res.get("ok", true)), "Unknown caliper robot field rejected")
			t.assert_false(str(bad_key_res.get("error", "")).contains("K".repeat(65)), "Reflected caliper field name sanitized <= 64 chars")
			var tpl_btn := main.hud.find_child("SampleBenchJsonBtn", true, false) as Button
			t.assert_not_null(tpl_btn, "SampleBenchJsonBtn exists in HudSaveRlTab")
			if tpl_btn != null:
				tpl_btn.pressed.emit()
				t.assert_eq(save_lbl.get_theme_color("font_color"), HudThemeHelpers.COL_CYAN, "SampleBenchJsonBtn resets SaveStatusLabel color to COL_CYAN")
				main.hud.hide_toast()

			# suppressErrorToast=true hides any stale visible Godot StatusToast (preventing simultaneous green+red toasts on web)
			main.hud.show_toast("Stale green toast", false)
			t.assert_true(toast_panel.visible, "Stale green toast is visible before suppressed rejection")
			var sup_hide_res: Dictionary = main.import_auto_detect_text("{}", "no_schema.json", {"suppressErrorToast": true})
			t.assert_false(bool(sup_hide_res.get("ok", true)), "Missing schema JSON object rejected")
			t.assert_contains(str(sup_hide_res.get("error", "")), "Missing 'schema' field", "Empty/missing schema reports actionable Missing 'schema' field message")
			t.assert_false(toast_panel.visible, "suppressErrorToast=true hides stale Godot StatusToast")

			# opts["notify_ui"] = false suppresses SaveStatusLabel and StatusToast across ALL auto-import formats
			var silent_cases: Array = [
				["e03_drive_jsonl", raw_e03_jsonl, "silent_e03.jsonl", false],
				["caliper_or_motor_bench", ad_caliper_json, "silent_cal.json", false],
				["e02_telemetry_jsonl", raw_e02_jsonl, "silent_e02.jsonl", false],
				["arena_sim_replay", ad_replay_json, "silent_rep.json", true],
				["mission_log_v1", ad_mlog_jsonl, "silent_mlog.jsonl", true],
				["arena_sim_save", ad_save_json, "silent_save.json", false],
				["rl_policy", ad_rl_json, "silent_rl.json", false],
			]
			for sc in silent_cases:
				save_lbl.text = "KEEP_STATUS_UNCHANGED"
				main.hud.hide_toast()
				var s_res: Dictionary = main.import_auto_detect_text(str(sc[1]), str(sc[2]), {"notify_ui": false})
				t.assert_true(bool(s_res.get("ok", false)), "notify_ui=false %s import succeeds" % str(sc[0]))
				t.assert_eq(save_lbl.text, "KEEP_STATUS_UNCHANGED", "notify_ui=false %s leaves SaveStatusLabel untouched" % str(sc[0]))
				t.assert_false(toast_panel.visible, "notify_ui=false %s suppresses StatusToast" % str(sc[0]))
				if bool(sc[3]):
					main.set_replay_active(false)
			save_lbl.text = "KEEP_STATUS_UNCHANGED"
			main.hud.hide_toast()
			var s_rej: Dictionary = main.import_auto_detect_text("{bad", "silent_bad.json", {"notify_ui": false})
			t.assert_false(bool(s_rej.get("ok", true)), "notify_ui=false bad payload fails")
			t.assert_eq(save_lbl.text, "KEEP_STATUS_UNCHANGED", "notify_ui=false rejection leaves SaveStatusLabel untouched")
			t.assert_false(toast_panel.visible, "notify_ui=false rejection suppresses StatusToast")
			main.apply_robot_patch({"motor_id": "pololu_4754_70to1"})

			# apply_suggested_track=true out-of-range shows [track skipped: out_of_range] with COL_AMBER and auto-expands BenchCalPanel
			var bench_cal_panel_chk := main.hud.find_child("BenchCalPanel", true, false) as VBoxContainer
			if bench_cal_panel_chk != null:
				bench_cal_panel_chk.visible = false
			var e03_oor_ui: Dictionary = main.import_e03_drive_jsonl(raw_e03_jsonl, {"reference_yaw_deg": spin_yaw_e03 * 0.4, "apply_suggested_track": true})
			t.assert_eq(str(e03_oor_ui.get("track_apply_reason", "")), "out_of_range", "UI out-of-range sets track_apply_reason=out_of_range")
			if bench_cal_panel_chk != null:
				t.assert_true(bench_cal_panel_chk.visible, "Fresh E03 import auto-expands BenchCalPanel for readout visibility")
			if e_lbl_chk != null:
				t.assert_contains(e_lbl_chk.text, "[track skipped: out_of_range]", "VirtualE02E03ResultLabel displays [track skipped: out_of_range]")
				t.assert_eq(e_lbl_chk.get_theme_color("font_color"), HudThemeHelpers.COL_AMBER, "Out-of-range skipped track uses COL_AMBER warning tone")
				# run_virtual_e02_e03_bench clears stale virtual_e03_analysis
				main.run_virtual_e02_e03_bench({})
				t.assert_true((main.get_diagnostics().get("virtual_e03_analysis", {}) as Dictionary).is_empty(), "run_virtual_e02_e03_bench clears virtual_e03_analysis")
				t.assert_contains(e_lbl_chk.text, "Virtual E02/E03 Bench: click Run Virtual E02/E03 Lab", "VirtualE02E03ResultLabel resets when virtual_e03_analysis clears")
				t.assert_eq(e_lbl_chk.get_theme_color("font_color"), HudThemeHelpers.COL_MUTED, "Reset VirtualE02E03ResultLabel uses COL_MUTED")
				# Preflight readout is updated on click, replaced by re-importing the SAME E03 log via virtual_e03_rev, and not clobbered when E03 clears
				main.import_e03_drive_jsonl(raw_e03_jsonl, {})
				var pf_btn := main.hud.find_child("RunVirtualPreflightBtn", true, false) as Button
				t.assert_not_null(pf_btn, "RunVirtualPreflightBtn exists in HudPartsTab")
				if pf_btn != null:
					pf_btn.pressed.emit()
					var pf_txt := e_lbl_chk.text
					t.assert_false(pf_txt.contains("E03 Drive Analysis"), "Preflight click updates VirtualE02E03ResultLabel")
					main.import_e03_drive_jsonl(raw_e03_jsonl, {})
					t.assert_contains(e_lbl_chk.text, "E03 Drive Analysis", "Re-importing identical E03 log refreshes label via virtual_e03_rev")
					pf_btn.pressed.emit()
					pf_txt = e_lbl_chk.text
					main.apply_robot_patch({"track_mm": track_before_e03})
					t.assert_eq(e_lbl_chk.text, pf_txt, "Clearing virtual_e03_analysis does not clobber Preflight readout")

	# 0-arg import_e03_drive_jsonl compatibility + Main.import_auto_detect_file_path helper (missing, BOM, >10 MiB)
	var zero_arg_e03: Dictionary = main.import_e03_drive_jsonl()
	t.assert_false(bool(zero_arg_e03.get("ok", true)), "0-arg main.import_e03_drive_jsonl() works cleanly")
	var missing_path_res: Dictionary = main.import_auto_detect_file_path("user://definitely_missing_arena_sim_file.json")
	t.assert_false(bool(missing_path_res.get("ok", true)), "main.import_auto_detect_file_path fails cleanly on missing file")
	t.assert_eq(str(missing_path_res.get("detected_kind", "")), "io_error", "missing file sets detected_kind=io_error")

	var bom_path := "user://test_v23_bom_save.json"
	var bom_f := FileAccess.open(bom_path, FileAccess.WRITE)
	t.assert_not_null(bom_f, "Can create temporary UTF-8 BOM test file in user://")
	if bom_f != null:
		bom_f.store_buffer(PackedByteArray([0xEF, 0xBB, 0xBF]))
		bom_f.store_buffer(ad_save_json.to_utf8_buffer())
		bom_f.close()
		var bom_res: Dictionary = main.import_auto_detect_file_path(bom_path)
		t.assert_true(bool(bom_res.get("ok", false)), "main.import_auto_detect_file_path strips UTF-8 BOM and imports Save/1")
		t.assert_eq(str(bom_res.get("detected_kind", "")), "arena_sim_save", "UTF-8 BOM Save/1 detected as arena_sim_save")
		DirAccess.remove_absolute(ProjectSettings.globalize_path(bom_path))

	var big_path := "user://test_v23_oversized.json"
	var big_f := FileAccess.open(big_path, FileAccess.WRITE)
	t.assert_not_null(big_f, "Can create temporary oversized test file in user://")
	if big_f != null:
		var pad := PackedByteArray()
		pad.resize(SimImportGuards.MAX_IMPORT_BYTES + 16)
		pad.fill(0x20)
		big_f.store_buffer(pad)
		big_f.close()
		var big_res: Dictionary = main.import_auto_detect_file_path(big_path, {"suppressErrorToast": true})
		t.assert_false(bool(big_res.get("ok", true)), "main.import_auto_detect_file_path rejects > MAX_IMPORT_BYTES file")
		t.assert_eq(str(big_res.get("detected_kind", "")), "oversized", "oversized file path sets detected_kind=oversized")
		DirAccess.remove_absolute(ProjectSettings.globalize_path(big_path))

	# MainJsBridge raw JSON dispatch cap genuinely blocks state-mutating oversized payloads
	main.set_paused(false)
	var bridge_helper := MainJsBridge.new()
	bridge_helper.on_js_bridge_dispatch(main, ["setPaused", " ".repeat(MainJsBridge.MAX_BRIDGE_ARGS_JSON_CHARS + 16) + "[true]"], 1, 1)
	t.assert_false(bool(main.get_diagnostics().get("paused", true)), "MainJsBridge.on_js_bridge_dispatch rejects oversized raw_args_json without mutating state")

	# Streaming fit_motor_calibration_from_jsonl matches fit_motor_calibration_side verbatim (including leading <4-sample glitch)
	var glitch_prefix := JSON.stringify({"v": 1, "seq": 0, "t_ms": 100, "mode": "BENCH", "cmd": [0.15, 0.15], "rpm": [12.0, 11.0]}) + "\n" \
		+ JSON.stringify({"v": 1, "seq": 1, "t_ms": 120, "mode": "BENCH", "cmd": [0.15, 0.15], "rpm": [14.0, 13.0]}) + "\n"
	var parity_e02_jsonl := glitch_prefix + raw_e02_jsonl
	var parity_recs: Array = []
	for p_ln in parity_e02_jsonl.split("\n", false):
		var p_obj: Variant = JSON.parse_string(p_ln)
		if p_obj is Dictionary and str((p_obj as Dictionary).get("mode", "")) == "BENCH":
			parity_recs.append(p_obj)
	var stream_fit := HardwareBridge.fit_motor_calibration_from_jsonl(parity_e02_jsonl)
	var batch_fit_l := HardwareBridge.fit_motor_calibration_side(parity_recs, "left")
	var batch_fit_r := HardwareBridge.fit_motor_calibration_side(parity_recs, "right")
	t.assert_true(bool(stream_fit.get("ok", false)) and bool(batch_fit_l.get("ok", false)) and bool(batch_fit_r.get("ok", false)), "Both streaming and batch E02 fits succeed with glitch prefix")
	for side_pair in [["left", batch_fit_l], ["right", batch_fit_r]]:
		var sk: String = str(side_pair[0])
		var bf: Dictionary = side_pair[1] as Dictionary
		var sf: Dictionary = stream_fit.get(sk, {}) as Dictionary
		t.assert_eq(float(sf.get("k_rpm_per_duty", -1.0)), float(bf.get("k_rpm_per_duty", -2.0)), "Streaming vs batch E02 %s k_rpm_per_duty exact parity" % sk)
		t.assert_eq(float(sf.get("deadband_duty", -1.0)), float(bf.get("deadband_duty", -2.0)), "Streaming vs batch E02 %s deadband_duty exact parity" % sk)
		t.assert_eq(sf.get("tau_s", -1.0), bf.get("tau_s", -2.0), "Streaming vs batch E02 %s tau_s exact parity" % sk)
		t.assert_eq(float(sf.get("rms_residual_rpm", -1.0)), float(bf.get("rms_residual_rpm", -2.0)), "Streaming vs batch E02 %s rms_residual_rpm exact parity" % sk)
		t.assert_eq(sf.get("points", []), bf.get("points", ["diff"]), "Streaming vs batch E02 %s points exact parity" % sk)
	var e02_given_drive := HardwareBridge.fit_motor_calibration_from_jsonl(raw_e03_jsonl)
	t.assert_false(bool(e02_given_drive.get("ok", true)), "fit_motor_calibration_from_jsonl rejects DRIVE-only E03 log")
	t.assert_contains(str(e02_given_drive.get("error", "")), "E03 DRIVE records", "fit_motor_calibration_from_jsonl gives actionable DRIVE hint")

	# camelCase option normalization works across both JS bridge and direct GDScript E03 calls + legacy 4-arg facade bool
	var camel_js_e03: Variant = main.invoke_bridge_method("importE03DriveJsonl", [raw_e03_jsonl, {"referenceYawDeg": spin_yaw_e03 * 0.9, "applySuggestedTrack": false}])
	t.assert_true((camel_js_e03 is Dictionary) and (camel_js_e03 as Dictionary).has("suggested_track_mm"), "importE03DriveJsonl honors camelCase referenceYawDeg via bridge")
	var camel_gd_e03: Dictionary = main.import_e03_drive_jsonl(raw_e03_jsonl, {"referenceYawDeg": spin_yaw_e03 * 0.9, "applySuggestedTrack": false})
	t.assert_true(camel_gd_e03.has("suggested_track_mm"), "Direct GDScript import_e03_drive_jsonl honors camelCase referenceYawDeg")
	var save_lbl_compat := main.hud.find_child("SaveStatusLabel", true, false) as Label if main.hud != null else null
	var toast_compat := main.hud.find_child("StatusToast", true, false) as PanelContainer if main.hud != null else null
	if save_lbl_compat != null:
		save_lbl_compat.text = "COMPAT_4ARG_UNCHANGED"
	if main.hud != null:
		main.hud.hide_toast()
	var compat_4arg: Dictionary = main._export_facade.import_auto_detect_text(main, ad_save_json, "compat_4arg.json", false)
	t.assert_true(bool(compat_4arg.get("ok", false)), "MainExportFacade.import_auto_detect_text keeps 4-arg bool backward compatibility")
	if save_lbl_compat != null:
		t.assert_eq(save_lbl_compat.text, "COMPAT_4ARG_UNCHANGED", "Legacy 4-arg notify_ui=false keeps SaveStatusLabel untouched")
	if toast_compat != null:
		t.assert_false(toast_compat.visible, "Legacy 4-arg notify_ui=false suppresses StatusToast")

	# RL policy long policy_id preservation, control-char fallback, and Python backslash/quote escaping
	var long_pid := "rl_mlp_sensed_pico2_cem_" + "a".repeat(80)
	var rl_long_obj: Dictionary = JSON.parse_string(ad_rl_json) as Dictionary
	rl_long_obj["policy_id"] = long_pid
	rl_long_obj["label"] = "Long trainer label " + "b".repeat(120)
	var rl_long_res: Dictionary = main.import_rl_policy_json(JSON.stringify(rl_long_obj))
	t.assert_true(bool(rl_long_res.get("ok", false)), "Long trainer policy_id (>64 chars) imports cleanly")
	t.assert_eq(str(rl_long_res.get("policy_id", "")), long_pid, "104-char trainer policy_id preserved without 64-char truncation")
	rl_long_obj["policy_id"] = "\t\n  "
	rl_long_obj["label"] = "\r\t"
	var rl_ctrl_res: Dictionary = main.import_rl_policy_json(JSON.stringify(rl_long_obj))
	t.assert_true(bool(rl_ctrl_res.get("ok", false)), "Control-char-only policy_id/label falls back cleanly")
	t.assert_eq(str(rl_ctrl_res.get("policy_id", "")), "custom_rl", "Blank-after-sanitization policy_id falls back to custom_rl")
	var py_rl_esc := HardwareBridgeVirtualBench.format_pico2_rl_policy_py({
		"schema": "rl-policy/2",
		"policy_id": "esc\\test\"quote\\",
		"arch": "linear",
		"hidden_dim": 0,
		"weights": [0.0],
	})
	t.assert_contains(py_rl_esc, "POLICY_ID = \"esc\\\\test\\\"quote\\\\\"", "format_pico2_rl_policy_py escapes backslashes and quotes")

	main.import_save_json(ad_save_json)
	var ad_r_empty: Dictionary = main.import_auto_detect_text("   ", "empty.json")
	t.assert_false(bool(ad_r_empty.get("ok", true)), "auto-detect rejects empty text")
	var ad_r_unk: Dictionary = main.import_auto_detect_text("{\"schema\":\"unknown/99\"}", "bad.json")
	t.assert_false(bool(ad_r_unk.get("ok", true)), "auto-detect rejects unknown JSON schema")
	var ad_r_garb: Dictionary = main.import_auto_detect_text("not json at all", "garbage.txt")
	t.assert_false(bool(ad_r_garb.get("ok", true)), "auto-detect rejects non-JSON/JSONL garbage")
	main.import_save_json(ad_save_json)

	var qcard: Dictionary = main.get_qual_card_summary()
	t.assert_false(str(qcard.get("rule_ref", "")).is_empty(), "Qual Card summary returned GM1 rule_ref")

	# 9. JS Bridge new methods & state keys
	for js_tok in [
		"verifyBatchSeedsInJolt",
		"setAudioEnabled",
		"setSensedRlEnabled",
		"setAdaptiveFpsGovernor",
		"setPitFixtureEnabled",
		"saveWorkspaceToVault",
		"restoreWorkspaceFromVault",
		"clearWorkspaceVault",
		"forkReplayLive",
		"exportPico2FlashBundleZipBase64",
		"runVirtualBenchPreflight",
		"runVirtualE02E03Bench",
		"importE02TelemetryJsonl",
		"importE03DriveJsonl",
		"importAutoDetectFile",
	]:
		t.assert_contains(MainJsBridge.WEB_BRIDGE_BOOTSTRAP_JS, js_tok, "WEB_BRIDGE_BOOTSTRAP_JS exposes %s" % js_tok)
	var js_state: Dictionary = main._build_js_bridge_state()
	for js_k in ["pitFixtureEnabled", "g02ToleranceIn", "audioEnabled", "vaultAutoRestored", "softContactBenches", "virtualPreflight"]:
		t.assert_true(js_state.has(js_k), "JS bridge state exposes %s" % js_k)
	var inv_aud: Variant = main.invoke_bridge_method("setAudioEnabled", [false])
	t.assert_true((inv_aud is Dictionary) and bool((inv_aud as Dictionary).get("ok", false)), "invoke_bridge_method dispatches setAudioEnabled")

	# Clean teardown & zero orphan node check
	tree.root.remove_child(main)
	main.free()
	await tree.process_frame
	var orphan_after := int(Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT))
	t.assert_eq(orphan_after, orphan_before, "Zero orphan nodes leaked by M5A test")
