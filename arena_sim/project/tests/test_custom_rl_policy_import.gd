extends RefCounted


func run(t: TestHarness) -> void:
	var base_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)
	var packed := ResourceLoader.load("res://scenes/main.tscn") as PackedScene
	t.assert_not_null(packed, "scenes/main.tscn loads cleanly for Task 9 round-trip")
	if packed == null:
		return

	var main := packed.instantiate()
	t.assert_not_null(main, "scenes/main.tscn instantiates")
	if main == null:
		return

	t.tree.root.add_child(main)
	await t.tree.physics_frame
	await t.tree.physics_frame

	var tmp_root := ProjectSettings.globalize_path("user://").path_join(
		"task9_rl_roundtrip_%d_%d" % [OS.get_process_id(), Time.get_ticks_usec()]
	)
	var mk_err := DirAccess.make_dir_recursive_absolute(tmp_root)
	t.assert_eq(mk_err, OK, "created isolated temp directory outside repository")
	if mk_err == OK:
		_run_roundtrip_tests(t, main, tmp_root)
	_cleanup_dir_recursive(tmp_root)

	t.tree.root.remove_child(main)
	main.free()

	var end_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)
	t.assert_eq(int(end_orphans), int(base_orphans), "Task 9 RL round-trip leaks zero orphan nodes")


func _run_roundtrip_tests(t: TestHarness, main: Node, tmp_dir: String) -> void:
	# 1. Customize RobotConfig in Main and export real robot-config/1 JSON
	var patch_res: Dictionary = main.apply_robot_patch({
		"chassis_id": "round_10in",
		"motor_id": "high_speed_50to1",
		"wheel_id": "90mm_wide",
		"track_mm": 205.0,
	})
	t.assert_true(bool(patch_res.get("ok", false)), "apply_robot_patch(round_10in, high_speed_50to1, 90mm_wide, 205mm) succeeds")

	var diag_cfg: Dictionary = main.get_diagnostics()
	var expected_sha := str(diag_cfg.get("robot_config_sha256", ""))
	t.assert_eq(expected_sha.length(), 64, "Main reports 64-hex robot_config_sha256")
	var target_world := str(diag_cfg.get("world_id", "world-ccw-line-sq-adv-align"))

	var cfg_json: String = main.export_robot_config_json()
	var parsed_cfg: Variant = JSON.parse_string(cfg_json)
	t.assert_true(parsed_cfg is Dictionary, "export_robot_config_json returns valid JSON Dictionary")
	if not (parsed_cfg is Dictionary):
		return
	var cfg_dict := parsed_cfg as Dictionary
	t.assert_eq(str(cfg_dict.get("schema", "")), "robot-config/1", "exported config has schema robot-config/1")
	t.assert_eq(str(cfg_dict.get("chassis_id", "")), "round_10in", "exported config retains round_10in")
	t.assert_near(float(cfg_dict.get("track_mm", 0.0)), 205.0, 1e-4, "exported config retains track_mm=205.0")

	var cfg_path := tmp_dir.path_join("robot-config.json")
	var policy_path := tmp_dir.path_join("policy.json")
	var mjcf_path := tmp_dir.path_join("robot.xml")
	var cfg_file := FileAccess.open(cfg_path, FileAccess.WRITE)
	t.assert_not_null(cfg_file, "opened temp robot-config.json for write")
	if cfg_file == null:
		return
	cfg_file.store_string(cfg_json)
	cfg_file.close()

	# 2. Invoke stdlib-only modular RL trainer (robot-config/1 -> rl-policy/1 + MJCF)
	var proj_dir := ProjectSettings.globalize_path("res://").trim_suffix("/")
	var arena_sim_dir := proj_dir.get_base_dir()
	var trainer_path := arena_sim_dir.path_join("tools/train_modular_rl.py")
	t.assert_true(FileAccess.file_exists(trainer_path), "train_modular_rl.py exists at tools/train_modular_rl.py")

	var uv_cmd := _resolve_uv_command()
	var cli_args: Array = []
	if not uv_cmd.is_empty():
		cli_args = [
			"run", "--no-project", "--python", "3.12", "python", "-B",
			trainer_path,
			"--config", cfg_path,
			"--out", policy_path,
			"--emit-mjcf", mjcf_path,
			"--world", target_world,
			"--generations", "4",
			"--seed", "20261204",
		]
	else:
		uv_cmd = "python3"
		cli_args = [
			"-B", trainer_path,
			"--config", cfg_path,
			"--out", policy_path,
			"--emit-mjcf", mjcf_path,
			"--world", target_world,
			"--generations", "4",
			"--seed", "20261204",
		]

	var exec_out: Array = []
	var exit_code := OS.execute(uv_cmd, PackedStringArray(cli_args), exec_out, true)
	t.assert_eq(exit_code, 0, "train_modular_rl.py exited cleanly (stderr/stdout=%s)" % str(exec_out))
	t.assert_true(FileAccess.file_exists(policy_path), "trainer wrote rl-policy/1 JSON")
	t.assert_true(FileAccess.file_exists(mjcf_path), "trainer wrote parametric MJCF XML")
	if exit_code != 0 or not FileAccess.file_exists(policy_path):
		return

	var policy_text := FileAccess.get_file_as_string(policy_path)
	var mjcf_text := FileAccess.get_file_as_string(mjcf_path)
	for bad_tok in ["/" + "workspace/", "/" + "home/" + "vscode/", "/" + "Users/"]:
		t.assert_false(policy_text.contains(bad_tok), "emitted rl-policy/1 free of host path token '%s'" % bad_tok)
		t.assert_false(mjcf_text.contains(bad_tok), "emitted MJCF free of host path token '%s'" % bad_tok)

	t.assert_contains(mjcf_text, "<mujoco model=\"modular_stockcar_robot\">", "MJCF contains robot root")
	t.assert_contains(mjcf_text, "type=\"cylinder\"", "MJCF reflects round chassis cylinder deck")
	t.assert_contains(mjcf_text, "0.045000", "MJCF reflects 90 mm wheel radius (0.045 m)")
	t.assert_contains(mjcf_text, "0.102500", "MJCF reflects 205 mm track half-width (0.1025 m)")

	var parsed_pol: Variant = JSON.parse_string(policy_text)
	t.assert_true(parsed_pol is Dictionary, "emitted policy parses as JSON Dictionary")
	if not (parsed_pol is Dictionary):
		return
	var pol_dict := parsed_pol as Dictionary
	t.assert_eq(str(pol_dict.get("schema", "")), "rl-policy/1", "emitted policy schema == rl-policy/1")
	t.assert_eq(str(pol_dict.get("robot_config_sha256", "")), expected_sha, "trainer robot_config_sha256 matches Main hash")
	t.assert_eq(str(pol_dict.get("world_id", "")), target_world, "trainer world_id matches Main world")
	var trained_weights: Array = pol_dict.get("weights", [])
	t.assert_eq(trained_weights.size(), 38, "emitted policy contains exactly 38 weights")

	var tr_seeds: Array = pol_dict.get("train_seeds", [])
	var ev_seeds: Array = pol_dict.get("eval_seeds", [])
	t.assert_gt(tr_seeds.size(), 0, "train_seeds non-empty")
	t.assert_gt(ev_seeds.size(), 0, "eval_seeds non-empty")
	for ts in tr_seeds:
		t.assert_false(ev_seeds.has(ts), "train/eval seeds remain strictly disjoint")

	# 3. Import trained rl-policy/1 back into Main and step 60 ticks
	var imp_res: Dictionary = main.import_rl_policy_json(policy_text)
	t.assert_true(bool(imp_res.get("ok", false)), "Main.import_rl_policy_json succeeds")
	t.assert_eq(str(imp_res.get("robot_config_sha256", "")), expected_sha, "import result echoes matched robot_config_sha256")

	var diag_imp: Dictionary = main.get_diagnostics()
	t.assert_eq(str(diag_imp.get("controller_mode", "")), "custom_rl_policy", "import activates custom_rl_policy mode")
	t.assert_true(bool(diag_imp.get("custom_policy_loaded", false)), "custom_policy_loaded == true")
	t.assert_eq(str(diag_imp.get("robot_config_sha256", "")), expected_sha, "Main robot_config_sha256 unchanged after import")

	var meta: Dictionary = diag_imp.get("custom_policy_meta", {})
	t.assert_eq(str(meta.get("robot_config_sha256", "")), expected_sha, "custom_policy_meta robot_config_sha256 matches active RobotConfig")
	t.assert_eq(str(meta.get("training_world_id", "")), target_world, "custom_policy_meta training_world_id matches")
	t.assert_eq(str(meta.get("world_id", "")), target_world, "custom_policy_meta world_id matches")
	var expected_pid := str(meta.get("policy_id", ""))
	t.assert_false(expected_pid.is_empty(), "custom_policy_meta records non-empty policy_id")

	var diag_step: Dictionary = main.step_headless_ticks(60)
	t.assert_eq(int(diag_step.get("sim_ticks", 0)), 60, "stepped 60 ticks under custom_rl_policy")
	t.assert_gt(float(diag_step.get("sim_time_s", 0.0)), 0.45, "sim_time_s advances past 0.45 s")
	t.assert_ne(str(diag_step.get("phase", "WAIT_START")), "WAIT_START", "custom_rl_policy exited WAIT_START after flag raise")

	var pose_arr: Array = diag_step.get("pose_in", [0.0, 0.0, 0.0])
	t.assert_eq(pose_arr.size(), 3, "pose_in contains [x, y, th]")
	for idx in range(3):
		var v := float(pose_arr[idx])
		t.assert_false(is_nan(v) or is_inf(v), "pose_in[%d] finite after 60 ticks" % idx)
	var start_pos := Vector2(19.479, 39.0)
	var end_pos := Vector2(float(pose_arr[0]), float(pose_arr[1]))
	t.assert_gt(end_pos.distance_to(start_pos), 0.5, "robot moved meaningfully (> 0.5 in) in 60 ticks")
	t.assert_gt(float(pose_arr[0]), start_pos.x, "trained policy drove forward (+X) out of start box")

	var rstate: Dictionary = diag_step.get("robot_state", {})
	var v_in_s := float(rstate.get("v_in_s", 0.0))
	var w_rad_s := float(rstate.get("w_rad_s", 0.0))
	t.assert_false(is_nan(v_in_s) or is_inf(v_in_s), "v_in_s finite")
	t.assert_false(is_nan(w_rad_s) or is_inf(w_rad_s), "w_rad_s finite")

	# Telemetry export carries matched policy & config hashes
	var telem: Variant = JSON.parse_string(main.export_run_telemetry_json())
	t.assert_true(telem is Dictionary, "telemetry JSON parses cleanly")
	if telem is Dictionary:
		var td := telem as Dictionary
		t.assert_eq(str(td.get("robot_config_sha256", "")), expected_sha, "telemetry carries matched robot_config_sha256")
		var tmeta: Dictionary = td.get("custom_policy_meta", {})
		t.assert_eq(str(tmeta.get("robot_config_sha256", "")), expected_sha, "telemetry custom_policy_meta matches robot_config_sha256")

	# 4. World-id-only fallback in MissionController.load_custom_policy_json
	var mc_fallback := MissionController.new()
	var world_only_json := JSON.stringify({
		"schema": "rl-policy/1",
		"policy_id": "world_id_only_test",
		"world_id": "world-cw-line-sq-adv-align",
		"robot_config_sha256": expected_sha,
		"weights": trained_weights,
	})
	var fb_res := mc_fallback.load_custom_policy_json(world_only_json)
	t.assert_true(bool(fb_res.get("ok", false)), "world_id-only rl-policy/1 loads cleanly")
	var fb_meta := mc_fallback.get_custom_policy_meta()
	t.assert_eq(str(fb_meta.get("world_id", "")), "world-cw-line-sq-adv-align", "world_id populated in meta")
	t.assert_eq(str(fb_meta.get("training_world_id", "")), "world-cw-line-sq-adv-align", "training_world_id falls back to world_id")

	# 5. Re-load trained custom policy and verify atomic rejection of truncated / NaN / corrupt policies
	var reload_res: Dictionary = main.import_rl_policy_json(policy_text)
	t.assert_true(bool(reload_res.get("ok", false)), "reloading valid trained policy succeeds")

	var trunc_json := JSON.stringify({
		"schema": "rl-policy/1",
		"policy_id": "bad_truncated_37",
		"robot_config_sha256": "0000",
		"weights": trained_weights.slice(0, 37),
	})
	var nan_str_weights: Array = []
	for i in range(38):
		nan_str_weights.append("NaN" if i == 0 else 0.0)
	var nan_str_json := JSON.stringify({
		"schema": "rl-policy/1",
		"policy_id": "bad_nan_string",
		"weights": nan_str_weights,
	})
	var bare_nan_json := "{\"schema\":\"rl-policy/1\",\"policy_id\":\"bad_bare_nan\",\"weights\":[" + "NaN,".repeat(37) + "0.0]}"
	var bare_inf_json := "{\"schema\":\"rl-policy/1\",\"policy_id\":\"bad_bare_inf\",\"weights\":[" + "Infinity,".repeat(37) + "0.0]}"
	var bad_schema_json := JSON.stringify({
		"schema": "rl-policy/99",
		"policy_id": "bad_schema",
		"weights": trained_weights,
	})
	var bad_bool_json := JSON.stringify({
		"schema": "rl-policy/1",
		"policy_id": "bad_bool",
		"weights": [true] + trained_weights.slice(1, 38),
	})

	for bad_item in [
		["truncated_37", trunc_json],
		["nan_string", nan_str_json],
		["bare_nan", bare_nan_json],
		["bare_inf", bare_inf_json],
		["bad_schema", bad_schema_json],
		["bad_bool", bad_bool_json],
		["empty", ""],
		["malformed", "{not_valid_json"],
	]:
		var err_res: Dictionary = main.import_rl_policy_json(str(bad_item[1]))
		t.assert_false(bool(err_res.get("ok", true)), "rejected invalid policy (%s)" % str(bad_item[0]))
		t.assert_false(str(err_res.get("error", "")).is_empty(), "invalid policy (%s) returned descriptive error" % str(bad_item[0]))

		var d_after_bad: Dictionary = main.get_diagnostics()
		t.assert_true(bool(d_after_bad.get("custom_policy_loaded", false)), "prior valid policy remains loaded after '%s'" % str(bad_item[0]))
		t.assert_eq(str(d_after_bad.get("controller_mode", "")), "custom_rl_policy", "controller_mode unchanged after '%s'" % str(bad_item[0]))
		var m_keep: Dictionary = d_after_bad.get("custom_policy_meta", {})
		t.assert_eq(str(m_keep.get("policy_id", "")), expected_pid, "policy_id preserved after '%s'" % str(bad_item[0]))
		t.assert_eq(str(m_keep.get("robot_config_sha256", "")), expected_sha, "robot_config_sha256 preserved after '%s'" % str(bad_item[0]))
		t.assert_eq(int(d_after_bad.get("sim_ticks", -1)), 0, "rejected import did not reset active sim ticks ('%s')" % str(bad_item[0]))

	# Verify post-rejection 60-tick rollout matches pre-rejection rollout identically
	var diag_post_reject: Dictionary = main.step_headless_ticks(60)
	var post_pose: Array = diag_post_reject.get("pose_in", [0.0, 0.0, 0.0])
	t.assert_near(float(post_pose[0]), float(pose_arr[0]), 1e-5, "post-rejection x matches active policy identically")
	t.assert_near(float(post_pose[1]), float(pose_arr[1]), 1e-5, "post-rejection y matches active policy identically")
	t.assert_near(float(post_pose[2]), float(pose_arr[2]), 1e-5, "post-rejection yaw matches active policy identically")

	# 6. Wave 43: rl-policy/2 compact MLP import, evaluation & atomic rejection
	var mc_mlp := MissionController.new()
	var mlp_h := 6
	var mlp_w: Array = []
	for i in range(mlp_h * (MissionController.OBS_LEN + 3) + 2):
		mlp_w.append(0.15 if (i % 5 == 0) else -0.05)
	var mlp_json := JSON.stringify({
		"schema": "rl-policy/2",
		"arch": "mlp",
		"hidden_dim": mlp_h,
		"policy_id": "wave43_mlp6_test",
		"world_id": "world-ccw-line-sq-adv-align",
		"weights": mlp_w,
	})
	var mlp_ok := mc_mlp.load_custom_policy_json(mlp_json)
	t.assert_true(bool(mlp_ok.get("ok", false)), "Wave 43: valid rl-policy/2 MLP-6 loads cleanly")
	t.assert_true(mc_mlp.has_custom_policy(), "Wave 43: has_custom_policy() true for loaded MLP-6")
	t.assert_eq(str(mc_mlp.get_custom_policy_meta().get("arch", "")), "mlp", "Wave 43: meta records mlp arch")
	t.assert_eq(int(mc_mlp.get_custom_policy_meta().get("hidden_dim", 0)), mlp_h, "Wave 43: meta records hidden_dim=6")
	var mlp_f: Array[float] = []
	for v in mlp_w:
		mlp_f.append(float(v))
	var obs_zero: Array[float] = []
	for _i in range(MissionController.OBS_LEN):
		obs_zero.append(0.1)
	var mlp_act := MissionController._eval_mlp_policy(mlp_f, obs_zero, mlp_h)
	t.assert_true(absf(mlp_act.x) <= 1.0 and absf(mlp_act.y) <= 1.0 and is_finite(mlp_act.x) and is_finite(mlp_act.y), "Wave 43: _eval_mlp_policy returns finite bounded action")
	var bad_mlp_len := mc_mlp.load_custom_policy_json(JSON.stringify({"schema": "rl-policy/2", "arch": "mlp", "hidden_dim": 6, "weights": mlp_w.slice(0, 10)}))
	t.assert_false(bool(bad_mlp_len.get("ok", true)), "Wave 43: rejects truncated rl-policy/2 MLP weights")
	t.assert_eq(str(mc_mlp.get_custom_policy_meta().get("policy_id", "")), "wave43_mlp6_test", "Wave 43: prior MLP preserved on rejected import")
	var bad_mlp_h := mc_mlp.load_custom_policy_json(JSON.stringify({"schema": "rl-policy/2", "arch": "mlp", "hidden_dim": 1, "weights": [0.0]}))
	t.assert_false(bool(bad_mlp_h.get("ok", true)), "Wave 43: rejects out-of-range hidden_dim=1")

	# 7. Wave 59: Live RL Policy Observation & Action Inspector payload (linear, MLP, and non-RL preview)
	mc_mlp.controller_mode = "custom_rl_policy"
	var insp_mlp := mc_mlp.get_policy_inspection()
	t.assert_true(bool(insp_mlp.get("is_rl_active", false)), "Wave 59: MLP policy inspection flags is_rl_active=true")
	t.assert_eq(str(insp_mlp.get("arch", "")), "mlp", "Wave 59: MLP inspection reports arch='mlp'")
	t.assert_eq(int(insp_mlp.get("hidden_dim", 0)), 6, "Wave 59: MLP inspection reports hidden_dim=6")
	t.assert_eq((insp_mlp.get("obs", []) as Array).size(), 18, "Wave 59: inspection emits 18 normalized observations")
	t.assert_eq((insp_mlp.get("labels", []) as Array).size(), 18, "Wave 59: inspection emits 18 feature labels")

	main.set_controller("rl_compact_8_5_policy")
	var d_rl_insp: Dictionary = main.step_headless_ticks(12)
	var insp_lin: Dictionary = d_rl_insp.get("policy_inspection", {})
	t.assert_true(bool(insp_lin.get("is_rl_active", false)), "Wave 59: linear RL policy inspection active via Main diagnostics")
	t.assert_eq(str(insp_lin.get("arch", "")), "linear", "Wave 59: linear RL policy inspection reports arch='linear'")
	t.assert_eq((insp_lin.get("top_v_contrib", []) as Array).size(), 3, "Wave 59: linear RL policy reports top-3 v_cmd contributors")
	t.assert_eq((insp_lin.get("top_w_contrib", []) as Array).size(), 3, "Wave 59: linear RL policy reports top-3 w_cmd contributors")
	main.set_controller("classical")
	var d_cls_insp: Dictionary = main.get_diagnostics()
	var insp_cls: Dictionary = d_cls_insp.get("policy_inspection", {})
	t.assert_false(bool(insp_cls.get("is_rl_active", true)), "Wave 59: classical mode reports is_rl_active=false preview")
	t.assert_eq((insp_cls.get("obs", []) as Array).size(), 18, "Wave 59: non-RL preview still exposes all 18 live observations")

	# 8. Wave 70: Live In-Browser CEM RL Policy Trainer (disjoint train seeds, non-blocking budget, rl-policy/1 export & live load)
	var pre_duel_res: Dictionary = main.invoke_bridge_method("duelBrowserCemVsClassical", [[100, 101], "nominal"]) as Dictionary
	t.assert_false(bool(pre_duel_res.get("ok", true)), "Wave 74: duelBrowserCemVsClassical rejects before any browser CEM policy is trained")
	var bad_seed_res: Dictionary = main.start_browser_cem_train(2, 4, [100], 42)
	t.assert_false(bool(bad_seed_res.get("ok", true)), "Wave 70: rejects train seed 100 overlapping held-out eval split (100-119)")

	var cem_start: Dictionary = main.start_browser_cem_train(2, 4, [0], 42)
	t.assert_true(bool(cem_start.get("ok", false)), "Wave 70: start_browser_cem_train(2 gen x 4 pop, seed [0]) succeeds")
	var cem_st: Dictionary = main.get_browser_cem_state()
	t.assert_true(bool(cem_st.get("active", false)), "Wave 70: browser CEM trainer active after start")
	var mid_train_duel: Dictionary = main.invoke_bridge_method("duelBrowserCemVsClassical", [[100, 101], "nominal"]) as Dictionary
	t.assert_false(bool(mid_train_duel.get("ok", true)), "Wave 74: duelBrowserCemVsClassical rejects while CEM training is still active")
	main.cancel_browser_cem_train()
	var zero_gen_duel: Dictionary = main.invoke_bridge_method("duelBrowserCemVsClassical", [[100, 101], "nominal"]) as Dictionary
	t.assert_false(bool(zero_gen_duel.get("ok", true)), "Wave 74: duelBrowserCemVsClassical rejects after cancelling before Gen 1 completes")
	cem_start = main.start_browser_cem_train(2, 4, [0], 42)
	t.assert_true(bool(cem_start.get("ok", false)), "Wave 70: restarting start_browser_cem_train(2 gen x 4 pop, seed [0]) succeeds")
	cem_st = main.get_browser_cem_state()
	var guard_iters := 0
	while bool(cem_st.get("active", false)) and guard_iters < 400:
		cem_st = main.step_browser_cem_budget(250)
		guard_iters += 1
	t.assert_true(bool(cem_st.get("finished", false)), "Wave 70: browser CEM finishes within budget (%d slices)" % guard_iters)
	t.assert_true(bool(cem_st.get("has_policy", false)), "Wave 70: browser CEM produces an evolved 38-weight policy")
	t.assert_eq((cem_st.get("history", []) as Array).size(), 2, "Wave 70: history records 2 generation summaries")
	t.assert_eq(int(cem_st.get("physics_hz", 0)), 80, "Rate copy: default trainer state exposes structured physics_hz == 80")
	t.assert_eq(int(cem_st.get("control_hz", 0)), 20, "Rate copy: default trainer state keeps structured control_hz == 20")
	t.assert_contains(str(cem_st.get("physics_desc", "")), "4x substepped 2.5D", "Rate copy: default trainer state physics_desc labels 4x substepped 2.5D")
	t.assert_eq(str(cem_st.get("physics_label", "")), "80 Hz 2.5D", "Rate copy: default trainer state physics_label is 80 Hz 2.5D")
	t.assert_gt(float(cem_st.get("best_score", 0.0)), 100.0, "Wave 70: evolved browser CEM achieves meaningful GM2 V3.1 score (got %.1f)" % float(cem_st.get("best_score", 0.0)))

	var cem_json: String = main.export_browser_cem_policy_json()
	var cem_parsed: Variant = JSON.parse_string(cem_json)
	t.assert_true(cem_parsed is Dictionary, "Wave 70: export_browser_cem_policy_json emits valid JSON object")
	if cem_parsed is Dictionary:
		var cd := cem_parsed as Dictionary
		t.assert_eq(str(cd.get("schema", "")), "rl-policy/1", "Wave 70: exported policy schema is rl-policy/1")
		t.assert_eq((cd.get("weights", []) as Array).size(), 38, "Wave 70: exported policy has 38 weights")
		t.assert_true(bool(cd.get("ego_symmetric", false)), "Wave 70: exported policy marks ego_symmetric=true")
		var ts_arr: Array = cd.get("train_seeds", [])
		t.assert_eq(ts_arr.size(), 1, "Wave 70: exported policy preserves 1 disjoint train seed")
		t.assert_eq(int(ts_arr[0]), 0, "Wave 70: exported policy preserves disjoint train_seeds[0] == 0")
		t.assert_contains(str(cd.get("label", "")), "80 Hz (4x substepped 2.5D, 20 Hz control)", "v12 Wave 5: exported policy label documents 80 Hz substepped / 20 Hz control")
		var prov_w5: Dictionary = cd.get("provenance", {}) as Dictionary
		t.assert_eq(str(prov_w5.get("kind", "")), "synthetic_browser_20hz_cem", "v12 Wave 5: policy provenance kind is synthetic_browser_20hz_cem")
		t.assert_eq(int(prov_w5.get("physics_hz", 0)), 80, "v12 Wave 5: policy provenance physics_hz == 80")
		t.assert_eq(int(prov_w5.get("control_hz", 0)), 20, "v12 Wave 5: policy provenance control_hz == 20")
		t.assert_contains(str(prov_w5.get("sim_backend", "")), "80hz_substepped", "v12 Wave 5: policy provenance sim_backend marks 80hz_substepped")

	var cem_load: Dictionary = main.load_browser_cem_policy()
	t.assert_true(bool(cem_load.get("ok", false)), "Wave 70: load_browser_cem_policy loads evolved policy into live MissionController")
	var d_cem_live: Dictionary = main.step_headless_ticks(20)
	t.assert_eq(str(d_cem_live.get("controller_mode", "")), "custom_rl_policy", "Wave 70: loading browser CEM activates custom_rl_policy")
	var insp_cem: Dictionary = d_cem_live.get("policy_inspection", {})
	t.assert_true(bool(insp_cem.get("is_rl_active", false)), "Wave 70: RlInspectorPanel inspects live browser-trained CEM policy")
	t.assert_contains(str(insp_cem.get("policy_id", "")), "browser_cem_", "Wave 70: inspector displays browser_cem policy_id")

	# 9. Wave 74: Live CEM fitness curve widget & one-click held-out paired-CRN eval duel vs Classical
	var hud_node := main.get_node_or_null("HudLayer") as HudController
	t.assert_not_null(hud_node, "Wave 74: HudLayer present for CemFitnessChartPanel verification")
	if hud_node != null:
		hud_node.refresh_from_diagnostics(main.get_diagnostics())
		var chart_panel := hud_node.get_cem_fitness_chart_panel()
		t.assert_not_null(chart_panel, "Wave 74: CemFitnessChartPanel mounted inside Save & RL trainer card")
		var duel_cem_btn := hud_node.find_child("BrowserCemDuelBtn", true, false) as Button
		t.assert_not_null(duel_cem_btn, "Wave 74: BrowserCemDuelBtn mounted inside Save & RL trainer card")
		if duel_cem_btn != null:
			t.assert_false(duel_cem_btn.disabled, "Wave 74: BrowserCemDuelBtn unlocks once browser CEM policy exists")
		if chart_panel != null:
			var csum := chart_panel.get_chart_summary()
			t.assert_eq(int(csum.get("point_count", 0)), 2, "Wave 74: CemFitnessChartPanel plots 2 completed generations")
			t.assert_gt(float(csum.get("latest_best_fitness", 0.0)), 100.0, "Wave 74: chart tracks positive best_fitness")
			t.assert_gt(float(csum.get("latest_elite_mean", 0.0)), 50.0, "Wave 74: chart tracks positive elite mean fitness")
			t.assert_near(float(csum.get("ref_score_line", 0.0)), 390.0, 1e-4, "Wave 74: chart displays 390/390 score reference line")
			t.assert_contains(str(csum.get("caption", "")), "80 Hz 2.5D", "Wave 74/v12: chart caption carries honest synthetic 80 Hz 2.5D label")
			t.assert_contains(str(csum.get("caption", "")), "20 Hz", "Wave 74/v12: chart caption preserves 20 Hz policy cadence label")
			var chart_legacy := CemFitnessChartPanel.new()
			hud_node.add_child(chart_legacy)
			chart_legacy.update_trainer_state({})
			t.assert_contains(str(chart_legacy.get_chart_summary().get("caption", "")), "Synthetic 80 Hz 2.5D / 20 Hz CEM", "Rate copy: empty legacy chart state falls back to the 80 Hz 2.5D caption")
			chart_legacy.update_trainer_state({"physics_hz": 200})
			t.assert_contains(str(chart_legacy.get_chart_summary().get("caption", "")), "200 Hz pico2", "Rate copy: structured legacy state without physics_label derives the pico2 label")
			chart_legacy.free()

	var overlap_duel: Dictionary = main.invoke_bridge_method("duelBrowserCemVsClassical", [[0, 100], "nominal"]) as Dictionary
	t.assert_false(bool(overlap_duel.get("ok", true)), "Wave 74: duelBrowserCemVsClassical rejects eval seed overlapping train seed [0]")
	var overlap_str_duel: Dictionary = main.invoke_bridge_method("duelBrowserCemVsClassical", ["0,100", "nominal"]) as Dictionary
	t.assert_false(bool(overlap_str_duel.get("ok", true)), "Wave 74: duelBrowserCemVsClassical rejects string eval seed overlapping train seed [0]")
	var bad_noise_duel: Dictionary = main.invoke_bridge_method("duelBrowserCemVsClassical", [[100, 101], "bogus_noise"]) as Dictionary
	t.assert_false(bool(bad_noise_duel.get("ok", true)), "Wave 74: duelBrowserCemVsClassical rejects invalid hardware noise profile")
	var eval_duel_start: Dictionary = main.invoke_bridge_method("duelBrowserCemVsClassical", [[100, 101], "nominal"]) as Dictionary
	t.assert_true(bool(eval_duel_start.get("ok", false)), "Wave 74: duelBrowserCemVsClassical launches paired-CRN held-out eval duel cleanly")
	t.assert_contains(str(eval_duel_start.get("policy_id", "")), "browser_cem_", "Wave 74: eval duel reports browser_cem policy_id")
	for _edk in range(160):
		var edst: Dictionary = main.invoke_bridge_method("stepBatchSweepBudget", [250]) as Dictionary
		if not bool(edst.get("active", false)):
			break
	var eval_duel_done: Dictionary = main.invoke_bridge_method("getBatchDuelState", []) as Dictionary
	t.assert_false(bool(eval_duel_done.get("active", true)), "Wave 74: held-out Browser CEM vs Classical duel completes within budget")
	t.assert_eq(str(eval_duel_done.get("controller_a", "")), "classical", "Wave 74: held-out duel controller A is classical")
	t.assert_eq(str(eval_duel_done.get("controller_b", "")), "custom_rl_policy", "Wave 74: held-out duel controller B is custom_rl_policy")
	t.assert_contains(str(eval_duel_done.get("source_policy_id", "")), "browser_cem_", "Wave 74: held-out duel tags source_policy_id for CEM attribution")
	t.assert_eq(int(eval_duel_done.get("completed_pairs", 0)), 2, "Wave 74: held-out duel evaluated both unseen eval seeds (100, 101)")
	t.assert_eq(int(eval_duel_done.get("wins_b", 0)) + int(eval_duel_done.get("ties", 0)) + int(eval_duel_done.get("losses_b", 0)), 2, "Wave 74: held-out duel W+T+L matches completed_pairs")
	if hud_node != null:
		hud_node.refresh_from_diagnostics(main.get_diagnostics())
		var duel_lbl := hud_node.find_child("BrowserCemDuelStatusLabel", true, false) as Label
		t.assert_not_null(duel_lbl, "Wave 74: BrowserCemDuelStatusLabel present in Save & RL trainer card")
		if duel_lbl != null:
			t.assert_contains(duel_lbl.text, "Held-Out Eval (2 seeds)", "Wave 74: trainer card renders held-out duel result inline")
			t.assert_contains(duel_lbl.text, "100:", "Wave 79: held-out duel readout renders per-seed score for seed 100")
			t.assert_contains(duel_lbl.text, "101:", "Wave 79: held-out duel readout renders per-seed score for seed 101")
			t.assert_contains(duel_lbl.text, "20 Hz", "Wave 79: held-out duel readout carries honest synthetic 20 Hz label")
		# Starting a non-CEM batch duel must NOT be mislabeled as a Browser CEM duel
		main.start_batch_duel("classical", "custom_rl_policy", [100], "nominal", "External Custom RL Duel")
		main.cancel_batch_sweep()
		hud_node.refresh_from_diagnostics(main.get_diagnostics())
		if duel_lbl != null:
			t.assert_contains(duel_lbl.text, "ready", "Wave 74: external custom_rl_policy duel does not hijack BrowserCemDuelStatusLabel")

	# 10. Wave 79: Configurable CEM Training Presets, Strict Held-Out Seed Rejection & In-Session Policy Snapshots
	var presets_79: Array = BrowserCemTrainer.list_presets()
	t.assert_true(presets_79.size() >= 3, "Wave 79: BrowserCemTrainer exposes >= 3 selectable presets")
	var ms_preset := BrowserCemTrainer.get_preset("multi_seed_gen")
	t.assert_eq((ms_preset.get("train_seeds", []) as Array), [0, 1, 2, 3], "Wave 79: multi_seed_gen uses disjoint training seeds [0, 1, 2, 3]")
	var bad_preset_res: Dictionary = main.invoke_bridge_method("startBrowserCemPreset", ["nonexistent_preset", 42]) as Dictionary
	t.assert_false(bool(bad_preset_res.get("ok", true)), "Wave 79: startBrowserCemPreset rejects unknown preset id")
	var bad_seed_hi: Dictionary = main.start_browser_cem_train(1, 3, [119], 42)
	t.assert_false(bool(bad_seed_hi.get("ok", true)), "Wave 79: strictly rejects held-out eval seed 119")
	var bad_seed_neg: Dictionary = main.start_browser_cem_train(1, 3, [-1], 42)
	t.assert_false(bool(bad_seed_neg.get("ok", true)), "Wave 79: strictly rejects negative train seed -1")

	# Train a second distinct in-session snapshot (disjoint seeds [0, 1, 2, 3], master_seed=77)
	var snap2_start: Dictionary = main.start_browser_cem_train(1, 3, [0, 1, 2, 3], 77, "multi_seed_gen")
	t.assert_true(bool(snap2_start.get("ok", false)), "Wave 79: multi-seed generalization training [0,1,2,3] starts cleanly")
	var snap2_st: Dictionary = main.get_browser_cem_state()
	t.assert_eq(str(snap2_st.get("preset_id", "")), "multi_seed_gen", "Wave 79: trainer state exposes preset_id='multi_seed_gen'")
	t.assert_eq((snap2_st.get("train_seeds", []) as Array), [0, 1, 2, 3], "Wave 79: trainer state preserves all 4 disjoint train seeds")
	var g2_iters := 0
	while bool(snap2_st.get("active", false)) and g2_iters < 400:
		snap2_st = main.step_browser_cem_budget(300)
		g2_iters += 1
	t.assert_true(bool(snap2_st.get("finished", false)), "Wave 79: multi-seed CEM run finishes within budget")

	var snaps_79: Array = main.invoke_bridge_method("listBrowserCemSnapshots", []) as Array
	t.assert_true(snaps_79.size() >= 2, "Wave 79: in-session snapshot store captures >= 2 distinct browser-trained policies")
	if snaps_79.size() >= 2:
		var id_a := str((snaps_79[0] as Dictionary).get("policy_id", ""))
		var id_b := str((snaps_79[1] as Dictionary).get("policy_id", ""))
		t.assert_ne(id_a, id_b, "Wave 79: stored policy snapshots have distinct policy_ids")
		var sw_res: Dictionary = main.invoke_bridge_method("selectBrowserCemSnapshot", [id_a, true]) as Dictionary
		t.assert_true(bool(sw_res.get("ok", false)), "Wave 79: selectBrowserCemSnapshot switches active live policy without leaving browser")
		t.assert_eq(str(main.get_diagnostics().get("selected_cem_snapshot_id", "")), id_a, "Wave 79: diagnostics reflects switched snapshot id")
		# Snapshot vs snapshot held-out duel must strictly reject overlapping train seed 3
		var bad_sd: Dictionary = main.invoke_bridge_method("duelBrowserCemSnapshots", [id_a, id_b, [3, 100], "nominal"]) as Dictionary
		t.assert_false(bool(bad_sd.get("ok", true)), "Wave 79: snapshot duel rejects eval seed 3 overlapping snapshot B train seeds [0..3]")
		var same_sd: Dictionary = main.invoke_bridge_method("duelBrowserCemSnapshots", [id_a, id_a, [100], "nominal"]) as Dictionary
		t.assert_false(bool(same_sd.get("ok", true)), "Wave 79: snapshot duel rejects comparing identical snapshot against itself")
		var ok_sd: Dictionary = main.invoke_bridge_method("duelBrowserCemSnapshots", [id_a, id_b, [100, 101], "nominal"]) as Dictionary
		t.assert_true(bool(ok_sd.get("ok", false)), "Wave 79: duelBrowserCemSnapshots launches paired-CRN A/B snapshot comparison cleanly")
		for _sdk in range(160):
			var sdst: Dictionary = main.invoke_bridge_method("stepBatchSweepBudget", [250]) as Dictionary
			if not bool(sdst.get("active", false)):
				break
		var sd_done: Dictionary = main.invoke_bridge_method("getBatchDuelState", []) as Dictionary
		t.assert_eq(int(sd_done.get("completed_pairs", 0)), 2, "Wave 79: snapshot vs snapshot duel completed 2 held-out seeds")
		t.assert_eq(str(sd_done.get("source_policy_id_a", "")), id_a, "Wave 79: duel state attributes snapshot A policy_id")
		t.assert_eq(str(sd_done.get("source_policy_id", "")), id_b, "Wave 79: duel state attributes snapshot B policy_id")
		if hud_node != null:
			hud_node.refresh_from_diagnostics(main.get_diagnostics())
			var preset_opt := hud_node.find_child("BrowserCemPresetOption", true, false) as OptionButton
			var snap_opt := hud_node.find_child("BrowserCemSnapshotOption", true, false) as OptionButton
			var snap_cmp_btn := hud_node.find_child("BrowserCemSnapCompareBtn", true, false) as Button
			var duel_lbl_79 := hud_node.find_child("BrowserCemDuelStatusLabel", true, false) as Label
			t.assert_not_null(preset_opt, "Wave 79: BrowserCemPresetOption present in Save & RL")
			t.assert_not_null(snap_opt, "Wave 79: BrowserCemSnapshotOption present in Save & RL")
			t.assert_not_null(snap_cmp_btn, "Wave 79: BrowserCemSnapCompareBtn present in Save & RL")
			if snap_cmp_btn != null:
				t.assert_false(snap_cmp_btn.disabled, "Wave 79: BrowserCemSnapCompareBtn unlocks with >= 2 snapshots")
			if duel_lbl_79 != null:
				t.assert_contains(duel_lbl_79.text, "SnapA", "Wave 79: snapshot duel readout labels SnapA vs SnapB")
				t.assert_contains(duel_lbl_79.text, "100:", "Wave 79: snapshot duel readout prints per-seed score for seed 100")
			if snap_opt != null and snap_opt.item_count >= 2:
				t.assert_contains(snap_opt.get_item_text(snap_opt.selected), "eval", "Wave 81b: BrowserCemSnapshotOption refreshes item text with eval score after duel completes")
				t.assert_contains(snap_opt.get_item_text(0), "80 Hz 2.5D", "Rate copy: BrowserCemSnapshotOption labels stored default-rate snapshots 80 Hz 2.5D")
			var snapshots_lbl_79 := hud_node.find_child("BrowserCemSnapshotsLabel", true, false) as Label
			t.assert_not_null(snapshots_lbl_79, "Rate copy: BrowserCemSnapshotsLabel present in Save & RL")
			if snapshots_lbl_79 != null:
				t.assert_contains(snapshots_lbl_79.text, "80 Hz 2.5D", "Rate copy: snapshot status label renders structured default 80 Hz 2.5D rate")

		# Wave 81b hardening: 5th-element held-out eval seed guard, non-numeric guard, active-training duel guard, Gen-0 cancel preserving snapshots & chassis mismatch detection
		var bad_5th_eval: Dictionary = main.start_browser_cem_train(1, 3, [0, 1, 2, 3, 100], 42)
		t.assert_false(bool(bad_5th_eval.get("ok", true)), "Wave 81b: strictly rejects held-out eval seed 100 even past MAX_TRAIN_SEEDS index 4")
		var bad_str_seed: Dictionary = main.start_browser_cem_train(1, 3, ["100"], 42)
		t.assert_false(bool(bad_str_seed.get("ok", true)), "Wave 81b: strictly rejects non-numeric train seed entry")
		var active_start: Dictionary = main.invoke_bridge_method("startBrowserCemPreset", ["multi_seed_gen", 99]) as Dictionary
		t.assert_true(bool(active_start.get("ok", false)), "Wave 81b: startBrowserCemPreset('multi_seed_gen') starts cleanly")
		var duel_while_active: Dictionary = main.invoke_bridge_method("duelBrowserCemSnapshots", [id_a, id_b, [100], "nominal"]) as Dictionary
		t.assert_false(bool(duel_while_active.get("ok", true)), "Wave 81b: duelBrowserCemSnapshots rejects launching while CEM training is active")
		if hud_node != null:
			hud_node.refresh_from_diagnostics(main.get_diagnostics())
			var preset_opt_act := hud_node.find_child("BrowserCemPresetOption", true, false) as OptionButton
			if preset_opt_act != null:
				t.assert_true(preset_opt_act.disabled, "Wave 81b: BrowserCemPresetOption disables while CEM training is active")
				t.assert_contains(preset_opt_act.get_item_text(preset_opt_act.selected), "Multi-Seed", "Wave 81b: BrowserCemPresetOption syncs to active preset_id='multi_seed_gen'")
		main.cancel_browser_cem_train()
		var snaps_after_cancel: Array = main.invoke_bridge_method("listBrowserCemSnapshots", []) as Array
		t.assert_eq(snaps_after_cancel.size(), snaps_79.size(), "Wave 81b: cancelling during Gen 0 preserves existing snapshots without storing untrained prior")
		if hud_node != null:
			hud_node.refresh_from_diagnostics(main.get_diagnostics())
			var duel_btn_after := hud_node.find_child("BrowserCemDuelBtn", true, false) as Button
			if duel_btn_after != null:
				t.assert_false(duel_btn_after.disabled, "Wave 81b: BrowserCemDuelBtn remains enabled for saved snapshot after Gen-0 cancel")

		# Rate copy: a real pico2-trained snapshot projects physics_hz and renders 200 Hz in both HUD labels.
		main.set_pico2_firmware_loop_enabled(true)
		var pico_start: Dictionary = main.start_browser_cem_train(1, 3, [0], 88, "quick_demo")
		t.assert_true(bool(pico_start.get("ok", false)), "Rate copy: pico2 snapshot training starts cleanly")
		var pico_st: Dictionary = main.get_browser_cem_state()
		var pico_iters := 0
		while bool(pico_st.get("active", false)) and pico_iters < 400:
			pico_st = main.step_browser_cem_budget(300)
			pico_iters += 1
		t.assert_true(bool(pico_st.get("finished", false)), "Rate copy: pico2 snapshot training finishes within budget")
		var pico_snaps: Array = main.invoke_bridge_method("listBrowserCemSnapshots", []) as Array
		var pico_idx := -1
		var pico_pid := ""
		var pico_seed := -1
		for pico_i in range(pico_snaps.size()):
			var pico_snap: Dictionary = pico_snaps[pico_i] as Dictionary
			if int(pico_snap.get("physics_hz", 0)) == 200:
				pico_idx = pico_i
				pico_pid = str(pico_snap.get("policy_id", ""))
				pico_seed = int(pico_snap.get("master_seed", -1))
		t.assert_true(pico_idx >= 0, "Rate copy: pico2 snapshot publicly projects physics_hz == 200")
		if pico_idx >= 0 and hud_node != null:
			hud_node.refresh_from_diagnostics(main.get_diagnostics())
			var pico_snap_opt := hud_node.find_child("BrowserCemSnapshotOption", true, false) as OptionButton
			var pico_snapshots_lbl := hud_node.find_child("BrowserCemSnapshotsLabel", true, false) as Label
			var pico_status_lbl := hud_node.find_child("BrowserCemStatusLabel", true, false) as Label
			t.assert_not_null(pico_snap_opt, "Rate copy: BrowserCemSnapshotOption present for pico2 snapshot")
			t.assert_not_null(pico_snapshots_lbl, "Rate copy: BrowserCemSnapshotsLabel present for pico2 snapshot")
			t.assert_not_null(pico_status_lbl, "Rate copy: BrowserCemStatusLabel present for pico2 snapshot")
			if pico_snap_opt != null and pico_idx < pico_snap_opt.item_count:
				var pico_item := pico_snap_opt.get_item_text(pico_idx)
				t.assert_contains(pico_item, "200 Hz pico2", "Rate copy: BrowserCemSnapshotOption labels a pico2 snapshot 200 Hz pico2, not default 80")
				t.assert_false("80 Hz" in pico_item, "Rate copy: pico2 snapshot dropdown item omits the 80 Hz fallback")
			if pico_snapshots_lbl != null:
				var pico_line := ""
				for pico_line_s in pico_snapshots_lbl.text.split(" ; "):
					if pico_line_s.contains(" s%d [" % pico_seed) and pico_line_s.contains("[200 Hz pico2]"):
						pico_line = pico_line_s
				t.assert_false(pico_line.is_empty(), "Rate copy: BrowserCemSnapshotsLabel carries the 200 Hz bracket token on the exact pico2 seed line")
			# A finished actual 200 Hz run must win over the pending pico2 setting.
			main.set_pico2_firmware_loop_enabled(false)
			var pico_done_st: Dictionary = main.get_browser_cem_state()
			t.assert_eq(int(pico_done_st.get("physics_hz", 0)), 200, "Rate copy: finished 200 Hz trainer state wins over pending pico2 off")
			hud_node.refresh_from_diagnostics(main.get_diagnostics())
			if pico_status_lbl != null:
				t.assert_contains(pico_status_lbl.text, "Done — ", "Rate copy: finished 200 Hz run still renders Done after pending pico2 off")
				t.assert_contains(pico_status_lbl.text, "synthetic 200 Hz (10x substepped pico2, 20 Hz control) · Best", "Rate copy: finished 200 Hz run keeps the actual rate after pending pico2 off")
			if pico_snap_opt != null and pico_idx < pico_snap_opt.item_count:
				t.assert_contains(pico_snap_opt.get_item_text(pico_idx), "200 Hz pico2", "Rate copy: finished 200 Hz dropdown stays 200 Hz after pending pico2 off")
			# Presenter signature: payloads identical except physics_hz must flip the same dropdown slot.
			var sig_tab := hud_node.get("_save_rl_tab") as HudSaveRlTab
			var sig_refs: Dictionary = hud_node.get("_refs") as Dictionary
			t.assert_not_null(sig_tab, "Rate copy: Save & RL presenter available for signature refresh")
			if sig_tab != null:
				var sig_snap_base: Dictionary = (pico_snaps[pico_idx] as Dictionary).duplicate(true)
				var sig_payload_base: Dictionary = {
					"browser_cem": {
						"active": false,
						"finished": false,
						"has_policy": true,
						"policy_id": pico_pid,
						"generations": 3,
						"best_score": float(sig_snap_base.get("best_score", 0.0)),
						"best_fitness": float(sig_snap_base.get("best_fitness", 0.0)),
						"history": [{}],
					},
					"browser_cem_snapshots": [sig_snap_base],
					"selected_cem_snapshot_id": pico_pid,
				}
				var sig_200: Dictionary = sig_payload_base.duplicate(true)
				(sig_200["browser_cem"] as Dictionary)["physics_hz"] = 200
				((sig_200["browser_cem_snapshots"] as Array)[0] as Dictionary)["physics_hz"] = 200
				sig_tab.refresh(sig_200, main, sig_refs)
				t.assert_contains(pico_snap_opt.get_item_text(0), "[200 Hz pico2]", "Rate copy: presenter pair renders 200 Hz before the rate-only change")
				var sig_80: Dictionary = sig_payload_base.duplicate(true)
				(sig_80["browser_cem"] as Dictionary)["physics_hz"] = 80
				((sig_80["browser_cem_snapshots"] as Array)[0] as Dictionary)["physics_hz"] = 80
				sig_tab.refresh(sig_80, main, sig_refs)
				t.assert_contains(pico_snap_opt.get_item_text(0), "[80 Hz 2.5D]", "Rate copy: physics_hz alone in the HUD signature flips the same slot to 80 Hz")
				t.assert_false("200 Hz" in pico_snap_opt.get_item_text(0), "Rate copy: rate-only refresh drops the stale 200 Hz token")
				hud_node.refresh_from_diagnostics(main.get_diagnostics())
			# Retraining the same policy_id at 80 Hz must refresh the same dropdown slot.
			var pico_rerun: Dictionary = main.start_browser_cem_train(1, 3, [0], 88, "quick_demo")
			t.assert_true(bool(pico_rerun.get("ok", false)), "Rate copy: same-policy 80 Hz retrain starts cleanly")
			var rerun_st: Dictionary = main.get_browser_cem_state()
			var rerun_iters := 0
			while bool(rerun_st.get("active", false)) and rerun_iters < 400:
				rerun_st = main.step_browser_cem_budget(300)
				rerun_iters += 1
			var rerun_snaps: Array = main.invoke_bridge_method("listBrowserCemSnapshots", []) as Array
			var rerun_hz := -1
			for rerun_i in range(rerun_snaps.size()):
				var rerun_snap: Dictionary = rerun_snaps[rerun_i] as Dictionary
				if str(rerun_snap.get("policy_id", "")) == pico_pid:
					rerun_hz = int(rerun_snap.get("physics_hz", -1))
			t.assert_eq(rerun_hz, 80, "Rate copy: retraining the same policy_id at 80 Hz replaces its projected physics_hz")
			hud_node.refresh_from_diagnostics(main.get_diagnostics())
			if pico_snap_opt != null and pico_idx < pico_snap_opt.item_count:
				t.assert_contains(pico_snap_opt.get_item_text(pico_idx), "80 Hz 2.5D", "Rate copy: physics_hz in the HUD signature refreshes the same-policy dropdown slot to 80 Hz")
			# A cancelled 80 Hz partial run must win over the pending pico2 setting too.
			var live80_start: Dictionary = main.start_browser_cem_train(4, 6, [0], 89)
			t.assert_true(bool(live80_start.get("ok", false)), "Rate copy: 80 Hz partial run starts cleanly")
			var live80_st: Dictionary = main.get_browser_cem_state()
			var live80_iters := 0
			while bool(live80_st.get("active", false)) and int(live80_st.get("completed_evals", 0)) <= 0 and live80_iters < 120:
				live80_st = main.step_browser_cem_budget(80)
				live80_iters += 1
			t.assert_gt(int(live80_st.get("completed_evals", 0)), 0, "Rate copy: 80 Hz partial run completes mirrored evals before cancelling")
			t.assert_true(bool(live80_st.get("active", false)), "Rate copy: 80 Hz partial run is still active at cancel")
			main.cancel_browser_cem_train()
			main.set_pico2_firmware_loop_enabled(true)
			var cancelled80_st: Dictionary = main.get_browser_cem_state()
			t.assert_eq(int(cancelled80_st.get("physics_hz", 0)), 80, "Rate copy: cancelled 80 Hz trainer state wins over pending pico2 on")
			t.assert_false(bool(cancelled80_st.get("finished", false)), "Rate copy: cancelled 80 Hz state stays Paused/Stopped")
			hud_node.refresh_from_diagnostics(main.get_diagnostics())
			if pico_status_lbl != null:
				t.assert_contains(pico_status_lbl.text, "Paused/Stopped — ", "Rate copy: cancelled 80 Hz run remains Paused/Stopped after pending pico2 on")
				t.assert_contains(pico_status_lbl.text, "synthetic 80 Hz (4x substepped 2.5D, 20 Hz control) · Best", "Rate copy: cancelled 80 Hz run keeps the actual rate after pending pico2 on")
			if pico_snap_opt != null and pico_idx < pico_snap_opt.item_count:
				t.assert_contains(pico_snap_opt.get_item_text(pico_idx), "80 Hz 2.5D", "Rate copy: cancelled 80 Hz dropdown stays 80 Hz after pending pico2 on")
		# Legacy vault snapshots without a direct physics_hz project from provenance or the stored label.
		var pre_vault_snaps: Array = main._batch_cem.export_cem_snapshots_for_vault()
		var vault_policy_raw: Variant = JSON.parse_string(main.export_browser_cem_policy_json())
		t.assert_true(vault_policy_raw is Dictionary, "Rate copy: trained policy JSON available for legacy vault projection")
		if vault_policy_raw is Dictionary and hud_node != null:
			var prov_policy: Dictionary = (vault_policy_raw as Dictionary).duplicate(true)
			var prov_d: Dictionary = prov_policy.get("provenance", {}) as Dictionary
			prov_d["physics_hz"] = 200
			prov_policy["provenance"] = prov_d
			var label_policy: Dictionary = (vault_policy_raw as Dictionary).duplicate(true)
			label_policy.erase("provenance")
			label_policy["label"] = "Legacy pico2 policy trained at 200 Hz (10x substepped, 20 Hz control)"
			var unknown_policy: Dictionary = (vault_policy_raw as Dictionary).duplicate(true)
			unknown_policy.erase("provenance")
			unknown_policy["label"] = "Legacy policy without a rate"
			var legacy_snaps: Array = [
				{"policy_id": "legacy_prov_200", "preset_id": "legacy_prov", "master_seed": 301, "best_score": 90.0, "best_fitness": 50.0, "train_seeds": [0], "policy_json": JSON.stringify(prov_policy)},
				{"policy_id": "legacy_label_200", "preset_id": "legacy_label", "master_seed": 302, "best_score": 80.0, "best_fitness": 45.0, "train_seeds": [0], "policy_json": JSON.stringify(label_policy)},
				{"policy_id": "legacy_unknown", "preset_id": "legacy_unknown", "master_seed": 303, "best_score": 70.0, "best_fitness": 40.0, "train_seeds": [0], "policy_json": JSON.stringify(unknown_policy)},
			]
			var restored_n := int(main._batch_cem.restore_cem_snapshots_from_vault(main, legacy_snaps, "legacy_prov_200"))
			t.assert_eq(restored_n, 3, "Rate copy: legacy vault snapshots restore")
			var legacy_list: Array = main.invoke_bridge_method("listBrowserCemSnapshots", []) as Array
			t.assert_eq(legacy_list.size(), 3, "Rate copy: legacy vault snapshots list back")
			t.assert_eq(int((legacy_list[0] as Dictionary).get("physics_hz", 0)), 200, "Rate copy: provenance-only legacy snapshot projects 200 Hz")
			t.assert_eq(int((legacy_list[1] as Dictionary).get("physics_hz", 0)), 200, "Rate copy: label-only legacy snapshot projects 200 Hz")
			t.assert_eq(int((legacy_list[2] as Dictionary).get("physics_hz", 0)), 0, "Rate copy: rate-less legacy snapshot keeps the unknown fallback")
			hud_node.refresh_from_diagnostics(main.get_diagnostics())
			var legacy_opt := hud_node.find_child("BrowserCemSnapshotOption", true, false) as OptionButton
			var legacy_lbl := hud_node.find_child("BrowserCemSnapshotsLabel", true, false) as Label
			t.assert_not_null(legacy_opt, "Rate copy: legacy vault dropdown present")
			t.assert_not_null(legacy_lbl, "Rate copy: legacy vault snapshot label present")
			if legacy_opt != null and legacy_opt.item_count >= 3:
				t.assert_contains(legacy_opt.get_item_text(0), "[200 Hz pico2]", "Rate copy: provenance-only legacy dropdown row projects 200 Hz")
				t.assert_contains(legacy_opt.get_item_text(1), "[200 Hz pico2]", "Rate copy: label-only legacy dropdown row projects 200 Hz")
				t.assert_contains(legacy_opt.get_item_text(2), "[80 Hz 2.5D]", "Rate copy: rate-less legacy dropdown row keeps the 80 Hz fallback")
			if legacy_lbl != null:
				t.assert_contains(legacy_lbl.text, "Snapshots (3): ", "Rate copy: populated snapshot heading stays rate-neutral")
				t.assert_contains(legacy_lbl.text, "[200 Hz pico2]", "Rate copy: legacy provenance/label rows render the projected 200 Hz token")
				t.assert_contains(legacy_lbl.text, "[80 Hz 2.5D]", "Rate copy: legacy unknown row renders the 80 Hz fallback token")
			main._batch_cem.restore_cem_snapshots_from_vault(main, pre_vault_snaps, id_a)
		# Switching chassis flags chassis_mismatch on snapshots trained on previous chassis
		main.apply_robot_patch({"chassis_id": "round_8_5in", "track_mm": 202.0})
		var snaps_mis: Array = main.invoke_bridge_method("listBrowserCemSnapshots", []) as Array
		t.assert_true(snaps_mis.size() >= 1 and bool((snaps_mis[0] as Dictionary).get("chassis_mismatch", false)), "Wave 81b: listBrowserCemSnapshots flags chassis_mismatch after robot chassis swap")
		var sel_mis: Dictionary = main.invoke_bridge_method("selectBrowserCemSnapshot", [id_a, false]) as Dictionary
		t.assert_true(bool(sel_mis.get("ok", false)) and bool(sel_mis.get("chassis_mismatch", false)), "Wave 81b: selectBrowserCemSnapshot reports chassis_mismatch=true")
		if hud_node != null:
			hud_node.refresh_from_diagnostics(main.get_diagnostics())
			var snap_opt_mis := hud_node.find_child("BrowserCemSnapshotOption", true, false) as OptionButton
			if snap_opt_mis != null and snap_opt_mis.item_count >= 1:
				t.assert_contains(snap_opt_mis.get_item_text(0), "diff chassis", "Wave 81b: BrowserCemSnapshotOption labels [diff chassis] when chassis changed")

	# 9. Wave 4 v11: live catalog_sha256 sync & metadata-driven honest RL portfolio summary
	var diag_rl: Dictionary = main.get_diagnostics()
	var brl: Dictionary = diag_rl.get("bundled_rl_summary", {}) as Dictionary
	var live_cat_sha := str(main._catalog.get_catalog_sha256()) if main._catalog != null else ""
	var sp_meta: Dictionary = brl.get("rl_single_plush", {}) as Dictionary
	var c85_meta: Dictionary = brl.get("rl_compact_8_5", {}) as Dictionary
	t.assert_eq(str(sp_meta.get("catalog_sha256", "")), live_cat_sha, "Wave 4 v11: rl_single_plush_cem catalog_sha256 matches live arena-catalog.json")
	t.assert_eq(str(c85_meta.get("catalog_sha256", "")), live_cat_sha, "Wave 4 v11: rl_compact_8_5_cem catalog_sha256 matches live arena-catalog.json")
	t.assert_eq(int(((sp_meta.get("jolt_eval_120hz", {}) as Dictionary).get("sensed_rl", {}) as Dictionary).get("done", 0)), 20, "Wave 4 v11: rl_single_plush_cem metadata records 20/20 --sensed-rl DONE")
	t.assert_eq(int(((c85_meta.get("jolt_eval_120hz", {}) as Dictionary).get("sensed_rl", {}) as Dictionary).get("done", 0)), 20, "Wave 4 v11: rl_compact_8_5_cem metadata records 20/20 --sensed-rl DONE")
	var leg_rl: Dictionary = brl.get("legacy_2d_jolt_oracle", {}) as Dictionary
	t.assert_eq(int((leg_rl.get("rl_v2", {}) as Dictionary).get("done", -1)), 0, "Wave 4 v11: rl_v2 legacy 2D records 0/5 stall")
	t.assert_eq(int((leg_rl.get("rl_v3_primary", {}) as Dictionary).get("done", -1)), 0, "Wave 4 v11: rl_v3_primary legacy 2D records 0/5 stall")
	var hud_rl_check: Node = main.get_node_or_null("HudController")
	if hud_rl_check != null:
		hud_rl_check.refresh_from_diagnostics(diag_rl)
		var hint_lbl := hud_rl_check.find_child("RlTrainerHintLabel", true, false) as Label
		if hint_lbl != null:
			t.assert_false("320.8/390" in hint_lbl.text, "Wave 4 v11: RlTrainerHintLabel drops stale 320.8/390 string")
			t.assert_contains(hint_lbl.text, "WAIT_START", "Wave 4 v11: RlTrainerHintLabel explains legacy 2D WAIT_START stall")

	# 10. Wave v15 Track 4B: opt-in BrowserCemTrainer sensed_pico2_g02 preset propagation
	var p_spg := BrowserCemTrainer.get_preset("sensed_pico2_g02")
	t.assert_false(p_spg.is_empty(), "v15 Track 4B: BrowserCemTrainer exposes sensed_pico2_g02 preset")
	t.assert_true(bool(p_spg.get("sensed_rl_enabled", false)), "v15 Track 4B: sensed_pico2_g02 sets sensed_rl_enabled=true")
	t.assert_true(bool(p_spg.get("pico2_firmware_loop_enabled", false)), "v15 Track 4B: sensed_pico2_g02 sets pico2_firmware_loop_enabled=true")
	t.assert_near(float(p_spg.get("g02_tolerance_in", 0.0)), 1.0, 1e-4, "v15 Track 4B: sensed_pico2_g02 sets g02_tolerance_in=1.0")
	var spg_trainer := BrowserCemTrainer.new()
	var spg_start := spg_trainer.start(main._catalog, main._world, main._robot_cfg, {
		"preset_id": "sensed_pico2_g02",
		"generations": 1,
		"pop_size": 3,
		"train_seeds": [0],
		"noise_profiles": ["nominal"],
		"also_worlds": [],
		"bidirectional": false,
		"master_seed": 19,
	})
	t.assert_true(bool(spg_start.get("ok", false)), "v15 Track 4B: sensed_pico2_g02 starts cleanly")
	var spg_st: Dictionary = spg_trainer.get_state()
	t.assert_true(bool(spg_st.get("sensed_rl_enabled", false)), "v15 Track 4B: trainer state reports sensed_rl_enabled=true")
	t.assert_true(bool(spg_st.get("pico2_firmware_loop_enabled", false)), "v15 Track 4B: trainer state reports pico2_firmware_loop_enabled=true")
	t.assert_eq(int(spg_st.get("physics_hz", 0)), 200, "v15 Track 4B: sensed_pico2_g02 runs 200 Hz pico2 surrogate")
	t.assert_near(float(spg_st.get("g02_tolerance_in", 0.0)), 1.0, 1e-4, "v15 Track 4B: trainer state propagates g02_tolerance_in=1.0")
	var spg_iters := 0
	while bool(spg_st.get("active", false)) and spg_iters < 300:
		spg_st = spg_trainer.step_budget(400)["state"]
		spg_iters += 1
	t.assert_true(bool(spg_st.get("finished", false)), "v15 Track 4B: sensed_pico2_g02 finishes cleanly within step budget")
	var spg_pol := spg_trainer.export_policy_dict()
	t.assert_true(bool(spg_pol.get("sensed_mode", false)), "v15 Track 4B: exported policy records sensed_mode=true")
	t.assert_true(bool(spg_pol.get("pico2_loop", false)), "v15 Track 4B: exported policy records pico2_loop=true")
	t.assert_near(float(spg_pol.get("g02_tolerance_in", 0.0)), 1.0, 1e-4, "v15 Track 4B: exported policy records g02_tolerance_in=1.0")


func _resolve_uv_command() -> String:
	var out: Array = []
	if OS.execute("uv", ["--version"], out, true) == 0:
		return "uv"
	var home := OS.get_environment("HOME")
	if not home.is_empty():
		var local_uv := home.path_join(".local/bin/uv")
		if FileAccess.file_exists(local_uv) and OS.execute(local_uv, ["--version"], out, true) == 0:
			return local_uv
	return ""


func _cleanup_dir_recursive(path: String) -> void:
	if path.is_empty() or not DirAccess.dir_exists_absolute(path):
		return
	var dir := DirAccess.open(path)
	if dir == null:
		return
	dir.list_dir_begin()
	var item := dir.get_next()
	while not item.is_empty():
		if item == "." or item == "..":
			item = dir.get_next()
			continue
		var full := path.path_join(item)
		if dir.current_is_dir():
			_cleanup_dir_recursive(full)
		else:
			DirAccess.remove_absolute(full)
		item = dir.get_next()
	dir.list_dir_end()
	DirAccess.remove_absolute(path)
