extends RefCounted


func run(t: TestHarness) -> void:
	_test_match_replay_checkpoints_and_truncate(t)
	_test_replay_timeline_bar_fork_button(t)
	await _test_live_120hz_jolt_fork_live(t)
	await _test_fork_live_no_sweep_impulse_and_determinism(t)


func _test_match_replay_checkpoints_and_truncate(t: TestHarness) -> void:
	var mr := MatchReplay.new()
	var empty_xfs: Array[Transform3D] = []
	var p_xfs: Array[Transform3D] = [Transform3D(Basis.IDENTITY, Vector3(0.2, 0.92, -0.1))]
	var p_lvs: Array[Vector3] = [Vector3(0.12, 0.0, -0.04)]
	var p_avs: Array[Vector3] = [Vector3(0.0, 0.35, 0.0)]

	var cp0 := {
		"sim_time_s": 0.0,
		"sim_ticks": 0,
		"mc": {"phase": "WAIT_START", "laps": 0, "rng_seed": "100", "rng_state": "12345678901234567"},
		"ekf": {"x": [19.5, 39.0, 0.0, 0.0], "P": [0.25, 0.0, 0.0, 0.0, 0.0, 0.25, 0.0, 0.0, 0.0, 0.0, 0.0009, 0.0, 0.0, 0.0, 0.0, 0.0004]},
		"vmap": {"last_pose_in": Vector3(19.5, 39.0, 0.0), "clusters": []},
	}
	var cp1 := {
		"sim_time_s": 0.05,
		"sim_ticks": 6,
		"mc": {"phase": "ENTER", "laps": 0, "rng_seed": "100", "rng_state": "-5440140315025845304"},
		"ekf": {"x": [22.1, 39.1, 0.02, 0.001], "P": [0.20, 0.0, 0.0, 0.0, 0.0, 0.20, 0.0, 0.0, 0.0, 0.0, 0.0008, 0.0, 0.0, 0.0, 0.0, 0.0003]},
		"vmap": {"last_pose_in": Vector3(22.1, 39.1, 0.02), "clusters": [{"cx": 52.0, "cy": 16.5, "sx": 52.0, "sy": 16.5, "dir_sx": 1.0, "dir_sy": 0.0, "min_x": 50.0, "max_x": 54.0, "min_y": 15.0, "max_y": 18.0, "count": 3, "clear_hits": 0, "points": [Vector2(50.0, 16.0), Vector2(52.0, 16.5), Vector2(54.0, 17.0)], "point_weights": [0.9, 0.95, 1.0], "point_dirs": [Vector2(1.0, 0.0), Vector2(1.0, 0.0), Vector2(1.0, 0.0)]}]},
	}
	var cp2 := {
		"sim_time_s": 0.10,
		"sim_ticks": 12,
		"mc": {"phase": "LAP", "laps": 1, "rng_seed": "100", "rng_state": "987654321"},
	}

	t.assert_true(mr.record_sample(
		0.0, Vector3(19.5, 39.0, 0.0), Vector2.ZERO, 0.045, 0.0, false,
		"WAIT_START", 0, 0, 0.0, Transform3D.IDENTITY, Transform3D.IDENTITY,
		empty_xfs, false, false, Vector3(19.5, 39.0, 0.0),
		{"robot_lin_vel": Vector3.ZERO, "robot_ang_vel": Vector3.ZERO, "checkpoint": cp0}
	), "frame 0 recorded")
	t.assert_true(mr.record_sample(
		0.05, Vector3(22.0, 39.0, 0.02), Vector2(0.5, 0.5), 0.045, 0.0, false,
		"ENTER", 0, 10, 0.0, Transform3D.IDENTITY, Transform3D.IDENTITY,
		p_xfs, true, false, Vector3(22.1, 39.1, 0.02),
		{
			"robot_lin_vel": Vector3(0.32, 0.0, -0.02),
			"robot_ang_vel": Vector3(0.0, 0.45, 0.0),
			"plush_lin_vels": p_lvs,
			"plush_ang_vels": p_avs,
			"start_flag_up": true,
			"checkpoint": cp1,
		}
	), "frame 1 recorded with velocities and checkpoint")
	t.assert_true(mr.record_sample(
		0.10, Vector3(25.0, 39.0, 0.05), Vector2(1.0, 1.0), 0.045, 0.0, false,
		"LAP", 1, 85, 0.0, Transform3D.IDENTITY, Transform3D.IDENTITY,
		p_xfs, false, true, Vector3(25.1, 39.1, 0.05),
		{"robot_lin_vel": Vector3(0.40, 0.0, 0.0), "checkpoint": cp2}
	), "frame 2 recorded")

	# JSON export/import round-trip preserves velocities & checkpoint fields
	var exp_dict := mr.export_replay_dict({"seed": 100})
	var json_str := JSON.stringify(exp_dict)
	var parsed: Variant = JSON.parse_string(json_str)
	t.assert_true(parsed is Dictionary, "exported replay JSON parses cleanly")
	var mr_imp := MatchReplay.new()
	var imp_res := mr_imp.import_replay_dict(parsed as Dictionary)
	t.assert_true(bool(imp_res.get("ok", false)), "import_replay_dict accepts extended checkpoint replay")
	t.assert_eq(mr_imp.get_frame_count(), 3, "imported replay has 3 frames")
	var f1 := mr_imp.get_frame(1)
	var rlv1: Vector3 = f1.get("robot_lin_vel", Vector3.ZERO) as Vector3
	var rav1: Vector3 = f1.get("robot_ang_vel", Vector3.ZERO) as Vector3
	t.assert_near(rlv1.x, 0.32, 1e-3, "robot_lin_vel.x survives JSON round-trip")
	t.assert_near(rav1.y, 0.45, 1e-3, "robot_ang_vel.y survives JSON round-trip")
	var plvs1: Array = f1.get("plush_lin_vels", []) as Array
	t.assert_eq(plvs1.size(), 1, "plush_lin_vels survives JSON round-trip")
	if plvs1.size() > 0:
		t.assert_near((plvs1[0] as Vector3).x, 0.12, 1e-3, "plush_lin_vels[0].x survives JSON round-trip")
	var imp_cp1: Dictionary = f1.get("checkpoint", {}) as Dictionary
	t.assert_eq(str((imp_cp1.get("mc", {}) as Dictionary).get("rng_state", "")), "-5440140315025845304", "64-bit RNG state survives JSON round-trip")

	# Backward compatibility: legacy JSON without velocity/checkpoint fields imports cleanly
	var legacy_dict := (parsed as Dictionary).duplicate(true)
	for lfr_v in (legacy_dict["frames"] as Array):
		var lfr := lfr_v as Dictionary
		lfr.erase("robot_lin_vel")
		lfr.erase("robot_ang_vel")
		lfr.erase("plush_lin_vels")
		lfr.erase("plush_ang_vels")
		lfr.erase("checkpoint")
		lfr.erase("start_flag_up")
	var mr_leg := MatchReplay.new()
	var leg_res := mr_leg.import_replay_dict(legacy_dict)
	t.assert_true(bool(leg_res.get("ok", false)), "legacy replay JSON lacking checkpoint fields imports cleanly")
	t.assert_eq(mr_leg.get_frame(1).get("robot_lin_vel", Vector3.ONE), Vector3.ZERO, "legacy frame defaults robot_lin_vel to ZERO")
	t.assert_true((mr_leg.get_frame(1).get("checkpoint", {}) as Dictionary).is_empty(), "legacy frame defaults checkpoint to empty")

	# truncate_after preserves frames 0..idx and filters contact events cleanly
	var tr_res := mr.truncate_after(1)
	t.assert_true(bool(tr_res.get("ok", false)), "truncate_after(1) succeeds")
	t.assert_eq(mr.get_frame_count(), 2, "truncate_after(1) leaves 2 frames (0..1)")
	t.assert_eq(mr.get_contact_events().size(), 1, "truncate_after(1) drops contact events beyond frame 1")
	t.assert_near(mr.get_duration_s(), 0.05, 1e-4, "duration after truncate_after(1) equals frame 1 time_s")
	# Subsequent recording after truncation appends at frame 2 cleanly
	t.assert_true(mr.record_sample(
		0.10, Vector3(24.5, 39.0, 0.0), Vector2(0.9, 0.9), 0.045, 0.0, false,
		"ENTER", 0, 10, 0.0, Transform3D.IDENTITY, Transform3D.IDENTITY,
		p_xfs, false, true, Vector3(24.5, 39.0, 0.0)
	), "new frame after truncate_after records cleanly")
	t.assert_eq(mr.get_frame_count(), 3, "frame count increments to 3 after post-fork recording")
	t.assert_eq(mr.get_contact_events().size(), 2, "new rising-edge contact event indexed at frame 2")


func _test_replay_timeline_bar_fork_button(t: TestHarness) -> void:
	var base_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)
	var bar := ReplayTimelineBar.new()
	t.tree.root.add_child(bar)
	bar.size = Vector2(720.0, 32.0)

	var btn := bar.get_fork_live_button()
	t.assert_not_null(btn, "ReplayTimelineBar creates Fork Live button")
	if btn != null:
		t.assert_eq(btn.text, "Fork Live (K)", "Fork Live button label is 'Fork Live (K)'")
		t.assert_true(btn.disabled, "Fork Live button starts disabled when 0 frames recorded")

	bar.set_timeline_data(20, 8, [], [{"phase": "ENTER", "start_idx": 0, "end_idx": 19}])
	var sum := bar.get_last_render_summary()
	t.assert_true(bool(sum.get("fork_live_available", false)), "summary reports fork_live_available=true when frames > 0")
	if btn != null:
		t.assert_false(btn.disabled, "Fork Live button enables when frames > 0")

	var sig_count := [0]
	bar.fork_live_requested.connect(func() -> void: sig_count[0] += 1)
	if btn != null:
		btn.pressed.emit()
	t.assert_eq(sig_count[0], 1, "pressing Fork Live (K) button emits fork_live_requested")

	# Pressing F must NEVER trigger fork_live_requested (F is strictly 54 mm retention gate)
	var ke_f := InputEventKey.new()
	ke_f.keycode = KEY_F
	ke_f.pressed = true
	bar._gui_input(ke_f)
	t.assert_eq(sig_count[0], 1, "KEY_F does not trigger fork_live_requested on ReplayTimelineBar")

	t.tree.root.remove_child(bar)
	bar.free()
	var end_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)
	t.assert_eq(int(end_orphans), int(base_orphans), "ReplayTimelineBar test leaks zero orphan nodes")


func _test_live_120hz_jolt_fork_live(t: TestHarness) -> void:
	var base_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)
	var packed := ResourceLoader.load("res://scenes/main.tscn") as PackedScene
	t.assert_not_null(packed, "scenes/main.tscn loads for fork_replay_live test")
	if packed == null:
		return

	var inst := packed.instantiate()
	t.assert_not_null(inst, "scenes/main.tscn instantiates")
	if inst == null:
		return

	t.tree.root.add_child(inst)
	await t.tree.physics_frame
	await t.tree.physics_frame

	var main: Main = inst as Main
	t.assert_not_null(main, "Main instance valid")
	if main == null:
		t.tree.root.remove_child(inst)
		inst.free()
		return

	# Enable bench_conservative noise so RNG state advances and EKF updates realistically
	main.set_hardware_noise_profile("bench_conservative")
	main.set_controller("classical")
	main.set_paused(false)

	# Run ~1.8s of live 120 Hz Jolt physics so robot moves with nonzero velocity
	for _i in range(216):
		await t.tree.physics_frame

	var rig := main.robot_rig
	t.assert_not_null(rig, "RobotRig3D exists")
	var orig_count: int = main._replay.get_frame_count()
	t.assert_gt(orig_count, 20, "live 120 Hz Jolt run records >20 replay frames (got %d)" % orig_count)

	# Enter replay scrubbing mode and jump to a midpoint frame where robot is moving
	var enter_rep: Dictionary = main.set_replay_active(true)
	t.assert_true(bool(enter_rep.get("ok", false)), "set_replay_active(true) succeeds")

	var mid_idx := clampi(orig_count / 2, 1, orig_count - 2)
	# Prefer a frame with nonzero linear speed if available
	for cand_i in range(orig_count - 2, 0, -1):
		var cand_fr: Dictionary = main._replay.get_frame(cand_i)
		var cand_lv: Vector3 = cand_fr.get("robot_lin_vel", Vector3.ZERO) as Vector3
		if cand_lv.length() > 0.05:
			mid_idx = mini(cand_i, maxi(1, orig_count - 4))
			break

	var scrub_res: Dictionary = main.scrub_replay_index(mid_idx)
	t.assert_true(bool(scrub_res.get("ok", false)), "scrub_replay_index(%d) succeeds" % mid_idx)

	var mid_fr: Dictionary = main._replay.get_frame(mid_idx)
	var exp_time_s := float(mid_fr.get("time_s", 0.0))
	var exp_pose: Vector3 = mid_fr.get("pose_in", Vector3.ZERO) as Vector3
	var exp_ekf_pose: Vector3 = mid_fr.get("ekf_pose_in", exp_pose) as Vector3
	var exp_rlv: Vector3 = mid_fr.get("robot_lin_vel", Vector3.ZERO) as Vector3
	var exp_rav: Vector3 = mid_fr.get("robot_ang_vel", Vector3.ZERO) as Vector3
	var exp_red_xf: Transform3D = mid_fr.get("red_xf", Transform3D.IDENTITY) as Transform3D
	var exp_blue_xf: Transform3D = mid_fr.get("blue_xf", Transform3D.IDENTITY) as Transform3D
	var exp_red_lv: Vector3 = mid_fr.get("red_lin_vel", Vector3.ZERO) as Vector3
	var exp_blue_lv: Vector3 = mid_fr.get("blue_lin_vel", Vector3.ZERO) as Vector3
	var exp_plush_xfs: Array = mid_fr.get("plush_xfs", []) as Array
	var exp_plush_lvs: Array = mid_fr.get("plush_lin_vels", []) as Array
	var exp_cp: Dictionary = mid_fr.get("checkpoint", {}) as Dictionary
	var exp_mc: Dictionary = exp_cp.get("mc", {}) as Dictionary
	var exp_rng_seed := str(exp_mc.get("rng_seed", "100"))
	var exp_rng_state := str(exp_mc.get("rng_state", "0"))
	var ref_rng := RandomNumberGenerator.new()
	ref_rng.seed = exp_rng_seed.to_int()
	ref_rng.state = exp_rng_state.to_int()
	var exp_next_rand := ref_rng.randf()

	t.assert_gt(exp_rlv.length(), 0.01, "chosen fork frame has nonzero robot linear velocity (|v|=%.4f)" % exp_rlv.length())

	# Invalid controller mode is rejected atomically without mutating state
	var bad_fork: Dictionary = main._replay_ghost.fork_replay_live(main, mid_idx, "nonexistent_controller")
	t.assert_false(bool(bad_fork.get("ok", true)), "fork_replay_live rejects unknown controller mode atomically")
	t.assert_true(bool(main._replay_active), "failed fork keeps replay active")

	# Counterfactual Fork Live from mid_idx switching to sensed_recovery
	var fork_res: Dictionary = main._replay_ghost.fork_replay_live(main, mid_idx, "sensed_recovery")
	t.assert_true(bool(fork_res.get("ok", false)), "fork_replay_live succeeds")
	t.assert_eq(int(fork_res.get("forked_index", -1)), mid_idx, "forked_index matches scrubbed frame")
	t.assert_eq(str(fork_res.get("controller_mode", "")), "sensed_recovery", "fork switches controller_mode to sensed_recovery")
	t.assert_true(bool(fork_res.get("checkpoint_restored", false)), "fork restores full checkpoint")
	t.assert_true(bool(fork_res.get("reference_ghost_pinned", false)), "fork auto-pins Reference Ghost")
	t.assert_true(bool(fork_res.get("reference_ghost_visible", false)), "fork enables Reference Ghost visibility")
	t.assert_eq(int(main._reference_ghost.get("frame_count", 0)), orig_count, "pinned Reference Ghost retains full original %d-frame run" % orig_count)

	# Verify replay truncation & live unpaused state
	t.assert_false(bool(main._replay_active), "fork exits replay scrubbing mode")
	t.assert_false(bool(main._paused), "fork unpauses live 120 Hz simulation")
	t.assert_eq(main._replay.get_frame_count(), mid_idx + 1, "active replay buffer truncated to 0..%d" % mid_idx)
	t.assert_near(float(main._sim_time_s), exp_time_s, 1e-4, "sim_time_s restored to exact frame time")
	t.assert_eq(str(main._controller_mode), "sensed_recovery", "Main controller_mode switched to sensed_recovery")
	t.assert_eq(str(main._mission.controller_mode), "sensed_recovery", "MissionController mode switched to sensed_recovery")

	# Verify exact pose, Jolt velocity, EKF, and RNG restoration
	var post_pose: Vector3 = rig.get_pose_in()
	t.assert_near(post_pose.x, exp_pose.x, 0.02, "fork restores robot pose X")
	t.assert_near(post_pose.y, exp_pose.y, 0.02, "fork restores robot pose Y")
	t.assert_near(rig.linear_velocity.x, exp_rlv.x, 1e-3, "fork restores RigidBody3D linear_velocity.x")
	t.assert_near(rig.linear_velocity.z, exp_rlv.z, 1e-3, "fork restores RigidBody3D linear_velocity.z")
	t.assert_near(rig.angular_velocity.y, exp_rav.y, 1e-3, "fork restores RigidBody3D angular_velocity.y")
	var jolt_ds := PhysicsServer3D.body_get_direct_state(rig.get_rid())
	t.assert_not_null(jolt_ds, "Jolt body direct state available")
	if jolt_ds != null:
		t.assert_near(jolt_ds.linear_velocity.x, exp_rlv.x, 1e-3, "PhysicsServer3D Jolt linear_velocity.x restored")
		t.assert_near(jolt_ds.angular_velocity.y, exp_rav.y, 1e-3, "PhysicsServer3D Jolt angular_velocity.y restored")
	if main.arena_builder != null:
		var rt := main.arena_builder.get_red_tire()
		if rt != null and exp_red_xf != Transform3D.IDENTITY:
			t.assert_near(rt.global_position.distance_to(exp_red_xf.origin), 0.0, 1e-3, "fork restores red tire position")
			t.assert_near(rt.linear_velocity.distance_to(exp_red_lv), 0.0, 1e-3, "fork restores red tire linear_velocity")
		var bt := main.arena_builder.get_blue_tire()
		if bt != null and exp_blue_xf != Transform3D.IDENTITY:
			t.assert_near(bt.global_position.distance_to(exp_blue_xf.origin), 0.0, 1e-3, "fork restores blue tire position")
			t.assert_near(bt.linear_velocity.distance_to(exp_blue_lv), 0.0, 1e-3, "fork restores blue tire linear_velocity")
		var p_bodies := main.arena_builder.get_plush_bodies()
		if not p_bodies.is_empty() and not exp_plush_xfs.is_empty():
			var pb0: RigidBody3D = p_bodies[0]
			var pxf0: Transform3D = exp_plush_xfs[0] as Transform3D
			t.assert_near(pb0.global_position.distance_to(pxf0.origin), 0.0, 1e-3, "fork restores plush[0] position")
			if not exp_plush_lvs.is_empty():
				t.assert_near(pb0.linear_velocity.distance_to(exp_plush_lvs[0] as Vector3), 0.0, 1e-3, "fork restores plush[0] linear_velocity")
	var post_ekf: Vector3 = main._mission._ekf.get_pose_in()
	t.assert_near(post_ekf.x, exp_ekf_pose.x, 1e-3, "fork restores EKF X estimate")
	t.assert_near(post_ekf.y, exp_ekf_pose.y, 1e-3, "fork restores EKF Y estimate")
	var actual_next_rand := main._mission._sensor_rng.randf()
	t.assert_near(actual_next_rand, exp_next_rand, 1e-6, "fork restores exact 64-bit RNG sequence")

	# Continue live 120 Hz Jolt physics for 0.5s after fork
	for _j in range(60):
		await t.tree.physics_frame

	t.assert_gt(float(main._sim_time_s), exp_time_s + 0.35, "live 120 Hz physics advances sim_time_s after fork")
	t.assert_gt(main._replay.get_frame_count(), mid_idx + 1, "live recording appends new counterfactual frames beyond fork point")
	var after_pose: Vector3 = rig.get_pose_in()
	t.assert_true(is_finite(after_pose.x) and is_finite(after_pose.y) and is_finite(after_pose.z), "post-fork pose remains finite")
	t.assert_gt(Vector2(after_pose.x - post_pose.x, after_pose.y - post_pose.y).length(), 0.2, "robot drives forward cleanly in 120 Hz Jolt after fork")
	var cmp := main.get_reference_ghost_comparison()
	t.assert_true(bool(cmp.get("pinned", false)), "Reference Ghost split-delta comparison remains active post-fork")

	# Also verify Main.fork_replay_live() 0-arg wrapper works from scrubbed replay
	main.set_replay_active(true)
	main.scrub_replay_index(1)
	var wrap_res: Dictionary = main.fork_replay_live()
	t.assert_true(bool(wrap_res.get("ok", false)), "Main.fork_replay_live() 0-arg wrapper succeeds")
	t.assert_eq(int(wrap_res.get("forked_index", -1)), 1, "Main.fork_replay_live() forks at scrubbed index 1")

	t.tree.root.remove_child(inst)
	inst.free()
	var end_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)
	t.assert_eq(int(end_orphans), int(base_orphans), "live 120 Hz fork test leaks zero orphan nodes")


func _test_fork_live_no_sweep_impulse_and_determinism(t: TestHarness) -> void:
	var base_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)
	var packed := ResourceLoader.load("res://scenes/main.tscn") as PackedScene
	t.assert_not_null(packed, "scenes/main.tscn loads for fork sweep-impulse regression")
	if packed == null:
		return

	var run_states: Array[Dictionary] = []
	for run_idx in range(2):
		var vp := SubViewport.new()
		vp.own_world_3d = true
		vp.size = Vector2i(64, 64)
		t.tree.root.add_child(vp)

		var inst := packed.instantiate()
		t.assert_not_null(inst, "scenes/main.tscn instantiates for fork regression run %d" % run_idx)
		if inst == null:
			t.tree.root.remove_child(vp)
			vp.free()
			return
		vp.add_child(inst)
		await t.tree.physics_frame
		await t.tree.physics_frame

		var main: Main = inst as Main
		main.set_hardware_noise_profile("bench_conservative")
		main.set_controller("classical")
		main.set_paused(false)

		for _i in range(60):
			await t.tree.physics_frame

		var orig_count := main._replay.get_frame_count()
		t.assert_gt(orig_count, 6, "60 ticks at 120 Hz records >6 replay frames")
		var tick30_idx := clampi(6, 0, orig_count - 1)
		var best_dist := 999999
		for fi in range(orig_count):
			var cp_c: Dictionary = main._replay.get_frame(fi).get("checkpoint", {}) as Dictionary
			var st_i := int(cp_c.get("sim_ticks", -1))
			if st_i >= 0 and abs(st_i - 30) < best_dist:
				best_dist = abs(st_i - 30)
				tick30_idx = fi

		main.set_replay_active(true)
		main.scrub_replay_index(tick30_idx)
		var fork_res: Dictionary = main._replay_ghost.fork_replay_live(main, tick30_idx, "sensed_recovery")
		t.assert_true(bool(fork_res.get("ok", false)), "run %d fork_replay_live succeeds" % run_idx)

		var rig := main.robot_rig
		var red_tire := main.arena_builder.get_red_tire() if main.arena_builder != null else null

		# Verify AnimatableBody3D carriage/gate do NOT generate phantom sweep impulses in ticks 1..5
		for tick_i in range(1, 6):
			await t.tree.physics_frame
			t.assert_gt(rig.linear_velocity.x, 0.0, "run %d tick +%d rig moves forward without backward kick (vx=%.4f)" % [run_idx, tick_i, rig.linear_velocity.x])
			t.assert_lt(rig.linear_velocity.length(), 1.0, "run %d tick +%d rig speed stays physically bounded (|v|=%.4f)" % [run_idx, tick_i, rig.linear_velocity.length()])
			t.assert_lt(absf(rig.linear_velocity.y), 0.2, "run %d tick +%d rig does not bounce vertically (vy=%.4f)" % [run_idx, tick_i, rig.linear_velocity.y])
			if red_tire != null:
				t.assert_gt(red_tire.linear_velocity.x, -0.1, "run %d tick +%d RedSpareTire receives no backward sweep kick (vx=%.4f)" % [run_idx, tick_i, red_tire.linear_velocity.x])
				t.assert_lt(red_tire.linear_velocity.length(), 1.0, "run %d tick +%d RedSpareTire speed stays bounded (|v|=%.4f)" % [run_idx, tick_i, red_tire.linear_velocity.length()])
			if rig._carriage != null and is_instance_valid(rig._carriage):
				var c_lv := PhysicsServer3D.body_get_state(rig._carriage.get_rid(), PhysicsServer3D.BODY_STATE_LINEAR_VELOCITY) as Vector3
				t.assert_lt(c_lv.length(), 1.0, "run %d tick +%d carriage velocity stays bounded (<1.0 m/s, got %.4f)" % [run_idx, tick_i, c_lv.length()])

		for _j in range(25):
			await t.tree.physics_frame

		run_states.append({
			"pose": rig.get_pose_in(),
			"ekf": main._mission._ekf.get_pose_in(),
			"lv": rig.linear_velocity,
		})

		vp.remove_child(inst)
		inst.free()
		t.tree.root.remove_child(vp)
		vp.free()

	if run_states.size() == 2:
		var p0: Vector3 = run_states[0]["pose"]
		var p1: Vector3 = run_states[1]["pose"]
		var e0: Vector3 = run_states[0]["ekf"]
		var e1: Vector3 = run_states[1]["ekf"]
		var v0: Vector3 = run_states[0]["lv"]
		var v1: Vector3 = run_states[1]["lv"]
		t.assert_lt(Vector2(p0.x - p1.x, p0.y - p1.y).length(), 1e-4, "post-fork 120 Hz Jolt pose deterministic across fresh runs")
		t.assert_lt(absf(SensorSuite.wrap_angle(p0.z - p1.z)), 1e-4, "post-fork 120 Hz Jolt heading deterministic across fresh runs")
		t.assert_lt(Vector2(e0.x - e1.x, e0.y - e1.y).length(), 1e-4, "post-fork EKF pose deterministic across fresh runs")
		t.assert_lt(v0.distance_to(v1), 1e-4, "post-fork velocity deterministic across fresh runs")

	var end_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)
	t.assert_eq(int(end_orphans), int(base_orphans), "fork sweep-impulse & determinism regression leaks zero orphan nodes")
