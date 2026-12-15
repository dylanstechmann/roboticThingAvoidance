extends RefCounted


func run(t: TestHarness) -> void:
	_test_sensor_suite_tof_and_vehicle_map(t)
	_test_sensor_suite_camera_and_lap_line(t)
	_test_ekf_estimator_loop_and_outlier_rejection(t)
	_test_arena_layout_model_and_atomic_save_v1(t)
	_test_mission_controller_modes_observation_scoring_and_safety(t)
	_test_least_contact_lane_and_crawl_fix(t)
	_test_stall_watchdog_and_recovery(t)
	_test_pit_entry_alignment(t)
	_test_tipped_fail_fast(t)
	_test_park_acceptance_near_goal(t)
	_test_exchange_live_align_timeout_and_tilt_abort(t)
	_test_choose_arc_radius(t)
	_test_exit_pit_avoids_displaced_plush_and_red_tire(t)
	_test_to_pit_north_bypass_and_outer_fillet(t)
	_test_cw_west_arc_south_exit_and_ekf_contact_relock(t)


func _assert_all_finite_array(t: TestHarness, arr: Array, label: String) -> void:
	for i in range(arr.size()):
		var v := float(arr[i])
		t.assert_false(is_nan(v) or is_inf(v), "%s[%d] must be finite" % [label, i])


func _test_sensor_suite_tof_and_vehicle_map(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	t.assert_not_null(catalog, "catalog loads")
	if catalog == null:
		return

	var world := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100)
	t.assert_not_null(world, "world builds")
	if world == null:
		return

	# Bare wall scan (no obstacles): all hits must classify as is_vehicle == false
	var pose_bare := Vector3(60.0, 12.0, 0.0)
	var hits_bare := SensorSuite.scan_tof(pose_bare, world, [], "tof_5ray_plus_cam", null)
	t.assert_eq(hits_bare.size(), 5, "tof_5ray_plus_cam returns 5 rays")
	for h in hits_bare:
		t.assert_false(bool(h.get("dropped", true)), "noiseless bare wall hit not dropped")
		t.assert_false(bool(h.get("is_vehicle", true)), "bare wall hit is_vehicle == false")
		t.assert_gt(float(h.get("expected_in", -1.0)), 0.0, "bare wall expected_in > 0")

	# 9-ray wide arc and 0-ray reflectance+cam suites
	var hits_9 := SensorSuite.scan_tof(pose_bare, world, [], "tof_9ray_wide_plus_cam", null)
	t.assert_eq(hits_9.size(), 9, "tof_9ray_wide_plus_cam returns 9 rays")
	var hits_0 := SensorSuite.scan_tof(pose_bare, world, [], "reflectance_and_cam_only", null)
	t.assert_eq(hits_0.size(), 0, "reflectance_and_cam_only returns 0 ToF rays")

	# Plush vehicle closer than mapped wall by > 2.0 in -> is_vehicle == true
	var plush_near := [{
		"id": "plush_ahead",
		"cx_in": 74.0,
		"cy_in": 12.0,
		"yaw_rad": 0.0,
		"length_in": 8.55,
		"width_in": 8.2,
	}]
	var hits_plush := SensorSuite.scan_tof(pose_bare, world, plush_near, "tof_5ray_plus_cam", null)
	t.assert_eq(hits_plush.size(), 5, "5 rays with plush obstacle")
	var ray0: Dictionary = hits_plush[0]
	t.assert_false(bool(ray0.get("dropped", true)), "ray 0 hits plush without drop")
	t.assert_true(bool(ray0.get("is_vehicle", false)), "ray 0 classifies nearer plush (>2 in) as is_vehicle == true")
	t.assert_lt(float(ray0.get("range_in", 99.0)), float(ray0.get("expected_in", 0.0)) - 2.0, "plush range < expected_in - 2.0")

	# Occluded plush behind east wall (x = 95) -> wall blocks ray, is_vehicle == false
	var plush_far := [{
		"id": "plush_behind_wall",
		"cx_in": 102.0,
		"cy_in": 12.0,
		"yaw_rad": 0.0,
		"length_in": 8.55,
		"width_in": 8.2,
	}]
	var hits_far := SensorSuite.scan_tof(Vector3(70.0, 12.0, 0.0), world, plush_far, "tof_5ray_plus_cam", null)
	t.assert_false(bool(hits_far[0].get("is_vehicle", true)), "occluded plush behind wall is_vehicle == false")

	# Dropout with RNG never fabricates range
	var rng := RandomNumberGenerator.new()
	rng.seed = 7
	var saw_hit := false
	for _frame in range(10):
		var noisy := SensorSuite.scan_tof(pose_bare, world, plush_near, "tof_5ray_plus_cam", rng)
		for nh in noisy:
			if bool(nh.get("dropped", false)):
				t.assert_false(bool(nh.get("is_vehicle", true)), "dropped ray never claims vehicle")
				t.assert_lt(float(nh.get("range_in", 0.0)), 0.0, "dropped ray reports negative/invalid range")
			elif int(nh.get("ray", -1)) == 0:
				saw_hit = true
	t.assert_true(saw_hit, "noisy RNG scan hits vehicle cleanly across frames")

	# VehicleMap clusterer requires >= 3 confirming hits within 6.0 in
	var vmap := SensorSuite.VehicleMap.new(3, 6.0)
	vmap.add([{"is_vehicle": true, "dropped": false, "world_xy": Vector2(69.7, 12.0)}], pose_bare)
	t.assert_eq(vmap.vehicles().size(), 0, "1 hit below min_hits=3")
	vmap.add([{"is_vehicle": true, "dropped": false, "world_xy": Vector2(69.8, 12.2)}], pose_bare)
	t.assert_eq(vmap.vehicles().size(), 0, "2 hits below min_hits=3")
	# Non-vehicle hit must be ignored
	vmap.add([{"is_vehicle": false, "dropped": false, "world_xy": Vector2(69.8, 12.1)}], pose_bare)
	t.assert_eq(vmap.vehicles().size(), 0, "non-vehicle hit does not increment cluster")
	# 3rd confirming hit emits vehicle cluster
	vmap.add([{"is_vehicle": true, "dropped": false, "world_xy": Vector2(69.9, 11.9)}], pose_bare)
	var vehs := vmap.vehicles()
	t.assert_eq(vehs.size(), 1, "3rd confirming hit emits 1 vehicle cluster")
	if vehs.size() == 1:
		t.assert_eq(int(vehs[0].get("hits", 0)), 3, "cluster records 3 hits")
		t.assert_eq(str(vehs[0].get("side", "")), "low", "cluster side is low")


func _test_sensor_suite_camera_and_lap_line(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return
	var world := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100)
	if world == null:
		return

	var tag_pose := Vector2(28.0, 39.0)
	var flag_pose := Vector2(30.0, 39.0)

	# Inside +4.5 in, +/-45 deg, 36 in cone
	var cam_ok := SensorSuite.read_camera(Vector3(19.479, 39.0, 0.0), tag_pose, 2, flag_pose, true)
	t.assert_true(bool(cam_ok.get("tag_visible", false)), "AprilTag visible ahead")
	t.assert_eq(int(cam_ok.get("tag_id", 0)), 2, "AprilTag ID 2 decoded")
	t.assert_near(float(cam_ok.get("tag_range_in", 0.0)), 28.0 - (19.479 + 4.5), 1e-2, "AprilTag range from +4.5 in camera")
	t.assert_near(float(cam_ok.get("tag_bearing_rad", 9.0)), 0.0, 1e-5, "AprilTag centered bearing 0")
	t.assert_true(bool(cam_ok.get("flag_visible", false)), "start flag visible ahead")
	t.assert_true(bool(cam_ok.get("flag_up", false)), "start flag up state forwarded")

	var cam_down := SensorSuite.read_camera(Vector3(19.479, 39.0, 0.0), tag_pose, 2, flag_pose, false)
	t.assert_true(bool(cam_down.get("flag_visible", false)), "flag visible when down")
	t.assert_false(bool(cam_down.get("flag_up", true)), "flag down state forwarded")

	# Outside 36 in max range from camera (+4.5 in forward -> camera at -14.0 -> distance 42 in > 36)
	var cam_far := SensorSuite.read_camera(Vector3(tag_pose.x - 42.0, tag_pose.y, 0.0), tag_pose, 2, flag_pose, true)
	t.assert_false(bool(cam_far.get("tag_visible", true)), "tag invisible beyond 36 in max range")
	t.assert_eq(int(cam_far.get("tag_id", -1)), 0, "invisible tag_id is 0")
	t.assert_false(bool(cam_far.get("flag_visible", true)), "flag invisible beyond 36 in max range")

	# Outside +/-45 deg cone (bearing ~55 deg and facing away PI)
	var cam_behind := SensorSuite.read_camera(Vector3(tag_pose.x - 5.0, tag_pose.y, PI), tag_pose, 2, flag_pose, true)
	t.assert_false(bool(cam_behind.get("tag_visible", true)), "tag invisible behind robot")
	t.assert_false(bool(cam_behind.get("flag_visible", true)), "flag invisible behind robot")

	var cam_side := SensorSuite.read_camera(Vector3(18.0, 31.0, 0.0), Vector2(26.5, 39.0), 3, Vector2(26.5, 39.0), true)
	# Camera at (22.5, 31.0); target at (26.5, 39.0) -> dx=4, dy=8 -> atan2(8,4)=63.4 deg > 45 deg
	t.assert_false(bool(cam_side.get("tag_visible", true)), "tag invisible outside +/-45 deg half-cone")

	# Lap line detector (checker_band x:[25,29], low_y:[1,16], high_y:[32,47])
	t.assert_false(SensorSuite.detect_lap_line(Vector3(24.0, 40.0, 0.0), Vector3(23.5, 40.0, 0.0), world), "west of band is false")
	t.assert_true(SensorSuite.detect_lap_line(Vector3(25.5, 40.0, 0.0), Vector3(24.0, 40.0, 0.0), world), "entering high opening is true")
	t.assert_false(SensorSuite.detect_lap_line(Vector3(26.5, 40.0, 0.0), Vector3(25.5, 40.0, 0.0), world), "already inside band is false")
	t.assert_true(SensorSuite.detect_lap_line(Vector3(26.0, 8.0, 0.0), Vector3(24.5, 8.0, 0.0), world), "entering low opening is true")
	t.assert_false(SensorSuite.detect_lap_line(Vector3(27.0, 24.0, 0.0), Vector3(26.5, 24.0, 0.0), world), "over pit divider y=24 is false")
	t.assert_false(SensorSuite.detect_lap_line(Vector3(40.0, 40.0, 0.0), Vector3(39.0, 40.0, 0.0), world), "outside checker band x is false")


func _test_ekf_estimator_loop_and_outlier_rejection(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return
	var world := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100)
	if world == null:
		return

	# 1. Vehicle-occluded outlier rejection
	var ekf_out := EkfEstimator.new()
	ekf_out.init_pose(Vector3(60.0, 32.0, PI * 0.5))
	# North wall is at y=47.0; ray origin at local (5,0) -> world (60, 37) -> expected wall distance = 10.0 in
	var accepted_wall := ekf_out.update_range_wall(Vector2(5.0, 0.0), 0.0, 10.1, world.barriers_in)
	t.assert_true(accepted_wall, "consistent wall reading accepted by EKF")
	var accepted_vehicle := ekf_out.update_range_wall(Vector2(5.0, 0.0), 0.0, 3.0, world.barriers_in)
	t.assert_false(accepted_vehicle, "vehicle-occluded short range outlier rejected by EKF")
	var pose_after := ekf_out.get_pose_in()
	t.assert_near(pose_after.y, 32.0, 0.35, "rejected vehicle outlier does not corrupt EKF pose")

	# 2. Multi-second scripted loop with encoder noise, gyro bias + noise, stillness, and wall-range updates
	var ekf := EkfEstimator.new()
	var start_pose := Vector3(44.0, 14.0, 0.0)
	ekf.init_pose(start_pose)
	var rng := RandomNumberGenerator.new()
	rng.seed = 2027
	var true_bias := 0.018
	var dt := 0.05
	var wheel_r_in := 40.0 / 25.4
	var cpr := 1120.0
	var track_in := 202.0 / 25.4
	var true_pose := start_pose
	var wheel_travel := Vector2.ZERO
	var prev_counts := Vector2i.ZERO
	var slip := Vector2(1.015, 0.985)
	var tof_rays := [
		[Vector2(5.0, 2.0), deg_to_rad(30.0)],
		[Vector2(5.0, -2.0), deg_to_rad(-30.0)],
		[Vector2(0.0, 5.0), deg_to_rad(90.0)],
		[Vector2(0.0, -5.0), deg_to_rad(-90.0)],
	]

	# 0.5 s stillness calibration + 12 s oval cruise (250 steps total = 12.5 s)
	for step_idx in range(250):
		var v_in_s := 0.0
		var w_rad_s := 0.0
		if step_idx >= 10:
			var t_drive := float(step_idx - 10) * dt
			if t_drive < 3.0:
				v_in_s = 12.0
				w_rad_s = 0.0
			elif t_drive < 3.0 + PI / 1.5:
				v_in_s = 11.25
				w_rad_s = 1.5
			elif t_drive < 6.0 + PI / 1.5:
				v_in_s = 12.0
				w_rad_s = 0.0
			elif t_drive < 6.0 + 2.0 * PI / 1.5:
				v_in_s = 11.25
				w_rad_s = 1.5
			else:
				v_in_s = 12.0
				w_rad_s = 0.0

		var th_mid := true_pose.z + 0.5 * w_rad_s * dt
		true_pose.x += v_in_s * cos(th_mid) * dt
		true_pose.y += v_in_s * sin(th_mid) * dt
		true_pose.z = atan2(sin(true_pose.z + w_rad_s * dt), cos(true_pose.z + w_rad_s * dt))

		wheel_travel.x += (v_in_s - 0.5 * track_in * w_rad_s) * dt * slip.x
		wheel_travel.y += (v_in_s + 0.5 * track_in * w_rad_s) * dt * slip.y
		var cnt_l := int(floor(wheel_travel.x / (TAU * wheel_r_in) * cpr))
		var cnt_r := int(floor(wheel_travel.y / (TAU * wheel_r_in) * cpr))
		var enc_delta := Vector2(cnt_l - prev_counts.x, cnt_r - prev_counts.y)
		prev_counts = Vector2i(cnt_l, cnt_r)

		var gyro := w_rad_s + true_bias + rng.randfn(0.0, 0.02)
		ekf.predict(enc_delta, gyro, dt)
		if enc_delta == Vector2.ZERO:
			ekf.update_stillness(gyro)

		for rspec in tof_rays:
			var origin_local: Vector2 = rspec[0]
			var ang_local: float = rspec[1]
			var c := cos(true_pose.z)
			var s := sin(true_pose.z)
			var origin_world := Vector2(
				true_pose.x + c * origin_local.x - s * origin_local.y,
				true_pose.y + s * origin_local.x + c * origin_local.y
			)
			var ray_d := SensorSuite.ray_cast_barriers(origin_world, true_pose.z + ang_local, world.barriers_in, 40.0)
			if ray_d >= 0.0:
				var noisy_d := ray_d + rng.randfn(0.0, 0.3)
				ekf.update_range_wall(origin_local, ang_local, noisy_d, world.barriers_in)

		ekf.get_errors(true_pose)

	var final_errs := ekf.get_errors(true_pose, false)
	t.assert_lt(float(final_errs.get("rms_position_error_in", 99.0)), 1.5, "EKF RMS position error < 1.5 in over multi-second loop")
	t.assert_gt(int(final_errs.get("range_updates", 0)), 50, "EKF applied wall range updates")
	t.assert_gt(int(final_errs.get("bias_updates", 0)), 5, "EKF applied stillness bias updates")
	t.assert_near(float(final_errs.get("gyro_bias_rad_s", 0.0)), true_bias, 0.015, "EKF learned gyro bias")


func _test_arena_layout_model_and_atomic_save_v1(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return
	var world := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100)
	var cfg := RobotConfig.default_config(catalog)
	if world == null or cfg == null:
		return

	var layout := ArenaLayoutModel.from_world(world)
	t.assert_not_null(layout, "ArenaLayoutModel.from_world builds layout")
	if layout == null:
		return
	t.assert_eq(layout.get_plush_obstacles().size(), 3, "initial world has 3 plush obstacles")

	# Corridor clearance warning without blocking placement
	var tight_res := layout.add_item({
		"id": "tight_plush_test",
		"kind": "plush_guide",
		"cx_in": 62.0,
		"cy_in": 12.25,
		"yaw_rad": 0.0,
	})
	t.assert_true(bool(tight_res.get("ok", false)), "tight placement is NOT blocked")
	var warnings := layout.corridor_clearance_warnings(cfg)
	t.assert_gt(warnings.size(), 0, "corridor_clearance_warnings flags tight gap < robot_width_in")
	var found_tight_warn := false
	for w in warnings:
		if str(w.get("item_id", "")) == "tight_plush_test":
			found_tight_warn = true
			t.assert_lt(float(w.get("max_gap_in", 99.0)), 10.0, "tight gap reported < 10.0 in")
	t.assert_true(found_tight_warn, "warning identifies tight_plush_test")

	# Add other Build Mode item types + update + remove
	var human_res := layout.add_item({"id": "h_test", "kind": "human_disc", "cx_in": 40.0, "cy_in": 36.0})
	t.assert_true(bool(human_res.get("ok", false)), "human_disc added")
	var tag_res := layout.add_item({"id": "tag_test", "kind": "tag_post", "cx_in": 28.5, "cy_in": 39.5})
	t.assert_true(bool(tag_res.get("ok", false)), "tag_post added")
	var rail_res := layout.add_item({"id": "rail_test", "kind": "pit_rail", "cx_in": 5.0, "cy_in": 9.0})
	t.assert_true(bool(rail_res.get("ok", false)), "pit_rail added")
	var upd_res := layout.update_item("h_test", {"cx_in": 41.5})
	t.assert_true(bool(upd_res.get("ok", false)), "update_item succeeds")
	t.assert_near(float(layout.get_item("h_test").get("cx_in", 0.0)), 41.5, 1e-6, "update_item persisted cx_in")

	# Export save/1 and atomic validation/rollback (Review Focus #2)
	var saved := layout.export_save_v1({"robot_config": cfg.to_dict()})
	t.assert_eq(str(saved.get("schema", "")), "arena-sim/save/1", "export schema is arena-sim/save/1")

	var bad_schema := saved.duplicate(true)
	bad_schema["schema"] = "arena-sim/save/999"
	var bad_world := saved.duplicate(true)
	bad_world["world_id"] = "world-unknown-xyz"
	var missing_items := saved.duplicate(true)
	missing_items.erase("items")
	var bad_robot_cfg := saved.duplicate(true)
	var rc_bad: Dictionary = bad_robot_cfg["robot_config"]
	rc_bad["chassis_mass_kg"] = 0.0
	var bad_item_nan := saved.duplicate(true)
	var items_arr: Array = bad_item_nan["items"]
	var first_item: Dictionary = items_arr[0]
	first_item["cx_in"] = NAN

	var bad_item_height_zero := saved.duplicate(true)
	(bad_item_height_zero["items"][0] as Dictionary)["height_in"] = 0.0
	var bad_item_height_nan := saved.duplicate(true)
	(bad_item_height_nan["items"][0] as Dictionary)["height_in"] = NAN
	var bad_item_height_str := saved.duplicate(true)
	(bad_item_height_str["items"][0] as Dictionary)["height_in"] = "tall"

	var snapshot_before := layout.export_save_v1({})
	for bad_payload in [bad_schema, bad_world, missing_items, bad_robot_cfg, bad_item_nan, bad_item_height_zero, bad_item_height_nan, bad_item_height_str]:
		var imp_res := layout.import_save_v1(bad_payload, catalog)
		t.assert_false(bool(imp_res.get("ok", true)), "corrupt save rejected atomically")
		t.assert_false(str(imp_res.get("error", "")).is_empty(), "corrupt save returns error")
		t.assert_eq(layout.export_save_v1({}), snapshot_before, "live layout completely unmutated on failed import")

	# add_item & update_item also reject invalid height_in atomically
	t.assert_false(bool(layout.add_item({"kind": "plush_guide", "cx_in": 50.0, "cy_in": 12.0, "height_in": -1.0}).get("ok", true)), "add_item rejects negative height_in")
	t.assert_false(bool(layout.add_item({"kind": "plush_guide", "cx_in": 50.0, "cy_in": 12.0, "height_in": INF}).get("ok", true)), "add_item rejects INF height_in")
	t.assert_false(bool(layout.update_item("h_test", {"height_in": NAN}).get("ok", true)), "update_item rejects NAN height_in")
	t.assert_eq(layout.export_save_v1({}), snapshot_before, "failed add/update height_in leaves layout unmutated")

	# Valid round-trip import into a fresh model
	var layout2 := ArenaLayoutModel.new()
	var ok_imp := layout2.import_save_v1(saved, catalog)
	t.assert_true(bool(ok_imp.get("ok", false)), "valid save/1 import succeeds")
	t.assert_not_null(ok_imp.get("robot_config", null), "valid save/1 returns parsed RobotConfig")
	t.assert_eq(layout2.get_items().size(), layout.get_items().size(), "round-tripped item count matches")
	t.assert_true(layout2.remove_item("tight_plush_test"), "remove_item removes item")
	t.assert_false(layout2.remove_item("tight_plush_test"), "removing missing item returns false")


func _test_mission_controller_modes_observation_scoring_and_safety(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return
	var world := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100)
	var cfg := RobotConfig.default_config(catalog)
	if world == null or cfg == null:
		return
	var layout := ArenaLayoutModel.from_world(world)

	# 1. All 5 drive modes + custom_rl_policy + 18-float observation
	for mode in ["classical", "sensed_recovery", "rl_v2_policy", "rl_v3_primary_policy", "manual_teleop"]:
		var mc := MissionController.new()
		mc.reset(world, cfg, layout, {"controller_mode": mode, "catalog": catalog})
		var obs := mc.build_observation({"pose_in": Vector3(19.479, 39.0, 0.0), "v_m_s": 0.1, "w_rad_s": 0.0})
		t.assert_eq(obs.size(), 18, "build_observation returns 18 floats for %s" % mode)
		_assert_all_finite_array(t, obs, "obs_%s" % mode)
		var out := mc.step({"manual_v": 0.4, "manual_w": -0.2}, 0.05)
		for req_k in ["v_cmd", "w_cmd", "lift_target_m", "gate_target_open", "phase", "score_breakdown", "events", "planned_path_in", "ekf_pose_in", "tof_hits", "camera_read", "human_abort"]:
			t.assert_contains(out, req_k, "step output contains '%s' in mode %s" % [req_k, mode])
		t.assert_false(bool(out.get("human_abort", true)), "no human_abort on clean start in %s" % mode)

	# 2. Custom rl-policy/1 atomic rejection & valid load (Review Focus #2)
	var mc_rl := MissionController.new()
	mc_rl.reset(world, cfg, layout, {"controller_mode": "custom_rl_policy", "catalog": catalog})
	var good_weights: Array = []
	for idx in range(38):
		good_weights.append(0.05 if idx % 2 == 0 else -0.02)
	var good_policy_json := JSON.stringify({
		"schema": "rl-policy/1",
		"policy_id": "test_custom",
		"weights": good_weights,
	})
	var load_ok := mc_rl.load_custom_policy_json(good_policy_json)
	t.assert_true(bool(load_ok.get("ok", false)), "valid 38-weight rl-policy/1 loads")

	var state_probe := {
		"pose_in": Vector3(44.0, 16.5, 0.0),
		"v_in_s": 10.0,
		"w_rad_s": 0.1,
		"sim_time_s": 2.0,
		"phase_override": "LAP",
	}
	var out_before := mc_rl.step(state_probe, 0.0)

	# Reject 37 weights, NaN string, bare Infinity, boolean/null weight, wrong schema, malformed JSON
	var bad_37 := JSON.stringify({"schema": "rl-policy/1", "weights": good_weights.slice(0, 37)})
	var bad_nan := "{\"schema\":\"rl-policy/1\",\"weights\":[" + "\"NaN\",".repeat(37) + "\"NaN\"]}"
	var bad_inf := "{\"schema\":\"rl-policy/1\",\"weights\":[" + "Infinity,".repeat(37) + "0.0]}"
	var bad_bool := JSON.stringify({"schema": "rl-policy/1", "weights": [true] + good_weights.slice(1, 38)})
	var bad_schema := JSON.stringify({"schema": "rl-policy/99", "weights": good_weights})
	for bad_json in [bad_37, bad_nan, bad_inf, bad_bool, bad_schema, "{corrupt"]:
		var bad_res := mc_rl.load_custom_policy_json(bad_json)
		t.assert_false(bool(bad_res.get("ok", true)), "invalid custom RL JSON rejected")
		t.assert_false(str(bad_res.get("error", "")).is_empty(), "invalid custom RL JSON has error")

	var out_after := mc_rl.step(state_probe, 0.0)
	t.assert_near(float(out_after["v_cmd"]), float(out_before["v_cmd"]), 1e-6, "active custom policy preserved after bad JSON imports")
	t.assert_near(float(out_after["w_cmd"]), float(out_before["w_cmd"]), 1e-6, "active custom policy w_cmd preserved after bad JSON imports")

	# 3. Classical full mission headless completion & Sensed Recovery mission
	var mc_cls := MissionController.new()
	mc_cls.reset(world, cfg, layout, {"controller_mode": "classical", "catalog": catalog, "envelope": "fast", "physical_exchange": true})
	var last_cls := {}
	for _k in range(3600):
		last_cls = mc_cls.step({}, 0.05)
		if str(last_cls.get("phase", "")) in ["DONE", "STOPPED"]:
			break
	t.assert_eq(str(last_cls.get("phase", "")), "DONE", "classical mission completes to DONE")
	t.assert_eq(int(last_cls.get("laps", 0)), 3, "classical mission completes 3 laps")
	var cls_events: Dictionary = last_cls.get("events", {})
	t.assert_contains(cls_events, "lap_1", "classical records lap_1")
	t.assert_contains(cls_events, "lap_2", "classical records lap_2")
	t.assert_contains(cls_events, "lap_3", "classical records lap_3")
	t.assert_gt(float(cls_events.get("lap_2", 0.0)) - float(cls_events.get("lap_1", 0.0)), 5.0, "Lap 2 drives full loop (>= 5 s, not skipped)")
	t.assert_gt(float(cls_events.get("lap_3", 0.0)) - float(cls_events.get("lap_2", 0.0)), 5.0, "Lap 3 drives full loop (>= 5 s)")
	t.assert_gt(float(last_cls.get("odometry_m", 0.0)), 10.0, "headless classical accumulates multi-lap odometry_m > 10 m")
	t.assert_gt((last_cls.get("band_crossings", []) as Array).size(), 0, "headless classical detects checker band crossings")
	t.assert_contains(cls_events, "finish_line", "headless classical records finish_line on EXIT_PIT crossing")
	var cls_score: Dictionary = last_cls.get("score_breakdown", {})
	t.assert_eq(int(cls_score.get("red_drop_pts", 0)), 25, "physical classical exchange awards +25 red drop")
	t.assert_eq(int(cls_score.get("blue_pickup_pts", 0)), 40, "physical classical exchange awards +40 blue pickup")
	t.assert_true(cls_score.has("park_overlap_frac"), "compute_score includes park_overlap_frac")
	t.assert_gt(float(cls_score.get("park_overlap_frac", 0.0)), 0.75, "classical parked finish achieves >75% GM2 V3.1 pit-box overlap")

	# Headless single-counted contacts & immediate human_abort upon moving onto disc
	var layout_single_contact := ArenaLayoutModel.from_world(world)
	layout_single_contact.add_item({"id": "block_ahead", "kind": "plush_guide", "cx_in": 30.0, "cy_in": 39.25, "yaw_rad": 0.0})
	var mc_sc := MissionController.new()
	mc_sc.reset(world, cfg, layout_single_contact, {"controller_mode": "manual_teleop", "catalog": catalog})
	mc_sc.step({"flag_up": false}, 0.5)
	mc_sc.step({"flag_up": true}, 0.2)
	mc_sc.step({"flag_up": true}, 0.2)
	var entered_sc := mc_sc.step({"manual_v": 0.0}, 0.05)
	t.assert_eq(str(entered_sc.get("phase", "")), "ENTER", "manual teleop enters ENTER after flag")
	t.assert_eq(entered_sc["score_breakdown"]["vehicle_contacts"], [0, 0, 0], "no contact yet at start position")
	var contact_ticks := 0
	var last_vc_sum := 0
	for _tick in range(15):
		var out_sc := mc_sc.step({"manual_v": 1.0, "manual_w": 0.0}, 0.05)
		var vc_arr: Array = out_sc["score_breakdown"]["vehicle_contacts"]
		var vc_sum := int(vc_arr[0]) + int(vc_arr[1]) + int(vc_arr[2])
		if vc_sum > last_vc_sum:
			t.assert_eq(vc_sum - last_vc_sum, 1, "headless vehicle contact increments by 1 per tick (not double-counted)")
			contact_ticks += 1
			last_vc_sum = vc_sum
			break
	t.assert_eq(contact_ticks, 1, "headless manual teleop hits obstacle ahead with single contact count")

	var mc_sr := MissionController.new()
	mc_sr.reset(world, cfg, layout, {"controller_mode": "sensed_recovery", "catalog": catalog, "envelope": "nominal", "physical_exchange": true})
	var last_sr := {}
	for _k in range(3600):
		last_sr = mc_sr.step({}, 0.05)
		if str(last_sr.get("phase", "")) in ["DONE", "STOPPED"]:
			break
	t.assert_eq(str(last_sr.get("phase", "")), "DONE", "sensed_recovery mission completes to DONE")
	t.assert_gt((last_sr.get("sensed_vehicles", []) as Array).size(), 0, "sensed_recovery builds VehicleMap clusters")

	# 3b. CW world, small-toy placeholder world, none_race_only mechanism, and RL policy rollouts
	var cw_world := RulesetWorld.build(catalog, "world-cw-line-sq-adv-align", "cad_1x1", 1.0, 100)
	if cw_world != null:
		var mc_cw := MissionController.new()
		mc_cw.reset(cw_world, cfg, ArenaLayoutModel.from_world(cw_world), {"controller_mode": "classical", "catalog": catalog, "envelope": "fast"})
		var last_cw := {}
		for _k in range(3600):
			last_cw = mc_cw.step({}, 0.05)
			if str(last_cw.get("phase", "")) in ["DONE", "STOPPED"]:
				break
		t.assert_eq(str(last_cw.get("phase", "")), "DONE", "CW world classical mission completes to DONE")

	var small_world := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-small", "cad_1x1", 1.0, 100)
	if small_world != null:
		var mc_small := MissionController.new()
		mc_small.reset(small_world, cfg, ArenaLayoutModel.from_world(small_world), {"controller_mode": "classical", "catalog": catalog, "envelope": "fast"})
		var last_small := {}
		for _k in range(3600):
			last_small = mc_small.step({}, 0.05)
			if str(last_small.get("phase", "")) in ["DONE", "STOPPED"]:
				break
		t.assert_eq(str(last_small.get("phase", "")), "DONE", "small-toy world classical mission completes to DONE")

	var race_cfg := cfg.clone()
	race_cfg.apply_patch({"mechanism_id": "none_race_only"})
	var mc_race := MissionController.new()
	mc_race.reset(world, race_cfg, layout, {"controller_mode": "classical", "catalog": catalog, "envelope": "fast", "physical_exchange": true})
	var last_race := {}
	for _k in range(3600):
		last_race = mc_race.step({}, 0.05)
		if str(last_race.get("phase", "")) in ["DONE", "STOPPED"]:
			break
	t.assert_eq(str(last_race.get("phase", "")), "DONE", "none_race_only skips exchange and completes to DONE")
	t.assert_eq(int(last_race["score_breakdown"]["red_drop_pts"]), 0, "none_race_only scores 0 red drop")
	t.assert_eq(int(last_race["score_breakdown"]["blue_pickup_pts"]), 0, "none_race_only scores 0 blue pickup")

	for rl_mode in ["rl_v2_policy", "rl_v3_primary_policy"]:
		var mc_policy := MissionController.new()
		mc_policy.reset(world, cfg, layout, {"controller_mode": rl_mode, "catalog": catalog})
		var last_p := {}
		for _k in range(60):
			last_p = mc_policy.step({}, 0.05)
		t.assert_ne(str(last_p.get("phase", "")), "WAIT_START", "%s exits WAIT_START after green flag" % rl_mode)
		t.assert_false(is_nan(float(last_p.get("v_cmd", NAN))) or is_inf(float(last_p.get("v_cmd", INF))), "%s v_cmd finite" % rl_mode)
		t.assert_false(is_nan(float(last_p.get("w_cmd", NAN))) or is_inf(float(last_p.get("w_cmd", INF))), "%s w_cmd finite" % rl_mode)

	# 4. Timed parity mode (8.0 s -> +65)
	var mc_timed := MissionController.new()
	mc_timed.reset(world, cfg, layout, {"controller_mode": "classical", "catalog": catalog, "envelope": "fast", "physical_exchange": false})
	var last_timed := {}
	for _k in range(3600):
		last_timed = mc_timed.step({}, 0.05)
		if str(last_timed.get("phase", "")) in ["DONE", "STOPPED"]:
			break
	t.assert_eq(str(last_timed.get("phase", "")), "DONE", "timed parity mission completes")
	var timed_score: Dictionary = last_timed.get("score_breakdown", {})
	t.assert_eq(int(timed_score.get("timed_exchange_pts", 0)), 65, "timed parity awards +65 monolithic")
	t.assert_eq(int(timed_score.get("red_drop_pts", -1)), 0, "timed parity keeps red_drop_pts 0")
	t.assert_eq(int(timed_score.get("blue_pickup_pts", -1)), 0, "timed parity keeps blue_pickup_pts 0")

	# 5. GM2 V3 BONUS_S = 165.0 (+30 at 164.5 s, 0 at 166.0 s) & AUTO_STOP_S = 178.0
	var s_fast := MissionController.evaluate_gm2_v3_score({
		"green_start": true,
		"entered": true,
		"laps": 3,
		"finish_s": 164.5,
		"parked": true,
		"park_overlap_frac": 0.94,
		"physical_exchange": true,
		"red_drop_location": "assigned_box",
		"blue_source_location": "assigned_box",
		"blue_revoked": false,
		"wall_contacts": [0, 0, 0],
		"vehicle_contacts": [0, 0, 0],
		"flag_servo_up": true,
	})
	t.assert_eq(int(s_fast.get("speed_bonus_pts", -1)), 30, "164.5 s < 165.0 s awards +30 speed bonus")
	t.assert_eq(int(s_fast.get("total_pts", 0)), 390, "perfect 164.5 s run reaches 390 max robot pts")
	t.assert_near(float(s_fast.get("park_overlap_frac", 0.0)), 0.94, 1e-5, "evaluate_gm2_v3_score exposes park_overlap_frac")

	var s_slow := MissionController.evaluate_gm2_v3_score({
		"green_start": true,
		"entered": true,
		"laps": 3,
		"finish_s": 166.0,
		"parked": true,
		"physical_exchange": true,
		"red_drop_location": "assigned_box",
		"blue_source_location": "assigned_box",
		"blue_revoked": false,
		"wall_contacts": [0, 0, 0],
		"vehicle_contacts": [0, 0, 0],
		"flag_servo_up": true,
	})
	t.assert_eq(int(s_slow.get("speed_bonus_pts", -1)), 0, "166.0 s >= 165.0 s awards 0 speed bonus")
	t.assert_eq(int(s_slow.get("finish_3_laps_pts", 0)), 100, "166.0 s <= 180.0 s still awards +100 finish")
	t.assert_eq(int(s_slow.get("total_pts", 0)), 360, "perfect 166.0 s run scores 360 pts")
	var s_179 := MissionController.evaluate_gm2_v3_score({
		"green_start": true,
		"entered": true,
		"laps": 3,
		"finish_s": 179.5,
		"parked": true,
		"physical_exchange": true,
		"red_drop_location": "assigned_box",
		"blue_source_location": "assigned_box",
		"wall_contacts": [0, 0, 0],
		"vehicle_contacts": [0, 0, 0],
		"flag_servo_up": true,
	})
	t.assert_eq(int(s_179.get("finish_3_laps_pts", 0)), 100, "179.5 s <= 180.0 s (GM2 §3.6 3:00 cap) awards +100 finish")
	t.assert_eq(int(s_179.get("points_lost_wall", -1)), 0, "points_lost_wall == 0 on clean run")
	t.assert_eq(int(s_179.get("points_lost_vehicle", -1)), 0, "points_lost_vehicle == 0 on clean run")
	var s_over := MissionController.evaluate_gm2_v3_score({
		"laps": 3,
		"finish_s": 180.5,
		"wall_contacts": [1, 0, 0],
		"vehicle_contacts": [0, 2, 0],
	})
	t.assert_eq(int(s_over.get("finish_3_laps_pts", -1)), 0, "180.5 s > 180.0 s awards 0 finish")
	t.assert_eq(int(s_over.get("points_lost_wall", -1)), 15, "1 wall-contact lap reports points_lost_wall == 15")
	t.assert_eq(int(s_over.get("points_lost_vehicle", -1)), 25, "1 vehicle-contact lap reports points_lost_vehicle == 25")

	var s_other_revoked := MissionController.evaluate_gm2_v3_score({
		"green_start": true,
		"entered": true,
		"laps": 3,
		"finish_s": 160.0,
		"parked": true,
		"physical_exchange": true,
		"red_drop_location": "other_box",
		"blue_source_location": "other_box",
		"blue_revoked": true,
		"wall_contacts": [0, 0, 0],
		"vehicle_contacts": [0, 0, 0],
		"flag_servo_up": true,
	})
	t.assert_eq(int(s_other_revoked.get("red_drop_pts", 0)), 12, "other box red drop awards +12")
	t.assert_eq(int(s_other_revoked.get("blue_pickup_pts", -1)), 0, "revoked blue tire awards 0")

	var s_other_kept := MissionController.evaluate_gm2_v3_score({
		"physical_exchange": true,
		"red_drop_location": "other_box",
		"blue_source_location": "other_box",
		"blue_revoked": false,
	})
	t.assert_eq(int(s_other_kept.get("blue_pickup_pts", 0)), 20, "other box blue pickup awards +20 when retained")

	# Live step test for blue tire revocation before Lap 3 finish and AUTO_STOP_S = 178.0
	var mc_revoke := MissionController.new()
	mc_revoke.reset(world, cfg, layout, {"controller_mode": "manual_teleop", "catalog": catalog, "physical_exchange": true})
	# Start flag + enter + exchange sequence via explicit physical tire state transitions
	mc_revoke.step({"manual_v": 0.0, "manual_w": 0.0, "flag_up": false}, 0.5)
	mc_revoke.step({"manual_v": 0.0, "manual_w": 0.0, "flag_up": true}, 0.2)
	mc_revoke.step({"manual_v": 0.0, "manual_w": 0.0, "flag_up": true}, 0.2)
	# Drop red tire in assigned box, pick up blue tire from assigned box
	var box := world.get_pit_box(world.assigned_box)
	var box_c: Vector2 = box["center_in"]
	var r_acq := mc_revoke.step({
		"pose_in": Vector3(box_c.x, box_c.y, PI),
		"red_tire_carried": false,
		"red_tire_pos_in": box_c,
		"blue_tire_carried": true,
		"blue_tire_source_box": world.assigned_box,
	}, 0.05)
	t.assert_eq(int(r_acq["score_breakdown"]["red_drop_pts"]), 25, "live assigned red drop +25")
	t.assert_eq(int(r_acq["score_breakdown"]["blue_pickup_pts"]), 40, "live assigned blue pickup +40")
	# Drop blue tire before Lap 3 finishes -> revoked back to 0, while red_drop_pts stays 25 even without red_tire_pos_in!
	var r_drop := mc_revoke.step({
		"pose_in": Vector3(60.0, 16.5, 0.0),
		"red_tire_carried": false,
		"blue_tire_carried": false,
	}, 0.05)
	t.assert_eq(int(r_drop["score_breakdown"]["red_drop_pts"]), 25, "earned assigned red_drop_pts (+25) preserved after leaving box without red_tire_pos_in")
	t.assert_eq(int(r_drop["score_breakdown"]["blue_pickup_pts"]), 0, "dropping blue tire before Lap 3 finish revokes +40 back to 0")

	# none_race_only never gets phantom red_drop_pts when red_tire_carried: false is reported
	var mc_no_pickup := MissionController.new()
	mc_no_pickup.reset(world, race_cfg, layout, {"controller_mode": "manual_teleop", "catalog": catalog, "physical_exchange": true})
	var r_np := mc_no_pickup.step({"pose_in": Vector3(box_c.x, box_c.y, PI), "red_tire_carried": false}, 0.05)
	t.assert_eq(int(r_np["score_breakdown"]["red_drop_pts"]), 0, "none_race_only does not award phantom red drop credit")

	# blue_tire_source_box == 0 awards +20 (other_area), not +40 (assigned_box)
	var mc_other_area := MissionController.new()
	mc_other_area.reset(world, cfg, layout, {"controller_mode": "manual_teleop", "catalog": catalog, "physical_exchange": true})
	var r_oa := mc_other_area.step({
		"pose_in": Vector3(45.0, 16.5, 0.0),
		"blue_tire_carried": true,
		"blue_tire_source_box": 0,
	}, 0.05)
	t.assert_eq(int(r_oa["score_breakdown"]["blue_pickup_pts"]), 20, "blue_tire_source_box=0 awards +20 (other_area), not +40")

	# AUTO_STOP_S = 178.0 enforcement
	var r_autostop := mc_revoke.step({"pose_in": Vector3(60.0, 16.5, 0.0), "manual_v": 1.0, "sim_time_s": 179.0}, 0.05)
	t.assert_eq(str(r_autostop.get("phase", "")), "STOPPED", "match stops at AUTO_STOP_S = 178.0")
	t.assert_near(float(r_autostop.get("v_cmd", 9.0)), 0.0, 1e-6, "v_cmd zeroed after auto_stop")

	# 6. Straightaway white-line violation counter in world-ccw-line-sq-enf-align (fine multi-step & jump)
	var enf_world := RulesetWorld.build(catalog, "world-ccw-line-sq-enf-align", "cad_1x1", 1.0, 100)
	t.assert_not_null(enf_world, "enforced world builds")
	if enf_world != null:
		var mc_enf := MissionController.new()
		mc_enf.reset(enf_world, cfg, ArenaLayoutModel.from_world(enf_world), {"controller_mode": "manual_teleop", "catalog": catalog})
		# Fine multi-step crossing across y = 11.53..12.429 (centerline 11.98) must count exactly 1 violation
		mc_enf.step({"pose_in": Vector3(60.0, 16.5, -PI * 0.5)}, 0.05)
		mc_enf.step({"pose_in": Vector3(60.0, 13.0, -PI * 0.5)}, 0.05)
		mc_enf.step({"pose_in": Vector3(60.0, 12.2, -PI * 0.5)}, 0.05)
		mc_enf.step({"pose_in": Vector3(60.0, 11.8, -PI * 0.5)}, 0.05)
		mc_enf.step({"pose_in": Vector3(60.0, 11.4, -PI * 0.5)}, 0.05)
		var after_cross := mc_enf.step({"pose_in": Vector3(60.0, 8.0, -PI * 0.5)}, 0.05)
		t.assert_eq(int(after_cross.get("line_violations", 0)), 1, "single fine multi-step crossing counts exactly 1 white-line violation")
		# Crossing back across the white band counts as 2nd violation
		mc_enf.step({"pose_in": Vector3(60.0, 12.1, PI * 0.5)}, 0.05)
		var back_cross := mc_enf.step({"pose_in": Vector3(60.0, 14.0, PI * 0.5)}, 0.05)
		t.assert_eq(int(back_cross.get("line_violations", 0)), 2, "crossing back counts 2nd white-line violation")

	# 7. Immediate human_abort on overlapping humans-v1 10 in disc (separate from vehicle contacts)
	var layout_human := ArenaLayoutModel.from_world(world)
	layout_human.add_item({"id": "H01", "kind": "human_disc", "cx_in": 19.479, "cy_in": 39.0})
	var mc_human := MissionController.new()
	mc_human.reset(world, cfg, layout_human, {"controller_mode": "classical", "catalog": catalog})
	var out_human := mc_human.step({"pose_in": Vector3(19.479, 39.0, 0.0)}, 0.05)
	t.assert_true(bool(out_human.get("human_abort", false)), "overlapping 10 in human disc triggers immediate human_abort")
	t.assert_eq(str(out_human.get("phase", "")), "STOPPED", "human_abort sets phase to STOPPED")
	t.assert_near(float(out_human.get("v_cmd", 9.0)), 0.0, 1e-6, "human_abort zeroes v_cmd")
	t.assert_eq(out_human["score_breakdown"]["vehicle_contacts"], [0, 0, 0], "human contact never counts as vehicle contact")

	# Immediate human_abort in headless mode when moving onto a human disc
	var layout_human_move := ArenaLayoutModel.from_world(world)
	layout_human_move.add_item({"id": "H02", "kind": "human_disc", "cx_in": 26.0, "cy_in": 39.0})
	var mc_hm := MissionController.new()
	mc_hm.reset(world, cfg, layout_human_move, {"controller_mode": "manual_teleop", "catalog": catalog})
	mc_hm.step({"flag_up": false}, 0.5)
	mc_hm.step({"flag_up": true}, 0.2)
	mc_hm.step({"flag_up": true}, 0.2)
	var hit_human_headless := false
	for _k in range(15):
		var out_hm := mc_hm.step({"manual_v": 1.0, "manual_w": 0.0}, 0.05)
		if bool(out_hm.get("human_abort", false)):
			hit_human_headless = true
			t.assert_eq(str(out_hm.get("phase", "")), "STOPPED", "headless move onto human disc stops immediately")
			t.assert_near(float(out_hm.get("v_cmd", 9.0)), 0.0, 1e-6, "headless human_abort zeroes v_cmd immediately")
			break
	t.assert_true(hit_human_headless, "headless mode triggers immediate human_abort on moving onto human disc")


func _test_least_contact_lane_and_crawl_fix(t: TestHarness) -> void:
	# 1. _least_contact_lane_y selects the wider-gap side and always stays within [band.x + half, band.y - half]
	var low_band := Vector2(1.0, 23.5)
	var low_poly := PackedVector2Array([
		Vector2(60.0, 8.07),
		Vector2(68.55, 8.07),
		Vector2(68.55, 16.27),
		Vector2(60.0, 16.27),
	])
	var low_y := MissionController._least_contact_lane_y(low_band, low_poly, 10.0, 0.25)
	t.assert_near(low_y, 18.25, 1e-4, "_least_contact_lane_y returns 18.25 for low band plush y in [8.07, 16.27]")
	t.assert_true(low_y >= low_band.x + 5.25 - 1e-6 and low_y <= low_band.y - 5.25 + 1e-6, "low band lane_y stays in [band.x + half, band.y - half]")
	var low_y_flip := MissionController._least_contact_lane_y(low_band, low_poly, 10.0, 0.25, true)
	t.assert_near(low_y_flip, 6.25, 1e-4, "_least_contact_lane_y(flip=true) returns 6.25 for low band")

	var high_band := Vector2(24.5, 47.0)
	var high_poly := PackedVector2Array([
		Vector2(64.0, 33.73),
		Vector2(72.2, 33.73),
		Vector2(72.2, 42.28),
		Vector2(64.0, 42.28),
	])
	var high_y := MissionController._least_contact_lane_y(high_band, high_poly, 10.0, 0.25)
	t.assert_near(high_y, 29.75, 1e-4, "_least_contact_lane_y returns 29.75 for high band plush y in [33.73, 42.28]")
	t.assert_true(high_y >= high_band.x + 5.25 - 1e-6 and high_y <= high_band.y - 5.25 + 1e-6, "high band lane_y stays in [band.x + half, band.y - half]")
	var high_y_flip := MissionController._least_contact_lane_y(high_band, high_poly, 10.0, 0.25, true)
	t.assert_near(high_y_flip, 41.75, 1e-4, "_least_contact_lane_y(flip=true) returns 41.75 for high band")

	# 2. Route-end crawl fix: at last route index, 7 in away from endpoint facing it, v_cmd >= 0.12
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return
	var world := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100)
	var cfg := RobotConfig.default_config(catalog)
	if world == null or cfg == null:
		return
	var layout := ArenaLayoutModel.from_world(world)

	var mc := MissionController.new()
	mc.reset(world, cfg, layout, {"controller_mode": "classical", "contact_aware_lanes": true, "catalog": catalog})
	mc._phase = "TO_PIT"
	mc._set_route_for_phase("TO_PIT")
	var r: MissionController.RoutePath = mc._routes["TO_PIT"]
	mc._route_index = r.pts.size() - 1
	var end_pt: Vector2 = r.pts[r.pts.size() - 1]
	var pose_away := Vector3(end_pt.x + 7.0, end_pt.y, PI)
	var out := mc.step({
		"pose_in": pose_away,
		"v_in_s": 0.0,
		"w_rad_s": 0.0,
		"sim_time_s": 10.0,
	}, 1.0 / 120.0)
	t.assert_true(float(out.get("v_cmd", 0.0)) >= 0.12, "route-end crawl fix keeps v_cmd >= 0.12 when 7 in from TO_PIT endpoint (got %.4f)" % float(out.get("v_cmd", 0.0)))


func _test_stall_watchdog_and_recovery(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return
	var world := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100)
	var cfg := RobotConfig.default_config(catalog)
	if world == null or cfg == null:
		return
	var layout := ArenaLayoutModel.from_world(world)

	var mc := MissionController.new()
	mc.reset(world, cfg, layout, {"controller_mode": "classical", "contact_aware_lanes": true, "catalog": catalog})
	mc._phase = "LAP"
	mc._set_route_for_phase("LAP")
	var r: MissionController.RoutePath = mc._routes["LAP"]
	var idx := mini(20, r.pts.size() - 2)
	mc._route_index = idx
	var p0: Vector2 = r.pts[idx]
	var p1: Vector2 = r.pts[idx + 1]
	var fixed_pose := Vector3(p0.x, p0.y, atan2(p1.y - p0.y, p1.x - p0.x))

	var dt := 1.0 / 120.0
	var sim_t := 0.0
	var out_2s := {}
	for _i in range(240):
		sim_t += dt
		out_2s = mc.step({
			"pose_in": fixed_pose,
			"v_in_s": 0.0,
			"w_rad_s": 0.0,
			"sim_time_s": sim_t,
		}, dt)

	var has_recov_event := false
	var evs: Dictionary = out_2s.get("events", {})
	for k in evs.keys():
		if str(k).begins_with("stall_recovery_"):
			has_recov_event = true
			break
	t.assert_true(has_recov_event, "stall watchdog records stall_recovery_* event after 2.0 s frozen pose")
	t.assert_eq(str(out_2s.get("recovery_phase", "")), "reverse", "stall watchdog enters reverse recovery after 2.0 s frozen pose")
	t.assert_lt(float(out_2s.get("v_cmd", 0.0)), 0.0, "stall watchdog commands negative v_cmd during reverse recovery")

	# Continue with frozen pose until STOPPED("stuck") after >6 recoveries and not before
	var stopped_too_early := false
	var stopped_stuck := false
	var final_recov := 0
	for _j in range(4800):
		sim_t += dt
		var out_k := mc.step({
			"pose_in": fixed_pose,
			"v_in_s": 0.0,
			"w_rad_s": 0.0,
			"sim_time_s": sim_t,
		}, dt)
		var ph := str(out_k.get("phase", ""))
		var rc := int(out_k.get("stall_recoveries", 0))
		if ph == "STOPPED":
			if rc <= 6:
				stopped_too_early = true
			stopped_stuck = (str(out_k.get("stop_reason", "")) == "stuck")
			final_recov = rc
			break
	t.assert_false(stopped_too_early, "stall watchdog does not enter STOPPED before >6 recoveries at one spot")
	t.assert_true(stopped_stuck, "stall watchdog enters STOPPED with stop_reason == stuck after >6 recoveries")
	t.assert_gt(final_recov, 6, "stall watchdog triggers stuck only after >6 recoveries (got %d)" % final_recov)

	# Manual teleop never records stall_recovery_*
	var mc_man := MissionController.new()
	mc_man.reset(world, cfg, layout, {"controller_mode": "manual_teleop", "catalog": catalog})
	mc_man._phase = "LAP"
	mc_man._set_route_for_phase("LAP")
	var man_t := 0.0
	var out_man := {}
	for _m in range(360):
		man_t += dt
		out_man = mc_man.step({
			"pose_in": fixed_pose,
			"v_in_s": 0.0,
			"w_rad_s": 0.0,
			"manual_v": 0.5,
			"manual_w": 0.0,
			"sim_time_s": man_t,
		}, dt)
	var man_has_recov := false
	for mk in (out_man.get("events", {}) as Dictionary).keys():
		if str(mk).begins_with("stall_recovery_"):
			man_has_recov = true
			break
	t.assert_false(man_has_recov, "manual_teleop never records stall_recovery_* events")
	t.assert_eq(int(out_man.get("stall_recoveries", -1)), 0, "manual_teleop keeps stall_recoveries == 0")


func _test_pit_entry_alignment(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return
	var world := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100)
	var cfg := RobotConfig.default_config(catalog)
	if world == null or cfg == null:
		return
	var layout := ArenaLayoutModel.from_world(world)

	var mc := MissionController.new()
	mc.reset(world, cfg, layout, {
		"controller_mode": "classical",
		"contact_aware_lanes": true,
		"pit_align_entry": true,
		"catalog": catalog,
	})
	mc._phase = "TO_PIT"
	mc._set_route_for_phase("TO_PIT")
	var cg := mc._pit_corner_and_goal()
	var c_pt: Vector2 = cg[0]
	var g_pt: Vector2 = cg[1]
	var dt := 1.0 / 120.0

	var out_corner := mc.step({
		"pose_in": Vector3(c_pt.x, c_pt.y - 4.0, PI * 0.5),
		"v_in_s": 0.0,
		"w_rad_s": 0.0,
		"sim_time_s": 10.0,
	}, dt)
	t.assert_eq(str(mc._pit_stage), "to_corner", "pit alignment enters to_corner within 6 in of corner")
	t.assert_gt(float(out_corner.get("v_cmd", 0.0)), 0.0, "pit alignment drives forward during to_corner")

	var out_align := mc.step({
		"pose_in": Vector3(c_pt.x, c_pt.y, PI * 0.5),
		"v_in_s": 0.0,
		"w_rad_s": 0.0,
		"sim_time_s": 10.0 + dt,
	}, dt)
	t.assert_eq(str(mc._pit_stage), "align", "pit alignment enters align at corner")
	t.assert_lt(absf(float(out_align.get("v_cmd", 9.0))), 1e-6, "pit alignment zeroes v_cmd during in-place align")
	t.assert_true(absf(float(out_align.get("w_cmd", 0.0))) >= 0.35, "pit alignment commands |w_cmd| >= 0.35 during align")

	var h_enter := atan2(g_pt.y - c_pt.y, g_pt.x - c_pt.x)
	var out_enter := mc.step({
		"pose_in": Vector3(c_pt.x, c_pt.y, h_enter),
		"v_in_s": 0.0,
		"w_rad_s": 0.0,
		"sim_time_s": 10.0 + 2.0 * dt,
	}, dt)
	t.assert_eq(str(mc._pit_stage), "enter", "pit alignment enters enter once aligned toward pit goal")
	t.assert_gt(float(out_enter.get("v_cmd", 0.0)), 0.0, "pit alignment drives forward during enter")

	var mc_def := MissionController.new()
	mc_def.reset(world, cfg, layout, {"controller_mode": "classical", "catalog": catalog})
	mc_def._phase = "TO_PIT"
	mc_def._set_route_for_phase("TO_PIT")
	t.assert_eq(str(mc_def._pit_stage), "", "default controller without pit_align_entry keeps _pit_stage empty")


func _test_tipped_fail_fast(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return
	var world := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100)
	var cfg := RobotConfig.default_config(catalog)
	if world == null or cfg == null:
		return
	var layout := ArenaLayoutModel.from_world(world)
	var dt := 1.0 / 120.0

	# 1. Tilt 90 deg for 40 frames (0.33 s >= 0.25 s) -> STOPPED("tipped")
	var mc_tip := MissionController.new()
	mc_tip.reset(world, cfg, layout, {"controller_mode": "classical", "contact_aware_lanes": true, "catalog": catalog})
	mc_tip._phase = "LAP"
	mc_tip._set_route_for_phase("LAP")
	var r: MissionController.RoutePath = mc_tip._routes["LAP"]
	var idx := mini(20, r.pts.size() - 2)
	mc_tip._route_index = idx
	var p0: Vector2 = r.pts[idx]
	var p1: Vector2 = r.pts[idx + 1]
	var lap_pose := Vector3(p0.x, p0.y, atan2(p1.y - p0.y, p1.x - p0.x))
	var sim_t := 0.0
	var out_tip := {}
	for _i in range(40):
		sim_t += dt
		out_tip = mc_tip.step({
			"pose_in": lap_pose,
			"v_in_s": 0.0,
			"w_rad_s": 0.0,
			"tilt_deg": 90.0,
			"sim_time_s": sim_t,
		}, dt)
	t.assert_eq(str(out_tip.get("phase", "")), "STOPPED", "sustained 90 deg tilt stops the mission")
	t.assert_eq(str(out_tip.get("stop_reason", "")), "tipped", "sustained 90 deg tilt sets stop_reason == tipped")
	t.assert_near(float(out_tip.get("v_cmd", 9.0)), 0.0, 1e-6, "tipped fail-fast zeroes v_cmd")

	# 2. Tilt 10 deg for 40 frames -> does NOT stop
	var mc_ok := MissionController.new()
	mc_ok.reset(world, cfg, layout, {"controller_mode": "classical", "contact_aware_lanes": true, "catalog": catalog})
	mc_ok._phase = "LAP"
	mc_ok._set_route_for_phase("LAP")
	mc_ok._route_index = idx
	sim_t = 0.0
	var out_ok := {}
	for _j in range(40):
		sim_t += dt
		out_ok = mc_ok.step({
			"pose_in": lap_pose,
			"v_in_s": 0.0,
			"w_rad_s": 0.0,
			"tilt_deg": 10.0,
			"sim_time_s": sim_t,
		}, dt)
	t.assert_ne(str(out_ok.get("phase", "")), "STOPPED", "10 deg tilt does not trigger tipped stop")

	# 3. Tilt 90 deg for 20 frames (~0.17 s < 0.25 s hold) -> not stopped yet
	var mc_brief := MissionController.new()
	mc_brief.reset(world, cfg, layout, {"controller_mode": "classical", "contact_aware_lanes": true, "catalog": catalog})
	mc_brief._phase = "LAP"
	mc_brief._set_route_for_phase("LAP")
	mc_brief._route_index = idx
	sim_t = 0.0
	var out_brief := {}
	for _k in range(20):
		sim_t += dt
		out_brief = mc_brief.step({
			"pose_in": lap_pose,
			"v_in_s": 0.0,
			"w_rad_s": 0.0,
			"tilt_deg": 90.0,
			"sim_time_s": sim_t,
		}, dt)
	t.assert_ne(str(out_brief.get("phase", "")), "STOPPED", "brief 90 deg tilt (< 0.25 s) does not stop yet")


func _test_park_acceptance_near_goal(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return
	var world := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100)
	var cfg := RobotConfig.default_config(catalog)
	if world == null or cfg == null:
		return
	var layout := ArenaLayoutModel.from_world(world)
	var dt := 1.0 / 120.0

	var mc := MissionController.new()
	world.assigned_box = 3
	mc.reset(world, cfg, layout, {
		"controller_mode": "classical",
		"contact_aware_lanes": true,
		"pit_align_entry": true,
		"catalog": catalog,
	})
	mc._resolved_box = 3
	mc._box_source = "tag"
	mc._phase = "PARK"
	mc._set_route_for_phase("PARK")
	var cg := mc._pit_corner_and_goal()
	var g_pt: Vector2 = cg[1]

	var near_pose := Vector3(g_pt.x + 1.45, g_pt.y + 1.2, -2.64)
	var out_near := mc.step({
		"pose_in": near_pose,
		"v_in_s": 0.0,
		"w_rad_s": 0.0,
		"sim_time_s": 70.0,
	}, dt)
	t.assert_eq(str(out_near.get("phase", "")), "DONE", "near-goal Box 3 park pose with >= 75%% overlap completes to DONE")
	t.assert_true(mc._parked, "near-goal Box 3 park sets _parked = true")

	var mc_far := MissionController.new()
	mc_far.reset(world, cfg, layout, {
		"controller_mode": "classical",
		"contact_aware_lanes": true,
		"pit_align_entry": true,
		"catalog": catalog,
	})
	mc_far._resolved_box = 3
	mc_far._box_source = "tag"
	mc_far._phase = "PARK"
	mc_far._set_route_for_phase("PARK")
	var out_far := mc_far.step({
		"pose_in": Vector3(g_pt.x + 6.0, g_pt.y, PI),
		"v_in_s": 0.0,
		"w_rad_s": 0.0,
		"sim_time_s": 70.0,
	}, dt)
	t.assert_ne(str(out_far.get("phase", "")), "DONE", "pose 6 in from Box 3 goal does not complete PARK")

	var mc_nopit := MissionController.new()
	mc_nopit.reset(world, cfg, layout, {
		"controller_mode": "classical",
		"contact_aware_lanes": true,
		"pit_align_entry": false,
		"catalog": catalog,
	})
	mc_nopit._resolved_box = 3
	mc_nopit._box_source = "tag"
	mc_nopit._phase = "PARK"
	mc_nopit._set_route_for_phase("PARK")
	var out_nopit := mc_nopit.step({
		"pose_in": near_pose,
		"v_in_s": 0.0,
		"w_rad_s": 0.0,
		"sim_time_s": 70.0,
	}, dt)
	t.assert_ne(str(out_nopit.get("phase", "")), "DONE", "controller without pit_align_entry does not auto-complete PARK before _route_done")


func _test_exchange_live_align_timeout_and_tilt_abort(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return
	var world := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100)
	var cfg := RobotConfig.default_config(catalog)
	if world == null or cfg == null:
		return
	var layout := ArenaLayoutModel.from_world(world)
	var dt := 1.0 / 120.0

	var mc := MissionController.new()
	mc.reset(world, cfg, layout, {
		"controller_mode": "classical",
		"physical_exchange": true,
		"catalog": catalog,
	})
	mc._phase = "EXCHANGE"
	mc._exchange_subphase = "align_blue"
	mc._exchange_started_s = 0.0
	mc._subphase_t = 0.0
	mc._align_retries = 0

	var fixed_pose := Vector3(10.0, 9.0, PI)
	var blue_pos := Vector2(5.0, 9.0)
	var sim_t := 0.0
	var saw_close_gate := false
	var out_26 := {}
	for _i in range(312):
		sim_t += dt
		out_26 = mc.step({
			"pose_in": fixed_pose,
			"v_in_s": 0.0,
			"w_rad_s": 0.0,
			"blue_tire_in_intake": false,
			"blue_tire_pos_in": blue_pos,
			"tilt_deg": 0.0,
			"sim_time_s": sim_t,
		}, dt)
		if str(out_26.get("exchange_subphase", "")) == "close_gate":
			saw_close_gate = true
	t.assert_eq(str(out_26.get("exchange_subphase", "")), "back_off_blue", "live align_blue timeout backs off instead of closing gate")
	t.assert_lt(float(out_26.get("v_cmd", 0.0)), 0.0, "back_off_blue commands negative v_cmd")
	t.assert_near(float(out_26.get("gate_target_open", 0.0)), 1.0, 1e-6, "back_off_blue keeps gate open (1.0)")

	var saw_stage_blue := false
	var saw_bail := false
	var out_bail := {}
	for _j in range(2200):
		sim_t += dt
		out_bail = mc.step({
			"pose_in": fixed_pose,
			"v_in_s": 0.0,
			"w_rad_s": 0.0,
			"blue_tire_in_intake": false,
			"blue_tire_pos_in": blue_pos,
			"tilt_deg": 0.0,
			"sim_time_s": sim_t,
		}, dt)
		var sub := str(out_bail.get("exchange_subphase", ""))
		if sub == "stage_blue":
			saw_stage_blue = true
		if sub == "close_gate":
			saw_close_gate = true
		if sub == "back_off_blue_bail":
			saw_bail = true
		if str(out_bail.get("phase", "")) == "EXIT_PIT":
			break
	t.assert_true(saw_stage_blue, "live back_off_blue retries return through stage_blue")
	t.assert_true(saw_bail, "third live align_blue timeout enters back_off_blue_bail")
	t.assert_eq(str(out_bail.get("phase", "")), "EXIT_PIT", "back_off_blue_bail transitions to EXIT_PIT")
	t.assert_eq(mc._exchange_result, "bailed out", "exhausted align_blue retries record bailed out")
	t.assert_false(saw_close_gate, "live align_blue timeouts never enter close_gate")

	# live align_blue stops forward motion once robot reaches pocket goal_x floor
	var mc_stop := MissionController.new()
	mc_stop.reset(world, cfg, layout, {"controller_mode": "classical", "physical_exchange": true, "catalog": catalog})
	mc_stop._phase = "EXCHANGE"
	mc_stop._exchange_subphase = "align_blue"
	mc_stop._exchange_started_s = 0.0
	mc_stop._subphase_t = 0.0
	var out_stop := mc_stop.step({
		"pose_in": Vector3(blue_pos.x + MissionController.FORK_POCKET_OFFSET_IN - 0.6, blue_pos.y, PI),
		"v_in_s": 0.0,
		"w_rad_s": 0.0,
		"blue_tire_in_intake": false,
		"blue_tire_pos_in": blue_pos,
		"tilt_deg": 0.0,
		"sim_time_s": dt,
	}, dt)
	t.assert_near(float(out_stop.get("v_cmd", 9.0)), 0.0, 1e-6, "live align_blue zeroes v_cmd past pocket goal_x floor")

	# blue_tire_in_intake == true waits until tire is seated clear of front gate before close_gate
	var mc_in := MissionController.new()
	mc_in.reset(world, cfg, layout, {"controller_mode": "classical", "physical_exchange": true, "catalog": catalog})
	mc_in._phase = "EXCHANGE"
	mc_in._exchange_subphase = "align_blue"
	mc_in._exchange_started_s = 0.0
	mc_in._subphase_t = 0.0
	var out_edge := mc_in.step({
		"pose_in": Vector3(blue_pos.x + 3.65, blue_pos.y, PI),
		"v_in_s": 0.0,
		"w_rad_s": 0.0,
		"blue_tire_in_intake": true,
		"blue_tire_pos_in": blue_pos,
		"tilt_deg": 0.0,
		"sim_time_s": dt,
	}, dt)
	t.assert_eq(str(out_edge.get("exchange_subphase", "")), "align_blue", "blue_tire_in_intake=true at local_x=3.65 stays in align_blue clear of gate pinch")
	var out_in := mc_in.step({
		"pose_in": Vector3(blue_pos.x + MissionController.FORK_POCKET_OFFSET_IN, blue_pos.y, PI),
		"v_in_s": 0.0,
		"w_rad_s": 0.0,
		"blue_tire_in_intake": true,
		"blue_tire_pos_in": blue_pos,
		"tilt_deg": 0.0,
		"sim_time_s": 2.0 * dt,
	}, dt)
	t.assert_eq(str(out_in.get("exchange_subphase", "")), "close_gate", "blue_tire_in_intake=true once pocket-seated enters close_gate")

	# lift_blue with tilt_deg = 15.0 (live) aborts to back_off_blue_bail
	var mc_tilt := MissionController.new()
	mc_tilt.reset(world, cfg, layout, {"controller_mode": "classical", "physical_exchange": true, "catalog": catalog})
	mc_tilt._phase = "EXCHANGE"
	mc_tilt._exchange_subphase = "lift_blue"
	mc_tilt._exchange_started_s = 0.0
	mc_tilt._subphase_t = 0.0
	var out_tilt := mc_tilt.step({
		"pose_in": fixed_pose,
		"v_in_s": 0.0,
		"w_rad_s": 0.0,
		"blue_tire_in_intake": true,
		"tilt_deg": 15.0,
		"sim_time_s": dt,
	}, dt)
	t.assert_eq(str(out_tilt.get("exchange_subphase", "")), "back_off_blue_bail", "lift_blue with tilt_deg=15.0 aborts to back_off_blue_bail")


func _test_choose_arc_radius(t: TestHarness) -> void:
	t.assert_near(MissionController._choose_arc_radius(Vector2(80.0, 24.0), true, [], 10.0), 7.5, 1e-6, "empty east arc returns 7.5")
	t.assert_near(MissionController._choose_arc_radius(Vector2(44.0, 24.0), false, [], 10.0), 7.5, 1e-6, "empty west arc returns 7.5")

	var east_plush := [{
		"id": "p",
		"kind": "plush_guide",
		"cx_in": 90.9,
		"cy_in": 12.35,
		"yaw_rad": 0.0,
		"length_in": 8.55,
		"width_in": 8.2,
	}]
	t.assert_near(
		MissionController._choose_arc_radius(Vector2(80.0, 24.0), true, east_plush, 10.0),
		6.75,
		1e-6,
		"east arc with plush at (90.9, 12.35) selects divider-safe inner radius 6.75"
	)

	var pts_ref := MissionController._arc_pts(Vector2(80.0, 24.0), -0.5 * PI, 0.5 * PI)
	var pts_r := MissionController._arc_pts_r(Vector2(80.0, 24.0), -0.5 * PI, 0.5 * PI, 7.5)
	t.assert_eq(pts_r.size(), pts_ref.size(), "_arc_pts_r at 7.5 matches _arc_pts point count")
	var all_equal := (pts_r.size() == pts_ref.size())
	for i in range(mini(pts_r.size(), pts_ref.size())):
		if pts_r[i].distance_to(pts_ref[i]) > 1e-9:
			all_equal = false
			break
	t.assert_true(all_equal, "_arc_pts_r at 7.5 matches _arc_pts point by point")

	# Continuous quarter-ellipse LAP route around x=80 with divider clearance >= 5.20 in
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return
	var world := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 103)
	var cfg := RobotConfig.default_config(catalog)
	if world == null or cfg == null:
		return
	var layout := ArenaLayoutModel.from_world(world)
	var mc := MissionController.new()
	mc.reset(world, cfg, layout, {
		"controller_mode": "classical",
		"contact_aware_lanes": true,
		"catalog": catalog,
	})
	mc._rebuild_lap_route(east_plush)
	var lap_r: MissionController.RoutePath = mc._routes["LAP"]
	var divider_poly := SensorSuite.axis_rect_polygon(44.0, 23.5, 80.0, 24.5)
	var max_step_near_80 := 0.0
	var min_div_dist := INF
	for i in range(lap_r.pts.size()):
		var p := lap_r.pts[i]
		min_div_dist = minf(min_div_dist, SensorSuite.circle_polygon_distance(p.x, p.y, 0.0, divider_poly))
		if i > 0:
			var prev_p := lap_r.pts[i - 1]
			if absf(p.x - 80.0) <= 3.0 or absf(prev_p.x - 80.0) <= 3.0:
				max_step_near_80 = maxf(max_step_near_80, prev_p.distance_to(p))
	t.assert_lt(max_step_near_80, 1.2, "contact-aware LAP route has no step jump around x=80 (max=%.3f in)" % max_step_near_80)
	t.assert_true(min_div_dist >= 5.20, "contact-aware LAP route clears center divider by >= 5.20 in (min=%.3f in)" % min_div_dist)

	# Tight opposite-lane chicane completes symmetric S-blend before second obstacle
	var chicane_obs := [
		{
			"id": "obs_low_west",
			"kind": "plush_guide",
			"side": "low",
			"cx_in": 54.19,
			"cy_in": 10.0,
			"yaw_rad": PI * 0.5,
			"length_in": 8.55,
			"width_in": 8.2,
		},
		{
			"id": "obs_low_east",
			"kind": "plush_guide",
			"side": "low",
			"cx_in": 69.72,
			"cy_in": 14.30,
			"yaw_rad": PI * 0.5,
			"length_in": 8.55,
			"width_in": 8.2,
		},
	]
	mc._rebuild_lap_route(chicane_obs)
	var chicane_r: MissionController.RoutePath = mc._routes["LAP"]
	var y_at_58 := 0.0
	var y_at_69_5 := INF
	for p in chicane_r.pts:
		if p.y < 24.0 and absf(p.x - 58.0) <= 0.3:
			y_at_58 = maxf(y_at_58, p.y)
		if p.y < 24.0 and absf(p.x - 69.5) <= 0.3:
			y_at_69_5 = minf(y_at_69_5, p.y)
	t.assert_true(y_at_58 >= 18.0, "tight chicane holds first dodge lane past obstacle 1 rear face at x=58 (got y=%.3f)" % y_at_58)
	t.assert_true(y_at_69_5 <= 6.5, "tight chicane S-blend reaches outer lane (y<=6.5) before obstacle 2 center at x=69.5 (got y=%.3f)" % y_at_69_5)


func _test_exit_pit_avoids_displaced_plush_and_red_tire(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return
	var world := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100)
	var cfg := RobotConfig.default_config(catalog)
	if world == null or cfg == null:
		return
	var layout := ArenaLayoutModel.from_world(world)
	var mc := MissionController.new()
	mc.reset(world, cfg, layout, {
		"controller_mode": "classical",
		"contact_aware_lanes": true,
		"pit_align_entry": true,
		"catalog": catalog,
	})
	mc._resolved_box = 2
	mc._box_source = "tag"
	mc._phase = "EXIT_PIT"
	mc._set_route_for_phase("EXIT_PIT")

	var displaced := {
		"id": "obs_high_west",
		"kind": "plush_guide",
		"cx_in": 42.9,
		"cy_in": 28.6,
		"yaw_rad": 0.0,
		"length_in": 8.55,
		"width_in": 8.2,
	}
	mc._rebuild_exit_pit_route_for_live_obstacles(Vector3(8.6, 22.0, PI), [displaced])
	var r: MissionController.RoutePath = mc._routes["EXIT_PIT"]
	t.assert_gt(r.pts.size(), 10, "rebuilt EXIT_PIT route is non-empty")
	var displaced_poly := SensorSuite.obstacle_to_polygon(displaced)
	var saw_south_lane := false
	var min_merge_x := INF
	var min_plush_dist := INF
	for p in r.pts:
		if p.x < MissionController.PIT_LANE_X - 1.0 and p.y < 24.0:
			saw_south_lane = true
			t.assert_near(p.y, 22.0, 1e-4, "EXIT_PIT exits Box 2 along y = box_cy - 2.0 (22.0) clear of NW red tire")
		if p.x >= 28.0 and p.y >= 25.5 and p.y <= 36.5:
			min_merge_x = minf(min_merge_x, p.x)
			min_plush_dist = minf(min_plush_dist, SensorSuite.circle_polygon_distance(p.x, p.y, 0.0, displaced_poly))
	t.assert_true(saw_south_lane, "EXIT_PIT route includes south-lane exit out of pit box")
	t.assert_true(min_merge_x >= 33.25, "EXIT_PIT merge stays >= 33.25 in east of pit_divider x=28 (min=%.3f)" % min_merge_x)
	t.assert_true(min_plush_dist >= 5.0, "EXIT_PIT merge clears displaced plush at (42.9, 28.6) by >= 5.0 in (min=%.3f)" % min_plush_dist)
	t.assert_lt(r.pts[r.pts.size() - 1].distance_to(MissionController.GATE), 1e-4, "EXIT_PIT route terminates at GATE")


func _test_to_pit_north_bypass_and_outer_fillet(t: TestHarness) -> void:
	# 1. Outer-lane circular fillet when ry > rx stays continuous and climbs at x = 88.75
	var fillet := MissionController._quarter_ellipse_pts(Vector2(80.0, 24.0), -0.5 * PI, 0.0, 8.75, 17.75)
	t.assert_gt(fillet.size(), 10, "outer-lane fillet generates dense points")
	t.assert_lt(fillet[0].distance_to(Vector2(80.0, 6.25)), 1.0, "outer-lane fillet begins continuously at (80.0, 6.25)")
	t.assert_lt(fillet[fillet.size() - 1].distance_to(Vector2(88.75, 24.0)), 1e-4, "outer-lane fillet ends at east apex (88.75, 24.0)")
	var max_step := 0.0
	var min_x_above_15 := INF
	for i in range(fillet.size()):
		if i > 0:
			max_step = maxf(max_step, fillet[i - 1].distance_to(fillet[i]))
		if fillet[i].y >= 15.2:
			min_x_above_15 = minf(min_x_above_15, fillet[i].x)
	t.assert_lt(max_step, 1.0, "outer-lane fillet has smooth spacing (max=%.3f)" % max_step)
	t.assert_true(min_x_above_15 >= 88.5, "outer-lane fillet climbs along x=88.75 above y=15.2 (min_x=%.3f)" % min_x_above_15)

	# 2. TO_PIT routes via north doorway when displaced plush blocks south pit opening
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return
	var world := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 117)
	var cfg := RobotConfig.default_config(catalog)
	if world == null or cfg == null:
		return
	var layout := ArenaLayoutModel.from_world(world)
	var mc := MissionController.new()
	mc.reset(world, cfg, layout, {
		"controller_mode": "classical",
		"contact_aware_lanes": true,
		"pit_align_entry": true,
		"catalog": catalog,
	})
	mc._phase = "TO_PIT"
	mc._set_route_for_phase("TO_PIT")
	var south_blocker := {
		"id": "obs_high_west",
		"kind": "plush_guide",
		"cx_in": 32.2,
		"cy_in": 5.1,
		"yaw_rad": 0.0,
		"length_in": 8.55,
		"width_in": 8.2,
	}
	mc._rebuild_to_pit_route_for_live_obstacles("TO_PIT", Vector3(36.5, 24.0, -PI * 0.5), [south_blocker])
	var r_north: MissionController.RoutePath = mc._routes["TO_PIT"]
	var saw_north_door := false
	var entered_south_door := false
	for p in r_north.pts:
		if p.x >= 20.0 and p.x <= 32.0 and p.y >= 35.0:
			saw_north_door = true
		if p.x >= 22.0 and p.x <= 36.0 and p.y <= 15.0:
			entered_south_door = true
	t.assert_true(saw_north_door, "TO_PIT takes north doorway when south pit opening is blocked")
	t.assert_false(entered_south_door, "TO_PIT north bypass avoids blocked south pit opening")

	# 3. Unblocked south opening keeps default south route
	var mc_clear := MissionController.new()
	mc_clear.reset(world, cfg, layout, {
		"controller_mode": "classical",
		"contact_aware_lanes": true,
		"pit_align_entry": true,
		"catalog": catalog,
	})
	mc_clear._phase = "TO_PIT"
	mc_clear._set_route_for_phase("TO_PIT")
	mc_clear._rebuild_to_pit_route_for_live_obstacles("TO_PIT", Vector3(36.5, 24.0, -PI * 0.5), layout.get_plush_obstacles())
	var r_south: MissionController.RoutePath = mc_clear._routes["TO_PIT"]
	var stayed_south := false
	for p in r_south.pts:
		if p.x >= 22.0 and p.x <= 36.0 and p.y <= 15.0:
			stayed_south = true
			break
	t.assert_true(stayed_south, "TO_PIT keeps standard south route when south doorway is clear")

	# 4. Human disc in north doorway prevents north bypass
	var layout_h := ArenaLayoutModel.from_world(world)
	layout_h.add_item({"id": "human_north", "kind": "human_disc", "cx_in": 28.0, "cy_in": 39.25, "radius_in": 5.0})
	var mc_h := MissionController.new()
	mc_h.reset(world, cfg, layout_h, {
		"controller_mode": "classical",
		"contact_aware_lanes": true,
		"pit_align_entry": true,
		"catalog": catalog,
	})
	mc_h._phase = "TO_PIT"
	mc_h._set_route_for_phase("TO_PIT")
	mc_h._rebuild_to_pit_route_for_live_obstacles("TO_PIT", Vector3(36.5, 24.0, -PI * 0.5), [south_blocker])
	var r_h: MissionController.RoutePath = mc_h._routes["TO_PIT"]
	var used_north_near_human := false
	for p in r_h.pts:
		if p.x >= 20.0 and p.x <= 32.0 and p.y >= 35.0:
			used_north_near_human = true
			break
	t.assert_false(used_north_near_human, "TO_PIT never routes through north doorway when a human disc sits there")


func _test_cw_west_arc_south_exit_and_ekf_contact_relock(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return
	var world := RulesetWorld.build(catalog, "world-cw-line-sq-adv-align", "cad_1x1", 1.0, 103)
	var cfg := RobotConfig.default_config(catalog)
	if world == null or cfg == null:
		return
	var layout := ArenaLayoutModel.from_world(world)

	# 1. EKF contact covariance inflation allows 3-sigma relock after a 3.0 in sideways shove
	var ekf := EkfEstimator.new(0.1, 0.01, 0.01)
	ekf.init_pose(Vector3(60.0, 12.0, 0.0), 0.1, 0.01, 0.01)
	var ok_before := ekf.update_range_wall(Vector2.ZERO, -PI * 0.5, 14.0, world.barriers_in)
	t.assert_false(ok_before, "tight EKF rejects 3.0 in sideways-shoved wall range before contact inflation")
	ekf.inflate_contact_uncertainty(0.5)
	var ok_after := ekf.update_range_wall(Vector2.ZERO, -PI * 0.5, 14.0, world.barriers_in)
	t.assert_true(ok_after, "EKF accepts wall range after inflate_contact_uncertainty")
	t.assert_gt(ekf.get_pose_in().y, 14.0, "inflated EKF relocks y toward 15.0 (got %.2f)" % ekf.get_pose_in().y)

	# 2. West arc radius selects 8.75 around center-divider plush and 5.5 around pit-divider plush
	var cd_plush := [{
		"id": "p_cd",
		"kind": "plush_guide",
		"cx_in": 42.5,
		"cy_in": 25.5,
		"yaw_rad": 0.0,
		"length_in": 8.55,
		"width_in": 8.2,
	}]
	t.assert_near(
		MissionController._choose_arc_radius(Vector2(44.0, 24.0), false, cd_plush, 10.0),
		8.75,
		1e-6,
		"west arc selects 8.75 around center-divider west-end plush"
	)
	var pd_plush := [{
		"id": "p_pd",
		"kind": "plush_guide",
		"cx_in": 32.1,
		"cy_in": 16.5,
		"yaw_rad": 0.0,
		"length_in": 8.55,
		"width_in": 8.2,
	}]
	t.assert_near(
		MissionController._choose_arc_radius(Vector2(44.0, 24.0), false, pd_plush, 10.0),
		5.5,
		1e-6,
		"west arc selects 5.5 around pit-divider pinned plush"
	)

	# 3. EXIT_PIT uses south doorway when both standard north merge and x=33.3 channel are pinched
	var mc := MissionController.new()
	mc.reset(world, cfg, layout, {
		"controller_mode": "classical",
		"contact_aware_lanes": true,
		"pit_align_entry": true,
		"catalog": catalog,
	})
	mc._resolved_box = 2
	mc._box_source = "tag"
	mc._phase = "EXIT_PIT"
	mc._set_route_for_phase("EXIT_PIT")
	var north_pincher := {
		"id": "obs_pinch",
		"kind": "plush_guide",
		"cx_in": 38.0,
		"cy_in": 31.0,
		"yaw_rad": 0.0,
		"length_in": 8.55,
		"width_in": 8.2,
	}
	mc._rebuild_exit_pit_route_for_live_obstacles(Vector3(8.6, 22.0, PI), [north_pincher])
	var r_exit: MissionController.RoutePath = mc._routes["EXIT_PIT"]
	var saw_south_door := false
	var entered_north_pinch := false
	for p in r_exit.pts:
		if p.x >= 22.0 and p.x <= 35.0 and p.y <= 15.0:
			saw_south_door = true
		if p.x >= 22.0 and p.x <= 36.0 and p.y >= 30.0:
			entered_north_pinch = true
	t.assert_true(saw_south_door, "EXIT_PIT routes via south doorway when north channel is pinched")
	t.assert_false(entered_north_pinch, "EXIT_PIT south exit avoids pinched north channel")
	t.assert_lt(r_exit.pts[r_exit.pts.size() - 1].distance_to(MissionController.GATE), 1e-4, "south EXIT_PIT terminates at GATE")

	# 4. Centered clear-lane avoidance on single_plush + post-finish PARK contacts do not penalize Lap 3
	var w_single := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100, "single_plush")
	var l_single := ArenaLayoutModel.from_world(w_single)
	var mc_clean := MissionController.new()
	mc_clean.reset(w_single, cfg, l_single, {
		"controller_mode": "classical",
		"contact_aware_lanes": true,
		"pit_align_entry": true,
		"catalog": catalog,
	})
	var inner_car := [{
		"id": "obs_low_inner",
		"kind": "plush_single",
		"cx_in": 60.0,
		"cy_in": 15.6,
		"yaw_rad": 0.0,
		"length_in": 5.0,
		"width_in": 4.2,
	}]
	var spans_clean := mc_clean._build_spans("low", inner_car, 44.0, 80.0, 10.0)
	t.assert_eq(spans_clean.size(), 1, "single clear obstacle builds 1 centered span")
	# Free center interval: [1.0 + 5.25, (15.6 - 2.1) - 5.25] = [6.25, 8.25]; width 2.0 >= 1.4 -> wall-safe bias (+0.75 in) -> [6.75, 8.25], midpoint = 7.50 in
	t.assert_near(float(spans_clean[0]["y"]), 7.50, 1e-4, "contact_aware_lanes centers in wall-safe free interval (7.50 in)")

	# Post-finish PARK contacts (_laps >= 3) must not retroactively corrupt Lap 3 wall_contacts[2]
	mc_clean._laps = 3
	mc_clean._phase = "PARK"
	mc_clean._wall_contacts = [0, 0, 0]
	mc_clean._vehicle_contacts = [0, 0, 0]
	mc_clean._record_wall_and_vehicle_contacts({"wall_contact": true, "vehicle_contact": true}, PackedVector2Array(), [])
	t.assert_eq(mc_clean._wall_contacts, [0, 0, 0], "PARK contacts after 3 laps do not penalize Lap 3 wall_contacts")
	t.assert_eq(mc_clean._vehicle_contacts, [0, 0, 0], "PARK contacts after 3 laps do not penalize Lap 3 vehicle_contacts")

	# 5. Shared inner-divider straight lane kept without unnecessary swerve + wall-safe pit drop & reverse-first EXIT_PIT
	var pair_inner := [
		{"id": "obs_lw", "kind": "plush_single", "cx_in": 50.0, "cy_in": 5.5, "yaw_rad": 0.0, "length_in": 5.0, "width_in": 4.2},
		{"id": "obs_le", "kind": "plush_single", "cx_in": 70.9, "cy_in": 9.8, "yaw_rad": 0.0, "length_in": 5.0, "width_in": 4.2},
	]
	var spans_pair := mc_clean._build_spans("low", pair_inner, 44.0, 80.0, 10.0)
	t.assert_eq(spans_pair.size(), 1, "two low obstacles sharing inner-divider lane collapse into 1 straight span")
	t.assert_near(float(spans_pair[0]["y"]), 17.575, 1e-4, "shared inner-divider lane stays straight and wall-safe at 17.575 in")

	mc_clean._phase = "TO_PIT"
	mc_clean._resolved_box = 2
	var cg_b2 := mc_clean._pit_corner_and_goal()
	t.assert_near((cg_b2[1] as Vector2).y, 25.5, 1e-4, "Pit Box 2 red drop centers at box_cy + 1.5 (4.5 in inside box edge)")
	mc_clean._resolved_box = 3
	var cg_b3 := mc_clean._pit_corner_and_goal()
	t.assert_lt((cg_b3[1] as Vector2).y, 39.26, "Pit Box 3 red drop stays <= 39.25 in for wall-safe rotation")

	mc_clean._phase = "EXIT_PIT"
	mc_clean._set_route_for_phase("EXIT_PIT")
	var exit_cmd := mc_clean._compute_command({}, Vector3(8.7, 22.0, PI), 0.0, 0.0, 0.045, 0.0, 1.0 / 120.0)
	t.assert_lt(float(exit_cmd.get("v_cmd", 0.0)), -0.2, "EXIT_PIT reverses straight out of pit box and off rails before turning")

	# 6. Tight 10.2 in corridor centers via 0.05 in fallback instead of crowding obstacle + inner shared 18.25 in lane kept straight
	var tight_obs := [{"id": "obs_tight", "kind": "plush_single", "cx_in": 47.8, "cy_in": 13.3, "yaw_rad": 0.0, "length_in": 5.0, "width_in": 4.2}]
	var spans_tight := mc_clean._build_spans("low", tight_obs, 44.0, 80.0, 10.0)
	t.assert_eq(spans_tight.size(), 1, "tight 10.2 in gap builds 1 centered span")
	t.assert_near(float(spans_tight[0]["y"]), 6.1, 0.06, "tight 10.2 in corridor centers in [6.05, 6.15] via 0.05 in fallback (not pinned into plush)")

	var pair_112 := [
		{"id": "obs_lw", "kind": "plush_single", "cx_in": 50.0, "cy_in": 5.5, "yaw_rad": 0.0, "length_in": 5.0, "width_in": 4.2},
		{"id": "obs_le", "kind": "plush_single", "cx_in": 70.9, "cy_in": 10.9, "yaw_rad": 0.0, "length_in": 5.0, "width_in": 4.2},
	]
	var spans_112 := mc_clean._build_spans("low", pair_112, 44.0, 80.0, 10.0)
	t.assert_eq(spans_112.size(), 1, "shared 18.25 in inner-divider lane collapses into 1 flat span (no unnecessary swerve)")
	t.assert_near(float(spans_112[0]["y"]), 18.25, 1e-4, "shared 18.25 in inner-divider lane stays flat at 18.25 in")

	# 7. Preset-accurate VehicleMap sizing + ToF free-space ray clearing + EKF corner-discontinuity guard
	t.assert_near(mc_clean._vmap.guide_length_in, 5.0, 1e-4, "live VehicleMap adopts single_plush length (5.0 in)")
	t.assert_near(mc_clean._vmap.guide_width_in, 4.2, 1e-4, "live VehicleMap adopts single_plush width (4.2 in)")
	var vm_test := SensorSuite.VehicleMap.new(2, 4.5, 5.0, 4.2)
	vm_test.add([{"is_vehicle": true, "dropped": false, "world_xy": Vector2(55.0, 15.0)}], Vector3(40.0, 15.0, 0.0))
	vm_test.add([{"is_vehicle": true, "dropped": false, "world_xy": Vector2(55.1, 15.1)}], Vector3(40.0, 15.0, 0.0))
	t.assert_eq(vm_test.vehicles().size(), 1, "VehicleMap creates 1 cluster after 2 hits")
	var clear_ray := [{"is_vehicle": false, "dropped": false, "origin_world_in": Vector2(40.0, 15.0), "world_xy": Vector2(95.0, 15.0), "range_in": 55.0}]
	for _r in range(6):
		vm_test.prune_ray_cleared(clear_ray, 6)
	t.assert_eq(vm_test.vehicles().size(), 0, "VehicleMap.prune_ray_cleared removes stale ghost cluster traversed by 6 clear ToF rays")

	# EKF corner-grazing discontinuity guard: ray aimed right at center divider east corner (80.0, 24.5) must not teleport pose
	var ekf_c := EkfEstimator.new()
	ekf_c.init_pose(Vector3(70.0, 24.5, 0.0))
	ekf_c.inflate_contact_uncertainty(2.0)
	var before_c := ekf_c.get_pose_in()
	var ok_c := ekf_c.update_range_wall(Vector2(0.0, 0.0), 0.0, 25.0, w_single.barriers_in)
	var after_c := ekf_c.get_pose_in()
	t.assert_false(ok_c, "EKF rejects corner-grazing finite-difference Jacobian discontinuity")
	t.assert_lt(Vector2(after_c.x - before_c.x, after_c.y - before_c.y).length(), 1e-6, "EKF pose unchanged on rejected corner ray")

	# 8. Wave 10 regressions: hairpin X-extent filter, enforced-lane white-band avoidance,
	#    pit-divider-pinned exit_gate shift, stall-spot reset after travel, and EKF contact P cap.
	var hairpin_displaced := [
		{"id": "obs_west_hp", "kind": "plush_guide", "cx_in": 31.2, "cy_in": 35.6, "yaw_rad": 0.0, "length_in": 8.55, "width_in": 8.2},
		{"id": "obs_east_hp", "kind": "plush_guide", "cx_in": 90.8, "cy_in": 11.4, "yaw_rad": 0.0, "length_in": 8.55, "width_in": 8.2},
	]
	t.assert_eq(mc_clean._build_spans("high", [hairpin_displaced[0]], 80.0, 44.0, 10.0).size(), 0, "hairpin obstacle west of x=38.75 does not create phantom straightaway span")
	t.assert_eq(mc_clean._build_spans("low", [hairpin_displaced[1]], 44.0, 80.0, 10.0).size(), 0, "hairpin obstacle east of x=85.25 does not create phantom straightaway span")

	# Enforced lane_rule holds a single full-straight lane clear of y=11.98 (low) / y=36.02 (high)
	var w_enf := RulesetWorld.build(catalog, "world-ccw-line-sq-enf-align", "cad_1x1", 1.0, 100, "single_plush")
	var l_enf := ArenaLayoutModel.from_world(w_enf)
	var mc_enf := MissionController.new()
	mc_enf.reset(w_enf, cfg, l_enf, {
		"controller_mode": "classical",
		"contact_aware_lanes": true,
		"pit_align_entry": true,
		"catalog": catalog,
	})
	var enf_obs := [{"id": "obs_le", "kind": "plush_single", "cx_in": 70.9, "cy_in": 17.5, "yaw_rad": 0.0, "length_in": 5.0, "width_in": 4.2}]
	var enf_spans := mc_enf._build_spans("low", enf_obs, 44.0, 80.0, 10.0)
	t.assert_eq(enf_spans.size(), 1, "enforced lane_rule produces 1 full-straight span for single low obstacle")
	t.assert_near(float(enf_spans[0]["x_near"]), 44.0, 1e-4, "enforced single-lane span begins at x=44.0 (transitions in west hairpin)")
	t.assert_near(float(enf_spans[0]["x_far"]), 80.0, 1e-4, "enforced single-lane span holds to x=80.0 (no mid-straight white-line crossing)")
	t.assert_lt(float(enf_spans[0]["y"]), 11.15, "enforced low outer lane stays strictly south of y=11.98 white band")

	# Pit-divider-pinned obstacle directly west of GATE shifts EXIT_PIT exit_gate east into open channel
	var mc_gate := MissionController.new()
	mc_gate.reset(w_single, cfg, l_single, {
		"controller_mode": "classical",
		"contact_aware_lanes": true,
		"pit_align_entry": true,
		"catalog": catalog,
	})
	mc_gate._resolved_box = 3
	mc_gate._phase = "EXIT_PIT"
	mc_gate._set_route_for_phase("EXIT_PIT")
	var gate_blocker := [{"id": "obs_hw", "kind": "plush_small", "cx_in": 30.0, "cy_in": 25.5, "yaw_rad": -PI * 0.5, "length_in": 8.0, "width_in": 4.0}]
	mc_gate._rebuild_exit_pit_route_for_live_obstacles(Vector3(16.6, 9.0, 0.0), gate_blocker)
	var r_shifted: MissionController.RoutePath = mc_gate._routes["EXIT_PIT"]
	var end_shifted: Vector2 = r_shifted.pts[r_shifted.pts.size() - 1]
	t.assert_gt(end_shifted.x, MissionController.GATE.x + 0.5, "pit-divider obstacle spanning GATE.y shifts EXIT_PIT goal east into open channel (x=%.2f)" % end_shifted.x)
	t.assert_lt(end_shifted.x, 38.8, "shifted EXIT_PIT goal stays clear of center divider x=44.0 (x=%.2f)" % end_shifted.x)

	# Stall-spot counter resets once robot drives cleanly away from the previous stall location
	mc_gate._phase = "LAP"
	mc_gate._stall_spot = Vector2(38.1, 24.0)
	mc_gate._stall_spot_count = 6
	mc_gate._last_rev_stuck = true
	mc_gate._recovery_phase = ""
	mc_gate._update_stall_watchdog({}, Vector3(60.0, 16.0, 0.0), {"v_cmd": 0.5, "w_cmd": 0.0}, 1.0 / 120.0)
	t.assert_eq(mc_gate._stall_spot_count, 0, "driving > 12.5 in away from stall spot resets _stall_spot_count")
	t.assert_false(mc_gate._last_rev_stuck, "driving away resets _last_rev_stuck")

	# Sensed-recovery online VehicleMap occlusion filter blocks plush-occluded wall rays from spoofing EKF y
	var mc_occ := MissionController.new()
	mc_occ.reset(w_single, cfg, l_single, {
		"controller_mode": "sensed_recovery",
		"contact_aware_lanes": true,
		"catalog": catalog,
	})
	mc_occ._ekf.init_pose(Vector3(65.0, 31.0, PI))
	mc_occ._ekf.inflate_contact_uncertainty(2.0)
	mc_occ._vmap = SensorSuite.VehicleMap.new(1, 5.0, 8.55, 8.2)
	mc_occ._vmap.add([{"is_vehicle": true, "dropped": false, "world_xy": Vector2(65.0, 41.0)}], Vector3(65.0, 31.0, PI))
	var occ_plush := [{"id": "obs_he", "kind": "plush_guide", "cx_in": 65.0, "cy_in": 41.0, "yaw_rad": 0.0, "length_in": 8.55, "width_in": 8.2}]
	var before_occ_y := mc_occ._ekf.get_pose_in().y
	mc_occ._update_ekf_ranges(Vector3(65.0, 31.0, PI), [], occ_plush)
	t.assert_lt(absf(mc_occ._ekf.get_pose_in().y - before_occ_y), 1.5, "online VehicleMap occlusion filter prevents north-wall plush from pulling EKF y into wall")

	# 9. Wave 11 regressions: bundled rl_single_plush_policy loads 38 finite weights, steers symmetrically,
	#    and EXIT_PIT _exit_pit_cleared_rails latch prevents hysteresis ping-pong at x=15 in.
	t.assert_true("rl_single_plush_policy" in MissionController.VALID_MODES, "rl_single_plush_policy registered in VALID_MODES")
	var mc_sp_rl := MissionController.new()
	mc_sp_rl.reset(w_single, cfg, l_single, {
		"controller_mode": "rl_single_plush_policy",
		"contact_aware_lanes": true,
		"pit_align_entry": true,
		"catalog": catalog,
	})
	var sp_w := mc_sp_rl._active_policy_weights()
	t.assert_eq(sp_w.size(), MissionController.POLICY_WEIGHT_COUNT, "bundled rl_single_plush_policy loads 38 weights")
	var obs_left: Array[float] = [0.5, 0.35, 0.0, 1.0, 0.5, 0.0, 0.4, 0.3, 0.2, 0.5, 0.33, 0.33, 0.66, 0.0, 0.1, 0.5, 1.0, 0.0]
	var obs_right: Array[float] = [0.5, 0.35, 0.0, 1.0, 0.5, 0.0, 0.4, -0.3, -0.2, 0.5, 0.33, 0.33, 0.66, 0.0, 0.1, 0.5, 1.0, 0.0]
	var act_l := MissionController._eval_linear_policy(sp_w, obs_left)
	var act_r := MissionController._eval_linear_policy(sp_w, obs_right)
	t.assert_gt(act_l.x, 0.1, "bundled rl_single_plush_policy commands forward throttle for ahead waypoint")
	t.assert_gt(act_l.y, 0.2, "bundled rl_single_plush_policy steers left (+w) for left waypoint")
	t.assert_lt(act_r.y, -0.2, "bundled rl_single_plush_policy steers right (-w) for right waypoint")

	# Wave 47: bundled rl_compact_8_5_policy loads 38 finite ego-symmetric weights and steers symmetrically
	t.assert_true("rl_compact_8_5_policy" in MissionController.VALID_MODES, "Wave 47: rl_compact_8_5_policy registered in VALID_MODES")
	var mc_c85_rl := MissionController.new()
	mc_c85_rl.reset(w_single, cfg, l_single, {
		"controller_mode": "rl_compact_8_5_policy",
		"contact_aware_lanes": true,
		"pit_align_entry": true,
		"catalog": catalog,
	})
	var c85_w := mc_c85_rl._active_policy_weights()
	t.assert_eq(c85_w.size(), MissionController.POLICY_WEIGHT_COUNT, "Wave 47: bundled rl_compact_8_5_policy loads 38 weights")
	var c85_act_l := MissionController._eval_linear_policy(c85_w, obs_left)
	var c85_act_r := MissionController._eval_linear_policy(c85_w, obs_right)
	t.assert_gt(c85_act_l.x, 0.1, "Wave 47: rl_compact_8_5_policy commands forward throttle for ahead waypoint")
	t.assert_near(c85_act_l.x, c85_act_r.x, 1e-4, "Wave 47: ego-symmetric rl_compact_8_5_policy throttle is mirror-symmetric")
	t.assert_gt(c85_act_l.y, 0.2, "Wave 47: rl_compact_8_5_policy steers left (+w) for left waypoint")
	t.assert_near(c85_act_l.y, -c85_act_r.y, 1e-4, "Wave 47: ego-symmetric rl_compact_8_5_policy steering is odd mirror-symmetric")

	# Wave arena-sim-v16: bundled rl_mlp_sensed_pico2_policy loads 128 finite rl-policy/2 MLP-6 weights,
	# steers left/right cleanly, and exposes analytical MLP Jacobian bars in RlInspectorPanel snapshot.
	t.assert_true("rl_mlp_sensed_pico2_policy" in MissionController.VALID_MODES, "Wave v16: rl_mlp_sensed_pico2_policy registered in VALID_MODES")
	var mc_mlp_rl := MissionController.new()
	mc_mlp_rl.reset(w_single, cfg, l_single, {
		"controller_mode": "rl_mlp_sensed_pico2_policy",
		"contact_aware_lanes": true,
		"pit_align_entry": true,
		"sensed_rl": true,
		"pico2_loop": true,
		"catalog": catalog,
	})
	var mlp_w := mc_mlp_rl._active_policy_weights()
	t.assert_eq(mlp_w.size(), 6 * (MissionController.OBS_LEN + 3) + 2, "Wave v16: bundled rl_mlp_sensed_pico2_policy loads 128 MLP-6 weights")
	var mlp_sum := mc_mlp_rl.get_bundled_rl_summary()
	t.assert_true(mlp_sum.has("rl_mlp_sensed_pico2"), "Wave v16: bundled RL summary exposes rl_mlp_sensed_pico2")
	t.assert_eq(str((mlp_sum["rl_mlp_sensed_pico2"] as Dictionary).get("arch", "")), "mlp", "Wave v16: rl_mlp_sensed_pico2 meta arch == mlp")
	t.assert_eq(int((mlp_sum["rl_mlp_sensed_pico2"] as Dictionary).get("hidden_dim", 0)), 6, "Wave v16: rl_mlp_sensed_pico2 meta hidden_dim == 6")
	var mlp_act_l := MissionController._eval_mlp_policy(mlp_w, obs_left, 6)
	var mlp_act_r := MissionController._eval_mlp_policy(mlp_w, obs_right, 6)
	t.assert_gt(mlp_act_l.x, 0.1, "Wave v16: rl_mlp_sensed_pico2_policy drives forward for left-ahead waypoint")
	t.assert_gt(mlp_act_r.x, 0.1, "Wave v16: rl_mlp_sensed_pico2_policy drives forward for right-ahead waypoint")
	t.assert_gt(mlp_act_l.y, 0.2, "Wave v16: rl_mlp_sensed_pico2_policy steers left (+w) for left waypoint")
	t.assert_lt(mlp_act_r.y, -0.2, "Wave v16: rl_mlp_sensed_pico2_policy steers right (-w) for right waypoint")
	mc_mlp_rl.step({}, 0.05)
	var mlp_insp: Dictionary = mc_mlp_rl.get_policy_inspection()
	t.assert_eq(str(mlp_insp.get("arch", "")), "mlp", "Wave v16: RL inspector reports arch == mlp for bundled MLP preset")
	t.assert_eq(int(mlp_insp.get("hidden_dim", 0)), 6, "Wave v16: RL inspector reports hidden_dim == 6")
	t.assert_eq((mlp_insp.get("hidden_activations", []) as Array).size(), 6, "Wave v16: RL inspector exposes 6 hidden tanh activations")
	t.assert_eq((mlp_insp.get("top_v_contrib", []) as Array).size(), 3, "Wave v16: RL inspector exposes top-3 analytical v Jacobian bars")
	t.assert_eq((mlp_insp.get("top_w_contrib", []) as Array).size(), 3, "Wave v16: RL inspector exposes top-3 analytical w Jacobian bars")

	# EXIT_PIT rail-clear latch prevents reversing again after clearing x >= 15.0
	mc_sp_rl._phase = "EXIT_PIT"
	mc_sp_rl._set_route_for_phase("EXIT_PIT")
	var cmd_on_rails := mc_sp_rl._compute_command({}, Vector3(9.5, 22.0, PI), 0.0, 0.0, 0.045, 0.0, 1.0 / 120.0)
	t.assert_lt(float(cmd_on_rails.get("v_cmd", 0.0)), -0.2, "EXIT_PIT reverses off pit rails before x >= 15.0")
	t.assert_false(mc_sp_rl._exit_pit_cleared_rails, "rail-clear latch remains false while on rails")
	mc_sp_rl._compute_command({}, Vector3(15.2, 22.0, PI), 0.0, 0.0, 0.045, 0.0, 1.0 / 120.0)
	t.assert_true(mc_sp_rl._exit_pit_cleared_rails, "rail-clear latch sets once x >= 15.0")
	var cmd_after_clear := mc_sp_rl._compute_command({}, Vector3(14.6, 22.0, PI), 0.0, 0.0, 0.045, 0.0, 1.0 / 120.0)
	t.assert_ne(float(cmd_after_clear.get("v_cmd", 0.0)), -0.35, "rail-clear latch prevents reverse ping-pong if robot drifts back below x=15.0")

	# 10. Wave 13 regressions: Box 1 wall-safe stage_blue S-curve, Box 1 EXIT_PIT east-north lift
	#     reverse, and PARK lane clearance (box_cy - 0.5) + raised forks across all 3 pit boxes.
	var mc_b1 := MissionController.new()
	mc_b1.reset(w_single, cfg, l_single, {
		"controller_mode": "classical",
		"contact_aware_lanes": true,
		"pit_align_entry": true,
		"catalog": catalog,
	})
	mc_b1._resolved_box = 1
	mc_b1._phase = "EXCHANGE"
	mc_b1._exchange_subphase = "stage_blue"
	var cmd_b1_rev := mc_b1._exchange_subphase_command({"blue_tire_pos_in": Vector2(5.5, 7.0)}, Vector3(15.5, 10.5, PI))
	t.assert_lt(float(cmd_b1_rev.get("v_cmd", 0.0)), -0.1, "Box 1 stage_blue reverses east-south instead of spinning south at y=7.0")
	var cmd_b1_fwd := mc_b1._exchange_subphase_command({"blue_tire_pos_in": Vector2(5.5, 7.0)}, Vector3(20.5, 8.6, PI))
	t.assert_gt(float(cmd_b1_fwd.get("v_cmd", 0.0)), 0.1, "Box 1 stage_blue drives shallow west-south from x>=20.4 toward (15.5, 7.0)")

	mc_b1._phase = "EXIT_PIT"
	mc_b1._set_route_for_phase("EXIT_PIT")
	var cmd_b1_lift := mc_b1._compute_command({}, Vector3(15.2, 7.1, PI), 0.0, 0.0, 0.045, 0.0, 1.0 / 120.0)
	t.assert_lt(float(cmd_b1_lift.get("v_cmd", 0.0)), -0.2, "Box 1 EXIT_PIT keeps reversing north-east past x=15.0 while y < 8.55")
	t.assert_false(mc_b1._exit_pit_cleared_rails, "Box 1 EXIT_PIT does not unlatch pivot until y >= 8.55")
	mc_b1._compute_command({}, Vector3(18.5, 8.7, PI), 0.0, 0.0, 0.045, 0.0, 1.0 / 120.0)
	t.assert_true(mc_b1._exit_pit_cleared_rails, "Box 1 EXIT_PIT latches rail-clear once y >= 8.55 (safe square pivot margin)")

	for b_idx in [1, 2, 3]:
		mc_b1._resolved_box = b_idx
		mc_b1._phase = "PARK"
		mc_b1._set_route_for_phase("PARK")
		var cg_p := mc_b1._pit_corner_and_goal()
		var box_cy_p := float(w_single.get_pit_box(b_idx)["center_in"].y)
		t.assert_near((cg_p[1] as Vector2).y, box_cy_p - 2.0, 1e-4, "Box %d PARK straddles pit rails symmetrically on box_cy - 2.0" % b_idx)
	mc_b1._red_tire_carried = false
	mc_b1._blue_tire_carried = false
	var cmd_park_lift := mc_b1._compute_command({}, Vector3(16.6, 23.5, PI), 0.0, 0.0, 0.0, 0.0, 1.0 / 120.0)
	t.assert_near(float(cmd_park_lift.get("lift_target_m", 0.0)), 0.045, 1e-4, "PARK keeps forks raised (45 mm) above 14 mm pit rails even if tire dropped")

	# 11. Wave 14 regressions: mechanism-aware PARK lane (compliant_roller_scoop Boxes 1-2 use box_cy - 0.5)
	#     and tangential CW ENTER / TO_PIT / EXIT_PIT routing (zero west-channel 180 deg U-turns).
	var scoop_cfg := cfg.clone()
	scoop_cfg.apply_patch({"chassis_id": "round_10in", "mechanism_id": "compliant_roller_scoop"})
	var mc_sc := MissionController.new()
	mc_sc.reset(w_single, scoop_cfg, l_single, {
		"controller_mode": "classical",
		"contact_aware_lanes": true,
		"pit_align_entry": true,
		"catalog": catalog,
	})
	mc_sc._resolved_box = 2
	mc_sc._phase = "PARK"
	mc_sc._set_route_for_phase("PARK")
	var cg_sc2 := mc_sc._pit_corner_and_goal()
	t.assert_near((cg_sc2[1] as Vector2).y, 23.5, 1e-4, "compliant_roller_scoop Box 2 PARK targets box_cy - 0.5 (23.5)")
	mc_sc._resolved_box = 3
	mc_sc._set_route_for_phase("PARK")
	var cg_sc3 := mc_sc._pit_corner_and_goal()
	t.assert_near((cg_sc3[1] as Vector2).y, 37.0, 1e-4, "compliant_roller_scoop Box 3 PARK stays dead-center on 37.0")

	var w_cw := RulesetWorld.build(catalog, "world-cw-line-sq-adv-align", "cad_1x1", 1.0, 101, "single_plush")
	var l_cw := ArenaLayoutModel.from_world(w_cw)
	var mc_cw_tan := MissionController.new()
	mc_cw_tan.reset(w_cw, cfg, l_cw, {
		"controller_mode": "classical",
		"contact_aware_lanes": true,
		"pit_align_entry": true,
		"catalog": catalog,
	})
	var cw_enter_r: MissionController.RoutePath = mc_cw_tan._routes["ENTER"]
	var cw_enter_end: Vector2 = cw_enter_r.pts[cw_enter_r.pts.size() - 1]
	t.assert_gt(cw_enter_end.x, 40.0, "tangential CW ENTER merges east onto CW high straight (x=%.2f > 40)" % cw_enter_end.x)
	t.assert_gt(cw_enter_end.y, 29.0, "tangential CW ENTER stays on high side (y=%.2f > 29)" % cw_enter_end.y)
	mc_cw_tan._route_name = "ENTER"
	mc_cw_tan._set_route_for_phase("LAP")
	t.assert_gt(mc_cw_tan._route_index, 0, "CW ENTER -> LAP handoff advances route_index onto high straight instead of 180 deg U-turn")
	var cw_pit_r: MissionController.RoutePath = mc_cw_tan._routes["TO_PIT"]
	t.assert_gt(cw_pit_r.at(8.0).y, 29.0, "tangential CW TO_PIT exits GATE northward through north doorway")
	var cw_exit_r: MissionController.RoutePath = mc_cw_tan._routes["EXIT_PIT"]
	var cw_exit_mid_min_y := INF
	for p in cw_exit_r.pts:
		cw_exit_mid_min_y = minf(cw_exit_mid_min_y, p.y)
	t.assert_lt(cw_exit_mid_min_y, 12.0, "tangential CW EXIT_PIT exits via south doorway heading north into GATE")

	# 12. Wave 15 regressions: rigid-wall bias on 0.25-in-margin narrow spans (while keeping 0.05-in fallback dead-centered),
	#     0.45 in wall buffer for forced-contact single_plush nudges (preserving 0.25 in for guide_4pack and sensed_recovery),
	#     and gentler 18.0 in straightaway lane-change ramp in classical/RL vs responsive 12.0 in ramp in sensed_recovery.
	var narrow_high_obs := [{"id": "obs_nh", "kind": "plush_single", "cx_in": 55.7, "cy_in": 34.0, "yaw_rad": 0.0, "length_in": 5.0, "width_in": 4.2}]
	var sp_nh := mc_clean._build_spans("high", narrow_high_obs, 80.0, 44.0, 10.0)
	t.assert_eq(sp_nh.size(), 1, "narrow 0.25-in-margin high span builds 1 span")
	# Free center interval at 0.25 in margin is [36.1+5.25, 47.0-5.25] = [41.35, 41.75] (span 0.40); wall_pad=0.65 -> 41.35 (0.65 in off north wall)
	t.assert_near(float(sp_nh[0]["y"]), 41.35, 1e-4, "0.25-in-margin narrow span biases 0.65 in off north wall (41.35) without encroaching on plush")

	var tight_fb_obs := [{"id": "obs_tfb", "kind": "plush_single", "cx_in": 54.0, "cy_in": 34.3, "yaw_rad": 0.0, "length_in": 5.0, "width_in": 4.2}]
	var sp_tfb := mc_clean._build_spans("high", tight_fb_obs, 80.0, 44.0, 10.0)
	t.assert_eq(sp_tfb.size(), 1, "0.05-in fallback high span builds 1 span")
	# At 0.05 in fallback: [36.4+5.05, 47.0-5.05] = [41.45, 41.95] -> dead-centered at 41.70 (never squeezed to 41.45)
	t.assert_near(float(sp_tfb[0]["y"]), 41.70, 1e-4, "0.05-in fallback interval stays dead-centered at 41.70 (never squeezed against plush)")

	var forced_single := [{"id": "obs_fs", "kind": "plush_single", "cx_in": 69.5, "cy_in": 11.5, "yaw_rad": 0.0, "length_in": 5.0, "width_in": 4.2}]
	var sp_fs_cls := mc_clean._build_spans("low", forced_single, 44.0, 80.0, 10.0)
	t.assert_near(float(sp_fs_cls[0]["y"]), 17.65, 1e-4, "forced-contact single_plush in CCW classical keeps 0.85 in gray-wall buffer (17.65 in)")

	var forced_guide := [{"id": "obs_fg", "kind": "plush_guide", "cx_in": 69.5, "cy_in": 12.1, "yaw_rad": 0.0, "length_in": 8.55, "width_in": 8.2}]
	var sp_fg_cls := mc_clean._build_spans("low", forced_guide, 44.0, 80.0, 10.0)
	t.assert_near(float(sp_fg_cls[0]["y"]), 18.25, 1e-4, "forced-contact guide_4pack preserves 0.25 in least-contact lane (18.25 in)")

	var mc_sensed_w15 := MissionController.new()
	mc_sensed_w15.reset(w_single, cfg, l_single, {
		"controller_mode": "sensed_recovery",
		"contact_aware_lanes": true,
		"pit_align_entry": true,
		"catalog": catalog,
	})
	var sp_fs_sensed := mc_sensed_w15._build_spans("low", forced_single, 44.0, 80.0, 10.0)
	t.assert_near(float(sp_fs_sensed[0]["y"]), 18.25, 1e-4, "sensed_recovery preserves 0.25 in least-contact lane for uncertain ToF clusters")

	# 13. Wave 18 regressions: enforced-lane hairpin-aligned straightaway entry/exit (zero illegal x=44..80 edge crossings),
	#     repeat-stall yaw alternation + deeper reverse, and repeat-stall tight east-hairpin escape radius (5.5 in).
	var w_enf_109 := RulesetWorld.build(catalog, "world-ccw-line-sq-enf-align", "cad_1x1", 1.0, 109, "single_plush")
	var l_enf_109 := ArenaLayoutModel.from_world(w_enf_109)
	var mc_enf_109 := MissionController.new()
	mc_enf_109.reset(w_enf_109, cfg, l_enf_109, {
		"controller_mode": "classical",
		"contact_aware_lanes": true,
		"pit_align_entry": true,
		"catalog": catalog,
	})
	var enf_lap_r: MissionController.RoutePath = mc_enf_109._routes["LAP"]
	var enf_entry_y := INF
	for p in enf_lap_r.pts:
		if absf(p.x - 44.0) < 0.35 and p.y < 24.0:
			enf_entry_y = minf(enf_entry_y, p.y)
	t.assert_lt(enf_entry_y, 10.5, "enforced seed=109 enters low straightaway already south of y=11.98 white band (y=%.2f)" % enf_entry_y)

	var pinned_east_box := [{"id": "p_east", "kind": "plush_guide", "cx_in": 90.7, "cy_in": 11.9, "yaw_rad": 0.0, "length_in": 8.55, "width_in": 8.2}]
	t.assert_near(
		MissionController._choose_arc_radius(Vector2(80.0, 24.0), true, pinned_east_box, 10.0, false),
		6.75,
		1e-6,
		"normal east hairpin keeps 6.75 in divider-safe radius when allow_tight_east=false"
	)
	t.assert_near(
		MissionController._choose_arc_radius(Vector2(80.0, 24.0), true, pinned_east_box, 10.0, true),
		5.5,
		1e-6,
		"repeat-stall east hairpin unlocks 5.5 in tight inner radius around east-wall-pinned 4-pack box"
	)

	var mc_rep := MissionController.new()
	mc_rep.reset(w_single, cfg, l_single, {
		"controller_mode": "classical",
		"contact_aware_lanes": true,
		"pit_align_entry": true,
		"catalog": catalog,
	})
	mc_rep._phase = "LAP"
	mc_rep._stall_spot = Vector2(80.0, 18.0)
	mc_rep._stall_spot_count = 1
	mc_rep._last_recovery_w_sign = 1.0
	mc_rep._stall_anchor_pos = Vector2(80.0, 18.0)
	mc_rep._stall_anchor_heading = 0.0
	mc_rep._stall_anchor_t = 0.0
	mc_rep._t = 5.0
	mc_rep._update_stall_watchdog({"plush_obstacles_live": pinned_east_box}, Vector3(80.0, 18.0, 0.0), {"v_cmd": 0.5, "w_cmd": 0.0}, 0.01)
	t.assert_eq(mc_rep._stall_spot_count, 2, "repeat stall at same spot increments _stall_spot_count to 2")
	t.assert_near(mc_rep._recovery_v, -0.50, 1e-4, "repeat stall deepens reverse command to -0.50")
	t.assert_lt(mc_rep._recovery_w, -0.5, "repeat stall alternates _recovery_w sign opposite to _last_recovery_w_sign")

	# 14. Wave 28 regression: spin-orbit limit cycle (1.4 in donut > STALL_MIN_PROGRESS_IN=1.25) caught by SPIN_STALL_MIN_PROGRESS_IN=2.5
	t.assert_true(
		MissionController.SPIN_STALL_MIN_PROGRESS_IN >= 2.0,
		"Wave 28: SPIN_STALL_MIN_PROGRESS_IN >= 2.0 in catches tight pure-pursuit spin-orbit limit cycles"
	)
	var mc_donut := MissionController.new()
	mc_donut.reset(w_single, cfg, l_single, {
		"controller_mode": "sensed_recovery",
		"contact_aware_lanes": true,
		"pit_align_entry": true,
		"catalog": catalog,
	})
	mc_donut._phase = "LAP"
	mc_donut._trans_stall_anchor_pos = Vector2(56.0, 14.0)
	mc_donut._trans_stall_t = 0.0
	mc_donut._stall_anchor_pos = Vector2(56.0, 14.0)
	mc_donut._stall_anchor_heading = 0.0
	mc_donut._stall_anchor_t = 0.0
	for k in range(50):
		var tk := float(k + 1) * 0.1
		var ang := tk * 4.5
		mc_donut._t = tk
		var orbit_pose := Vector3(56.0 + 0.7 * cos(ang), 14.0 + 0.7 * sin(ang), SensorSuite.wrap_angle(ang + PI * 0.5))
		mc_donut._update_stall_watchdog({"plush_obstacles_live": []}, orbit_pose, {"v_cmd": 0.19, "w_cmd": -0.83}, 0.1)
		if mc_donut._stall_recoveries > 0:
			break
	t.assert_eq(mc_donut._stall_recoveries, 1, "Wave 28: 1.4 in spin-orbit limit cycle triggers spin_stalled recovery within 5 s")

	# 15. Wave 52: Physically calibrated VehicleMap ray-depth center estimation & 9-ray ±10 deg gap closure
	var rays9 := SensorSuite.get_tof_rays("tof_9ray_wide_plus_cam")
	var has_10deg := false
	for r9 in rays9:
		if absf(absf(float((r9 as Dictionary).get("angle_rad", 0.0))) - deg_to_rad(10.0)) < 0.01:
			has_10deg = true
			break
	t.assert_true(has_10deg, "Wave 52: tof_9ray_wide_plus_cam includes ±10 deg rays closing the forward blind wedge")
	var vm_est := SensorSuite.VehicleMap.new(2, 4.5, 5.0, 4.2, SensorSuite.CENTRE_Y_IN, true)
	# Eastbound hits on west front face of a car centered at (60.0, 12.0) -> face at x=57.5
	vm_est.add([
		{"is_vehicle": true, "dropped": false, "origin_world_in": Vector2(45.0, 12.0), "world_xy": Vector2(57.5, 11.2)},
		{"is_vehicle": true, "dropped": false, "origin_world_in": Vector2(45.0, 12.0), "world_xy": Vector2(57.5, 12.8)},
	], Vector3(45.0, 12.0, 0.0))
	var evs := vm_est.vehicles()
	t.assert_eq(evs.size(), 1, "Wave 52: estimate_center VehicleMap creates 1 cluster after 2 front-face hits")
	t.assert_near(float(evs[0]["cx_in"]), 60.0, 0.25, "Wave 52: eastbound front-face hits back-project +2.5 in to true car center x=60.0")
	t.assert_near(float(evs[0]["cy_in"]), 12.0, 0.25, "Wave 52: lateral bounding-box midpoint centers y=12.0")
	# Once opposite face is also observed (span_x = 5.0), hidden-depth offset smoothly converges to 0
	vm_est.add([
		{"is_vehicle": true, "dropped": false, "origin_world_in": Vector2(72.0, 12.0), "world_xy": Vector2(62.5, 12.0)},
	], Vector3(72.0, 12.0, PI))
	var evs2 := vm_est.vehicles()
	t.assert_near(float(evs2[0]["cx_in"]), 60.0, 0.25, "Wave 52: seeing both faces converges bounding-box center to x=60.0")
	var cfg_r85 := RobotConfig.default_config(catalog)
	cfg_r85.apply_patch({"chassis_id": "round_8_5in", "mechanism_id": "compliant_roller_scoop", "track_mm": 202.0})
	var mc_r85_s := MissionController.new()
	mc_r85_s.reset(w_single, cfg_r85, l_single, {"controller_mode": "sensed_recovery", "contact_aware_lanes": true, "pit_align_entry": true, "catalog": catalog})
	t.assert_true(mc_r85_s._sensed_precision_mode and mc_r85_s._vmap.estimate_center, "Wave 52: compact 8.5 in enables precision VehicleMap center estimation")
	t.assert_false(mc_donut._sensed_precision_mode, "Wave 52: 10 in square preserves legacy VehicleMap behavior for zero regressions")

	# 16. Wave 57: Adaptive CW ENTER merge on blocked west-end high straight (seed 103) + wall-safe fallback + settled pit intake
	var w_cw103 := RulesetWorld.build(catalog, "world-cw-line-sq-adv-align", "cad_1x1", 1.0, 103, "single_plush")
	var l_cw103 := ArenaLayoutModel.from_world(w_cw103)
	var mc_cw103 := MissionController.new()
	mc_cw103.reset(w_cw103, cfg_r85, l_cw103, {"controller_mode": "classical", "contact_aware_lanes": true, "pit_align_entry": true, "catalog": catalog})
	t.assert_gt(mc_cw103._cw_merge_y, 35.0, "Wave 57: CW seed 103 shifts tangential ENTER merge above west-end high obstacle (got %.2f)" % mc_cw103._cw_merge_y)
	var w_cw104 := RulesetWorld.build(catalog, "world-cw-line-sq-adv-align", "cad_1x1", 1.0, 104, "single_plush")
	var l_cw104 := ArenaLayoutModel.from_world(w_cw104)
	var mc_cw104 := MissionController.new()
	mc_cw104.reset(w_cw104, cfg_r85, l_cw104, {"controller_mode": "classical", "contact_aware_lanes": true, "pit_align_entry": true, "catalog": catalog})
	t.assert_near(mc_cw104._cw_merge_y, 31.5, 0.05, "Wave 57: CW seed 104 with clear west entry preserves default y=31.5 merge")
	# Zero-oracle CW sensed_recovery replans ENTER when west-end obstacle enters VehicleMap
	var mc_cw103_s := MissionController.new()
	mc_cw103_s.reset(w_cw103, cfg_r85, l_cw103, {"controller_mode": "sensed_recovery", "contact_aware_lanes": true, "pit_align_entry": true, "catalog": catalog})
	t.assert_near(mc_cw103_s._cw_merge_y, 31.5, 0.05, "Wave 57: zero-oracle CW sensed_recovery starts with default y=31.5 before sensing")
	mc_cw103_s._phase = "ENTER"
	mc_cw103_s._set_route_for_phase("ENTER")
	mc_cw103_s._vmap.add([
		{"is_vehicle": true, "dropped": false, "origin_world_in": Vector2(31.0, 39.25), "world_xy": Vector2(44.5, 31.5)},
		{"is_vehicle": true, "dropped": false, "origin_world_in": Vector2(31.0, 39.25), "world_xy": Vector2(44.5, 32.3)},
	], Vector3(31.0, 39.25, -0.3))
	mc_cw103_s._t = 2.0
	mc_cw103_s._maybe_replan_sensed_cw_enter(Vector3(31.0, 39.25, -0.3))
	t.assert_gt(mc_cw103_s._cw_merge_y, 35.0, "Wave 57: zero-oracle CW sensed_recovery replans ENTER merge above sensed west-end obstacle")
	# Compact round tight-fallback wall protection stays >= 0.16 in off rigid center divider (y <= 19.09)
	var tight_yaw_obs := [{"id": "tight_yaw", "side": "low", "cx_in": 76.5, "cy_in": 11.75, "length_in": 5.0, "width_in": 4.2, "yaw_rad": deg_to_rad(45.0)}]
	var mc_tf := MissionController.new()
	mc_tf.reset(w_single, cfg_r85, l_single, {"controller_mode": "classical", "contact_aware_lanes": true, "pit_align_entry": true, "catalog": catalog})
	var tf_spans := mc_tf._build_spans("low", tight_yaw_obs, 44.0, 80.0, 8.5)
	t.assert_eq(tf_spans.size(), 1, "Wave 57: tight rotated obstacle produces 1 valid span")
	t.assert_lt(float(tf_spans[0]["y"]), 19.12, "Wave 57: compact round tight fallback keeps >= 0.13 in off rigid divider y=23.5 (got %.2f)" % float(tf_spans[0]["y"]))

	# 17. Wave 62: VehicleMap split-cluster merge, noise-outlier extent trim & zero-oracle S-curve lead
	var vm_w62 := SensorSuite.VehicleMap.new(2, 4.25, 5.0, 4.2, SensorSuite.CENTRE_Y_IN, true)
	# Opposite-corner hits on a single 5.0 x 4.2 in obstacle centered at (53.5, 31.6) start > 4.25 in apart
	vm_w62.add([
		{"is_vehicle": true, "dropped": false, "origin_world_in": Vector2(68.0, 30.0), "world_xy": Vector2(56.0, 29.5)},
		{"is_vehicle": true, "dropped": false, "origin_world_in": Vector2(68.0, 30.0), "world_xy": Vector2(56.0, 30.8)},
		{"is_vehicle": true, "dropped": false, "origin_world_in": Vector2(40.0, 34.0), "world_xy": Vector2(51.0, 33.7)},
		{"is_vehicle": true, "dropped": false, "origin_world_in": Vector2(40.0, 34.0), "world_xy": Vector2(51.0, 32.4)},
	], Vector3(68.0, 30.0, PI))
	var w62_vehs := vm_w62.vehicles()
	t.assert_eq(w62_vehs.size(), 1, "Wave 62: overlapping split clusters on one 5.0x4.2 car merge into 1 cluster")
	t.assert_near(float(w62_vehs[0]["cx_in"]), 53.5, 0.35, "Wave 62: merged cluster center x stays at 53.5")
	t.assert_near(float(w62_vehs[0]["cy_in"]), 31.6, 0.35, "Wave 62: merged cluster center y stays at 31.6")
	# Distinct cars >= 8 in apart stay separate
	vm_w62.add([
		{"is_vehicle": true, "dropped": false, "origin_world_in": Vector2(55.0, 38.0), "world_xy": Vector2(64.4, 38.9)},
		{"is_vehicle": true, "dropped": false, "origin_world_in": Vector2(55.0, 38.0), "world_xy": Vector2(64.4, 39.5)},
	], Vector3(55.0, 38.0, 0.0))
	t.assert_eq(vm_w62.vehicles().size(), 2, "Wave 62: distinct obstacles >= 8 in apart remain separate clusters")
	# Noisy -3sigma outlier inflating raw span_x > guide + 0.30 is trimmed cleanly
	var vm_noisy := SensorSuite.VehicleMap.new(2, 4.25, 5.0, 4.2, SensorSuite.CENTRE_Y_IN, true)
	var noisy_hits: Array = []
	for k_n in range(18):
		noisy_hits.append({"is_vehicle": true, "dropped": false, "origin_world_in": Vector2(50.0, 5.2), "world_xy": Vector2(64.4 + 0.25 * float(k_n % 5), 4.0 + 0.5 * float(k_n % 5))})
	noisy_hits.append({"is_vehicle": true, "dropped": false, "origin_world_in": Vector2(50.0, 5.2), "world_xy": Vector2(69.4, 5.2)})
	noisy_hits.append({"is_vehicle": true, "dropped": false, "origin_world_in": Vector2(50.0, 5.2), "world_xy": Vector2(62.2, 5.2)}) # extreme -2.2 in noise outlier
	vm_noisy.add(noisy_hits, Vector3(50.0, 5.2, 0.0))
	var nv := vm_noisy.vehicles()
	t.assert_eq(nv.size(), 1, "Wave 62: noisy cluster produces 1 obstacle")
	t.assert_gt(float(nv[0]["cx_in"]), 66.3, "Wave 62: 5%% outlier trim prevents -2.2 in ToF spike from dragging est_x west (got %.2f)" % float(nv[0]["cx_in"]))
	# Zero-oracle compact S-curve lead shifts midpoint slightly earlier vs classical (lead=0)
	var sc_spans := [
		{"x_near": 48.0, "x_far": 62.0, "y": 17.2},
		{"x_near": 61.8, "x_far": 75.8, "y": 7.1},
	]
	var pts_cls := MissionController._profile_straight(44.0, 80.0, 16.5, sc_spans, 16.5, 18.0, 2.0, true, true, 0.0)
	var pts_snd := MissionController._profile_straight(44.0, 80.0, 16.5, sc_spans, 16.5, 12.0, 2.0, true, true, 0.14)
	var y_cls_mid := 0.0
	var y_snd_mid := 0.0
	for p in pts_cls:
		if absf(p.x - 61.9) < 0.25:
			y_cls_mid = p.y
			break
	for p in pts_snd:
		if absf(p.x - 61.9) < 0.25:
			y_snd_mid = p.y
			break
	t.assert_lt(y_snd_mid, y_cls_mid - 0.15, "Wave 62: sensed S-curve lead=0.14 shifts dive slightly earlier (snd=%.2f < cls=%.2f)" % [y_snd_mid, y_cls_mid])

	# 18. Wave 67: Compact-round hairpin divider-tip clearance (min_ry_base = 5.38 in closes adv-yaw RL 10/10 wc=0)
	var w_yaw101 := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-yaw", "cad_1x1", 1.0, 101, "single_plush")
	var l_yaw101 := ArenaLayoutModel.from_world(w_yaw101)
	var mc_yaw_rl := MissionController.new()
	mc_yaw_rl.reset(w_yaw101, cfg_r85, l_yaw101, {"controller_mode": "rl_compact_8_5_policy", "contact_aware_lanes": true, "pit_align_entry": true, "catalog": catalog})
	var yaw_lap: MissionController.RoutePath = mc_yaw_rl._routes.get("LAP", null)
	t.assert_not_null(yaw_lap, "Wave 67: adv-yaw LAP route built for compact 8.5 in")
	if yaw_lap != null:
		var tip_pts_checked := 0
		var min_tip_dy := INF
		for i_pt in range(1, yaw_lap.pts.size()):
			var pt := yaw_lap.pts[i_pt]
			var prev_pt := yaw_lap.pts[i_pt - 1]
			var is_west_arc_tip := absf(pt.x - 44.0) < 0.05 and prev_pt.x < 43.95
			var is_east_arc_tip := absf(pt.x - 80.0) < 0.05 and prev_pt.x > 80.05
			if is_west_arc_tip or is_east_arc_tip:
				tip_pts_checked += 1
				min_tip_dy = minf(min_tip_dy, absf(pt.y - 24.0))
		t.assert_gt(tip_pts_checked, 0, "Wave 67: adv-yaw LAP route contains hairpin divider-tip arc endpoints at x=44/80")
		t.assert_gt(min_tip_dy, 5.35, "Wave 67: compact-round LAP hairpin tips keep > 5.35 in vertical clearance at x=44/80 (got %.2f)" % min_tip_dy)
	var mc_cw_tip := MissionController.new()
	mc_cw_tip.reset(w_cw104, cfg_r85, l_cw104, {"controller_mode": "rl_compact_8_5_policy", "contact_aware_lanes": true, "pit_align_entry": true, "catalog": catalog})
	var cw_lap: MissionController.RoutePath = mc_cw_tip._routes.get("LAP", null)
	t.assert_not_null(cw_lap, "Wave 67: CW LAP route built for compact 8.5 in")
	if cw_lap != null:
		var cw_tip_checked := 0
		var min_cw_tip_dy := INF
		for i_pt in range(1, cw_lap.pts.size()):
			var pt := cw_lap.pts[i_pt]
			var prev_pt := cw_lap.pts[i_pt - 1]
			var is_west_arc_tip := absf(pt.x - 44.0) < 0.05 and prev_pt.x < 43.95
			var is_east_arc_tip := absf(pt.x - 80.0) < 0.05 and prev_pt.x > 80.05
			if is_west_arc_tip or is_east_arc_tip:
				cw_tip_checked += 1
				min_cw_tip_dy = minf(min_cw_tip_dy, absf(pt.y - 24.0))
		t.assert_gt(cw_tip_checked, 0, "Wave 67: CW LAP route contains hairpin divider-tip arc endpoints at x=44/80")
		t.assert_gt(min_cw_tip_dy, 5.35, "Wave 67: compact-round CW LAP hairpin tips keep > 5.35 in vertical clearance at x=44/80 (got %.2f)" % min_cw_tip_dy)

	# 19. Wave 68: Live & per-run minimum geometric wall/vehicle clearance margin tracking
	var mc_clr := MissionController.new()
	mc_clr.reset(w_single, cfg_r85, l_single, {"controller_mode": "manual_teleop", "contact_aware_lanes": true, "pit_align_entry": true, "catalog": catalog})
	var cm_init: Dictionary = mc_clr.get_clearance_margins()
	t.assert_near(float(cm_init.get("min_wall_in", 0.0)), -1.0, 1e-4, "Wave 68: min_wall_in starts unset (-1.0) before driving")
	# Place round 8.5 in robot (r=4.25 in) at (60.0, 18.25) -> 1.00 in below center divider y=23.5
	var out_clr1 := mc_clr.step({"phase_override": "LAP", "pose_in": Vector3(60.0, 18.25, 0.0), "manual_v": 0.0, "manual_w": 0.0}, 0.05)
	var cm1: Dictionary = out_clr1.get("clearance_margins", {})
	t.assert_near(float(cm1.get("cur_wall_in", -1.0)), 1.00, 0.08, "Wave 68: round 8.5 in at y=18.25 measures ~1.00 in wall clearance to divider y=23.5 (got %.2f)" % float(cm1.get("cur_wall_in", -1.0)))
	t.assert_near(float(cm1.get("min_wall_in", -1.0)), float(cm1.get("cur_wall_in", -2.0)), 0.01, "Wave 68: min_wall_in records active LAP clearance")
	t.assert_eq((cm1.get("wall_bracket", []) as Array).size(), 2, "Wave 68: wall_bracket exposes 2 world anchor points")
	# Move closer (0.40 in off divider -> y=18.85), then move away (y=12.0) -> min_wall_in monotonically stays ~0.40 in
	var out_clr2 := mc_clr.step({"pose_in": Vector3(60.0, 18.85, 0.0), "manual_v": 0.0, "manual_w": 0.0}, 0.05)
	var cm2: Dictionary = out_clr2.get("clearance_margins", {})
	t.assert_near(float(cm2.get("cur_wall_in", -1.0)), 0.40, 0.08, "Wave 68: closer pass at y=18.85 reports ~0.40 in wall clearance")
	var out_clr3 := mc_clr.step({"pose_in": Vector3(60.0, 12.0, 0.0), "manual_v": 0.0, "manual_w": 0.0}, 0.05)
	var cm3: Dictionary = out_clr3.get("clearance_margins", {})
	t.assert_gt(float(cm3.get("cur_wall_in", 0.0)), 5.0, "Wave 68: moving back to lane center increases cur_wall_in > 5.0 in")
	t.assert_near(float(cm3.get("min_wall_in", -1.0)), float(cm2.get("min_wall_in", -2.0)), 0.01, "Wave 68: per-run min_wall_in monotonically preserves tightest pass")
	t.assert_eq(str(cm3.get("min_wall_phase", "")), "LAP", "Wave 68: min_wall_phase records LAP")
	t.assert_true(float(cm3.get("min_veh_in", -1.0)) >= 0.0, "Wave 68: min_veh_in tracks positive or zero clearance to plush obstacles")

	# 20. Wave 72: Polygon-centered S-curve alignment for rotated staggered obstacles
	var w_yaw109 := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-yaw", "cad_1x1", 1.0, 109, "single_plush")
	var l_yaw109 := ArenaLayoutModel.from_world(w_yaw109)
	var mc_yaw109 := MissionController.new()
	mc_yaw109.reset(w_yaw109, cfg_r85, l_yaw109, {"controller_mode": "rl_compact_8_5_policy", "contact_aware_lanes": true, "pit_align_entry": true, "catalog": catalog})
	var yaw109_lows: Array = []
	for o in l_yaw109.get_plush_obstacles():
		if float(o.get("cy_in", 0.0)) < 24.0:
			yaw109_lows.append(o)
	var yaw109_spans := mc_yaw109._build_spans("low", yaw109_lows, 44.0, 80.0, 8.5)
	t.assert_eq(yaw109_spans.size(), 2, "Wave 72: adv-yaw seed 109 builds 2 staggered low spans")
	if yaw109_spans.size() == 2:
		t.assert_eq((yaw109_spans[0].get("poly", PackedVector2Array()) as PackedVector2Array).size(), 4, "Wave 72: _build_spans attaches 4-corner polygon to span 0")
		var yaw109_spans_aabb: Array = []
		for sp in yaw109_spans:
			var d_aabb: Dictionary = (sp as Dictionary).duplicate()
			d_aabb.erase("poly")
			yaw109_spans_aabb.append(d_aabb)
		var pts_poly := MissionController._profile_straight(44.0, 80.0, 11.98, yaw109_spans, 11.98, 8.0, 2.0, true, true, 0.0)
		var pts_aabb := MissionController._profile_straight(44.0, 80.0, 11.98, yaw109_spans_aabb, 11.98, 8.0, 2.0, true, true, 0.0)
		var min_c_poly := INF
		var min_c_aabb := INF
		for p in pts_poly:
			if p.x >= 57.0 and p.x <= 65.0:
				for o in yaw109_lows:
					min_c_poly = minf(min_c_poly, SensorSuite.circle_polygon_distance(p.x, p.y, 4.25, SensorSuite.obstacle_to_polygon(o)))
		for p in pts_aabb:
			if p.x >= 57.0 and p.x <= 65.0:
				for o in yaw109_lows:
					min_c_aabb = minf(min_c_aabb, SensorSuite.circle_polygon_distance(p.x, p.y, 4.25, SensorSuite.obstacle_to_polygon(o)))
		t.assert_gt(min_c_poly, min_c_aabb + 0.15, "Wave 72: polygon-centered S-curve improves rotated staggered min clearance (poly=%.3f > aabb=%.3f)" % [min_c_poly, min_c_aabb])
		t.assert_gt(min_c_poly, -0.02, "Wave 72: adv-yaw seed 109 S-curve eliminates AABB penetration (got %.3f in)" % min_c_poly)
	# Symmetric zero-yaw staggered obstacles stay centered at the symmetry point and never lose clearance
	var sym_obs: Array = [
		{"id": "sym_a", "cx_in": 55.0, "cy_in": 17.5, "yaw_rad": 0.0, "length_in": 5.0, "width_in": 4.2},
		{"id": "sym_b", "cx_in": 66.0, "cy_in": 7.0, "yaw_rad": 0.0, "length_in": 5.0, "width_in": 4.2},
	]
	var sym_spans := mc_yaw109._build_spans("low", sym_obs, 44.0, 80.0, 8.5)
	if sym_spans.size() == 2:
		var sym_aabb: Array = []
		for sp in sym_spans:
			var da: Dictionary = (sp as Dictionary).duplicate()
			da.erase("poly")
			sym_aabb.append(da)
		var p_sym_new := MissionController._profile_straight(44.0, 80.0, 11.98, sym_spans, 11.98, 8.0, 2.0, true, true, 0.0)
		var p_sym_old := MissionController._profile_straight(44.0, 80.0, 11.98, sym_aabb, 11.98, 8.0, 2.0, true, true, 0.0)
		var min_sym_new := INF
		var min_sym_old := INF
		var y_at_mid := 0.0
		for p in p_sym_new:
			if p.x >= 56.0 and p.x <= 65.0:
				for o in sym_obs:
					min_sym_new = minf(min_sym_new, SensorSuite.circle_polygon_distance(p.x, p.y, 4.25, SensorSuite.obstacle_to_polygon(o)))
			if absf(p.x - 60.5) < 0.26:
				y_at_mid = p.y
		for p in p_sym_old:
			if p.x >= 56.0 and p.x <= 65.0:
				for o in sym_obs:
					min_sym_old = minf(min_sym_old, SensorSuite.circle_polygon_distance(p.x, p.y, 4.25, SensorSuite.obstacle_to_polygon(o)))
		t.assert_true(min_sym_new >= min_sym_old - 1e-4, "Wave 72: polygon S-curve never degrades clearance on zero-yaw pairs (new=%.3f >= old=%.3f)" % [min_sym_new, min_sym_old])
		t.assert_near(y_at_mid, 12.25, 0.35, "Wave 72: symmetric zero-yaw S-curve passes cleanly through symmetry midpoint (y=%.2f)" % y_at_mid)

	# 21. Wave 77: Noisy front-face VehicleMap quantile debiasing, overlap fragment merge & compact-round post-nudge gap recovery
	# 21a. Noisy Gaussian front-face ToF cloud around x_front=64.41 (true cx=66.91, L=5.0, W=4.2)
	var vm_w77_noisy := SensorSuite.VehicleMap.new(2, 4.25, 5.0, 4.2, SensorSuite.CENTRE_Y_IN, true)
	var front_noisy_hits: Array[Dictionary] = []
	var offsets_x: Array[float] = [-0.95, -0.78, -0.62, -0.50, -0.40, -0.32, -0.24, -0.18, -0.12, -0.06, 0.0, 0.04, 0.10, 0.18, 0.28, 0.38, 0.50, 0.65, 0.82, 1.02]
	for oi in range(offsets_x.size()):
		var hy := 3.1 + float(oi) * (4.6 / float(offsets_x.size() - 1))  # spans 4.6 > 4.2 + 0.30 (noisy Y spread)
		front_noisy_hits.append({
			"is_vehicle": true,
			"dropped": false,
			"world_xy": Vector2(64.41 + offsets_x[oi], hy),
			"origin_world_in": Vector2(48.0, 5.4),
		})
	vm_w77_noisy.add(front_noisy_hits, Vector3(48.0, 5.4, 0.0))
	var v77_noisy := vm_w77_noisy.vehicles()
	t.assert_eq(v77_noisy.size(), 1, "Wave 77: noisy front-face cloud produces 1 cluster")
	if v77_noisy.size() == 1:
		t.assert_near(float(v77_noisy[0]["cx_in"]), 66.91, 0.20, "Wave 77: median front-face debias recovers true cx~66.91 within 0.20 in (got %.2f)" % float(v77_noisy[0]["cx_in"]))

	# 21b. Clean zero-noise front-face hits remain exact (bounds_stretched == false)
	var vm_w77_clean := SensorSuite.VehicleMap.new(2, 4.25, 5.0, 4.2, SensorSuite.CENTRE_Y_IN, true)
	var clean_hits: Array[Dictionary] = []
	for ci_h in range(20):
		clean_hits.append({
			"is_vehicle": true,
			"dropped": false,
			"world_xy": Vector2(64.41, 3.3 + float(ci_h) * 0.20),
			"origin_world_in": Vector2(48.0, 5.2),
		})
	vm_w77_clean.add(clean_hits, Vector3(48.0, 5.2, 0.0))
	var v77_clean := vm_w77_clean.vehicles()
	t.assert_eq(v77_clean.size(), 1, "Wave 77: clean zero-noise front-face hits produce 1 cluster")
	if v77_clean.size() == 1:
		t.assert_near(float(v77_clean[0]["cx_in"]), 66.91, 0.08, "Wave 77: clean zero-noise center estimate remains exact (got %.2f)" % float(v77_clean[0]["cx_in"]))

	# 21c. Same-side overlapping corner-split fragment merges into parent, while distinct quadrant obstacles stay separate
	var vm_w77_merge := SensorSuite.VehicleMap.new(2, 4.25, 5.0, 4.2, SensorSuite.CENTRE_Y_IN, true)
	vm_w77_merge.clusters = [
		{"cx": 53.5, "cy": 31.6, "sx": 535.0, "sy": 316.0, "count": 10, "clear_hits": 0, "dir_sx": -8.0, "dir_sy": 0.0, "min_x": 51.0, "max_x": 56.0, "min_y": 29.5, "max_y": 33.7, "points": [Vector2(53.5, 31.6)]},
		{"cx": 57.3, "cy": 33.7, "sx": 114.6, "sy": 67.4, "count": 2, "clear_hits": 0, "dir_sx": -1.8, "dir_sy": 0.0, "min_x": 57.0, "max_x": 57.6, "min_y": 33.5, "max_y": 33.9, "points": [Vector2(57.3, 33.7)]},
		{"cx": 66.9, "cy": 39.0, "sx": 669.0, "sy": 390.0, "count": 10, "clear_hits": 0, "dir_sx": -8.0, "dir_sy": 0.0, "min_x": 64.4, "max_x": 69.4, "min_y": 36.9, "max_y": 41.1, "points": [Vector2(66.9, 39.0)]},
	]
	vm_w77_merge._merge_overlapping_clusters()
	t.assert_eq(vm_w77_merge.clusters.size(), 2, "Wave 77: overlapping corner-split fragment merges while distinct quadrant obstacles remain separate")

	# 21d. Post-nudge narrow corridor (8.596 in gap above, 7.75 in blocked below, matching rotated seed=101 Lap 2)
	var mc_w77_cls := MissionController.new()
	mc_w77_cls.reset(w_yaw101, cfg_r85, l_yaw101, {"controller_mode": "classical", "contact_aware_lanes": true, "pit_align_entry": true, "catalog": catalog})
	# Obstacle covering y=[8.754, 14.904] in low band [1.0, 23.5] -> gap_lo = 7.754 (blocked), gap_hi = 8.596 in (passable for 8.50 in round deck)
	var post_nudge_obs: Array = [{"id": "pn_east", "cx_in": 68.0, "cy_in": 11.829, "yaw_rad": 0.0, "length_in": 5.0, "width_in": 6.15, "side": "low"}]
	var pn_spans := mc_w77_cls._build_spans("low", post_nudge_obs, 44.0, 80.0, 8.5)
	t.assert_eq(pn_spans.size(), 1, "Wave 77: post-nudge obstacle builds 1 span")
	if pn_spans.size() == 1:
		var pn_y := float(pn_spans[0]["y"])
		# Robot r=4.25: must clear plush y_max=14.904 (pn_y >= 19.159) AND divider y=23.5 (pn_y <= 19.175)
		t.assert_gt(pn_y, 19.155, "Wave 77: post-nudge compact-round lane clears plush (y=%.3f > 19.155 instead of lc_margin 18.80)" % pn_y)
		t.assert_lt(pn_y, 19.180, "Wave 77: post-nudge compact-round lane keeps >= 0.07 in divider clearance (y=%.3f < 19.180)" % pn_y)
	# Under sensed_recovery, ultra-tight 0.075 in wall margin is NOT used (preserves wider noisy EKF wall safety)
	var mc_w77_snd := MissionController.new()
	mc_w77_snd.reset(w_yaw101, cfg_r85, l_yaw101, {"controller_mode": "sensed_recovery", "contact_aware_lanes": true, "pit_align_entry": true, "catalog": catalog})
	var pn_spans_snd := mc_w77_snd._build_spans("low", post_nudge_obs, 44.0, 80.0, 8.5)
	if pn_spans_snd.size() == 1:
		t.assert_lt(float(pn_spans_snd[0]["y"]), 19.05, "Wave 77: sensed_recovery declines ultra-tight 0.075 in wall clearance on noisy EKF")

	# 22. Wave 2-5 MissionController integration: zero_oracle_audit & sensed_rl_enabled toggle
	var mc_zoa := MissionController.new()
	mc_zoa.reset(w_single, cfg, l_single, {"controller_mode": "classical", "contact_aware_lanes": true, "pit_align_entry": true, "catalog": catalog})
	var zoa_cls: Dictionary = mc_zoa.get_zero_oracle_audit()
	t.assert_false(bool(zoa_cls.get("active", true)), "Wave 2-5 integration: zero_oracle_audit inactive on classical")
	t.assert_false(bool(zoa_cls.get("sensed_rl_enabled", true)), "Wave 2-5 integration: sensed_rl_enabled == false on classical")
	t.assert_eq(str(zoa_cls.get("sensor_pipeline", "")), "oracle_pose_plus_layout", "Wave 2-5 integration: classical pipeline reported")
	mc_zoa.reset(w_single, cfg, l_single, {"controller_mode": "sensed_recovery", "contact_aware_lanes": true, "pit_align_entry": true, "catalog": catalog})
	mc_zoa.step({"pose_in": Vector3(6.5, 9.0, 0.0), "v_in_s": 0.0, "w_rad_s": 0.0, "sim_time_s": 0.1, "flag_up": true, "plush_obstacles_live": []}, 1.0 / 120.0)
	var zoa_snd: Dictionary = mc_zoa.get_zero_oracle_audit()
	t.assert_true(bool(zoa_snd.get("active", false)), "Wave 2-5 integration: zero_oracle_audit active on sensed_recovery")
	t.assert_true(bool(zoa_snd.get("controller_oracle_free", false)), "Wave 2-5 integration: sensed_recovery stays oracle-free after stepping")
	t.assert_eq(int(zoa_snd.get("oracle_reads_count", -1)), 0, "Wave 2-5 integration: sensed_recovery oracle_reads_count == 0")
	t.assert_eq(str(zoa_snd.get("sensor_pipeline", "")), "ekf_tof_cam", "Wave 2-5 integration: sensed_recovery pipeline == ekf_tof_cam")
	mc_zoa.reset(w_single, cfg, l_single, {"controller_mode": "rl_single_plush_policy", "sensed_rl_enabled": true, "contact_aware_lanes": true, "pit_align_entry": true, "catalog": catalog})
	mc_zoa.step({"pose_in": Vector3(6.5, 9.0, 0.0), "v_in_s": 0.0, "w_rad_s": 0.0, "sim_time_s": 0.1, "flag_up": true, "plush_obstacles_live": []}, 1.0 / 120.0)
	var zoa_rl: Dictionary = mc_zoa.get_zero_oracle_audit()
	t.assert_true(bool(zoa_rl.get("active", false)), "Wave 2-5 integration: zero_oracle_audit active when sensed_rl_enabled == true")
	t.assert_true(bool(zoa_rl.get("sensed_rl_enabled", false)), "Wave 2-5 integration: sensed_rl_enabled == true")
	t.assert_true(bool(zoa_rl.get("controller_oracle_free", false)), "Wave 2-5 integration: sensed RL stays oracle-free after stepping")
	t.assert_eq(str(zoa_rl.get("sensor_pipeline", "")), "sensed_rl_ekf_tof", "Wave 2-5 integration: sensed RL pipeline == sensed_rl_ekf_tof")
