extends RefCounted


func run(t: TestHarness) -> void:
	_test_sensor_suite_tof_and_vehicle_map(t)
	_test_sensor_suite_camera_and_lap_line(t)
	_test_ekf_estimator_loop_and_outlier_rejection(t)
	_test_arena_layout_model_and_atomic_save_v1(t)
	_test_mission_controller_modes_observation_scoring_and_safety(t)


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
	t.assert_eq(int(s_slow.get("finish_3_laps_pts", 0)), 100, "166.0 s <= 178.0 s still awards +100 finish")
	t.assert_eq(int(s_slow.get("total_pts", 0)), 360, "perfect 166.0 s run scores 360 pts")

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
