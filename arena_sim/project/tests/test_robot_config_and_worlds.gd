extends RefCounted


func run(t: TestHarness) -> void:
	_test_default_robot_config_and_gates(t)
	_test_preset_swaps_and_mujoco_params(t)
	_test_atomic_rejection_invalid_patches_and_dicts(t)
	_test_ruleset_worlds_all_8_and_variants(t)
	_test_robot_dynamics(t)


func _assert_all_finite_dict(t: TestHarness, d: Dictionary, prefix: String) -> void:
	for k in d.keys():
		var v: Variant = d[k]
		if v is float or v is int:
			var fv := float(v)
			t.assert_false(is_nan(fv) or is_inf(fv), "%s.%s must be finite" % [prefix, str(k)])
		elif v is Vector3:
			var vec: Vector3 = v
			t.assert_false(
				is_nan(vec.x) or is_nan(vec.y) or is_nan(vec.z) or is_inf(vec.x) or is_inf(vec.y) or is_inf(vec.z),
				"%s.%s Vector3 must be finite" % [prefix, str(k)]
			)


func _test_default_robot_config_and_gates(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	t.assert_not_null(catalog, "catalog loads")
	if catalog == null:
		return

	var cfg := RobotConfig.default_config(catalog)
	t.assert_not_null(cfg, "default_config returns RobotConfig")
	if cfg == null:
		return

	t.assert_eq(cfg.chassis_id, "square_10in", "default chassis_id")
	t.assert_eq(cfg.motor_id, "pololu_4754_70to1", "default motor_id")
	t.assert_eq(cfg.wheel_id, "80mm_rubber", "default wheel_id")
	t.assert_near(cfg.track_mm, 190.0, 1e-6, "default track_mm is 190 mm")
	t.assert_eq(cfg.mechanism_id, "fork_and_54mm_gate", "default mechanism_id")
	t.assert_eq(cfg.sensor_suite_id, "tof_5ray_plus_cam", "default sensor_suite_id")

	var gates := cfg.evaluate_gates()
	_assert_all_finite_dict(t, gates, "default_gates")

	t.assert_true(bool(gates.get("sizing_box_pass", false)), "default robot passes 10 in sizing box")
	t.assert_true(float(gates.get("overall_width_in", 99.0)) <= 10.0, "overall_width_in <= 10.0")
	t.assert_true(float(gates.get("overall_length_in", 99.0)) <= 10.0, "overall_length_in <= 10.0")
	t.assert_true(float(gates.get("overall_height_in", 99.0)) <= 10.0, "overall_height_in <= 10.0")

	var motor_gap := float(gates.get("motor_gap_mm", 99.0))
	t.assert_lt(motor_gap, 8.0, "190 mm track honestly fails 8.0 mm motor-body gap gate")
	t.assert_near(motor_gap, 7.8, 0.25, "motor_gap_mm near 7.8 mm for 190 mm track with 70 mm motors")
	t.assert_false(bool(gates.get("motor_gap_pass", true)), "motor_gap_pass is false at 190 mm track")

	var total_mass := float(gates.get("total_mass_kg", 0.0))
	t.assert_gt(total_mass, 0.8, "total_mass_kg positive realistic > 0.8 kg")
	t.assert_lt(total_mass, 4.0, "total_mass_kg realistic < 4.0 kg")

	var com: Vector3 = gates.get("com_local_m", Vector3.ZERO)
	t.assert_gt(com.y, 0.0, "CoM height above floor > 0")

	var max_speed := float(gates.get("max_wheel_speed_m_s", 0.0))
	t.assert_near(max_speed, 0.6283185, 0.005, "150 RPM on 80 mm wheel is ~0.628 m/s")
	t.assert_gt(float(gates.get("max_accel_m_s2", 0.0)), 0.0, "max_accel_m_s2 > 0")
	t.assert_gt(float(gates.get("uturn_speed_limit_m_s", 0.0)), 0.0, "uturn_speed_limit_m_s > 0")
	t.assert_lt(float(gates.get("uturn_speed_limit_m_s", 99.0)), max_speed, "U-turn limit < straight top speed")

	var widen := cfg.apply_patch({"track_mm": 205.0})
	t.assert_true(bool(widen.get("ok", false)), "widening track to 205 mm succeeds")
	var widened_gates := cfg.evaluate_gates()
	t.assert_true(bool(widened_gates.get("motor_gap_pass", false)), "205 mm track passes 8.0 mm motor-body gap")
	t.assert_gt(float(widened_gates.get("motor_gap_mm", 0.0)), 8.0, "205 mm track gap > 8.0 mm")
	t.assert_true(bool(widened_gates.get("sizing_box_pass", false)), "205 mm track still fits inside 10 in sizing box")


func _test_preset_swaps_and_mujoco_params(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return

	var base := RobotConfig.default_config(catalog)
	var base_gates := base.evaluate_gates()
	var base_mj := base.to_mujoco_params()
	_assert_all_finite_dict(t, base_mj, "base_mj")

	# Motor swaps: 50:1 (fast) vs 100:1 (torque)
	var fast_cfg := RobotConfig.default_config(catalog)
	t.assert_true(bool(fast_cfg.apply_patch({"motor_id": "high_speed_50to1"}).get("ok", false)), "swap high_speed_50to1")
	var fast_gates := fast_cfg.evaluate_gates()
	var fast_mj := fast_cfg.to_mujoco_params()

	var torque_cfg := RobotConfig.default_config(catalog)
	t.assert_true(bool(torque_cfg.apply_patch({"motor_id": "high_torque_100to1"}).get("ok", false)), "swap high_torque_100to1")
	var torque_gates := torque_cfg.evaluate_gates()
	var torque_mj := torque_cfg.to_mujoco_params()

	t.assert_gt(float(fast_gates["max_wheel_speed_m_s"]), float(base_gates["max_wheel_speed_m_s"]), "50:1 faster than 70:1")
	t.assert_lt(float(torque_gates["max_wheel_speed_m_s"]), float(base_gates["max_wheel_speed_m_s"]), "100:1 slower than 70:1")
	t.assert_gt(float(torque_mj["motor_stall_torque_nm"]), float(fast_mj["motor_stall_torque_nm"]), "100:1 higher stall torque than 50:1")
	t.assert_ne(float(fast_gates["total_mass_kg"]), float(torque_gates["total_mass_kg"]), "motor swap updates mass")

	# Wheel swaps: 60mm_high_grip vs 90mm_wide
	var w60 := RobotConfig.default_config(catalog)
	t.assert_true(bool(w60.apply_patch({"wheel_id": "60mm_high_grip"}).get("ok", false)), "swap 60mm_high_grip")
	var w60_gates := w60.evaluate_gates()
	var w60_mj := w60.to_mujoco_params()

	var w90 := RobotConfig.default_config(catalog)
	t.assert_true(bool(w90.apply_patch({"wheel_id": "90mm_wide"}).get("ok", false)), "swap 90mm_wide")
	var w90_gates := w90.evaluate_gates()
	var w90_mj := w90.to_mujoco_params()

	t.assert_lt(float(w60_gates["max_wheel_speed_m_s"]), float(base_gates["max_wheel_speed_m_s"]), "60 mm wheel slower than 80 mm")
	t.assert_gt(float(w90_gates["max_wheel_speed_m_s"]), float(base_gates["max_wheel_speed_m_s"]), "90 mm wheel faster than 80 mm")
	t.assert_near(float(w60_mj["wheel_radius_m"]), 0.030, 1e-6, "60 mm wheel radius 0.03 m")
	t.assert_near(float(w90_mj["wheel_radius_m"]), 0.045, 1e-6, "90 mm wheel radius 0.045 m")
	t.assert_gt(float(w60_mj["surface_mu"]), float(base_mj["surface_mu"]), "60mm_high_grip has higher surface_mu")

	# Mechanism swaps: compliant_roller_scoop, none_race_only
	var scoop := RobotConfig.default_config(catalog)
	t.assert_true(bool(scoop.apply_patch({"mechanism_id": "compliant_roller_scoop"}).get("ok", false)), "swap compliant_roller_scoop")
	var scoop_mj := scoop.to_mujoco_params()
	t.assert_true(bool(scoop_mj["has_pickup"]), "roller scoop has pickup")
	t.assert_gt(float(scoop_mj["intake_width_m"]), float(base_mj["intake_width_m"]), "roller scoop has wider intake")

	var race := RobotConfig.default_config(catalog)
	t.assert_true(bool(race.apply_patch({"mechanism_id": "none_race_only"}).get("ok", false)), "swap none_race_only")
	var race_gates := race.evaluate_gates()
	var race_mj := race.to_mujoco_params()
	t.assert_false(bool(race_mj["has_pickup"]), "none_race_only has no pickup")
	t.assert_lt(float(race_gates["total_mass_kg"]), float(base_gates["total_mass_kg"]), "none_race_only is lighter")
	t.assert_near(float(race_mj["gate_travel_m"]), 0.0, 1e-6, "none_race_only gate travel is 0")

	# Sensor swaps
	var s9 := RobotConfig.default_config(catalog)
	t.assert_true(bool(s9.apply_patch({"sensor_suite_id": "tof_9ray_wide_plus_cam"}).get("ok", false)), "swap tof_9ray_wide_plus_cam")
	t.assert_eq(int(s9.to_mujoco_params()["tof_ray_count"]), 9, "9-ray ToF count")

	var s0 := RobotConfig.default_config(catalog)
	t.assert_true(bool(s0.apply_patch({"sensor_suite_id": "reflectance_and_cam_only"}).get("ok", false)), "swap reflectance_and_cam_only")
	t.assert_eq(int(s0.to_mujoco_params()["tof_ray_count"]), 0, "reflectance_and_cam_only ToF count 0")

	# Chassis swaps: round_10in and oversized 11.0 in custom
	var rd := RobotConfig.default_config(catalog)
	t.assert_true(bool(rd.apply_patch({"chassis_id": "round_10in"}).get("ok", false)), "swap round_10in")
	t.assert_eq(str(rd.to_mujoco_params()["chassis_shape"]), "round", "round_10in shape is round")
	t.assert_true(bool(rd.evaluate_gates()["sizing_box_pass"]), "round_10in passes 10 in sizing box")

	var big := RobotConfig.default_config(catalog)
	t.assert_true(bool(big.apply_patch({"chassis_id": "custom", "chassis_width_in": 11.0}).get("ok", false)), "apply 11.0 in custom width")
	var big_gates := big.evaluate_gates()
	t.assert_near(float(big_gates["overall_width_in"]), 11.0, 1e-6, "oversized width reported honestly as 11.0 in")
	t.assert_false(bool(big_gates["sizing_box_pass"]), "11.0 in chassis fails 10 in sizing box gate")

	# Round-trip to_dict / JSON / from_dict
	var exported := scoop.to_dict()
	t.assert_eq(str(exported.get("schema", "")), "robot-config/1", "schema is robot-config/1")
	var json_text := JSON.stringify(exported)
	var parsed: Variant = JSON.parse_string(json_text)
	t.assert_true(parsed is Dictionary, "JSON.parse_string produces Dictionary")
	var imported := RobotConfig.from_dict(parsed as Dictionary, catalog)
	t.assert_true(bool(imported.get("ok", false)), "from_dict JSON round-trip succeeds")
	var cfg2: RobotConfig = imported.get("config", null) as RobotConfig
	t.assert_not_null(cfg2, "from_dict returns RobotConfig instance")
	if cfg2 != null:
		t.assert_eq(cfg2.to_dict(), exported, "round-tripped dict matches identically")
		t.assert_eq(cfg2.evaluate_gates(), scoop.evaluate_gates(), "round-tripped gates match identically")

	# Preset-only minimal robot-config/1 payload resolves preset speeds
	var minimal_res := RobotConfig.from_dict({
		"schema": "robot-config/1",
		"chassis_id": "round_10in",
		"motor_id": "high_speed_50to1",
		"wheel_id": "60mm_high_grip",
		"mechanism_id": "none_race_only",
		"sensor_suite_id": "tof_9ray_wide_plus_cam",
	}, catalog)
	t.assert_true(bool(minimal_res.get("ok", false)), "minimal preset-only from_dict succeeds")
	var minimal_cfg: RobotConfig = minimal_res.get("config", null) as RobotConfig
	if minimal_cfg != null:
		t.assert_near(minimal_cfg.motor_no_load_rpm, 200.0, 1e-6, "minimal preset-only from_dict applies 50:1 RPM")
		t.assert_near(minimal_cfg.wheel_diameter_mm, 60.0, 1e-6, "minimal preset-only from_dict applies 60mm wheel")


func _test_atomic_rejection_invalid_patches_and_dicts(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return

	var cfg := RobotConfig.default_config(catalog)
	var before := cfg.to_dict()

	var invalid_patches: Array[Dictionary] = [
		{"chassis_mass_kg": 0.0},
		{"chassis_mass_kg": -0.5},
		{"wheel_diameter_mm": -10.0},
		{"wheel_diameter_mm": 0.0},
		{"track_mm": NAN},
		{"track_mm": INF},
		{"track_mm": -1.0},
		{"track_mm": 999.0},
		{"surface_mu": 0.0},
		{"motor_no_load_rpm": -50.0},
		{"motor_stall_kg_cm": 0.0},
		{"chassis_width_in": 0.0},
		{"chassis_width_in": "eleven"},
		{"track_mm": true},
		{"chassis_mass_kg": null},
		{"motor_no_load_a": 10.0},
		{"motor_id": "nonexistent_motor"},
		{"chassis_id": "nonexistent_chassis"},
		{"wheel_id": "nonexistent_wheel"},
		{"mechanism_id": "nonexistent_mechanism"},
		{"sensor_suite_id": "nonexistent_sensor"},
		{"not_a_real_field": 123},
	]

	for patch in invalid_patches:
		var res := cfg.apply_patch(patch)
		t.assert_false(bool(res.get("ok", true)), "invalid patch rejected: %s" % str(patch))
		t.assert_false(str(res.get("error", "")).is_empty(), "invalid patch has error message: %s" % str(patch))
		t.assert_eq(cfg.to_dict(), before, "failed patch leaves RobotConfig completely unchanged: %s" % str(patch))

	# Bad from_dict payloads
	var bad_schema := RobotConfig.from_dict({"schema": "bad/99"}, catalog)
	t.assert_false(bool(bad_schema.get("ok", true)), "bad schema rejected")
	t.assert_null(bad_schema.get("config", null), "bad schema returns null config")

	var corrupt_dict := cfg.to_dict()
	corrupt_dict["chassis_mass_kg"] = 0.0
	var bad_mass := RobotConfig.from_dict(corrupt_dict, catalog)
	t.assert_false(bool(bad_mass.get("ok", true)), "zero mass in from_dict rejected")
	t.assert_null(bad_mass.get("config", null), "zero mass from_dict returns null config")

	var nan_dict := cfg.to_dict()
	nan_dict["track_mm"] = NAN
	var bad_nan := RobotConfig.from_dict(nan_dict, catalog)
	t.assert_false(bool(bad_nan.get("ok", true)), "NAN track_mm in from_dict rejected")


func _test_ruleset_worlds_all_8_and_variants(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return

	var world_ids := catalog.list_world_ids()
	t.assert_eq(world_ids.size(), 8, "8 worlds in catalog")

	for wid in world_ids:
		var w_a := RulesetWorld.build(catalog, wid, "cad_1x1", 1.0, 100)
		var w_b := RulesetWorld.build(catalog, wid, "cad_1x1", 1.0, 100)
		t.assert_not_null(w_a, "RulesetWorld.build succeeds for %s" % wid)
		if w_a == null or w_b == null:
			continue
		t.assert_eq(w_a.world_id, wid, "world_id matches %s" % wid)
		t.assert_eq(w_a.obstacles.size(), 3, "3 obstacles across 4 quadrants (1 empty) for %s" % wid)
		t.assert_eq(w_a.obstacles, w_b.obstacles, "deterministic obstacle layout for same seed on %s" % wid)
		t.assert_eq(w_a.assigned_box, w_b.assigned_box, "deterministic assigned_box on %s" % wid)
		t.assert_true(w_a.assigned_box >= 1 and w_a.assigned_box <= 3, "assigned_box in 1..3 on %s" % wid)
		t.assert_eq(w_a.pit_boxes_in.size(), 3, "3 pit boxes on %s" % wid)
		t.assert_eq(w_a.barriers_in.size(), 6, "6 barriers (4 walls + 2 dividers) on %s" % wid)
		t.assert_false(w_a.start_box_in.is_empty(), "start_box_in present on %s" % wid)
		t.assert_false(w_a.checker_band_in.is_empty(), "checker_band_in present on %s" % wid)

		var expected_placeholder := (wid == "world-ccw-line-sq-enf-align" or wid == "world-ccw-line-sq-adv-small")
		t.assert_eq(w_a.experimental_placeholder, expected_placeholder, "experimental_placeholder on %s" % wid)

	var cw := RulesetWorld.build(catalog, "world-cw-line-sq-adv-align", "cad_1x1", 1.0, 100)
	t.assert_eq(cw.direction, "cw", "cw world direction is cw")
	var ccw := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100)
	t.assert_eq(ccw.direction, "ccw", "default world direction is ccw")
	t.assert_eq(ccw.lap_mode, "line", "line world lap_mode is line")
	t.assert_eq(ccw.body_shape, "square", "square10 world body_shape is square")
	t.assert_eq(ccw.lane_rule, "advisory", "adv world lane_rule is advisory")

	var gate_rd := RulesetWorld.build(catalog, "world-ccw-gate-rd-adv-align", "cad_1x1", 1.0, 100)
	t.assert_eq(gate_rd.lap_mode, "gate", "gate world lap_mode is gate")
	t.assert_eq(gate_rd.body_shape, "round", "round10 world body_shape is round")

	var enf := RulesetWorld.build(catalog, "world-ccw-line-sq-enf-align", "cad_1x1", 1.0, 100)
	t.assert_eq(enf.lane_rule, "enforced", "enf world lane_rule is enforced")

	var small := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-small", "cad_1x1", 1.0, 100)
	t.assert_near(float(small.obstacles[0]["length_in"]), 8.0, 1e-6, "small_toy length is 8.0 in")
	t.assert_near(float(small.obstacles[0]["width_in"]), 4.0, 1e-6, "small_toy width is 4.0 in")

	# Divider and lumber wall thickness checks
	var cad_low := ccw.corridor_y("low")
	var cad_high := ccw.corridor_y("high")
	t.assert_near(cad_low.x, 1.0, 1e-6, "cad 1.0 in low wall face")
	t.assert_near(cad_low.y, 23.5, 1e-6, "cad 1x1 low divider face")
	t.assert_near(cad_high.x, 24.5, 1e-6, "cad 1x1 high divider face")
	t.assert_near(cad_high.y, 47.0, 1e-6, "cad 1.0 in high wall face")

	var lumber := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "v3_1x2_on_edge_actual", 0.75, 100)
	t.assert_not_null(lumber, "lumber world builds")
	var lumber_low := lumber.corridor_y("low")
	var lumber_high := lumber.corridor_y("high")
	t.assert_near(lumber_low.x, 0.75, 1e-6, "0.75 in lumber low wall face")
	t.assert_near(lumber_low.y, 23.625, 1e-6, "0.75 in on-edge divider low face")
	t.assert_near(lumber_high.x, 24.375, 1e-6, "0.75 in on-edge divider high face")
	t.assert_near(lumber_high.y, 47.25, 1e-6, "0.75 in lumber high wall face")

	var flat := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "v3_1x2_flat_actual", 1.0, 100)
	t.assert_not_null(flat, "flat divider world builds")
	if flat != null:
		t.assert_near(flat.corridor_y("low").y, 23.25, 1e-6, "1.5 in flat divider low face")
		t.assert_near(flat.corridor_y("high").x, 24.75, 1e-6, "1.5 in flat divider high face")

	# Aligned vs random yaw modes and strict quadrant containment
	for obs in ccw.obstacles:
		var yaw := float(obs["yaw_rad"])
		t.assert_true(absf(yaw) < 1e-6 or absf(yaw - PI * 0.5) < 1e-6, "aligned world obstacle yaw is 0 or pi/2")
		var qrect: Array = ccw.quadrants_in("offsets")[str(obs["quadrant"])]
		var pts := RulesetWorld.obstacle_footprint(float(obs["length_in"]), float(obs["width_in"]), float(obs["cx_in"]), float(obs["cy_in"]), yaw)
		for p in pts:
			t.assert_true(p.x >= float(qrect[0]) - 1e-5 and p.x <= float(qrect[2]) + 1e-5, "obstacle corner X inside quadrant")
			t.assert_true(p.y >= float(qrect[1]) - 1e-5 and p.y <= float(qrect[3]) + 1e-5, "obstacle corner Y inside quadrant")

	var yaw_world := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-yaw", "cad_1x1", 1.0, 100)
	t.assert_eq(yaw_world.yaw_mode, "random", "adv-yaw world yaw_mode is random")
	var has_non_axis_yaw := false
	for obs in yaw_world.obstacles:
		var yaw := float(obs["yaw_rad"])
		if absf(yaw) > 1e-3 and absf(yaw - PI * 0.5) > 1e-3:
			has_non_axis_yaw = true
	t.assert_true(has_non_axis_yaw, "adv-yaw world generates non-axis-aligned yaws")

	# Different seeds yield distinct layouts
	var w_seed101 := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 101)
	t.assert_ne(w_seed101.obstacles, ccw.obstacles, "different seeds produce different obstacle layouts")

	# Unknown world, unknown divider, or invalid wall thickness returns null cleanly
	t.assert_null(RulesetWorld.build(catalog, "world-does-not-exist"), "unknown world returns null")
	t.assert_null(RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "bad_divider"), "unknown divider returns null")
	t.assert_null(RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 0.0), "zero wall thickness returns null")
	t.assert_null(RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100, "bogus_preset"), "unknown obstacle_preset returns null")

	# Obstacle scale presets: single_plush (~5.0 x 4.2 x 4.0 in) & guide_4pack (8.55 x 8.2 x 4.5 in)
	t.assert_eq(RulesetWorld.list_obstacle_presets(), ["single_plush", "guide_4pack", "world_default"], "obstacle preset list")
	var w_single := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100, "single_plush")
	t.assert_not_null(w_single, "single_plush world builds")
	if w_single != null:
		t.assert_eq(w_single.obstacle_preset, "single_plush", "single_plush preset recorded")
		t.assert_eq(w_single.obstacles.size(), 3, "single_plush spawns 3 obstacles")
		var q_single := w_single.quadrants_in("offsets")
		for obs in w_single.obstacles:
			t.assert_near(float(obs["length_in"]), 5.0, 1e-6, "single_plush length_in == 5.0")
			t.assert_near(float(obs["width_in"]), 4.2, 1e-6, "single_plush width_in == 4.2")
			t.assert_near(float(obs["height_in"]), 4.0, 1e-6, "single_plush height_in == 4.0")
			var yaw := float(obs["yaw_rad"])
			t.assert_true(absf(yaw) < 1e-6 or absf(yaw - PI) < 1e-6, "single_plush aligned yaw faces along straightaway (0 or PI)")
			var qrect: Array = q_single[str(obs["quadrant"])]
			var pts := RulesetWorld.obstacle_footprint(5.0, 4.2, float(obs["cx_in"]), float(obs["cy_in"]), yaw)
			for p in pts:
				t.assert_true(p.x >= float(qrect[0]) - 1e-5 and p.x <= float(qrect[2]) + 1e-5, "single_plush corner X inside quadrant")
				t.assert_true(p.y >= float(qrect[1]) - 1e-5 and p.y <= float(qrect[3]) + 1e-5, "single_plush corner Y inside quadrant")

	var w_4pack := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100, "guide_4pack")
	t.assert_not_null(w_4pack, "guide_4pack world builds")
	if w_4pack != null:
		t.assert_eq(w_4pack.obstacle_preset, "guide_4pack", "guide_4pack preset recorded")
		t.assert_near(float(w_4pack.obstacles[0]["length_in"]), 8.55, 1e-6, "guide_4pack length_in == 8.55")
		t.assert_near(float(w_4pack.obstacles[0]["width_in"]), 8.2, 1e-6, "guide_4pack width_in == 8.2")
		t.assert_near(float(w_4pack.obstacles[0]["height_in"]), 4.5, 1e-6, "guide_4pack height_in == 4.5")

	# Wave 43: Rulebook-legal compact 8.5 in chassis presets (202 mm mule track passes both sizing box & motor gap)
	var cfg_r85 := RobotConfig.default_config(catalog)
	var r85_patch := cfg_r85.apply_patch({"chassis_id": "round_8_5in", "mechanism_id": "compliant_roller_scoop", "track_mm": 202.0})
	t.assert_true(bool(r85_patch.get("ok", false)), "Wave 43: round_8_5in patch succeeds")
	var r85_g := cfg_r85.evaluate_gates()
	t.assert_eq(cfg_r85.chassis_shape, "round", "Wave 43: round_8_5in has round shape")
	t.assert_near(float(r85_g.get("overall_width_in", 0.0)), 8.5, 1e-4, "Wave 43: round_8_5in overall_width_in == 8.5")
	t.assert_true(bool(r85_g.get("sizing_box_pass", false)), "Wave 43: round_8_5in passes 10 in sizing box")
	t.assert_true(bool(r85_g.get("motor_gap_pass", false)), "Wave 43: round_8_5in with 202 mm track passes >= 8 mm motor gap")
	var cfg_s85 := RobotConfig.default_config(catalog)
	t.assert_true(bool(cfg_s85.apply_patch({"chassis_id": "square_8_5in", "track_mm": 202.0}).get("ok", false)), "Wave 43: square_8_5in patch succeeds")
	t.assert_near(float(cfg_s85.evaluate_gates().get("overall_width_in", 0.0)), 8.5, 1e-4, "Wave 43: square_8_5in overall_width_in == 8.5")


func _test_robot_dynamics(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return
	var cfg := RobotConfig.default_config(catalog)
	var mass := cfg.get_total_mass_kg()
	var mu := 0.35
	var max_total_traction := mu * mass * 9.81

	# Full forward from rest: traction-limited
	var launch := RobotDynamics.wheel_commands_to_forces(cfg, 1.0, 0.0, 0.0, 0.0, mu)
	_assert_all_finite_dict(t, launch, "dynamics_launch")
	t.assert_gt(float(launch["forward_force_n"]), 0.0, "launch forward_force_n > 0")
	t.assert_near(float(launch["left_force_n"]), float(launch["right_force_n"]), 1e-5, "straight launch equal L/R force")
	t.assert_true(
		absf(float(launch["left_force_n"])) + absf(float(launch["right_force_n"])) <= max_total_traction + 1e-5,
		"total wheel force respects Coulomb traction cap F <= mu * m * g"
	)
	t.assert_true(bool(launch.get("saturated", false)), "full launch from rest saturates traction")
	t.assert_gt(float(launch["bus_v"]), 0.0, "bus_v > 0")
	t.assert_true(float(launch["bus_v"]) <= cfg.source_voltage_v + 1e-6, "bus_v <= source_voltage_v")
	t.assert_gt(float(launch["current_a"]), 0.0, "current_a > 0 under load")

	# High friction stall torque cap check (with default and zero source resistance)
	var high_mu := RobotDynamics.wheel_commands_to_forces(cfg, 1.0, 0.0, 0.0, 0.0, 50.0)
	_assert_all_finite_dict(t, high_mu, "dynamics_high_mu")
	var wheel_r_m := (cfg.wheel_diameter_mm * 0.5) * 0.001
	var max_stall_force_per_wheel := (cfg.motor_stall_kg_cm * 0.0980665) / wheel_r_m
	t.assert_true(
		float(high_mu["left_force_n"]) <= max_stall_force_per_wheel + 1e-4,
		"wheel force never exceeds Pololu #4754 stall torque / wheel_radius"
	)

	var ideal_bus_cfg := cfg.clone()
	t.assert_true(bool(ideal_bus_cfg.apply_patch({"source_resistance_ohm": 0.0}).get("ok", false)), "patch source_resistance_ohm=0.0")
	var zero_r_stall := RobotDynamics.wheel_commands_to_forces(ideal_bus_cfg, 1.0, 0.0, 0.0, 0.0, 50.0)
	_assert_all_finite_dict(t, zero_r_stall, "dynamics_zero_r_stall")
	t.assert_near(float(zero_r_stall["bus_v"]), ideal_bus_cfg.source_voltage_v, 1e-6, "zero source resistance holds full bus_v")
	t.assert_true(
		float(zero_r_stall["left_force_n"]) <= max_stall_force_per_wheel + 1e-5,
		"zero-resistance stall force never exceeds Pololu #4754 stall torque / wheel_radius"
	)
	t.assert_near(float(zero_r_stall["left_force_n"]), max_stall_force_per_wheel, 1e-4, "zero-resistance stall force matches stall_torque_nm / wheel_radius")

	# Sub-no-load current command at rest produces zero breakaway torque/force
	var sub_noload := RobotDynamics.wheel_commands_to_forces(ideal_bus_cfg, 0.02, 0.0, 0.0, 0.0, 1.0)
	_assert_all_finite_dict(t, sub_noload, "dynamics_sub_noload")
	t.assert_lt(float(sub_noload["left_current_a"]), ideal_bus_cfg.motor_no_load_a, "sub-no-load command draws < no_load_a")
	t.assert_near(float(sub_noload["left_force_n"]), 0.0, 1e-6, "sub-no-load command at rest produces 0 breakaway force")
	t.assert_near(float(sub_noload["right_force_n"]), 0.0, 1e-6, "sub-no-load command at rest produces 0 right breakaway force")

	# CCW yaw command produces positive yaw torque (right > left)
	var spin := RobotDynamics.wheel_commands_to_forces(cfg, 0.0, 0.6, 0.0, 0.0, mu)
	_assert_all_finite_dict(t, spin, "dynamics_spin")
	t.assert_gt(float(spin["right_force_n"]), float(spin["left_force_n"]), "positive w_cmd drives right > left")
	t.assert_gt(float(spin["yaw_torque_nm"]), 0.0, "positive w_cmd yields positive yaw_torque_nm")

	# Gentle cruise does not saturate
	var gentle := RobotDynamics.wheel_commands_to_forces(cfg, 0.25, 0.0, 0.14, 0.0, 0.8)
	_assert_all_finite_dict(t, gentle, "dynamics_gentle")
	t.assert_false(bool(gentle.get("saturated", true)), "gentle cruise does not saturate")
	t.assert_near(float(gentle["slip_ratio"]), 0.0, 1e-6, "gentle cruise has zero slip_ratio")

	# Zero friction gives zero drive force cleanly
	var ice := RobotDynamics.wheel_commands_to_forces(cfg, 1.0, 0.5, 0.1, 0.2, 0.0)
	_assert_all_finite_dict(t, ice, "dynamics_ice")
	t.assert_near(float(ice["left_force_n"]), 0.0, 1e-6, "zero mu produces 0 left force")
	t.assert_near(float(ice["right_force_n"]), 0.0, 1e-6, "zero mu produces 0 right force")

	# Non-finite input protection
	var bad := RobotDynamics.wheel_commands_to_forces(cfg, NAN, 0.0, 0.0, 0.0, mu)
	_assert_all_finite_dict(t, bad, "dynamics_nan_guard")
	t.assert_near(float(bad["forward_force_n"]), 0.0, 1e-6, "NaN command yields safe 0 force")

	# Rated-voltage and motor-preset behavior
	var low_v_cfg := cfg.clone()
	t.assert_true(bool(low_v_cfg.apply_patch({"source_voltage_v": 9.0}).get("ok", false)), "patch source_voltage_v=9V")
	var at_12v := RobotDynamics.wheel_commands_to_forces(cfg, 1.0, 0.0, 0.48, 0.0, 2.0)
	var at_9v := RobotDynamics.wheel_commands_to_forces(low_v_cfg, 1.0, 0.0, 0.48, 0.0, 2.0)
	t.assert_gt(float(at_12v["forward_force_n"]), 0.0, "12V still pulls forward at 0.48 m/s")
	t.assert_lt(float(at_9v["forward_force_n"]), 0.0, "9V brakes at 0.48 m/s (above 9V no-load speed)")

	var fast_cfg := RobotConfig.default_config(catalog)
	fast_cfg.apply_patch({"motor_id": "high_speed_50to1"})
	var torque_cfg := RobotConfig.default_config(catalog)
	torque_cfg.apply_patch({"motor_id": "high_torque_100to1"})
	var fast_at_05 := RobotDynamics.wheel_commands_to_forces(fast_cfg, 1.0, 0.0, 0.50, 0.0, 2.0)
	var torque_at_05 := RobotDynamics.wheel_commands_to_forces(torque_cfg, 1.0, 0.0, 0.50, 0.0, 2.0)
	t.assert_gt(float(fast_at_05["forward_force_n"]), 0.0, "50:1 motor accelerates at 0.50 m/s")
	t.assert_lt(float(torque_at_05["forward_force_n"]), 0.0, "100:1 motor cannot drive past ~0.419 m/s")

	# Wave 60: Pure-GDScript watertight closed 2-manifold binary STL export across all chassis presets
	for stl_case in [
		{"chassis_id": "round_8_5in", "mechanism_id": "compliant_roller_scoop", "track_mm": 202.0},
		{"chassis_id": "square_8_5in", "mechanism_id": "compliant_roller_scoop", "track_mm": 202.0},
		{"chassis_id": "round_10in", "mechanism_id": "compliant_roller_scoop", "track_mm": 202.0},
		{"chassis_id": "square_10in", "mechanism_id": "fork_and_54mm_gate", "track_mm": 202.0},
		{"chassis_id": "round_8_5in", "mechanism_id": "none_race_only", "track_mm": 202.0},
	]:
		var stl_cfg := RobotConfig.default_config(catalog)
		stl_cfg.apply_patch(stl_case)
		var stl_bytes := HardwareBridge.build_deck_stl_bytes(stl_cfg, 12)
		var chk := HardwareBridge.verify_stl_watertight(stl_bytes)
		var tag := "%s/%s" % [str(stl_case["chassis_id"]), str(stl_case["mechanism_id"])]
		t.assert_true(bool(chk.get("watertight", false)), "Wave 60: binary STL watertight for %s (%s)" % [tag, str(chk)])
		t.assert_eq(int(chk.get("boundary_edges", -1)), 0, "Wave 60: 0 boundary edges for %s" % tag)
		t.assert_eq(int(chk.get("non_manifold_edges", -1)), 0, "Wave 60: 0 non-manifold edges for %s" % tag)
		t.assert_gt(float(chk.get("volume_mm3", 0.0)), 100000.0, "Wave 60: positive deck volume > 100k mm3 for %s" % tag)
