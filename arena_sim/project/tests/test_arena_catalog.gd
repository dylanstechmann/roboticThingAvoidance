extends RefCounted

const EXPECTED_WORLD_IDS: Array[String] = [
	"world-ccw-gate-rd-adv-align",
	"world-ccw-gate-sq-adv-align",
	"world-ccw-line-rd-adv-align",
	"world-ccw-line-sq-adv-align",
	"world-ccw-line-sq-adv-small",
	"world-ccw-line-sq-adv-yaw",
	"world-ccw-line-sq-enf-align",
	"world-cw-line-sq-adv-align",
]

const PLACEHOLDER_WORLDS: Array[String] = [
	"world-ccw-line-sq-adv-small",
	"world-ccw-line-sq-enf-align",
]


func run(t: TestHarness) -> void:
	_test_load_default_and_metadata(t)
	_test_worlds_and_placeholders(t)
	_test_scoring_and_motor(t)
	_test_sensors_obstacles_and_field(t)
	_test_policies(t)
	_test_missing_and_corrupt_paths(t)


func _test_load_default_and_metadata(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	t.assert_not_null(catalog, "load_default returns ArenaCatalog")
	if catalog == null:
		return
	t.assert_true(catalog.is_valid(), "catalog reports valid")
	t.assert_eq(catalog.get_schema(), "arena-sim/catalog/1", "schema matches")
	t.assert_eq(catalog.get_default_world_id(), "world-ccw-line-sq-adv-align", "default world id")

	var sha := catalog.get_catalog_sha256()
	t.assert_eq(sha.length(), 64, "catalog sha256 has 64 hex chars")

	var direct := ArenaCatalog.load_from_path("res://data/arena-catalog.json")
	t.assert_not_null(direct, "load_from_path succeeds on default json")
	if direct != null:
		t.assert_eq(direct.get_catalog_sha256(), sha, "direct load sha matches default load")

	t.assert_eq(
		str(ProjectSettings.get_setting("physics/3d/physics_engine", "")),
		"Jolt Physics",
		"3D physics engine configured to Jolt Physics"
	)
	t.assert_eq(
		int(ProjectSettings.get_setting("physics/common/physics_ticks_per_second", 0)),
		120,
		"physics ticks per second configured to 120"
	)

	var field_copy := catalog.get_field()
	field_copy.clear()
	t.assert_false(catalog.get_field().is_empty(), "getters return defensive deep copies")


func _test_worlds_and_placeholders(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return
	var ids := catalog.list_world_ids()
	t.assert_eq(ids.size(), 8, "8 ruleset worlds present")
	for expected_id in EXPECTED_WORLD_IDS:
		t.assert_contains(ids, expected_id, "world %s present" % expected_id)
		var world := catalog.get_world(expected_id)
		t.assert_false(world.is_empty(), "world %s dictionary non-empty" % expected_id)
		var expected_placeholder := PLACEHOLDER_WORLDS.has(expected_id)
		t.assert_eq(
			bool(world.get("experimental_placeholder", false)),
			expected_placeholder,
			"experimental_placeholder flag on %s" % expected_id
		)

	var primary := catalog.get_world("world-ccw-line-sq-adv-align")
	t.assert_eq(str(primary.get("direction", "")), "ccw", "primary direction is ccw")
	t.assert_eq(str(primary.get("body", "")), "square10", "primary body is square10")
	t.assert_eq(str(primary.get("lap", "")), "line", "primary lap is line")
	t.assert_true(catalog.get_world("does-not-exist").is_empty(), "unknown world returns empty dictionary")


func _test_scoring_and_motor(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return
	var scoring := catalog.get_scoring()
	t.assert_near(float(scoring.get("bonus_s", 0.0)), 165.0, 1e-6, "scoring.bonus_s")
	t.assert_near(float(scoring.get("auto_stop_s", 0.0)), 178.0, 1e-6, "scoring.auto_stop_s")
	t.assert_near(float(scoring.get("hard_cap_s", 0.0)), 180.0, 1e-6, "scoring.hard_cap_s")
	t.assert_near(float(scoring.get("exchange_s", 0.0)), 8.0, 1e-6, "scoring.exchange_s")

	var motor := catalog.get_motor_published()
	t.assert_near(float(motor.get("gearbox_d_mm", 0.0)), 37.0, 1e-6, "motor gearbox_d_mm")
	t.assert_near(float(motor.get("gearbox_l_mm", 0.0)), 70.0, 1e-6, "motor gearbox_l_mm")
	t.assert_near(float(motor.get("mass_g", 0.0)), 205.0, 1e-6, "motor mass_g")
	t.assert_near(float(motor.get("shaft_d_mm", 0.0)), 6.0, 1e-6, "motor shaft_d_mm")
	t.assert_near(float(motor.get("shaft_l_mm", 0.0)), 16.0, 1e-6, "motor shaft_l_mm")
	t.assert_near(float(motor.get("rated_v", 0.0)), 12.0, 1e-6, "motor rated_v")
	t.assert_near(float(motor.get("no_load_rpm", 0.0)), 150.0, 1e-6, "motor no_load_rpm")
	t.assert_near(float(motor.get("stall_kg_cm", 0.0)), 27.0, 1e-6, "motor stall_kg_cm")
	t.assert_eq(int(motor.get("output_cpr", 0)), 4480, "motor output_cpr")


func _test_sensors_obstacles_and_field(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return
	var sensors := catalog.get_sensors()
	t.assert_false(sensors.is_empty(), "get_sensors returns non-empty dictionary")
	var tof: Dictionary = sensors.get("tof", {})
	var rays: Array = tof.get("vehicle_rays", [])
	t.assert_eq(rays.size(), 5, "5 baseline ToF rays")
	var cam: Dictionary = sensors.get("camera", {})
	t.assert_near(float(cam.get("fov_deg", 0.0)), 45.0, 1e-4, "camera fov_deg")
	t.assert_near(float(cam.get("max_range_in", 0.0)), 36.0, 1e-6, "camera max_range_in")

	var obstacles := catalog.get_obstacles()
	t.assert_false(obstacles.is_empty(), "get_obstacles returns non-empty dictionary")
	var guide: Dictionary = obstacles.get("guide_plush", {})
	t.assert_near(float(guide.get("length_in", 0.0)), 8.55, 1e-6, "guide_plush length_in")
	t.assert_near(float(guide.get("width_in", 0.0)), 8.2, 1e-6, "guide_plush width_in")
	var human: Dictionary = obstacles.get("human_safety_disc", {})
	t.assert_near(float(human.get("radius_in", 0.0)), 5.0, 1e-6, "human_safety_disc radius_in")

	var field := catalog.get_field()
	var features: Dictionary = field.get("features", {})
	var board: Dictionary = features.get("board", {})
	t.assert_eq(board.get("rect", []), [0.0, 0.0, 96.0, 48.0], "board rect is 96x48 in")


func _test_policies(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return
	for pid in ["rl_v2", "rl_v3_primary"]:
		var policy := catalog.get_policy(pid)
		t.assert_false(policy.is_empty(), "policy %s present" % pid)
		var weights: Array = policy.get("weights", [])
		t.assert_eq(weights.size(), 38, "policy %s has 38 weights" % pid)
		for w in weights:
			t.assert_false(is_nan(float(w)) or is_inf(float(w)), "policy %s weights finite" % pid)
	t.assert_true(catalog.get_policy("missing_policy").is_empty(), "unknown policy returns empty dictionary")


func _test_missing_and_corrupt_paths(t: TestHarness) -> void:
	var missing_path := "user://does_not_exist_arena_catalog.json"
	t.assert_null(ArenaCatalog.load_from_path(missing_path), "missing path returns null")
	var missing_res := ArenaCatalog.try_load_from_path(missing_path)
	t.assert_false(bool(missing_res.get("ok", true)), "missing path try_load ok is false")
	t.assert_false(str(missing_res.get("error", "")).is_empty(), "missing path provides error message")

	var corrupt_path := "user://corrupt_arena_catalog_test.json"
	var abs_corrupt := ProjectSettings.globalize_path(corrupt_path)
	var f := FileAccess.open(corrupt_path, FileAccess.WRITE)
	t.assert_not_null(f, "opened temp corrupt file for writing")
	if f != null:
		f.store_string("{not valid json: [")
		f.close()
		t.assert_null(ArenaCatalog.load_from_path(corrupt_path), "corrupt JSON returns null")
		var corrupt_res := ArenaCatalog.try_load_from_path(corrupt_path)
		t.assert_false(bool(corrupt_res.get("ok", true)), "corrupt JSON try_load ok is false")
		DirAccess.remove_absolute(abs_corrupt)

	var bad_schema_path := "user://bad_schema_arena_catalog_test.json"
	var abs_bad_schema := ProjectSettings.globalize_path(bad_schema_path)
	var f2 := FileAccess.open(bad_schema_path, FileAccess.WRITE)
	t.assert_not_null(f2, "opened temp bad-schema file for writing")
	if f2 != null:
		f2.store_string("{\"schema\":\"wrong/0\"}")
		f2.close()
		t.assert_null(ArenaCatalog.load_from_path(bad_schema_path), "wrong schema returns null")
		var schema_res := ArenaCatalog.try_load_from_path(bad_schema_path)
		t.assert_false(bool(schema_res.get("ok", true)), "wrong schema try_load ok is false")
		DirAccess.remove_absolute(abs_bad_schema)
