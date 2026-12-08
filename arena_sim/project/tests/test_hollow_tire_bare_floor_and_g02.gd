extends RefCounted


func run(t: TestHarness) -> void:
	await _test_12_seg_hollow_annulus_tire_and_bore_clearance(t)
	_test_bare_floor_mode_and_tire_sensitivity(t)
	_test_r01_dual_gates_and_bare_floor_mechanisms(t)
	_test_g02_tolerance_physical_vs_nominal_separation(t)
	_test_qa02_qa03_world_options(t)


func _test_12_seg_hollow_annulus_tire_and_bore_clearance(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	t.assert_not_null(catalog, "catalog loads")
	if catalog == null:
		return
	var base_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)

	var world := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100)
	var layout := ArenaLayoutModel.from_world(world)
	var arena := ArenaBuilder.new()
	t.tree.root.add_child(arena)
	arena.rebuild_arena(world, layout, true, true)

	for tire in [arena.get_red_tire(), arena.get_blue_tire()]:
		t.assert_not_null(tire, "tire RigidBody3D exists")
		if tire == null:
			continue
		var seg_shapes: Array[CollisionShape3D] = []
		for ch in tire.get_children():
			if ch is CollisionShape3D:
				seg_shapes.append(ch as CollisionShape3D)
		t.assert_eq(seg_shapes.size(), 12, "%s has 12-segment convex compound annulus collider" % tire.name)

		var min_y := INF
		var max_y := -INF
		var max_r := 0.0
		var min_r := INF
		for cs in seg_shapes:
			t.assert_true(cs.shape is ConvexPolygonShape3D, "%s segment uses ConvexPolygonShape3D" % tire.name)
			if cs.shape is ConvexPolygonShape3D:
				var pts := (cs.shape as ConvexPolygonShape3D).points
				t.assert_eq(pts.size(), 8, "%s segment prism has 8 vertices" % tire.name)
				for p in pts:
					min_y = minf(min_y, p.y)
					max_y = maxf(max_y, p.y)
					var r := Vector2(p.x, p.z).length()
					max_r = maxf(max_r, r)
					min_r = minf(min_r, r)

		t.assert_near(max_y - min_y, 0.0276, 1e-5, "%s height == 27.60 mm" % tire.name)
		t.assert_near(max_r * 2.0, 0.06818, 1e-5, "%s OD == 68.18 mm" % tire.name)
		var inscribed_bore_d := min_r * cos(PI / 12.0) * 2.0
		t.assert_near(inscribed_bore_d, 0.04030, 1e-4, "%s inscribed bore ID == 40.30 mm" % tire.name)

	# Let Jolt register bodies and raycast through the central bore vs annulus wall of BlueSpareTire
	await t.tree.physics_frame
	var blue := arena.get_blue_tire()
	if blue != null and blue.is_inside_tree():
		var space := blue.get_world_3d().direct_space_state
		var c := blue.global_position
		var q_bore := PhysicsRayQueryParameters3D.create(
			c + Vector3(0.0, 0.05, 0.0),
			c + Vector3(0.0, -0.05, 0.0),
			ArenaBuilder.LAYER_TIRE
		)
		var hit_bore := space.intersect_ray(q_bore)
		t.assert_true(hit_bore.is_empty(), "vertical ray through central bore misses hollow annulus collider")

		var r_wall := 0.5 * (ArenaBuilder.TIRE_INNER_RADIUS_M + ArenaBuilder.TIRE_RADIUS_M)
		var q_wall := PhysicsRayQueryParameters3D.create(
			c + Vector3(r_wall, 0.05, 0.0),
			c + Vector3(r_wall, -0.05, 0.0),
			ArenaBuilder.LAYER_TIRE
		)
		var hit_wall := space.intersect_ray(q_wall)
		t.assert_false(hit_wall.is_empty(), "vertical ray at r_mid hits hollow annulus collider wall")

	# Tier-0 hollow annulus visual preserves 12 colliders and leaks zero orphans
	arena.set_visual_tier("tier0")
	var blue_t0 := arena.get_blue_tire()
	t.assert_not_null(blue_t0.find_child("HollowAnnulusMesh", true, false), "tier0 builds HollowAnnulusMesh visual")
	var t0_cols := 0
	for ch in blue_t0.get_children():
		if ch is CollisionShape3D:
			t0_cols += 1
	t.assert_eq(t0_cols, 12, "tier0 preserves 12 hollow tire colliders")

	t.tree.root.remove_child(arena)
	arena.free()
	t.assert_eq(int(Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)), int(base_orphans), "zero orphan nodes leaked")


func _test_bare_floor_mode_and_tire_sensitivity(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return
	var base_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)

	# 1. Boot default: 14 mm pit rails, 78 g tire, mu = 0.65
	var w_def := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100)
	t.assert_true(w_def.pit_fixture_enabled, "boot default pit_fixture_enabled == true (14 mm rails)")
	t.assert_near(w_def.tire_mass_g, 78.0, 1e-5, "boot default tire_mass_g == 78.0 g")
	t.assert_near(w_def.tire_ground_mu, 0.65, 1e-5, "boot default tire_ground_mu == 0.65")
	t.assert_near(w_def.g02_tolerance_in, 0.0, 1e-5, "boot default g02_tolerance_in == 0.0 in")

	var layout_def := ArenaLayoutModel.from_world(w_def)
	var arena := ArenaBuilder.new()
	t.tree.root.add_child(arena)
	arena.rebuild_arena(w_def, layout_def, true, true)
	t.assert_eq(arena.get_pit_rail_bodies().size(), 3, "14 mm default spawns 3 pit rail pairs")
	var blue_def := arena.get_blue_tire()
	t.assert_near(blue_def.mass, 0.078, 1e-5, "default tire mass == 0.078 kg (78 g)")
	t.assert_near(blue_def.physics_material_override.friction, 0.65, 1e-5, "default tire_ground_mu == 0.65")
	var blue_def_bottom := blue_def.position.y - 0.5 * ArenaBuilder.TIRE_THICKNESS_M - arena.get_arena_surface_y()
	t.assert_near(blue_def_bottom, ArenaBuilder.RAIL_HEIGHT_M, 1e-3, "14 mm default seats blue tire on 14 mm rails")

	# 2. 0 mm Organizer Bare Floor + tire mass/friction sensitivity overrides
	var w_bare := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100, "single_plush", {
		"pit_fixture_enabled": false,
		"tire_mass_g": 124.0,
		"tire_ground_mu": 0.42,
	})
	t.assert_false(w_bare.pit_fixture_enabled, "bare floor pit_fixture_enabled == false")
	var layout_bare := ArenaLayoutModel.from_world(w_bare)
	arena.rebuild_arena(w_bare, layout_bare, true, true)
	t.assert_false(arena.is_pit_fixture_enabled(), "ArenaBuilder reflects pit_fixture_enabled == false")
	t.assert_eq(arena.get_pit_rail_bodies().size(), 0, "0 mm bare floor omits all 3 pit rail pairs")
	var blue_bare := arena.get_blue_tire()
	t.assert_near(blue_bare.mass, 0.124, 1e-5, "sensitivity override sets tire mass == 0.124 kg")
	t.assert_near(blue_bare.physics_material_override.friction, 0.42, 1e-5, "sensitivity override sets tire mu == 0.42")
	var blue_bare_bottom := blue_bare.position.y - 0.5 * ArenaBuilder.TIRE_THICKNESS_M - arena.get_arena_surface_y()
	t.assert_near(blue_bare_bottom, 0.0, 1e-3, "0 mm bare floor seats blue tire directly on arena table surface")

	# 3. Optional RobotConfig.to_mujoco_params() overrides
	var cfg := RobotConfig.default_config(catalog)
	var mj_bare := cfg.to_mujoco_params({
		"pit_fixture_enabled": false,
		"tire_mass_g": 124.0,
		"tire_ground_mu": 0.42,
	})
	t.assert_false(bool(mj_bare.get("pit_fixture_enabled", true)), "to_mujoco_params forwards pit_fixture_enabled")
	t.assert_near(float(mj_bare.get("tire_mass_g", 0.0)), 124.0, 1e-5, "to_mujoco_params forwards tire_mass_g")
	t.assert_near(float(mj_bare.get("tire_ground_mu", 0.0)), 0.42, 1e-5, "to_mujoco_params forwards tire_ground_mu")

	t.tree.root.remove_child(arena)
	arena.free()
	t.assert_eq(int(Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)), int(base_orphans), "zero orphan nodes leaked")


func _test_r01_dual_gates_and_bare_floor_mechanisms(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return

	# Default square_10in: passes both <= 10 in sizing_box_pass and 12x12x12 R01 start cube, PASS min base, flags D-shaft conflict
	var sq := RobotConfig.default_config(catalog)
	var sq_g := sq.evaluate_gates()
	t.assert_true(bool(sq_g.get("sizing_box_pass", false)), "square_10in sizing_box_pass == true")
	t.assert_true(bool(sq_g.get("r01_max_start_cube_12in_pass", false)), "square_10in fits 12x12x12 start cube with preloaded tire")
	t.assert_eq(str(sq_g.get("r01_min_base_10x10x3_status", "")), "PASS", "square_10in min base status == PASS")
	t.assert_true(bool(sq_g.get("motor_hub_conflict", false)), "190 mm / 16 mm shaft / 21.1 mm hub flags motor_hub_conflict")
	var note := str(sq_g.get("d_shaft_conflict_note", ""))
	t.assert_true(note.contains("16 mm") and note.contains("22 mm"), "d_shaft_conflict_note calls out 16 mm vs 22 mm")

	# Resolving hub offset + track width clears motor_hub_conflict
	var resolved := sq.clone()
	resolved.apply_patch({"track_mm": 205.0, "hub_offset_mm": 16.0})
	t.assert_false(bool(resolved.evaluate_gates().get("motor_hub_conflict", true)), "205 mm track + 16 mm hub offset clears motor_hub_conflict")

	# round_10in -> QA01_ROUND_10IN
	var r10 := RobotConfig.default_config(catalog)
	r10.apply_patch({"chassis_id": "round_10in", "mechanism_id": "compliant_roller_scoop"})
	var r10_g := r10.evaluate_gates()
	t.assert_true(bool(r10_g.get("sizing_box_pass", false)), "round_10in sizing_box_pass == true")
	t.assert_true(bool(r10_g.get("r01_max_start_cube_12in_pass", false)), "round_10in fits 12x12x12 start cube")
	t.assert_eq(str(r10_g.get("r01_min_base_10x10x3_status", "")), "QA01_ROUND_10IN", "round_10in min base == QA01_ROUND_10IN")

	# round_8_5in -> QA01_COMPACT_STUDY
	var r85 := RobotConfig.default_config(catalog)
	r85.apply_patch({"chassis_id": "round_8_5in", "mechanism_id": "beveled_wedge_roller_scoop", "track_mm": 202.0})
	var r85_g := r85.evaluate_gates()
	t.assert_true(bool(r85_g.get("sizing_box_pass", false)), "round_8_5in sizing_box_pass == true")
	t.assert_true(bool(r85_g.get("r01_max_start_cube_12in_pass", false)), "round_8_5in fits 12x12x12 start cube")
	t.assert_eq(str(r85_g.get("r01_min_base_10x10x3_status", "")), "QA01_COMPACT_STUDY", "round_8_5in min base == QA01_COMPACT_STUDY")

	# Oversized 11.0 in chassis with pickup fails both 10 in sizing box and 12 in preloaded start cube
	var big := RobotConfig.default_config(catalog)
	big.apply_patch({"chassis_id": "custom", "chassis_length_in": 11.0})
	var big_g := big.evaluate_gates()
	t.assert_false(bool(big_g.get("sizing_box_pass", true)), "11.0 in fails 10 in sizing box")
	t.assert_false(bool(big_g.get("r01_max_start_cube_12in_pass", true)), "11.0 in + preloaded tire fails 12 in start cube")

	# Bare-floor mechanisms round-trip cleanly via robot-config/1 and expose extended catalog metadata
	for mid in ["beveled_wedge_roller_scoop", "bore_mandrel_fork"]:
		var mc := RobotConfig.default_config(catalog)
		var patch_res := mc.apply_patch({"mechanism_id": mid})
		t.assert_true(bool(patch_res.get("ok", false)), "mechanism %s patch succeeds" % mid)
		var rt := RobotConfig.from_dict(mc.to_dict(), catalog)
		t.assert_true(bool(rt.get("ok", false)), "mechanism %s robot-config/1 round-trip succeeds" % mid)
		var ext := RobotConfig.get_extended_mechanism_spec(mid, catalog)
		t.assert_true(bool(ext.get("bare_floor_capable", false)), "mechanism %s marked bare_floor_capable" % mid)


func _test_g02_tolerance_physical_vs_nominal_separation(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return

	var w_nom := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100, "single_plush")
	var w_05 := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100, "single_plush", {"g02_tolerance_in": 0.5})
	var w_10 := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100, "single_plush", {"g02_tolerance_in": 1.0})

	# Nominal CAD maps stay strictly identical regardless of g02_tolerance_in
	t.assert_eq(w_05.barriers_in, w_nom.barriers_in, "G02 0.5 in keeps nominal barriers_in untouched")
	t.assert_eq(w_10.barriers_in, w_nom.barriers_in, "G02 1.0 in keeps nominal barriers_in untouched")
	t.assert_eq(w_10.center_divider_in, w_nom.center_divider_in, "G02 keeps nominal center_divider_in untouched")
	t.assert_eq(w_10.pit_divider_in, w_nom.pit_divider_in, "G02 keeps nominal pit_divider_in untouched")
	t.assert_eq(w_10.tag_pose_in, w_nom.tag_pose_in, "G02 keeps nominal tag_pose_in untouched")
	t.assert_eq(w_10.flag_pose_in, w_nom.flag_pose_in, "G02 keeps nominal flag_pose_in untouched")
	t.assert_eq(w_10.obstacles, w_nom.obstacles, "G02 keeps obstacle placement RNG identical")

	# Physical perturbations are zero at boot and bounded within +-tolerance when enabled
	t.assert_false(bool(w_nom.physical_perturbations.get("enabled", true)), "G02 0.0 in disables perturbations")
	t.assert_true(bool(w_05.physical_perturbations.get("enabled", false)), "G02 0.5 in enables perturbations")
	t.assert_true(bool(w_10.physical_perturbations.get("enabled", false)), "G02 1.0 in enables perturbations")

	for elem in ["center_divider", "pit_divider", "spare_tire_spawn", "tag_post", "flag_post"]:
		var s05: Dictionary = w_05.physical_perturbations.get(elem, {})
		var s10: Dictionary = w_10.physical_perturbations.get(elem, {})
		t.assert_true(absf(float(s05.get("dx_in", 99.0))) <= 0.5 + 1e-6, "G02 0.5 in %s dx <= 0.5" % elem)
		t.assert_true(absf(float(s05.get("dy_in", 99.0))) <= 0.5 + 1e-6, "G02 0.5 in %s dy <= 0.5" % elem)
		t.assert_true(absf(float(s10.get("dx_in", 99.0))) <= 1.0 + 1e-6, "G02 1.0 in %s dx <= 1.0" % elem)
		t.assert_true(absf(float(s10.get("dy_in", 99.0))) <= 1.0 + 1e-6, "G02 1.0 in %s dy <= 1.0" % elem)

	# ArenaBuilder applies physical shifts to barriers, posts, and blue tire spawn
	var arena := ArenaBuilder.new()
	t.tree.root.add_child(arena)
	arena.rebuild_arena(w_nom, ArenaLayoutModel.from_world(w_nom), true, true)
	var nom_cd := arena.find_child("Barrier_center_divider", true, false) as StaticBody3D
	var nom_cd_pos := nom_cd.position
	var nom_blue_pos := arena.get_blue_tire().position
	var nom_tag_pos := arena.get_tag_post_nodes()[0].position

	arena.rebuild_arena(w_10, ArenaLayoutModel.from_world(w_10), true, true)
	var g02_cd := arena.find_child("Barrier_center_divider", true, false) as StaticBody3D
	var g02_blue := arena.get_blue_tire()
	var g02_tag := arena.get_tag_post_nodes()[0]
	t.assert_gt(g02_cd.position.distance_to(nom_cd_pos), 1e-4, "ArenaBuilder shifts physical center_divider under G02")
	t.assert_gt(g02_blue.position.distance_to(nom_blue_pos), 1e-4, "ArenaBuilder shifts physical blue tire spawn under G02")
	t.assert_gt(g02_tag.position.distance_to(nom_tag_pos), 1e-4, "ArenaBuilder shifts physical AprilTag post under G02")

	t.tree.root.remove_child(arena)
	arena.free()


func _test_qa02_qa03_world_options(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return

	t.assert_eq(RulesetWorld.list_quadrant_reading_modes(), ["offsets", "sixteen_from_wall", "sixteen_from_divider"], "quadrant reading modes")
	t.assert_eq(RulesetWorld.list_apriltag_mount_variants(), ["pit_post", "east_divider", "west_wall"], "apriltag mount variants")

	var w_wall := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100, "single_plush", {
		"quadrant_reading_mode": "sixteen_from_wall",
		"apriltag_mount_variant": "east_divider",
	})
	t.assert_eq(w_wall.quadrant_reading_mode, "sixteen_from_wall", "quadrant_reading_mode applied")
	t.assert_eq(w_wall.apriltag_mount_variant, "east_divider", "apriltag_mount_variant applied")
	t.assert_near(w_wall.tag_pose_in.y, 24.0, 1e-5, "east_divider tag_pose_in.y == 24.0")

	var q_wall := w_wall.quadrants_in(w_wall.quadrant_reading_mode)
	t.assert_near(float((q_wall["low_west"] as Array)[1]), 3.0, 1e-5, "sixteen_from_wall low_y min == 3.0")
	t.assert_near(float((q_wall["low_west"] as Array)[3]), 19.0, 1e-5, "sixteen_from_wall low_y max == 19.0")

	t.assert_true(w_wall.set_quadrant_reading_mode("sixteen_from_divider"), "set_quadrant_reading_mode succeeds")
	var q_div := w_wall.quadrants_in(w_wall.quadrant_reading_mode)
	t.assert_near(float((q_div["low_west"] as Array)[1]), 5.5, 1e-5, "sixteen_from_divider low_y min == 5.5")
	t.assert_near(float((q_div["low_west"] as Array)[3]), 21.5, 1e-5, "sixteen_from_divider low_y max == 21.5")
	t.assert_false(w_wall.set_quadrant_reading_mode("invalid_mode"), "invalid reading mode rejected")

	t.assert_true(w_wall.set_apriltag_mount_variant("west_wall"), "set_apriltag_mount_variant west_wall succeeds")
	t.assert_lt(w_wall.tag_pose_in.x, 2.0, "west_wall tag_pose_in.x near west wall")
	t.assert_false(w_wall.set_apriltag_mount_variant("invalid_mount"), "invalid mount variant rejected")
