extends RefCounted


func run(t: TestHarness) -> void:
	_test_coordinate_mapping(t)
	_test_asset_library_and_quality_manager(t)
	_test_arena_builder_geometry_plush_humans_and_tires(t)
	_test_rulebook_visuals_wheel_containment_and_victory_flag(t)
	_test_arena_rebuild_zero_leaks_and_variants(t)
	_test_robot_modular_rebuild_zero_leaks(t)
	_test_visual_wheel_motor_hub_aabbs(t)
	_test_lifted_tire_clearance_and_spawn_datum(t)
	_test_exploded_assembly_and_sizing_box(t)
	await _test_jolt_physics_drive_contacts_and_tire_exchange(t)
	await _test_front_divider_blocking_and_pit_rail_clearance(t)
	await _test_main_scene_loads(t)
	await _test_live_mission_progress_seed_100(t)
	await _test_live_mission_controller_physical_exchange(t)
	await _test_wave0_multiseed_subviewport_jolt_determinism(t)


func _test_coordinate_mapping(t: TestHarness) -> void:
	var c := ArenaBuilder.arena_in_to_world(48.0, 24.0, 0.0)
	t.assert_near(c.x, 0.0, 1e-6, "center X maps to 0.0 m")
	t.assert_near(c.y, 0.85, 1e-6, "surface Z=0 maps to y=0.85 m")
	t.assert_near(c.z, 0.0, 1e-6, "center Y maps to 0.0 m")

	var corner0 := ArenaBuilder.arena_in_to_world(0.0, 0.0, 0.0)
	t.assert_near(corner0.x, -48.0 * 0.0254, 1e-6, "x=0 maps to -48 in in meters")
	t.assert_near(corner0.z, 24.0 * 0.0254, 1e-6, "y=0 maps to +24 in along +Z")

	var corner1 := ArenaBuilder.arena_in_to_world(96.0, 48.0, 4.0)
	t.assert_near(corner1.x, 48.0 * 0.0254, 1e-6, "x=96 maps to +48 in in meters")
	t.assert_near(corner1.y, 0.85 + 4.0 * 0.0254, 1e-6, "z_in=4 maps to +4 in above table")
	t.assert_near(corner1.z, -24.0 * 0.0254, 1e-6, "y=48 maps to -24 in along -Z")

	for sample in [Vector3(19.479, 39.0, 0.0), Vector3(7.0, 9.0, 1.5), Vector3(82.3, 14.2, 5.5)]:
		var world_p := ArenaBuilder.arena_in_to_world(sample.x, sample.y, sample.z)
		var back := ArenaBuilder.world_to_arena_in(world_p)
		t.assert_near(back.x, sample.x, 1e-4, "round-trip x_in")
		t.assert_near(back.y, sample.y, 1e-4, "round-trip y_in")
		t.assert_near(back.z, sample.z, 1e-4, "round-trip z_in")


func _test_asset_library_and_quality_manager(t: TestHarness) -> void:
	var lib := AssetLibrary.new()
	t.assert_eq(lib.get_visual_tier(), "tier1", "default visual tier is tier1")
	t.assert_eq(lib.get_tier1_loaded_count(), 0, "0 tier1 glbs loaded prior to Task 7")

	lib.set_visual_tier("tier0")
	t.assert_eq(lib.get_visual_tier(), "tier0", "set_visual_tier toggles to tier0")
	lib.set_visual_tier("tier1")
	t.assert_eq(lib.get_visual_tier(), "tier1", "set_visual_tier toggles back to tier1")

	var vis := lib.instantiate_visual("robot_chassis_square10", Vector3(0.254, 0.0286, 0.254), Color.DIM_GRAY)
	t.assert_not_null(vis, "instantiate_visual gracefully renders Tier-0 fallback Node3D")
	if vis != null:
		t.assert_eq(_count_physics_nodes(vis), 0, "visual subtree contains zero physics/collision nodes")
		vis.free()

	var qm := QualityManager.new()
	var def_preset := qm.detect_default_preset()
	t.assert_contains(["low", "medium", "high"], def_preset, "detect_default_preset returns valid preset")
	for preset in ["low", "medium", "high"]:
		var res: Variant = qm.apply_preset(preset)
		t.assert_true(res is Dictionary, "apply_preset returns Dictionary for %s" % preset)
	qm.free()


func _test_arena_builder_geometry_plush_humans_and_tires(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	t.assert_not_null(catalog, "catalog loads")
	if catalog == null:
		return

	var world := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100)
	var layout := ArenaLayoutModel.from_world(world)
	layout.add_item({"id": "H_test", "kind": "human_disc", "cx_in": 38.0, "cy_in": 24.0})

	var arena := ArenaBuilder.new()
	t.tree.root.add_child(arena)
	t.assert_near(arena.get_arena_surface_y(), 0.85, 1e-6, "arena table surface y == 0.85 m")

	arena.rebuild_arena(world, layout, true, true)

	# Table, 4 outer walls, center divider, pit divider, 3 pit boxes, AprilTag post, start flag
	t.assert_not_null(arena.get_table_body(), "table StaticBody3D exists")
	var barriers := arena.get_barrier_bodies()
	t.assert_eq(barriers.size(), 6, "4 outer walls + center divider + pit divider = 6 barrier bodies")
	t.assert_eq(arena.get_pit_box_markers().size(), 3, "3 pit boxes created")
	t.assert_true(arena.get_tag_post_nodes().size() >= 1, "AprilTag signpost created")
	t.assert_not_null(arena.get_flag_post_node(), "start flag post created")
	t.assert_eq(arena.get_human_bodies().size(), 1, "human disc collider created")

	# Verify center divider exact metric coordinate
	var cd_body: StaticBody3D = null
	for b in barriers:
		if b.name == "Barrier_center_divider":
			cd_body = b
			break
	t.assert_not_null(cd_body, "Barrier_center_divider exists")
	if cd_body != null:
		var expected_cd := ArenaBuilder.arena_in_to_world(62.0, 24.0, 0.5)
		t.assert_near(cd_body.position.x, expected_cd.x, 1e-4, "center divider X matches field-v10")
		t.assert_near(cd_body.position.z, expected_cd.z, 1e-4, "center divider Z matches field-v10")

	# Start flag toggle
	arena.set_start_flag_up(false)
	t.assert_false(arena.is_start_flag_up(), "start flag down")
	arena.set_start_flag_up(true)
	t.assert_true(arena.is_start_flag_up(), "start flag up")

	# Movable plush RigidBody3D bodies (mass == 0.20 kg) at exact world obstacle coords
	var plush := arena.get_plush_bodies()
	t.assert_eq(plush.size(), world.obstacles.size(), "plush body count matches world obstacles")
	if plush.size() > 0:
		var p0 := plush[0]
		t.assert_true(p0 is RigidBody3D, "plush obstacle is RigidBody3D")
		t.assert_near(p0.mass, 0.20, 1e-5, "movable plush mass == 0.20 kg")
		t.assert_false(p0.freeze, "movable_plush=true leaves RigidBody3D unfrozen")
		var obs0: Dictionary = world.obstacles[0]
		var exp_obs := ArenaBuilder.arena_in_to_world(float(obs0["cx_in"]), float(obs0["cy_in"]), 2.75)
		t.assert_near(p0.position.x, exp_obs.x, 1e-3, "plush X matches obstacle cx_in")
		t.assert_near(p0.position.z, exp_obs.z, 1e-3, "plush Z matches obstacle cy_in")

	# Real RigidBody3D spare tires (zero welds)
	var red_tire := arena.get_red_tire()
	var blue_tire := arena.get_blue_tire()
	t.assert_not_null(red_tire, "red spare tire spawned")
	t.assert_not_null(blue_tire, "blue spare tire spawned")
	if red_tire != null and blue_tire != null:
		t.assert_true(red_tire is RigidBody3D, "red tire is RigidBody3D")
		t.assert_true(blue_tire is RigidBody3D, "blue tire is RigidBody3D")
		t.assert_near(red_tire.mass, 0.078, 1e-4, "red tire mass == 0.078 kg")
		t.assert_near(blue_tire.mass, 0.078, 1e-4, "blue tire mass == 0.078 kg")
		t.assert_true(red_tire.continuous_cd, "red tire has continuous_cd")
		t.assert_true(blue_tire.continuous_cd, "blue tire has continuous_cd")
		t.assert_eq(_count_nodes_of_type(arena, "Joint3D"), 0, "zero pickup welds (Joint3D) in arena")

	# Switching movable_plush = false converts plush bodies to frozen/static rigid blockers
	arena.rebuild_arena(world, layout, false, true)
	var frozen_plush := arena.get_plush_bodies()
	t.assert_eq(frozen_plush.size(), world.obstacles.size(), "frozen plush count matches")
	for pb in frozen_plush:
		t.assert_true(pb.freeze, "movable_plush=false freezes RigidBody3D")
		t.assert_eq(pb.freeze_mode, RigidBody3D.FREEZE_MODE_STATIC, "frozen plush uses FREEZE_MODE_STATIC")

	# physical_tires = false omits rigid tires
	arena.rebuild_arena(world, layout, true, false)
	t.assert_null(arena.get_red_tire(), "red tire null when physical_tires=false")
	t.assert_null(arena.get_blue_tire(), "blue tire null when physical_tires=false")

	t.tree.root.remove_child(arena)
	arena.free()


func _test_rulebook_visuals_wheel_containment_and_victory_flag(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return
	var base_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)

	var w_single := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100, "single_plush")
	var layout := ArenaLayoutModel.from_world(w_single)
	var arena := ArenaBuilder.new()
	t.tree.root.add_child(arena)
	arena.rebuild_arena(w_single, layout, true, true)

	# 3 west-wall AprilTag plaques (Boxes 1-3) + 6 barrier bodies (with visual black/gray split, zero extra colliders)
	for box_num in [1, 2, 3]:
		t.assert_not_null(arena.find_child("PitWallAprilTag_%d" % box_num, true, false), "west pit-wall AprilTag #%d present" % box_num)
	t.assert_eq(arena.get_barrier_bodies().size(), 6, "wall paint split preserves exact 6 barrier bodies")
	# Active assigned Pit Box floor highlight + west-wall AprilTag bezel match assigned_box across seeds 100..102 (zero extra colliders)
	for test_seed in [100, 101, 102]:
		var w_box := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, test_seed, "single_plush")
		var l_box := ArenaLayoutModel.from_world(w_box)
		arena.rebuild_arena(w_box, l_box, true, true)
		var abox := w_box.assigned_box
		t.assert_eq(arena.get_assigned_pit_box(), abox, "ArenaBuilder tracks assigned Pit Box #%d (seed %d)" % [abox, test_seed])
		for bnum in [1, 2, 3]:
			var pbox := arena.find_child("PitBox_%d" % bnum, true, false) as Node3D
			var plaque := arena.find_child("PitWallAprilTag_%d" % bnum, true, false) as Node3D
			t.assert_not_null(pbox, "PitBox_%d exists (seed %d)" % [bnum, test_seed])
			t.assert_not_null(plaque, "PitWallAprilTag_%d exists (seed %d)" % [bnum, test_seed])
			if pbox != null and plaque != null:
				var accent := pbox.find_child("ActivePitAccentBar", true, false)
				var bezel := plaque.find_child("ActiveTagBezel", true, false)
				if bnum == abox:
					t.assert_not_null(accent, "assigned PitBox_%d has glowing ActivePitAccentBar" % bnum)
					t.assert_not_null(bezel, "assigned PitWallAprilTag_%d has glowing ActiveTagBezel" % bnum)
					t.assert_eq(_count_physics_nodes(pbox), 0, "PitBox_%d highlight is visual-only" % bnum)
					t.assert_eq(_count_physics_nodes(plaque), 0, "PitWallAprilTag_%d bezel is visual-only" % bnum)
				else:
					t.assert_null(accent, "unassigned PitBox_%d omits ActivePitAccentBar" % bnum)
					t.assert_null(bezel, "unassigned PitWallAprilTag_%d omits ActiveTagBezel" % bnum)
	arena.rebuild_arena(w_single, layout, true, true)
	# Wave 22: Active Pit Box transitions cyan (TARGET #N) -> emerald (PARKED #N) on >75% parking lock and resets cleanly
	var abox0 := arena.get_assigned_pit_box()
	var active_pbox := arena.find_child("PitBox_%d" % abox0, true, false) as Node3D
	t.assert_not_null(active_pbox, "assigned PitBox_%d found for park-glow test" % abox0)
	if active_pbox != null:
		var zlbl := active_pbox.find_child("ZoneLabel", true, false) as Label3D
		var accent_mi := active_pbox.find_child("ActivePitAccentBar", true, false) as MeshInstance3D
		t.assert_false(arena.is_active_pit_box_parked(), "assigned Pit Box starts unparked (TARGET)")
		if zlbl != null:
			t.assert_eq(zlbl.text, "TARGET #%d" % abox0, "unparked Pit Box label says TARGET #N")
		arena.set_active_pit_box_parked(true)
		t.assert_true(arena.is_active_pit_box_parked(), "set_active_pit_box_parked(true) marks box parked")
		if zlbl != null:
			t.assert_eq(zlbl.text, "PARKED #%d" % abox0, "parked Pit Box label transitions to PARKED #N")
		if accent_mi != null and accent_mi.material_override is StandardMaterial3D:
			var am := accent_mi.material_override as StandardMaterial3D
			t.assert_gt(am.emission.g, am.emission.b, "parked Pit Box accent glows emerald (g > b)")
		arena.set_active_pit_box_parked(false)
		t.assert_false(arena.is_active_pit_box_parked(), "set_active_pit_box_parked(false) restores unparked state")
		if zlbl != null:
			t.assert_eq(zlbl.text, "TARGET #%d" % abox0, "unparked Pit Box label restores TARGET #N")
		if accent_mi != null and accent_mi.material_override is StandardMaterial3D:
			var am2 := accent_mi.material_override as StandardMaterial3D
			t.assert_gt(am2.emission.b, am2.emission.g, "restored Pit Box accent glows cyan (b > g)")
	var plush_bodies := arena.get_plush_bodies()
	t.assert_eq(plush_bodies.size(), 3, "single_plush spawns 3 RigidBody3D obstacles")
	if not plush_bodies.is_empty():
		var p_cs := plush_bodies[0].get_child(0) as CollisionShape3D
		var p_box := p_cs.shape as BoxShape3D
		t.assert_near(p_box.size.x, 5.0 * 0.0254, 1e-4, "single_plush collider X == 5.0 in")
		t.assert_near(p_box.size.y, 4.0 * 0.0254, 1e-4, "single_plush collider Y == 4.0 in")
		t.assert_near(p_box.size.z, 4.2 * 0.0254, 1e-4, "single_plush collider Z == 4.2 in")

	# Wheel ground-contact spheres stay strictly within the 10.0 in (0.127 m half-width) chassis envelope
	var robot := RobotRig3D.new()
	t.tree.root.add_child(robot)
	var cfg := RobotConfig.default_config(catalog)
	robot.rebuild_from_config(cfg, Vector3(19.479, 39.0, 0.0), arena.get_arena_surface_y())
	for cs in robot.get_chassis_collision_shapes():
		if cs.name.begins_with("Col_Wheel_"):
			var sp := cs.shape as SphereShape3D
			t.assert_not_null(sp, "%s uses SphereShape3D" % cs.name)
			if sp != null:
				var max_z := absf(cs.position.z) + sp.radius
				t.assert_true(max_z <= 0.127 + 1e-5, "%s stays inside 10 in chassis half-width (max_z=%.4f m <= 0.127 m)" % [cs.name, max_z])

	# Visual-only school victory flag raises smoothly without adding any physics colliders
	var flag_pivot := robot.find_child("VictoryFlagPivot", true, false) as Node3D
	t.assert_not_null(flag_pivot, "RobotRig3D builds VictoryFlagPivot")
	if flag_pivot != null:
		t.assert_eq(_count_physics_nodes(flag_pivot), 0, "VictoryFlagPivot contains zero physics nodes")
		t.assert_false(robot.is_victory_flag_up(), "victory flag starts stowed")
		robot.set_victory_flag_up(true)
		t.assert_true(robot.is_victory_flag_up(), "victory flag state updates to up")
		for _i in range(60):
			robot.apply_drive_command(0.0, 0.0, 0.045, 0.0, 1.0 / 120.0)
		t.assert_near(flag_pivot.rotation.z, 0.0, 0.05, "victory flag animates to vertical upright")

	t.tree.root.remove_child(robot)
	robot.free()
	t.tree.root.remove_child(arena)
	arena.free()
	var end_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)
	t.assert_eq(int(end_orphans), int(base_orphans), "rulebook visuals & victory flag test leaks zero orphan nodes")


func _test_arena_rebuild_zero_leaks_and_variants(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return
	var base_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)
	var arena := ArenaBuilder.new()
	t.tree.root.add_child(arena)

	var variant_world := RulesetWorld.build(catalog, "world-cw-line-sq-adv-align", "v3_1x2_on_edge_actual", 0.75, 105)
	var variant_layout := ArenaLayoutModel.from_world(variant_world)
	arena.rebuild_arena(variant_world, variant_layout, true, true)

	var cd_body: StaticBody3D = null
	for b in arena.get_barrier_bodies():
		if b.name == "Barrier_center_divider":
			cd_body = b
			break
	t.assert_not_null(cd_body, "v3_1x2_on_edge_actual Barrier_center_divider exists")
	if cd_body != null:
		var cs := cd_body.get_child(0) as CollisionShape3D
		var box := cs.shape as BoxShape3D
		t.assert_near(box.size.z, 0.75 * 0.0254, 1e-5, "center divider width matches 0.75 in")
		t.assert_near(box.size.y, 1.5 * 0.0254, 1e-5, "center divider height matches 1.5 in")

	# QualityManager integration with ArenaBuilder
	var qm := QualityManager.new()
	t.tree.root.add_child(qm)
	qm.apply_preset("low", null, null, arena)
	t.assert_false(arena.get_sun_light().shadow_enabled, "low preset disables sun shadows on arena")
	var bench := arena.find_child("Detail_LabWorkbench", true, false) as Node3D
	t.assert_not_null(bench, "Detail_LabWorkbench detail prop exists")
	if bench != null:
		t.assert_false(bench.visible, "low preset hides quality_detail_prop nodes")
	qm.apply_preset("high", null, null, arena)
	t.assert_true(arena.get_sun_light().shadow_enabled, "high preset enables sun shadows on arena")
	if bench != null:
		t.assert_true(bench.visible, "high preset shows quality_detail_prop nodes")

	# Tier-0 vs Tier-1 rebuild preserves collider count identically and leaks zero nodes
	var col_before := _count_nodes_of_type(arena, "CollisionShape3D")
	arena.set_visual_tier("tier0")
	var col_t0 := _count_nodes_of_type(arena, "CollisionShape3D")
	arena.set_visual_tier("tier1")
	var col_t1 := _count_nodes_of_type(arena, "CollisionShape3D")
	t.assert_eq(col_t0, col_before, "tier0 preserves Jolt CollisionShape3D count")
	t.assert_eq(col_t1, col_before, "tier1 preserves Jolt CollisionShape3D count")

	t.tree.root.remove_child(qm)
	qm.free()
	t.tree.root.remove_child(arena)
	arena.free()
	var end_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)
	t.assert_eq(int(end_orphans), int(base_orphans), "zero orphan nodes leaked across arena rebuilds and quality sweeps")


func _test_robot_modular_rebuild_zero_leaks(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return

	var robot := RobotRig3D.new()
	t.tree.root.add_child(robot)
	var spawn := Vector3(19.479, 39.0, 0.0)
	var base_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)

	var configs := [
		{"chassis_id": "square_10in", "mechanism_id": "fork_and_54mm_gate"},
		{"chassis_id": "round_10in", "mechanism_id": "fork_and_54mm_gate"},
		{"chassis_id": "round_10in", "mechanism_id": "compliant_roller_scoop"},
		{"chassis_id": "square_10in", "mechanism_id": "none_race_only"},
		{"chassis_id": "square_10in", "mechanism_id": "fork_and_54mm_gate"},
	]

	for patch in configs:
		var cfg := RobotConfig.default_config(catalog)
		var res := cfg.apply_patch(patch)
		t.assert_true(bool(res.get("ok", false)), "patch %s valid" % str(patch))
		robot.rebuild_from_config(cfg, spawn, 0.85)

		t.assert_near(robot.mass, cfg.get_total_mass_kg(), 1e-4, "Jolt mass matches config for %s" % str(patch))
		var shapes := robot.get_chassis_collision_shapes()
		t.assert_gt(shapes.size(), 0, "chassis has collision shapes")
		if cfg.chassis_shape == "round":
			var has_cyl := false
			for cs in shapes:
				if cs.shape is CylinderShape3D:
					has_cyl = true
			t.assert_true(has_cyl, "round_10in creates CylinderShape3D collider")
		else:
			var has_box := false
			for cs in shapes:
				if cs.shape is BoxShape3D:
					has_box = true
			t.assert_true(has_box, "square_10in creates BoxShape3D collider")

		var parts := robot.get_part_nodes()
		if cfg.mechanism_id == "fork_and_54mm_gate":
			t.assert_true(parts.has("gate"), "fork_and_54mm_gate has gate node")
			t.assert_true(parts.has("forks"), "fork_and_54mm_gate has forks node")
		elif cfg.mechanism_id == "compliant_roller_scoop":
			t.assert_true(parts.has("roller_scoop"), "compliant_roller_scoop has roller_scoop node")
			t.assert_false(parts.has("gate"), "compliant_roller_scoop has no 54mm gate node")
		else:
			t.assert_false(parts.has("forks"), "none_race_only has no forks node")
			t.assert_false(parts.has("gate"), "none_race_only has no gate node")
			t.assert_false(parts.has("roller_scoop"), "none_race_only has no roller_scoop node")

	var end_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)
	t.assert_eq(int(end_orphans), int(base_orphans), "zero orphan nodes leaked across modular rebuilds")

	# Onboard camera anchor at +4.5 in forward
	var cam_anchor := robot.get_onboard_camera_anchor()
	t.assert_not_null(cam_anchor, "onboard camera anchor exists")
	if cam_anchor != null:
		t.assert_near(cam_anchor.position.x, 4.5 * 0.0254, 1e-4, "onboard cam at +4.5 in forward")

	# EKF ghost & drive command snapshot sanity
	robot.update_ekf_ghost(Vector3(25.0, 15.0, PI * 0.5), true)
	robot.apply_drive_command(0.5, 0.2, 0.010, 0.75, 0.5)
	var snap := robot.get_state_snapshot()
	t.assert_true(snap.has("pose_in"), "snapshot has pose_in")
	t.assert_true(snap.has("wall_contact"), "snapshot has wall_contact")
	t.assert_true(snap.has("vehicle_contact"), "snapshot has vehicle_contact")
	t.assert_true(snap.has("human_contact"), "snapshot has human_contact")
	t.assert_true(snap.has("red_tire_contact"), "snapshot has red_tire_contact")
	t.assert_true(snap.has("blue_tire_contact"), "snapshot has blue_tire_contact")
	t.assert_gt(float(snap.get("gate_open", 0.0)), 0.5, "gate_open advances continuously")
	t.assert_lt(float(snap.get("lift_height_m", 1.0)), 0.045, "lift_height_m lowers continuously")

	t.tree.root.remove_child(robot)
	robot.free()


func _test_visual_wheel_motor_hub_aabbs(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return
	var robot := RobotRig3D.new()
	t.tree.root.add_child(robot)
	var arena_y := 0.85

	for wheel_id in ["80mm_rubber", "60mm_high_grip", "90mm_wide"]:
		var cfg := RobotConfig.default_config(catalog)
		cfg.apply_patch({"wheel_id": wheel_id})
		robot.rebuild_from_config(cfg, Vector3(48.0, 24.0, 0.0), arena_y)
		var wheel_r := (cfg.wheel_diameter_mm * 0.5) * 0.001
		var parts := robot.get_part_nodes()

		for pname in ["wheel_left", "wheel_right", "hub_left", "hub_right", "motor_left", "motor_right"]:
			t.assert_true(parts.has(pname), "%s exists for %s" % [pname, wheel_id])
			var aabb := _world_aabb_of_subtree(parts[pname] as Node3D)
			t.assert_true(aabb.position.y >= arena_y - 0.002, "%s min_y >= arena_y - 2mm (%s)" % [pname, wheel_id])
			if pname.begins_with("wheel_"):
				t.assert_near(aabb.position.y, arena_y, 0.002, "%s bottom sits flush on arena surface (%s)" % [pname, wheel_id])
				t.assert_near(aabb.get_center().y, arena_y + wheel_r, 0.002, "%s centered at wheel_r (%s)" % [pname, wheel_id])
			else:
				t.assert_near(aabb.get_center().y, arena_y + wheel_r, 0.002, "%s centered vertically on axle (%s)" % [pname, wheel_id])

		var wl := _world_aabb_of_subtree(parts["wheel_left"] as Node3D)
		var wr := _world_aabb_of_subtree(parts["wheel_right"] as Node3D)
		var hl := _world_aabb_of_subtree(parts["hub_left"] as Node3D)
		var hr := _world_aabb_of_subtree(parts["hub_right"] as Node3D)
		var ml := _world_aabb_of_subtree(parts["motor_left"] as Node3D)
		var mr := _world_aabb_of_subtree(parts["motor_right"] as Node3D)

		t.assert_near(wl.get_center().z + wr.get_center().z, 0.0, 1e-4, "wheels symmetric about Z=0 (%s)" % wheel_id)
		t.assert_near(hl.get_center().z + hr.get_center().z, 0.0, 1e-4, "hubs symmetric about Z=0 (%s)" % wheel_id)
		t.assert_near(ml.get_center().z + mr.get_center().z, 0.0, 1e-4, "motors symmetric about Z=0 (%s)" % wheel_id)
		t.assert_lt(absf(ml.get_center().z), absf(wl.get_center().z), "left motor inboard of left wheel (%s)" % wheel_id)
		t.assert_lt(absf(mr.get_center().z), absf(wr.get_center().z), "right motor inboard of right wheel (%s)" % wheel_id)

	t.tree.root.remove_child(robot)
	robot.free()


func _test_lifted_tire_clearance_and_spawn_datum(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return
	var world := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100)
	var layout := ArenaLayoutModel.from_world(world)
	var arena := ArenaBuilder.new()
	t.tree.root.add_child(arena)
	arena.rebuild_arena(world, layout, true, true)

	var robot := RobotRig3D.new()
	t.tree.root.add_child(robot)
	var arena_y := arena.get_arena_surface_y()
	var spawn_pose := Vector3(19.479, 39.0, 0.0)

	# Verify red tire spawn sits strictly above tine top (including +2 mm carriage base offset)
	var default_cfg := RobotConfig.default_config(catalog)
	robot.rebuild_from_config(default_cfg, spawn_pose, arena_y)
	var tine_top_y := arena_y + RobotRig3D.FORK_CARRY_LIFT_M + RobotRig3D.CARRIAGE_BASE_Y_M + RobotRig3D.FORK_TINE_THICKNESS_M
	var red_tire := arena.get_red_tire()
	t.assert_not_null(red_tire, "red tire exists")
	if red_tire != null:
		var red_bottom_y := red_tire.global_position.y - 0.5 * ArenaBuilder.TIRE_THICKNESS_M
		t.assert_gt(red_bottom_y, tine_top_y, "initial red tire bottom strictly above tine top")
	var pocket_xf := robot.get_tire_pocket_transform()
	t.assert_gt(pocket_xf.origin.y - 0.5 * ArenaBuilder.TIRE_THICKNESS_M, tine_top_y, "get_tire_pocket_transform bottom strictly above tine top")

	# Verify zero chassis collider overlap across lift = 0.045 m, 0.050 m, and 0.120 m max lift
	for patch in [
		{"chassis_id": "square_10in", "mechanism_id": "fork_and_54mm_gate"},
		{"chassis_id": "round_10in", "mechanism_id": "fork_and_54mm_gate"},
		{"chassis_id": "square_10in", "mechanism_id": "compliant_roller_scoop"},
		{"chassis_id": "round_10in", "mechanism_id": "compliant_roller_scoop"},
	]:
		var cfg := RobotConfig.default_config(catalog)
		cfg.apply_patch(patch)
		robot.rebuild_from_config(cfg, spawn_pose, arena_y)
		for lift_h in [0.045, 0.050, 0.120]:
			t.assert_false(
				_tire_overlaps_any_chassis_collider(robot, lift_h),
				"no tire-vs-chassis overlap at lift=%.3f m for %s" % [lift_h, str(patch)]
			)

	t.tree.root.remove_child(robot)
	robot.free()
	t.tree.root.remove_child(arena)
	arena.free()


func _test_exploded_assembly_and_sizing_box(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return
	var cfg := RobotConfig.default_config(catalog)
	var robot := RobotRig3D.new()
	t.tree.root.add_child(robot)
	robot.rebuild_from_config(cfg, Vector3(19.479, 39.0, 0.0), 0.85)

	var key_parts := ["deck", "motor_left", "wheel_left", "mast", "forks", "gate"]
	var zero_positions := {}
	var parts := robot.get_part_nodes()
	for pname in key_parts:
		t.assert_true(parts.has(pname), "part '%s' exists" % pname)
		if parts.has(pname):
			zero_positions[pname] = (parts[pname] as Node3D).position

	robot.set_exploded_factor(1.0)
	parts = robot.get_part_nodes()
	for pname in key_parts:
		if parts.has(pname) and zero_positions.has(pname):
			var moved_dist := ((parts[pname] as Node3D).position as Vector3).distance_to(zero_positions[pname] as Vector3)
			t.assert_gt(moved_dist, 0.015, "exploded factor 1.0 separates part '%s'" % pname)

	robot.set_exploded_factor(0.0)
	parts = robot.get_part_nodes()
	for pname in key_parts:
		if parts.has(pname) and zero_positions.has(pname):
			var restore_dist := ((parts[pname] as Node3D).position as Vector3).distance_to(zero_positions[pname] as Vector3)
			t.assert_near(restore_dist, 0.0, 1e-6, "exploded factor 0.0 restores zero-datum for '%s'" % pname)

	# 10 in (0.254 m) sizing box toggle
	robot.set_sizing_box_visible(true)
	t.assert_true(robot.is_sizing_box_visible(), "sizing box visible when toggled true")
	var sbox := robot.get_node_or_null("SizingBox") as Node3D
	t.assert_not_null(sbox, "SizingBox node exists")
	if sbox != null:
		t.assert_true(sbox.visible, "SizingBox node visible")
		var sz: Vector3 = sbox.get_meta("sizing_box_m", Vector3.ZERO)
		t.assert_near(sz.x, 0.254, 1e-5, "sizing box X == 0.254 m")
		t.assert_near(sz.y, 0.254, 1e-5, "sizing box Y == 0.254 m")
		t.assert_near(sz.z, 0.254, 1e-5, "sizing box Z == 0.254 m")
	robot.set_sizing_box_visible(false)
	t.assert_false(robot.is_sizing_box_visible(), "sizing box hidden when toggled false")

	t.tree.root.remove_child(robot)
	robot.free()


func _test_jolt_physics_drive_contacts_and_tire_exchange(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return
	var world := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100)
	var layout := ArenaLayoutModel.from_world(world)
	layout.add_item({"id": "H_drive_test", "kind": "human_disc", "cx_in": 40.0, "cy_in": 39.0})

	var arena := ArenaBuilder.new()
	t.tree.root.add_child(arena)
	arena.rebuild_arena(world, layout, true, true)

	var cfg := RobotConfig.default_config(catalog)
	var robot := RobotRig3D.new()
	t.tree.root.add_child(robot)
	robot.set_arena_refs(arena)
	var start_pose := Vector3(19.479, 39.0, 0.0)
	robot.rebuild_from_config(cfg, start_pose, arena.get_arena_surface_y())
	arena.seat_red_tire_on_robot(robot)

	var dt := 1.0 / 120.0
	# 1. Settle and drive forward carrying red tire on forks (zero weld)
	for _i in range(10):
		robot.apply_drive_command(0.0, 0.0, 0.045, 0.0, dt)
		await t.tree.physics_frame
	var s_init := robot.get_state_snapshot()
	t.assert_true(bool(s_init.get("red_tire_contact", false)), "red tire rests in contact with forks")
	t.assert_true(bool(s_init.get("red_tire_carried", false)), "red tire carried at start")
	t.assert_lt(float(s_init.get("tilt_deg", 99.0)), 3.0, "robot sits level on table")

	for _i in range(60):
		robot.apply_drive_command(0.8, 0.0, 0.045, 0.0, dt)
		await t.tree.physics_frame
	var s_drive := robot.get_state_snapshot()
	var pose_drive: Vector3 = s_drive.get("pose_in", Vector3.ZERO)
	t.assert_gt(pose_drive.x, start_pose.x + 2.0, "Jolt wheel forces drive robot forward")
	t.assert_true(bool(s_drive.get("red_tire_carried", false)), "red tire stays carried during drive without weld")

	# 2. Lower lift, open continuous 54 mm gate, and reverse -> red tire left on floor
	for _i in range(80):
		robot.apply_drive_command(0.0, 0.0, 0.0, 1.0, dt)
		await t.tree.physics_frame
	for _i in range(60):
		robot.apply_drive_command(-0.6, 0.0, 0.0, 1.0, dt)
		await t.tree.physics_frame
	var s_drop := robot.get_state_snapshot()
	t.assert_false(bool(s_drop.get("red_tire_carried", true)), "red tire released after gate open + lower + back-off")
	t.assert_lt(float(s_drop.get("red_tire_height_m", 1.0)), 0.020, "dropped red tire rests on arena surface")

	# 3. Blue tire acquisition from pit rails (zero weld)
	var box := world.get_pit_box(world.assigned_box)
	var blue_pos := Vector2(float(box["x0"]) + 4.5, 0.5 * (float(box["y0"]) + float(box["y1"])) - 2.0)
	var approach_pose := Vector3(blue_pos.x + 6.5, blue_pos.y, PI)
	robot.rebuild_from_config(cfg, approach_pose, arena.get_arena_surface_y())
	for _i in range(5):
		robot.apply_drive_command(0.0, 0.0, 0.004, 1.0, dt)
		await t.tree.physics_frame
	# Drive onto blue tire on rails with forks at 4 mm and gate open
	for _i in range(85):
		var cur_snap := robot.get_state_snapshot()
		if bool(cur_snap.get("blue_tire_in_intake", false)):
			break
		robot.apply_drive_command(0.45, 0.0, 0.004, 1.0, dt)
		await t.tree.physics_frame
	for _i in range(55):
		robot.apply_drive_command(0.0, 0.0, 0.004, 0.0, dt)
		await t.tree.physics_frame
	for _i in range(65):
		robot.apply_drive_command(0.0, 0.0, 0.050, 0.0, dt)
		await t.tree.physics_frame
	var s_blue := robot.get_state_snapshot()
	t.assert_true(bool(s_blue.get("blue_tire_contact", false)), "blue tire in physical contact with forks/gate")
	t.assert_true(bool(s_blue.get("blue_tire_carried", false)), "blue tire physically lifted & carried")
	t.assert_gt(float(s_blue.get("blue_tire_height_m", 0.0)), 0.030, "blue tire lifted clear of rails")
	t.assert_eq(int(s_blue.get("blue_tire_source_box", 0)), world.assigned_box, "blue tire source box recorded")

	# 4. Human contact flag check
	robot.rebuild_from_config(cfg, Vector3(31.0, 39.0, 0.0), arena.get_arena_surface_y())
	var saw_human := false
	for _i in range(90):
		robot.apply_drive_command(0.7, 0.0, 0.045, 0.0, dt)
		await t.tree.physics_frame
		if bool(robot.get_state_snapshot().get("human_contact", false)):
			saw_human = true
			break
	t.assert_true(saw_human, "contacting 10 in human disc sets human_contact == true")

	# 5. Wall contact flag check: 0.5 in clearance must NOT trigger speculative wall_contact, actual touch must
	robot.rebuild_from_config(cfg, Vector3(50.0, 41.5, 0.0), arena.get_arena_surface_y())
	for _i in range(4):
		robot.apply_drive_command(0.0, 0.0, 0.045, 0.0, dt)
		await t.tree.physics_frame
	t.assert_false(bool(robot.get_state_snapshot().get("wall_contact", true)), "0.5 in air gap from north wall does not trigger speculative wall_contact")

	# 5a. Gray racecourse north wall (x=50 > 28 in): triggers wall_contact, NOT pit_wall_contact
	robot.rebuild_from_config(cfg, Vector3(50.0, 41.5, PI * 0.5), arena.get_arena_surface_y())
	var saw_gray_wall := false
	var saw_pit_on_gray := false
	for _i in range(70):
		robot.apply_drive_command(0.8, 0.0, 0.045, 0.0, dt)
		await t.tree.physics_frame
		var s_gw := robot.get_state_snapshot()
		if bool(s_gw.get("wall_contact", false)):
			saw_gray_wall = true
			saw_pit_on_gray = bool(s_gw.get("pit_wall_contact", false))
			break
	t.assert_true(saw_gray_wall, "contacting gray racecourse wall (x>28 in) sets wall_contact == true")
	t.assert_false(saw_pit_on_gray, "contacting gray racecourse wall keeps pit_wall_contact == false")

	# 5b. Black pit-area north wall (x=19 <= 28 in): triggers pit_wall_contact, NOT gray wall_contact (GM2 V3.1 §3.6)
	robot.rebuild_from_config(cfg, Vector3(19.0, 41.5, PI * 0.5), arena.get_arena_surface_y())
	var saw_pit_wall := false
	var saw_gray_on_pit := false
	for _i in range(70):
		robot.apply_drive_command(0.8, 0.0, 0.045, 0.0, dt)
		await t.tree.physics_frame
		var s_pw := robot.get_state_snapshot()
		if bool(s_pw.get("pit_wall_contact", false)):
			saw_pit_wall = true
			saw_gray_on_pit = bool(s_pw.get("wall_contact", false))
			break
	t.assert_true(saw_pit_wall, "contacting black pit wall (x<=28 in) sets pit_wall_contact == true")
	t.assert_false(saw_gray_on_pit, "contacting black pit wall does not penalize gray wall_contact")

	# 6. Movable plush vs frozen plush physical interaction
	var plush_list := arena.get_plush_bodies()
	if not plush_list.is_empty():
		var obs0: Dictionary = world.obstacles[0]
		var target_plush := plush_list[0]
		var p_before := target_plush.global_position
		robot.rebuild_from_config(cfg, Vector3(float(obs0["cx_in"]) - 9.5, float(obs0["cy_in"]), 0.0), arena.get_arena_surface_y())
		var saw_plush := false
		for _i in range(80):
			robot.apply_drive_command(0.9, 0.0, 0.045, 0.0, dt)
			await t.tree.physics_frame
			if bool(robot.get_state_snapshot().get("vehicle_contact", false)):
				saw_plush = true
		t.assert_true(saw_plush, "hitting movable plush sets vehicle_contact == true")
		t.assert_gt(target_plush.global_position.distance_to(p_before), 0.005, "movable_plush=true physically displaces plush")

		# Frozen plush resists displacement
		arena.rebuild_arena(world, layout, false, false)
		var frozen_plush := arena.get_plush_bodies()[0]
		var fp_before := frozen_plush.global_position
		robot.rebuild_from_config(cfg, Vector3(float(obs0["cx_in"]) - 9.5, float(obs0["cy_in"]), 0.0), arena.get_arena_surface_y())
		var saw_frozen := false
		for _i in range(80):
			robot.apply_drive_command(0.9, 0.0, 0.045, 0.0, dt)
			await t.tree.physics_frame
			if bool(robot.get_state_snapshot().get("vehicle_contact", false)):
				saw_frozen = true
		t.assert_true(saw_frozen, "hitting frozen plush sets vehicle_contact == true")
		t.assert_lt(frozen_plush.global_position.distance_to(fp_before), 0.001, "movable_plush=false keeps plush stationary")

	# 7. compliant_roller_scoop & none_race_only Jolt drive sanity
	var scoop_cfg := RobotConfig.default_config(catalog)
	scoop_cfg.apply_patch({"chassis_id": "round_10in", "mechanism_id": "compliant_roller_scoop"})
	arena.rebuild_arena(world, layout, true, true)
	robot.rebuild_from_config(scoop_cfg, start_pose, arena.get_arena_surface_y())
	arena.seat_red_tire_on_robot(robot)
	for _i in range(40):
		robot.apply_drive_command(0.7, 0.2, 0.045, 0.0, dt)
		await t.tree.physics_frame
	var s_scoop := robot.get_state_snapshot()
	t.assert_true(bool(s_scoop.get("red_tire_carried", false)), "compliant_roller_scoop retains red tire while driving")

	var race_cfg := RobotConfig.default_config(catalog)
	race_cfg.apply_patch({"mechanism_id": "none_race_only"})
	robot.rebuild_from_config(race_cfg, start_pose, arena.get_arena_surface_y())
	for _i in range(25):
		robot.apply_drive_command(0.8, 0.0, 0.045, 1.0, dt)
		await t.tree.physics_frame
	var s_race := robot.get_state_snapshot()
	t.assert_near(float(s_race.get("lift_height_m", 9.0)), 0.0, 1e-5, "none_race_only keeps lift_height_m == 0.0")
	t.assert_gt(float((s_race["pose_in"] as Vector3).x), start_pose.x + 0.3, "none_race_only drives cleanly")

	t.tree.root.remove_child(robot)
	robot.free()
	t.tree.root.remove_child(arena)
	arena.free()


func _test_front_divider_blocking_and_pit_rail_clearance(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return
	var world := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100)
	var layout := ArenaLayoutModel.from_world(world)
	var arena := ArenaBuilder.new()
	t.tree.root.add_child(arena)
	arena.rebuild_arena(world, layout, true, true)

	var cfg := RobotConfig.default_config(catalog)
	var robot := RobotRig3D.new()
	t.tree.root.add_child(robot)
	robot.set_arena_refs(arena)

	var dt := 1.0 / 120.0
	# 1. Dead-center collision against 1.0 in east end of center divider (x = 80.0 in, y = 24.0 in)
	robot.rebuild_from_config(cfg, Vector3(88.5, 24.0, PI), arena.get_arena_surface_y())
	var saw_divider_hit := false
	for _i in range(90):
		robot.apply_drive_command(0.85, 0.0, 0.045, 0.0, dt)
		await t.tree.physics_frame
		if bool(robot.get_state_snapshot().get("wall_contact", false)):
			saw_divider_hit = true
	var snap_div := robot.get_state_snapshot()
	var pose_div: Vector3 = snap_div.get("pose_in", Vector3.ZERO)
	t.assert_true(saw_divider_hit, "dead-center front nose contact with 1.0 in center divider triggers wall_contact")
	t.assert_gt(pose_div.x, 84.7, "1.0 in divider blocked cleanly at front nose without penetrating chassis (x=%.3f)" % pose_div.x)

	# 2. Straddling 14 mm pit rails cleanly with forks at 4 mm and gate open (stop clear of west wall x=1.0)
	var box := world.get_pit_box(1)
	var rail_y := 0.5 * (float(box["y0"]) + float(box["y1"])) - 2.0
	robot.rebuild_from_config(cfg, Vector3(12.5, rail_y, PI), arena.get_arena_surface_y())
	for _i in range(5):
		robot.apply_drive_command(0.0, 0.0, 0.004, 1.0, dt)
		await t.tree.physics_frame
	var hit_rail_or_wall := false
	for _i in range(70):
		var cur_pose: Vector3 = robot.get_state_snapshot()["pose_in"]
		if cur_pose.x <= 7.8:
			break
		robot.apply_drive_command(0.55, 0.0, 0.004, 1.0, dt)
		await t.tree.physics_frame
		var cur_snap := robot.get_state_snapshot()
		if bool(cur_snap.get("wall_contact", false)):
			hit_rail_or_wall = true
		for cb in robot.get_physical_colliding_bodies():
			if str(cb.get_meta("arena_kind", "")) == "pit_rail":
				hit_rail_or_wall = true
	var snap_rail := robot.get_state_snapshot()
	var pose_rail: Vector3 = snap_rail.get("pose_in", Vector3.ZERO)
	t.assert_lt(pose_rail.x, 8.8, "robot straddles 14 mm pit rails smoothly (x=%.3f)" % pose_rail.x)
	t.assert_false(hit_rail_or_wall, "straddling 14 mm pit rails triggers neither rail nor wall contact")
	t.assert_lt(float(snap_rail.get("tilt_deg", 99.0)), 3.0, "robot stays level while straddling 14 mm pit rails")

	t.tree.root.remove_child(robot)
	robot.free()
	t.tree.root.remove_child(arena)
	arena.free()


func _test_main_scene_loads(t: TestHarness) -> void:
	var packed := ResourceLoader.load("res://scenes/main.tscn") as PackedScene
	t.assert_not_null(packed, "scenes/main.tscn loads cleanly")
	if packed != null:
		var base_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)
		var inst := packed.instantiate()
		t.assert_not_null(inst, "scenes/main.tscn instantiates")
		if inst != null:
			t.tree.root.add_child(inst)
			for _i in range(6):
				await t.tree.physics_frame
			var arena_node := inst.get_node_or_null("ArenaBuilder") as ArenaBuilder
			var robot_node := inst.get_node_or_null("RobotRig3D") as RobotRig3D
			var qm_node := inst.get_node_or_null("QualityManager") as QualityManager
			t.assert_not_null(arena_node, "main.tscn contains ArenaBuilder")
			t.assert_not_null(robot_node, "main.tscn contains RobotRig3D")
			t.assert_not_null(qm_node, "main.tscn contains QualityManager")
			if robot_node != null:
				var snap := robot_node.get_state_snapshot()
				t.assert_true(bool(snap.get("red_tire_carried", false)), "main.tscn robot starts carrying red tire on forks")
				t.assert_lt(float(snap.get("tilt_deg", 99.0)), 3.0, "main.tscn robot settles flat on table")
				var ldf: Variant = snap.get("last_drive_forces", {})
				t.assert_true(ldf is Dictionary and not (ldf as Dictionary).is_empty(), "main.tscn drivetrain populates last_drive_forces")
				t.assert_true(is_finite(float((ldf as Dictionary).get("slip_ratio", INF))), "main.tscn drivetrain exposes finite slip_ratio")
				t.assert_true(float(snap.get("thermal_delta_t_c", -1.0)) >= 0.0, "main.tscn drivetrain exposes non-negative thermal_delta_t_c")
				t.assert_true(float(snap.get("energy_mwh", -1.0)) >= 0.0, "main.tscn drivetrain exposes non-negative energy_mwh")
			var boot_diag: Dictionary = inst.get_diagnostics()
			t.assert_true(bool(boot_diag.get("pit_fixture_enabled", false)), "main.tscn boot default: pit_fixture_enabled == true")
			t.assert_near(float(boot_diag.get("tire_mass_g", 0.0)), 78.0, 0.11, "main.tscn boot default: tire_mass_g == 78.0")
			t.assert_near(float(boot_diag.get("g02_tolerance_in", -1.0)), 0.0, 1e-4, "main.tscn boot default: g02_tolerance_in == 0.0")
			t.assert_false(bool(boot_diag.get("audio_enabled", true)), "main.tscn boot default: audio_enabled == false")
			t.assert_false(bool(boot_diag.get("sensed_rl_enabled", true)), "main.tscn boot default: sensed_rl_enabled == false")
			t.assert_false(bool(boot_diag.get("adaptive_fps_governor", true)), "main.tscn boot default: adaptive_fps_governor == false")
			t.assert_false(bool(boot_diag.get("vault_auto_restored", true)), "main.tscn boot default: vault_auto_restored == false")
			t.tree.root.remove_child(inst)
			inst.free()
			var end_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)
			t.assert_eq(int(end_orphans), int(base_orphans), "main.tscn cleanup leaks zero orphan nodes")


func _test_live_mission_progress_seed_100(t: TestHarness) -> void:
	var packed := ResourceLoader.load("res://scenes/main.tscn") as PackedScene
	t.assert_not_null(packed, "scenes/main.tscn loads for live regression")
	if packed == null:
		return
	var base_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)
	var inst := packed.instantiate()
	t.assert_not_null(inst, "scenes/main.tscn instantiates for live regression")
	if inst == null:
		return
	t.tree.root.add_child(inst)

	var has_prev_sample := false
	var last_sample_pos := Vector2.ZERO
	var cur_still_s := 0.0
	var longest_still_s := 0.0
	for frame_idx in range(1, 3601):
		await t.tree.physics_frame
		if frame_idx % 120 == 0:
			var cur_phase := str(inst._mission._phase)
			if cur_phase in MissionController.DRIVE_PHASES:
				var snap_s: Dictionary = inst.robot_rig.get_state_snapshot()
				var pose_s: Vector3 = snap_s.get("pose_in", Vector3.ZERO)
				var pos_s := Vector2(pose_s.x, pose_s.y)
				if has_prev_sample:
					if pos_s.distance_to(last_sample_pos) < 1.0:
						cur_still_s += 1.0
						if cur_still_s > longest_still_s:
							longest_still_s = cur_still_s
					else:
						cur_still_s = 0.0
				last_sample_pos = pos_s
				has_prev_sample = true
			else:
				cur_still_s = 0.0
				has_prev_sample = false

	var phase := str(inst._mission._phase)
	var stop_reason := str(inst._mission._stop_reason)
	var odo_m := float(inst._mission._odometry_m)
	t.assert_lt(longest_still_s, 10.0, "seed 100 live 30 s run does not freeze silently (longest_still_s=%.1f)" % longest_still_s)
	if phase == "STOPPED":
		t.assert_false(stop_reason.is_empty(), "if seed 100 enters STOPPED, stop_reason is non-empty")
	t.assert_gt(odo_m, 3.0, "seed 100 live 30 s run accumulates > 3.0 m odometry (got %.2f m)" % odo_m)

	t.tree.root.remove_child(inst)
	inst.free()
	var end_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)
	t.assert_eq(int(end_orphans), int(base_orphans), "live regression main.tscn cleanup leaks zero orphan nodes")


func _test_live_mission_controller_physical_exchange(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return
	var base_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)
	var world := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 101)
	var cfg := RobotConfig.default_config(catalog)
	if world == null or cfg == null:
		return
	var layout := ArenaLayoutModel.from_world(world)

	var arena := ArenaBuilder.new()
	t.tree.root.add_child(arena)
	arena.rebuild_arena(world, layout, true, true)

	var mc := MissionController.new()
	mc.reset(world, cfg, layout, {
		"controller_mode": "classical",
		"physical_exchange": true,
		"contact_aware_lanes": true,
		"pit_align_entry": true,
		"catalog": catalog,
	})
	mc._resolved_box = world.assigned_box
	mc._box_source = "tag"
	mc._laps = 2
	mc._phase = "TO_PIT"
	mc._set_route_for_phase("TO_PIT")
	var cg := mc._pit_corner_and_goal()
	var c_pt: Vector2 = cg[0]
	var spawn_pose := Vector3(c_pt.x, maxf(9.0, c_pt.y - 4.5), PI * 0.5)

	var robot := RobotRig3D.new()
	t.tree.root.add_child(robot)
	robot.set_arena_refs(arena)
	robot.rebuild_from_config(cfg, spawn_pose, arena.get_arena_surface_y())
	arena.seat_red_tire_on_robot(robot)

	var dt := 1.0 / 120.0
	for _s in range(12):
		robot.apply_drive_command(0.0, 0.0, 0.045, 0.0, dt)
		await t.tree.physics_frame

	var sim_t := 40.0
	mc._t = sim_t
	mc._t0 = 1.0
	var max_tilt_deg := 0.0
	for _frame in range(1800):
		sim_t += dt
		var snap := robot.get_state_snapshot()
		max_tilt_deg = maxf(max_tilt_deg, float(snap.get("tilt_deg", 0.0)))
		var state_dict := {
			"pose_in": snap.get("pose_in", Vector3.ZERO),
			"v_in_s": float(snap.get("v_in_s", 0.0)),
			"w_rad_s": float(snap.get("w_rad_s", 0.0)),
			"tilt_deg": float(snap.get("tilt_deg", 0.0)),
			"lift_height_m": float(snap.get("lift_height_m", 0.0)),
			"gate_open": float(snap.get("gate_open", 0.0)),
			"wall_contact": bool(snap.get("wall_contact", false)),
			"vehicle_contact": bool(snap.get("vehicle_contact", false)),
			"human_contact": bool(snap.get("human_contact", false)),
			"red_tire_pos_in": snap.get("red_tire_pos_in", Vector2.ZERO),
			"red_tire_carried": bool(snap.get("red_tire_carried", false)),
			"blue_tire_pos_in": snap.get("blue_tire_pos_in", Vector2.ZERO),
			"blue_tire_in_intake": bool(snap.get("blue_tire_in_intake", false)),
			"blue_tire_carried": bool(snap.get("blue_tire_carried", false)),
			"blue_tire_source_box": int(snap.get("blue_tire_source_box", 0)),
			"plush_obstacles_live": arena.get_live_plush_obstacles(),
			"sim_time_s": sim_t,
			"flag_up": true,
		}
		var out := mc.step(state_dict, dt)
		robot.apply_drive_command(
			float(out.get("v_cmd", 0.0)),
			float(out.get("w_cmd", 0.0)),
			float(out.get("lift_target_m", 0.045)),
			float(out.get("gate_target_open", 0.0)),
			dt
		)
		await t.tree.physics_frame
		if mc._phase == "EXIT_PIT" or mc._phase in ["DONE", "STOPPED"]:
			break

	var final_snap := robot.get_state_snapshot()
	var score := mc.compute_score()
	t.assert_eq(mc._phase, "EXIT_PIT", "live MissionController physical exchange reaches EXIT_PIT (phase=%s sub=%s)" % [mc._phase, mc._exchange_subphase])
	t.assert_eq(mc._exchange_result, "done", "live MissionController physical exchange succeeds (got '%s')" % mc._exchange_result)
	t.assert_eq(int(score.get("red_drop_pts", 0)), 25, "NW red drop earns full 25 assigned-box points")
	t.assert_eq(int(score.get("blue_pickup_pts", 0)), 40, "two-stage blue pickup earns full 40 assigned-box points")
	t.assert_true(bool(final_snap.get("blue_tire_carried", false)), "blue tire is physically carried after exchange")
	t.assert_lt(max_tilt_deg, 8.0, "robot remains level during physical exchange (max_tilt=%.2f deg)" % max_tilt_deg)

	t.tree.root.remove_child(robot)
	robot.free()
	t.tree.root.remove_child(arena)
	arena.free()
	var end_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)
	t.assert_eq(int(end_orphans), int(base_orphans), "live physical exchange test leaks zero orphan nodes")


func _run_isolated_jolt_seed_sample(t: TestHarness, catalog: ArenaCatalog, seed_val: int, ticks: int) -> Dictionary:
	var sv := SubViewport.new()
	sv.name = "ParitySv_%d" % seed_val
	sv.own_world_3d = true
	sv.render_target_update_mode = SubViewport.UPDATE_DISABLED
	t.tree.root.add_child(sv)

	var root3d := Node3D.new()
	sv.add_child(root3d)
	var world := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, seed_val, "single_plush", {})
	var layout := ArenaLayoutModel.from_world(world)
	var cfg := RobotConfig.default_config(catalog)

	var ab := ArenaBuilder.new()
	ab.auto_build_on_ready = false
	ab.physics_only = true
	root3d.add_child(ab)
	ab.rebuild_arena(world, layout, true, true)

	var rig := RobotRig3D.new()
	rig.auto_build_on_ready = false
	rig.physics_only = true
	root3d.add_child(rig)
	rig.set_arena_refs(ab)
	var start_c := Vector2(19.479, 39.0)
	if world.start_box_in.has("center_in"):
		start_c = world.start_box_in["center_in"]
	var spawn_pose := Vector3(start_c.x, start_c.y, 0.0)
	rig.rebuild_from_config(cfg, spawn_pose, ab.get_arena_surface_y())
	ab.seat_red_tire_on_robot(rig)

	var mc := MissionController.new()
	mc.reset(world, cfg, layout, {
		"controller_mode": "classical",
		"physical_exchange": true,
		"contact_aware_lanes": true,
		"pit_align_entry": true,
		"catalog": catalog,
	})
	var dt := 1.0 / 120.0
	mc.step({"sim_time_s": 0.0, "pose_in": spawn_pose, "flag_up": false}, 0.0)
	for tick in range(1, ticks + 1):
		var t_s := float(tick) * dt
		var flag_up := t_s >= 0.15
		ab.set_start_flag_up(flag_up)
		var snap := rig.get_state_snapshot()
		var sd := {
			"pose_in": snap.get("pose_in", Vector3.ZERO),
			"v_in_s": float(snap.get("v_in_s", 0.0)),
			"w_rad_s": float(snap.get("w_rad_s", 0.0)),
			"tilt_deg": float(snap.get("tilt_deg", 0.0)),
			"lift_height_m": float(snap.get("lift_height_m", 0.0)),
			"gate_open": float(snap.get("gate_open", 0.0)),
			"wall_contact": bool(snap.get("wall_contact", false)),
			"vehicle_contact": bool(snap.get("vehicle_contact", false)),
			"human_contact": bool(snap.get("human_contact", false)),
			"red_tire_pos_in": snap.get("red_tire_pos_in", Vector2.ZERO),
			"blue_tire_pos_in": snap.get("blue_tire_pos_in", Vector2.ZERO),
			"blue_tire_in_intake": bool(snap.get("blue_tire_in_intake", false)),
			"blue_tire_source_box": int(snap.get("blue_tire_source_box", 0)),
			"plush_obstacles_live": ab.get_live_plush_obstacles(),
			"sim_time_s": t_s,
			"flag_up": flag_up,
		}
		if tick > 4 and not (mc._phase in ["WAIT_START", "SWITCH_HOLD"]):
			sd["red_tire_carried"] = bool(snap.get("red_tire_carried", false))
			sd["blue_tire_carried"] = bool(snap.get("blue_tire_carried", false))
		var out := mc.step(sd, dt)
		rig.apply_drive_command(
			float(out.get("v_cmd", 0.0)),
			float(out.get("w_cmd", 0.0)),
			float(out.get("lift_target_m", 0.0)),
			float(out.get("gate_target_open", 0.0)),
			dt
		)
		await t.tree.physics_frame

	var final_snap := rig.get_state_snapshot()
	var res := {
		"pose_in": final_snap.get("pose_in", Vector3.ZERO),
		"v_in_s": float(final_snap.get("v_in_s", 0.0)),
		"w_rad_s": float(final_snap.get("w_rad_s", 0.0)),
		"wheel_angles": final_snap.get("wheel_angles_rad", Vector2.ZERO),
		"red_pos": final_snap.get("red_tire_pos_in", Vector2.ZERO),
		"ekf_pose": mc._ekf.get_pose_in(),
		"phase": str(mc._phase),
	}
	t.tree.root.remove_child(sv)
	sv.free()
	return res


func _test_wave0_multiseed_subviewport_jolt_determinism(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	t.assert_not_null(catalog, "Wave 0 determinism test loads catalog")
	if catalog == null:
		return
	var base_orphans := int(Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT))

	# Run seed 100 standalone
	var solo_100: Dictionary = await _run_isolated_jolt_seed_sample(t, catalog, 100, 120)
	# Run seed 101 first, tear down, then run seed 100 in same SceneTree
	var _warmup_101: Dictionary = await _run_isolated_jolt_seed_sample(t, catalog, 101, 120)
	var seq_100: Dictionary = await _run_isolated_jolt_seed_sample(t, catalog, 100, 120)

	var p_solo: Vector3 = solo_100["pose_in"]
	var p_seq: Vector3 = seq_100["pose_in"]
	t.assert_near(p_solo.x, p_seq.x, 1e-6, "Wave 0 isolated SubViewport seed 100 x matches solo after prior seed")
	t.assert_near(p_solo.y, p_seq.y, 1e-6, "Wave 0 isolated SubViewport seed 100 y matches solo after prior seed")
	t.assert_near(p_solo.z, p_seq.z, 1e-6, "Wave 0 isolated SubViewport seed 100 yaw matches solo after prior seed")
	t.assert_near(float(solo_100["v_in_s"]), float(seq_100["v_in_s"]), 1e-6, "Wave 0 v_in_s matches solo bit-closely")
	t.assert_near(float(solo_100["w_rad_s"]), float(seq_100["w_rad_s"]), 1e-6, "Wave 0 w_rad_s matches solo bit-closely")
	var wa_solo: Vector2 = solo_100["wheel_angles"]
	var wa_seq: Vector2 = seq_100["wheel_angles"]
	t.assert_near(wa_solo.x, wa_seq.x, 1e-6, "Wave 0 left wheel angle matches solo")
	t.assert_near(wa_solo.y, wa_seq.y, 1e-6, "Wave 0 right wheel angle matches solo")
	t.assert_eq(str(solo_100["phase"]), str(seq_100["phase"]), "Wave 0 phase matches solo")
	var end_orphans := int(Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT))
	t.assert_eq(end_orphans, base_orphans, "Wave 0 SubViewport multi-seed determinism test leaks zero orphan nodes")


func _count_physics_nodes(root_node: Node) -> int:
	var count := 0
	var stack: Array[Node] = [root_node]
	while not stack.is_empty():
		var cur: Node = stack.pop_back()
		if cur is CollisionShape3D or cur is CollisionPolygon3D or cur is PhysicsBody3D or cur is Area3D:
			count += 1
		for ch in cur.get_children():
			stack.append(ch)
	return count


func _count_nodes_of_type(root_node: Node, type_name: String) -> int:
	var count := 0
	var stack: Array[Node] = [root_node]
	while not stack.is_empty():
		var cur: Node = stack.pop_back()
		if cur.is_class(type_name):
			count += 1
		for ch in cur.get_children():
			stack.append(ch)
	return count


func _world_aabb_of_subtree(root_node: Node3D) -> AABB:
	var has_aabb := false
	var combined := AABB()
	var stack: Array[Node] = [root_node]
	while not stack.is_empty():
		var cur: Node = stack.pop_back()
		if cur is MeshInstance3D:
			var mi := cur as MeshInstance3D
			if mi.mesh != null:
				var local_aabb := mi.mesh.get_aabb()
				var xf := mi.global_transform
				for ix in [0.0, 1.0]:
					for iy in [0.0, 1.0]:
						for iz in [0.0, 1.0]:
							var corner := xf * (local_aabb.position + Vector3(
								local_aabb.size.x * ix,
								local_aabb.size.y * iy,
								local_aabb.size.z * iz
							))
							if not has_aabb:
								combined = AABB(corner, Vector3.ZERO)
								has_aabb = true
							else:
								combined = combined.expand(corner)
		for ch in cur.get_children():
			stack.append(ch)
	return combined


func _tire_overlaps_any_chassis_collider(robot: RobotRig3D, lift_m: float) -> bool:
	var tire_r := ArenaBuilder.TIRE_RADIUS_M
	var tire_cx := RobotRig3D.FORK_POCKET_X_M
	var tire_y0 := lift_m + RobotRig3D.CARRIAGE_BASE_Y_M + RobotRig3D.FORK_TINE_THICKNESS_M
	var tire_y1 := tire_y0 + ArenaBuilder.TIRE_THICKNESS_M
	var tire_x0 := tire_cx - tire_r
	var tire_x1 := tire_cx + tire_r
	var tire_z0 := -tire_r
	var tire_z1 := tire_r

	for cs in robot.get_chassis_collision_shapes():
		var p := cs.position
		if cs.shape is BoxShape3D:
			var h := (cs.shape as BoxShape3D).size * 0.5
			if (
				tire_x1 > p.x - h.x and tire_x0 < p.x + h.x
				and tire_y1 > p.y - h.y and tire_y0 < p.y + h.y
				and tire_z1 > p.z - h.z and tire_z0 < p.z + h.z
			):
				return true
		elif cs.shape is CylinderShape3D:
			var cyl := cs.shape as CylinderShape3D
			var cy0 := p.y - 0.5 * cyl.height
			var cy1 := p.y + 0.5 * cyl.height
			if tire_y1 > cy0 and tire_y0 < cy1:
				var dx := tire_cx - p.x
				var dz := 0.0 - p.z
				if sqrt(dx * dx + dz * dz) < cyl.radius + tire_r:
					return true
		elif cs.shape is SphereShape3D:
			var sp := cs.shape as SphereShape3D
			if tire_y1 > p.y - sp.radius and tire_y0 < p.y + sp.radius:
				var cl_x := clampf(p.x, tire_x0, tire_x1)
				var cl_y := clampf(p.y, tire_y0, tire_y1)
				var cl_z := clampf(p.z, tire_z0, tire_z1)
				if p.distance_to(Vector3(cl_x, cl_y, cl_z)) < sp.radius:
					return true
	return false
