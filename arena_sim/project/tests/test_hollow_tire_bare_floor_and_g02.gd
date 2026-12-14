extends RefCounted


func run(t: TestHarness) -> void:
	await _test_12_seg_hollow_annulus_tire_and_bore_clearance(t)
	_test_bare_floor_mode_and_tire_sensitivity(t)
	_test_r01_dual_gates_and_bare_floor_mechanisms(t)
	_test_g02_tolerance_physical_vs_nominal_separation(t)
	_test_qa02_qa03_world_options(t)
	await _test_wave2_bare_floor_spawn_and_120hz_pickup(t)
	_test_wave2_surrogate_bare_floor_gating_and_hud_labels(t)
	await _test_main_option_rebuild_preserves_layout_and_undo(t)
	await _test_v13_intake_proxy_vertical_coupling(t)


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


func _test_wave2_bare_floor_spawn_and_120hz_pickup(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return
	var base_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)
	var dt := 1.0 / 120.0

	var world := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100, "single_plush", {
		"pit_fixture_enabled": false,
		"tire_mass_g": 78.0,
		"tire_ground_mu": 0.65,
	})
	var layout := ArenaLayoutModel.from_world(world)
	var arena := ArenaBuilder.new()
	arena.physics_only = true
	t.tree.root.add_child(arena)
	arena.rebuild_arena(world, layout, true, true)
	var surf_y := arena.get_arena_surface_y()

	for mech_id_v in ["beveled_wedge_roller_scoop", "bore_mandrel_fork"]:
		var mech_id: String = str(mech_id_v)
		var cfg := RobotConfig.default_config(catalog)
		cfg.apply_patch({"track_mm": 202.0, "mechanism_id": mech_id})
		var robot := RobotRig3D.new()
		robot.physics_only = true
		robot.set_arena_refs(arena)
		t.tree.root.add_child(robot)
		robot.rebuild_from_config(cfg, Vector3(19.479, 39.0, 0.0), surf_y)
		arena.seat_red_tire_on_robot(robot)

		# 1. Zero RedSpareTire spawn overlap: 15 ticks at rest produces no ejection/tilt spike
		var red := arena.get_red_tire()
		for _i in range(15):
			robot.apply_drive_command(0.0, 0.0, RobotRig3D.FORK_CARRY_LIFT_M, 0.0, dt)
			await t.tree.physics_frame
		var pocket_origin := robot.get_tire_pocket_transform().origin
		var spawn_err_m := red.global_position.distance_to(pocket_origin)
		var snap_spawn := robot.get_state_snapshot()
		t.assert_lt(spawn_err_m, 0.025, "Wave 2 %s RedSpareTire seats cleanly without spawn overlap (err=%.4f m)" % [mech_id, spawn_err_m])
		t.assert_lt(red.linear_velocity.length(), 0.25, "Wave 2 %s RedSpareTire has no ballistic overlap impulse (v=%.3f m/s)" % [mech_id, red.linear_velocity.length()])
		t.assert_lt(float(snap_spawn.get("tilt_deg", 99.0)), 2.5, "Wave 2 %s stays level at spawn (tilt=%.2f deg)" % [mech_id, float(snap_spawn.get("tilt_deg", 99.0))])

		# 2. Real 120 Hz Jolt 0 mm bare-floor acquire -> retain -> release of BlueSpareTire in Box 2
		var box2 := world.get_pit_box(2)
		var box_cy := 0.5 * (float(box2["y0"]) + float(box2["y1"]))
		var blue_xy := Vector2(float(box2["x0"]) + 4.5, box_cy - 2.0)
		var blue := arena.get_blue_tire()
		var blue_z_m := 0.5 * ArenaBuilder.TIRE_THICKNESS_M + 0.0004
		var b_xf := Transform3D(Basis.IDENTITY, ArenaBuilder.arena_in_to_world(blue_xy.x, blue_xy.y, blue_z_m * ArenaBuilder.M_TO_IN, surf_y))
		blue.freeze = false
		blue.global_transform = b_xf
		PhysicsServer3D.body_set_state(blue.get_rid(), PhysicsServer3D.BODY_STATE_TRANSFORM, b_xf)
		PhysicsServer3D.body_set_state(blue.get_rid(), PhysicsServer3D.BODY_STATE_LINEAR_VELOCITY, Vector3.ZERO)
		PhysicsServer3D.body_set_state(blue.get_rid(), PhysicsServer3D.BODY_STATE_ANGULAR_VELOCITY, Vector3.ZERO)

		var start_xy := blue_xy + Vector2(6.5, 0.0)
		var r_xf := Transform3D(Basis(Vector3.UP, PI), ArenaBuilder.arena_in_to_world(start_xy.x, start_xy.y, 0.0, surf_y))
		robot.global_transform = r_xf
		PhysicsServer3D.body_set_state(robot.get_rid(), PhysicsServer3D.BODY_STATE_TRANSFORM, r_xf)
		PhysicsServer3D.body_set_state(robot.get_rid(), PhysicsServer3D.BODY_STATE_LINEAR_VELOCITY, Vector3.ZERO)
		PhysicsServer3D.body_set_state(robot.get_rid(), PhysicsServer3D.BODY_STATE_ANGULAR_VELOCITY, Vector3.ZERO)
		var is_mandrel := (mech_id == "bore_mandrel_fork")
		var init_lift := RobotRig3D.FORK_CARRY_LIFT_M if is_mandrel else 0.0
		var init_gate := 1.0 if is_mandrel else 0.82
		robot._current_lift_m = init_lift
		robot._current_gate_open = init_gate
		robot.teleport_mechanisms_reset()

		# Approach onto tire
		var pocket_off_in := robot._pocket_x_m() * ArenaBuilder.M_TO_IN
		var seat_extra_in := 0.0 if is_mandrel else 0.55
		var stop_x := blue_xy.x + pocket_off_in - seat_extra_in
		for _step in range(180):
			var pose := robot.get_pose_in()
			var rem := pose.x - stop_x
			var dist_p := Vector2(blue.global_position.x - robot.get_tire_pocket_transform().origin.x, blue.global_position.z - robot.get_tire_pocket_transform().origin.z).length()
			if rem <= 0.08 or (not is_mandrel and dist_p <= 0.018 and _step >= 35):
				break
			var herr := SensorSuite.wrap_angle(PI - pose.z)
			robot.apply_drive_command(clampf(0.16 + 0.06 * rem, 0.14, 0.28), clampf(2.0 * herr, -0.5, 0.5), init_lift, init_gate, dt)
			await t.tree.physics_frame

		# Capture + lift
		if is_mandrel:
			for _k in range(52):
				robot.apply_drive_command(0.0, 0.0, 0.002, 1.0, dt)
				await t.tree.physics_frame
			for _k in range(46):
				robot.apply_drive_command(0.0, 0.0, 0.002, 0.0, dt)
				await t.tree.physics_frame
			for _k in range(56):
				robot.apply_drive_command(0.0, 0.0, RobotRig3D.FORK_CARRY_LIFT_M, 0.0, dt)
				await t.tree.physics_frame
		else:
			for _k in range(44):
				robot.apply_drive_command(0.0, 0.0, 0.0, 0.0, dt)
				await t.tree.physics_frame
			for _k in range(58):
				robot.apply_drive_command(0.0, 0.0, RobotRig3D.FORK_CARRY_LIFT_M, 0.0, dt)
				await t.tree.physics_frame

		var h_acq := blue.global_position.y - surf_y - 0.5 * ArenaBuilder.TIRE_THICKNESS_M
		var dp_acq := Vector2(blue.global_position.x - robot.get_tire_pocket_transform().origin.x, blue.global_position.z - robot.get_tire_pocket_transform().origin.z).length()
		t.assert_gt(h_acq, 0.012, "Wave 2 %s lifts 0 mm bare-floor blue tire (h=%.4f m)" % [mech_id, h_acq])
		t.assert_lt(dp_acq, 0.052, "Wave 2 %s holds blue tire inside pocket (dp=%.4f m)" % [mech_id, dp_acq])

		# Retain under reverse + yaw motion
		for _k in range(42):
			robot.apply_drive_command(-0.45, 0.45 if _k < 21 else -0.45, RobotRig3D.FORK_CARRY_LIFT_M, 0.0, dt)
			await t.tree.physics_frame
		var h_ret := blue.global_position.y - surf_y - 0.5 * ArenaBuilder.TIRE_THICKNESS_M
		var dp_ret := Vector2(blue.global_position.x - robot.get_tire_pocket_transform().origin.x, blue.global_position.z - robot.get_tire_pocket_transform().origin.z).length()
		t.assert_gt(h_ret, 0.010, "Wave 2 %s retains bare-floor tire under motion (h=%.4f m)" % [mech_id, h_ret])
		t.assert_lt(dp_ret, 0.060, "Wave 2 %s keeps tire centered under motion (dp=%.4f m)" % [mech_id, dp_ret])

		# Release onto 0 mm floor and back clear
		if is_mandrel:
			for _k in range(54):
				robot.apply_drive_command(0.0, 0.0, 0.0, 0.0, dt)
				await t.tree.physics_frame
			for _k in range(52):
				robot.apply_drive_command(0.0, 0.0, 0.0, 1.0, dt)
				await t.tree.physics_frame
			for _k in range(56):
				robot.apply_drive_command(0.0, 0.0, RobotRig3D.FORK_CARRY_LIFT_M, 1.0, dt)
				await t.tree.physics_frame
			for _k in range(72):
				robot.apply_drive_command(-0.35, 0.0, RobotRig3D.FORK_CARRY_LIFT_M, 1.0, dt)
				await t.tree.physics_frame
		else:
			for _k in range(60):
				robot.apply_drive_command(0.0, 0.0, 0.0, 1.0, dt)
				await t.tree.physics_frame
			for _k in range(78):
				robot.apply_drive_command(-0.35, 0.0, 0.0, 1.0, dt)
				await t.tree.physics_frame

		var h_rel := blue.global_position.y - surf_y - 0.5 * ArenaBuilder.TIRE_THICKNESS_M
		var dp_rel := Vector2(blue.global_position.x - robot.get_tire_pocket_transform().origin.x, blue.global_position.z - robot.get_tire_pocket_transform().origin.z).length()
		t.assert_lt(h_rel, 0.006, "Wave 2 %s releases blue tire flat onto 0 mm floor (h=%.4f m)" % [mech_id, h_rel])
		t.assert_gt(dp_rel, 0.042, "Wave 2 %s clears released tire cleanly (dp=%.4f m)" % [mech_id, dp_rel])

		t.tree.root.remove_child(robot)
		robot.free()

	t.tree.root.remove_child(arena)
	arena.free()
	t.assert_eq(int(Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)), int(base_orphans), "Wave 2 120 Hz bare-floor test leaks zero orphans")


func _test_wave2_surrogate_bare_floor_gating_and_hud_labels(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return

	# 1. 2.5D surrogate blocks rail-dependent mechanisms on 0 mm bare floor & allows bare-floor mechanisms
	var w_bare := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100, "single_plush", {
		"pit_fixture_enabled": false,
		"tire_mass_g": 78.0,
		"tire_ground_mu": 0.65,
	})
	var layout_bare := ArenaLayoutModel.from_world(w_bare)
	var pose := Vector3(10.0, 22.0, PI)
	var pocket_off_in := 0.082 * RobotConfig.M_TO_IN
	var tire_pos := Vector2(10.0 - pocket_off_in, 22.0)

	for blocked_mech_v in ["fork_and_54mm_gate", "compliant_roller_scoop"]:
		var blocked_mech: String = str(blocked_mech_v)
		var c_blk := RobotConfig.default_config(catalog)
		c_blk.apply_patch({"mechanism_id": blocked_mech, "track_mm": 202.0})
		var ctrl_blk := MissionController.new()
		ctrl_blk.reset(w_bare, c_blk, layout_bare, {"pit_align_entry": true})
		var al_blk := ctrl_blk.evaluate_intake_alignment(pose, tire_pos)
		t.assert_false(bool(al_blk["aligned"]), "Wave 2 2.5D surrogate blocks %s on 0 mm bare floor" % blocked_mech)
		t.assert_true(bool(al_blk["bare_floor_blocked"]), "Wave 2 %s flagged bare_floor_blocked on 0 mm floor" % blocked_mech)

	for ok_mech_v in ["beveled_wedge_roller_scoop", "bore_mandrel_fork"]:
		var ok_mech: String = str(ok_mech_v)
		var c_ok := RobotConfig.default_config(catalog)
		c_ok.apply_patch({"mechanism_id": ok_mech, "track_mm": 202.0})
		var ctrl_ok := MissionController.new()
		ctrl_ok.reset(w_bare, c_ok, layout_bare, {"pit_align_entry": true})
		var al_ok := ctrl_ok.evaluate_intake_alignment(pose, tire_pos)
		t.assert_true(bool(al_ok["aligned"]), "Wave 2 2.5D surrogate allows %s on 0 mm bare floor" % ok_mech)
		t.assert_false(bool(al_ok["bare_floor_blocked"]), "Wave 2 %s not bare_floor_blocked" % ok_mech)

	# 2. Tire mass and friction sensitivity in 2.5D surrogate
	var w_slick_heavy := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100, "single_plush", {
		"pit_fixture_enabled": false,
		"tire_mass_g": 150.0,
		"tire_ground_mu": 0.35,
	})
	var layout_sh := ArenaLayoutModel.from_world(w_slick_heavy)
	var c_wedge := RobotConfig.default_config(catalog)
	c_wedge.apply_patch({"mechanism_id": "beveled_wedge_roller_scoop", "track_mm": 202.0})
	var ctrl_w_nom := MissionController.new()
	ctrl_w_nom.reset(w_bare, c_wedge, layout_bare, {"pit_align_entry": true})
	var ctrl_w_sh := MissionController.new()
	ctrl_w_sh.reset(w_slick_heavy, c_wedge, layout_sh, {"pit_align_entry": true})
	var al_w_nom := ctrl_w_nom.evaluate_intake_alignment(pose, tire_pos)
	var al_w_sh := ctrl_w_sh.evaluate_intake_alignment(pose, tire_pos)
	t.assert_lt(float(al_w_sh["lat_tol_in"]), float(al_w_nom["lat_tol_in"]), "Wave 2 heavy/slick bare floor tightens beveled_wedge_roller_scoop capture tolerance")

	var c_mand := RobotConfig.default_config(catalog)
	c_mand.apply_patch({"mechanism_id": "bore_mandrel_fork", "track_mm": 202.0})
	var ctrl_m_sh := MissionController.new()
	ctrl_m_sh.reset(w_slick_heavy, c_mand, layout_sh, {"pit_align_entry": true})
	var al_m_sh := ctrl_m_sh.evaluate_intake_alignment(pose, tire_pos)
	t.assert_near(float(al_m_sh["mu_scale"]), 1.0, 1e-6, "Wave 2 bore_mandrel_fork overhead insertion stays mu-insensitive")

	# 2b. Full 2.5D surrogate pit-exchange on 0 mm bare floor: rail-dependent bails out, bare-floor wedge succeeds
	for surr_case in [
		["fork_and_54mm_gate", "bailed out", false],
		["beveled_wedge_roller_scoop", "done", true],
	]:
		var s_mech: String = str(surr_case[0])
		var exp_res: String = str(surr_case[1])
		var exp_blue: bool = bool(surr_case[2])
		var scfg := RobotConfig.default_config(catalog)
		scfg.apply_patch({"mechanism_id": s_mech, "track_mm": 202.0})
		var sctrl := MissionController.new()
		sctrl.reset(w_bare, scfg, layout_bare, {"pit_align_entry": true})
		var box_a := w_bare.get_pit_box(w_bare.assigned_box)
		var b_cy := 0.5 * (float(box_a["y0"]) + float(box_a["y1"]))
		sctrl._sim_pose_in = Vector3(float(box_a["x0"]) + 10.8, b_cy + 1.5, PI)
		sctrl._prev_pose_in = sctrl._sim_pose_in
		sctrl._ekf.init_pose(sctrl._sim_pose_in)
		sctrl._laps = 2
		sctrl._phase = "EXCHANGE"
		sctrl._exchange_sm.exchange_attempt = 1
		sctrl._exchange_started_s = 0.0
		sctrl._exchange_subphase = "lower_lift"
		sctrl._subphase_t = 0.0
		sctrl._exchange_sm.exchange_drop_anchor_in = Vector2(sctrl._sim_pose_in.x, sctrl._sim_pose_in.y)
		for _step_k in range(1800):
			sctrl.step({"flag_up": true}, 1.0 / 80.0)
			if sctrl._phase != "EXCHANGE":
				break
		t.assert_eq(sctrl._exchange_result, exp_res, "Wave 2 2.5D surrogate 0 mm bare-floor %s exchange_result == %s" % [s_mech, exp_res])
		t.assert_eq(sctrl._blue_tire_carried, exp_blue, "Wave 2 2.5D surrogate 0 mm bare-floor %s blue_tire_carried == %s" % [s_mech, str(exp_blue)])

	# 3. HUD Swap Parts: compliant_roller_scoop is labeled needs 14mm pit rail; QuickProfileBtn_bare_wedge_202 exists
	var base_orphans_hud := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)
	var hud := HudController.new()
	t.tree.root.add_child(hud)
	var bare_btn := hud.find_child("QuickProfileBtn_bare_wedge_202", true, false) as Button
	t.assert_not_null(bare_btn, "Wave 2 opt-in QuickProfileBtn_bare_wedge_202 exists in Swap Parts")
	var parts_tab := HudPartsTab.new()
	var refs: Dictionary = hud._refs
	for check_pair in [
		["compliant_roller_scoop", "needs 14mm pit rail"],
		["fork_and_54mm_gate", "needs 14mm pit rail"],
		["beveled_wedge_roller_scoop", "bare-floor OK"],
		["bore_mandrel_fork", "bare-floor OK"],
		["none_race_only", "no pickup"],
	]:
		var mid_chk := str(check_pair[0])
		var expected_sub := str(check_pair[1])
		parts_tab.refresh({
			"robot_config": {"mechanism_id": mid_chk, "chassis_id": "square_10in", "motor_id": "pololu_4754_70to1", "wheel_id": "80mm_rubber", "track_mm": 202.0},
			"robot_gates": {"sizing_box_pass": true, "motor_gap_pass": true, "motor_gap_mm": 11.4},
		}, null, refs)
		var lbl_m := refs.get("lbl_mech_spec") as Label
		t.assert_not_null(lbl_m, "lbl_mech_spec exists")
		if lbl_m != null:
			t.assert_true(lbl_m.text.contains(expected_sub), "Wave 2 HUD label for %s says '%s' (got '%s')" % [mid_chk, expected_sub, lbl_m.text])
	t.tree.root.remove_child(hud)
	hud.free()
	t.assert_eq(int(Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)), int(base_orphans_hud), "Wave 2 HUD label check leaks zero orphans")

func _layout_identity_snapshot(layout: ArenaLayoutModel) -> Array:
	var snap: Array = []
	for item in layout.get_items():
		snap.append({
			"id": str(item.get("id", "")),
			"kind": str(item.get("kind", "")),
			"cx_in": float(item.get("cx_in", 0.0)),
			"cy_in": float(item.get("cy_in", 0.0)),
			"yaw_rad": float(item.get("yaw_rad", 0.0)),
			"length_in": float(item.get("length_in", 0.0)),
			"width_in": float(item.get("width_in", 0.0)),
		})
	return snap


func _arena_item_body(arena: ArenaBuilder, prefix: String, item_id: String) -> Node:
	return arena.find_child("%s_%s" % [prefix, item_id], true, false)


func _blue_tire_bottom(arena: ArenaBuilder) -> float:
	var tire := arena.get_blue_tire()
	if tire == null:
		return NAN
	return tire.position.y - 0.5 * ArenaBuilder.TIRE_THICKNESS_M - arena.get_arena_surface_y()


func _test_main_option_rebuild_preserves_layout_and_undo(t: TestHarness) -> void:
	if t.tree == null or t.tree.root == null:
		t.assert_true(false, "SceneTree root required for layout preservation test")
		return
	var packed := load("res://scenes/main.tscn") as PackedScene
	t.assert_not_null(packed, "main.tscn loads for layout preservation test")
	if packed == null:
		return
	var m := packed.instantiate()
	t.tree.root.add_child(m)
	await t.tree.physics_frame
	await t.tree.physics_frame
	t.assert_true(bool(m.get_diagnostics().get("ready", false)), "main boots for layout preservation test")
	var arena := m.arena_builder as ArenaBuilder
	var bm := m.build_mode as BuildModeController
	t.assert_not_null(arena, "ArenaBuilder available for layout preservation test")
	t.assert_not_null(bm, "BuildModeController available for layout preservation test")

	m.set_pit_fixture_enabled(true)
	var initial_layout_count: int = int(m._layout.get_items().size())
	bm.set_selected_kind("plush_guide")
	var plush_res: Dictionary = bm.place_at_arena_in(Vector2(62.0, 12.25), 15.0)
	t.assert_true(bool(plush_res.get("ok", false)), "custom plush places before option change")
	bm.set_selected_kind("human_disc")
	var human_res: Dictionary = bm.place_at_arena_in(Vector2(38.0, 39.0), 0.0)
	t.assert_true(bool(human_res.get("ok", false)), "custom human disc places before option change")
	bm.set_selected_kind("pit_rail")
	var rail_res: Dictionary = bm.place_at_arena_in(Vector2(8.0, 20.0), 15.0)
	t.assert_true(bool(rail_res.get("ok", false)), "custom pit rail places before option change")
	var plush_id := str(plush_res.get("id", ""))
	var human_id := str(human_res.get("id", ""))
	var rail_id := str(rail_res.get("id", ""))
	t.assert_not_null(_arena_item_body(arena, "Plush", plush_id), "custom plush physical body exists before option change")
	t.assert_not_null(_arena_item_body(arena, "HumanDisc", human_id), "custom human physical body exists before option change")
	t.assert_not_null(_arena_item_body(arena, "CustomRail", rail_id), "custom pit rail physical body exists before option change")
	var baseline_items := _layout_identity_snapshot(m._layout)
	var baseline_undo := int(m.get_diagnostics().get("build_undo_count", 0))
	t.assert_eq(baseline_items.size(), initial_layout_count + 3, "layout holds all three custom items plus the seeded obstacles")

	m.step_headless_ticks(24)
	t.assert_gt(float(m.get_diagnostics().get("sim_ticks", 0)), 0.0, "match steps before the fixture change")

	# Actual fixture disable rebuilds in place: layout, undo history, and match reset semantics survive.
	var off_res: Dictionary = m.set_pit_fixture_enabled(false)
	t.assert_true(bool(off_res.get("ok", false)), "actual pit fixture disable succeeds")
	t.assert_false(bool(off_res.get("pit_fixture_enabled", true)), "disable receipt reports pit_fixture_enabled false")
	t.assert_false(bool(m.get_diagnostics().get("pit_fixture_enabled", true)), "diagnostics report pit fixture disabled")
	t.assert_false(m._world.pit_fixture_enabled, "world flag is disabled")
	t.assert_eq(int(m.get_diagnostics().get("sim_ticks", -1)), 0, "actual fixture change resets the match")
	t.assert_eq(_layout_identity_snapshot(m._layout), baseline_items, "actual fixture change preserves item ids/kinds/poses/yaws")
	t.assert_eq(int(m.get_diagnostics().get("build_undo_count", 0)), baseline_undo, "actual fixture change preserves undo history")
	t.assert_eq(arena.get_pit_rail_bodies().size(), 1, "bare floor keeps the explicit custom pit rail only")
	t.assert_near(_blue_tire_bottom(arena), 0.0, 1e-3, "bare floor seats the spare tire on the table surface")
	t.assert_not_null(_arena_item_body(arena, "Plush", plush_id), "custom plush physical body survives the fixture rebuild")
	t.assert_not_null(_arena_item_body(arena, "HumanDisc", human_id), "custom human physical body survives the fixture rebuild")

	var undo_res: Dictionary = m.undo_build_edit()
	t.assert_true(bool(undo_res.get("ok", false)), "undo still works after the fixture rebuild")
	t.assert_eq(int(m.get_diagnostics().get("build_item_count", 0)), baseline_items.size() - 1, "undo removes the last custom item after rebuild")
	t.assert_eq(arena.get_pit_rail_bodies().size(), 0, "undo removes the custom rail body after rebuild")
	var redo_res: Dictionary = m.redo_build_edit()
	t.assert_true(bool(redo_res.get("ok", false)), "redo restores the undone rail after the fixture rebuild")
	t.assert_eq(_layout_identity_snapshot(m._layout), baseline_items, "redo restores the exact rail layout after the fixture rebuild")
	t.assert_eq(arena.get_pit_rail_bodies().size(), 1, "redo restores the custom rail physical body after the fixture rebuild")

	baseline_items = _layout_identity_snapshot(m._layout)
	baseline_undo = int(m.get_diagnostics().get("build_undo_count", 0))

	var on_res: Dictionary = m.set_pit_fixture_enabled(true)
	t.assert_true(bool(on_res.get("ok", false)), "actual pit fixture enable succeeds")
	t.assert_true(m._world.pit_fixture_enabled, "world flag is enabled")
	t.assert_eq(arena.get_pit_rail_bodies().size(), 4, "fixture enable restores three default rail pairs plus the custom rail")
	t.assert_near(_blue_tire_bottom(arena), ArenaBuilder.RAIL_HEIGHT_M, 1e-3, "fixture enable restores 14 mm rail tire seating")
	t.assert_eq(_layout_identity_snapshot(m._layout), baseline_items, "fixture enable preserves every custom item")
	t.assert_not_null(_arena_item_body(arena, "Plush", plush_id), "custom plush physical body survives the fixture enable rebuild")
	t.assert_not_null(_arena_item_body(arena, "HumanDisc", human_id), "custom human physical body survives the fixture enable rebuild")

	m.step_headless_ticks(18)
	var noop_items := _layout_identity_snapshot(m._layout)
	var noop_undo := int(m.get_diagnostics().get("build_undo_count", 0))
	var noop_res: Dictionary = m.set_pit_fixture_enabled(true)
	t.assert_true(bool(noop_res.get("ok", false)), "no-op fixture enable still returns ok")
	t.assert_eq(int(m.get_diagnostics().get("sim_ticks", -1)), 18, "no-op fixture enable leaves the match running")
	t.assert_eq(_layout_identity_snapshot(m._layout), noop_items, "no-op fixture enable preserves the layout")
	t.assert_eq(int(m.get_diagnostics().get("build_undo_count", 0)), noop_undo, "no-op fixture enable preserves undo history")

	# Actual G02 change recomputes physical perturbations and resets the match in place.
	var nominal_divider := arena.find_child("Barrier_center_divider", true, false) as StaticBody3D
	var nominal_divider_pos := nominal_divider.position
	var g02_undo := int(m.get_diagnostics().get("build_undo_count", 0))
	var g02_items := _layout_identity_snapshot(m._layout)
	m.step_headless_ticks(12)
	var g02_res: Dictionary = m.set_g02_tolerance_in(0.5)
	t.assert_true(bool(g02_res.get("ok", false)), "actual G02 change succeeds")
	t.assert_near(float(g02_res.get("g02_tolerance_in", -1.0)), 0.5, 1e-6, "G02 receipt reports the clamped tolerance")
	t.assert_near(float(m.get_diagnostics().get("g02_tolerance_in", -1.0)), 0.5, 1e-6, "diagnostics report the G02 tolerance")
	t.assert_true(bool(m._world.physical_perturbations.get("enabled", false)), "world recomputes enabled G02 perturbations")
	t.assert_eq(int(m.get_diagnostics().get("sim_ticks", -1)), 0, "actual G02 change resets the match")
	t.assert_eq(_layout_identity_snapshot(m._layout), g02_items, "actual G02 change preserves item ids/kinds/poses/yaws")
	t.assert_eq(int(m.get_diagnostics().get("build_undo_count", 0)), g02_undo, "actual G02 change preserves undo history")
	var shifted_divider := arena.find_child("Barrier_center_divider", true, false) as StaticBody3D
	t.assert_gt(shifted_divider.position.distance_to(nominal_divider_pos), 1e-4, "G02 rebuild shifts physical divider geometry")
	t.assert_not_null(_arena_item_body(arena, "Plush", plush_id), "custom plush physical body survives the G02 rebuild")
	t.assert_not_null(_arena_item_body(arena, "HumanDisc", human_id), "custom human physical body survives the G02 rebuild")
	var g02_undo_res: Dictionary = m.undo_build_edit()
	t.assert_true(bool(g02_undo_res.get("ok", false)), "undo still works after the G02 rebuild")
	t.assert_not_null(_arena_item_body(arena, "Plush", plush_id), "custom plush physical body survives the G02 undo")
	t.assert_not_null(_arena_item_body(arena, "HumanDisc", human_id), "custom human physical body survives the G02 undo")
	var g02_redo_res: Dictionary = m.redo_build_edit()
	t.assert_true(bool(g02_redo_res.get("ok", false)), "redo still works after the G02 rebuild")
	t.assert_not_null(_arena_item_body(arena, "Plush", plush_id), "custom plush physical body survives the G02 redo")
	t.assert_not_null(_arena_item_body(arena, "HumanDisc", human_id), "custom human physical body survives the G02 redo")
	t.assert_eq(arena.get_pit_rail_bodies().size(), 4, "G02 redo restores the rail physical bodies after rebuild")
	var g02_redo_divider := arena.find_child("Barrier_center_divider", true, false) as StaticBody3D
	t.assert_gt(g02_redo_divider.position.distance_to(nominal_divider_pos), 1e-4, "G02 redo keeps the rebuilt physical divider geometry")

	var g02_noop_undo := int(m.get_diagnostics().get("build_undo_count", 0))
	var g02_noop_items := _layout_identity_snapshot(m._layout)
	m.step_headless_ticks(9)
	var g02_noop_res: Dictionary = m.set_g02_tolerance_in(0.5)
	t.assert_true(bool(g02_noop_res.get("ok", false)), "no-op G02 change still returns ok")
	t.assert_eq(int(m.get_diagnostics().get("sim_ticks", -1)), 9, "no-op G02 change leaves the match running")
	t.assert_eq(_layout_identity_snapshot(m._layout), g02_noop_items, "no-op G02 change preserves the layout")
	t.assert_eq(int(m.get_diagnostics().get("build_undo_count", 0)), g02_noop_undo, "no-op G02 change preserves undo history")

	# Tiny nonzero delta is equal-approx but must still mutate the world and rebuild.
	var tiny_tol := 0.5 + 1e-7
	var tiny_prev: Dictionary = m._world.physical_perturbations.duplicate(true)
	var tiny_prev_div: Vector3 = (arena.find_child("Barrier_center_divider", true, false) as StaticBody3D).position
	var tiny_items := _layout_identity_snapshot(m._layout)
	t.assert_true(is_equal_approx(0.5, tiny_tol), "tiny G02 delta is equal-approx to the current tolerance")
	m.step_headless_ticks(7)
	var tiny_res: Dictionary = m.set_g02_tolerance_in(tiny_tol)
	t.assert_true(bool(tiny_res.get("ok", false)), "tiny G02 delta succeeds")
	t.assert_eq(float(tiny_res.get("g02_tolerance_in", -1.0)), tiny_tol, "tiny G02 receipt keeps the exact requested tolerance")
	t.assert_eq(m._world.g02_tolerance_in, tiny_tol, "tiny G02 delta mutates the live world tolerance")
	t.assert_eq(float(m._world.physical_perturbations.get("tolerance_in", -1.0)), tiny_tol, "tiny G02 delta syncs physical perturbation options")
	t.assert_ne(m._world.physical_perturbations.get("center_divider", {}), tiny_prev.get("center_divider", {}), "tiny G02 delta recomputes the divider perturbation")
	t.assert_eq(int(m.get_diagnostics().get("sim_ticks", -1)), 0, "tiny G02 delta rebuilds and resets the match")
	t.assert_eq(_layout_identity_snapshot(m._layout), tiny_items, "tiny G02 delta preserves layout items")
	t.assert_eq(m._mission._world, m._world, "tiny G02 delta keeps mission reset options bound to the mutated world")
	t.assert_eq(m._mission._world.g02_tolerance_in, tiny_tol, "tiny G02 delta keeps reset world options synchronized")
	t.assert_true((arena.find_child("Barrier_center_divider", true, false) as StaticBody3D).position != tiny_prev_div, "tiny G02 delta rebuilds arena divider geometry")
	t.assert_not_null(_arena_item_body(arena, "Plush", plush_id), "custom plush physical body survives the tiny G02 rebuild")
	t.assert_not_null(_arena_item_body(arena, "HumanDisc", human_id), "custom human physical body survives the tiny G02 rebuild")

	# Explicit set_world remains a reset: regenerated baseline layout and cleared undo.
	m.step_headless_ticks(6)
	var reset_res: Dictionary = m.set_world("world-ccw-line-sq-adv-align", 100)
	t.assert_true(bool(reset_res.get("ok", false)), "explicit set_world succeeds")
	t.assert_eq(int(m.get_diagnostics().get("sim_ticks", -1)), 0, "explicit set_world resets the match")
	t.assert_eq(int(m.get_diagnostics().get("build_undo_count", 0)), 0, "explicit set_world clears undo history")
	t.assert_eq(_layout_identity_snapshot(m._layout).size(), initial_layout_count, "explicit set_world regenerates the baseline layout")
	t.assert_false(_layout_identity_snapshot(m._layout)[0]["id"] == str(rail_res.get("id", "")), "regenerated layout drops custom item ids")

	t.tree.root.remove_child(m)
	m.free()


func _test_v13_intake_proxy_vertical_coupling(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return
	var base_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)
	var world := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 121, "single_plush", {
		"pit_fixture_enabled": true,
		"g02_tolerance_in": 1.0,
	})
	var layout := ArenaLayoutModel.from_world(world)
	var arena := ArenaBuilder.new()
	t.tree.root.add_child(arena)
	arena.rebuild_arena(world, layout, true, true)

	var cfg := RobotConfig.default_config(catalog)
	cfg.apply_patch({"mechanism_id": "beveled_wedge_roller_scoop", "track_mm": 202.0})
	var rig := RobotRig3D.new()
	rig.physics_only = true
	t.tree.root.add_child(rig)
	rig.set_arena_refs(arena)

	var blue := arena.get_blue_tire()
	t.assert_not_null(blue, "v13 1B: blue tire exists")
	if blue != null:
		var blue_in := ArenaBuilder.world_to_arena_in(blue.global_position, arena.get_arena_surface_y())
		# Place robot so pocket sits directly over the rail-seated blue tire (h = 14 mm) while lift is RAISED to 45 mm
		var pocket_off_in := rig._pocket_x_m() * RobotConfig.M_TO_IN
		rig.rebuild_from_config(cfg, Vector3(blue_in.x + pocket_off_in, blue_in.y, PI), arena.get_arena_surface_y())
		rig.apply_drive_command(0.0, 0.0, 0.045, 0.0, false)
		await t.tree.physics_frame
		await t.tree.physics_frame
		var st_lifted_empty := rig.get_state_snapshot()
		t.assert_false(bool(st_lifted_empty.get("blue_tire_carried", true)), "v13 1B: rail-level tire is not carried when lift=45 mm")
		t.assert_false(bool(st_lifted_empty.get("blue_tire_in_intake", true)), "v13 1B: lifted carriage at 45 mm rejects unlifted tire at 14 mm rails")

		# Now place tire on the floor (h = 0 mm) under the raised carriage at 45 mm -> must ALSO be false
		var floor_y := arena.get_arena_surface_y() + 0.5 * ArenaBuilder.TIRE_THICKNESS_M + 0.0002
		blue.global_position = Vector3(blue.global_position.x, floor_y, blue.global_position.z)
		await t.tree.physics_frame
		var st_floor_empty := rig.get_state_snapshot()
		t.assert_false(bool(st_floor_empty.get("blue_tire_in_intake", true)), "v13 1B: lifted carriage at 45 mm rejects dropped floor tire at 0 mm")

		# Place tire cleanly at carriage pocket height while lifted -> must report true
		blue.global_transform = rig.get_tire_pocket_transform()
		await t.tree.physics_frame
		await t.tree.physics_frame
		var st_carried := rig.get_state_snapshot()
		t.assert_true(bool(st_carried.get("blue_tire_in_intake", false)), "v13 1B: carried tire at lifted pocket height reports blue_tire_in_intake=true")

	t.tree.root.remove_child(rig)
	rig.free()
	t.tree.root.remove_child(arena)
	arena.free()
	t.assert_eq(int(Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)), int(base_orphans), "v13 1B: zero orphan nodes leaked")
