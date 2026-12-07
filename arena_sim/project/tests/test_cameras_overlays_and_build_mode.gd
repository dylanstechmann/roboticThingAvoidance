extends RefCounted


func run(t: TestHarness) -> void:
	await _test_camera_rig_four_modes_and_walk_inspector(t)
	_test_sensor_overlay_3d_five_layers(t)
	_test_build_mode_controller_all_operations_and_warnings(t)


func _test_camera_rig_four_modes_and_walk_inspector(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	t.assert_not_null(catalog, "catalog loads")
	if catalog == null:
		return

	var base_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)

	var world := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100)
	var layout := ArenaLayoutModel.from_world(world)
	var cfg := RobotConfig.default_config(catalog)

	var arena := ArenaBuilder.new()
	t.tree.root.add_child(arena)
	arena.rebuild_arena(world, layout, true, true)

	var robot := RobotRig3D.new()
	t.tree.root.add_child(robot)
	robot.set_arena_refs(arena)
	var spawn_pose := Vector3(19.479, 39.0, 0.0)
	robot.rebuild_from_config(cfg, spawn_pose, arena.get_arena_surface_y())

	var rig := CameraRig.new()
	t.tree.root.add_child(rig)
	await t.tree.physics_frame

	# 1. Default mode: orbit
	t.assert_eq(rig.get_mode(), "orbit", "CameraRig defaults to orbit mode")
	var cam_orbit := rig.get_active_camera()
	t.assert_not_null(cam_orbit, "orbit camera non-null")
	if cam_orbit != null:
		t.assert_true(cam_orbit.current, "orbit camera current == true")
		var before_orbit_pos := cam_orbit.global_position
		rig.orbit_drag(Vector2(60.0, -25.0))
		rig.orbit_pan(Vector2(30.0, -15.0))
		rig.orbit_zoom(-0.5)
		rig.step_camera(0.25, robot, {})
		t.assert_gt(cam_orbit.global_position.distance_to(before_orbit_pos), 0.05, "orbit drag/pan/zoom moves orbit camera")

	# 2. Chase mode (SpringArm3D behind robot + collision pull-in)
	rig.set_mode("chase")
	t.assert_eq(rig.get_mode(), "chase", "CameraRig switches to chase mode")
	rig.step_camera(1.0 / 60.0, robot, {})
	var cam_chase := rig.get_active_camera()
	t.assert_not_null(cam_chase, "chase camera non-null")
	if cam_chase != null:
		t.assert_true(cam_chase.current, "chase camera current == true")
		if cam_orbit != null:
			t.assert_false(cam_orbit.current, "orbit camera deactivated when switching to chase")
		var spring := rig.get_chase_spring_arm()
		t.assert_not_null(spring, "chase mode exposes SpringArm3D")
		t.assert_true(spring is SpringArm3D, "chase spring arm is SpringArm3D")
		# Robot faces +X at heading 0, so chase camera should sit behind (-X) and above robot
		t.assert_lt(cam_chase.global_position.x, robot.global_position.x, "chase camera sits behind robot (+X fwd)")
		t.assert_gt(cam_chase.global_position.y, robot.global_position.y + 0.05, "chase camera sits above robot")
		if spring != null:
			# Place a temporary wall blocker behind the chase pivot to confirm SpringArm3D pull-in
			var blocker := StaticBody3D.new()
			blocker.collision_layer = ArenaBuilder.LAYER_WORLD
			blocker.position = robot.global_position + Vector3(-0.35, 0.25, 0.0)
			var bcs := CollisionShape3D.new()
			var bbox := BoxShape3D.new()
			bbox.size = Vector3(0.08, 0.8, 0.8)
			bcs.shape = bbox
			blocker.add_child(bcs)
			t.tree.root.add_child(blocker)
			await t.tree.physics_frame
			await t.tree.physics_frame
			t.assert_lt(spring.get_hit_length(), spring.spring_length - 0.05, "Chase SpringArm3D pulls in when obstructed")
			t.tree.root.remove_child(blocker)
			blocker.free()

	# 3. Onboard mode (+4.5 in anchor, 90 deg FOV, looking along robot +heading)
	rig.set_mode("onboard")
	t.assert_eq(rig.get_mode(), "onboard", "CameraRig switches to onboard mode")
	var test_pose := Vector3(48.0, 24.0, PI * 0.5)
	robot.rebuild_from_config(cfg, test_pose, arena.get_arena_surface_y())
	rig.step_camera(1.0 / 60.0, robot, {})
	var cam_onboard := rig.get_active_camera()
	t.assert_not_null(cam_onboard, "onboard camera non-null")
	if cam_onboard != null:
		t.assert_true(cam_onboard.current, "onboard camera current == true")
		t.assert_near(cam_onboard.fov, 90.0, 1e-4, "onboard camera uses 90 deg full FOV (+/-45 deg half-cone)")
		var anchor := robot.get_onboard_camera_anchor()
		t.assert_not_null(anchor, "robot onboard camera anchor non-null")
		if anchor != null:
			t.assert_lt(
				cam_onboard.global_position.distance_to(anchor.global_position),
				1e-4,
				"onboard camera tracks +4.5 in forward anchor"
			)
		var cam_look_dir := -cam_onboard.global_basis.z
		var robot_fwd := robot.global_basis.x
		t.assert_gt(cam_look_dir.dot(robot_fwd), 0.999, "onboard camera looks along robot +heading")

	# 4. Walk mode (CharacterBody3D on workshop floor y=0.0 at 1x real-time, crouch, 1st/3rd toggle)
	rig.set_mode("walk")
	t.assert_eq(rig.get_mode(), "walk", "CameraRig switches to walk mode")
	var cam_walk_1p := rig.get_active_camera()
	t.assert_not_null(cam_walk_1p, "walk camera non-null")
	if cam_walk_1p != null:
		t.assert_true(cam_walk_1p.current, "walk camera current == true")
	if cam_onboard != null:
		t.assert_false(cam_onboard.current, "onboard camera deactivated when switching to walk")

	var walk_body := rig.get_walk_body()
	t.assert_not_null(walk_body, "walk mode exposes CharacterBody3D")
	t.assert_true(walk_body is CharacterBody3D, "walk body is CharacterBody3D")
	if walk_body != null and cam_walk_1p != null:
		t.assert_near(walk_body.global_position.y, 0.0, 0.08, "walk CharacterBody3D stands on workshop floor y=0.0")
		var stand_eye_y := cam_walk_1p.global_position.y
		t.assert_gt(stand_eye_y, 1.35, "standing walk eye height above table level")

		var walk_start := walk_body.global_position
		for _i in range(10):
			rig.step_camera(0.05, robot, {"walk_strafe": 1.0, "walk_forward": 0.0})
			await t.tree.physics_frame
		var walk_dist := walk_body.global_position.distance_to(walk_start)
		t.assert_gt(walk_dist, 0.5, "walk CharacterBody3D moves around workshop at 1x real-time")

		var sprint_start := walk_body.global_position
		for _i in range(10):
			rig.step_camera(0.05, robot, {"walk_strafe": -1.0, "walk_forward": 0.0, "sprint": true})
			await t.tree.physics_frame
		var sprint_dist := walk_body.global_position.distance_to(sprint_start)
		t.assert_gt(sprint_dist, walk_dist * 1.25, "Shift sprint moves faster than normal walk")

		# Walking north straight toward the 4x8 ft table stops cleanly at table collider
		rig.reset_walk()
		for _i in range(20):
			rig.step_camera(0.05, robot, {"walk_forward": 1.0, "walk_strafe": 0.0})
			await t.tree.physics_frame
		t.assert_gt(walk_body.global_position.z, 0.78, "walk CharacterBody3D collides cleanly with 4x8 ft table")

		# Crouch down to table surface eye level (~0.93 m)
		for _i in range(25):
			rig.step_camera(0.04, robot, {"crouch": true})
			await t.tree.physics_frame
		var crouch_eye_y := cam_walk_1p.global_position.y
		t.assert_lt(crouch_eye_y, 1.10, "crouch lowers eye height down to table surface eye level")
		t.assert_gt(crouch_eye_y, 0.78, "crouch eye level stays above floor near table surface")

		# Toggle 1st-person <-> 3rd-person SpringArm3D (including pull-in near south workshop wall)
		t.assert_false(rig.is_walk_third_person(), "walk defaults to 1st-person")
		rig.toggle_walk_perspective()
		t.assert_true(rig.is_walk_third_person(), "toggle_walk_perspective switches to 3rd-person")
		walk_body.position = Vector3(0.0, 0.0, 3.15)
		rig.step_camera(1.0 / 60.0, robot, {})
		await t.tree.physics_frame
		await t.tree.physics_frame
		var walk_spring := rig.get_walk_spring_arm()
		if walk_spring != null:
			t.assert_lt(walk_spring.get_hit_length(), walk_spring.spring_length - 0.1, "3rd-person walk SpringArm3D pulls in near south workshop wall")
		var cam_walk_3p := rig.get_active_camera()
		t.assert_not_null(cam_walk_3p, "3rd-person walk camera non-null")
		if cam_walk_3p != null:
			t.assert_true(cam_walk_3p.current, "3rd-person walk camera current == true")
			t.assert_false(cam_walk_1p.current, "1st-person walk camera deactivated in 3rd-person")
			t.assert_true(cam_walk_3p.get_parent() is SpringArm3D, "3rd-person walk camera mounted on SpringArm3D")
		rig.toggle_walk_perspective()
		t.assert_false(rig.is_walk_third_person(), "toggle_walk_perspective toggles back to 1st-person")
		t.assert_true(cam_walk_1p.current, "1st-person walk camera active again")

		# Wave 31: reset_active_camera restores Orbit, Chase, and Workshop Walk defaults cleanly
		rig.set_mode("orbit")
		rig.orbit_drag(Vector2(140.0, -60.0))
		rig.orbit_zoom(1.2)
		t.assert_eq(rig.reset_active_camera(), "orbit", "Wave 31: reset_active_camera resets orbit")
		t.assert_near(rig._orbit_yaw_goal, CameraRig.ORBIT_DEFAULT_YAW, 1e-4, "Wave 31: orbit yaw restored to default")
		t.assert_near(rig._orbit_dist_goal, CameraRig.ORBIT_DEFAULT_DISTANCE, 1e-4, "Wave 31: orbit distance restored to default")
		rig.set_mode("chase")
		rig.orbit_drag(Vector2(90.0, 40.0))
		rig.orbit_zoom(0.5)
		t.assert_eq(rig.reset_active_camera(), "chase", "Wave 31: reset_active_camera resets chase")
		t.assert_near(rig._chase_yaw_offset, 0.0, 1e-4, "Wave 31: chase yaw offset restored to 0")
		t.assert_near(rig._chase_dist, CameraRig.CHASE_DEFAULT_DISTANCE, 1e-4, "Wave 31: chase distance restored to default")
		rig.set_mode("walk")
		walk_body.position = Vector3(1.2, 0.0, 2.4)
		t.assert_eq(rig.reset_active_camera(), "walk", "Wave 31: reset_active_camera resets walk")
		t.assert_near(walk_body.position.distance_to(CameraRig.WALK_START_POS), 0.0, 1e-4, "Wave 31: walk position restored to WALK_START_POS")

		# Wave 49: Workshop Camera Tour Viewpoints & ArenaBuilder Lighting Mood
		t.assert_false(rig.set_orbit_viewpoint("nonexistent_vp"), "Wave 49: unknown orbit viewpoint rejected")
		for vpid in CameraRig.VALID_ORBIT_VIEWPOINTS:
			t.assert_true(rig.set_orbit_viewpoint(vpid, true), "Wave 49: set_orbit_viewpoint('%s') succeeds" % vpid)
			t.assert_eq(rig.get_orbit_viewpoint(), vpid, "Wave 49: get_orbit_viewpoint matches '%s'" % vpid)
			t.assert_eq(rig.get_mode(), "orbit", "Wave 49: viewpoint switches camera mode to orbit")
		t.assert_eq(arena.get_lighting_mood(), "studio_bright", "Wave 49: ArenaBuilder defaults to studio_bright lighting mood")
		t.assert_false(arena.set_lighting_mood("bogus_mood"), "Wave 49: invalid lighting mood rejected")
		t.assert_true(arena.set_lighting_mood("pit_contrast"), "Wave 49: set_lighting_mood('pit_contrast') succeeds")
		t.assert_near(arena.get_world_environment().environment.tonemap_exposure, 0.88, 1e-3, "Wave 49: pit_contrast adjusts exposure to 0.88")
		t.assert_true(arena.set_lighting_mood("studio_bright"), "Wave 49: studio_bright restores default lighting mood")
		t.assert_near(arena.get_world_environment().environment.tonemap_exposure, 0.96, 1e-3, "Wave 49: studio_bright restores 0.96 exposure")

	t.tree.root.remove_child(rig)
	rig.free()
	t.tree.root.remove_child(robot)
	robot.free()
	t.tree.root.remove_child(arena)
	arena.free()

	var end_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)
	t.assert_eq(int(end_orphans), int(base_orphans), "CameraRig cleanup leaks zero orphan nodes")


func _test_sensor_overlay_3d_five_layers(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return

	var base_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)
	var world := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100)
	var layout := ArenaLayoutModel.from_world(world)
	layout.add_item({"id": "tight_overlay_plush", "kind": "plush_guide", "cx_in": 62.0, "cy_in": 12.25})
	layout.add_item({"id": "tight_overlay_plush_pair", "kind": "plush_guide", "cx_in": 62.0, "cy_in": 19.0})
	var cfg := RobotConfig.default_config(catalog)
	var warnings := layout.corridor_clearance_warnings(cfg)
	t.assert_gt(warnings.size(), 1, "fixture produces single and paired corridor clearance warnings")

	var arena := ArenaBuilder.new()
	t.tree.root.add_child(arena)
	arena.rebuild_arena(world, layout, true, true)

	var robot := RobotRig3D.new()
	t.tree.root.add_child(robot)
	robot.rebuild_from_config(cfg, Vector3(19.479, 39.0, 0.0), arena.get_arena_surface_y())

	var overlay := SensorOverlay3D.new()
	t.tree.root.add_child(overlay)
	overlay.set_collider_roots([arena, robot])
	overlay.set_layout_model(layout)
	overlay.set_flags({
		"tof_rays": true,
		"camera_cone": true,
		"planned_path": true,
		"clearance_gaps": true,
		"colliders": true,
	})

	var pose_in := Vector3(19.479, 39.0, 0.0)
	var cam_read := SensorSuite.read_camera(pose_in, world.tag_pose_in, world.assigned_box, world.flag_pose_in, true)
	var robot_state := {
		"pose_in": pose_in,
		"sensor_height_in": cfg.sensor_height_in,
	}
	var mission_out := {
		"pose_in": pose_in,
		"tof_hits": [
			{
				"ray": 0,
				"origin_world_in": Vector2(24.479, 39.0),
				"angle_local_rad": 0.0,
				"range_in": 20.0,
				"expected_in": 20.0,
				"world_xy": Vector2(44.479, 39.0),
				"is_vehicle": false,
				"dropped": false,
			},
			{
				"ray": 1,
				"origin_world_in": Vector2(24.479, 41.0),
				"angle_local_rad": 0.35,
				"range_in": 9.0,
				"expected_in": 24.0,
				"world_xy": Vector2(32.9, 44.1),
				"is_vehicle": true,
				"dropped": false,
			},
			{
				"ray": 2,
				"origin_world_in": Vector2(24.479, 37.0),
				"angle_local_rad": -0.35,
				"range_in": -1.0,
				"expected_in": 18.0,
				"world_xy": Vector2(24.479, 37.0),
				"is_vehicle": false,
				"dropped": true,
			},
		],
		"camera_read": cam_read,
		"planned_path_in": PackedVector2Array([
			Vector2(19.479, 39.0),
			Vector2(32.0, 39.0),
			Vector2(36.5, 24.0),
			Vector2(44.0, 16.5),
			Vector2(70.0, 16.5),
		]),
	}

	overlay.record_trail_sample(Vector3(19.479, 39.0, 0.0), false, false, "ENTER")
	overlay.record_trail_sample(Vector3(24.0, 39.0, 0.0), true, false, "ENTER")
	overlay.record_trail_sample(Vector3(30.0, 39.0, 0.0), true, false, "ENTER")
	overlay.record_trail_sample(Vector3(36.5, 24.0, -PI * 0.5), false, true, "LAP")
	t.assert_eq(overlay.get_trail_point_count(), 4, "driven_trail records 4 spaced pose samples")
	t.assert_eq(overlay.get_contact_pin_count(), 2, "driven_trail records 2 rising-edge contact pins (1 wall + 1 vehicle)")
	t.assert_eq(overlay.get_active_pulse_count(), 2, "Wave 49: rising-edge contacts spawn 2 animated impact pulse rings")

	# Wave 49: Contact Heatmap floor overlay aggregates live pins + batch sweep contacts
	overlay.set_batch_heatmap_points([{"x_in": 60.0, "y_in": 12.0, "kind": "vehicle", "seed": 100}, {"x_in": 61.0, "y_in": 12.5, "kind": "vehicle", "seed": 101}])
	overlay.set_flag("contact_heatmap", true)
	overlay.update_overlays(robot_state, mission_out, warnings, world, arena.get_arena_surface_y())
	t.assert_gt(overlay.get_layer_vertex_count("contact_heatmap"), 0, "Wave 49: contact_heatmap renders finite density grid vertices")
	_assert_mesh_vertices_finite(t, overlay.get_layer_mesh("contact_heatmap"), "contact_heatmap")
	overlay.advance_pulses(1.0)
	t.assert_eq(overlay.get_active_pulse_count(), 0, "Wave 49: pulse rings prune cleanly after 0.85 s decay")
	overlay.clear_batch_heatmap_points()
	overlay.set_flag("contact_heatmap", false)

	overlay.update_overlays(robot_state, mission_out, warnings, world, arena.get_arena_surface_y())

	for layer in ["tof_rays", "camera_cone", "planned_path", "driven_trail", "clearance_gaps", "colliders"]:
		var mi := overlay.get_layer_node(layer)
		t.assert_not_null(mi, "overlay layer '%s' node exists" % layer)
		if mi != null:
			t.assert_true(mi.visible, "overlay layer '%s' visible when enabled" % layer)
			t.assert_true(mi.mesh is ImmediateMesh, "overlay layer '%s' uses ImmediateMesh" % layer)
			var vcount := overlay.get_layer_vertex_count(layer)
			t.assert_gt(vcount, 0, "overlay layer '%s' rendered finite line vertices (%d)" % [layer, vcount])
			_assert_mesh_vertices_finite(t, mi.mesh, layer)

	overlay.clear_driven_trail()
	t.assert_eq(overlay.get_trail_point_count(), 0, "clear_driven_trail resets trail samples")
	t.assert_eq(overlay.get_contact_pin_count(), 0, "clear_driven_trail resets contact pins")

	# Wave 26: Online perceived VehicleMap 3D wireframe overlay (sensed_map) renders in sensed_recovery and stays clean in classical
	var sm_state := robot_state.duplicate(true)
	sm_state["controller_mode"] = "sensed_recovery"
	var sm_mission := mission_out.duplicate(true)
	sm_mission["sensed_vehicles"] = [{"id": "vmap_0", "cx_in": 62.0, "cy_in": 13.0, "length_in": 5.0, "width_in": 4.2, "hits": 6}]
	overlay.update_overlays(sm_state, sm_mission, warnings, world, arena.get_arena_surface_y())
	t.assert_gt(overlay.get_layer_vertex_count("sensed_map"), 0, "sensed_map renders 3D wireframe vertices for discovered VehicleMap clusters in sensed_recovery")
	_assert_mesh_vertices_finite(t, overlay.get_layer_mesh("sensed_map"), "sensed_map")
	sm_state["controller_mode"] = "classical"
	overlay.update_overlays(sm_state, sm_mission, warnings, world, arena.get_arena_surface_y())
	t.assert_eq(overlay.get_layer_vertex_count("sensed_map"), 0, "sensed_map stays visually uncluttered in classical mode")

	# Onboard FPV camera hides robot's own camera_cone frustum wireframe without mutating overlay flags
	var onboard_state := robot_state.duplicate(true)
	onboard_state["camera_mode"] = "onboard"
	overlay.update_overlays(onboard_state, mission_out, warnings, world, arena.get_arena_surface_y())
	t.assert_eq(overlay.get_layer_vertex_count("camera_cone"), 0, "onboard camera hides own camera_cone frustum wireframe")

	# Wave 68: Live 3D proximity clearance brackets render on clearance_gaps layer even with zero Build Mode warnings
	var prox_mission := mission_out.duplicate(true)
	prox_mission["clearance_margins"] = {
		"cur_wall_in": 0.65,
		"cur_veh_in": 1.40,
		"min_wall_in": 0.65,
		"min_veh_in": 1.40,
		"wall_bracket": [Vector2(50.0, 22.85), Vector2(50.0, 23.50)],
		"veh_bracket": [Vector2(60.0, 15.0), Vector2(60.0, 16.40)],
	}
	overlay.update_overlays(robot_state, prox_mission, [], world, arena.get_arena_surface_y())
	t.assert_gt(overlay.get_layer_vertex_count("clearance_gaps"), 0, "Wave 68: live proximity brackets emit finite vertices on clearance_gaps with empty warnings")
	_assert_mesh_vertices_finite(t, overlay.get_layer_mesh("clearance_gaps"), "clearance_gaps_wave68")
	# Beyond 6.0 in range -> no live bracket clutter
	prox_mission["clearance_margins"] = {
		"cur_wall_in": 9.5,
		"cur_veh_in": 12.0,
		"min_wall_in": 0.65,
		"min_veh_in": 1.40,
		"wall_bracket": [Vector2(50.0, 14.0), Vector2(50.0, 23.5)],
		"veh_bracket": [Vector2(50.0, 14.0), Vector2(62.0, 14.0)],
	}
	overlay.update_overlays(robot_state, prox_mission, [], world, arena.get_arena_surface_y())
	t.assert_eq(overlay.get_layer_vertex_count("clearance_gaps"), 0, "Wave 68: proximity brackets stay hidden when > 6.0 in away")
	t.assert_true(bool(overlay.get_flags().get("camera_cone", false)), "onboard camera preserves camera_cone overlay flag")
	onboard_state["camera_mode"] = "orbit"
	overlay.update_overlays(onboard_state, mission_out, warnings, world, arena.get_arena_surface_y())
	t.assert_gt(overlay.get_layer_vertex_count("camera_cone"), 0, "returning to orbit restores camera_cone frustum wireframe")

	# Wave 73: Curvature-colored 3D planned route, periodic flow chevrons, and EKF ghost trail (live + replay)
	var straight_pts := PackedVector2Array([Vector2(10.0, 12.0), Vector2(30.0, 12.0), Vector2(50.0, 12.0)])
	var straight_curv := SensorOverlay3D.compute_path_segment_curvatures(straight_pts)
	t.assert_eq(straight_curv.size(), 2, "Wave 73: straight path yields 2 curvature samples")
	t.assert_near(float(straight_curv[0]), 0.0, 1e-4, "Wave 73: straight path segment has zero curvature severity")
	var bend_pts := PackedVector2Array([
		Vector2(44.0, 12.0),
		Vector2(70.0, 12.0),
		Vector2(80.0, 12.0),
		Vector2(85.0, 18.0),
		Vector2(85.0, 30.0),
		Vector2(80.0, 36.0),
		Vector2(44.0, 36.0),
	])
	var bend_curv := SensorOverlay3D.compute_path_segment_curvatures(bend_pts)
	t.assert_eq(bend_curv.size(), bend_pts.size() - 1, "Wave 73: hairpin path yields N-1 curvature samples")
	t.assert_gt(float(bend_curv[2]), 0.45, "Wave 73: hairpin apex segment registers high curvature severity")
	t.assert_lt(float(bend_curv[0]), float(bend_curv[2]), "Wave 73: straight entry has lower curvature than hairpin apex")
	var col_straight := SensorOverlay3D.curvature_to_color(0.0)
	var col_hairpin := SensorOverlay3D.curvature_to_color(1.0)
	t.assert_gt(col_straight.b, col_straight.r, "Wave 73: straightaway color is cyan-dominant")
	t.assert_gt(col_hairpin.r, col_hairpin.b, "Wave 73: sharp hairpin color is coral/red-dominant")

	var w73_mission := mission_out.duplicate(true)
	w73_mission["planned_path_in"] = bend_pts
	overlay.update_overlays(robot_state, w73_mission, [], world, arena.get_arena_surface_y())
	t.assert_gt(overlay.get_planned_path_chevron_count(), 5, "Wave 73: planned_path emits periodic directional flow chevrons (%d)" % overlay.get_planned_path_chevron_count())
	t.assert_gt(overlay.get_last_path_max_curvature(), 0.45, "Wave 73: planned_path tracks peak curvature severity")
	var pp_mesh := overlay.get_layer_mesh("planned_path")
	_assert_mesh_vertices_finite(t, pp_mesh, "planned_path_wave73")
	var pp_arrays := pp_mesh.surface_get_arrays(0)
	var pp_colors: PackedColorArray = pp_arrays[Mesh.ARRAY_COLOR] as PackedColorArray
	var saw_cool := false
	var saw_warm := false
	for c in pp_colors:
		if c.b > 0.8 and c.r < 0.5:
			saw_cool = true
		if c.r > 0.9 and c.b < 0.5:
			saw_warm = true
	t.assert_true(saw_cool and saw_warm, "Wave 73: planned_path vertex colors span cool straightaways and warm high-curvature turns")

	overlay.clear_driven_trail()
	overlay.record_trail_sample(Vector3(20.0, 39.0, 0.0), false, false, "ENTER", Vector3(20.2, 39.4, 0.0))
	overlay.record_trail_sample(Vector3(26.0, 39.0, 0.0), false, false, "ENTER", Vector3(26.4, 39.6, 0.0))
	overlay.record_trail_sample(Vector3(32.0, 39.0, 0.0), false, false, "LAP", Vector3(32.8, 39.8, 0.0))
	t.assert_eq(overlay.get_trail_point_count(), 3, "Wave 73: ground-truth driven trail records 3 samples")
	t.assert_eq(overlay.get_ekf_trail_point_count(), 3, "Wave 73: EKF ghost trail records 3 samples")
	var st_ekf_off := robot_state.duplicate(true)
	st_ekf_off["ekf_ghost_visible"] = false
	st_ekf_off["replay_active"] = false
	overlay.update_overlays(st_ekf_off, w73_mission, [], world, arena.get_arena_surface_y())
	var v_gt_only := overlay.get_layer_vertex_count("driven_trail")
	t.assert_gt(v_gt_only, 0, "Wave 73: ground-truth driven trail renders when EKF ghost & replay are off")

	var st_ekf_on := robot_state.duplicate(true)
	st_ekf_on["ekf_ghost_visible"] = true
	st_ekf_on["replay_active"] = false
	overlay.update_overlays(st_ekf_on, w73_mission, [], world, arena.get_arena_surface_y())
	var v_with_ekf := overlay.get_layer_vertex_count("driven_trail")
	t.assert_gt(v_with_ekf, v_gt_only, "Wave 73: enabling EKF ghost adds dashed EKF trail vertices (%d > %d)" % [v_with_ekf, v_gt_only])
	_assert_mesh_vertices_finite(t, overlay.get_layer_mesh("driven_trail"), "driven_trail_ekf_wave73")

	var st_replay_on := robot_state.duplicate(true)
	st_replay_on["ekf_ghost_visible"] = false
	st_replay_on["replay_active"] = true
	overlay.update_overlays(st_replay_on, w73_mission, [], world, arena.get_arena_surface_y())
	t.assert_eq(overlay.get_layer_vertex_count("driven_trail"), v_with_ekf, "Wave 73: replay_active also renders EKF ghost trail even when EKF ghost toggle is off")

	# Wave 73: MatchReplay preserves ekf_pose_in across record/export/import and get_trails_up_to
	var rep73 := MatchReplay.new()
	rep73.record_sample(0.0, Vector3(20.0, 39.0, 0.0), Vector2.ZERO, 0.0, 0.0, false, "ENTER", 0, 10, 0.0, Transform3D.IDENTITY, Transform3D.IDENTITY, [] as Array[Transform3D], false, false, Vector3(20.3, 39.2, 0.0))
	rep73.record_sample(0.10, Vector3(25.0, 39.0, 0.0), Vector2.ZERO, 0.0, 0.0, false, "LAP", 0, 10, 0.0, Transform3D.IDENTITY, Transform3D.IDENTITY, [] as Array[Transform3D], false, false, Vector3(25.6, 39.5, 0.0))
	var rep73_dict := rep73.export_replay_dict({"test": true})
	var rep73_imp := MatchReplay.new()
	var imp73_res := rep73_imp.import_replay_dict(rep73_dict)
	t.assert_true(bool(imp73_res.get("ok", false)), "Wave 73: MatchReplay round-trips ekf_pose_in cleanly")
	var trails73 := rep73_imp.get_trails_up_to(1)
	var gt73: PackedVector2Array = trails73.get("ground_truth", PackedVector2Array()) as PackedVector2Array
	var ekf73: PackedVector2Array = trails73.get("ekf", PackedVector2Array()) as PackedVector2Array
	t.assert_eq(gt73.size(), 2, "Wave 73: get_trails_up_to returns 2 ground-truth points")
	t.assert_eq(ekf73.size(), 2, "Wave 73: get_trails_up_to returns 2 EKF ghost points")
	t.assert_near(ekf73[1].x, 25.6, 1e-2, "Wave 73: imported replay preserves distinct EKF trail X coordinate")

	# Wave 73 robustness: NaN-safe curvature, sparse long EKF dash span, legacy & malformed replay ekf_pose_in fallback
	var nan_curv := SensorOverlay3D.compute_path_segment_curvatures(PackedVector2Array([Vector2(0.0, 0.0), Vector2(NAN, 5.0), Vector2(20.0, 0.0)]))
	t.assert_eq(nan_curv.size(), 2, "Wave 73: NaN path still returns N-1 curvature entries")
	t.assert_true(is_finite(float(nan_curv[0])) and is_finite(float(nan_curv[1])), "Wave 73: NaN path curvature safely returns finite zeroes")
	overlay.set_trail_points(PackedVector2Array([Vector2(10.0, 12.0), Vector2(90.0, 12.0)]), PackedVector2Array([Vector2(10.0, 12.0), Vector2(90.0, 12.0)]))
	overlay.update_overlays(st_ekf_on, w73_mission, [], world, arena.get_arena_surface_y())
	t.assert_gt(overlay.get_layer_vertex_count("driven_trail"), 110, "Wave 73: 80 in sparse EKF segment dashes across full span without 64-step truncation")
	var legacy_dict := rep73_dict.duplicate(true)
	var leg_frames: Array = legacy_dict["frames"] as Array
	(leg_frames[0] as Dictionary).erase("ekf_pose_in")
	(leg_frames[1] as Dictionary)["ekf_pose_in"] = [null, "bad", 0.0]
	var rep73_leg := MatchReplay.new()
	var imp73_leg := rep73_leg.import_replay_dict(legacy_dict)
	t.assert_true(bool(imp73_leg.get("ok", false)), "Wave 73: legacy/malformed ekf_pose_in replay imports cleanly without error")
	var leg_trails := rep73_leg.get_trails_up_to(1)
	var leg_ekf: PackedVector2Array = leg_trails.get("ekf", PackedVector2Array()) as PackedVector2Array
	t.assert_eq(leg_ekf.size(), 2, "Wave 73: legacy/malformed ekf_pose_in falls back to pose_in trail")
	t.assert_near(leg_ekf[1].x, 25.0, 1e-2, "Wave 73: malformed ekf_pose_in falls back to pose_in X=25.0 (not 0.0)")

	overlay.clear_driven_trail()
	t.assert_eq(overlay.get_ekf_trail_point_count(), 0, "Wave 73: clear_driven_trail resets EKF ghost trail")

	# Wave 78: Reference Ghost 3D overlay defaults OFF at boot, draws finite gold dashed ribbon + ring when enabled
	t.assert_false(overlay.is_flag_enabled("reference_ghost"), "Wave 78: reference_ghost overlay starts OFF by default")
	var rg_node := overlay.get_layer_node("reference_ghost")
	t.assert_not_null(rg_node, "Wave 78: SensorOverlay3D creates Overlay_reference_ghost layer node")
	if rg_node != null:
		t.assert_false(rg_node.visible, "Wave 78: Overlay_reference_ghost starts hidden at boot")
	var rg_pts := PackedVector2Array([Vector2(20.0, 39.0), Vector2(36.0, 24.0), Vector2(60.0, 12.0), Vector2(80.0, 12.0)])
	overlay.set_reference_ghost_trail(rg_pts, Vector3(60.0, 12.0, 0.25), 4.25)
	overlay.set_flag("reference_ghost", true)
	overlay.update_overlays(robot_state, mission_out, warnings, world, arena.get_arena_surface_y())
	t.assert_eq(overlay.get_reference_ghost_point_count(), 4, "Wave 78: set_reference_ghost_trail stores reference trajectory points")
	t.assert_gt(overlay.get_layer_vertex_count("reference_ghost"), 30, "Wave 78: enabled reference_ghost emits non-empty dashed ribbon + synced ghost ring")
	_assert_mesh_vertices_finite(t, overlay.get_layer_mesh("reference_ghost"), "reference_ghost")
	overlay.clear_reference_ghost()
	t.assert_eq(overlay.get_reference_ghost_point_count(), 0, "Wave 78: clear_reference_ghost removes trail points")
	overlay.set_flag("reference_ghost", false)

	var chevrons := arena.find_child("TrackDirectionChevrons", true, false) as MeshInstance3D
	t.assert_not_null(chevrons, "ArenaBuilder builds TrackDirectionChevrons floor markings")
	if chevrons != null:
		t.assert_eq(str(chevrons.get_meta("track_direction", "")), "ccw", "CCW world paints CCW direction chevrons")
	var cw_world := RulesetWorld.build(catalog, "world-cw-line-sq-adv-align", "cad_1x1", 1.0, 100)
	arena.rebuild_arena(cw_world, ArenaLayoutModel.from_world(cw_world), true, false)
	var cw_chevrons := arena.find_child("TrackDirectionChevrons", true, false) as MeshInstance3D
	t.assert_not_null(cw_chevrons, "CW world builds TrackDirectionChevrons floor markings")
	if cw_chevrons != null:
		t.assert_eq(str(cw_chevrons.get_meta("track_direction", "")), "cw", "CW world updates direction chevrons to cw")
	arena.rebuild_arena(world, layout, true, false)

	# Verify wall vs vehicle vs dropout color distinction on tof_rays
	var tof_mesh := overlay.get_layer_mesh("tof_rays")
	t.assert_not_null(tof_mesh, "tof_rays ImmediateMesh exists")
	if tof_mesh != null and tof_mesh.get_surface_count() > 0:
		var arrays := tof_mesh.surface_get_arrays(0)
		var colors: PackedColorArray = arrays[Mesh.ARRAY_COLOR]
		var saw_wall_green := false
		var saw_veh_amber_red := false
		var saw_drop_gray := false
		for c in colors:
			if c.g > 0.7 and c.r < 0.4:
				saw_wall_green = true
			elif c.r > 0.75 and c.g < 0.55:
				saw_veh_amber_red = true
			elif absf(c.r - c.g) < 0.15 and absf(c.g - c.b) < 0.15:
				saw_drop_gray = true
		t.assert_true(saw_wall_green, "tof_rays draws green line for mapped wall hit")
		t.assert_true(saw_veh_amber_red, "tof_rays draws amber/red line for vehicle hit")
		t.assert_true(saw_drop_gray, "tof_rays draws muted gray dashed line for dropout")

	# Toggle individual flags off and verify clean hiding
	overlay.set_flags({
		"tof_rays": false,
		"camera_cone": false,
		"planned_path": false,
		"clearance_gaps": false,
		"colliders": false,
	})
	overlay.update_overlays(robot_state, mission_out, warnings, world, arena.get_arena_surface_y())
	for layer in ["tof_rays", "camera_cone", "planned_path", "clearance_gaps", "colliders"]:
		var mi := overlay.get_layer_node(layer)
		if mi != null:
			t.assert_false(mi.visible, "overlay layer '%s' hidden when toggled false" % layer)

	t.tree.root.remove_child(overlay)
	overlay.free()
	t.tree.root.remove_child(robot)
	robot.free()
	t.tree.root.remove_child(arena)
	arena.free()

	var end_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)
	t.assert_eq(int(end_orphans), int(base_orphans), "SensorOverlay3D cleanup leaks zero orphan nodes")


func _test_build_mode_controller_all_operations_and_warnings(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return

	var base_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)
	var world := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100)
	var layout := ArenaLayoutModel.from_world(world)
	var cfg := RobotConfig.default_config(catalog)

	var arena := ArenaBuilder.new()
	t.tree.root.add_child(arena)
	arena.rebuild_arena(world, layout, true, true)

	var bm := BuildModeController.new()
	t.tree.root.add_child(bm)
	bm.bind(arena, layout, world, cfg, true, true)

	var layout_change_count := [0]
	bm.layout_changed.connect(func(_warnings: Array[Dictionary]) -> void:
		layout_change_count[0] += 1
	)

	t.assert_false(bm.is_active(), "BuildModeController starts inactive")
	bm.set_active(true)
	t.assert_true(bm.is_active(), "BuildModeController activates")

	# 1. Place plush_guide in tight low corridor -> succeeds without blocking & emits clearance warning
	var init_plush_count := arena.get_plush_bodies().size()
	bm.set_selected_kind("plush_guide")
	var p_res := bm.place_at_arena_in(Vector2(62.0, 12.25), 0.0)
	t.assert_true(bool(p_res.get("ok", false)), "tight plush_guide placement is NOT blocked")
	var placed_plush_id := str(p_res.get("id", ""))
	t.assert_false(placed_plush_id.is_empty(), "placed plush_guide has ID")
	t.assert_eq(arena.get_plush_bodies().size(), init_plush_count + 1, "live arena rebuild adds plush body")
	t.assert_gt(layout_change_count[0], 0, "place emits layout_changed signal")

	var warnings := bm.get_clearance_warnings()
	t.assert_gt(warnings.size(), 0, "tight plush_guide produces corridor clearance warning")
	var found_plush_warn := false
	for w in warnings:
		if str(w.get("item_id", "")).contains(placed_plush_id):
			found_plush_warn = true
	t.assert_true(found_plush_warn, "clearance warning references placed plush_guide")

	# 2. Drag/move, rotate (15 deg snap), resize, delete plush_guide
	bm.move_selected(Vector2(64.5, 13.0))
	var moved_item := layout.get_item(placed_plush_id)
	t.assert_near(float(moved_item.get("cx_in", 0.0)), 64.5, 1e-4, "move_selected updates cx_in")
	t.assert_near(float(moved_item.get("cy_in", 0.0)), 13.0, 1e-4, "move_selected updates cy_in")

	bm.set_rotation_snap(true, 15.0)
	bm.rotate_selected(12.0) # snaps 12 deg -> 15 deg
	var rot1 := layout.get_item(placed_plush_id)
	t.assert_near(rad_to_deg(float(rot1.get("yaw_rad", -99.0))), 15.0, 1e-3, "rotate_selected snaps to 15 deg")
	bm.rotate_selected(30.0) # 15 + 30 = 45 deg
	var rot2 := layout.get_item(placed_plush_id)
	t.assert_near(rad_to_deg(float(rot2.get("yaw_rad", -99.0))), 45.0, 1e-3, "rotate_selected accumulates 15 deg steps")

	bm.resize_selected(Vector2(10.0, 6.0))
	var resized_plush := layout.get_item(placed_plush_id)
	t.assert_near(float(resized_plush.get("length_in", 0.0)), 10.0, 1e-4, "resize_selected updates length_in")
	t.assert_near(float(resized_plush.get("width_in", 0.0)), 6.0, 1e-4, "resize_selected updates width_in")

	t.assert_true(bm.delete_selected(), "delete_selected removes selected plush_guide")
	t.assert_eq(arena.get_plush_bodies().size(), init_plush_count, "live rebuild removes deleted plush body")
	t.assert_false(bm.delete_selected(), "delete_selected returns false when nothing selected")

	# 3. Place, manipulate, and delete human_disc, tag_post, pit_rail, plush_small, flag_post
	bm.set_selected_kind("human_disc")
	var h_res := bm.place_at_arena_in(Vector2(38.0, 39.0), 0.0)
	t.assert_true(bool(h_res.get("ok", false)), "human_disc places")
	t.assert_eq(arena.get_human_bodies().size(), 1, "live rebuild spawns human_disc body")
	bm.resize_selected(Vector2(12.0, 12.0))
	var h_item := layout.get_item(str(h_res.get("id", "")))
	t.assert_near(float(h_item.get("radius_in", 0.0)), 6.0, 1e-4, "human_disc resize updates radius_in")
	bm.move_selected(Vector2(40.0, 39.0))
	t.assert_near(float(layout.get_item(str(h_res.get("id", ""))).get("cx_in", 0.0)), 40.0, 1e-4, "human_disc moves")
	t.assert_true(bm.delete_selected(), "human_disc deletes")
	t.assert_eq(arena.get_human_bodies().size(), 0, "live rebuild removes human_disc body")

	bm.set_selected_kind("tag_post")
	var t_res := bm.place_at_arena_in(Vector2(29.0, 41.0), 15.0)
	t.assert_true(bool(t_res.get("ok", false)), "tag_post places")
	bm.rotate_selected(15.0)
	t.assert_near(rad_to_deg(float(layout.get_item(str(t_res.get("id", ""))).get("yaw_rad", 0.0))), 30.0, 1e-3, "tag_post rotates")
	t.assert_true(bm.delete_selected(), "tag_post deletes")

	bm.set_selected_kind("plush_small")
	var ps_res := bm.place_at_arena_in(Vector2(50.0, 34.0), 0.0)
	t.assert_true(bool(ps_res.get("ok", false)), "plush_small places")
	t.assert_true(bm.delete_selected(), "plush_small deletes")

	bm.set_selected_kind("flag_post")
	var fp_res := bm.place_at_arena_in(Vector2(31.0, 40.0), 0.0)
	t.assert_true(bool(fp_res.get("ok", false)), "flag_post places")
	t.assert_true(bm.delete_selected(), "flag_post deletes")

	var init_rail_count := arena.get_pit_rail_bodies().size()
	bm.set_selected_kind("pit_rail")
	var r_res := bm.place_at_arena_in(Vector2(8.0, 20.0), 0.0)
	t.assert_true(bool(r_res.get("ok", false)), "pit_rail places")
	t.assert_eq(arena.get_pit_rail_bodies().size(), init_rail_count + 1, "live rebuild adds custom pit_rail")
	bm.resize_selected(Vector2(8.0, 1.5))
	t.assert_near(float(layout.get_item(str(r_res.get("id", ""))).get("length_in", 0.0)), 8.0, 1e-4, "pit_rail resizes")
	t.assert_true(bm.delete_selected(), "pit_rail deletes")
	t.assert_eq(arena.get_pit_rail_bodies().size(), init_rail_count, "live rebuild removes custom pit_rail")

	# 4. Raycast-to-arena-plane & pointer press/drag/release inside a SubViewport
	var svp := SubViewport.new()
	svp.size = Vector2i(800, 600)
	t.tree.root.add_child(svp)
	var test_cam := Camera3D.new()
	svp.add_child(test_cam)
	test_cam.global_position = Vector3(0.0, arena.get_arena_surface_y() + 1.5, 0.0)
	test_cam.look_at(Vector3(0.0, arena.get_arena_surface_y(), 0.0), Vector3.FORWARD)
	var ray_hit: Variant = bm.ray_to_arena_in(test_cam, Vector2(400.0, 300.0))
	t.assert_true(ray_hit is Vector2, "ray_to_arena_in returns Vector2 when camera looks at table")
	if ray_hit is Vector2:
		var hit_v2: Vector2 = ray_hit
		t.assert_near(hit_v2.x, 48.0, 0.25, "center ray hits arena center x=48 in")
		t.assert_near(hit_v2.y, 24.0, 0.25, "center ray hits arena center y=24 in")

	bm.set_selected_kind("plush_guide")
	var press_res: Dictionary = bm.handle_pointer_press(test_cam, Vector2(400.0, 300.0))
	t.assert_true(bool(press_res.get("handled", false)), "handle_pointer_press places/selects item on table")
	var drag_ok: bool = bm.handle_pointer_drag(test_cam, Vector2(450.0, 300.0))
	t.assert_true(drag_ok, "handle_pointer_drag moves selected item across table")
	bm.handle_pointer_release()
	var dragged_item := bm.get_selected_item()
	t.assert_gt(float(dragged_item.get("cx_in", 48.0)), 48.5, "pointer drag shifted item +X across table")
	t.assert_true(bm.delete_selected(), "cleanup pointer-placed item")

	# Skyward camera ray returns null cleanly
	test_cam.look_at(Vector3(0.0, arena.get_arena_surface_y() + 5.0, -1.0), Vector3.UP)
	t.assert_null(bm.ray_to_arena_in(test_cam, Vector2(400.0, 300.0)), "skyward camera ray returns null")

	t.tree.root.remove_child(svp)
	svp.free()
	t.tree.root.remove_child(bm)
	bm.free()
	t.tree.root.remove_child(arena)
	arena.free()

	var end_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)
	t.assert_eq(int(end_orphans), int(base_orphans), "BuildModeController cleanup leaks zero orphan nodes")


func _assert_mesh_vertices_finite(t: TestHarness, mesh: Mesh, label: String) -> void:
	if mesh == null:
		return
	for s_idx in range(mesh.get_surface_count()):
		var arrays := mesh.surface_get_arrays(s_idx)
		var verts: PackedVector3Array = arrays[Mesh.ARRAY_VERTEX]
		for v in verts:
			if not (is_finite(v.x) and is_finite(v.y) and is_finite(v.z)):
				t.fail("non-finite vertex in overlay '%s': %s" % [label, str(v)])
				return
	t.assertions_passed += 1
