extends RefCounted


func run(t: TestHarness) -> void:
	_test_vehicle_map_multiface_obb_and_cov_inflate(t)
	_test_camera_occlusion_foreshortening_and_blur(t)
	_test_fpv_reticle_overlay_upgrades(t)
	_test_wave1_slab_raycast_and_cadence_obb_cache(t)
	_test_v12_wave3_vehicle_map_hygiene_and_cap(t)


func _test_vehicle_map_multiface_obb_and_cov_inflate(t: TestHarness) -> void:
	# 1. Covariance clearance inflation math
	t.assert_near(SensorSuite.compute_cov_clearance_inflate_in(0.0), 0.0, 1e-6, "zero cov trace gives 0.0 inflate")
	t.assert_near(SensorSuite.compute_cov_clearance_inflate_in(-1.5), 0.0, 1e-6, "negative cov trace clamps to 0.0")
	t.assert_near(SensorSuite.compute_cov_clearance_inflate_in(NAN), 0.0, 1e-6, "NaN cov trace clamps to 0.0")
	t.assert_near(SensorSuite.compute_cov_clearance_inflate_in(0.64), 0.8, 1e-6, "sqrt(0.64) == 0.8 in inflate")
	t.assert_near(SensorSuite.compute_cov_clearance_inflate_in(16.0), 2.5, 1e-6, "large cov trace clamps to 2.5 in")
	t.assert_near(SensorSuite.VehicleMap.compute_cov_clearance_inflate_in(4.0), 2.0, 1e-6, "VehicleMap static helper matches SensorSuite")

	# 2. Multi-face L-shape corner scan recovers rotated OBB yaw & true dimensions
	# Create a 5.0 x 4.2 in plush car at (60.0, 12.0) rotated 35 deg, scanned with default 8.55 x 8.2 VehicleMap
	var true_cx := 60.0
	var true_cy := 12.0
	var true_yaw := deg_to_rad(35.0)
	var true_len := 5.0
	var true_wid := 4.2
	var ax := Vector2(cos(true_yaw), sin(true_yaw))
	var ay := Vector2(-ax.y, ax.x)
	var center := Vector2(true_cx, true_cy)

	var l_hits: Array[Dictionary] = []
	# West-facing front face (-0.5*true_len along ax, spanning full width along ay)
	for i in range(6):
		var frac := -0.5 + float(i) / 5.0
		var pt := center - ax * (0.5 * true_len) + ay * (frac * true_wid)
		l_hits.append({"is_vehicle": true, "dropped": false, "origin_world_in": Vector2(46.0, 10.0), "world_xy": pt})
	# South-facing side face (-0.5*true_wid along ay, spanning full length along ax)
	for j in range(1, 6):
		var frac := -0.5 + float(j) / 5.0
		var pt := center + ax * (frac * true_len) - ay * (0.5 * true_wid)
		l_hits.append({"is_vehicle": true, "dropped": false, "origin_world_in": Vector2(58.0, 3.0), "world_xy": pt})

	var vm_obb := SensorSuite.VehicleMap.new(3, 6.0, 8.55, 8.2, SensorSuite.CENTRE_Y_IN, true)
	vm_obb.add(l_hits, Vector3(46.0, 10.0, 0.0))
	var obb_vehs := vm_obb.vehicles()
	t.assert_eq(obb_vehs.size(), 1, "L-shape hit cloud produces 1 OBB cluster")
	if obb_vehs.size() == 1:
		var v: Dictionary = obb_vehs[0]
		t.assert_true(bool(v.get("obb_fitted", false)), "multi-face L-shape activates PCA/L-shape OBB override")
		t.assert_near(float(v.get("cx_in", 0.0)), true_cx, 0.25, "OBB recovers center x=60.0")
		t.assert_near(float(v.get("cy_in", 0.0)), true_cy, 0.25, "OBB recovers center y=12.0")
		var yaw_err := absf(SensorSuite.wrap_angle(float(v.get("yaw_rad", 0.0)) - true_yaw))
		yaw_err = minf(yaw_err, absf(yaw_err - PI))
		t.assert_lt(yaw_err, deg_to_rad(3.0), "OBB yaw within 3 deg of 35 deg (got %.2f deg)" % rad_to_deg(float(v.get("yaw_rad", 0.0))))
		t.assert_near(float(v.get("length_in", 0.0)), true_len, 0.25, "OBB overrides catalog 8.55 in with observed 5.0 in length")
		t.assert_near(float(v.get("width_in", 0.0)), true_wid, 0.25, "OBB overrides catalog 8.2 in with observed 4.2 in width")

	# Inflated query expands footprint dimensions by 2 * inflate_in without altering base cluster
	var inf_in := SensorSuite.compute_cov_clearance_inflate_in(0.25) # 0.5 in
	var obb_inf := vm_obb.vehicles(inf_in)
	if obb_inf.size() == 1:
		t.assert_near(float(obb_inf[0]["length_in"]), float(obb_vehs[0]["length_in"]) + 1.0, 0.02, "vehicles(0.5) inflates length by 1.0 in")
		t.assert_near(float(obb_inf[0]["width_in"]), float(obb_vehs[0]["width_in"]) + 1.0, 0.02, "vehicles(0.5) inflates width by 1.0 in")
		var poly_base := SensorSuite.obstacle_to_polygon(obb_vehs[0], 0.0)
		var poly_inf := SensorSuite.obstacle_to_polygon(obb_vehs[0], inf_in)
		t.assert_gt(SensorSuite._poly_area(poly_inf), SensorSuite._poly_area(poly_base) + 5.0, "inflated obstacle polygon has larger area")

	# 3. Track window cap (MAX_TRACK_POINTS=28), age decay (0.94), and outlier gate (8.5 in)
	for step_k in range(8):
		var frame_hits: Array[Dictionary] = []
		for m in range(5):
			var frac := -0.5 + float(m) / 4.0
			frame_hits.append({
				"is_vehicle": true,
				"dropped": false,
				"origin_world_in": Vector2(46.0, 10.0),
				"world_xy": center - ax * (0.5 * true_len) + ay * (frac * true_wid),
			})
		vm_obb.add(frame_hits, Vector3(46.0, 10.0, 0.0))
	t.assert_eq((vm_obb.clusters[0]["points"] as Array).size(), SensorSuite.VehicleMap.MAX_TRACK_POINTS, "track cloud caps at MAX_TRACK_POINTS=28")
	var pw: Array = vm_obb.clusters[0].get("point_weights", [])
	t.assert_eq(pw.size(), SensorSuite.VehicleMap.MAX_TRACK_POINTS, "point_weights matches capped track window")
	t.assert_lt(float(pw[0]), float(pw[pw.size() - 1]), "older track hits have smaller exponential age weight than newest hits")

	# Outlier spike > 8.5 in away does not merge into existing OBB cluster
	vm_obb.add([{"is_vehicle": true, "dropped": false, "origin_world_in": Vector2(46.0, 10.0), "world_xy": Vector2(71.0, 12.0)}], Vector3(46.0, 10.0, 0.0))
	t.assert_eq(vm_obb.clusters.size(), 2, "hit > 8.5 in from existing cluster is gated out as separate candidate")

	# 4. Single front-face hits do NOT trigger OBB override (preserves Wave 52/77 center back-projection)
	var vm_single := SensorSuite.VehicleMap.new(2, 4.25, 5.0, 4.2, SensorSuite.CENTRE_Y_IN, true)
	var single_hits: Array[Dictionary] = []
	for s_i in range(12):
		single_hits.append({
			"is_vehicle": true,
			"dropped": false,
			"origin_world_in": Vector2(48.0, 5.2),
			"world_xy": Vector2(64.41, 3.3 + float(s_i) * 0.34),
		})
	vm_single.add(single_hits, Vector3(48.0, 5.2, 0.0))
	var sv := vm_single.vehicles()
	t.assert_eq(sv.size(), 1, "single front-face cloud produces 1 cluster")
	if sv.size() == 1:
		t.assert_false(bool(sv[0].get("obb_fitted", true)), "single front-face does NOT activate OBB override")
		t.assert_near(float(sv[0]["yaw_rad"]), 0.0, 1e-6, "single front-face preserves yaw_rad = 0.0")
		t.assert_near(float(sv[0]["cx_in"]), 66.91, 0.1, "single front-face preserves +2.5 in back-projection")


func _test_camera_occlusion_foreshortening_and_blur(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	t.assert_not_null(catalog, "catalog loads for camera test")
	if catalog == null:
		return
	var world := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100)
	t.assert_not_null(world, "world builds for camera test")
	if world == null:
		return

	var tag_pose := Vector2(28.0, 39.0)
	var flag_pose := Vector2(30.0, 39.0)

	# 1. Clear line of sight with occlusion enabled
	var cam_clear := SensorSuite.read_camera(
		Vector3(19.479, 39.0, 0.0),
		tag_pose,
		2,
		flag_pose,
		true,
		SensorSuite.CAMERA_FORWARD_IN,
		SensorSuite.CAMERA_FOV_RAD,
		SensorSuite.CAMERA_MAX_RANGE_IN,
		{"world": world, "plush_obstacles": []}
	)
	t.assert_true(bool(cam_clear.get("tag_visible", false)), "clear sightline sees AprilTag")
	t.assert_false(bool(cam_clear.get("tag_occluded", true)), "clear sightline tag_occluded == false")
	t.assert_near(float(cam_clear.get("tag_cos_incidence", 0.0)), 1.0, 1e-4, "head-on view has cos_incidence=1.0")
	t.assert_near(float(cam_clear.get("tag_apparent_width_mm", 0.0)), 37.8, 0.05, "head-on 41h12 inner quad width is 37.8 mm")

	# 2. Barrier occlusion (pit divider x=[26.479, 27.999], y=[16.026, 31.979] blocks sightline from (16, 24) to tag at (34, 24))
	var cam_bar := SensorSuite.read_camera(
		Vector3(16.0, 24.0, 0.0),
		Vector2(34.0, 24.0),
		1,
		Vector2(36.0, 24.0),
		true,
		SensorSuite.CAMERA_FORWARD_IN,
		SensorSuite.CAMERA_FOV_RAD,
		SensorSuite.CAMERA_MAX_RANGE_IN,
		{"world": world, "plush_obstacles": []}
	)
	t.assert_false(bool(cam_bar.get("tag_visible", true)), "pit divider occludes AprilTag behind it")
	t.assert_true(bool(cam_bar.get("tag_occluded", false)), "tag_occluded == true behind pit divider")
	t.assert_eq(str(cam_bar.get("tag_occlusion_reason", "")), "barrier", "occlusion reason is barrier")
	t.assert_false(bool(cam_bar.get("flag_visible", true)), "pit divider occludes Start Flag behind it")
	t.assert_true(bool(cam_bar.get("flag_occluded", false)), "flag_occluded == true behind pit divider")

	# 3. Intervening plush polygon occludes Start Flag, AprilTag, and a farther plush target
	var plush_obs := [
		{"id": "blocker_plush", "cx_in": 26.0, "cy_in": 39.0, "yaw_rad": 0.0, "length_in": 5.0, "width_in": 4.2},
		{"id": "rear_plush", "cx_in": 34.0, "cy_in": 39.0, "yaw_rad": 0.0, "length_in": 5.0, "width_in": 4.2},
	]
	var cam_plush := SensorSuite.read_camera(
		Vector3(16.0, 39.0, 0.0),
		tag_pose,
		3,
		flag_pose,
		true,
		SensorSuite.CAMERA_FORWARD_IN,
		SensorSuite.CAMERA_FOV_RAD,
		SensorSuite.CAMERA_MAX_RANGE_IN,
		{"world": world, "plush_obstacles": plush_obs}
	)
	t.assert_false(bool(cam_plush.get("tag_visible", true)), "plush car occludes AprilTag behind it")
	t.assert_true(bool(cam_plush.get("tag_occluded", false)), "tag_occluded == true behind plush")
	t.assert_eq(str(cam_plush.get("tag_occlusion_reason", "")), "plush", "occlusion reason is plush")
	var p_targets: Array = cam_plush.get("plush_targets", [])
	t.assert_eq(p_targets.size(), 2, "plush_targets reports both plush targets")
	if p_targets.size() == 2:
		t.assert_true(bool(p_targets[0].get("visible", false)), "front blocker_plush is visible")
		t.assert_false(bool(p_targets[1].get("visible", true)), "rear_plush behind blocker_plush is occluded")
		t.assert_eq(str(p_targets[1].get("occlusion_reason", "")), "plush", "rear_plush occlusion reason is plush")

	# 4. cos(incidence) foreshortening of 37.8 mm 41h12 quad (degrades when abs(cos) < 0.25)
	# Place camera along ray at ~81.37 deg off tag_normal (-1, 0): cos(alpha) = 0.15 < 0.25
	var dir_oblique := Vector2(-0.15, -sqrt(1.0 - 0.15 * 0.15)).normalized()
	var cam_pos_far := tag_pose + dir_oblique * 25.0 # 25 in > 36 * (0.15/0.25) = 21.6 in
	var heading_far := atan2(-dir_oblique.y, -dir_oblique.x)
	var pose_far := Vector3(
		cam_pos_far.x - SensorSuite.CAMERA_FORWARD_IN * cos(heading_far),
		cam_pos_far.y - SensorSuite.CAMERA_FORWARD_IN * sin(heading_far),
		heading_far
	)
	var cam_obl_far := SensorSuite.read_camera(pose_far, tag_pose, 2, flag_pose, true)
	t.assert_near(float(cam_obl_far.get("tag_cos_incidence", 0.0)), 0.15, 0.01, "oblique incidence cos(alpha) ~ 0.15")
	t.assert_near(float(cam_obl_far.get("tag_apparent_width_mm", 0.0)), 37.8 * 0.15, 0.2, "apparent width shrinks to 37.8 * 0.15 mm")
	t.assert_gt(float(cam_obl_far.get("tag_range_sigma_in", 0.0)), 1.5, "oblique incidence < 0.25 increases range sigma")
	t.assert_false(bool(cam_obl_far.get("tag_visible", true)), "oblique tag lock drops beyond foreshortened effective max range (25 > 21.6 in)")
	t.assert_true(bool(cam_obl_far.get("tag_foreshortened_lost", false)), "tag_foreshortened_lost flagged when oblique lock drops")

	# Inside foreshortened effective range (12 in < 21.6 in) lock succeeds with foreshortened apparent width
	var cam_pos_near := tag_pose + dir_oblique * 12.0
	var pose_near := Vector3(
		cam_pos_near.x - SensorSuite.CAMERA_FORWARD_IN * cos(heading_far),
		cam_pos_near.y - SensorSuite.CAMERA_FORWARD_IN * sin(heading_far),
		heading_far
	)
	var cam_obl_near := SensorSuite.read_camera(pose_near, tag_pose, 2, flag_pose, true)
	t.assert_true(bool(cam_obl_near.get("tag_visible", false)), "oblique tag still locks closer inside effective range (12 < 21.6 in)")

	# 5. Motion-blur dropout gate (|w_rad_s| > 2.2 rad/s)
	var rng := RandomNumberGenerator.new()
	rng.seed = 9001
	var cam_slow := SensorSuite.read_camera(
		Vector3(19.479, 39.0, 0.0), tag_pose, 2, flag_pose, true,
		SensorSuite.CAMERA_FORWARD_IN, SensorSuite.CAMERA_FOV_RAD, SensorSuite.CAMERA_MAX_RANGE_IN,
		{"w_rad_s": 1.8, "rng": rng}
	)
	t.assert_false(bool(cam_slow.get("motion_blur_active", true)), "w=1.8 rad/s <= 2.2 keeps motion blur inactive")
	t.assert_true(bool(cam_slow.get("tag_visible", false)), "w=1.8 rad/s keeps AprilTag visible")

	var drop_count := 0
	var max_bearing_jit := 0.0
	for _k in range(40):
		var cam_fast := SensorSuite.read_camera(
			Vector3(19.479, 39.0, 0.0), tag_pose, 2, flag_pose, true,
			SensorSuite.CAMERA_FORWARD_IN, SensorSuite.CAMERA_FOV_RAD, SensorSuite.CAMERA_MAX_RANGE_IN,
			{"w_rad_s": 4.2, "rng": rng}
		)
		t.assert_true(bool(cam_fast.get("motion_blur_active", false)), "w=4.2 rad/s activates motion blur")
		if bool(cam_fast.get("motion_blur_dropped", false)):
			drop_count += 1
			t.assert_false(bool(cam_fast.get("tag_visible", true)), "motion_blur_dropped drops tag_visible")
		elif bool(cam_fast.get("tag_visible", false)):
			max_bearing_jit = maxf(max_bearing_jit, absf(float(cam_fast.get("tag_bearing_rad", 0.0))))
	t.assert_gt(drop_count, 5, "high yaw rate w=4.2 rad/s causes probabilistic frame dropouts (%d/40)" % drop_count)
	t.assert_gt(max_bearing_jit, 0.005, "high yaw rate adds bearing jitter on surviving frames")


func _test_fpv_reticle_overlay_upgrades(t: TestHarness) -> void:
	var base_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)
	var ret := FpvReticleOverlay.new()
	ret.set_anchors_preset(Control.PRESET_TOP_LEFT)
	ret.size = Vector2(640.0, 360.0)
	t.tree.root.add_child(ret)

	var tof_hits := [
		{"ray": 0, "angle_local_rad": 0.0, "range_in": 18.0, "is_vehicle": false, "dropped": false},
		{"ray": 1, "angle_local_rad": 0.35, "range_in": 9.5, "is_vehicle": true, "dropped": false},
		{"ray": 2, "angle_local_rad": -0.35, "range_in": -1.0, "is_vehicle": false, "dropped": true},
		{"ray": 3, "angle_local_rad": 0.56, "range_in": 24.0, "is_vehicle": false, "dropped": false},
		{"ray": 4, "angle_local_rad": -0.56, "range_in": 26.0, "is_vehicle": false, "dropped": false},
	]
	ret.update_reticle({
		"tag_visible": true,
		"tag_id": 3,
		"tag_range_in": 14.2,
		"tag_bearing_rad": 0.12,
		"tag_cos_incidence": 0.48,
		"flag_visible": true,
		"flag_up": false,
		"motion_blur_active": true,
	}, 2.5, 11.4, tof_hits, Vector2(0.05, -0.08))
	var st := ret.get_reticle_state()
	t.assert_true(bool(st.get("tag_visible", false)), "reticle tracks tag_visible")
	t.assert_eq(int(st.get("tag_id", 0)), 3, "reticle tracks tag_id=3")
	t.assert_near(float(st.get("tag_cos_incidence", 0.0)), 0.48, 1e-4, "reticle tracks tag_cos_incidence")
	t.assert_eq(int(st.get("tof_bar_count", 0)), 5, "reticle tracks 5 ToF bars")
	t.assert_true(bool(st.get("motion_blur_active", false)), "reticle tracks motion_blur_active")
	t.assert_eq(str(st.get("status_pill", "")), "MOTION BLUR", "reticle formats motion blur status pill")
	t.assert_near(float(st.get("pitch_rad", 0.0)), 0.05, 1e-5, "reticle stores pitch_rad")
	t.assert_near(float(st.get("roll_rad", 0.0)), -0.08, 1e-5, "reticle stores roll_rad")

	# Occluded state status pill
	ret.update_reticle({"tag_visible": false, "tag_occluded": true, "tag_occlusion_reason": "plush"}, 3.0, 0.0)
	var st_occ := ret.get_reticle_state()
	t.assert_true(str(st_occ.get("status_pill", "")).begins_with("TAG OCCLUDED"), "reticle reports TAG OCCLUDED status pill")

	t.tree.root.remove_child(ret)
	ret.free()
	var end_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)
	t.assert_eq(int(end_orphans), int(base_orphans), "FpvReticleOverlay cleanup leaks zero orphan nodes")


func _test_wave1_slab_raycast_and_cadence_obb_cache(t: TestHarness) -> void:
	var cat := ArenaCatalog.load_default()
	t.assert_not_null(cat, "catalog loads for Wave 1 slab test")
	if cat == null:
		return
	var world := RulesetWorld.build(cat, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 107, "single_plush", {"g02_tolerance_in": 1.0})
	t.assert_not_null(world, "G02 world builds for Wave 1 slab test")
	if world == null:
		return
	t.assert_gt(world.barriers_version, 0, "RulesetWorld assigns positive barriers_version")
	var nom_slabs := world.get_nominal_barrier_slabs()
	var phys_slabs := world.get_physical_barrier_slabs()
	var nom_polys := world.get_nominal_barrier_polygons()
	var phys_polys := world.get_physical_barrier_polygons()
	var max_nom_err := 0.0
	var max_phys_err := 0.0
	for k in range(24):
		var ang := float(k) * TAU / 24.0 + 0.07
		var orig := Vector2(36.0 + float(k % 5) * 9.0, 10.0 + float(k % 3) * 12.0)
		var ux := cos(ang)
		var uy := sin(ang)
		var dn_ref := SensorSuite.ray_cast_polygons(orig, ang, nom_polys, SensorSuite.MAX_RANGE_IN)
		var dn_slab := SensorSuite.ray_cast_barrier_slabs(orig.x, orig.y, ux, uy, nom_slabs["aabbs"], nom_slabs["segs"], SensorSuite.MAX_RANGE_IN)
		max_nom_err = maxf(max_nom_err, absf(dn_ref - dn_slab))
		var dp_ref := SensorSuite.ray_cast_polygons(orig, ang, phys_polys, SensorSuite.MAX_RANGE_IN)
		var dp_slab := SensorSuite.ray_cast_barrier_slabs(orig.x, orig.y, ux, uy, phys_slabs["aabbs"], phys_slabs["segs"], SensorSuite.MAX_RANGE_IN)
		max_phys_err = maxf(max_phys_err, absf(dp_ref - dp_slab))
	t.assert_lt(max_nom_err, 1e-4, "nominal slab raycast matches polygon raycast (max_err=%.6f)" % max_nom_err)
	t.assert_lt(max_phys_err, 1e-4, "G02 physical slab raycast matches polygon raycast (max_err=%.6f)" % max_phys_err)

	# Verify VehicleMap dirty-flag cache and <40 ms negligible-delta reuse vs bbox expansion refit
	var vm := SensorSuite.VehicleMap.new(3, 6.0, 8.55, 8.2, SensorSuite.CENTRE_Y_IN, true)
	var hits_init: Array[Dictionary] = []
	for i in range(15):
		hits_init.append({"is_vehicle": true, "dropped": false, "origin_world_in": Vector2(46.0, 10.0), "world_xy": Vector2(57.5, 10.0 + float(i % 5) * 0.8)})
		hits_init.append({"is_vehicle": true, "dropped": false, "origin_world_in": Vector2(58.0, 3.0), "world_xy": Vector2(57.5 + float(i % 5) * 0.9, 10.0)})
	vm.add(hits_init, Vector3(46.0, 10.0, 0.0), 1.000)
	var v1 := vm.vehicles()
	t.assert_eq(v1.size(), 1, "cadence OBB test builds 1 saturated cluster")
	t.assert_true(bool(v1[0].get("obb_fitted", false)), "saturated L-cluster fits OBB")
	var fit_t1 := float(vm.clusters[0].get("_obb_fit_t_s", -1.0))
	t.assert_near(fit_t1, 1.000, 1e-6, "initial OBB records fit timestamp 1.000s")
	# Repeated balanced interior hits within <40 ms with negligible bbox/centroid change reuse cached OBB
	var p0_rep: Vector2 = (vm.clusters[0]["points"] as Array)[0]
	var d0_rep: Vector2 = (vm.clusters[0]["point_dirs"] as Array)[0]
	var p1_rep: Vector2 = (vm.clusters[0]["points"] as Array)[1]
	var d1_rep: Vector2 = (vm.clusters[0]["point_dirs"] as Array)[1]
	var orig0 := p0_rep - d0_rep * 5.0
	var orig1 := p1_rep - d1_rep * 5.0
	vm.add([
		{"is_vehicle": true, "dropped": false, "origin_world_in": orig0, "world_xy": p0_rep},
		{"is_vehicle": true, "dropped": false, "origin_world_in": orig1, "world_xy": p1_rep},
	], Vector3(orig0.x, orig0.y, 0.0), 1.010)
	var _v2 := vm.vehicles()
	t.assert_near(float(vm.clusters[0].get("_obb_fit_t_s", -1.0)), 1.000, 1e-6, "negligible interior hit within <40 ms reuses OBB cache")
	# Expanding bbox beyond tolerance forces immediate refit even within <40 ms
	vm.add([{"is_vehicle": true, "dropped": false, "origin_world_in": Vector2(46.0, 10.0), "world_xy": Vector2(62.2, 14.2)}], Vector3(46.0, 10.0, 0.0), 1.020)
	var _v3 := vm.vehicles()
	t.assert_near(float(vm.clusters[0].get("_obb_fit_t_s", -1.0)), 1.020, 1e-6, "bbox expansion forces immediate OBB refit")


func _test_v12_wave3_vehicle_map_hygiene_and_cap(t: TestHarness) -> void:
	var vm := SensorSuite.VehicleMap.new(3, 6.0, 8.55, 8.2, SensorSuite.CENTRE_Y_IN, true)
	# 1. Wall, center-divider, and pit-divider boundary artifacts are rejected when estimate_center=true
	vm.add([
		{"is_vehicle": true, "dropped": false, "origin_world_in": Vector2(20.0, 10.0), "world_xy": Vector2(1.2, 10.0)},
		{"is_vehicle": true, "dropped": false, "origin_world_in": Vector2(60.0, 15.0), "world_xy": Vector2(60.0, 24.0)},
		{"is_vehicle": true, "dropped": false, "origin_world_in": Vector2(22.0, 24.0), "world_xy": Vector2(27.2, 24.0)},
	], Vector3(20.0, 10.0, 0.0), 1.0, 0.2)
	t.assert_eq(vm.clusters.size(), 0, "Wave 3: VehicleMap rejects wall, center-divider, and pit-divider boundary hits")

	# 2. High EKF covariance (cov_xy_trace > 8.0) skips creating new phantom clusters
	vm.add([
		{"is_vehicle": true, "dropped": false, "origin_world_in": Vector2(46.0, 10.0), "world_xy": Vector2(58.0, 10.0)},
	], Vector3(46.0, 10.0, 0.0), 2.0, 12.0)
	t.assert_eq(vm.clusters.size(), 0, "Wave 3: VehicleMap skips creating new clusters when cov_xy_trace > 8.0")

	# 3. Low covariance creates cluster, and high covariance still updates existing cluster
	vm.add([
		{"is_vehicle": true, "dropped": false, "origin_world_in": Vector2(46.0, 10.0), "world_xy": Vector2(58.0, 10.0)},
	], Vector3(46.0, 10.0, 0.0), 2.5, 0.5)
	t.assert_eq(vm.clusters.size(), 1, "Wave 3: low-covariance hit creates cluster")
	vm.add([
		{"is_vehicle": true, "dropped": false, "origin_world_in": Vector2(46.0, 10.0), "world_xy": Vector2(58.3, 10.1)},
	], Vector3(46.0, 10.0, 0.0), 3.0, 12.0)
	t.assert_eq(int(vm.clusters[0]["count"]), 2, "Wave 3: high-covariance hit still associates to existing cluster")

	# 4. Stale < min_hits clusters older than 6.0 s are evicted
	vm.add([], Vector3(46.0, 10.0, 0.0), 10.0, 0.5)
	t.assert_eq(vm.clusters.size(), 0, "Wave 3: stale < min_hits cluster evicted after >6.0 s")

	# 5. Cluster cap enforces MAX_CLUSTERS (10)
	for k in range(14):
		var cx := 12.0 + float(k % 7) * 12.0
		var cy := 9.0 if k < 7 else 39.0
		for _h in range(3):
			vm.add([
				{"is_vehicle": true, "dropped": false, "origin_world_in": Vector2(cx - 4.0, cy), "world_xy": Vector2(cx, cy)},
			], Vector3(cx - 4.0, cy, 0.0), 11.0 + float(k) * 0.1, 0.2)
	t.assert_true(vm.clusters.size() <= SensorSuite.VehicleMap.MAX_CLUSTERS, "Wave 3: VehicleMap caps clusters at MAX_CLUSTERS=10 (got %d)" % vm.clusters.size())
