class_name MissionSensorPipeline
extends RefCounted
## Extracted camera, ToF cone scanning, zero-oracle contact proxy, park ToF,
## EKF line/range update, and plush-polygon cache helpers for MissionController.
##
## Keeps all state on MissionController for 100% backward compatibility and
## bitwise 120 Hz Jolt parity while keeping mission_controller.gd under 3,000 lines.


static func sample_camera(
	mc: MissionController,
	pose_in: Vector3,
	state: Dictionary,
	record_votes: bool,
	plush_obstacles: Array = [],
	cur_w_rad_s: float = 0.0
) -> Dictionary:
	var tag_pose := mc._world.get_physical_tag_pose_in() if mc._world != null else (mc._layout.get_tag_pose_in() if mc._layout != null else Vector2(28.0, 39.0))
	var flag_pose := mc._world.get_physical_flag_pose_in() if mc._world != null else (mc._layout.get_flag_pose_in() if mc._layout != null else Vector2(30.0, 39.0))
	var true_box := mc._world.assigned_box if mc._world != null else 1
	var flag_input_up := bool(state.get("flag_up", mc._t > 0.6))
	var eff_plush: Array = plush_obstacles
	if eff_plush.is_empty() and mc._layout != null:
		eff_plush = mc._layout.get_plush_obstacles()
	var cached_raw: Array[PackedVector2Array] = mc._get_cached_plush_polys_pair(eff_plush)["raw"]
	var cam_cache_hit := (
		not mc._cached_plush_sig.is_empty()
		and mc._cached_plush_sig == mc._cached_cam_plush_sig
		and mc._cached_cam_flag_pose == flag_pose
	)
	var eff_plush_cam: Array
	var eff_plush_polys: Array[PackedVector2Array]
	if cam_cache_hit:
		eff_plush_cam = mc._cached_cam_plush_list
		eff_plush_polys = mc._cached_cam_plush_polys
	else:
		eff_plush_cam = []
		eff_plush_polys = []
		for idx_p in range(eff_plush.size()):
			var po: Variant = eff_plush[idx_p]
			if po is Dictionary:
				var p_poly: PackedVector2Array = cached_raw[idx_p] if idx_p < cached_raw.size() else SensorSuite.obstacle_to_polygon(po as Dictionary)
				if p_poly.size() >= 3 and SensorSuite.circle_polygon_distance(flag_pose.x, flag_pose.y, 0.1, p_poly) < 0.0:
					continue
				eff_plush_cam.append(po)
				if p_poly.size() >= 3:
					eff_plush_polys.append(p_poly)
		if not mc._cached_plush_sig.is_empty():
			mc._cached_cam_plush_sig = mc._cached_plush_sig.duplicate()
			mc._cached_cam_flag_pose = flag_pose
			mc._cached_cam_plush_list = eff_plush_cam
			mc._cached_cam_plush_polys = eff_plush_polys
	var phys_blue_pos := mc._sim_blue_tire_pos_in
	if state.has("blue_tire_pos_in") and (state["blue_tire_pos_in"] is Vector2):
		phys_blue_pos = state["blue_tire_pos_in"] as Vector2
	mc._cached_cam_opts["world"] = mc._world
	mc._cached_cam_opts["barrier_polys"] = mc._cached_phys_barrier_polys
	mc._cached_cam_opts["plush_obstacles"] = eff_plush_cam
	mc._cached_cam_opts["plush_polys"] = eff_plush_polys
	mc._cached_cam_opts["w_rad_s"] = cur_w_rad_s
	mc._cached_cam_opts["rng"] = mc._sensor_rng
	mc._cached_cam_opts["blue_tire_pos_in"] = phys_blue_pos
	mc._cached_cam_opts["apply_blue_tire_noise"] = mc._sensor_noise_enabled or mc._hw_active_cached
	var cam_fwd_in := mc._active_camera_forward_in()
	var cam_read := SensorSuite.read_camera(
		pose_in,
		tag_pose,
		true_box,
		flag_pose,
		flag_input_up,
		cam_fwd_in,
		SensorSuite.CAMERA_FOV_RAD,
		SensorSuite.CAMERA_MAX_RANGE_IN,
		mc._cached_cam_opts
	)
	if bool(cam_read.get("blue_tire_visible", false)) and not mc._blue_tire_carried:
		var nav_cam_pose := mc._ekf.get_pose_in() if (mc._is_zero_oracle_active() and mc._ekf != null) else pose_in
		var nav_cam_orig := SensorSuite.to_world(nav_cam_pose, Vector2(cam_fwd_in, 0.0))
		var est_ang := nav_cam_pose.z + float(cam_read.get("blue_tire_bearing_rad", 0.0))
		var est_rng := float(cam_read.get("blue_tire_range_in", -1.0))
		if est_rng > 0.0:
			var est_pt := nav_cam_orig + Vector2(cos(est_ang), sin(est_ang)) * est_rng
			var box_chk := mc._world.get_pit_box(mc._resolved_box) if mc._world != null else {"x0": 1.0, "y0": 3.0, "x1": 13.0, "y1": 15.0}
			if (
				est_pt.x >= float(box_chk.get("x0", 1.0)) - 2.0
				and est_pt.x <= float(box_chk.get("x1", 13.0)) + 2.0
				and est_pt.y >= float(box_chk.get("y0", 3.0)) - 2.0
				and est_pt.y <= float(box_chk.get("y1", 15.0)) + 2.0
			):
				mc._blue_tire_est_observed_at_s = mc._t
				if mc._has_sensed_blue_tire_est:
					var pit_locked_cam := (mc._phase == "EXCHANGE" and est_rng <= 16.5 and absf(cos(nav_cam_pose.z)) >= 0.85 and nav_cam_pose.x <= 16.8)
					var alpha_bt := 0.90 if pit_locked_cam else (0.65 if (mc._phase == "EXCHANGE" and est_rng <= 18.0) else 0.35)
					mc._sensed_blue_tire_est_in = mc._sensed_blue_tire_est_in.lerp(est_pt, alpha_bt)
				else:
					mc._sensed_blue_tire_est_in = est_pt
					mc._has_sensed_blue_tire_est = true
	if mc._has_sensed_blue_tire_est and not mc._blue_tire_carried:
		cam_read["blue_tire_est_in"] = mc._sensed_blue_tire_est_in
		cam_read["blue_tire_est_observed_at_s"] = mc._blue_tire_est_observed_at_s
	if record_votes and mc._box_source != "tag" and bool(cam_read.get("tag_visible", false)) and mc._phase in ["WAIT_START", "SWITCH_HOLD", "ENTER", "LAP", "TO_PIT", "EXIT_PIT", "PARK"]:
		var tid := int(cam_read.get("tag_id", 0))
		if tid >= 1 and tid <= 3:
			mc._tag_votes[tid] = int(mc._tag_votes.get(tid, 0)) + 1
	return cam_read


static func sample_pocket_sensor(mc: MissionController, state: Dictionary) -> Dictionary:
	if mc._cfg == null or not mc._cfg.has_pocket_sensor or not mc._cfg.has_pickup:
		mc._last_pocket_sensor_read = {"enabled": false, "detected": false, "range_mm": -1.0, "seated": false}
		return mc._last_pocket_sensor_read
	var detected := bool(state.get("pocket_sensor_detected", false))
	var range_mm := float(state.get("pocket_sensor_range_mm", -1.0))
	var seated := bool(state.get("pocket_sensor_seated", false))
	if detected and (mc._sensor_noise_enabled or mc._hw_active_cached):
		var drop_p := SensorSuite.POCKET_SENSOR_DROPOUT * (2.0 if mc._hw_active_cached else 1.0)
		if mc._sensor_rng.randf() < drop_p:
			detected = false
			range_mm = -1.0
			seated = false
		else:
			var sig_mm := SensorSuite.POCKET_SENSOR_NOISE_MM * (1.25 if mc._hw_active_cached else 1.0)
			range_mm = clampf(range_mm + mc._sensor_rng.randfn(0.0, sig_mm), 0.0, SensorSuite.POCKET_SENSOR_MAX_RANGE_MM)
			seated = range_mm <= SensorSuite.POCKET_SENSOR_SEATED_MM
	mc._last_pocket_sensor_read = {
		"enabled": true,
		"detected": detected,
		"range_mm": range_mm,
		"seated": seated,
	}
	return mc._last_pocket_sensor_read


static func sample_tof(mc: MissionController, pose_in: Vector3, plush_obstacles: Array) -> Array[Dictionary]:
	var suite_id := mc._cfg.sensor_suite_id if mc._cfg != null else "tof_5ray_plus_cam"
	var hw_active := mc._hw_active_cached
	if mc._i2c_enabled_cached:
		if not mc._i2c_tof_fresh and not mc._i2c_tof_cached_hits.is_empty():
			return mc._i2c_tof_cached_hits
		var eff_noise := mc._hw_tof_noise_cached if hw_active else (SensorSuite.TOF_NOISE_IN if mc._sensor_noise_enabled else 0.0)
		var eff_drop := mc._hw_tof_dropout_cached if hw_active else (SensorSuite.TOF_DROPOUT if mc._sensor_noise_enabled else 0.0)
		var cone_rng := mc._sensor_rng if (hw_active or mc._sensor_noise_enabled) else null
		mc._i2c_tof_cached_hits = mc._scan_tof_cone(pose_in, plush_obstacles, suite_id, cone_rng, eff_noise, eff_drop, mc._i2c_fov_deg_cached, mc._i2c_sub_cnt_cached)
		return mc._i2c_tof_cached_hits
	var obs_polys_tof: Array[PackedVector2Array] = mc._get_cached_plush_polys_pair(plush_obstacles)["valid"]
	var cl := mc._cfg_chassis_length_in()
	var cw := mc._cfg_chassis_width_in()
	var cs := mc._cfg_chassis_shape()
	if hw_active:
		var hw_noise := mc._hw_tof_noise_cached
		var hw_gate := maxf(SensorSuite.VEHICLE_GATE_IN, 2.85 * hw_noise)
		return SensorSuite.scan_tof(
			pose_in,
			mc._world,
			plush_obstacles,
			suite_id,
			mc._sensor_rng,
			hw_noise,
			mc._hw_tof_dropout_cached,
			SensorSuite.MAX_RANGE_IN,
			hw_gate,
			obs_polys_tof,
			true,
			cl,
			cw,
			cs
		)
	var scan_rng := mc._sensor_rng if mc._sensor_noise_enabled else null
	return SensorSuite.scan_tof(pose_in, mc._world, plush_obstacles, suite_id, scan_rng, -1.0, -1.0, SensorSuite.MAX_RANGE_IN, SensorSuite.VEHICLE_GATE_IN, obs_polys_tof, true, cl, cw, cs)


static func scan_tof_cone(
	mc: MissionController,
	pose_in: Vector3,
	plush_obstacles: Array,
	suite_id: String,
	rng: RandomNumberGenerator,
	eff_noise: float,
	eff_dropout: float,
	fov_cone_deg: float,
	subray_count: int
) -> Array[Dictionary]:
	var rays := mc._active_tof_rays(suite_id)
	var results: Array[Dictionary] = []
	if rays.is_empty():
		return results
	var g02_differs := (mc._world != null and mc._world.g02_tolerance_in > 0.0)
	var phys_barriers_ro: Array = mc._world.get_physical_barriers_readonly() if (mc._world != null and g02_differs) else []
	var obs_polys: Array[PackedVector2Array] = mc._get_cached_plush_polys_pair(plush_obstacles)["valid"]
	var has_obs := not obs_polys.is_empty()
	var half_cone := deg_to_rad(0.5 * fov_cone_deg)
	var pose_c := cos(pose_in.z)
	var pose_s := sin(pose_in.z)
	for r in rays:
		var idx := int(r["index"])
		var local_origin := Vector2(float(r["forward_in"]), float(r["lateral_in"]))
		var angle_local := float(r["angle_rad"])
		var origin := Vector2(
			pose_in.x + local_origin.x * pose_c - local_origin.y * pose_s,
			pose_in.y + local_origin.x * pose_s + local_origin.y * pose_c
		)
		var angle_world := pose_in.z + angle_local
		if rng != null and eff_dropout > 0.0 and rng.randf() < eff_dropout:
			results.append({
				"ray": idx,
				"origin_local_in": local_origin,
				"angle_local_rad": angle_local,
				"origin_world_in": origin,
				"range_in": -1.0,
				"expected_in": -1.0,
				"world_xy": origin,
				"is_vehicle": false,
				"dropped": true,
			})
			continue
		var eff_gate := maxf(SensorSuite.VEHICLE_GATE_IN, 2.85 * eff_noise)
		var min_d := INF
		var min_exp := INF
		for si in range(subray_count):
			var frac := 0.0 if subray_count == 1 else (-1.0 + 2.0 * float(si) / float(subray_count - 1))
			var sub_ang := angle_world + frac * half_cone
			var se := mc._ekf._ray_cast_barriers_fast(origin, sub_ang, mc._world.barriers_in, SensorSuite.MAX_RANGE_IN + eff_gate + 0.5, mc._world.barriers_version) if mc._world != null else -1.0
			if se >= 0.0 and se < min_exp:
				min_exp = se
			var d_wall := mc._phys_ray_ekf._ray_cast_barriers_fast(origin, sub_ang, phys_barriers_ro, SensorSuite.MAX_RANGE_IN, mc._world.barriers_version) if (mc._world != null and g02_differs) else (se if se <= SensorSuite.MAX_RANGE_IN else -1.0)
			var sd := d_wall
			if has_obs:
				var obs_lim := d_wall if d_wall >= 0.0 else SensorSuite.MAX_RANGE_IN
				var d_obs := SensorSuite.ray_cast_polygons(origin, sub_ang, obs_polys, obs_lim)
				if d_obs >= 0.0 and (sd < 0.0 or d_obs < sd):
					sd = d_obs
			if sd >= 0.0 and sd < min_d:
				min_d = sd
		var d := -1.0 if is_inf(min_d) else min_d
		var expected := -1.0 if is_inf(min_exp) else min_exp
		if d < 0.0:
			results.append({
				"ray": idx,
				"origin_local_in": local_origin,
				"angle_local_rad": angle_local,
				"origin_world_in": origin,
				"range_in": -1.0,
				"expected_in": -1.0 if (expected < 0.0 or expected > SensorSuite.MAX_RANGE_IN) else snappedf(expected, 0.001),
				"world_xy": origin,
				"is_vehicle": false,
				"dropped": true,
			})
			continue
		var measured := d
		if rng != null and eff_noise > 0.0:
			measured = maxf(0.0, d + rng.randfn(0.0, eff_noise))
		var world_hit := Vector2(origin.x + measured * cos(angle_world), origin.y + measured * sin(angle_world))
		var exp_out := -1.0 if (expected < 0.0 or expected > SensorSuite.MAX_RANGE_IN) else snappedf(expected, 0.001)
		results.append({
			"ray": idx,
			"origin_local_in": local_origin,
			"angle_local_rad": angle_local,
			"origin_world_in": origin,
			"range_in": snappedf(measured, 0.001),
			"expected_in": exp_out,
			"world_xy": world_hit,
			"is_vehicle": SensorSuite.classify_tof_hit(measured, expected, eff_gate),
			"dropped": false,
		})
	return results


static func project_tof_hits_for_ekf(mc: MissionController, tof_hits: Array[Dictionary], nav_pose: Vector3) -> Array[Dictionary]:
	# Zero-oracle ToF projection: uses ONLY raw range_in / dropped / sensor mounting geometry
	# together with nav_pose (EKF) and nominal _world.barriers_in. Never reads true-pose
	# world_xy, origin_world_in, expected_in, or is_vehicle from tof_hits.
	var out: Array[Dictionary] = []
	if tof_hits.is_empty():
		return out
	var hw_active := mc._hw_active_cached
	var eff_noise := mc._hw_tof_noise_cached if hw_active else (SensorSuite.TOF_NOISE_IN if mc._sensor_noise_enabled else 0.0)
	var cov_tr := mc._ekf.get_covariance_xy_trace() if mc._ekf != null else 0.0
	var cov_gate_pad := minf(1.5, 0.5 * sqrt(maxf(0.0, cov_tr - 1.0))) if cov_tr > 1.0 else 0.0
	var eff_gate := maxf(SensorSuite.VEHICLE_GATE_IN, 2.85 * eff_noise) + cov_gate_pad
	var i2c_on := mc._i2c_enabled_cached
	var half_cone := deg_to_rad(0.5 * mc._i2c_fov_deg_cached)
	var sub_cnt := mc._i2c_sub_cnt_cached if i2c_on else 1
	var max_exp_range := (SensorSuite.MAX_RANGE_IN + eff_gate + 0.5) if i2c_on else SensorSuite.MAX_RANGE_IN
	var c := cos(nav_pose.z)
	var s := sin(nav_pose.z)
	for h in tof_hits:
		var local_origin: Vector2 = h.get("origin_local_in", Vector2.ZERO)
		var angle_local := float(h.get("angle_local_rad", 0.0))
		var orig := Vector2(
			nav_pose.x + local_origin.x * c - local_origin.y * s,
			nav_pose.y + local_origin.x * s + local_origin.y * c
		)
		var ang_w := nav_pose.z + angle_local
		var dropped := bool(h.get("dropped", false))
		var r := float(h.get("range_in", -1.0))
		if dropped or r < 0.0:
			out.append({
				"ray": int(h.get("ray", 0)),
				"origin_local_in": local_origin,
				"angle_local_rad": angle_local,
				"origin_world_in": orig,
				"range_in": -1.0,
				"expected_in": -1.0,
				"world_xy": orig,
				"is_vehicle": false,
				"dropped": true,
			})
			continue
		var expected := -1.0
		if mc._world != null:
			if i2c_on and sub_cnt > 1:
				var min_exp := INF
				for si in range(sub_cnt):
					var frac := -1.0 + 2.0 * float(si) / float(sub_cnt - 1)
					var se := mc._ekf._ray_cast_barriers_fast(orig, ang_w + frac * half_cone, mc._world.barriers_in, max_exp_range, mc._world.barriers_version)
					if se >= 0.0 and se < min_exp:
						min_exp = se
				expected = -1.0 if is_inf(min_exp) else min_exp
			else:
				expected = mc._ekf._ray_cast_barriers_fast(orig, ang_w, mc._world.barriers_in, max_exp_range, mc._world.barriers_version)
		var world_hit := Vector2(orig.x + r * cos(ang_w), orig.y + r * sin(ang_w))
		var exp_out := -1.0 if (expected < 0.0 or expected > SensorSuite.MAX_RANGE_IN) else snappedf(expected, 0.001)
		out.append({
			"ray": int(h.get("ray", 0)),
			"origin_local_in": local_origin,
			"angle_local_rad": angle_local,
			"origin_world_in": orig,
			"range_in": r,
			"expected_in": exp_out,
			"world_xy": world_hit,
			"is_vehicle": SensorSuite.classify_tof_hit(r, expected, eff_gate),
			"dropped": false,
		})
	return out


static func compute_zero_oracle_contact_proxy(
	mc: MissionController,
	sensed_hits: Array[Dictionary],
	raw_enc_v: float,
	dt: float
) -> Vector2i:
	# Pure onboard contact proxy for zero-oracle mode: uses ONLY encoder velocity,
	# previous drive commands, EKF-projected ToF ranges, and mapped VehicleMap clusters.
	# Returns Vector2i(wall_contact_proxy, vehicle_contact_proxy).
	var cmd_driving := not (mc._phase in ["WAIT_START", "SWITCH_HOLD", "EXCHANGE", "DONE", "STOPPED"]) and (
		absf(mc._last_v_cmd) >= 0.15 or absf(mc._last_w_cmd) >= 0.35
	)
	var speed_deficit := cmd_driving and absf(mc._last_v_cmd) >= 0.22 and (
		absf(mc._sensed_v_in_s) < 1.5 or (raw_enc_v * signf(mc._last_v_cmd) < -1.0)
	)
	var decel_spike := cmd_driving and absf(mc._last_v_cmd) >= 0.18 and ((mc._sensed_v_in_s - mc._prev_sensed_v_in_s) * signf(mc._last_v_cmd) < -3.5)
	if speed_deficit:
		mc._sensed_stall_contact_s += dt
	else:
		mc._sensed_stall_contact_s = maxf(0.0, mc._sensed_stall_contact_s - 2.0 * dt)

	var min_veh_r := INF
	var min_wall_r := INF
	for h in sensed_hits:
		if bool(h.get("dropped", false)):
			continue
		var r := float(h.get("range_in", -1.0))
		if r < 0.0:
			continue
		if bool(h.get("is_vehicle", false)):
			min_veh_r = minf(min_veh_r, r)
		else:
			min_wall_r = minf(min_wall_r, r)
	for wt in mc._mlog_last_wall_tof:
		if wt != null and (wt is float or wt is int):
			var wtv := float(wt)
			if is_finite(wtv) and wtv >= 0.0:
				min_wall_r = minf(min_wall_r, wtv)

	var near_vmap := false
	if mc._vmap != null and not mc._vmap.clusters.is_empty():
		var ep := mc._ekf.get_pose_in()
		var ep2 := Vector2(ep.x, ep.y)
		for c in mc._vmap.clusters:
			if int(c.get("count", 0)) >= mc._vmap.min_hits:
				if ep2.distance_to(Vector2(float(c["cx"]), float(c["cy"]))) <= 6.2:
					near_vmap = true
					break

	var veh_proxy := (min_veh_r <= 1.25) or (near_vmap and (decel_spike or mc._sensed_stall_contact_s >= 0.05))
	var wall_proxy := (not veh_proxy) and (
		(min_wall_r <= 0.85 and (decel_spike or mc._sensed_stall_contact_s >= 0.05))
		or mc._sensed_stall_contact_s >= 0.08
	)
	mc._sensed_wall_contact_tick = wall_proxy
	mc._sensed_vehicle_contact_tick = veh_proxy
	if veh_proxy:
		mc._sensed_contact_cooldown_s = 1.5
	else:
		mc._sensed_contact_cooldown_s = maxf(0.0, mc._sensed_contact_cooldown_s - dt)
	return Vector2i(1 if wall_proxy else 0, 1 if veh_proxy else 0)


static func compute_zero_oracle_contact_proxy_fast(
	mc: MissionController,
	tof_hits: Array[Dictionary],
	nav_pose: Vector3,
	raw_enc_v: float,
	dt: float
) -> Vector2i:
	# Bit-identical zero-allocation version of _compute_zero_oracle_contact_proxy:
	# Only classifies rays with range_in <= 1.25 in (larger ranges cannot trigger either
	# min_veh_r <= 1.25 or min_wall_r <= 0.85).
	var cmd_driving := not (mc._phase in ["WAIT_START", "SWITCH_HOLD", "EXCHANGE", "DONE", "STOPPED"]) and (
		absf(mc._last_v_cmd) >= 0.15 or absf(mc._last_w_cmd) >= 0.35
	)
	var speed_deficit := cmd_driving and absf(mc._last_v_cmd) >= 0.22 and (
		absf(mc._sensed_v_in_s) < 1.5 or (raw_enc_v * signf(mc._last_v_cmd) < -1.0)
	)
	var decel_spike := cmd_driving and absf(mc._last_v_cmd) >= 0.18 and ((mc._sensed_v_in_s - mc._prev_sensed_v_in_s) * signf(mc._last_v_cmd) < -3.5)
	if speed_deficit:
		mc._sensed_stall_contact_s += dt
	else:
		mc._sensed_stall_contact_s = maxf(0.0, mc._sensed_stall_contact_s - 2.0 * dt)

	var min_veh_r := INF
	var min_wall_r := INF
	if not tof_hits.is_empty():
		var have_close := false
		for h in tof_hits:
			if bool(h.get("dropped", false)):
				continue
			var r_chk := float(h.get("range_in", -1.0))
			if r_chk >= 0.0 and r_chk <= 1.25:
				have_close = true
				break
		if have_close:
			var hw_active := mc._hw_active_cached
			var eff_noise := mc._hw_tof_noise_cached if hw_active else (SensorSuite.TOF_NOISE_IN if mc._sensor_noise_enabled else 0.0)
			var cov_tr := mc._ekf.get_covariance_xy_trace() if mc._ekf != null else 0.0
			var cov_gate_pad := minf(1.5, 0.5 * sqrt(maxf(0.0, cov_tr - 1.0))) if cov_tr > 1.0 else 0.0
			var eff_gate := maxf(SensorSuite.VEHICLE_GATE_IN, 2.85 * eff_noise) + cov_gate_pad
			var i2c_on := mc._i2c_enabled_cached
			var half_cone := deg_to_rad(0.5 * mc._i2c_fov_deg_cached)
			var sub_cnt := mc._i2c_sub_cnt_cached if i2c_on else 1
			var max_exp_range := (SensorSuite.MAX_RANGE_IN + eff_gate + 0.5) if i2c_on else SensorSuite.MAX_RANGE_IN
			var c := cos(nav_pose.z)
			var s := sin(nav_pose.z)
			for h in tof_hits:
				if bool(h.get("dropped", false)):
					continue
				var r := float(h.get("range_in", -1.0))
				if r < 0.0 or r > 1.25:
					continue
				var local_origin: Vector2 = h.get("origin_local_in", Vector2.ZERO)
				var angle_local := float(h.get("angle_local_rad", 0.0))
				var orig := Vector2(nav_pose.x + local_origin.x * c - local_origin.y * s, nav_pose.y + local_origin.x * s + local_origin.y * c)
				var ang_w := nav_pose.z + angle_local
				var expected := -1.0
				if mc._world != null:
					if i2c_on and sub_cnt > 1:
						var min_exp := INF
						for si in range(sub_cnt):
							var frac := -1.0 + 2.0 * float(si) / float(sub_cnt - 1)
							var se := mc._ekf._ray_cast_barriers_fast(orig, ang_w + frac * half_cone, mc._world.barriers_in, max_exp_range, mc._world.barriers_version)
							if se >= 0.0 and se < min_exp:
								min_exp = se
						expected = -1.0 if is_inf(min_exp) else min_exp
					else:
						expected = mc._ekf._ray_cast_barriers_fast(orig, ang_w, mc._world.barriers_in, max_exp_range, mc._world.barriers_version)
				if SensorSuite.classify_tof_hit(r, expected, eff_gate):
					min_veh_r = minf(min_veh_r, r)
				else:
					min_wall_r = minf(min_wall_r, r)
	for wt in mc._mlog_last_wall_tof:
		if wt != null and (wt is float or wt is int):
			var wtv := float(wt)
			if is_finite(wtv) and wtv >= 0.0:
				min_wall_r = minf(min_wall_r, wtv)

	var near_vmap := false
	if mc._vmap != null and not mc._vmap.clusters.is_empty():
		var ep := mc._ekf.get_pose_in()
		var ep2 := Vector2(ep.x, ep.y)
		for cl in mc._vmap.clusters:
			if int(cl.get("count", 0)) >= mc._vmap.min_hits:
				if ep2.distance_to(Vector2(float(cl["cx"]), float(cl["cy"]))) <= 6.2:
					near_vmap = true
					break

	var veh_proxy := (min_veh_r <= 1.25) or (near_vmap and (decel_spike or mc._sensed_stall_contact_s >= 0.05))
	var wall_proxy := (not veh_proxy) and (
		(min_wall_r <= 0.85 and (decel_spike or mc._sensed_stall_contact_s >= 0.05))
		or mc._sensed_stall_contact_s >= 0.08
	)
	mc._sensed_wall_contact_tick = wall_proxy
	mc._sensed_vehicle_contact_tick = veh_proxy
	if veh_proxy:
		mc._sensed_contact_cooldown_s = 1.5
	else:
		mc._sensed_contact_cooldown_s = maxf(0.0, mc._sensed_contact_cooldown_s - dt)
	return Vector2i(1 if wall_proxy else 0, 1 if veh_proxy else 0)


static func park_front_tof_min_in(mc: MissionController) -> float:
	var best_center := INF
	var best_wide := INF
	var src_hits := mc._last_tof_hits
	if mc._is_zero_oracle_active():
		src_hits = mc._last_sensed_tof_hits if not mc._last_sensed_tof_hits.is_empty() else mc._project_tof_hits_for_ekf(mc._last_tof_hits, mc._ekf.get_pose_in())
	for h in src_hits:
		if bool(h.get("dropped", false)) or bool(h.get("is_vehicle", false)):
			continue
		var r := float(h.get("range_in", -1.0))
		if r < 0.0:
			continue
		var ang := absf(float(h.get("angle_local_rad", 0.0)))
		if ang <= 0.12:
			best_center = minf(best_center, r)
		if ang <= 0.38:
			best_wide = minf(best_wide, r)
	var chosen := best_center if not is_inf(best_center) else best_wide
	return -1.0 if is_inf(chosen) else chosen


static func zero_oracle_park_tof_check(mc: MissionController, pose_in: Vector3) -> Dictionary:
	var front_tof := mc._park_front_tof_min_in()
	var cos_west := cos(pose_in.z)
	var west_facing := cos_west <= -0.965
	var wall_x0 := mc._world.walls_inner_in.position.x if mc._world != null else 1.0
	var wall_y0 := mc._world.walls_inner_in.position.y if mc._world != null else 1.0
	var wall_y1 := (mc._world.walls_inner_in.position.y + mc._world.walls_inner_in.size.y) if mc._world != null else 47.0
	var suite_id := mc._cfg.sensor_suite_id if mc._cfg != null else "tof_5ray_plus_cam"
	var front_origin_x := 5.0
	for r_spec in mc._active_tof_rays(suite_id):
		if absf(float(r_spec.get("angle_rad", 99.0))) <= 0.12:
			front_origin_x = float(r_spec.get("forward_in", 5.0))
			break
	var ekf_wr := mc._active_ekf_wall_rays()
	var lat_south_off := absf(float(ekf_wr[2].get("lateral_in", 5.0))) if ekf_wr.size() > 2 else 5.0
	var lat_north_off := absf(float(ekf_wr[3].get("lateral_in", 5.0))) if ekf_wr.size() > 3 else 5.0
	var has_x := west_facing and front_tof >= 0.1 and front_tof <= 16.0
	var x_sensed := (wall_x0 + (front_origin_x + front_tof) * absf(cos_west)) if has_x else -1.0

	var d_fwd_l30 := -1.0
	var d_fwd_r30 := -1.0
	var d_south := -1.0
	var d_north := -1.0
	if mc._mlog_last_wall_tof.size() >= 4:
		for fi in range(2):
			var fv: Variant = mc._mlog_last_wall_tof[fi]
			if fv != null and (fv is float or fv is int):
				var fd := float(fv)
				if is_finite(fd) and fd >= 0.1 and fd < SensorSuite.MAX_RANGE_IN - 0.5:
					if fi == 0:
						d_fwd_l30 = fd
					else:
						d_fwd_r30 = fd
		var ds_v: Variant = mc._mlog_last_wall_tof[2]
		if ds_v != null and (ds_v is float or ds_v is int):
			var ds := float(ds_v)
			if is_finite(ds) and ds >= 0.1 and ds < SensorSuite.MAX_RANGE_IN - 0.5:
				d_south = ds
		var dn_v: Variant = mc._mlog_last_wall_tof[3]
		if dn_v != null and (dn_v is float or dn_v is int):
			var dn := float(dn_v)
			if is_finite(dn) and dn >= 0.1 and dn < SensorSuite.MAX_RANGE_IN - 0.5:
				d_north = dn

	# West-wall lower-bound guard: no west-facing ±30 deg ray can travel past the westernmost arena wall.
	# If a displaced plush/loose tire sits in the pit box directly ahead of the 0-deg ray while a ±30 deg ray
	# sees past it to the deeper west wall (> 0.90 in deeper, well above Gaussian ToF noise), use the deeper wall depth.
	if has_x and ekf_wr.size() >= 2:
		var sin_w := sin(pose_in.z)
		var eff_front_tof := front_tof
		for fi_w in range(2):
			var df_w := d_fwd_l30 if fi_w == 0 else d_fwd_r30
			if df_w >= 0.1 and df_w <= 16.0:
				var r_w: Dictionary = ekf_wr[fi_w]
				var r_fwd := float(r_w.get("forward_in", 5.0))
				var r_lat := float(r_w.get("lateral_in", 0.0))
				var r_ang := float(r_w.get("angle_rad", 0.0))
				var c_ray := cos(pose_in.z + r_ang)
				if c_ray < -0.5:
					var orig_x_off := -(r_fwd * cos_west - r_lat * sin_w)
					var x_ray := wall_x0 + orig_x_off + df_w * absf(c_ray)
					if x_ray <= 20.0 and x_ray > x_sensed + 0.90:
						x_sensed = x_ray
						eff_front_tof = maxf(eff_front_tof, (x_sensed - wall_x0) / maxf(0.5, absf(cos_west)) - front_origin_x)
		front_tof = eff_front_tof

	var box := mc._world.get_pit_box(mc._resolved_box) if mc._world != null else {"x0": wall_x0, "y0": 18.0, "x1": wall_x0 + 12.0, "y1": 30.0}
	var box_cy := 0.5 * (float(box.get("y0", 18.0)) + float(box.get("y1", 30.0)))
	var has_y := false
	var y_pair_ok := false
	var y_sensed := -1.0
	if west_facing:
		var y_from_south := (wall_y0 + (lat_south_off + d_south) * absf(cos_west)) if d_south >= 0.1 else -1.0
		var y_from_north := (wall_y1 - (lat_north_off + d_north) * absf(cos_west)) if d_north >= 0.1 else -1.0
		if y_from_south > 0.0 and y_from_north > 0.0 and absf(y_from_south - y_from_north) <= 3.0:
			y_sensed = 0.5 * (y_from_south + y_from_north)
			has_y = true
			y_pair_ok = true
		elif mc._i2c_enabled_cached and has_x and mc._i2c_fov_deg_cached > 1.0:
			# Under 20-deg I2C cone in corner Boxes 1 & 3, the far side-wall ray (~35 in) clips the west wall
			# at d_west_clip = (x_sensed - wall_x0) / sin(half_cone) (~28..32 in) while the near wall ray is unclipped.
			var sin_hc := sin(deg_to_rad(0.5 * mc._i2c_fov_deg_cached))
			var d_west_clip := (x_sensed - wall_x0) / maxf(0.05, sin_hc)
			if y_from_south > 0.0 and d_south <= 12.0 and (d_north < 0.0 or (d_north >= d_west_clip - 2.5 and d_north <= d_west_clip + 4.5)):
				y_sensed = y_from_south
				has_y = true
				y_pair_ok = (d_north >= d_west_clip - 2.5)
			elif y_from_north > 0.0 and d_north <= 12.0 and (d_south < 0.0 or (d_south >= d_west_clip - 2.5 and d_south <= d_west_clip + 4.5)):
				y_sensed = y_from_north
				has_y = true
				y_pair_ok = (d_south >= d_west_clip - 2.5)
		if not has_y and d_fwd_l30 >= 0.1 and d_fwd_l30 <= 4.8 and d_fwd_r30 >= 0.1 and d_fwd_r30 <= 4.8:
			# One side wall ray may be occluded by an arena obstacle (e.g. world_default); accept single unobstructed outer wall when it agrees with box & EKF
			var s_ok := y_from_south > 0.0 and absf(y_from_south - box_cy) <= 2.65 and absf(y_from_south - pose_in.y) <= 2.50
			var n_ok := y_from_north > 0.0 and absf(y_from_north - box_cy) <= 2.65 and absf(y_from_north - pose_in.y) <= 2.50
			if s_ok and n_ok:
				y_sensed = 0.5 * (y_from_south + y_from_north)
				has_y = true
			elif s_ok:
				y_sensed = y_from_south
				has_y = true
			elif n_ok:
				y_sensed = y_from_north
				has_y = true

	var sensed_overlap := 0.0
	if has_x and has_y:
		sensed_overlap = SensorSuite.overlap_fraction(mc._get_robot_footprint(Vector3(x_sensed, y_sensed, pose_in.z)), box)
	var y_ok := has_y and absf(y_sensed - box_cy) <= 2.65
	var wrong_box := y_pair_ok and absf(y_sensed - box_cy) > 4.5
	var front_deep := west_facing and front_tof >= 0.1 and front_tof <= 2.65
	var sensed_ov_ok := has_x and has_y and sensed_overlap >= 0.83
	var can_reloc := west_facing and has_x and y_pair_ok and pose_in.x <= 20.5 and absf(x_sensed - pose_in.x) <= 22.0 and absf(y_sensed - pose_in.y) <= 22.0
	return {
		"front_tof": front_tof,
		"front_deep": front_deep,
		"has_x": has_x,
		"x_sensed": x_sensed,
		"has_y": has_y,
		"y_sensed": y_sensed,
		"y_ok": y_ok,
		"sensed_overlap": sensed_overlap,
		"sensed_ov_ok": sensed_ov_ok,
		"wrong_box": wrong_box,
		"can_reloc": can_reloc,
		"wall_x0": wall_x0,
		"front_origin_x": front_origin_x,
	}


static func update_ekf_lines(mc: MissionController, pose_in: Vector3, dt: float = 1.0 / 120.0, active_contact: bool = false, contact_cooldown: bool = false) -> void:
	var outer: PackedVector2Array = mc._band_rings.get("outer", PackedVector2Array())
	var inner: PackedVector2Array = mc._band_rings.get("inner", PackedVector2Array())
	if outer.is_empty() or inner.is_empty():
		return
	var sample_pose := pose_in
	var scuff_on := mc._refl_enabled_cached
	if scuff_on and mc._refl_edge_jit_cached > 0.0:
		sample_pose = Vector3(
			pose_in.x + mc._sensor_rng.randf_range(-mc._refl_edge_jit_cached, mc._refl_edge_jit_cached),
			pose_in.y + mc._sensor_rng.randf_range(-mc._refl_edge_jit_cached, mc._refl_edge_jit_cached),
			pose_in.z
		)
	var refl_offsets := mc._active_reflectance_offsets()
	var bits := SensorSuite.reflectance_read(sample_pose, outer, inner, mc._cfg_chassis_length_in(), mc._cfg_chassis_width_in(), mc._cfg_chassis_shape())
	if scuff_on:
		bits = HardwareNoiseProfile.perturb_reflectance_bits(bits, mc._hw_noise, mc._sensor_rng)
	if not mc._has_prev_white:
		mc._last_white_bits = bits.duplicate()
		mc._refl_cand_bits = bits.duplicate()
		mc._refl_cand_streak.clear()
		for _i in range(bits.size()):
			mc._refl_cand_streak.append(0)
		mc._has_prev_white = true
		return
	var suppress_line_update := active_contact
	var damp_line_heading := active_contact or contact_cooldown
	if scuff_on:
		# Time-aware scuff debounce (~25 ms window: 3 frames at 120 Hz, 2 at 80 Hz, 1 at 20 Hz)
		# so 120 Hz single-frame scuff spikes are rejected without blinding 20 Hz / 80 Hz surrogates.
		var req_frames := clampi(int(roundf(0.025 / maxf(0.005, dt))), 1, 3)
		if mc._refl_cand_bits.size() != bits.size():
			mc._refl_cand_bits = bits.duplicate()
			mc._refl_cand_streak.clear()
			for _j in range(bits.size()):
				mc._refl_cand_streak.append(0)
		for k in range(bits.size()):
			if bits[k] == mc._last_white_bits[k]:
				mc._refl_cand_bits[k] = bits[k]
				mc._refl_cand_streak[k] = 0
			else:
				if bits[k] == mc._refl_cand_bits[k]:
					mc._refl_cand_streak[k] += 1
				else:
					mc._refl_cand_bits[k] = bits[k]
					mc._refl_cand_streak[k] = 1
				if mc._refl_cand_streak[k] >= req_frames:
					mc._last_white_bits[k] = bits[k]
					mc._refl_cand_streak[k] = 0
					if not suppress_line_update:
						mc._ekf.update_line_crossing(refl_offsets[k], bits[k], outer, inner, 1.8, damp_line_heading)
	else:
		for k in range(bits.size()):
			if bits[k] != mc._last_white_bits[k]:
				if not suppress_line_update:
					mc._ekf.update_line_crossing(refl_offsets[k], bits[k], outer, inner, 1.0, damp_line_heading)
		mc._last_white_bits = bits


static func update_ekf_ranges(
	mc: MissionController,
	pose_in: Vector3,
	tof_hits: Array[Dictionary],
	plush_obstacles: Array = [],
	active_contact: bool = false,
	veh_contact: bool = false,
	contact_cooldown: bool = false
) -> void:
	if mc._cfg != null and mc._cfg.tof_ray_count <= 0:
		return
	if mc._world == null:
		return
	var hw_active := mc._hw_active_cached
	var tof_sigma := EkfEstimator.TOF_RANGE_NOISE_IN
	if hw_active:
		if is_finite(mc._hw_tof_noise_cached) and mc._hw_tof_noise_cached > 0.0:
			tof_sigma = mc._hw_tof_noise_cached
	var i2c_on := mc._i2c_enabled_cached
	if i2c_on and not mc._i2c_tof_fresh:
		mc._mlog_last_wall_tof = mc._i2c_wall_cached_sample
		return

	var sensed_polys: Array[PackedVector2Array] = []
	var zero_oracle := mc._is_zero_oracle_active()
	var filter_sensed_occlusion := (mc.controller_mode == "sensed_recovery" or zero_oracle) and mc._vmap != null and not mc._vmap.clusters.is_empty()
	if filter_sensed_occlusion:
		if mc._cached_sensed_polys_ver != mc._vmap._version:
			mc._cached_sensed_polys = SensorSuite.obstacles_to_polygons(mc._vmap.vehicles(), 0.75)
			mc._cached_sensed_polys_ver = mc._vmap._version
		sensed_polys = mc._cached_sensed_polys
	var ekf_pose_cur := mc._ekf.get_pose_in()
	var barriers_ver := mc._world.barriers_version

	var i2c_fov_deg := mc._i2c_fov_deg_cached if i2c_on else 0.0
	var i2c_sub_cnt := mc._i2c_sub_cnt_cached if i2c_on else 1

	var high_cov := mc._ekf.get_covariance_xy_trace() > 2.5
	var need_d_wall_pre := (filter_sensed_occlusion and not sensed_polys.is_empty()) or high_cov
	var eff_tof_sigma := tof_sigma
	var eff_max_h2 := 25.0 if (contact_cooldown or high_cov) else 400.0
	var suppress_head := active_contact
	var skip_wall_updates := veh_contact
	var attempted := 0
	var accepted := 0
	var recovery_samples: Array[Dictionary] = []

	for h in tof_hits:
		if bool(h.get("dropped", false)):
			continue
		var r := float(h.get("range_in", -1.0))
		if r < 0.0:
			continue
		var orig_local: Vector2 = h["origin_local_in"]
		var ang_local := float(h["angle_local_rad"])
		var d_wall_ekf := -1.0
		if need_d_wall_pre:
			var ro_w := SensorSuite.to_world(ekf_pose_cur, orig_local)
			var ra_w := ekf_pose_cur.z + ang_local
			d_wall_ekf = mc._ekf._ray_cast_barriers_fast(ro_w, ra_w, mc._world.barriers_in, SensorSuite.MAX_RANGE_IN, barriers_ver)
			if filter_sensed_occlusion and mc._is_ray_occluded_by_sensed_polys(ro_w, ra_w, r, d_wall_ekf, sensed_polys):
				continue
		# Skip ToF updates during active vehicle collision; during high covariance reject > 5.0 in outliers cleanly toward range_rejected streak
		if skip_wall_updates:
			continue
		recovery_samples.append({"origin_local_in": orig_local, "angle_local_rad": ang_local, "range_in": r})
		attempted += 1
		if high_cov and d_wall_ekf >= 0.0 and ((d_wall_ekf - r) > 2.5 or (r - d_wall_ekf) > 5.0):
			mc._ekf.range_rejected += 1
			continue
		if mc._ekf.update_range_wall(
			orig_local,
			ang_local,
			r,
			mc._world.barriers_in,
			eff_tof_sigma,
			EkfEstimator.TOF_GATE_SIGMA,
			SensorSuite.MAX_RANGE_IN,
			i2c_fov_deg,
			i2c_sub_cnt,
			eff_max_h2,
			suppress_head,
			barriers_ver
		):
			accepted += 1
	var eff_obs: Array = plush_obstacles if not plush_obstacles.is_empty() else (mc._layout.get_plush_obstacles() if mc._layout != null else [])
	var obs_polys: Array[PackedVector2Array] = mc._get_cached_plush_polys_pair(eff_obs)["valid"]
	var wall_tof_sample: Array = []
	var wall_noise_in := float(mc._hw_noise.get("tof_noise_in", 0.0)) if hw_active else 0.0
	var half_cone := deg_to_rad(0.5 * mc._i2c_fov_deg_cached)
	var sub_cnt := mc._i2c_sub_cnt_cached

	for wr in mc._active_ekf_wall_rays():
		var local_orig := Vector2(float(wr["forward_in"]), float(wr["lateral_in"]))
		var ang_local := float(wr["angle_rad"])
		var world_orig := SensorSuite.to_world(pose_in, local_orig)
		var world_ang := pose_in.z + ang_local
		var d := -1.0
		var inc_deg := 0.0
		if i2c_on:
			var min_d := INF
			var min_inc := 0.0
			for si in range(sub_cnt):
				var frac := 0.0 if sub_cnt == 1 else (-1.0 + 2.0 * float(si) / float(sub_cnt - 1))
				var hit_info := mc._ray_cast_phys_env(world_orig, world_ang + frac * half_cone, obs_polys, SensorSuite.MAX_RANGE_IN, true)
				var sd := float(hit_info["dist"])
				if sd >= 0.0 and sd < min_d:
					min_d = sd
					min_inc = float(hit_info["incidence_deg"])
			d = -1.0 if is_inf(min_d) else min_d
			inc_deg = min_inc
		elif hw_active:
			var hit_hw := mc._ray_cast_phys_env(world_orig, world_ang, obs_polys, SensorSuite.MAX_RANGE_IN, true)
			d = float(hit_hw["dist"])
			inc_deg = float(hit_hw["incidence_deg"])
		else:
			var hit_nom := mc._ray_cast_phys_env(world_orig, world_ang, obs_polys, SensorSuite.MAX_RANGE_IN, false)
			d = float(hit_nom["dist"])

		var eff_d := d
		if hw_active:
			if eff_d < 0.0:
				wall_tof_sample.append(null)
				continue
			var drop_p := HardwareNoiseProfile.oblique_tof_dropout_prob(inc_deg, mc._hw_noise)
			if drop_p > 0.0 and mc._sensor_rng.randf() < drop_p:
				wall_tof_sample.append(null)
				continue
			if wall_noise_in > 0.0:
				eff_d = maxf(0.0, eff_d + mc._sensor_rng.randfn(0.0, wall_noise_in))
			wall_tof_sample.append(snappedf(eff_d, 0.001))
		else:
			wall_tof_sample.append(snappedf(eff_d, 0.001) if eff_d >= 0.0 else null)

		if eff_d >= 0.0:
			var d_wall_w := -1.0
			if need_d_wall_pre:
				var ro_ww := SensorSuite.to_world(ekf_pose_cur, local_orig)
				var ra_ww := ekf_pose_cur.z + ang_local
				d_wall_w = mc._ekf._ray_cast_barriers_fast(ro_ww, ra_ww, mc._world.barriers_in, SensorSuite.MAX_RANGE_IN, barriers_ver)
				if filter_sensed_occlusion and mc._is_ray_occluded_by_sensed_polys(ro_ww, ra_ww, eff_d, d_wall_w, sensed_polys):
					continue
			if skip_wall_updates:
				continue
			recovery_samples.append({"origin_local_in": local_orig, "angle_local_rad": ang_local, "range_in": eff_d})
			attempted += 1
			if high_cov and d_wall_w >= 0.0 and ((d_wall_w - eff_d) > 2.5 or (eff_d - d_wall_w) > 5.0):
				mc._ekf.range_rejected += 1
				continue
			if mc._ekf.update_range_wall(
				local_orig,
				ang_local,
				eff_d,
				mc._world.barriers_in,
				eff_tof_sigma,
				EkfEstimator.TOF_GATE_SIGMA,
				SensorSuite.MAX_RANGE_IN,
				i2c_fov_deg,
				i2c_sub_cnt,
				eff_max_h2,
				suppress_head,
				barriers_ver
			):
				accepted += 1
	mc._mlog_last_wall_tof = wall_tof_sample
	mc._i2c_wall_cached_sample = wall_tof_sample

	var rejected_cnt := attempted - accepted
	if accepted >= 2 or (accepted == 1 and rejected_cnt < 2):
		mc._ekf_range_reject_streak = 0
	elif accepted <= 1 and rejected_cnt >= 2 and not active_contact:
		mc._ekf_range_reject_streak += 1
		var need_streak := 5 if i2c_on else 10
		if mc._ekf_range_reject_streak >= need_streak and recovery_samples.size() >= 4:
			var rec_res := mc._ekf.recover_yaw_from_tof_rays(
				recovery_samples,
				mc._world.barriers_in,
				SensorSuite.MAX_RANGE_IN,
				i2c_fov_deg,
				i2c_sub_cnt,
				barriers_ver
			)
			if bool(rec_res.get("applied", false)):
				mc._ekf_range_reject_streak = 0
				if zero_oracle and mc._vmap != null:
					var rec_pose := mc._ekf.get_pose_in()
					mc._vmap.prune_ray_cleared(mc._project_tof_hits_for_ekf(tof_hits, rec_pose), 2, rec_pose)
			else:
				mc._ekf_range_reject_streak = 0


static func is_ray_occluded_by_sensed_polys(
	mc: MissionController,
	ro_w: Vector2,
	ra_w: float,
	measured_r: float,
	d_wall_ekf: float,
	sensed_polys: Array[PackedVector2Array]
) -> bool:
	if sensed_polys.is_empty():
		return false
	var d_sensed := SensorSuite.ray_cast_polygons(ro_w, ra_w, sensed_polys, SensorSuite.MAX_RANGE_IN)
	if d_sensed >= 0.0 and d_sensed <= measured_r + 2.5 and (d_wall_ekf < 0.0 or d_sensed < d_wall_ekf - 1.5):
		return true
	# When the sensor origin lies inside the 0.75 in padded sensed obstacle polygon,
	# ray_cast_polygons hits the far exit face (> measured_r + 2.5). Check the measured
	# hit point directly so close-range obstacle hits cannot leak into EKF wall updates.
	if d_wall_ekf < 0.0 or measured_r < d_wall_ekf - 5.0:
		var hit_pt := ro_w + measured_r * Vector2(cos(ra_w), sin(ra_w))
		for sp in sensed_polys:
			if SensorSuite.point_in_convex(ro_w, sp) and SensorSuite.point_in_convex(hit_pt, sp):
				return true
	return false


static func get_cached_plush_polys_pair(mc: MissionController, obstacles: Array) -> Dictionary:
	var n := obstacles.size()
	if n == 0:
		mc._cached_plush_sig.clear()
		mc._cached_plush_polys_raw.clear()
		mc._cached_plush_polys_valid.clear()
		mc._cached_cam_plush_sig.clear()
		mc._cached_cam_flag_pose = Vector2(NAN, NAN)
		return {"raw": ([] as Array[PackedVector2Array]), "valid": ([] as Array[PackedVector2Array])}
	var all_obb := true
	var sig_match := (mc._cached_plush_sig.size() == n * 5) and (mc._cached_plush_polys_raw.size() == n)
	for i in range(n):
		var obs: Variant = obstacles[i]
		if not (obs is Dictionary):
			all_obb = false
			sig_match = false
			break
		var d := obs as Dictionary
		if d.has("x0") or str(d.get("kind", "")) == "human_disc" or (d.has("radius_in") and float(d.get("radius_in", 0.0)) > 0.0):
			all_obb = false
			sig_match = false
			break
		if sig_match:
			var base := i * 5
			if (
				float(d.get("cx_in", d.get("cx", 0.0))) != mc._cached_plush_sig[base]
				or float(d.get("cy_in", d.get("cy", 0.0))) != mc._cached_plush_sig[base + 1]
				or float(d.get("yaw_rad", d.get("yaw", 0.0))) != mc._cached_plush_sig[base + 2]
				or float(d.get("length_in", 8.55)) != mc._cached_plush_sig[base + 3]
				or float(d.get("width_in", 8.2)) != mc._cached_plush_sig[base + 4]
			):
				sig_match = false
	if sig_match:
		return {"raw": mc._cached_plush_polys_raw, "valid": mc._cached_plush_polys_valid}

	var raw_polys: Array[PackedVector2Array] = []
	var valid_polys: Array[PackedVector2Array] = []
	var new_sig := PackedFloat64Array()
	if all_obb:
		new_sig.resize(n * 5)
	for i in range(n):
		var obs: Variant = obstacles[i]
		if all_obb:
			var d := obs as Dictionary
			var base := i * 5
			new_sig[base] = float(d.get("cx_in", d.get("cx", 0.0)))
			new_sig[base + 1] = float(d.get("cy_in", d.get("cy", 0.0)))
			new_sig[base + 2] = float(d.get("yaw_rad", d.get("yaw", 0.0)))
			new_sig[base + 3] = float(d.get("length_in", 8.55))
			new_sig[base + 4] = float(d.get("width_in", 8.2))
		var poly := SensorSuite.obstacle_to_polygon(obs)
		raw_polys.append(poly)
		if poly.size() >= 3:
			valid_polys.append(poly)
	if all_obb:
		mc._cached_plush_sig = new_sig
		mc._cached_plush_polys_raw = raw_polys
		mc._cached_plush_polys_valid = valid_polys
	else:
		mc._cached_plush_sig.clear()
		mc._cached_plush_polys_raw.clear()
		mc._cached_plush_polys_valid.clear()
	return {"raw": raw_polys, "valid": valid_polys}


static func ray_cast_phys_env(
	mc: MissionController,
	origin: Vector2,
	angle_rad: float,
	obs_polys: Array[PackedVector2Array],
	max_range_in: float,
	need_incidence: bool
) -> Dictionary:
	var use_g02 := (mc._world != null and mc._world.g02_tolerance_in > 0.0)
	var raycaster: EkfEstimator = mc._phys_ray_ekf if use_g02 else mc._ekf
	var phys_barriers := mc._world.get_physical_barriers_readonly() if use_g02 else mc._world.barriers_in
	var best_d := raycaster._ray_cast_barriers_fast(origin, angle_rad, phys_barriers, max_range_in, mc._world.barriers_version if mc._world != null else -1)
	var best_inc := 0.0
	if need_incidence and best_d >= 0.0:
		var u := Vector2(cos(angle_rad), sin(angle_rad))
		var cos_i := clampf(absf(u.x * raycaster._last_hit_nx + u.y * raycaster._last_hit_ny), 0.0, 1.0)
		best_inc = rad_to_deg(acos(cos_i))
	if not obs_polys.is_empty():
		var obs_lim := best_d if best_d >= 0.0 else max_range_in
		if need_incidence:
			var obs_hit := mc._ray_cast_polys_with_incidence(origin, angle_rad, obs_polys, obs_lim)
			var d_o := float(obs_hit["dist"])
			if d_o >= 0.0 and (best_d < 0.0 or d_o < best_d):
				best_d = d_o
				best_inc = float(obs_hit["incidence_deg"])
		else:
			var d_o := SensorSuite.ray_cast_polygons(origin, angle_rad, obs_polys, obs_lim)
			if d_o >= 0.0 and (best_d < 0.0 or d_o < best_d):
				best_d = d_o
	return {"dist": best_d, "incidence_deg": best_inc}


static func ray_cast_polys_with_incidence(
	origin: Vector2,
	angle_rad: float,
	polygons: Array[PackedVector2Array],
	max_range_in: float
) -> Dictionary:
	if not is_finite(origin.x) or not is_finite(origin.y) or not is_finite(angle_rad):
		return {"dist": -1.0, "incidence_deg": 0.0}
	var dx := cos(angle_rad)
	var dy := sin(angle_rad)
	var best := INF
	var best_cos := 1.0
	for poly in polygons:
		var n := poly.size()
		if n < 2:
			continue
		for i in range(n):
			var a := poly[i]
			var b := poly[(i + 1) % n]
			var ex := b.x - a.x
			var ey := b.y - a.y
			var den := dx * ey - dy * ex
			if absf(den) < 1e-12:
				continue
			var t := ((a.x - origin.x) * ey - (a.y - origin.y) * ex) / den
			var u := ((a.x - origin.x) * dy - (a.y - origin.y) * dx) / den
			if t >= 0.0 and u >= 0.0 and u <= 1.0 and t < best:
				best = t
				var elen := sqrt(ex * ex + ey * ey)
				if elen > 1e-12:
					var nx := ey / elen
					var ny := -ex / elen
					best_cos = clampf(absf(dx * nx + dy * ny), 0.0, 1.0)
	if is_inf(best) or best > max_range_in:
		return {"dist": -1.0, "incidence_deg": 0.0}
	return {"dist": best, "incidence_deg": rad_to_deg(acos(best_cos))}
