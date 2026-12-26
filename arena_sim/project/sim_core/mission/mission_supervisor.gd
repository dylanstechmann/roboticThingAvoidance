class_name MissionSupervisor
extends RefCounted
## Extracted mission phase state machine, exchange machine dispatch, match-start /
## box-resolution / stop handlers, and straightaway line-violation checks for MissionController.
##
## Keeps all state on MissionController for 100% backward compatibility and
## bitwise 120 Hz Jolt parity while reducing mission_controller.gd complexity.


static func update_supervisor_and_exchange(
	mc: MissionController,
	state: Dictionary,
	nav_pose: Vector3,
	true_pose: Vector3,
	lift_m: float,
	gate_open: float,
	cam_read: Dictionary,
	dt: float
) -> void:
	if mc._phase in ["DONE", "STOPPED"]:
		return

	var zero_oracle := mc._is_zero_oracle_active()
	var prev_phase := mc._phase
	if mc._phase == "WAIT_START":
		if mc.start_trigger_mode == "switch_hold_5s":
			var sw_pressed := bool(state["start_switch"]) if state.has("start_switch") else true
			if sw_pressed:
				start_match(mc, "switch_hold_5s")
				mc._phase = "SWITCH_HOLD"
		elif bool(state.get("start_switch", false)):
			start_match(mc, "switch")
			mc._phase = "SWITCH_HOLD"
		elif bool(cam_read.get("flag_visible", false)):
			var seen_up := bool(cam_read.get("flag_up", false))
			if mc.start_trigger_mode == "flag_lower":
				if not seen_up and mc._flag_armed:
					mc._flag_down_frames += 1
					mc._flag_down_s += dt
					if mc._flag_down_frames >= 3 or mc._flag_down_s >= 0.12:
						start_match(mc, "flag_lower")
						mc._green_start = true
						mc._events["green_start"] = mc._t
						mc._phase = "ENTER"
				else:
					mc._flag_down_frames = 0
					mc._flag_down_s = 0.0
					if seen_up:
						mc._flag_up_frames += 1
						mc._flag_up_s += dt
						if not mc._flag_armed and (mc._flag_up_frames >= 10 or mc._flag_up_s >= 0.45):
							mc._flag_armed = true
			else:
				if seen_up and mc._flag_armed:
					mc._flag_up_frames += 1
					mc._flag_up_s += dt
					if mc._flag_up_frames >= 3 or mc._flag_up_s >= 0.12:
						start_match(mc, "flag")
						mc._green_start = true
						mc._events["green_start"] = mc._t
						mc._phase = "ENTER"
				else:
					mc._flag_up_frames = 0
					mc._flag_up_s = 0.0
					if not seen_up:
						mc._flag_down_frames += 1
						mc._flag_down_s += dt
						if not mc._flag_armed and (mc._flag_down_frames >= 10 or mc._flag_down_s >= 0.45):
							mc._flag_armed = true
		if mc.controller_mode == "manual_teleop" and mc._world != null and not mc._world.start_box_in.is_empty():
			var sb := mc._world.start_box_in
			var in_start := (
				true_pose.x >= float(sb["x0"]) and true_pose.x <= float(sb["x1"])
				and true_pose.y >= float(sb["y0"]) and true_pose.y <= float(sb["y1"])
			)
			if not in_start and mc._t0 < 0.0:
				start_match(mc, "early_move")
				mc._early_start = true
				mc._events["early_start"] = mc._t
				mc._phase = "ENTER"

	elif mc._phase == "SWITCH_HOLD":
		if mc._t0 >= 0.0 and (mc._t - mc._t0) >= 5.0:
			if mc.start_trigger_mode == "switch_hold_5s":
				mc._green_start = true
				mc._events["green_start"] = mc._t
			mc._phase = "ENTER"

	elif mc._phase == "ENTER":
		if mc._route_done or bool(state.get("checker_crossing", false)):
			mc._entered = true
			mc._events["entered"] = mc._t
			mc._lap_ref_odo_m = mc._odometry_m
			mc._phase = "LAP"

	elif mc._phase == "LAP":
		if mc._box_source != "tag" and not mc._tag_votes.is_empty():
			resolve_box(mc, nav_pose)
		var need_m := (1.0 - MissionController.LAP_TOLERANCE) * (mc._route_planner.lap_length_in * RobotConfig.IN_TO_M)
		var cross := mc._route_done or (bool(state.get("checker_crossing", false)) and (mc._odometry_m - mc._lap_ref_odo_m) >= need_m)
		if cross:
			mc._laps += 1
			mc._lap_ref_odo_m = mc._odometry_m
			mc._events["lap_%d" % mc._laps] = mc._t
			if mc._laps >= 3:
				mc._finish_s = (mc._t - mc._t0) if mc._t0 >= 0.0 else mc._t
				mc._phase = "PARK"
			elif mc._laps == 2:
				mc._flag_servo_up = true
				var has_pickup := mc._cfg.has_pickup if mc._cfg != null else true
				if has_pickup:
					resolve_box(mc)
					mc._phase = "TO_PIT"
				else:
					mc._exchange_result = "skipped"
			if mc._phase == "LAP":
				if mc._world != null and mc._world.lane_rule == "enforced" and nav_pose.x >= 38.0 and nav_pose.x <= 86.0:
					var enf_s_w := "low" if nav_pose.y < 24.0 else "high"
					mc._route_planner._enforced_lock_active = true
					mc._route_planner._enforced_lock_side = enf_s_w
					mc._route_planner._enforced_lock_outer = (nav_pose.y < 11.98) if enf_s_w == "low" else (nav_pose.y > 36.02)
				if mc.contact_aware_lanes and zero_oracle:
					var cur_sensed := mc._vmap.vehicles()
					mc._route_planner.replanned_vehicle_count = cur_sensed.size()
					mc._rebuild_lap_route(cur_sensed)
				elif mc.contact_aware_lanes and (mc.controller_mode in ["classical", "rl_single_plush_policy", "rl_compact_8_5_policy", "rl_mlp_sensed_pico2_policy", "custom_rl_policy"]):
					if state.has("plush_obstacles_live") and (state["plush_obstacles_live"] is Array):
						mc._rebuild_lap_route(state["plush_obstacles_live"] as Array)
					elif not mc._sim_plush_live.is_empty():
						mc._rebuild_lap_route(mc._sim_plush_live)
				mc._route_planner._enforced_lock_active = false
				mc._route_index = 0
				mc._route_done = false

	elif mc._phase == "TO_PIT":
		if mc._box_source != "tag" and not mc._tag_votes.is_empty():
			resolve_box(mc, nav_pose)
		if mc._route_done or bool(state.get("at_pit_box", false)):
			if not mc._attempt_exchange or (mc._cfg != null and not mc._cfg.has_pickup):
				mc._exchange_result = "skipped"
				mc._phase = "EXIT_PIT"
			else:
				mc._exchange_sm.exchange_attempt = 1
				mc._align_retries = 0
				mc._exchange_started_s = mc._t
				mc._exchange_subphase = "lower_lift" if mc.physical_exchange else "timed_wait"
				mc._subphase_t = 0.0
				mc._exchange_sm.exchange_drop_anchor_in = Vector2(nav_pose.x, nav_pose.y)
				mc._has_sensed_blue_tire_est = false
				mc._phase = "EXCHANGE"

	elif mc._phase == "EXCHANGE":
		step_exchange_machine(mc, state, nav_pose, lift_m, gate_open, dt)

	elif mc._phase == "EXIT_PIT":
		if mc._route_done or bool(state.get("checker_crossing", false)):
			mc._lap_ref_odo_m = mc._odometry_m
			if mc._laps == 2:
				mc._flag_servo_up = true
			if zero_oracle and mc._world != null and mc._world.lane_rule == "enforced" and mc._ekf.get_covariance_xy_trace() > 0.5:
				var cur_sensed_relock := mc._vmap.vehicles()
				var relock_polys: Array[PackedVector2Array] = []
				for sv_r in cur_sensed_relock:
					var sp_r := SensorSuite.obstacle_to_polygon(sv_r)
					if sp_r.size() >= 3:
						relock_polys.append(sp_r)
				var b_ver := mc._world.barriers_version
				var i2c_fov_r := mc._i2c_fov_deg_cached if mc._i2c_enabled_cached else 0.0
				var i2c_sub_r := mc._i2c_sub_cnt_cached if mc._i2c_enabled_cached else 1
				var relock_wall_rays := mc._active_ekf_wall_rays()
				var n_wr := mini(relock_wall_rays.size(), mc._i2c_wall_cached_sample.size())
				for wi in range(n_wr):
					var samp: Variant = mc._i2c_wall_cached_sample[wi]
					if samp == null:
						continue
					var meas_d := float(samp)
					if not is_finite(meas_d) or meas_d <= 0.0 or meas_d > SensorSuite.MAX_RANGE_IN:
						continue
					var wr_d: Dictionary = relock_wall_rays[wi]
					var l_orig := Vector2(float(wr_d["forward_in"]), float(wr_d["lateral_in"]))
					var l_ang := float(wr_d["angle_rad"])
					var ep_r := mc._ekf.get_pose_in()
					var ro_r := SensorSuite.to_world(ep_r, l_orig)
					var ra_r := ep_r.z + l_ang
					var exp_d := mc._ekf._ray_cast_barriers_fast(ro_r, ra_r, mc._world.barriers_in, SensorSuite.MAX_RANGE_IN, b_ver)
					if exp_d < 0.0 or absf(meas_d - exp_d) > 4.0:
						continue
					if not relock_polys.is_empty():
						var d_occ := SensorSuite.ray_cast_polygons(ro_r, ra_r, relock_polys, SensorSuite.MAX_RANGE_IN)
						if d_occ >= 0.0 and d_occ < exp_d - 1.5:
							continue
					mc._ekf.update_range_wall(l_orig, l_ang, meas_d, mc._world.barriers_in, 0.55, 5.5, SensorSuite.MAX_RANGE_IN, i2c_fov_r, i2c_sub_r, 0.4, false, b_ver)
				nav_pose = mc._ekf.get_pose_in()
			if mc._world != null and mc._world.lane_rule == "enforced" and nav_pose.x >= 38.0 and nav_pose.x <= 86.0:
				var enf_s_ex := "low" if nav_pose.y < 24.0 else "high"
				mc._route_planner._enforced_lock_active = true
				mc._route_planner._enforced_lock_side = enf_s_ex
				mc._route_planner._enforced_lock_outer = (nav_pose.y < 11.98) if enf_s_ex == "low" else (nav_pose.y > 36.02)
			if mc.contact_aware_lanes and zero_oracle:
				var cur_sensed_exit := mc._vmap.vehicles()
				mc._route_planner.replanned_vehicle_count = cur_sensed_exit.size()
				mc._rebuild_lap_route(cur_sensed_exit)
			elif mc.contact_aware_lanes and (mc.controller_mode in ["classical", "rl_single_plush_policy", "rl_compact_8_5_policy", "rl_mlp_sensed_pico2_policy", "custom_rl_policy"]):
				if state.has("plush_obstacles_live") and (state["plush_obstacles_live"] is Array):
					mc._rebuild_lap_route(state["plush_obstacles_live"] as Array)
				elif not mc._sim_plush_live.is_empty():
					mc._rebuild_lap_route(mc._sim_plush_live)
			mc._route_planner._enforced_lock_active = false
			mc._phase = "LAP"

	elif mc._phase == "PARK":
		if mc._box_source != "tag" and not mc._tag_votes.is_empty():
			resolve_box(mc, nav_pose)
		var box := mc._world.get_pit_box(mc._resolved_box) if mc._world != null else {"x0": 1.0, "y0": 3.0, "x1": 13.0, "y1": 15.0}
		var true_box := mc._world.get_pit_box(mc._world.assigned_box) if mc._world != null else box
		# Referee scoring overlap strictly uses true_pose against true_box (_world.assigned_box);
		# autonomous PARK -> DONE decision uses nav_pose against nav box (_resolved_box).
		var true_poly := mc._get_robot_footprint(true_pose)
		var true_overlap := SensorSuite.overlap_fraction(true_poly, true_box)
		mc._park_overlap_frac = true_overlap
		var nav_overlap := SensorSuite.overlap_fraction(mc._get_robot_footprint(nav_pose), box)
		var tof_park_ok := true
		var park_aligned_in_box := true
		var front_tof := -1.0
		var park_check := {}
		var eff_y_ok := true
		var eff_front_deep := true
		var eff_front_ok := true
		var eff_sensed_ov_ok := true
		if zero_oracle and mc.pit_align_entry:
			mc._park_tof_confirmed = false
			var box_cy_pchk := 0.5 * (float(box.get("y0", 18.0)) + float(box.get("y1", 30.0)))
			var hw_active_p := mc._hw_active_cached
			var tof_noisy := mc._sensor_noise_enabled or hw_active_p
			var i2c_on_p := mc._i2c_enabled_cached
			var fresh_sample := (not i2c_on_p) or mc._i2c_tof_fresh
			park_check = mc._zero_oracle_park_tof_check(nav_pose)
			var raw_has_xy := bool(park_check.get("has_x", false)) and bool(park_check.get("has_y", false))
			if fresh_sample:
				if raw_has_xy and not bool(park_check.get("wrong_box", false)):
					var ema_alpha := 0.25 if i2c_on_p else 0.15
					if mc._park_tof_ema_count <= 0:
						mc._park_tof_ema_front = float(park_check["front_tof"])
						mc._park_tof_ema_y = float(park_check["y_sensed"])
						mc._park_tof_ema_count = 1
					else:
						mc._park_tof_ema_front = lerpf(mc._park_tof_ema_front, float(park_check["front_tof"]), ema_alpha)
						mc._park_tof_ema_y = lerpf(mc._park_tof_ema_y, float(park_check["y_sensed"]), ema_alpha)
						mc._park_tof_ema_count += 1
				elif not bool(park_check.get("has_x", false)) or bool(park_check.get("wrong_box", false)):
					mc._park_tof_ema_count = 0
					mc._park_tof_confirm_streak = 0
			var use_ema := tof_noisy and mc._park_tof_ema_count > 0
			front_tof = mc._park_tof_ema_front if use_ema else float(park_check.get("front_tof", -1.0))
			var eff_y := mc._park_tof_ema_y if use_ema else float(park_check.get("y_sensed", -1.0))
			var park_wall_x0 := float(park_check.get("wall_x0", 1.0))
			var park_front_ox := float(park_check.get("front_origin_x", 5.0))
			var eff_x := (park_wall_x0 + (park_front_ox + front_tof) * absf(cos(nav_pose.z))) if (use_ema and cos(nav_pose.z) <= -0.965) else float(park_check.get("x_sensed", -1.0))
			if bool(park_check.get("can_reloc", false)) and ((not tof_noisy) or mc._park_tof_ema_count >= 3 or bool(park_check.get("wrong_box", false))):
				var reloc_x := float(park_check["x_sensed"]) if bool(park_check.get("wrong_box", false)) else eff_x
				var reloc_y := float(park_check["y_sensed"]) if bool(park_check.get("wrong_box", false)) else eff_y
				var reloc_thr := 2.2 if tof_noisy else 1.8
				if absf(reloc_x - nav_pose.x) > reloc_thr or absf(reloc_y - nav_pose.y) > reloc_thr:
					mc._ekf.init_pose(Vector3(reloc_x, reloc_y, nav_pose.z), 0.25, 0.25, 0.03)
					nav_pose = mc._ekf.get_pose_in()
					nav_overlap = SensorSuite.overlap_fraction(mc._get_robot_footprint(nav_pose), box)
			var eff_has_xy := raw_has_xy or (use_ema and mc._park_tof_ema_count >= 3 and bool(park_check.get("has_x", false)) and not bool(park_check.get("wrong_box", false)))
			var eff_sensed_ov := SensorSuite.overlap_fraction(mc._get_robot_footprint(Vector3(eff_x, eff_y, nav_pose.z)), box) if (eff_has_xy and cos(nav_pose.z) <= -0.965) else 0.0
			park_aligned_in_box = (mc._route_done or mc._pit_stage == "enter") and absf(nav_pose.y - box_cy_pchk) <= 2.65 and nav_pose.x <= 13.5 and cos(nav_pose.z) <= -0.965
			eff_y_ok = (bool(park_check.get("has_y", false)) or eff_has_xy) and absf(eff_y - box_cy_pchk) <= 2.65
			eff_front_deep = cos(nav_pose.z) <= -0.965 and front_tof >= 0.1 and front_tof <= 2.65
			eff_sensed_ov_ok = eff_has_xy and eff_sensed_ov >= 0.83
			var park_stall_cand := (
				park_aligned_in_box
				and eff_y_ok
				and eff_sensed_ov_ok
				and nav_overlap >= 0.83
				and cos(nav_pose.z) <= -0.965
				and front_tof >= 0.1
				and front_tof <= 3.35
				and absf(mc._sensed_v_in_s) < 0.5
			)
			var noisy_drop_hold := (
				tof_noisy
				and (not eff_has_xy)
				and (not bool(park_check.get("wrong_box", false)))
				and park_aligned_in_box
				and nav_overlap >= 0.83
				and absf(mc._sensed_v_in_s) < 0.5
				and mc._park_stalled_box_s > 0.0
			)
			if park_stall_cand:
				mc._park_stalled_box_s += maxf(0.0, dt)
			elif not noisy_drop_hold:
				mc._park_stalled_box_s = 0.0
			eff_front_ok = eff_front_deep or (mc._park_stalled_box_s >= 0.4 and front_tof >= 0.1 and front_tof <= 3.35)
			var sample_confirmed := park_aligned_in_box and eff_front_ok and eff_y_ok and eff_sensed_ov_ok
			var req_confirm := (4 if i2c_on_p else 8) if tof_noisy else 1
			if fresh_sample:
				if sample_confirmed:
					mc._park_tof_confirm_streak += 1
				else:
					mc._park_tof_confirm_streak = maxi(0, mc._park_tof_confirm_streak - 1)
			if sample_confirmed and mc._park_tof_confirm_streak >= req_confirm:
				mc._park_tof_confirmed = true
			tof_park_ok = mc._park_tof_confirmed
		if mc.pit_align_entry:
			var cg_park := mc._pit_corner_and_goal()
			var g_park: Vector2 = cg_park[1]
			var park_dist := Vector2(nav_pose.x, nav_pose.y).distance_to(g_park)
			var req_park_ov := 0.82 if zero_oracle else 0.75
			var y_park_ok := (not zero_oracle) or eff_y_ok
			var tof_wall_seated := zero_oracle and park_aligned_in_box and mc._park_tof_confirmed and y_park_ok and nav_overlap >= 0.80 and eff_front_ok and eff_sensed_ov_ok
			if tof_park_ok and y_park_ok and ((nav_overlap >= req_park_ov and park_dist < 3.0) or (nav_overlap >= 0.84 and park_dist < 4.8) or tof_wall_seated):
				mc._parked = (true_overlap >= 0.75)
				mc._events["parked"] = mc._t
				mc._phase = "DONE"
		if mc._phase == "PARK":
			if (mc._route_done and tof_park_ok) or (not zero_oracle and bool(state.get("in_assigned_box", false))):
				var req_done_ov := 0.82 if (zero_oracle and mc.pit_align_entry) else 0.75
				var y_done_ok := (not zero_oracle) or (not mc.pit_align_entry) or eff_y_ok
				var tof_wall_done := zero_oracle and mc.pit_align_entry and park_aligned_in_box and mc._park_tof_confirmed and y_done_ok and nav_overlap >= 0.80 and eff_front_ok and eff_sensed_ov_ok
				var nav_ok := ((nav_overlap >= req_done_ov) or tof_wall_done or (not zero_oracle and bool(state.get("in_assigned_box", false)))) and y_done_ok
				if nav_ok:
					mc._parked = (true_overlap >= 0.75) or (not zero_oracle and bool(state.get("in_assigned_box", false)))
					mc._events["parked"] = mc._t
					mc._phase = "DONE"
	else:
		mc._park_tof_ema_count = 0
		mc._park_tof_confirm_streak = 0
		mc._park_stalled_box_s = 0.0

	if mc._phase != prev_phase or mc._route_name.is_empty():
		mc._set_route_for_phase(mc._phase)


static func step_exchange_machine(
	mc: MissionController,
	state: Dictionary,
	pose_in: Vector3,
	lift_m: float,
	gate_open: float,
	dt: float
) -> void:
	var zero_oracle := mc._is_zero_oracle_active()
	var has_ext_tire := state.has("blue_tire_in_intake")
	var pit_fixture_on := mc._world.pit_fixture_enabled if mc._world != null else true
	var mech_id := mc._cfg.mechanism_id if mc._cfg != null else "fork_and_54mm_gate"
	var bare_floor_capable := (mech_id == "beveled_wedge_roller_scoop" or mech_id == "bore_mandrel_fork")
	var surrogate_bare_floor_blocked := (not has_ext_tire) and (not pit_fixture_on) and (not bare_floor_capable)
	var sensed_p := mc._ekf.get_pose_in() if zero_oracle else pose_in
	var ps_read := mc._sample_pocket_sensor(state)
	var ctx := {
		"state": state,
		"sensed_pose_in": sensed_p,
		"true_pose_in": mc._sim_pose_in,
		"pose_in": sensed_p,
		"lift_m": lift_m,
		"gate_open": gate_open,
		"t_s": mc._t,
		"sim_v_in_s": mc._sensed_v_in_s if zero_oracle else mc._sim_v_in_s,
		"phase": mc._phase,
		"resolved_box": mc._resolved_box,
		"cam_read": mc._last_cam_read,
		"tine_touch": bool(state.get("tine_touch", state.get("blue_tire_in_intake", mc._sim_blue_tire_in_intake))),
		"gate_touch": bool(state.get("gate_touch", mc._sim_gate_open <= 0.15 and mc._sim_blue_tire_in_intake)),
		"has_pocket_sensor": bool(ps_read.get("enabled", false)),
		"pocket_sensor_detected": bool(ps_read.get("detected", false)),
		"pocket_sensor_range_mm": float(ps_read.get("range_mm", -1.0)),
		"pocket_sensor_seated": bool(ps_read.get("seated", false)),
		"live_physics": has_ext_tire,
		"oracle_free": zero_oracle,
		"pit_fixture_enabled": pit_fixture_on,
		"surrogate_intake_ok": mc._sim_blue_tire_in_intake,
		"surrogate_bare_floor_blocked": surrogate_bare_floor_blocked,
	}
	var prev_sub := mc._exchange_subphase
	var res := mc._exchange_sm.step_exchange_machine(ctx, dt)
	var evs: Dictionary = res.get("events", {}) as Dictionary
	for k in evs.keys():
		mc._events[k] = evs[k]
	if mc._exchange_subphase == "stage_blue" and prev_sub != "stage_blue":
		mc._has_sensed_blue_tire_est = false
	var next_p := str(res.get("next_phase", mc._phase))
	if next_p != mc._phase:
		mc._phase = next_p


static func start_match(mc: MissionController, kind: String) -> void:
	mc._t0 = mc._t
	mc._start_kind = kind
	resolve_box(mc)


static func resolve_box(mc: MissionController, nav_pose_opt: Variant = null) -> void:
	if mc._box_source == "tag":
		return
	var prev_box := mc._resolved_box
	var prev_src := mc._box_source
	var best_id := 0
	var best_votes := 0
	var runner_up := 0
	for tid in mc._tag_votes.keys():
		var v := int(mc._tag_votes[tid])
		if v > best_votes:
			runner_up = best_votes
			best_votes = v
			best_id = int(tid)
		elif v > runner_up:
			runner_up = v
	if best_votes >= 3 and best_votes > runner_up and best_id in [1, 2, 3]:
		mc._resolved_box = best_id
		mc._box_source = "tag"
	elif mc._box_source.is_empty():
		if mc._is_zero_oracle_active():
			mc._resolved_box = 2
			mc._box_source = "zero_oracle_default"
		else:
			mc._resolved_box = mc._world.assigned_box if mc._world != null else 2
			mc._box_source = "world"
	if mc._resolved_box != prev_box or (mc._box_source == "tag" and prev_src != "tag"):
		mc._route_planner.rebuild_pit_routes_for_box()
		if (mc._phase in ["TO_PIT", "PARK"]) and mc._resolved_box != prev_box:
			mc._route_planner.to_pit_replanned = false
			mc._route_planner.to_pit_detour_active = false
			mc._route_done = false
			mc._pit_stage = "approach"
			var nav_p: Vector3 = (nav_pose_opt as Vector3) if (nav_pose_opt is Vector3) else (mc._ekf.get_pose_in() if mc._is_zero_oracle_active() else mc._sim_pose_in)
			var on_pit_side := nav_p.x < 26.5 or (nav_p.x < 28.5 and (nav_p.y < 15.5 or nav_p.y > 32.5))
			if on_pit_side:
				# Already west of or passing through the pit doorway: transfer along the open pit lane
				# instead of snapping back across pit_divider toward GATE (36.8, 24.0).
				var cg_res := mc._pit_corner_and_goal()
				var c_res: Vector2 = cg_res[0]
				var g_res: Vector2 = cg_res[1]
				var lane_x := MissionRoutePlanner.PIT_LANE_X
				var xfer_wps: Array = [Vector2(nav_p.x, nav_p.y)]
				if nav_p.x > lane_x + 1.2:
					var clear_y := nav_p.y
					if nav_p.y < 16.5 and nav_p.x >= 19.5:
						clear_y = minf(nav_p.y, 10.2)
					elif nav_p.y > 31.5 and nav_p.x >= 19.5:
						clear_y = maxf(nav_p.y, 38.2)
					if absf(clear_y - nav_p.y) > 0.4:
						xfer_wps.append(Vector2(nav_p.x, clear_y))
					xfer_wps.append(Vector2(lane_x, clear_y))
				elif nav_p.x < lane_x - 1.5:
					xfer_wps.append(Vector2(lane_x, nav_p.y))
				xfer_wps.append(c_res)
				xfer_wps.append(g_res)
				mc._routes[mc._phase] = MissionController.RoutePath.new(MissionRoutePlanner.polyline(xfer_wps))
				mc._route_index = 0
				mc._pit_stage = "to_corner" if nav_p.x <= lane_x + 2.0 else "approach"
			elif mc._routes.has(mc._phase):
				var rp: MissionController.RoutePath = mc._routes[mc._phase]
				if rp != null and not rp.pts.is_empty():
					mc._route_index = rp.nearest(nav_p.x, nav_p.y, 0, rp.pts.size())
			if mc._phase == "PARK":
				mc._park_tof_ema_count = 0
				mc._park_tof_confirm_streak = 0
				mc._park_tof_confirmed = false
				mc._park_stalled_box_s = 0.0


static func enter_stopped(mc: MissionController, reason: String) -> void:
	mc._stop_reason = reason
	mc._phase = "STOPPED"
	mc._events["stopped_%s" % reason] = mc._t


static func check_straightaway_line_violation(mc: MissionController, prev_pose: Vector3, cur_pose: Vector3) -> void:
	var outer: PackedVector2Array = mc._band_rings.get("outer", PackedVector2Array())
	var inner: PackedVector2Array = mc._band_rings.get("inner", PackedVector2Array())
	var on_straight := (cur_pose.x >= 44.0 and cur_pose.x <= 80.0) or (prev_pose.x >= 44.0 and prev_pose.x <= 80.0)
	if not on_straight:
		mc._was_on_straight_white = false
		return

	var now_white := false
	if not outer.is_empty() and not inner.is_empty():
		now_white = SensorSuite.band_white(Vector2(cur_pose.x, cur_pose.y), outer, inner)

	var crossed_segment := false
	var bands: Array[float] = [11.98, 36.02]
	for band_y in bands:
		var dy0 := prev_pose.y - band_y
		var dy1 := cur_pose.y - band_y
		if (dy0 < 0.0 and dy1 > 0.0) or (dy0 > 0.0 and dy1 < 0.0):
			var t_hit := absf(dy0) / maxf(1e-9, absf(dy0) + absf(dy1))
			var x_hit := lerpf(prev_pose.x, cur_pose.x, t_hit)
			if x_hit >= 44.0 and x_hit <= 80.0:
				crossed_segment = true
				break

	if (crossed_segment or now_white) and not mc._was_on_straight_white:
		mc._line_violations += 1
		mc._events["line_violation_%d" % mc._line_violations] = mc._t

	mc._was_on_straight_white = now_white
