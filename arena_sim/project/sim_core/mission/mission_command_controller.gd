class_name MissionCommandController
extends RefCounted
## Extracted command computation, exchange machine stepping, stall watchdog
## dispatch, and stall replan handlers for MissionController.
##
## Keeps all state on MissionController for 100% backward compatibility and
## bitwise 120 Hz Jolt parity while reducing mission_controller.gd complexity.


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


static func compute_command(
	mc: MissionController,
	state: Dictionary,
	pose_in: Vector3,
	_cur_v_in_s: float,
	_cur_w_rad_s: float,
	_lift_m: float,
	_gate_open: float,
	_dt: float
) -> Dictionary:
	var has_pickup_cfg := mc._cfg == null or mc._cfg.has_pickup
	var blue_carry_active := mc._blue_tire_carried or mc._exchange_sm.is_blue_carry_pending() or (mc._phase == "EXIT_PIT" and mc._exchange_result == "done" and not mc._blue_revoked)
	var lift_target_m := 0.045 if (mc._red_tire_carried or blue_carry_active or (mc._phase == "PARK" and has_pickup_cfg)) else 0.0
	var gate_target_open := 1.0 if (mc._phase == "PARK" and has_pickup_cfg and not blue_carry_active and not mc._red_tire_carried) else 0.0

	if mc._phase in ["DONE", "STOPPED"]:
		return {
			"v_cmd": 0.0,
			"w_cmd": 0.0,
			"lift_target_m": lift_target_m,
			"gate_target_open": gate_target_open,
		}

	if mc.controller_mode == "manual_teleop":
		var mv := clampf(float(state.get("manual_v", 0.0)), -1.0, 1.0)
		var mw := clampf(float(state.get("manual_w", 0.0)), -1.0, 1.0)
		var ml := float(state.get("manual_lift_target_m", lift_target_m))
		var mg := clampf(float(state.get("manual_gate_open", gate_target_open)), 0.0, 1.0)
		return {
			"v_cmd": mv,
			"w_cmd": mw,
			"lift_target_m": ml,
			"gate_target_open": mg,
		}

	if mc._phase in ["WAIT_START", "SWITCH_HOLD"]:
		return {
			"v_cmd": 0.0,
			"w_cmd": 0.0,
			"lift_target_m": lift_target_m,
			"gate_target_open": gate_target_open,
		}

	if mc._phase == "EXCHANGE":
		if not mc.physical_exchange:
			return {
				"v_cmd": 0.0,
				"w_cmd": 0.0,
				"lift_target_m": lift_target_m,
				"gate_target_open": 0.0,
			}
		return exchange_subphase_command(mc, state, pose_in)

	if not mc._recovery_phase.is_empty():
		var tp_rec: Vector2 = mc._target_for_pose(pose_in, 4.0)["point"]
		return mc._watchdog.get_recovery_command(pose_in, tp_rec, lift_target_m, gate_target_open)

	if mc.pit_align_entry and (mc._phase in ["TO_PIT", "PARK"]) and not mc._route_done and not mc._pit_stage.is_empty():
		if mc._phase == "PARK" and mc._is_zero_oracle_active() and mc._pit_stage == "enter" and cos(pose_in.z) <= -0.965 and pose_in.x <= 13.5:
			var chk_early := mc._zero_oracle_park_tof_check(pose_in)
			var box_early := mc._world.get_pit_box(mc._resolved_box) if mc._world != null else {"x0": 1.0, "y0": 3.0, "x1": 13.0, "y1": 15.0}
			var box_cy_early := 0.5 * (float(box_early.get("y0", 18.0)) + float(box_early.get("y1", 30.0)))
			var nav_ov_early := SensorSuite.overlap_fraction(mc._get_robot_footprint(pose_in), box_early)
			if absf(pose_in.y - box_cy_early) <= 2.65 and bool(chk_early.get("y_ok", false)) and bool(chk_early.get("front_deep", false)) and bool(chk_early.get("sensed_ov_ok", false)) and nav_ov_early >= 0.82:
				var f_tof_early := mc._park_tof_ema_front if (mc._park_tof_ema_count > 0) else float(chk_early.get("front_tof", -1.0))
				if f_tof_early >= 0.1 and f_tof_early <= 1.85:
					return {
						"v_cmd": 0.0,
						"w_cmd": 0.0,
						"lift_target_m": lift_target_m,
						"gate_target_open": gate_target_open,
					}
		if not (mc._route_planner.to_pit_detour_active and mc._pit_stage == "approach"):
			var pc := mc._pit_entry_command(pose_in, lift_target_m, gate_target_open)
			if not pc.is_empty():
				return pc

	if mc.pit_align_entry and mc._phase == "PARK" and mc._is_zero_oracle_active() and (mc._route_done or mc._pit_stage == "enter"):
		var g_cmd_creep: Vector2 = mc._pit_corner_and_goal()[1]
		var chk_creep := mc._zero_oracle_park_tof_check(pose_in)
		var f_tof_park := float(chk_creep.get("front_tof", -1.0))
		var eff_f_creep := mc._park_tof_ema_front if (mc._park_tof_ema_count > 0) else f_tof_park
		if mc._route_done and (pose_in.x > 13.5 or (pose_in.x >= 12.6 and (bool(chk_creep.get("wrong_box", false)) or absf(pose_in.y - g_cmd_creep.y) > 3.5))):
			mc._route_done = false
			mc._pit_stage = "approach"
			if mc._routes.has("PARK"):
				var rp_park: MissionController.RoutePath = mc._routes["PARK"]
				if rp_park != null and not rp_park.pts.is_empty():
					mc._route_index = rp_park.nearest(pose_in.x, pose_in.y, 0, rp_park.pts.size())
		elif pose_in.x <= 15.5:
			if pose_in.x <= 13.0 and bool(chk_creep.get("wrong_box", false)):
				if pose_in.x >= 12.6 and f_tof_park >= 7.5:
					mc._route_done = false
					mc._pit_stage = "approach"
				else:
					var lat_rev_err := clampf(g_cmd_creep.y - pose_in.y, -2.0, 2.0)
					var pi_err_rev := SensorSuite.wrap_angle(PI + clampf(lat_rev_err * 0.18, -0.25, 0.25) - pose_in.z)
					return {
						"v_cmd": -0.32,
						"w_cmd": clampf(1.2 * pi_err_rev, -0.35, 0.35),
						"lift_target_m": lift_target_m,
						"gate_target_open": gate_target_open,
					}
			elif pose_in.x <= 13.0 and cos(pose_in.z) > -0.965:
				var yaw_err := SensorSuite.wrap_angle(PI - pose_in.z)
				return {
					"v_cmd": 0.0,
					"w_cmd": clampf(1.6 * yaw_err, -0.55, 0.55),
					"lift_target_m": lift_target_m,
					"gate_target_open": gate_target_open,
				}
			elif (not mc._park_tof_confirmed) and eff_f_creep > 1.55 and eff_f_creep <= 18.0:
				var lat_err := clampf(g_cmd_creep.y - pose_in.y, -2.0, 2.0)
				var target_yaw := SensorSuite.wrap_angle(PI - clampf(lat_err * 0.22, -0.30, 0.30))
				var pi_err := SensorSuite.wrap_angle(target_yaw - pose_in.z)
				return {
					"v_cmd": 0.24,
					"w_cmd": clampf(1.35 * pi_err, -0.45, 0.45),
					"lift_target_m": lift_target_m,
					"gate_target_open": gate_target_open,
				}

	if mc.pit_align_entry and mc.physical_exchange and mc._phase == "EXIT_PIT" and not mc._route_done and not mc._exit_pit_cleared_rails:
		var need_box1_lift := (mc._resolved_box == 1) and (pose_in.y < 8.55) and (pose_in.x < 20.5)
		if (pose_in.x >= 15.0 and not need_box1_lift) or cos(pose_in.z) >= -0.5:
			mc._exit_pit_cleared_rails = true
		else:
			var target_rev_yaw := (-PI + deg_to_rad(18.0)) if (need_box1_lift and pose_in.x >= 14.0) else PI
			var rev_err := SensorSuite.wrap_angle(target_rev_yaw - pose_in.z)
			return {
				"v_cmd": -0.35,
				"w_cmd": clampf(1.5 * rev_err, -0.45, 0.45),
				"lift_target_m": lift_target_m,
				"gate_target_open": gate_target_open,
			}

	if mc._is_rl_mode(mc.controller_mode):
		var obs_state := state
		if mc._is_zero_oracle_active():
			obs_state = state.duplicate()
			obs_state["use_ekf_obs"] = true
			obs_state["pose_in"] = pose_in
			obs_state["v_in_s"] = mc._sensed_v_in_s
			obs_state["w_rad_s"] = mc._sensed_w_rad_s
		var obs := mc.build_observation(obs_state)
		mc._last_obs_vec = obs
		var eval_res := mc._rl_policy.evaluate_mode(mc.controller_mode, obs)
		return {
			"v_cmd": float(eval_res["v_cmd"]),
			"w_cmd": float(eval_res["w_cmd"]),
			"lift_target_m": lift_target_m,
			"gate_target_open": gate_target_open,
		}

	if mc._route_name.is_empty() or mc._route_done or not mc._routes.has(mc._route_name):
		return {
			"v_cmd": 0.0,
			"w_cmd": 0.0,
			"lift_target_m": lift_target_m,
			"gate_target_open": gate_target_open,
		}

	var r: MissionController.RoutePath = mc._routes[mc._route_name]
	if r.pts.is_empty():
		return {
			"v_cmd": 0.0,
			"w_cmd": 0.0,
			"lift_target_m": lift_target_m,
			"gate_target_open": gate_target_open,
		}

	var lookahead_in := (5.0 if (mc._phase == "LAP") else 4.2) if mc.pico2_firmware_loop_enabled else 4.0
	var target_info := mc._target_for_pose(pose_in, lookahead_in)
	var tp: Vector2 = target_info["point"]
	var remaining := maxf(
		float(target_info["remaining"]),
		Vector2(pose_in.x, pose_in.y).distance_to(r.pts[r.pts.size() - 1])
	)
	var alpha := SensorSuite.wrap_angle(atan2(tp.y - pose_in.y, tp.x - pose_in.x) - pose_in.z)
	var v := mc._cruise_in_s * mc._speed_scale
	if mc.pico2_firmware_loop_enabled:
		# DriveShaper already caps wheel speed at 0.8 * no-load (~19.8 in/s) and ramps accel/decel smoothly,
		# so open straights can request full straight speed while corners brake cleanly within 1.0 m/s^2.
		v = maxf(v, mc._v_max_in_s * mc._speed_scale)
	var decel_eff := minf(mc._a_max_in_s2, 42.0) if mc.pico2_firmware_loop_enabled else mc._a_max_in_s2
	v = minf(v, sqrt(2.0 * decel_eff * 0.5 * maxf(0.0, remaining)) + 0.5)

	var s0 := r.s[clampi(mc._route_index, 0, r.s.size() - 1)]
	var a0 := r.at(s0)
	var a1 := r.at(s0 + 2.5)
	var a2 := r.at(s0 + 5.0)
	var turn := absf(SensorSuite.wrap_angle(atan2(a2.y - a1.y, a2.x - a1.x) - atan2(a1.y - a0.y, a1.x - a0.x)))
	if mc.pico2_firmware_loop_enabled:
		# Shaper-aware lookahead corner braking (6.5-9.0 in) matching DriveShaper's 1.0 m/s^2 brake & 4.5 rad/s^2 yaw limits
		var a3 := r.at(s0 + 6.5)
		var a4 := r.at(s0 + 9.0)
		var turn_mid := absf(SensorSuite.wrap_angle(atan2(a3.y - a2.y, a3.x - a2.x) - atan2(a2.y - a1.y, a2.x - a1.x)))
		var turn_far := absf(SensorSuite.wrap_angle(atan2(a4.y - a3.y, a4.x - a3.x) - atan2(a3.y - a2.y, a3.x - a2.x)))
		var turn_span := absf(SensorSuite.wrap_angle(atan2(a4.y - a3.y, a4.x - a3.x) - atan2(a1.y - a0.y, a1.x - a0.x)))
		var max_turn := maxf(turn, maxf(turn_mid, turn_far))
		if mc._phase in ["EXIT_PIT", "TO_PIT", "PARK"] and pose_in.x >= 20.0 and pose_in.x < 37.5 and pose_in.y >= 24.0:
			v = minf(v, 0.65 * mc._cruise_in_s)
		if max_turn > 0.36 or turn_span > 0.85 or absf(alpha) > deg_to_rad(28.0):
			v = minf(v, 0.56 * mc._cruise_in_s)
		elif max_turn > 0.20 or turn_span > 0.45 or absf(alpha) > deg_to_rad(16.0):
			v = minf(v, 0.78 * mc._cruise_in_s)
	else:
		if turn > 0.45 or absf(alpha) > deg_to_rad(30.0):
			v = minf(v, 0.4 * mc._cruise_in_s)
		elif mc.contact_aware_lanes and mc._phase == "LAP" and (turn > 0.20 or absf(alpha) > deg_to_rad(15.0)):
			v = minf(v, 0.65 * mc._cruise_in_s)
	var eff_cmd_cd := mc._sensed_contact_cooldown_s if mc._is_zero_oracle_active() else mc._contact_cooldown_s
	if eff_cmd_cd > 0.0:
		v *= 0.5
	if absf(alpha) > deg_to_rad(60.0):
		var w_hard := clampf(1.3 * alpha, -0.75, 0.75) if mc.pico2_firmware_loop_enabled else (1.0 if alpha >= 0.0 else -1.0)
		return {
			"v_cmd": 0.0,
			"w_cmd": w_hard,
			"lift_target_m": lift_target_m,
			"gate_target_open": gate_target_open,
		}
	var w := 2.0 * v * sin(alpha) / lookahead_in
	return {
		"v_cmd": maxf(MissionController.MIN_DRIVE_CMD, clampf(v / maxf(1e-6, mc._v_max_in_s), -1.0, 1.0)),
		"w_cmd": clampf(w / maxf(1e-6, mc._w_max_rad_s), -1.0, 1.0),
		"lift_target_m": lift_target_m,
		"gate_target_open": gate_target_open,
	}


static func update_stall_watchdog(
	mc: MissionController,
	state: Dictionary,
	pose_in: Vector3,
	cmd: Dictionary,
	dt: float
) -> void:
	var zero_oracle := mc._is_zero_oracle_active()
	var using_external_pose := state.has("pose_in") and (state["pose_in"] is Vector3)
	var nav_pose := mc._ekf.get_pose_in() if zero_oracle else pose_in
	var target_pt: Vector2 = mc._target_for_pose(nav_pose, 4.0)["point"]
	var active_obs: Array = mc._vmap.vehicles() if zero_oracle else (state.get("plush_obstacles_live", mc._sim_plush_live) as Array)
	var has_live := true if zero_oracle else (state.has("plush_obstacles_live") if using_external_pose else not mc._sim_plush_live.is_empty())
	var ctx := {
		"pose_in": nav_pose,
		"odometry_pose_in": nav_pose,
		"phase": mc._phase,
		"t_s": mc._t,
		"has_live_obs": has_live,
		"active_obstacles": active_obs,
		"encoder_delta": state.get("encoder_delta", mc._last_encoder_delta_step),
		"tilt_deg": float(state.get("tilt_deg", 0.0)),
		"oracle_free": zero_oracle,
		"target_pt": target_pt,
		"pit_align_entry": mc.pit_align_entry,
		"enforced_lanes": (mc._world != null and mc._world.lane_rule == "enforced"),
	}
	if mc.pit_align_entry and (mc._phase in ["TO_PIT", "PARK"]):
		var cg := mc._pit_corner_and_goal()
		ctx["pit_corner_pt"] = cg[0] as Vector2
	var res := mc._watchdog.update_stall_watchdog(ctx, cmd, dt)
	var use_region_rp := (mc._world == null or mc._world.lane_rule != "enforced") and mc._phase == "LAP"
	mc._route_planner.stall_spot_count = maxi(mc._watchdog.stall_spot_count, mc._watchdog.region_stall_count) if use_region_rp else mc._watchdog.stall_spot_count
	var ev_key := str(res.get("event_key", ""))
	if not ev_key.is_empty():
		mc._events[ev_key] = float(res.get("event_t", mc._t))
	if str(res.get("stop_reason", "")) == "stuck":
		mc._enter_stopped("stuck")
		return
	var new_ps := str(res.get("new_pit_stage", ""))
	if not new_ps.is_empty():
		mc._pit_stage = new_ps
	if bool(res.get("triggered_stall", false)):
		handle_stall_replan(mc, state, nav_pose, res.get("nearest_obs", {}) as Dictionary, float(res.get("nearest_dist", 14.0)))


static func handle_stall_replan(
	mc: MissionController,
	state: Dictionary,
	pose_in: Vector3,
	nearest_obs: Dictionary,
	nearest_dist: float
) -> void:
	var zero_oracle := mc._is_zero_oracle_active()
	var cov_tr := mc._ekf.get_covariance_xy_trace() if zero_oracle else 0.0
	var live_obs: Array = []
	var has_live := false
	if zero_oracle:
		live_obs = mc._vmap.vehicles()
		has_live = true
	elif state.has("plush_obstacles_live") and (state["plush_obstacles_live"] is Array):
		live_obs = state["plush_obstacles_live"] as Array
		has_live = true
	elif not mc._sim_plush_live.is_empty():
		live_obs = mc._sim_plush_live
		has_live = true

	if mc._phase == "LAP" and has_live:
		var use_region_replan := mc._world == null or mc._world.lane_rule != "enforced"
		mc._route_planner.stall_spot_count = maxi(mc._watchdog.stall_spot_count, mc._watchdog.region_stall_count) if use_region_replan else mc._watchdog.stall_spot_count
		mc._route_planner.replan_lap_after_stall(pose_in, live_obs, nearest_obs, nearest_dist, mc._vmap, cov_tr)
	elif mc._phase == "EXIT_PIT" and (mc.contact_aware_lanes or mc.pit_align_entry) and has_live:
		mc._rebuild_exit_pit_route_for_live_obstacles(pose_in, live_obs)
	elif (mc._phase in ["TO_PIT", "PARK"]) and (mc.contact_aware_lanes or mc.pit_align_entry) and has_live:
		if mc._phase == "PARK" and mc.pit_align_entry and pose_in.x >= 10.2 and pose_in.x <= 18.0 and (mc._sensed_vehicle_contact_tick or (not nearest_obs.is_empty() and nearest_dist < 8.5) or mc._watchdog.stall_spot_count >= 2):
			mc._exchange_sm.advance_park_y_alt_offset()
			mc._pit_stage = "to_corner"
			mc._route_done = false
		mc._rebuild_to_pit_route_for_live_obstacles(mc._phase, pose_in, live_obs)


static func exchange_subphase_command(mc: MissionController, state: Dictionary, pose_in: Vector3) -> Dictionary:
	var zero_oracle := mc._is_zero_oracle_active()
	var sensed_p := mc._ekf.get_pose_in() if zero_oracle else pose_in
	var has_ext_tire := state.has("blue_tire_in_intake")
	var ps_read := mc._last_pocket_sensor_read if not mc._last_pocket_sensor_read.is_empty() else mc._sample_pocket_sensor(state)
	return mc._exchange_sm.exchange_subphase_command({
		"state": state,
		"pose_in": sensed_p,
		"sensed_pose_in": sensed_p,
		"true_pose_in": mc._sim_pose_in,
		"cam_read": mc._last_cam_read,
		"tine_touch": bool(state.get("tine_touch", state.get("blue_tire_in_intake", mc._sim_blue_tire_in_intake))),
		"gate_touch": bool(state.get("gate_touch", mc._sim_gate_open <= 0.15 and mc._sim_blue_tire_in_intake)),
		"has_pocket_sensor": bool(ps_read.get("enabled", false)),
		"pocket_sensor_detected": bool(ps_read.get("detected", false)),
		"pocket_sensor_range_mm": float(ps_read.get("range_mm", -1.0)),
		"pocket_sensor_seated": bool(ps_read.get("seated", false)),
		"live_physics": has_ext_tire,
		"oracle_free": zero_oracle,
		"resolved_box": mc._resolved_box,
	})
