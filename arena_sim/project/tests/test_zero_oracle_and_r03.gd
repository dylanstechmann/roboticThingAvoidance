extends RefCounted


func run(t: TestHarness) -> void:
	_test_zero_oracle_exchange_sm(t)
	_test_zero_oracle_watchdog(t)
	_test_cov_inflated_route_planner_and_zero_oracle_replan(t)
	_test_qual_card_gm1_4_7_1_and_r03_switch_hold(t)
	_test_rl_ekf_tof_zero_oracle_poison_invariance(t)
	_test_wave3_blue_tire_cam_and_partial_obb(t)
	_test_wave3_i2c_cone_scuff_debounce_and_sensed_rl_watchdog(t)
	_test_wave3_enforced_lanes_qa08_and_share_url_parity(t)
	_test_wave1_zero_oracle_park_tof_wall_confirmation(t)
	_test_wave3_hotpath_poly_cache_and_crn_parity(t)
	_test_v12_wave0_zero_oracle_integrity_and_wrong_box_referee(t)
	_test_v12_wave2_pit_route_rebuild_qa02_park_and_mandrel(t)
	_test_v12_wave3_exchange_pit_replan_and_enforced_watchdog(t)
	_test_v12_wave5_share_url_aliases_and_bare_mandrel_profile(t)
	await _test_v12_layout_preservation_url_aliases(t)
	_test_v13_referee_phantom_blue_pickup_guard(t)
	_test_v13_park_86pct_abandoned_tire_fallback(t)
	_test_v13_pocket_sensor_and_compact_scaling(t)
	_test_v13_track1e_pit_transfer_watchdog_and_park_alt(t)


func _test_zero_oracle_exchange_sm(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	t.assert_not_null(catalog, "catalog loads for zero-oracle exchange test")
	if catalog == null:
		return
	var world := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100, "single_plush")
	var cfg := RobotConfig.default_config(catalog)
	t.assert_not_null(world, "world builds for exchange test")
	t.assert_not_null(cfg, "cfg builds for exchange test")
	if world == null or cfg == null:
		return

	# Nominal CAD target for Box 2 (x0=1, y0=18, y1=30 -> center_y=24, target=(5.5, 22.0))
	var sm_clean := MissionExchangeSm.new()
	sm_clean.configure(world, cfg, {
		"physical_exchange": true,
		"pit_align_entry": true,
		"attempt_exchange": true,
		"resolved_box": 2,
	})
	sm_clean.reset_state(Vector2(19.479, 39.0))

	var sm_poison := MissionExchangeSm.new()
	sm_poison.configure(world, cfg, {
		"physical_exchange": true,
		"pit_align_entry": true,
		"attempt_exchange": true,
		"resolved_box": 2,
	})
	sm_poison.reset_state(Vector2(19.479, 39.0))

	for sm in [sm_clean, sm_poison]:
		sm.exchange_started_s = 10.0
		sm.exchange_attempt = 1
		sm.align_retries = 0
		sm.exchange_subphase = "stage_blue"
		sm.subphase_t = 0.0
		sm.exchange_drop_anchor_in = Vector2(11.8, 25.5)

	var sensed_pose := Vector3(18.0, 24.5, PI)
	var clean_cmd := sm_clean.exchange_subphase_command({
		"state": {},
		"sensed_pose_in": sensed_pose,
		"cam_read": {},
		"tine_touch": false,
		"gate_touch": false,
		"oracle_free": true,
		"live_physics": true,
		"resolved_box": 2,
	})
	var poison_cmd := sm_poison.exchange_subphase_command({
		"state": {
			"blue_tire_pos_in": Vector2(999.0, 999.0),
			"red_tire_pos_in": Vector2(888.0, -500.0),
			"blue_tire_in_intake": true,
			"red_tire_carried": true,
			"blue_tire_carried": true,
		},
		"sensed_pose_in": sensed_pose,
		"true_pose_in": Vector3(85.0, 42.0, 0.5),
		"pose_in": sensed_pose,
		"cam_read": {},
		"tine_touch": false,
		"gate_touch": false,
		"oracle_free": true,
		"live_physics": true,
		"resolved_box": 2,
	})
	t.assert_near(float(clean_cmd["v_cmd"]), float(poison_cmd["v_cmd"]), 1e-6, "oracle_free stage_blue v_cmd invariant to poisoned oracle coords")
	t.assert_near(float(clean_cmd["w_cmd"]), float(poison_cmd["w_cmd"]), 1e-6, "oracle_free stage_blue w_cmd invariant to poisoned oracle coords")
	t.assert_eq(sm_clean.oracle_reads_count, 0, "clean oracle_free command has 0 oracle reads")
	t.assert_eq(sm_poison.oracle_reads_count, 0, "poisoned oracle_free command has 0 oracle reads")

	# Subphase progression in oracle_free using ONLY sensed_pose_in, cam_read, tine_touch, gate_touch
	var sm_flow := MissionExchangeSm.new()
	sm_flow.configure(world, cfg, {
		"physical_exchange": true,
		"pit_align_entry": true,
		"attempt_exchange": true,
		"resolved_box": 2,
	})
	sm_flow.reset_state(Vector2(19.479, 39.0))
	sm_flow.exchange_started_s = 10.0
	sm_flow.exchange_attempt = 1
	sm_flow.exchange_subphase = "lower_lift"

	var base_poison := {
		"blue_tire_pos_in": Vector2(999.0, 999.0),
		"red_tire_pos_in": Vector2(-999.0, 999.0),
		"blue_tire_in_intake": false,
		"blue_tire_carried": false,
		"red_tire_carried": true,
	}
	sm_flow.step_exchange_machine({
		"state": base_poison,
		"sensed_pose_in": Vector3(11.8, 25.5, PI),
		"true_pose_in": Vector3(70.0, 10.0, 0.0),
		"lift_m": 0.004,
		"gate_open": 0.0,
		"t_s": 10.2,
		"sim_v_in_s": 0.0,
		"phase": "EXCHANGE",
		"tine_touch": false,
		"gate_touch": false,
		"oracle_free": true,
		"live_physics": true,
	}, 0.05)
	t.assert_eq(sm_flow.exchange_subphase, "open_gate", "lower_lift transitions to open_gate via lift_m")

	sm_flow.step_exchange_machine({
		"state": base_poison,
		"sensed_pose_in": Vector3(11.8, 25.5, PI),
		"lift_m": 0.0,
		"gate_open": 0.95,
		"t_s": 10.4,
		"sim_v_in_s": 0.0,
		"phase": "EXCHANGE",
		"tine_touch": true,
		"gate_touch": false,
		"oracle_free": true,
		"live_physics": true,
	}, 0.05)
	t.assert_eq(sm_flow.exchange_subphase, "back_off_red", "open_gate transitions to back_off_red via gate_open")

	sm_flow.step_exchange_machine({
		"state": base_poison,
		"sensed_pose_in": Vector3(15.6, 25.5, PI),
		"lift_m": 0.0,
		"gate_open": 1.0,
		"t_s": 10.8,
		"sim_v_in_s": -4.0,
		"phase": "EXCHANGE",
		"tine_touch": false,
		"gate_touch": false,
		"oracle_free": true,
		"live_physics": true,
	}, 0.05)
	t.assert_eq(sm_flow.exchange_subphase, "stage_blue", "back_off_red transitions to stage_blue when tine_touch clears and backed off")

	sm_flow.step_exchange_machine({
		"state": base_poison,
		"sensed_pose_in": Vector3(15.2, 22.0, PI),
		"lift_m": 0.004,
		"gate_open": 1.0,
		"t_s": 11.5,
		"sim_v_in_s": 0.0,
		"phase": "EXCHANGE",
		"tine_touch": false,
		"gate_touch": false,
		"oracle_free": true,
		"live_physics": true,
	}, 0.05)
	t.assert_eq(sm_flow.exchange_subphase, "align_blue", "stage_blue transitions to align_blue using sensed_pose_in and CAD target")

	# If gate_touch is active (gate pinch), align_blue holds rather than closing gate early
	sm_flow.step_exchange_machine({
		"state": base_poison,
		"sensed_pose_in": Vector3(8.5, 22.0, PI),
		"lift_m": 0.004,
		"gate_open": 1.0,
		"t_s": 11.7,
		"sim_v_in_s": 2.0,
		"phase": "EXCHANGE",
		"tine_touch": true,
		"gate_touch": true,
		"oracle_free": true,
		"live_physics": true,
	}, 0.05)
	t.assert_eq(sm_flow.exchange_subphase, "align_blue", "align_blue holds when gate_touch indicates front gate pinch")

	# Once tine_touch=true and gate_touch=false at pocket seating pose, closes gate cleanly
	sm_flow.step_exchange_machine({
		"state": base_poison,
		"sensed_pose_in": Vector3(8.5, 22.0, PI),
		"lift_m": 0.004,
		"gate_open": 1.0,
		"t_s": 11.8,
		"sim_v_in_s": 0.2,
		"phase": "EXCHANGE",
		"tine_touch": true,
		"gate_touch": false,
		"oracle_free": true,
		"live_physics": true,
	}, 0.05)
	t.assert_eq(sm_flow.exchange_subphase, "close_gate", "align_blue transitions to close_gate on tine_touch without gate_touch")

	sm_flow.step_exchange_machine({
		"state": base_poison,
		"sensed_pose_in": Vector3(8.5, 22.0, PI),
		"lift_m": 0.004,
		"gate_open": 0.05,
		"t_s": 12.1,
		"sim_v_in_s": 0.0,
		"phase": "EXCHANGE",
		"tine_touch": true,
		"gate_touch": false,
		"oracle_free": true,
		"live_physics": true,
	}, 0.05)
	t.assert_eq(sm_flow.exchange_subphase, "lift_blue", "close_gate transitions to lift_blue")

	var done_res := sm_flow.step_exchange_machine({
		"state": base_poison,
		"sensed_pose_in": Vector3(8.5, 22.0, PI),
		"lift_m": 0.042,
		"gate_open": 0.0,
		"t_s": 12.6,
		"sim_v_in_s": 0.0,
		"phase": "EXCHANGE",
		"tine_touch": true,
		"gate_touch": false,
		"oracle_free": true,
		"live_physics": true,
	}, 0.05)
	t.assert_eq(sm_flow.exchange_subphase, "complete", "lift_blue completes via tine_touch even when oracle blue_tire_carried=false")
	t.assert_eq(str(done_res.get("next_phase", "")), "EXIT_PIT", "completed exchange transitions to EXIT_PIT")
	t.assert_eq(sm_flow.oracle_reads_count, 0, "entire oracle_free exchange sequence logs 0 oracle reads")

	# Referee scoring remains separate from controller oracle reads
	var ref_events := {}
	sm_flow.update_physical_tires({
		"red_tire_carried": false,
		"red_tire_pos_in": Vector2(7.0, 24.0),
		"blue_tire_carried": true,
		"blue_tire_source_box": 2,
	}, Vector3(8.5, 22.0, PI), 2, 12.7, ref_events)
	t.assert_eq(sm_flow.red_drop_location, "assigned_box", "referee scoring still credits assigned red drop")
	t.assert_eq(sm_flow.blue_source_location, "assigned_box", "referee scoring still credits assigned blue pickup")
	t.assert_eq(sm_flow.oracle_reads_count, 0, "referee scoring does not increment controller oracle_reads_count")
	t.assert_gt(sm_flow.referee_reads_count, 0, "referee scoring tracks referee_reads_count separately")


func _test_zero_oracle_watchdog(t: TestHarness) -> void:
	var wd := MissionWatchdog.new()
	wd.reset(Vector3(60.0, 16.0, 0.0), 0.0)

	# Poison plush_obstacles_live on left (y=20) vs sensed active_obstacles on right (y=12)
	var res_none := wd.update_stall_watchdog({
		"odometry_pose_in": Vector3(60.0, 16.0, 0.0),
		"pose_in": Vector3(90.0, 40.0, 1.5),
		"phase": "LAP",
		"t_s": 2.0,
		"has_live_obs": true,
		"active_obstacles": [{"id": "vmap_0", "cx_in": 64.0, "cy_in": 12.0}],
		"plush_obstacles_live": [{"id": "oracle_0", "cx_in": 64.0, "cy_in": 21.0}],
		"encoder_delta": Vector2(18.0, 18.0),
		"tilt_deg": 2.5,
		"target_pt": Vector2(70.0, 16.0),
		"oracle_free": true,
	}, {"v_cmd": 0.5, "w_cmd": 0.0}, 0.05)

	t.assert_true(bool(res_none.get("triggered_stall", false)), "watchdog triggers stall after STALL_WINDOW_S with zero odometry progress")
	t.assert_eq(wd.oracle_reads_count, 0, "oracle_free watchdog logs 0 oracle reads")
	t.assert_eq(int(res_none.get("oracle_reads_count", -1)), 0, "watchdog result echoes oracle_reads_count == 0")
	var nearest_obs: Dictionary = res_none.get("nearest_obs", {}) as Dictionary
	t.assert_eq(str(nearest_obs.get("id", "")), "vmap_0", "watchdog picks sensed active_obstacles (vmap_0), ignoring poisoned plush_obstacles_live")
	# Robot faces +X (0 rad), obstacle is at y=12 (right, cross < 0), so recovery_w = -0.5 * (-1) = +0.5 (turn away left)
	var ov_cmd: Dictionary = res_none.get("override_cmd", {}) as Dictionary
	t.assert_gt(float(ov_cmd.get("w_cmd", 0.0)), 0.0, "watchdog steers away from sensed obstacle at y=12 (+w)")
	t.assert_false(bool(res_none.get("tipped_warning", true)), "2.5 deg tilt does not trigger tipped_warning")
	t.assert_near((res_none.get("encoder_delta", Vector2.ZERO) as Vector2).x, 18.0, 1e-4, "watchdog records encoder_delta")


class _RouteStub extends RefCounted:
	var pts: PackedVector2Array = PackedVector2Array()
	var s: PackedFloat64Array = PackedFloat64Array()
	var length: float = 0.0

	func _init(p_pts: PackedVector2Array = PackedVector2Array()) -> void:
		pts = p_pts
		if pts.is_empty():
			return
		s.append(0.0)
		for i in range(1, pts.size()):
			s.append(s[i - 1] + pts[i - 1].distance_to(pts[i]))
		length = s[s.size() - 1]

	func nearest(x: float, y: float, start_idx: int, window: int = 60) -> int:
		if pts.is_empty():
			return 0
		var best := clampi(start_idx, 0, pts.size() - 1)
		var best_d := INF
		var end_idx := mini(pts.size(), best + window)
		for i in range(best, end_idx):
			var dx := pts[i].x - x
			var dy := pts[i].y - y
			var d := dx * dx + dy * dy
			if d < best_d:
				best_d = d
				best = i
		return best

	func at(dist: float) -> Vector2:
		if pts.is_empty():
			return Vector2.ZERO
		if dist <= 0.0:
			return pts[0]
		if dist >= length:
			return pts[pts.size() - 1]
		return pts[0].lerp(pts[pts.size() - 1], clampf(dist / maxf(1e-9, length), 0.0, 1.0))


func _test_cov_inflated_route_planner_and_zero_oracle_replan(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	t.assert_not_null(catalog, "catalog loads for route planner test")
	if catalog == null:
		return
	var world := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100, "single_plush")
	var cfg := RobotConfig.default_config(catalog)
	if world == null or cfg == null:
		return
	var layout := ArenaLayoutModel.from_world(world)

	var rp := MissionRoutePlanner.new()
	rp.set_callbacks(
		func(pts: PackedVector2Array) -> _RouteStub: return _RouteStub.new(pts),
		func(phase_name: String) -> Array:
			var sm := MissionExchangeSm.new()
			sm.configure(world, cfg, {"resolved_box": 1, "pit_align_entry": true})
			return sm.pit_corner_and_goal(phase_name)
	)
	rp.configure(world, cfg, layout, {
		"controller_mode": "sensed_recovery",
		"contact_aware_lanes": true,
		"pit_align_entry": true,
		"resolved_box": 1,
	})
	rp.reset_state()

	var obs := [{
		"id": "vmap_0",
		"side": "low",
		"cx_in": 62.0,
		"cy_in": 15.0,
		"yaw_rad": 0.0,
		"length_in": 5.0,
		"width_in": 4.2,
	}]

	# 1. Zero trace gives zero covariance inflation
	rp.rebuild_lap_route(obs, 0.0)
	t.assert_near(rp.last_cov_inflate_in, 0.0, 1e-6, "zero cov trace gives zero clearance inflation")
	var spans_zero := rp.build_spans("low", obs, 44.0, 80.0, 10.0, 0.0)

	# 2. Large cov trace (4.0 -> sqrt=2.0 in) inflates corridor clearance
	rp.rebuild_lap_route(obs, 4.0)
	t.assert_near(rp.last_cov_inflate_in, 2.0, 1e-6, "cov trace 4.0 gives 2.0 in clearance inflation")
	var spans_inf := rp.build_spans("low", obs, 44.0, 80.0, 10.0, 2.0)
	t.assert_eq(spans_zero.size(), 1, "zero-cov span created")
	t.assert_eq(spans_inf.size(), 1, "inflated-cov span created")
	if spans_zero.size() == 1 and spans_inf.size() == 1:
		# Obstacle at y=[12.9, 17.1]: zero-cov passes around y~7.4; inflated cov forces tighter wall/obstacle centering or wider margin
		t.assert_lt(float(spans_inf[0]["x_near"]), float(spans_zero[0]["x_near"]) - 1.5, "cov inflation widens x_near lead-in ahead of obstacle")

	# 3. compute_cw_merge_y inflates detection radius around y=31.5
	var edge_high_obs := [{
		"id": "vmap_edge",
		"side": "high",
		"cx_in": 49.0,
		"cy_in": 39.5,
		"yaw_rad": 0.0,
		"length_in": 4.0,
		"width_in": 4.0,
	}]
	# With zero cov, ox0=47.0 <= 47.5, oy0=37.5 > 31.5 + 5.0 + 0.75 = 37.25 -> unblocked (31.5)
	var merge_zero := rp.compute_cw_merge_y(edge_high_obs, 0.0)
	t.assert_near(merge_zero, 31.5, 1e-4, "CW merge stays 31.5 when obstacle clears uninflated margin")
	# With cov_trace=1.0 (inflate=1.0), oy0_inf=36.5 <= 37.25 -> merge shifts onto LAP high lane!
	var merge_inf := rp.compute_cw_merge_y(edge_high_obs, 1.0)
	t.assert_ne(merge_inf, 31.5, "CW merge detects near-lane obstacle under cov inflation")

	# 3b. rebuild_exit_pit_route and rebuild_to_pit_route inflate clearance margins via ekf_cov_xy_trace
	var gate_near_obs := [{
		"id": "vmap_gate",
		"cx_in": 26.0,
		"cy_in": 24.0,
		"yaw_rad": 0.0,
		"length_in": 4.0,
		"width_in": 4.0,
	}]
	# Distance from GATE(36.5, 24.0) to x1=28.0 is 8.5 in. With robot_w=10 -> threshold=5.25 in.
	# With cov_trace=0.0, gate is clear (end x=36.5). With cov_trace=12.25 (inflate=2.5), threshold=7.75 -> still clear,
	# test closer blocker at cx=30.0 (x1=32.0, dist=4.5 < 5.25): cov=0 shifts to 32.0+5.35=37.35, cov=1.0 shifts further east!
	var gate_close_obs := [{
		"id": "vmap_gate_close",
		"cx_in": 30.0,
		"cy_in": 24.0,
		"yaw_rad": 0.0,
		"length_in": 4.0,
		"width_in": 4.0,
	}]
	rp.rebuild_exit_pit_route(Vector3(16.6, 9.0, 0.0), gate_close_obs, 0.0)
	var exit_r0: _RouteStub = rp.routes["EXIT_PIT"] as _RouteStub
	var exit_gx0 := exit_r0.pts[exit_r0.pts.size() - 1].x
	rp.rebuild_exit_pit_route(Vector3(16.6, 9.0, 0.0), gate_close_obs, 1.0)
	var exit_r1: _RouteStub = rp.routes["EXIT_PIT"] as _RouteStub
	var exit_gx1 := exit_r1.pts[exit_r1.pts.size() - 1].x
	t.assert_gt(exit_gx1, exit_gx0 + 0.5, "cov inflation pushes EXIT_PIT exit_gate further east clear of blocker")

	var pit_lane_obs := [{
		"id": "vmap_pit",
		"cx_in": 12.0,
		"cy_in": 15.0,
		"yaw_rad": 0.0,
		"length_in": 3.0,
		"width_in": 3.0,
	}]
	rp.rebuild_to_pit_route("TO_PIT", Vector3(16.6, 30.0, -PI * 0.5), pit_lane_obs, 0.0)
	var pit_r0: _RouteStub = rp.routes["TO_PIT"] as _RouteStub
	var max_px0 := 0.0
	for pt in pit_r0.pts:
		max_px0 = maxf(max_px0, pt.x)
	rp.rebuild_to_pit_route("TO_PIT", Vector3(16.6, 30.0, -PI * 0.5), pit_lane_obs, 1.0)
	var pit_r1: _RouteStub = rp.routes["TO_PIT"] as _RouteStub
	var max_px1 := 0.0
	for pt in pit_r1.pts:
		max_px1 = maxf(max_px1, pt.x)
	t.assert_gt(max_px1, max_px0 + 0.5, "cov inflation widens TO_PIT pit-lane bypass shift_x")

	# 4. replan_lap_after_stall in sensed_recovery NEVER prunes vmap.clusters against live_obs
	var vmap := SensorSuite.VehicleMap.new(2, 4.5, 5.0, 4.2, SensorSuite.CENTRE_Y_IN, true)
	vmap.add([
		{"is_vehicle": true, "dropped": false, "origin_world_in": Vector2(45.0, 15.0), "world_xy": Vector2(59.5, 14.5)},
		{"is_vehicle": true, "dropped": false, "origin_world_in": Vector2(45.0, 15.0), "world_xy": Vector2(59.5, 15.5)},
	], Vector3(45.0, 15.0, 0.0))
	t.assert_eq(vmap.clusters.size(), 1, "vmap starts with 1 sensed cluster")
	rp.oracle_reads_count = 0
	rp.replan_lap_after_stall(Vector3(50.0, 15.0, 0.0), [], {}, INF, vmap, 0.25)
	t.assert_eq(vmap.clusters.size(), 1, "sensed_recovery replan_lap_after_stall preserves vmap.clusters even when live_obs is empty")
	t.assert_eq(rp.oracle_reads_count, 0, "sensed_recovery replan_lap_after_stall logs 0 oracle reads")


func _test_qual_card_gm1_4_7_1_and_r03_switch_hold(t: TestHarness) -> void:
	var tlog := MissionTelemetryLog.new()

	# 1. GM1 V3 4.7.1 3-Match Qualification Card tiebreakers (best, 2nd, 3rd)
	var card_a := tlog.compute_qual_card_summary([
		{"total_pts": 250},
		{"total_pts": 310},
		{"total_pts": 280},
	])
	var card_b := MissionTelemetryLog.build_qual_card_summary([
		{"total_pts": 310},
		{"total_pts": 220},
		{"total_pts": 280},
	])
	var card_c := MissionTelemetryLog.build_qual_card_summary([
		{"total_pts": 100},
		{"total_pts": 310},
		{"total_pts": 290},
	])
	t.assert_eq(int(card_a["best_score"]), 310, "card A best_score = 310")
	t.assert_eq(int(card_a["second_score"]), 280, "card A second_score = 280")
	t.assert_eq(int(card_a["third_score"]), 250, "card A third_score = 250")
	t.assert_eq(str(card_a.get("rule_ref", "")), "GM1-V3-4.7.1", "qual card reports GM1-V3-4.7.1")

	card_a["team_id"] = "TeamA"
	card_b["team_id"] = "TeamB"
	card_c["team_id"] = "TeamC"
	var ranked := MissionTelemetryLog.rank_qual_cards([card_b, card_a, card_c])
	t.assert_eq(str(ranked[0]["team_id"]), "TeamC", "2nd-highest tiebreaker (290 > 280) ranks TeamC 1st")
	t.assert_eq(str(ranked[1]["team_id"]), "TeamA", "3rd-highest tiebreaker (250 > 220) ranks TeamA ahead of TeamB")
	t.assert_eq(str(ranked[2]["team_id"]), "TeamB", "TeamB ranks 3rd on 3rd-highest tiebreaker")

	# 2. Consecutive 3-match sets + G05 Yellow Card & C03 2-Yellow -> Red Card escalation
	var six_matches := tlog.compute_qual_card_summary([
		{"total_pts": 260, "early_start": true},   # G05 Yellow Card #1 in set 0
		{"total_pts": 340, "line_violations": 2}, # C03 Yellow Card #2 in set 0 -> Red Card escalation -> eff score 0!
		{"total_pts": 210},
		{"total_pts": 300},
		{"total_pts": 295},
		{"total_pts": 290},
	])
	t.assert_eq(int(six_matches["match_count"]), 6, "6 matches tracked")
	t.assert_eq(int(six_matches.get("set_count", 0)), 2, "6 matches split into 2 consecutive 3-match sets")
	t.assert_eq(int(six_matches["g05_yellow_cards"]), 1, "G05 early_start tracked as Yellow Card")
	t.assert_eq(int(six_matches["c03_red_cards"]), 1, "2nd Yellow Card in set 0 escalates to C03 Red Card")
	t.assert_eq(int(six_matches["best_score"]), 300, "set 1 (best=300, 2nd=295) outranks set 0 after Red Card zeroed 340-pt match")

	# Zero-oracle audit helper verification
	var audit_ok := MissionTelemetryLog.build_zero_oracle_audit("sensed_recovery", null, null, null)
	t.assert_true(bool(audit_ok.get("active", false)), "zero_oracle_audit active in sensed_recovery")
	t.assert_true(bool(audit_ok.get("controller_oracle_free", false)), "zero_oracle_audit controller_oracle_free true with 0 reads")

	# 3. R03 5.0 s SWITCH_HOLD start trigger in MissionController
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return
	var world := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100, "single_plush")
	var cfg := RobotConfig.default_config(catalog)
	if world == null or cfg == null:
		return
	var layout := ArenaLayoutModel.from_world(world)
	var mc := MissionController.new()
	mc.reset(world, cfg, layout, {"controller_mode": "sensed_recovery", "catalog": catalog})
	t.assert_eq(mc._phase, "WAIT_START", "starts in WAIT_START")
	var out_sw := mc.step({"start_switch": true, "sim_time_s": 1.0}, 0.05)
	t.assert_eq(str(out_sw.get("phase", "")), "SWITCH_HOLD", "R03 start_switch enters SWITCH_HOLD")
	t.assert_near(float(out_sw.get("v_cmd", 9.0)), 0.0, 1e-6, "SWITCH_HOLD holds robot stationary (v_cmd=0)")
	var out_49 := mc.step({"sim_time_s": 5.9}, 0.05)
	t.assert_eq(str(out_49.get("phase", "")), "SWITCH_HOLD", "4.9 s (< 5.0 s) remains in SWITCH_HOLD")
	var out_50 := mc.step({"sim_time_s": 6.05}, 0.05)
	t.assert_eq(str(out_50.get("phase", "")), "ENTER", "5.05 s (>= 5.0 s) releases into ENTER")
	var mc_audit: Dictionary = out_50.get("zero_oracle_audit", {}) as Dictionary
	t.assert_true(bool(mc_audit.get("active", false)), "MissionController zero_oracle_audit active in sensed_recovery")
	t.assert_true(bool(mc_audit.get("controller_oracle_free", false)), "MissionController zero_oracle_audit controller_oracle_free true")
	t.assert_eq(int(mc_audit.get("oracle_reads_count", -1)), 0, "MissionController zero_oracle_audit oracle_reads_count == 0")

	# 4. QA08 start_trigger_mode: flag_lower & switch_hold_5s
	var mc_fl := MissionController.new()
	mc_fl.reset(world, cfg, layout, {"controller_mode": "sensed_recovery", "start_trigger_mode": "flag_lower", "catalog": catalog})
	t.assert_eq(mc_fl.start_trigger_mode, "flag_lower", "start_trigger_mode sets to flag_lower")
	for _i in range(12):
		mc_fl.step({"flag_up": true}, 0.05)
	t.assert_eq(mc_fl._phase, "WAIT_START", "flag_lower arms while flag is up and stays in WAIT_START")
	for _j in range(4):
		mc_fl.step({"flag_up": false}, 0.05)
	t.assert_eq(mc_fl._phase, "ENTER", "flag_lower triggers ENTER when flag lowers after arming")

	var mc_sw5 := MissionController.new()
	mc_sw5.reset(world, cfg, layout, {"controller_mode": "sensed_recovery", "start_trigger_mode": "switch_hold_5s", "catalog": catalog})
	var sw5_1 := mc_sw5.step({"sim_time_s": 1.0}, 0.05)
	t.assert_eq(str(sw5_1.get("phase", "")), "SWITCH_HOLD", "switch_hold_5s enters SWITCH_HOLD on start")
	var sw5_end := mc_sw5.step({"sim_time_s": 6.1}, 0.05)
	t.assert_eq(str(sw5_end.get("phase", "")), "ENTER", "switch_hold_5s releases to ENTER after 5.0 s hold")
	t.assert_true(mc_sw5._green_start, "switch_hold_5s awards green_start on release")


func _test_rl_ekf_tof_zero_oracle_poison_invariance(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	t.assert_not_null(catalog, "catalog loads for RL+EKF/ToF oracle-poison regression")
	if catalog == null:
		return
	var world := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100, "single_plush")
	var cfg := RobotConfig.default_config(catalog)
	t.assert_not_null(world, "world builds for RL+EKF/ToF oracle-poison regression")
	t.assert_not_null(cfg, "cfg builds for RL+EKF/ToF oracle-poison regression")
	if world == null or cfg == null:
		return

	var base_layout := ArenaLayoutModel.from_world(world)
	var alt_layout := ArenaLayoutModel.from_world(world)
	alt_layout.add_item({
		"id": "unseen_oracle_blocker",
		"kind": "plush_guide",
		"cx_in": 56.0,
		"cy_in": 16.5,
		"yaw_rad": 0.0,
	})

	var rl_base := MissionController.new()
	rl_base.reset(world, cfg, base_layout, {
		"catalog": catalog,
		"controller_mode": "rl_v3_primary_policy",
		"sensed_rl_enabled": true,
		"contact_aware_lanes": true,
		"pit_align_entry": true,
	})
	var rl_alt := MissionController.new()
	rl_alt.reset(world, cfg, alt_layout, {
		"catalog": catalog,
		"controller_mode": "rl_v3_primary_policy",
		"sensed_rl_enabled": true,
		"contact_aware_lanes": true,
		"pit_align_entry": true,
	})

	# 1. MissionRoutePlanner.build_routes() must not read layout oracle obstacles in RL + EKF/ToF
	t.assert_eq(rl_base._route_planner.oracle_reads_count, 0, "RL+EKF/ToF route planner oracle_reads_count == 0 on reset")
	t.assert_eq(rl_alt._route_planner.oracle_reads_count, 0, "RL+EKF/ToF route planner oracle_reads_count == 0 with extra layout item")
	var pts_base: PackedVector2Array = (rl_base._routes["LAP"] as MissionController.RoutePath).pts
	var pts_alt: PackedVector2Array = (rl_alt._routes["LAP"] as MissionController.RoutePath).pts
	t.assert_eq(pts_base.size(), pts_alt.size(), "RL+EKF/ToF routes['LAP'] point count invariant to unseen layout obstacles")
	var max_route_diff := 0.0
	for idx_p in range(mini(pts_base.size(), pts_alt.size())):
		max_route_diff = maxf(max_route_diff, pts_base[idx_p].distance_to(pts_alt[idx_p]))
	t.assert_near(max_route_diff, 0.0, 1e-6, "RL+EKF/ToF routes['LAP'] geometry invariant to unseen layout obstacles")

	var audit_reset := rl_alt.get_zero_oracle_audit()
	t.assert_true(bool(audit_reset.get("active", false)), "RL+EKF/ToF zero_oracle_audit active")
	t.assert_true(bool(audit_reset.get("controller_oracle_free", false)), "RL+EKF/ToF zero_oracle_audit controller_oracle_free")
	t.assert_eq(int(audit_reset.get("oracle_reads_count", -1)), 0, "RL+EKF/ToF zero_oracle_audit oracle_reads_count == 0")

	# 2. Pre-ToF RL step commands must be identical regardless of unseen layout obstacles or poisoned tire coords
	var out_a := rl_base.step({
		"pose_in": Vector3(46.0, 16.5, 0.0),
		"v_in_s": 8.0,
		"w_rad_s": 0.0,
		"flag_up": true,
		"phase_override": "LAP",
		"plush_obstacles_live": base_layout.get_plush_obstacles(),
	}, 0.05)
	var out_b := rl_alt.step({
		"pose_in": Vector3(46.0, 16.5, 0.0),
		"v_in_s": 8.0,
		"w_rad_s": 0.0,
		"flag_up": true,
		"phase_override": "LAP",
		"plush_obstacles_live": base_layout.get_plush_obstacles(),
		"blue_tire_pos_in": Vector2(9999.0, -9999.0),
		"red_tire_pos_in": Vector2(-8888.0, 7777.0),
	}, 0.05)
	t.assert_near(float(out_a.get("v_cmd", 0.0)), float(out_b.get("v_cmd", 1.0)), 1e-6, "RL+EKF/ToF v_cmd invariant to unseen layout and poisoned tire coords")
	t.assert_near(float(out_a.get("w_cmd", 0.0)), float(out_b.get("w_cmd", 1.0)), 1e-6, "RL+EKF/ToF w_cmd invariant to unseen layout and poisoned tire coords")
	t.assert_eq(int((out_b.get("zero_oracle_audit", {}) as Dictionary).get("oracle_reads_count", -1)), 0, "RL+EKF/ToF step audit oracle_reads_count == 0")

	# 3. Internal-kinematics RL+EKF/ToF run with poisoned plush_obstacles_live / blue_tire_pos_in / red_tire_pos_in
	var rl_clean := MissionController.new()
	rl_clean.reset(world, cfg, base_layout, {
		"catalog": catalog,
		"controller_mode": "rl_v3_primary_policy",
		"sensed_rl_enabled": true,
		"contact_aware_lanes": true,
		"pit_align_entry": true,
	})
	var rl_poison := MissionController.new()
	rl_poison.reset(world, cfg, base_layout, {
		"catalog": catalog,
		"controller_mode": "rl_v3_primary_policy",
		"sensed_rl_enabled": true,
		"contact_aware_lanes": true,
		"pit_align_entry": true,
	})
	var max_cmd_diff := 0.0
	for i in range(200):
		var f_up := i >= 15
		var oc := rl_clean.step({"flag_up": f_up}, 0.05)
		var op := rl_poison.step({
			"flag_up": f_up,
			"blue_tire_pos_in": Vector2(9999.0, -9999.0),
			"red_tire_pos_in": Vector2(-8888.0, 7777.0),
			"plush_obstacles_live": [
				{"id": "poison_rl", "cx_in": 55.0, "cy_in": 16.5, "yaw_rad": 0.0, "length_in": 8.0, "width_in": 8.0, "side": "low"},
			],
		}, 0.05)
		max_cmd_diff = maxf(max_cmd_diff, absf(float(oc.get("v_cmd", 0.0)) - float(op.get("v_cmd", 0.0))))
		max_cmd_diff = maxf(max_cmd_diff, absf(float(oc.get("w_cmd", 0.0)) - float(op.get("w_cmd", 0.0))))
	t.assert_near(max_cmd_diff, 0.0, 1e-6, "RL+EKF/ToF multi-step commands strictly invariant under oracle poisoning")
	var final_audit := rl_poison.get_zero_oracle_audit()
	t.assert_eq(int(final_audit.get("oracle_reads_count", -1)), 0, "RL+EKF/ToF multi-step oracle_reads_count == 0")
	t.assert_true(bool(final_audit.get("controller_oracle_free", false)), "RL+EKF/ToF multi-step controller_oracle_free == true")


func _test_wave3_blue_tire_cam_and_partial_obb(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	t.assert_not_null(catalog, "catalog loads for Wave 3 blue-tire cam & OBB tests")
	if catalog == null:
		return
	var world := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100, "single_plush", {
		"g02_tolerance_in": 1.0,
	})
	var cfg := RobotConfig.default_config(catalog)
	if world == null or cfg == null:
		return

	# 1. Onboard camera blue-tire detector: clear sightline vs FOV miss vs barrier occlusion
	var pose_facing_pit := Vector3(16.0, 22.0, PI)
	var blue_pos := Vector2(6.0, 22.5)
	var cam_clear := SensorSuite.read_camera(
		pose_facing_pit,
		world.get_physical_tag_pose_in(),
		world.assigned_box,
		world.get_physical_flag_pose_in(),
		true,
		SensorSuite.CAMERA_FORWARD_IN,
		SensorSuite.CAMERA_FOV_RAD,
		SensorSuite.CAMERA_MAX_RANGE_IN,
		{
			"world": world,
			"barrier_polys": world.get_physical_barrier_polygons(),
			"plush_obstacles": [],
			"camera_occlusion_enabled": true,
			"blue_tire_pos_in": blue_pos,
			"apply_blue_tire_noise": false,
		}
	)
	t.assert_true(bool(cam_clear.get("blue_tire_visible", false)), "blue tire directly ahead in pit box is visible")
	t.assert_false(bool(cam_clear.get("blue_tire_occluded", true)), "clear blue tire is not occluded")
	var expected_cam_orig := SensorSuite.to_world(pose_facing_pit, Vector2(SensorSuite.CAMERA_FORWARD_IN, 0.0))
	t.assert_near(float(cam_clear.get("blue_tire_range_in", 0.0)), expected_cam_orig.distance_to(blue_pos), 0.05, "blue tire camera range matches geometry")

	# Occlude blue tire with a plush blocker in the sightline
	var cam_occ := SensorSuite.read_camera(
		pose_facing_pit,
		world.get_physical_tag_pose_in(),
		world.assigned_box,
		world.get_physical_flag_pose_in(),
		true,
		SensorSuite.CAMERA_FORWARD_IN,
		SensorSuite.CAMERA_FOV_RAD,
		SensorSuite.CAMERA_MAX_RANGE_IN,
		{
			"world": world,
			"barrier_polys": world.get_physical_barrier_polygons(),
			"plush_obstacles": [{"id": "blocker", "cx_in": 10.0, "cy_in": 22.2, "yaw_rad": 0.0, "length_in": 4.0, "width_in": 4.0}],
			"camera_occlusion_enabled": true,
			"blue_tire_pos_in": blue_pos,
			"apply_blue_tire_noise": false,
		}
	)
	t.assert_false(bool(cam_occ.get("blue_tire_visible", true)), "plush-occluded blue tire is not visible")
	t.assert_true(bool(cam_occ.get("blue_tire_occluded", false)), "plush-occluded blue tire reports blue_tire_occluded=true")

	# Out-of-FOV behind robot
	var cam_behind := SensorSuite.read_camera(
		Vector3(16.0, 22.0, 0.0),
		world.get_physical_tag_pose_in(),
		world.assigned_box,
		world.get_physical_flag_pose_in(),
		true,
		SensorSuite.CAMERA_FORWARD_IN,
		SensorSuite.CAMERA_FOV_RAD,
		SensorSuite.CAMERA_MAX_RANGE_IN,
		{
			"world": world,
			"barrier_polys": world.get_physical_barrier_polygons(),
			"plush_obstacles": [],
			"camera_occlusion_enabled": true,
			"blue_tire_pos_in": blue_pos,
			"apply_blue_tire_noise": false,
		}
	)
	t.assert_false(bool(cam_behind.get("blue_tire_visible", true)), "blue tire behind robot is outside camera FOV")

	# 2. MissionController in sensed_recovery populates blue_tire_est_in from camera+EKF with 0 oracle reads
	var lay := ArenaLayoutModel.from_world(world)
	var mc := MissionController.new()
	mc.reset(world, cfg, lay, {"controller_mode": "sensed_recovery", "catalog": catalog, "contact_aware_lanes": true})
	t.assert_true(mc._vmap.estimate_center, "Wave 3 enables VehicleMap.estimate_center on 10 in square chassis")
	var box_info := world.get_pit_box(world.assigned_box)
	var box_cy := 0.5 * (float(box_info.get("y0", 3.0)) + float(box_info.get("y1", 15.0)))
	var shifted_blue := Vector2(float(box_info.get("x0", 1.0)) + 5.2, box_cy - 1.3)
	mc._resolved_box = world.assigned_box
	mc._ekf.init_pose(Vector3(16.0, box_cy - 1.3, PI))
	var out_cam := mc.step({
		"pose_in": Vector3(16.0, box_cy - 1.3, PI),
		"v_in_s": 0.0,
		"w_rad_s": 0.0,
		"phase_override": "EXCHANGE",
		"blue_tire_pos_in": shifted_blue,
		"flag_up": true,
	}, 0.05)
	var cam_out: Dictionary = out_cam.get("camera_read", {}) as Dictionary
	t.assert_true(cam_out.has("blue_tire_est_in"), "sensed_recovery reconstructs blue_tire_est_in from camera")
	if cam_out.has("blue_tire_est_in"):
		var est_v: Vector2 = cam_out["blue_tire_est_in"] as Vector2
		t.assert_lt(est_v.distance_to(shifted_blue), 0.75, "blue_tire_est_in tracks physical shifted blue tire accurately")
	t.assert_eq(int(mc.get_zero_oracle_audit().get("oracle_reads_count", -1)), 0, "camera blue-tire localization logs 0 oracle reads")

	# 3. Partial single-face ToF scan anchors VehicleMap OBB to minimum preset size shifted away from incoming rays
	var vmap := SensorSuite.VehicleMap.new(2, 4.5, 5.0, 4.2, SensorSuite.CENTRE_Y_IN, true)
	vmap.add([
		{"is_vehicle": true, "dropped": false, "origin_world_in": Vector2(46.0, 14.0), "world_xy": Vector2(58.0, 12.6)},
		{"is_vehicle": true, "dropped": false, "origin_world_in": Vector2(46.0, 14.0), "world_xy": Vector2(58.0, 14.0)},
		{"is_vehicle": true, "dropped": false, "origin_world_in": Vector2(46.0, 14.0), "world_xy": Vector2(58.0, 15.4)},
	], Vector3(46.0, 14.0, 0.0))
	var vehs := vmap.vehicles()
	t.assert_eq(vehs.size(), 1, "partial face hits form 1 VehicleMap cluster")
	if vehs.size() == 1:
		var vd: Dictionary = vehs[0]
		t.assert_true(maxf(float(vd["length_in"]), float(vd["width_in"])) >= 4.95, "anchored partial OBB preserves >= 5.0 in major axis")
		t.assert_true(minf(float(vd["length_in"]), float(vd["width_in"])) >= 4.15, "anchored partial OBB preserves >= 4.2 in minor axis")
		t.assert_gt(float(vd["cx_in"]), 59.0, "anchored partial OBB shifts center away from incoming ToF rays (past x=58)")


func _test_wave3_i2c_cone_scuff_debounce_and_sensed_rl_watchdog(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return
	var world := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100, "single_plush")
	var cfg := RobotConfig.default_config(catalog)
	if world == null or cfg == null:
		return
	var lay := ArenaLayoutModel.from_world(world)

	# 1. 20 deg I2C ToF cone EKF matching vs uncompensated center ray near pit-divider corner
	# Robot near (36, 17) facing West (PI) angled slightly so -10 deg subray hits center divider or pit divider earlier than center ray
	var test_pose := Vector3(35.0, 14.5, PI - 0.12)
	var rays := SensorSuite.get_tof_rays("tof_5ray_plus_cam")
	var fwd_ray: Dictionary = rays[0]
	var origin_local := Vector2(float(fwd_ray["forward_in"]), float(fwd_ray["lateral_in"]))
	var angle_local := float(fwd_ray["angle_rad"])
	var orig_w := SensorSuite.to_world(test_pose, origin_local)
	var polys := world.get_nominal_barrier_polygons()
	var center_d := SensorSuite.ray_cast_polygons(orig_w, test_pose.z + angle_local, polys, SensorSuite.MAX_RANGE_IN)
	var min_cone_d := INF
	for s_i in range(3):
		var frac := -1.0 + float(s_i)
		var sd := SensorSuite.ray_cast_polygons(orig_w, test_pose.z + angle_local + frac * deg_to_rad(10.0), polys, SensorSuite.MAX_RANGE_IN)
		if sd >= 0.0 and sd < min_cone_d:
			min_cone_d = sd
	t.assert_lt(min_cone_d, center_d - 0.1, "20 deg cone subray grazes closer corner than center ray")
	var ekf_cone := EkfEstimator.new()
	ekf_cone.init_pose(test_pose, 1.4, 0.14, 0.02)
	ekf_cone.update_range_wall(origin_local, angle_local, min_cone_d, world.barriers_in, 0.5, 4.0, SensorSuite.MAX_RANGE_IN, 20.0, 3)
	var ekf_center := EkfEstimator.new()
	ekf_center.init_pose(test_pose, 1.4, 0.14, 0.02)
	ekf_center.update_range_wall(origin_local, angle_local, min_cone_d, world.barriers_in, 0.5, 4.0, SensorSuite.MAX_RANGE_IN, 0.0, 1)
	var p_cone := ekf_cone.get_pose_in()
	var p_center := ekf_center.get_pose_in()
	var err_cone := Vector2(p_cone.x - test_pose.x, p_cone.y - test_pose.y).length()
	var err_center := Vector2(p_center.x - test_pose.x, p_center.y - test_pose.y).length()
	t.assert_lt(err_cone, err_center + 1e-4, "cone-matched EKF update avoids spurious bias on 20 deg corner graze")
	t.assert_near(err_cone, 0.0, 1e-4, "exact cone-matched measurement yields zero innovation at true pose")

	# 2. 120 Hz reflectance scuff 3-frame debounce rejects 1-2 frame transient edges
	var mc_scuff := MissionController.new()
	var scuff_hw := HardwareNoiseProfile.sample_realization("nominal", 100, {"reflectance_scuff_dropout": true})
	scuff_hw["reflectance_scuff_prob"] = 0.0
	scuff_hw["reflectance_edge_jitter_in"] = 0.0
	mc_scuff.reset(world, cfg, lay, {
		"controller_mode": "sensed_recovery",
		"catalog": catalog,
		"hardware_noise": scuff_hw,
	})
	# Start completely off the white band (y=8.0), then move directly onto the white band (y=12.0)
	var off_pose := Vector3(60.0, 8.0, 0.0)
	var on_pose := Vector3(60.0, 12.0, 0.0)
	mc_scuff._has_prev_white = false
	mc_scuff._update_ekf_lines(off_pose)
	t.assert_false(mc_scuff._last_white_bits[3], "initial center reflectance bit starts off-band")
	var upd0 := mc_scuff._ekf.line_updates
	mc_scuff._update_ekf_lines(on_pose)
	t.assert_false(mc_scuff._last_white_bits[3], "1-frame scuff edge does not latch reflectance state")
	t.assert_eq(mc_scuff._ekf.line_updates, upd0, "1-frame scuff edge does not fire EKF line update")
	mc_scuff._update_ekf_lines(on_pose)
	t.assert_false(mc_scuff._last_white_bits[3], "2-frame scuff edge does not latch reflectance state")
	mc_scuff._update_ekf_lines(on_pose)
	t.assert_true(mc_scuff._last_white_bits[3], "3 consecutive matching frames confirm reflectance crossing under scuff mode")

	# 3. Zero-oracle ToF stall watchdog activates when sensed_rl_enabled=true
	var mc_srl := MissionController.new()
	mc_srl.reset(world, cfg, lay, {
		"controller_mode": "rl_v3_primary_policy",
		"sensed_rl_enabled": true,
		"catalog": catalog,
		"contact_aware_lanes": true,
	})
	var stuck_pose := Vector3(56.0, 14.0, 0.0)
	var recovered := false
	for k in range(55):
		var out_k := mc_srl.step({
			"pose_in": stuck_pose,
			"v_in_s": 0.0,
			"w_rad_s": 0.0,
			"flag_up": true,
			"phase_override": "LAP",
			"sim_time_s": 1.0 + float(k) * 0.05,
		}, 0.05)
		if int(out_k.get("stall_recoveries", 0)) > 0:
			recovered = true
			break
	t.assert_true(recovered, "sensed_rl_enabled activates zero-oracle stall watchdog when pinned")
	t.assert_eq(int(mc_srl.get_zero_oracle_audit().get("oracle_reads_count", -1)), 0, "sensed_rl stall recovery logs 0 oracle reads")


func _test_wave3_enforced_lanes_qa08_and_share_url_parity(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return
	var enf_world := RulesetWorld.build(catalog, "world-ccw-line-sq-enf-align", "cad_1x1", 1.0, 100, "single_plush")
	var cfg := RobotConfig.default_config(catalog)
	if enf_world == null or cfg == null:
		return
	var enf_lay := ArenaLayoutModel.from_world(enf_world)

	# 1. Enforced straightaway LAP route never crosses white line (y=12 low / y=36 high) inside x in [44, 80]
	var rp := MissionRoutePlanner.new()
	rp.set_callbacks(
		func(pts: PackedVector2Array) -> _RouteStub: return _RouteStub.new(pts),
		func(phase_name: String) -> Array:
			var sm := MissionExchangeSm.new()
			sm.configure(enf_world, cfg, {"resolved_box": 1, "pit_align_entry": true})
			return sm.pit_corner_and_goal(phase_name)
	)
	rp.configure(enf_world, cfg, enf_lay, {
		"controller_mode": "classical",
		"contact_aware_lanes": true,
		"pit_align_entry": true,
		"resolved_box": 1,
	})
	rp.reset_state()
	var blocking_obs := [
		{"id": "low_blk", "side": "low", "cx_in": 60.0, "cy_in": 15.0, "yaw_rad": 0.0, "length_in": 5.0, "width_in": 4.2},
		{"id": "high_blk", "side": "high", "cx_in": 64.0, "cy_in": 32.5, "yaw_rad": 0.0, "length_in": 5.0, "width_in": 4.2},
	]
	rp.rebuild_lap_route(blocking_obs, 0.0)
	var lap_r: _RouteStub = rp.routes["LAP"] as _RouteStub
	t.assert_not_null(lap_r, "enforced LAP route built")
	if lap_r != null:
		var low_cross := 0
		var high_cross := 0
		var prev_low_side := 0
		var prev_high_side := 0
		for p in lap_r.pts:
			if p.x >= 44.0 and p.x <= 80.0:
				if p.y < 24.0:
					var s_lo := 1 if p.y > 12.0 else -1
					if prev_low_side != 0 and s_lo != prev_low_side:
						low_cross += 1
					prev_low_side = s_lo
				else:
					var s_hi := 1 if p.y > 36.0 else -1
					if prev_high_side != 0 and s_hi != prev_high_side:
						high_cross += 1
					prev_high_side = s_hi
			else:
				prev_low_side = 0
				prev_high_side = 0
		t.assert_eq(low_cross, 0, "enforced low straightaway route has 0 white-line crossings")
		t.assert_eq(high_cross, 0, "enforced high straightaway route has 0 white-line crossings")

	# 2. QA08 compute_auto_flag_up parity across flag_raise, flag_lower, switch_hold_5s
	t.assert_false(MissionController.compute_auto_flag_up(0.0, "flag_raise"), "flag_raise starts with flag down at t=0")
	t.assert_true(MissionController.compute_auto_flag_up(0.65, "flag_raise"), "flag_raise raises flag after 0.6s")
	t.assert_true(MissionController.compute_auto_flag_up(0.0, "flag_lower"), "flag_lower starts with flag up at t=0")
	t.assert_false(MissionController.compute_auto_flag_up(0.65, "flag_lower"), "flag_lower drops flag after 0.6s")
	t.assert_false(MissionController.compute_auto_flag_up(0.65, "switch_hold_5s"), "switch_hold_5s keeps flag down")

	# 3. BrowserCemTrainer line-violation penalty + QA08 flag_lower wiring
	var trainer := BrowserCemTrainer.new()
	var start_res := trainer.start(catalog, enf_world, cfg, {
		"start_trigger_mode": "flag_lower",
		"sensed_rl_enabled": true,
		"generations": 1,
		"pop_size": 3,
		"train_seeds": [0],
	})
	t.assert_true(bool(start_res.get("ok", false)), "BrowserCemTrainer starts cleanly with flag_lower + sensed_rl")
	t.assert_eq(trainer._start_trigger_mode, "flag_lower", "BrowserCemTrainer stores start_trigger_mode=flag_lower")
	t.assert_true(trainer._sensed_rl_enabled, "BrowserCemTrainer stores sensed_rl_enabled=true")
	trainer._worker_t = 70.0
	trainer._finish_current_episode({
		"phase": "DONE",
		"odometry_m": 15.0,
		"score_breakdown": {"total_pts": 300, "line_violations": 0},
	})
	trainer._worker_t = 70.0
	trainer._finish_current_episode({
		"phase": "DONE",
		"odometry_m": 15.0,
		"score_breakdown": {"total_pts": 300, "line_violations": 2},
	})
	t.assert_near(float(trainer._fitness_sum[0]) - float(trainer._fitness_sum[1]), 70.0, 1e-4, "BrowserCemTrainer applies -35.0 per enforced line violation")
	trainer.cancel()

	# 4. Share URL lossless round-trip on MainExportFacade (never emits mode=st|mt)
	var facade := MainExportFacade.new()
	var parsed_q := facade.parse_query_string("?mode=st&world=world-ccw-line-sq-enf-align&seed=104&mech=bore_mandrel_fork&g02_tol=0.75&tire_mass_g=95&tire_mu=0.48&sensed_rl=1&pico2_loop=1&scuff=1&i2c_tof=1&start_trigger=flag_lower&quadrant=sixteen_from_wall&tag_mount=east_divider")
	t.assert_eq(str(parsed_q.get("mech", "")), "bore_mandrel_fork", "parse_query_string parses mech")
	t.assert_eq(str(parsed_q.get("g02_tol", "")), "0.75", "parse_query_string parses g02_tol")
	t.assert_eq(str(parsed_q.get("start_trigger", "")), "flag_lower", "parse_query_string parses start_trigger")
	t.assert_eq(str(parsed_q.get("quadrant", "")), "sixteen_from_wall", "parse_query_string parses valid quadrant enum")
	t.assert_eq(str(parsed_q.get("tag_mount", "")), "east_divider", "parse_query_string parses valid tag_mount enum")

	# 5. Wave 5 v11: bench reset nominal + custom share URL round-trip on live Main scene
	var packed_w5 := ResourceLoader.load("res://scenes/main.tscn") as PackedScene
	if packed_w5 != null:
		var main_w5 := packed_w5.instantiate()
		t.tree.root.add_child(main_w5)
		await t.tree.physics_frame
		main_w5.apply_robot_patch({
			"chassis_id": "custom",
			"chassis_width_in": 9.25,
			"chassis_length_in": 9.5,
			"chassis_mass_kg": 0.61,
			"motor_id": "high_speed_50to1",
			"wheel_id": "60mm_high_grip",
			"track_mm": 212.0,
			"k_rpm_per_duty_l": 12.0,
			"k_rpm_per_duty_r": 14.0,
		})
		var custom_sha_before: String = main_w5.get_robot_config_sha256()
		var share_custom: String = main_w5.build_share_query()
		t.assert_contains(share_custom, "chassis=custom", "Wave 5 v11: build_share_query encodes custom chassis")
		t.assert_contains(share_custom, "motor=high_speed_50to1", "Wave 5 v11: build_share_query encodes non-default motor")
		t.assert_contains(share_custom, "wheel=60mm_high_grip", "Wave 5 v11: build_share_query encodes non-default wheel")
		t.assert_contains(share_custom, "track_mm=212.0", "Wave 5 v11: build_share_query encodes non-default track_mm")

		var parts_tab := HudPartsTab.new()
		var reset_refs := {"last_diag": main_w5.get_diagnostics(), "bench_cal_dirty": true}
		parts_tab.on_reset_bench_nominal(reset_refs, Callable(main_w5, "callv"))
		var cfg_after_rst: RobotConfig = main_w5._robot_cfg
		t.assert_eq(cfg_after_rst.chassis_id, "square_10in", "Wave 5 v11: on_reset_bench_nominal guards custom chassis -> square_10in")
		t.assert_eq(cfg_after_rst.motor_id, "high_speed_50to1", "Wave 5 v11: on_reset_bench_nominal keeps valid motor preset")
		t.assert_eq(cfg_after_rst.wheel_id, "60mm_high_grip", "Wave 5 v11: on_reset_bench_nominal keeps valid wheel preset")
		t.assert_near(cfg_after_rst.track_mm, 190.0, 1e-4, "Wave 5 v11: on_reset_bench_nominal restores track_mm = 190.0")
		t.assert_near(cfg_after_rst.chassis_mass_kg, 0.32, 1e-4, "Wave 5 v11: on_reset_bench_nominal restores square_10in chassis_mass_kg = 0.32")
		t.assert_near(cfg_after_rst.surface_mu, 0.55, 1e-4, "Wave 5 v11: on_reset_bench_nominal restores catalog surface_mu (0.55 for 60mm_high_grip)")
		t.assert_near(cfg_after_rst.k_rpm_per_duty_l, 0.0, 1e-6, "Wave 5 v11: on_reset_bench_nominal clears asymmetric k_rpm_per_duty_l")
		t.assert_near(cfg_after_rst.k_rpm_per_duty_r, 0.0, 1e-6, "Wave 5 v11: on_reset_bench_nominal clears asymmetric k_rpm_per_duty_r")

		# Also verify custom wheel/fallback when rc has unknown/custom wheel_id
		parts_tab.on_reset_bench_nominal({"last_diag": {"robot_config": {"chassis_id": "custom", "motor_id": "custom", "wheel_id": "custom"}}}, Callable(main_w5, "callv"))
		t.assert_eq(main_w5._robot_cfg.wheel_id, "80mm_rubber", "Wave 5 v11: on_reset_bench_nominal guards custom wheel -> 80mm_rubber")
		t.assert_near(main_w5._robot_cfg.surface_mu, 0.35, 1e-4, "Wave 5 v11: 80mm_rubber catalog friction = 0.35")

		# Now apply share_custom back via apply_url_params and verify custom robot config restores
		var parsed_custom: Dictionary = facade.parse_query_string(share_custom)
		parsed_custom["quadrant"] = "sixteen_from_wall"
		parsed_custom["tag_mount"] = "east_divider"
		facade.apply_url_params(main_w5, parsed_custom)
		t.assert_eq(main_w5._robot_cfg.chassis_id, "custom", "Wave 5 v11: share URL round-trips chassis=custom")
		t.assert_eq(main_w5._robot_cfg.motor_id, "high_speed_50to1", "Wave 5 v11: share URL round-trips motor_id")
		t.assert_eq(main_w5._robot_cfg.wheel_id, "60mm_high_grip", "Wave 5 v11: share URL round-trips wheel_id")
		t.assert_near(main_w5._robot_cfg.track_mm, 212.0, 1e-4, "Wave 5 v11: share URL round-trips track_mm")
		t.assert_near(main_w5._robot_cfg.chassis_mass_kg, 0.61, 1e-3, "Wave 5 v11: share URL round-trips chassis_mass")
		t.assert_eq(main_w5._quadrant_reading_mode, "sixteen_from_wall", "Wave 5 v11: apply_url_params applies quadrant=sixteen_from_wall")
		t.assert_eq(main_w5._apriltag_mount_variant, "east_divider", "Wave 5 v11: apply_url_params applies tag_mount=east_divider")
		t.assert_ne(custom_sha_before, "", "Wave 5 v11: custom config hash non-empty")
		t.assert_near(main_w5._robot_cfg.k_rpm_per_duty_l, 12.0, 1e-4, "Wave 5 v11: share URL round-trips k_rpm_per_duty_l")
		t.assert_near(main_w5._robot_cfg.k_rpm_per_duty_r, 14.0, 1e-4, "Wave 5 v11: share URL round-trips k_rpm_per_duty_r")
		t.assert_eq(main_w5.get_robot_config_sha256(), custom_sha_before, "Wave 5 v11: share URL round-trip preserves exact robot_config_sha256")

		# Also verify stock drivetrain + custom motor bench overrides do NOT collapse to nominal
		main_w5.apply_robot_patch({
			"chassis_id": "square_10in",
			"motor_id": "pololu_4754_70to1",
			"wheel_id": "80mm_rubber",
			"mechanism_id": "fork_and_54mm_gate",
			"track_mm": 202.0,
			"motor_no_load_rpm": 135.0,
			"source_voltage_v": 11.1,
			"k_rpm_per_duty_l": 10.5,
			"k_rpm_per_duty_r": 0.0,
			"deadband_duty_l": 0.06,
			"tau_s_r": 0.08,
		})
		var bench_sha_before: String = main_w5.get_robot_config_sha256()
		var share_bench: String = main_w5.build_share_query()
		t.assert_false("profile=mule_202" in share_bench, "Wave 5 v11: custom motor_rpm/bus_v/k_rpm prevents collapsing to profile=mule_202")
		t.assert_contains(share_bench, "motor_rpm=135.0", "Wave 5 v11: share URL encodes motor_rpm")
		t.assert_contains(share_bench, "bus_v=11.10", "Wave 5 v11: share URL encodes bus_v")
		t.assert_contains(share_bench, "k_rpm_l=10.500", "Wave 5 v11: share URL encodes k_rpm_l")
		t.assert_contains(share_bench, "db_l=0.0600", "Wave 5 v11: share URL encodes db_l")
		t.assert_contains(share_bench, "tau_r=0.0800", "Wave 5 v11: share URL encodes tau_r")
		parts_tab.on_reset_bench_nominal({"last_diag": main_w5.get_diagnostics()}, Callable(main_w5, "callv"))
		facade.apply_url_params(main_w5, facade.parse_query_string(share_bench))
		t.assert_eq(main_w5.get_robot_config_sha256(), bench_sha_before, "Wave 5 v11: bench-calibrated stock drivetrain Share URL preserves robot_config_sha256")
		# Applying a stock build profile after a bench-fitted bus voltage cleanly resets source_voltage_v back to 12.0 V
		facade.apply_url_params(main_w5, {"profile": "round_scoop_202"})
		t.assert_near(main_w5._robot_cfg.source_voltage_v, 12.0, 1e-4, "Wave 5 v11: profile=round_scoop_202 resets stale bench bus_v to 12.0 V")
		t.assert_contains(main_w5.build_share_query(), "profile=round_scoop_202", "Wave 5 v11: stock profile encodes compact profile=round_scoop_202 cleanly")

		t.tree.root.remove_child(main_w5)
		main_w5.free()


func _test_wave1_zero_oracle_park_tof_wall_confirmation(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	t.assert_not_null(catalog, "catalog loads for Wave 1 PARK ToF confirmation test")
	if catalog == null:
		return
	var world := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100, "single_plush")
	var cfg := RobotConfig.default_config(catalog)
	t.assert_not_null(world, "world builds for Wave 1 PARK ToF confirmation test")
	t.assert_not_null(cfg, "cfg builds for Wave 1 PARK ToF confirmation test")
	if world == null or cfg == null:
		return
	var lay := ArenaLayoutModel.from_world(world)
	var mc := MissionController.new()
	mc.reset(world, cfg, lay, {
		"controller_mode": "sensed_recovery",
		"physical_exchange": true,
		"contact_aware_lanes": true,
		"pit_align_entry": true,
		"sensor_noise": false,
		"catalog": catalog,
	})
	mc._phase = "PARK"
	mc._laps = 3
	mc._resolved_box = 2
	mc._box_source = "tag"
	mc._pit_stage = ""
	mc._park_tof_confirmed = false
	mc._set_route_for_phase("PARK")
	mc._route_done = true
	# Drifted EKF believes robot is centered in Box 2 (x=7.0, y=24.0), while physical pose is drifted East (x=18.0 -> 0% overlap, front ToF = 12.0 in > 3.6 in)
	var drifted_ekf := Vector3(7.0, 24.0, PI)
	mc._ekf.init_pose(drifted_ekf, 0.2, 0.01, 0.01)
	var out_far := mc.step({
		"pose_in": Vector3(18.0, 24.0, PI),
		"v_in_s": 0.0,
		"w_rad_s": 0.0,
		"flag_up": true,
		"sim_time_s": 80.0,
	}, 1.0 / 120.0)
	t.assert_eq(mc._phase, "PARK", "zero-oracle PARK blocks premature DONE when forward ToF > 3.6 in even if drifted EKF overlaps box")
	t.assert_false(mc._park_tof_confirmed, "forward ToF wall depth not confirmed at 12.0 in")
	t.assert_false(mc._parked, "drifted 0% pose does not falsely record parked=true")
	t.assert_gt(float(out_far.get("v_cmd", 0.0)), 0.1, "unconfirmed zero-oracle PARK creeps forward toward West pit wall")

	# Now robot is genuinely seated in Box 2 (x=8.2, y=24.0, yaw=PI -> front ToF ~ 2.2 in <= 3.6 in, overlap >= 0.78)
	mc._ekf.init_pose(Vector3(7.5, 24.0, PI), 0.2, 0.01, 0.01)
	mc._park_tof_confirmed = false
	mc.step({
		"pose_in": Vector3(8.2, 24.0, PI),
		"v_in_s": 0.0,
		"w_rad_s": 0.0,
		"flag_up": true,
		"sim_time_s": 82.0,
	}, 1.0 / 120.0)
	t.assert_true(mc._park_tof_confirmed, "forward ToF <= 2.75 in + sensed_overlap >= 0.82 confirms genuine West pit-wall proximity")
	t.assert_eq(mc._phase, "DONE", "zero-oracle PARK completes cleanly to DONE after ToF wall confirmation")
	t.assert_true(mc._parked, "true pit-box overlap >= 75% recorded as parked=true")

	# Positive fork-stop edge case: fork_and_54mm_gate seated against West wall at x=8.25, y=22.0, yaw=3.005 (front_tof=2.32 in, overlap=87.1%) must complete cleanly
	mc.reset(world, cfg, lay, {
		"controller_mode": "sensed_recovery",
		"physical_exchange": true,
		"contact_aware_lanes": true,
		"pit_align_entry": true,
		"sensor_noise": false,
		"catalog": catalog,
	})
	mc._phase = "PARK"
	mc._laps = 3
	mc._resolved_box = 2
	mc._box_source = "tag"
	mc._pit_stage = "enter"
	mc._route_done = false
	mc._ekf.init_pose(Vector3(8.26, 21.98, 3.009), 0.1, 0.01, 0.01)
	mc.step({
		"pose_in": Vector3(8.25, 21.97, 3.005),
		"v_in_s": 0.0,
		"w_rad_s": 0.0,
		"flag_up": true,
		"sim_time_s": 74.0,
	}, 1.0 / 120.0)
	t.assert_true(mc._park_tof_confirmed, "fork-tine physical stop pose (x=8.25, f=2.32 in, ov=87%) confirms West pit-wall parking")
	t.assert_eq(mc._phase, "DONE", "fork-tine stop pose completes cleanly to DONE instead of stalling")
	t.assert_true(mc._parked, "fork-tine stop pose records parked=true")

	# Adversarial check A: Wrong pit box (Box 1 y=9.0 while EKF drifted to Box 2 y=24.0) must NOT complete even if front ToF <= 2.2 in
	mc.reset(world, cfg, lay, {
		"controller_mode": "sensed_recovery",
		"physical_exchange": true,
		"contact_aware_lanes": true,
		"pit_align_entry": true,
		"catalog": catalog,
	})
	mc._phase = "PARK"
	mc._laps = 3
	mc._resolved_box = 2
	mc._box_source = "tag"
	mc._pit_stage = "enter"
	mc._route_done = true
	mc._ekf.init_pose(Vector3(7.5, 24.0, PI), 0.2, 0.01, 0.01)
	mc.step({
		"pose_in": Vector3(8.2, 9.0, PI),
		"v_in_s": 0.0,
		"w_rad_s": 0.0,
		"flag_up": true,
		"sim_time_s": 83.0,
	}, 1.0 / 120.0)
	t.assert_eq(mc._phase, "PARK", "wrong-box lateral outer-wall ToF blocks false 0%-overlap DONE even when front_tof=2.2 in")
	t.assert_false(mc._parked, "wrong-box run must never record parked=true")

	# Adversarial check B: Premature doorway front_tof=3.5 in with edge y=21.0 must NOT trigger DONE
	mc._ekf.init_pose(Vector3(7.5, 24.0, PI), 0.2, 0.01, 0.01)
	mc.step({
		"pose_in": Vector3(9.5, 21.0, PI),
		"v_in_s": 0.0,
		"w_rad_s": 0.0,
		"flag_up": true,
		"sim_time_s": 84.0,
	}, 1.0 / 120.0)
	t.assert_eq(mc._phase, "PARK", "premature front_tof=3.5 in off-center y=21.0 blocks false DONE")
	t.assert_false(mc._parked, "premature off-center pose must not record parked=true")


	# Adversarial check C: Noisy ToF single-frame spike must NOT trigger DONE in 1 tick (requires multi-frame EMA confirmation)
	mc.reset(world, cfg, lay, {
		"controller_mode": "sensed_recovery",
		"physical_exchange": true,
		"contact_aware_lanes": true,
		"pit_align_entry": true,
		"catalog": catalog,
		"hardware_noise": HardwareNoiseProfile.sample_realization("harsh_floor", 100),
	})
	mc._phase = "PARK"
	mc._laps = 3
	mc._resolved_box = 2
	mc._box_source = "tag"
	mc._pit_stage = "enter"
	mc._route_done = true
	mc._ekf.init_pose(Vector3(8.2, 24.0, PI), 0.2, 0.01, 0.01)
	mc.step({
		"pose_in": Vector3(8.2, 24.0, PI),
		"v_in_s": 0.0,
		"w_rad_s": 0.0,
		"flag_up": true,
		"sim_time_s": 85.0,
	}, 1.0 / 120.0)
	t.assert_eq(mc._phase, "PARK", "noisy harsh_floor PARK requires multi-frame EMA confirmation instead of single-frame DONE")
	t.assert_false(mc._park_tof_confirmed, "single noisy frame does not confirm PARK")


func _test_wave3_hotpath_poly_cache_and_crn_parity(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	t.assert_not_null(catalog, "catalog loads for Wave 3 poly cache & CRN parity test")
	if catalog == null:
		return
	var world := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 102, "guide_4pack", {"g02_tolerance_in": 1.0})
	var cfg := RobotConfig.default_config(catalog)
	t.assert_not_null(world, "world builds for Wave 3 poly cache & CRN parity test")
	t.assert_not_null(cfg, "cfg builds for Wave 3 poly cache & CRN parity test")
	if world == null or cfg == null:
		return
	var lay := ArenaLayoutModel.from_world(world)
	var obs_arr: Array = lay.get_plush_obstacles()

	# 1. Per-tick / stationary plush polygon cache reuses array on unchanged state & invalidates on move
	var mc_fast := MissionController.new()
	var hw := HardwareNoiseProfile.sample_realization("bench_conservative", 102, {"realistic_i2c_tof": true, "reflectance_scuff_dropout": true})
	var base_opts := {
		"controller_mode": "sensed_recovery",
		"physical_exchange": true,
		"contact_aware_lanes": true,
		"pit_align_entry": true,
		"sensor_noise": true,
		"hardware_noise": hw,
		"sensor_seed": 102,
		"catalog": catalog,
		"fast_eval_mode": true,
	}
	mc_fast.reset(world, cfg, lay, base_opts)
	var p1: Dictionary = mc_fast._get_cached_plush_polys_pair(obs_arr)
	var p2: Dictionary = mc_fast._get_cached_plush_polys_pair(obs_arr)
	var expected_polys := SensorSuite.obstacles_to_polygons(obs_arr)
	t.assert_true(is_same(p1["valid"], p2["valid"]), "plush poly cache reuses array when stationary")
	t.assert_eq((p1["valid"] as Array).size(), expected_polys.size(), "cached plush poly count matches obstacles_to_polygons")
	for pi in range(expected_polys.size()):
		t.assert_eq((p1["valid"] as Array)[pi], expected_polys[pi], "cached plush poly matches vertex-for-vertex")

	var moved_obs: Array = obs_arr.duplicate(true)
	if not moved_obs.is_empty():
		(moved_obs[0] as Dictionary)["cx_in"] = float((moved_obs[0] as Dictionary).get("cx_in", 40.0)) + 1.5
		var p3: Dictionary = mc_fast._get_cached_plush_polys_pair(moved_obs)
		t.assert_false(is_same(p1["valid"], p3["valid"]), "plush poly cache invalidates when obstacle moves")
		t.assert_eq((p3["valid"] as Array)[0], SensorSuite.obstacle_to_polygon(moved_obs[0] as Dictionary), "recomputed moved plush poly matches")

	# 2. _ray_cast_phys_env with G02 barriers matches uncached all_polys distance & incidence
	var all_polys: Array[PackedVector2Array] = []
	all_polys.append_array(world.get_physical_barrier_polygons())
	all_polys.append_array(expected_polys)
	var test_orig := Vector2(46.0, 22.0)
	for deg_i in [15, 73, 145, 220, 310]:
		var ang := deg_to_rad(float(deg_i))
		var ref_hit := MissionController._ray_cast_polys_with_incidence(test_orig, ang, all_polys, SensorSuite.MAX_RANGE_IN)
		var fast_hit := mc_fast._ray_cast_phys_env(test_orig, ang, expected_polys, SensorSuite.MAX_RANGE_IN, true)
		t.assert_near(float(fast_hit["dist"]), float(ref_hit["dist"]), 1e-4, "cached G02 _ray_cast_phys_env dist matches (%d deg)" % deg_i)
		if float(ref_hit["dist"]) >= 0.0:
			t.assert_near(float(fast_hit["incidence_deg"]), float(ref_hit["incidence_deg"]), 1e-3, "cached G02 incidence_deg matches (%d deg)" % deg_i)

	# 3. Bitwise CRN parity between fast_eval_mode=true and fast_eval_mode=false on external-pose 120 Hz steps
	var opts_slow := base_opts.duplicate(true)
	opts_slow["fast_eval_mode"] = false
	var mc_slow := MissionController.new()
	mc_slow.reset(world, cfg, lay, opts_slow)
	var mc_f2 := MissionController.new()
	mc_f2.reset(world, cfg, lay, base_opts)

	var p_cur := Vector3(19.479, 39.0, 0.0)
	for step_i in range(240):
		var t_s := float(step_i + 1) / 120.0
		var st_ext := {
			"pose_in": p_cur,
			"v_in_s": 0.0 if t_s < 0.7 else 8.0,
			"w_rad_s": 0.25 if t_s >= 1.2 else 0.0,
			"tilt_deg": 0.0,
			"lift_height_m": 0.0,
			"gate_open": 0.0,
			"wall_contact": false,
			"pit_wall_contact": false,
			"vehicle_contact": false,
			"human_contact": false,
			"plush_obstacles_live": obs_arr,
			"sim_time_s": t_s,
			"flag_up": t_s >= 0.6,
		}
		var out_f := mc_f2.step(st_ext, 1.0 / 120.0)
		var out_s := mc_slow.step(st_ext, 1.0 / 120.0)
		if step_i == 239:
			t.assert_eq(float(out_f["v_cmd"]), float(out_s["v_cmd"]), "fast_eval CRN v_cmd bitwise match")
			t.assert_eq(float(out_f["w_cmd"]), float(out_s["w_cmd"]), "fast_eval CRN w_cmd bitwise match")
			t.assert_eq(mc_f2._sensor_rng.state, mc_slow._sensor_rng.state, "fast_eval does not alter _sensor_rng.state")
			t.assert_eq(out_f["ekf_pose_in"], out_s["ekf_pose_in"], "fast_eval CRN ekf_pose_in bitwise match")
			t.assert_eq(mc_f2.compute_score(), mc_slow.compute_score(), "fast_eval CRN score_breakdown match")
		if t_s >= 0.7:
			p_cur.x += float(out_f["v_cmd"]) * (1.0 / 120.0) * cos(p_cur.z) * 0.5
			p_cur.y += float(out_f["v_cmd"]) * (1.0 / 120.0) * sin(p_cur.z) * 0.5
			p_cur.z = SensorSuite.wrap_angle(p_cur.z + float(out_f["w_cmd"]) * (1.0 / 120.0))


func _test_v12_wave0_zero_oracle_integrity_and_wrong_box_referee(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	t.assert_not_null(catalog, "catalog loads for v12 Wave 0 integrity tests")
	if catalog == null:
		return
	var world := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 101, "single_plush")
	var cfg := RobotConfig.default_config(catalog)
	t.assert_not_null(world, "world builds for v12 Wave 0 integrity tests")
	t.assert_not_null(cfg, "cfg builds for v12 Wave 0 integrity tests")
	if world == null or cfg == null:
		return
	world.assigned_box = 1
	var lay := ArenaLayoutModel.from_world(world)

	# 1. Zero-oracle reset initializes _resolved_box to neutral Box 2 even when world.assigned_box == 1
	var mc_zo := MissionController.new()
	mc_zo.reset(world, cfg, lay, {
		"controller_mode": "sensed_recovery",
		"physical_exchange": true,
		"contact_aware_lanes": true,
		"pit_align_entry": true,
		"catalog": catalog,
	})
	t.assert_eq(mc_zo._resolved_box, 2, "Wave 0: zero-oracle reset hides secret assigned_box=1 behind neutral Box 2")
	t.assert_eq(mc_zo._sim_blue_tire_source_box, 1, "Wave 0: physical surrogate blue tire stays in true assigned_box=1")

	# 2. True-pose poisoning of world_xy / origin_world_in / expected_in / is_vehicle changes 0 VehicleMap outputs
	var ekf_pose := Vector3(50.0, 15.0, 0.0)
	var clean_hits: Array[Dictionary] = [
		{"ray": 0, "origin_local_in": Vector2(5.0, 0.0), "angle_local_rad": 0.0, "range_in": 12.0, "origin_world_in": Vector2(55.0, 15.0), "world_xy": Vector2(67.0, 15.0), "expected_in": 40.0, "is_vehicle": true, "dropped": false},
		{"ray": 1, "origin_local_in": Vector2(5.0, 2.0), "angle_local_rad": 0.05, "range_in": 12.1, "origin_world_in": Vector2(55.0, 17.0), "world_xy": Vector2(67.08, 17.6), "expected_in": 40.0, "is_vehicle": true, "dropped": false},
		{"ray": 2, "origin_local_in": Vector2(5.0, -2.0), "angle_local_rad": -0.05, "range_in": 12.1, "origin_world_in": Vector2(55.0, 13.0), "world_xy": Vector2(67.08, 12.4), "expected_in": 40.0, "is_vehicle": true, "dropped": false},
	]
	var poisoned_hits: Array[Dictionary] = []
	for ch in clean_hits:
		var ph := ch.duplicate(true)
		ph["origin_world_in"] = Vector2(90.0, 42.0)
		ph["world_xy"] = Vector2(5.0, 44.0)
		ph["expected_in"] = 1.0
		ph["is_vehicle"] = false
		poisoned_hits.append(ph)

	mc_zo._ekf.init_pose(ekf_pose, 0.1, 0.01, 0.01)
	var proj_clean := mc_zo._project_tof_hits_for_ekf(clean_hits, ekf_pose)
	var proj_poison := mc_zo._project_tof_hits_for_ekf(poisoned_hits, ekf_pose)
	t.assert_eq(proj_clean.size(), proj_poison.size(), "Wave 0: projected ToF hit count invariant to true-pose poisoning")
	var vm_clean := SensorSuite.VehicleMap.new(2, 4.5, 5.0, 4.2, SensorSuite.CENTRE_Y_IN, true)
	var vm_poison := SensorSuite.VehicleMap.new(2, 4.5, 5.0, 4.2, SensorSuite.CENTRE_Y_IN, true)
	vm_clean.add(proj_clean, ekf_pose)
	vm_poison.add(proj_poison, ekf_pose)
	var vc_out := vm_clean.vehicles()
	var vp_out := vm_poison.vehicles()
	t.assert_eq(vc_out.size(), 1, "Wave 0: EKF-projected VehicleMap forms 1 vehicle cluster")
	t.assert_eq(vp_out.size(), vc_out.size(), "Wave 0: VehicleMap cluster count invariant under true-pose poisoning")
	if vc_out.size() == 1 and vp_out.size() == 1:
		t.assert_near(float(vp_out[0]["cx_in"]), float(vc_out[0]["cx_in"]), 1e-6, "Wave 0: VehicleMap cx_in bitwise invariant to true-pose world_xy/is_vehicle poisoning")
		t.assert_near(float(vp_out[0]["cy_in"]), float(vc_out[0]["cy_in"]), 1e-6, "Wave 0: VehicleMap cy_in bitwise invariant to true-pose world_xy/is_vehicle poisoning")

	# Poisoning prune_ray_cleared world_xy/origin_world_in also has 0 effect when pose_in is supplied
	var clear_clean: Array[Dictionary] = [{"origin_local_in": Vector2(5.0, 0.0), "angle_local_rad": 0.0, "range_in": 30.0, "origin_world_in": Vector2(55.0, 15.0), "world_xy": Vector2(85.0, 15.0), "dropped": false}]
	var clear_poison: Array[Dictionary] = [{"origin_local_in": Vector2(5.0, 0.0), "angle_local_rad": 0.0, "range_in": 30.0, "origin_world_in": Vector2(10.0, 40.0), "world_xy": Vector2(20.0, 40.0), "dropped": false}]
	t.assert_eq(vm_clean.prune_ray_cleared(clear_clean, 1, ekf_pose), 1, "Wave 0: EKF-projected prune_ray_cleared clears cluster")
	t.assert_eq(vm_poison.prune_ray_cleared(clear_poison, 1, ekf_pose), 1, "Wave 0: poisoned world_xy does not defeat EKF-projected prune_ray_cleared")

	# _park_front_tof_min_in ignores poisoned is_vehicle on _last_tof_hits in zero-oracle mode
	mc_zo._ekf.init_pose(Vector3(8.0, 24.0, PI), 0.1, 0.01, 0.01)
	mc_zo._last_tof_hits = [{"ray": 0, "origin_local_in": Vector2(5.0, 0.0), "angle_local_rad": 0.0, "range_in": 2.0, "is_vehicle": true, "dropped": false}]
	mc_zo._last_sensed_tof_hits.clear()
	t.assert_near(mc_zo._park_front_tof_min_in(), 2.0, 1e-4, "Wave 0: _park_front_tof_min_in reclassifies via EKF + nominal barriers, ignoring poisoned is_vehicle=true")

	# 2b. Zero-oracle contact proxy positive paths: vehicle hit, wall hit, cooldown decay
	var mc_proxy := MissionController.new()
	mc_proxy.reset(world, cfg, lay, {"controller_mode": "sensed_recovery", "catalog": catalog})
	mc_proxy._phase = "LAP"
	mc_proxy._last_v_cmd = 0.5
	mc_proxy._last_w_cmd = 0.0
	mc_proxy._sensed_v_in_s = 0.4
	mc_proxy._sensed_stall_contact_s = 0.1
	mc_proxy._mlog_last_wall_tof.clear()
	mc_proxy._vmap.clusters.clear()
	var veh_hit: Array[Dictionary] = [{"range_in": 1.0, "is_vehicle": true, "dropped": false}]
	var wall_hit: Array[Dictionary] = [{"range_in": 0.5, "is_vehicle": false, "dropped": false}]
	var no_hits: Array[Dictionary] = []
	t.assert_eq(mc_proxy._compute_zero_oracle_contact_proxy(veh_hit, 0.5, 0.05), Vector2i(0, 1), "Wave 0: proxy reports vehicle contact for <=1.25 in vehicle-classified hit")
	t.assert_near(mc_proxy._sensed_contact_cooldown_s, 1.5, 1e-6, "Wave 0: vehicle contact proxy arms 1.5 s sensed contact cooldown")
	var wall_res := mc_proxy._compute_zero_oracle_contact_proxy(wall_hit, 0.5, 0.05)
	t.assert_eq(wall_res, Vector2i(1, 0), "Wave 0: proxy reports wall-only contact for near wall hit with empty VehicleMap")
	t.assert_eq(wall_res.y, 0, "Wave 0: wall proxy does not arm vehicle contact")
	mc_proxy._sensed_contact_cooldown_s = 0.6
	mc_proxy._compute_zero_oracle_contact_proxy(no_hits, 0.5, 0.1)
	t.assert_near(mc_proxy._sensed_contact_cooldown_s, 0.5, 1e-6, "Wave 0: sensed contact cooldown decays by dt without hits")

	# 2c. Empty plush obstacle list clears both plush polygon cache signatures
	var mc_cache := MissionController.new()
	mc_cache.reset(world, cfg, lay, {"controller_mode": "sensed_recovery", "catalog": catalog})
	var one_plush: Array = [{"cx_in": 55.0, "cy_in": 16.5, "yaw_rad": 0.0, "length_in": 4.0, "width_in": 4.0}]
	var warm_pair: Dictionary = mc_cache._get_cached_plush_polys_pair(one_plush)
	t.assert_false((warm_pair["valid"] as Array).is_empty(), "Wave 0: plush poly cache warms from one obstacle")
	mc_cache._cached_cam_plush_sig = mc_cache._cached_plush_sig.duplicate()
	t.assert_false(mc_cache._cached_cam_plush_sig.is_empty(), "Wave 0: camera plush signature seeded before clearing")
	mc_cache._get_cached_plush_polys_pair([] as Array)
	t.assert_true(mc_cache._cached_plush_sig.is_empty(), "Wave 0: empty obstacle list clears _cached_plush_sig")
	t.assert_true(mc_cache._cached_cam_plush_sig.is_empty(), "Wave 0: empty obstacle list clears _cached_cam_plush_sig")

	# 3. Ground-truth contact & velocity poisoning changes 0 zero-oracle EKF/controller/RL outputs when encoder_delta & gyro_rad_s match
	var mc_c1 := MissionController.new()
	var mc_c2 := MissionController.new()
	var zo_opts := {
		"controller_mode": "rl_single_plush_policy",
		"sensed_rl_enabled": true,
		"contact_aware_lanes": true,
		"pit_align_entry": true,
		"catalog": catalog,
	}
	mc_c1.reset(world, cfg, lay, zo_opts)
	mc_c2.reset(world, cfg, lay, zo_opts)
	var base_st := {
		"pose_in": Vector3(50.0, 16.5, 0.0),
		"v_in_s": 8.0,
		"w_rad_s": 0.1,
		"encoder_delta": Vector2(45.0, 47.0),
		"gyro_rad_s": 0.1,
		"wall_contact": false,
		"vehicle_contact": false,
		"flag_up": true,
		"phase_override": "LAP",
		"sim_time_s": 5.0,
	}
	var pois_st := base_st.duplicate(true)
	pois_st["v_in_s"] = 99.0
	pois_st["w_rad_s"] = -12.0
	pois_st["wall_contact"] = true
	pois_st["vehicle_contact"] = true
	var o1 := mc_c1.step(base_st, 0.05)
	var o2 := mc_c2.step(pois_st, 0.05)
	t.assert_near(float(o1["v_cmd"]), float(o2["v_cmd"]), 1e-6, "Wave 0: zero-oracle RL v_cmd invariant to poisoned ground-truth v/w/wall_contact/vehicle_contact")
	t.assert_near(float(o1["w_cmd"]), float(o2["w_cmd"]), 1e-6, "Wave 0: zero-oracle RL w_cmd invariant to poisoned ground-truth v/w/wall_contact/vehicle_contact")
	t.assert_near((o1["ekf_pose_in"] as Vector3).distance_to(o2["ekf_pose_in"] as Vector3), 0.0, 1e-6, "Wave 0: zero-oracle EKF pose invariant to poisoned ground-truth contacts/velocities")

	# 3b. Non-fast counters equal the payload sizes they describe
	t.assert_eq(int(o1["events_count"]), (o1["events"] as Dictionary).size(), "Wave 0: events_count equals events payload size")
	t.assert_eq(int(o1["band_crossings_count"]), (o1["band_crossings"] as Array).size(), "Wave 0: band_crossings_count equals band_crossings payload size")
	t.assert_eq(int(o1["events_live_count"]), (o1["events"] as Dictionary).size(), "Wave 0: non-fast events_live_count equals events payload size")
	t.assert_eq(int(o1["band_crossings_live_count"]), (o1["band_crossings"] as Array).size(), "Wave 0: non-fast band_crossings_live_count equals band_crossings payload size")
	t.assert_eq(int(o1["clearance_margins_count"]), (o1["clearance_margins"] as Dictionary).size(), "Wave 0: clearance_margins_count equals clearance_margins payload size")
	t.assert_eq(int(o1["zero_oracle_audit_count"]), (o1["zero_oracle_audit"] as Dictionary).size(), "Wave 0: zero_oracle_audit_count equals zero_oracle_audit payload size")
	t.assert_eq(int(o1["plush_obstacles_live_count"]), (o1["plush_obstacles_live"] as Array).size(), "Wave 0: plush_obstacles_live_count equals plush_obstacles_live payload size")

	# 3c. fast_eval_mode suppresses diagnostic payloads and zeroes their counts while real-source counts stay exact
	var mc_fdiag := MissionController.new()
	mc_fdiag.reset(world, cfg, lay, {"fast_eval_mode": true, "catalog": catalog})
	var out_fdiag := mc_fdiag.step(base_st, 0.05)
	t.assert_true(bool(out_fdiag.get("diag_suppressed", false)), "Wave 0: fast_eval_mode marks diag_suppressed")
	t.assert_true((out_fdiag.get("events", null) as Dictionary).is_empty(), "Wave 0: fast_eval_mode returns empty events payload")
	t.assert_true((out_fdiag.get("band_crossings", null) as Array).is_empty(), "Wave 0: fast_eval_mode returns empty band_crossings payload")
	t.assert_true((out_fdiag.get("clearance_margins", null) as Dictionary).is_empty(), "Wave 0: fast_eval_mode returns empty clearance_margins payload")
	t.assert_true((out_fdiag.get("zero_oracle_audit", null) as Dictionary).is_empty(), "Wave 0: fast_eval_mode returns empty zero_oracle_audit payload")
	t.assert_true((out_fdiag.get("plush_obstacles_live", null) as Array).is_empty(), "Wave 0: fast_eval_mode returns empty plush_obstacles_live payload")
	t.assert_eq(int(out_fdiag.get("clearance_margins_count", -1)), 0, "Wave 0: fast_eval_mode zeroes clearance_margins_count")
	t.assert_eq(int(out_fdiag.get("zero_oracle_audit_count", -1)), 0, "Wave 0: fast_eval_mode zeroes zero_oracle_audit_count")
	t.assert_eq(int(out_fdiag.get("plush_obstacles_live_count", -1)), 0, "Wave 0: fast_eval_mode zeroes plush_obstacles_live_count")
	# Suppressed counters follow their (empty) payload sizes and hit exactly 0 ...
	t.assert_eq(int(out_fdiag.get("events_count", -1)), (out_fdiag.get("events", null) as Dictionary).size(), "Wave 0: fast_eval_mode events_count equals suppressed events payload size")
	t.assert_eq(int(out_fdiag.get("band_crossings_count", -1)), (out_fdiag.get("band_crossings", null) as Array).size(), "Wave 0: fast_eval_mode band_crossings_count equals suppressed band_crossings payload size")
	t.assert_eq(int(out_fdiag.get("events_count", -1)), 0, "Wave 0: fast_eval_mode zeroes events_count")
	t.assert_eq(int(out_fdiag.get("band_crossings_count", -1)), 0, "Wave 0: fast_eval_mode zeroes band_crossings_count")
	# ... while live counters still expose the real backing sources
	t.assert_eq(int(out_fdiag.get("events_live_count", -1)), mc_fdiag._events.size(), "Wave 0: fast_eval_mode events_live_count equals live events source size")
	t.assert_eq(int(out_fdiag.get("band_crossings_live_count", -1)), mc_fdiag._band_crossings.size(), "Wave 0: fast_eval_mode band_crossings_live_count equals live band_crossings source size")
	t.assert_eq(int(out_fdiag.get("tof_hits_count", -1)), (out_fdiag.get("tof_hits", null) as Array).size(), "Wave 0: fast_eval_mode tof_hits_count equals tof_hits payload size")
	t.assert_eq(int(out_fdiag.get("sensed_vehicles_count", -1)), (out_fdiag.get("sensed_vehicles", null) as Array).size(), "Wave 0: fast_eval_mode sensed_vehicles_count equals sensed_vehicles payload size")
	t.assert_true(o1.has("box_source"), "Wave 0: invariant step result carries box_source")

	# 4. Wrong-box referee scoring across all 3 sites (world.assigned_box = 1, robot guessed _resolved_box = 2)
	var mc_ref := MissionController.new()
	mc_ref.reset(world, cfg, lay, {
		"controller_mode": "sensed_recovery",
		"physical_exchange": true,
		"contact_aware_lanes": true,
		"pit_align_entry": true,
		"catalog": catalog,
	})
	# 4a. Resolution provenance: zero-oracle falls back to neutral Box 2, non-zero-oracle trusts world.assigned_box
	mc_ref._box_source = ""
	mc_ref._resolve_box()
	t.assert_eq(mc_ref._box_source, "zero_oracle_default", "Wave 0: empty _box_source resolves to zero_oracle_default under zero-oracle mode")
	t.assert_eq(mc_ref._resolved_box, 2, "Wave 0: zero_oracle_default pins the neutral Box 2")
	var mc_nonzo := MissionController.new()
	mc_nonzo.reset(world, cfg, lay, {"controller_mode": "classical", "catalog": catalog})
	mc_nonzo._box_source = ""
	mc_nonzo._resolve_box()
	t.assert_eq(mc_nonzo._box_source, "world", "Wave 0: non-zero-oracle empty _box_source resolves to world")
	t.assert_eq(mc_nonzo._resolved_box, world.assigned_box, "Wave 0: world resolution adopts world.assigned_box")
	var facade := MainExportFacade.new()
	if t.tree == null or t.tree.root == null:
		t.assert_true(false, "Wave 0: SceneTree root required for minimap provenance test")
	else:
		var main_scn := load("res://scenes/main.tscn") as PackedScene
		t.assert_not_null(main_scn, "Wave 0: main.tscn loads for minimap provenance test")
		if main_scn != null:
			var m := main_scn.instantiate()
			t.tree.root.add_child(m)
			m._last_mission_out["box_source"] = mc_nonzo._box_source
			m._last_mission_out["assigned_box"] = mc_nonzo._resolved_box
			var mm := facade.build_minimap_data(m)
			t.assert_true(mm.has("box_source"), "Wave 0: minimap data carries box_source provenance")
			t.assert_eq(str(mm.get("box_source", "")), "world", "Wave 0: minimap box_source mirrors the world resolution source")
			t.assert_eq(int(mm.get("assigned_box", 0)), world.assigned_box, "Wave 0: minimap assigned_box mirrors the resolved world box")
			t.tree.root.remove_child(m)
			m.free()
	mc_ref._resolved_box = 2
	mc_ref._box_source = "fallback"
	mc_ref._laps = 2
	var box2_center := Vector2(7.0, 24.0)
	mc_ref._update_physical_tires({
		"red_tire_carried": false,
		"red_tire_pos_in": box2_center,
		"blue_tire_carried": true,
		"blue_tire_source_box": 2,
	}, Vector3(7.0, 24.0, PI))
	var sc_wrong_exch := mc_ref.compute_score()
	t.assert_eq(mc_ref._exchange_sm.red_drop_location, "other_box", "Wave 0: wrong-box red drop scored as other_box against world.assigned_box=1")
	t.assert_eq(int(sc_wrong_exch["red_drop_pts"]), 12, "Wave 0: wrong-box red drop awards +12 (not +25)")
	t.assert_eq(mc_ref._exchange_sm.blue_source_location, "other_box", "Wave 0: wrong-box blue pickup scored as other_box against world.assigned_box=1")
	t.assert_eq(int(sc_wrong_exch["blue_pickup_pts"]), 20, "Wave 0: wrong-box blue pickup awards +20 (not +40)")

	# Wrong-box PARK: robot parks cleanly inside Box 2 while true world.assigned_box == 1 -> 0% overlap, +0 park_pts
	mc_ref._phase = "PARK"
	mc_ref._laps = 3
	mc_ref._pit_stage = "enter"
	mc_ref._route_done = true
	mc_ref._ekf.init_pose(Vector3(7.0, 24.0, PI), 0.1, 0.01, 0.01)
	mc_ref.step({
		"pose_in": Vector3(7.0, 24.0, PI),
		"v_in_s": 0.0,
		"w_rad_s": 0.0,
		"encoder_delta": Vector2.ZERO,
		"gyro_rad_s": 0.0,
		"flag_up": true,
		"sim_time_s": 80.0,
	}, 1.0 / 120.0)
	var sc_wrong_park := mc_ref.compute_score()
	t.assert_eq(mc_ref._phase, "DONE", "Wave 0: zero-oracle robot unaware of wrong box finishes PARK -> DONE inside guessed Box 2")
	t.assert_false(mc_ref._parked, "Wave 0: wrong-box PARK sets _parked = false against world.assigned_box=1")
	t.assert_near(float(sc_wrong_park["park_overlap_frac"]), 0.0, 1e-6, "Wave 0: wrong-box PARK records 0% overlap with assigned Box 1")
	t.assert_eq(int(sc_wrong_park["final_parking_pts"]), 0, "Wave 0: wrong-box PARK awards +0 pts")

	# Surrogate oracle-free wrong-box blue pickup also scores other_box (+20, not +40)
	var sm_wrong := MissionExchangeSm.new()
	sm_wrong.configure(world, cfg, {
		"physical_exchange": true,
		"pit_align_entry": true,
		"attempt_exchange": true,
		"resolved_box": 2,
	})
	sm_wrong.reset_state(Vector2(19.479, 39.0))
	sm_wrong.exchange_started_s = 10.0
	sm_wrong.exchange_attempt = 1
	sm_wrong.exchange_subphase = "lift_blue"
	sm_wrong.step_exchange_machine({
		"state": {"blue_tire_source_box": 2},
		"sensed_pose_in": Vector3(8.5, 22.0, PI),
		"lift_m": 0.042,
		"gate_open": 0.0,
		"t_s": 12.0,
		"phase": "EXCHANGE",
		"oracle_free": true,
		"live_physics": false,
		"pit_fixture_enabled": true,
		"surrogate_intake_ok": true,
	}, 0.05)
	t.assert_eq(sm_wrong.blue_source_location, "other_box", "Wave 0: surrogate wrong-box blue pickup scored as other_box against world.assigned_box=1")


func _test_v12_wave2_pit_route_rebuild_qa02_park_and_mandrel(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	t.assert_not_null(catalog, "catalog loads for Wave 2 pit-route/QA02/park tests")
	if catalog == null:
		return
	var world := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 101, "single_plush", {"apriltag_mount_variant": "west_wall"})
	var cfg := RobotConfig.default_config(catalog)
	t.assert_not_null(world, "world builds for Wave 2 tests")
	t.assert_not_null(cfg, "cfg builds for Wave 2 tests")
	if world == null or cfg == null:
		return
	world.assigned_box = 3
	var lay := ArenaLayoutModel.from_world(world)

	# 1. QA02 west_wall: zero-oracle starts with neutral Box 2 routes, then accumulates votes during TO_PIT,
	#    locks Box 3, rebuilds TO_PIT / EXIT_PIT / PARK routes, and resets _pit_stage to approach.
	var mc := MissionController.new()
	mc.reset(world, cfg, lay, {
		"controller_mode": "sensed_recovery",
		"physical_exchange": true,
		"contact_aware_lanes": true,
		"pit_align_entry": true,
		"catalog": catalog,
	})
	t.assert_eq(mc._resolved_box, 2, "Wave 2: zero-oracle initializes to neutral Box 2")
	var init_park_pts: PackedVector2Array = (mc._routes["PARK"] as MissionController.RoutePath).pts
	t.assert_near(init_park_pts[init_park_pts.size() - 1].y, 24.0, 0.5, "Wave 2: initial neutral PARK route targets Box 2 (y=24)")

	mc._phase = "TO_PIT"
	mc._box_source = "fallback"
	mc._set_route_for_phase("TO_PIT")
	mc._pit_stage = "to_corner"
	# Position in pit lane facing north (+90 deg) looking at west_wall tag (1.1, 39.0)
	var look_pose := Vector3(16.6, 12.0, PI * 0.5)
	mc._ekf.init_pose(look_pose, 0.1, 0.01, 0.01)
	for ti in range(5):
		mc.step({
			"pose_in": look_pose,
			"v_in_s": 0.0,
			"w_rad_s": 0.0,
			"encoder_delta": Vector2.ZERO,
			"gyro_rad_s": 0.0,
			"flag_up": true,
			"sim_time_s": 40.0 + float(ti) * (1.0 / 120.0),
		}, 1.0 / 120.0)
	t.assert_eq(mc._box_source, "tag", "Wave 2: QA02 west_wall AprilTag locks during TO_PIT")
	t.assert_eq(mc._resolved_box, 3, "Wave 2: QA02 west_wall resolves true assigned Box 3 during TO_PIT")
	var new_park_pts: PackedVector2Array = (mc._routes["PARK"] as MissionController.RoutePath).pts
	t.assert_near(new_park_pts[new_park_pts.size() - 1].y, 39.0, 0.5, "Wave 2: _resolve_box rebuilds PARK route for Box 3 (y=39)")
	var new_topit_pts: PackedVector2Array = (mc._routes["TO_PIT"] as MissionController.RoutePath).pts
	t.assert_near(new_topit_pts[new_topit_pts.size() - 1].y, 39.0, 0.5, "Wave 2: _resolve_box rebuilds TO_PIT route for Box 3 (y=39)")

	# 2. PARK opens intake gate when not carrying blue/red (e.g. bailed out), closes when carrying blue
	mc._phase = "PARK"
	mc._blue_tire_carried = false
	mc._red_tire_carried = false
	var cmd_open := mc._compute_command({}, Vector3(16.6, 39.0, PI), 0.0, 0.0, 0.045, 0.0, 1.0 / 120.0)
	t.assert_near(float(cmd_open["gate_target_open"]), 1.0, 1e-6, "Wave 2: PARK opens intake gate when not carrying blue/red tire")
	mc._blue_tire_carried = true
	var cmd_closed := mc._compute_command({}, Vector3(16.6, 39.0, PI), 0.0, 0.0, 0.045, 0.0, 1.0 / 120.0)
	t.assert_near(float(cmd_closed["gate_target_open"]), 0.0, 1e-6, "Wave 2: PARK keeps intake gate closed while carrying blue tire")

	# 3. _zero_oracle_park_tof_check derives wall_x0 from _world.walls_inner_in and handles 20-deg I2C west-wall clip in Box 3
	var w_thick := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.5, 100, "single_plush")
	t.assert_not_null(w_thick, "thick-wall world builds for Wave 2 park ToF check")
	if w_thick != null:
		w_thick.assigned_box = 3
		var mc_t := MissionController.new()
		var hw_i2c := HardwareNoiseProfile.sample_realization("nominal", 100, {"realistic_i2c_tof": true})
		mc_t.reset(w_thick, cfg, ArenaLayoutModel.from_world(w_thick), {
			"controller_mode": "sensed_recovery",
			"physical_exchange": true,
			"contact_aware_lanes": true,
			"pit_align_entry": true,
			"hardware_noise": hw_i2c,
			"catalog": catalog,
		})
		mc_t._resolved_box = 3
		mc_t._box_source = "tag"
		var p_b3 := Vector3(6.7, 40.0, PI)
		mc_t._ekf.init_pose(p_b3, 0.1, 0.01, 0.01)
		# Front ToF = 6.7 - 1.5 - 5.0 = 0.2 in; near north wall = 46.5 - 40.0 - 5.0 = 1.5 in;
		# far south ray clips west wall at d_west_clip = (6.7 - 1.5) / sin(10 deg) = 29.95 in (y_from_south = 36.45, > 3.0 in off from 40.0)
		mc_t._last_tof_hits = [{"ray": 0, "origin_local_in": Vector2(5.0, 0.0), "angle_local_rad": 0.0, "range_in": 0.2, "is_vehicle": false, "dropped": false}]
		mc_t._last_sensed_tof_hits.clear()
		mc_t._mlog_last_wall_tof = [0.4, 0.4, 29.9, 1.5]
		var pchk := mc_t._zero_oracle_park_tof_check(p_b3)
		t.assert_near(float(pchk["wall_x0"]), 1.5, 1e-4, "Wave 2: _zero_oracle_park_tof_check reads wall_x0=1.5 from _world.walls_inner_in")
		t.assert_near(float(pchk["x_sensed"]), 6.7, 0.05, "Wave 2: x_sensed matches wall_x0 + front_origin_x + front_tof")
		t.assert_true(bool(pchk["has_y"]), "Wave 2: 20-deg I2C west-wall clip mitigation yields valid has_y in Box 3")
		t.assert_near(float(pchk["y_sensed"]), 40.0, 0.1, "Wave 2: unclipped north-wall ray yields accurate y_sensed=40.0 in Box 3")

	# 4. bore_mandrel_fork Box-3 drop_y safely capped clear of north wall
	var cfg_m := cfg.clone()
	cfg_m.apply_patch({"mechanism_id": "bore_mandrel_fork"})
	var sm_m := MissionExchangeSm.new()
	sm_m.configure(world, cfg_m, {"physical_exchange": true, "pit_align_entry": true, "attempt_exchange": true, "resolved_box": 3})
	var cg_b3 := sm_m.pit_corner_and_goal("TO_PIT")
	var drop_y_b3 := (cg_b3[1] as Vector2).y
	t.assert_true(drop_y_b3 <= 41.26, "Wave 2: bore_mandrel_fork Box-3 drop_y capped <= wall_y1 - half_w - 0.75 (got %.2f)" % drop_y_b3)


func _test_v12_wave3_exchange_pit_replan_and_enforced_watchdog(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	t.assert_not_null(catalog, "Wave 3: catalog loads")
	if catalog == null:
		return
	var world := RulesetWorld.build(catalog, "world-ccw-line-sq-enf-align", "cad_1x1", 1.0, 105, "single_plush")
	var cfg := RobotConfig.default_config(catalog)
	t.assert_not_null(world, "Wave 3: enforced world builds")
	t.assert_not_null(cfg, "Wave 3: default cfg builds")
	if world == null or cfg == null:
		return

	# 1. Exchange stage_blue backs straight out to x >= 16.5 before lateral turn; drive_to_pit_corner backs out of narrow box
	var sm := MissionExchangeSm.new()
	sm.configure(world, cfg, {"physical_exchange": true, "pit_align_entry": true, "attempt_exchange": true, "resolved_box": 2})
	sm.reset_state(Vector2(19.479, 39.0))
	sm.exchange_subphase = "stage_blue"
	var cmd_st := sm.exchange_subphase_command({"sensed_pose_in": Vector3(15.4, 25.5, PI), "oracle_free": true, "live_physics": true, "resolved_box": 2})
	t.assert_lt(float(cmd_st.get("v_cmd", 0.0)), -0.20, "Wave 3: stage_blue backs straight out before lateral turn when x < 16.35")
	t.assert_lt(absf(float(cmd_st.get("w_cmd", 1.0))), 0.15, "Wave 3: stage_blue holds straight heading PI during pre-stage backoff")
	var cmd_box := sm.drive_to_pit_corner(Vector3(9.5, 37.0, PI), Vector2(16.6, 37.0), 0.045, 1.0)
	t.assert_lt(float(cmd_box.get("v_cmd", 0.0)), -0.20, "Wave 3: drive_to_pit_corner backs straight out instead of 180-deg spin inside 12-in pit box")

	# 2. Sustained tine_touch (>= 0.25 s, !gate_touch) closes gate in align_blue even when sensed pose is >4 in from nominal CAD target; gate_touch resets timer
	sm.exchange_started_s = 49.0
	sm.exchange_subphase = "align_blue"
	sm.subphase_t = 0.0
	sm.align_tine_touch_s = 0.0
	for _i in range(4):
		sm.step_exchange_machine({
			"state": {}, "sensed_pose_in": Vector3(11.5, 22.0, PI), "lift_m": 0.0, "gate_open": 1.0,
			"t_s": 50.0, "sim_v_in_s": 0.5, "phase": "EXCHANGE", "tine_touch": true, "gate_touch": false,
			"oracle_free": true, "live_physics": true,
		}, 0.05)
	t.assert_eq(sm.exchange_subphase, "align_blue", "Wave 3: align_blue does not close prematurely at 0.20s sustained tine_touch")
	sm.step_exchange_machine({
		"state": {}, "sensed_pose_in": Vector3(11.5, 22.0, PI), "lift_m": 0.0, "gate_open": 1.0,
		"t_s": 50.25, "sim_v_in_s": 0.5, "phase": "EXCHANGE", "tine_touch": true, "gate_touch": true,
		"oracle_free": true, "live_physics": true,
	}, 0.05)
	t.assert_near(sm.align_tine_touch_s, 0.0, 1e-6, "Wave 3: gate_touch resets sustained align_tine_touch_s timer")
	for _j in range(6):
		sm.step_exchange_machine({
			"state": {}, "sensed_pose_in": Vector3(11.5, 22.0, PI), "lift_m": 0.0, "gate_open": 1.0,
			"t_s": 50.5, "sim_v_in_s": 0.5, "phase": "EXCHANGE", "tine_touch": true, "gate_touch": false,
			"oracle_free": true, "live_physics": true,
		}, 0.05)
	t.assert_eq(sm.exchange_subphase, "close_gate", "Wave 3: sustained tine_touch >= 0.25s without gate_touch transitions align_blue -> close_gate")

	# 3. Dynamic pit replanning cooldown + version check, and lane_flip_ids 2-interval selection
	var rp := MissionRoutePlanner.new()
	var w_adv := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100, "single_plush")
	t.assert_not_null(w_adv, "Wave 3: adv world builds for route planner test")
	if w_adv != null:
		rp.configure(w_adv, cfg, ArenaLayoutModel.from_world(w_adv), {"controller_mode": "sensed_recovery", "contact_aware_lanes": true, "pit_align_entry": true})
		rp.reset_state()
		t.assert_true(rp.should_dynamic_replan_pit("TO_PIT", Vector3(34.0, 20.0, -1.5), 1, 10.0), "Wave 3: initial TO_PIT triggers dynamic pit replan")
		rp.to_pit_replanned = true
		rp.last_pit_replan_t = 10.0
		rp.last_pit_replan_vmap_ver = 1
		t.assert_false(rp.should_dynamic_replan_pit("TO_PIT", Vector3(30.0, 14.0, -2.5), 2, 10.4), "Wave 3: dynamic pit replan obeys 0.80s cooldown")
		t.assert_false(rp.should_dynamic_replan_pit("TO_PIT", Vector3(30.0, 14.0, -2.5), 1, 11.2), "Wave 3: dynamic pit replan skips unchanged VehicleMap version")
		t.assert_true(rp.should_dynamic_replan_pit("TO_PIT", Vector3(30.0, 14.0, -2.5), 2, 11.0), "Wave 3: dynamic pit replan fires after >=0.80s when VehicleMap updates")
		# Obstacle centered in middle of low corridor (cy=12.5, width=4.0) leaves two free intervals (below & above)
		var mid_obs := [{"id": "flip_test", "kind": "plush_guide", "cx_in": 60.0, "cy_in": 12.6, "yaw_rad": 0.0, "length_in": 4.0, "width_in": 2.0}]
		var sp_norm := rp.build_spans("low", mid_obs, 44.0, 80.0, 8.5, 0.0)
		rp.lane_flip_ids["flip_test"] = true
		var sp_flip := rp.build_spans("low", mid_obs, 44.0, 80.0, 8.5, 0.0)
		t.assert_eq(sp_norm.size(), 1, "Wave 3: build_spans returns 1 span before flip")
		t.assert_eq(sp_flip.size(), 1, "Wave 3: build_spans returns 1 span after flip")
		t.assert_true(absf(float(sp_norm[0]["y"]) - float(sp_flip[0]["y"])) > 4.0, "Wave 3: lane_flip_ids switches to alternate free interval when free_ivs.size() >= 2")

	# 4. Enforced-lane MissionWatchdog steers tail away from stripe and clamps stripe-approaching reverse w
	var wd := MissionWatchdog.new()
	wd.reset(Vector3(60.0, 9.2, 0.0), 0.0)
	wd._enforced_lanes_active = true
	wd.recovery_phase = "reverse"
	wd.recovery_v = -0.45
	wd.recovery_w = -0.60  # CW while heading +X south of y=11.98 would drive tail north across stripe
	var rcmd := wd.get_recovery_command(Vector3(60.0, 9.2, 0.0), Vector2(70.0, 9.2), 0.0, 0.0)
	t.assert_near(float(rcmd.get("w_cmd", -1.0)), 0.0, 1e-6, "Wave 3: enforced-lane reverse clamps stripe-approaching w_cmd to 0.0")
	wd.recovery_w = 0.60  # CCW steers tail south away from y=11.98 -> allowed
	var rcmd_ok := wd.get_recovery_command(Vector3(60.0, 9.2, 0.0), Vector2(70.0, 9.2), 0.0, 0.0)
	t.assert_near(float(rcmd_ok.get("w_cmd", 0.0)), 0.60, 1e-6, "Wave 3: enforced-lane reverse preserves stripe-avoiding w_cmd")


func _test_v12_wave5_share_url_aliases_and_bare_mandrel_profile(t: TestHarness) -> void:
	if t.tree == null or t.tree.root == null:
		t.assert_true(false, "Wave 5: SceneTree root required for Share-URL alias test")
		return
	var facade := MainExportFacade.new()
	var main_scn := load("res://scenes/main.tscn") as PackedScene
	t.assert_not_null(main_scn, "Wave 5: main.tscn loads for Share-URL alias test")
	if main_scn == null:
		return
	var m := main_scn.instantiate()
	t.tree.root.add_child(m)
	# Apply backward-compatible Share-URL aliases (qa08, i2c, pico2, tire_mass, quadrant_mode, rl_obs, pit_rails, motor_cal) + profile=bare_mandrel_202
	var parsed := facade.parse_query_string("profile=bare_mandrel_202&qa08=flag_lower&i2c=1&pico2=1&tire_mass=110.0&quadrant_mode=sixteen_from_wall&rl_obs=1&pit_rails=0&motor_cal=180.0")
	m.set_pit_fixture_enabled(true)
	var res := facade.apply_url_params(m, parsed)
	t.assert_true(bool(res.get("ok", false)), "Wave 5: apply_url_params accepts alias query cleanly")
	t.assert_eq(m._robot_cfg.mechanism_id, "bore_mandrel_fork", "Wave 5: profile=bare_mandrel_202 sets mechanism_id=bore_mandrel_fork")
	t.assert_near(m._robot_cfg.track_mm, 202.0, 1e-3, "Wave 5: profile=bare_mandrel_202 sets track_mm=202.0")
	t.assert_eq(m._start_trigger_mode, "flag_lower", "Wave 5: qa08=flag_lower alias sets start_trigger_mode")
	t.assert_true(bool(m._realistic_i2c_tof), "Wave 5: i2c=1 alias enables realistic_i2c_tof")
	t.assert_true(bool(m._pico2_firmware_loop_enabled), "Wave 5: pico2=1 alias enables pico2_firmware_loop_enabled")
	t.assert_near(float(m._tire_mass_g), 110.0, 1e-3, "Wave 5: tire_mass=110.0 alias sets tire_mass_g")
	t.assert_eq(m._quadrant_reading_mode, "sixteen_from_wall", "Wave 5: quadrant_mode=sixteen_from_wall alias sets quadrant reading mode")
	t.assert_true(bool(m._sensed_rl_enabled), "Wave 5: rl_obs=1 alias enables sensed_rl_enabled")
	t.assert_false(bool(m._pit_fixture_enabled), "Wave 5: pit_rails=0 alias clears a pre-enabled pit fixture")
	t.assert_near(float(m._robot_cfg.motor_no_load_rpm), 180.0, 1e-3, "Wave 5: motor_cal=180.0 alias sets motor_no_load_rpm")
	t.assert_true((res["applied"] as Array).has("motor_cal=180.0"), "Wave 5: alias query receipts supplied motor_cal key")
	# Alias alone applies and receipts the alias key
	m.set_pit_fixture_enabled(true)
	var pf_res := facade.apply_url_params(m, {"pit_rails": "0"})
	t.assert_false(bool(m._pit_fixture_enabled), "Wave 5: pit_rails=0 alone clears a pre-enabled pit fixture")
	t.assert_true((pf_res["applied"] as Array).has("pit_rails=0"), "Wave 5: pit_rails=0 alone receipts the alias key")
	var res2 := facade.apply_url_params(m, {"rl_obs": "2"})
	t.assert_true((res2["ignored"] as Array).has("rl_obs"), "Wave 5: invalid rl_obs value ignores the alias key")
	# Canonical keys outrank aliases when both are supplied
	var prec_pf := facade.apply_url_params(m, {"pit_fixture": "1", "pit_rails": "0"})
	t.assert_true(bool(m._pit_fixture_enabled), "Wave 5: canonical pit_fixture=1 outranks pit_rails=0")
	t.assert_true((prec_pf["applied"] as Array).has("pit_fixture=1"), "Wave 5: canonical pit_fixture receipts supplied canonical key")
	var prec_mr := facade.apply_url_params(m, {"motor_rpm": "200.0", "motor_cal": "180.0"})
	t.assert_near(float(m._robot_cfg.motor_no_load_rpm), 200.0, 1e-3, "Wave 5: canonical motor_rpm=200.0 outranks motor_cal=180.0")
	t.assert_true((prec_mr["applied"] as Array).has("motor_rpm=200.0"), "Wave 5: canonical motor_rpm receipts supplied canonical key")
	# Blank canonical keys fall back to their alias and receipt the alias key
	var fb_mrpm := facade.apply_url_params(m, {"motor_rpm": "", "motor_cal": "180"})
	t.assert_near(float(m._robot_cfg.motor_no_load_rpm), 180.0, 1e-3, "Wave 5: blank motor_rpm falls back to motor_cal=180")
	t.assert_true((fb_mrpm["applied"] as Array).has("motor_cal=180"), "Wave 5: blank motor_rpm receipts the motor_cal fallback as motor_cal=180")
	m.set_start_trigger_mode("flag_raise")
	var fb_qa08 := facade.apply_url_params(m, {"qa08": "flag_lower"})
	t.assert_eq(m._start_trigger_mode, "flag_lower", "Wave 5: qa08=flag_lower alone sets start_trigger_mode")
	t.assert_true((fb_qa08["applied"] as Array).has("qa08=flag_lower"), "Wave 5: qa08=flag_lower alone receipts the alias key")
	facade.apply_url_params(m, {"i2c_tof": "0"})
	t.assert_false(bool(m._realistic_i2c_tof), "Wave 5: canonical i2c_tof=0 disables realistic_i2c_tof before the fallback case")
	var fb_i2c := facade.apply_url_params(m, {"i2c_tof": "", "i2c": "1"})
	t.assert_true(bool(m._realistic_i2c_tof), "Wave 5: blank i2c_tof falls back to i2c=1")
	t.assert_true((fb_i2c["applied"] as Array).has("i2c=1"), "Wave 5: blank i2c_tof receipts the i2c fallback as i2c=1")
	var inv_both := facade.apply_url_params(m, {"start_trigger": "bogus", "qa08": "nope"})
	t.assert_true((inv_both["ignored"] as Array).has("start_trigger"), "Wave 5: invalid start_trigger plus invalid qa08 ignores start_trigger")
	t.assert_true((inv_both["ignored"] as Array).has("qa08"), "Wave 5: invalid start_trigger plus invalid qa08 ignores qa08")
	facade.apply_url_params(m, {"motor_rpm": "150.0"})
	t.assert_near(float(m._robot_cfg.motor_no_load_rpm), 150.0, 1e-3, "Wave 5: restoring stock motor_rpm keeps profile compaction deterministic")
	var built_q := facade.build_share_query(m)
	t.assert_contains(built_q, "profile=bare_mandrel_202", "Wave 5: build_share_query emits compact profile=bare_mandrel_202")
	t.assert_contains(built_q, "start_trigger=flag_lower", "Wave 5: build_share_query emits canonical start_trigger")
	t.assert_contains(built_q, "i2c_tof=1", "Wave 5: build_share_query emits canonical i2c_tof=1")
	t.assert_contains(built_q, "pico2_loop=1", "Wave 5: build_share_query emits canonical pico2_loop=1")
	t.assert_contains(built_q, "tire_mass_g=110.0", "Wave 5: build_share_query emits canonical tire_mass_g")
	facade.apply_url_params(m, {"start_trigger": "flag_raise"})
	t.assert_eq(m._start_trigger_mode, "flag_raise", "Wave 5: restoring start_trigger keeps later assertions deterministic")

	# bare_wedge_202 profile clears the pit fixture and auto-receipts pit_fixture=0
	m.set_pit_fixture_enabled(true)
	var wedge_res := facade.apply_url_params(m, {"profile": "bare_wedge_202"})
	t.assert_false(bool(m._pit_fixture_enabled), "Wave 5: profile=bare_wedge_202 clears a pre-enabled pit fixture")
	t.assert_eq(m._robot_cfg.mechanism_id, "beveled_wedge_roller_scoop", "Wave 5: profile=bare_wedge_202 sets mechanism_id=beveled_wedge_roller_scoop")
	t.assert_true((wedge_res["applied"] as Array).has("pit_fixture=0"), "Wave 5: profile=bare_wedge_202 auto-receipts pit_fixture=0")
	# An explicitly supplied pit_fixture wins: fixture ends true and only the canonical key is receipted
	m.set_pit_fixture_enabled(true)
	var wedge_canon := facade.apply_url_params(m, {"profile": "bare_wedge_202", "pit_fixture": "1"})
	t.assert_true(bool(m._pit_fixture_enabled), "Wave 5: pit_fixture=1 after profile=bare_wedge_202 leaves the fixture enabled")
	t.assert_true((wedge_canon["applied"] as Array).has("profile=bare_wedge_202"), "Wave 5: profile=bare_wedge_202 receipts the profile key")
	t.assert_true((wedge_canon["applied"] as Array).has("pit_fixture=1"), "Wave 5: explicit pit_fixture=1 wins and is receipted")
	t.assert_false((wedge_canon["applied"] as Array).has("pit_fixture=0"), "Wave 5: explicit pit_fixture=1 suppresses the auto pit_fixture=0 receipt")

	# Checkpoint symmetry: Pico 2 accumulator carry counters survive capture/restore round-trip
	var cp: Dictionary = MainReplayGhost._capture_full_checkpoint(m)
	var cp_mc: Dictionary = cp.get("mc", {}) as Dictionary
	var mc_w5: MissionController = m._mission
	t.assert_not_null(mc_w5, "Wave 5: mission exists for checkpoint symmetry test")
	if mc_w5 != null and not cp_mc.is_empty():
		mc_w5._pico2_accum_s = 0.05
		mc_w5._pico2_carry_enc = Vector2(1, 2)
		mc_w5._pico2_tick_count = 7
		mc_w5._pico2_prev_phase = "LAP"
		mc_w5._pico2_prev_rec_phase = "reverse"
		mc_w5._pico2_prev_exch_sub = "stage_blue"
		mc_w5._phase = "LAP"
		mc_w5._recovery_phase = mc_w5._pico2_prev_rec_phase if not mc_w5._pico2_prev_rec_phase.is_empty() else "normal"
		mc_w5._exchange_subphase = "stage_blue"
		cp = MainReplayGhost._capture_full_checkpoint(m)
		cp_mc = cp.get("mc", {}) as Dictionary
		t.assert_near(float(cp_mc.get("pico2_accum_s", -1.0)), 0.05, 1e-6, "Wave 5: checkpoint captures pico2_accum_s")
		t.assert_eq(cp_mc.get("pico2_carry_enc", Vector2.ZERO) as Vector2, Vector2(1, 2), "Wave 5: checkpoint captures pico2_carry_enc")
		t.assert_eq(int(cp_mc.get("pico2_tick_count", -1)), 7, "Wave 5: checkpoint captures pico2_tick_count")
		t.assert_eq(str(cp_mc.get("pico2_prev_phase", "")), "LAP", "Wave 5: checkpoint captures pico2_prev_phase")
		t.assert_eq(str(cp_mc.get("pico2_prev_rec_phase", "")), "reverse", "Wave 5: checkpoint captures pico2_prev_rec_phase")
		t.assert_eq(str(cp_mc.get("pico2_prev_exch_sub", "")), "stage_blue", "Wave 5: checkpoint captures pico2_prev_exch_sub")
		t.assert_eq(str((cp["wd"] as Dictionary).get("recovery_phase", "")), "reverse", "Wave 5: checkpoint wd context captures recovery_phase")
		t.assert_eq(str((cp["ex"] as Dictionary).get("exchange_subphase", "")), "stage_blue", "Wave 5: checkpoint ex context captures exchange_subphase")
		mc_w5._pico2_accum_s = 0.0
		mc_w5._pico2_carry_enc = Vector2.ZERO
		mc_w5._pico2_tick_count = 0
		mc_w5._pico2_prev_phase = ""
		mc_w5._pico2_prev_rec_phase = ""
		mc_w5._pico2_prev_exch_sub = ""
		MainReplayGhost._restore_full_checkpoint(m, cp)
		t.assert_near(mc_w5._pico2_accum_s, 0.05, 1e-6, "Wave 5: restore reapplies pico2_accum_s")
		t.assert_eq(mc_w5._pico2_carry_enc, Vector2(1, 2), "Wave 5: restore reapplies pico2_carry_enc")
		t.assert_eq(mc_w5._pico2_tick_count, 7, "Wave 5: restore reapplies pico2_tick_count")
		t.assert_eq(mc_w5._pico2_prev_phase, "LAP", "Wave 5: restore reapplies pico2_prev_phase")
		t.assert_eq(mc_w5._pico2_prev_rec_phase, "reverse", "Wave 5: restore reapplies pico2_prev_rec_phase")
		t.assert_eq(mc_w5._pico2_prev_exch_sub, "stage_blue", "Wave 5: restore reapplies pico2_prev_exch_sub")
		# Continuity: restoring then stepping in the same phase must not reset the accumulator
		mc_w5.step({
			"pose_in": Vector3(20.0, 24.0, 0.0),
			"v_in_s": 2.0,
			"w_rad_s": 0.0,
			"encoder_delta": Vector2(20, 20),
			"phase_override": "LAP",
			"sim_time_s": 1.0,
		}, 1.0 / 120.0)
		t.assert_eq(mc_w5._pico2_prev_phase, "LAP", "Wave 5: same-phase step does not reset pico2 transition state")
		t.assert_true(mc_w5._pico2_tick_count > 7, "Wave 5: same-phase step continues the pico2 accumulator past the restored tick count")
		# Backward compat: legacy checkpoints without pico2_prev_* keys fall back to the captured phase
		var cp_legacy: Dictionary = cp.duplicate(true)
		var mc_legacy: Dictionary = cp_legacy["mc"] as Dictionary
		mc_legacy.erase("pico2_prev_phase")
		mc_legacy.erase("pico2_prev_rec_phase")
		mc_legacy.erase("pico2_prev_exch_sub")
		mc_w5._pico2_prev_phase = "STALE"
		MainReplayGhost._restore_full_checkpoint(m, cp_legacy)
		t.assert_eq(mc_w5._pico2_prev_phase, str((cp["mc"] as Dictionary).get("phase", "")), "Wave 5: legacy restore falls back to captured phase for pico2_prev_phase")
		t.assert_eq(mc_w5._pico2_prev_phase, "LAP", "Wave 5: legacy backward-compat fallback resolves to the captured LAP phase")
		t.assert_eq(mc_w5._pico2_prev_rec_phase, str((cp["wd"] as Dictionary).get("recovery_phase", "")), "Wave 5: legacy restore falls back to captured watchdog recovery_phase")
		t.assert_eq(mc_w5._pico2_prev_rec_phase, "reverse", "Wave 5: legacy recovery_phase fallback resolves to the captured reverse")
		t.assert_eq(mc_w5._pico2_prev_exch_sub, str((cp["ex"] as Dictionary).get("exchange_subphase", "")), "Wave 5: legacy restore falls back to captured exchange_subphase")
		t.assert_eq(mc_w5._pico2_prev_exch_sub, "stage_blue", "Wave 5: legacy exchange_subphase fallback resolves to the captured stage_blue")
		mc_w5.step({
			"pose_in": Vector3(20.0, 24.0, 0.0),
			"v_in_s": 2.0,
			"w_rad_s": 0.0,
			"encoder_delta": Vector2(20, 20),
			"phase_override": "LAP",
			"sim_time_s": 1.0,
		}, 1.0 / 120.0)
		t.assert_eq(mc_w5._pico2_prev_phase, "LAP", "Wave 5: legacy-fallback step does not reset pico2 transition state")
		t.assert_true(mc_w5._pico2_tick_count > 7, "Wave 5: legacy-fallback step continues the pico2 accumulator past the restored tick count 7")
	# Last-mission-out rebuild: live counters, plush payload, and diagnostics/telemetry box_source parity
	m._mission._events = {"zone_enter": 2}
	m._mission._band_crossings = [{"band": "low"}] as Array[Dictionary]
	m._mission._sim_plush_live.clear()
	m._mission._sim_plush_live.append({"id": "live_plush_0", "cx_in": 20.0, "cy_in": 24.0})
	var rebuilt: Dictionary = MainReplayGhost._rebuild_last_mission_out(m, Vector3(20.0, 24.0, 0.0))
	t.assert_false(bool(rebuilt.get("diag_suppressed", true)), "Wave 5: rebuild reports diag_suppressed false")
	t.assert_eq(int(rebuilt.get("events_count", -1)), 1, "Wave 5: rebuild counts the one live event")
	t.assert_eq(int(rebuilt.get("events_live_count", -1)), 1, "Wave 5: rebuild live event count matches events")
	t.assert_eq(int(rebuilt.get("band_crossings_count", -1)), 1, "Wave 5: rebuild counts the one live band crossing")
	t.assert_eq(int(rebuilt.get("band_crossings_live_count", -1)), 1, "Wave 5: rebuild live band crossing count matches crossings")
	t.assert_eq(int(rebuilt.get("plush_obstacles_live_count", -1)), (rebuilt["plush_obstacles_live"] as Array).size(), "Wave 5: rebuild plush_obstacles_live_count matches payload size")
	t.assert_gt(float(rebuilt.get("plush_obstacles_live_count", 0)), 0.0, "Wave 5: rebuild carries the live plush obstacle payload")
	m._last_mission_out = rebuilt
	t.assert_eq(str(m.get_diagnostics()["box_source"]), str(rebuilt["box_source"]), "Wave 5: diagnostics box_source follows the rebuilt last mission out")
	var tel := facade.export_run_telemetry_json(m, "test")
	var parsed_tel: Variant = JSON.parse_string(tel)
	t.assert_true(parsed_tel is Dictionary, "Wave 5: exported run telemetry parses as JSON")
	if parsed_tel is Dictionary:
		t.assert_eq(str((parsed_tel as Dictionary).get("box_source", "")), str(rebuilt["box_source"]), "Wave 5: telemetry box_source matches the rebuilt payload")
	t.tree.root.remove_child(m)
	m.free()


func _test_v12_layout_preservation_url_aliases(t: TestHarness) -> void:
	if t.tree == null or t.tree.root == null:
		t.assert_true(false, "SceneTree root required for URL alias layout preservation test")
		return
	var facade := MainExportFacade.new()
	var main_scn := load("res://scenes/main.tscn") as PackedScene
	t.assert_not_null(main_scn, "main.tscn loads for URL alias layout preservation test")
	if main_scn == null:
		return
	var m := main_scn.instantiate()
	t.tree.root.add_child(m)
	await t.tree.physics_frame
	await t.tree.physics_frame
	t.assert_true(bool(m.get_diagnostics().get("ready", false)), "main boots for URL alias layout preservation test")
	var arena := m.arena_builder as ArenaBuilder
	t.assert_not_null(arena, "ArenaBuilder available for URL alias layout preservation test")

	m.set_pit_fixture_enabled(true)
	var initial_layout_count: int = int(m._layout.get_items().size())
	m.build_mode.set_selected_kind("plush_guide")
	var plush_res: Dictionary = m.build_mode.place_at_arena_in(Vector2(62.0, 12.25), 15.0)
	t.assert_true(bool(plush_res.get("ok", false)), "URL alias test places a custom plush")
	m.build_mode.set_selected_kind("human_disc")
	var human_res: Dictionary = m.build_mode.place_at_arena_in(Vector2(38.0, 39.0), 0.0)
	t.assert_true(bool(human_res.get("ok", false)), "URL alias test places a custom human disc")
	m.build_mode.set_selected_kind("pit_rail")
	var rail_res: Dictionary = m.build_mode.place_at_arena_in(Vector2(8.0, 20.0), 15.0)
	t.assert_true(bool(rail_res.get("ok", false)), "URL alias test places a custom rail")
	var items := m._layout.snapshot_items()["items"] as Array
	var undo_count := int(m.get_diagnostics().get("build_undo_count", 0))

	m.step_headless_ticks(14)
	var off_res: Dictionary = facade.apply_url_params(m, {"pit_rails": "0"})
	t.assert_true(bool(off_res.get("ok", false)), "pit_rails=0 alias applies cleanly")
	t.assert_true((off_res.get("applied", []) as Array).has("pit_rails=0"), "pit_rails=0 alias is receipted")
	t.assert_false(m._world.pit_fixture_enabled, "pit_rails=0 alias clears the world fixture flag")
	t.assert_eq(int(m.get_diagnostics().get("sim_ticks", -1)), 0, "pit_rails=0 alias resets the match")
	t.assert_eq(m._layout.snapshot_items()["items"] as Array, items, "pit_rails=0 alias preserves item ids/poses/yaws")
	t.assert_eq(int(m.get_diagnostics().get("build_undo_count", 0)), undo_count, "pit_rails=0 alias preserves undo history")
	t.assert_eq(arena.get_pit_rail_bodies().size(), 1, "pit_rails=0 keeps only the explicit custom rail")

	m.step_headless_ticks(11)
	var off_noop: Dictionary = facade.apply_url_params(m, {"pit_rails": "0"})
	t.assert_true(bool(off_noop.get("ok", false)), "repeated pit_rails=0 alias applies cleanly")
	t.assert_eq(int(m.get_diagnostics().get("sim_ticks", -1)), 11, "repeated pit_rails=0 alias leaves the match running")
	t.assert_eq(m._layout.snapshot_items()["items"] as Array, items, "repeated pit_rails=0 alias preserves the layout")
	t.assert_eq(int(m.get_diagnostics().get("build_undo_count", 0)), undo_count, "repeated pit_rails=0 alias preserves undo history")

	var g02_res: Dictionary = facade.apply_url_params(m, {"g02_tol": "0.5"})
	t.assert_true(bool(g02_res.get("ok", false)), "g02_tol=0.5 alias applies cleanly")
	t.assert_true((g02_res.get("applied", []) as Array).has("g02_tol=0.5"), "g02_tol=0.5 alias is receipted")
	t.assert_true(bool(m._world.physical_perturbations.get("enabled", false)), "g02_tol=0.5 alias enables physical perturbations")
	t.assert_eq(int(m.get_diagnostics().get("sim_ticks", -1)), 0, "g02_tol=0.5 alias resets the match")
	t.assert_eq(m._layout.snapshot_items()["items"] as Array, items, "g02_tol=0.5 alias preserves item ids/poses/yaws")
	t.assert_eq(int(m.get_diagnostics().get("build_undo_count", 0)), undo_count, "g02_tol=0.5 alias preserves undo history")

	var undo_res: Dictionary = m.undo_build_edit()
	t.assert_true(bool(undo_res.get("ok", false)), "undo works after URL alias fixture and G02 rebuilds")
	t.assert_eq(int(m.get_diagnostics().get("build_item_count", 0)), items.size() - 1, "undo removes the last custom item after URL alias rebuilds")

	m.step_headless_ticks(8)
	var g02_noop: Dictionary = facade.apply_url_params(m, {"g02_tol": "0.5"})
	t.assert_true(bool(g02_noop.get("ok", false)), "repeated g02_tol=0.5 alias applies cleanly")
	t.assert_eq(int(m.get_diagnostics().get("sim_ticks", -1)), 8, "repeated g02_tol=0.5 alias leaves the match running")

	var items_after_undo := m._layout.snapshot_items()["items"] as Array
	var canonical_res: Dictionary = facade.apply_url_params(m, {"pit_fixture": "1"})
	t.assert_true(bool(canonical_res.get("ok", false)), "canonical pit_fixture=1 applies cleanly")
	t.assert_true(m._world.pit_fixture_enabled, "canonical pit_fixture=1 re-enables the world fixture")
	t.assert_eq(arena.get_pit_rail_bodies().size(), 3, "canonical pit_fixture=1 restores the three default rail pairs")
	t.assert_eq(m._layout.snapshot_items()["items"] as Array, items_after_undo, "canonical pit_fixture=1 preserves remaining custom items")

	var reset_res: Dictionary = m.set_world("world-ccw-line-sq-adv-align", 100)
	t.assert_true(bool(reset_res.get("ok", false)), "explicit set_world still succeeds after aliases")
	t.assert_eq(int(m.get_diagnostics().get("build_undo_count", -1)), 0, "explicit set_world still clears undo history")
	t.assert_eq(int(m.get_diagnostics().get("build_item_count", 0)), initial_layout_count, "explicit set_world still regenerates the baseline layout")

	t.tree.root.remove_child(m)
	m.free()


func _test_v13_referee_phantom_blue_pickup_guard(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return
	var world := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100, "single_plush")
	var cfg := RobotConfig.default_config(catalog)
	var lay := ArenaLayoutModel.from_world(world)
	var mc := MissionController.new()
	mc.reset(world, cfg, lay, {"controller_mode": "sensed_recovery", "pit_align_entry": true, "catalog": catalog})

	# 1. Post-bailout PARK tire bump (even sustained > 0.25 s) must NEVER credit +40 pts
	mc._phase = "PARK"
	mc._laps = 3
	mc._exchange_sm.exchange_result = "bailed out"
	mc._exchange_sm.blue_acquired = false
	mc._exchange_sm.blue_tire_carried = false
	mc._exchange_sm.blue_source_location = "none"
	mc._exchange_sm.blue_revoked = false
	for i in range(40):
		mc._t = 80.0 + float(i) * (1.0 / 120.0)
		mc._update_physical_tires({
			"blue_tire_carried": true,
			"blue_tire_source_box": world.assigned_box,
		}, Vector3(7.0, 9.0, PI), 1.0 / 120.0)
	var sc_bail_park := mc.compute_score()
	t.assert_false(mc._exchange_sm.blue_acquired, "v13 1A: post-bailout PARK bump never acquires blue tire")
	t.assert_eq(int(sc_bail_park["blue_pickup_pts"]), 0, "v13 1A: post-bailout PARK bump awards 0 blue_pickup_pts")

	# 2. Single-tick / transient (< 0.25 s) rail-bounce carry flash during EXCHANGE must NOT lock blue_acquired
	var mc_deb := MissionController.new()
	mc_deb.reset(world, cfg, lay, {"controller_mode": "sensed_recovery", "pit_align_entry": true, "catalog": catalog})
	mc_deb._phase = "EXCHANGE"
	mc_deb._laps = 2
	mc_deb._exchange_sm.exchange_result = ""
	for i in range(10):  # 10 ticks @ 120 Hz = 0.083 s < 0.25 s
		mc_deb._t = 50.0 + float(i) * (1.0 / 120.0)
		mc_deb._update_physical_tires({
			"blue_tire_carried": true,
			"blue_tire_source_box": world.assigned_box,
		}, Vector3(8.5, 9.0, PI), 1.0 / 120.0)
	t.assert_false(mc_deb._exchange_sm.blue_acquired, "v13 1A: transient 0.083 s carry does not lock blue_acquired")
	t.assert_eq(int(mc_deb.compute_score()["blue_pickup_pts"]), 0, "v13 1A: transient carry awards 0 pts")
	# Drop resets carry hold timer
	mc_deb._update_physical_tires({"blue_tire_carried": false}, Vector3(8.5, 9.0, PI), 1.0 / 120.0)
	t.assert_false(mc_deb._exchange_sm.is_blue_carry_pending(), "v13 1A: losing carry resets pending hold timer")

	# 3. Sustained >= 0.25 s carry during EXCHANGE locks +40 pts, and dropping during PARK (laps==3, phase!=DONE) revokes it!
	for i in range(32):  # 32 ticks @ 120 Hz = 0.267 s >= 0.25 s
		mc_deb._t = 52.0 + float(i) * (1.0 / 120.0)
		mc_deb._update_physical_tires({
			"blue_tire_carried": true,
			"blue_tire_source_box": world.assigned_box,
		}, Vector3(8.5, 9.0, PI), 1.0 / 120.0)
	t.assert_true(mc_deb._exchange_sm.blue_acquired, "v13 1A: sustained >= 0.25 s carry locks blue_acquired")
	t.assert_eq(int(mc_deb.compute_score()["blue_pickup_pts"]), 40, "v13 1A: sustained carry awards +40 pts")

	# Dropping during PARK after Lap 3 (phase == "PARK", laps == 3) MUST revoke credit
	mc_deb._phase = "PARK"
	mc_deb._laps = 3
	mc_deb._t = 90.0
	mc_deb._update_physical_tires({"blue_tire_carried": false}, Vector3(7.0, 9.0, PI), 1.0 / 120.0)
	t.assert_true(mc_deb._exchange_sm.blue_revoked, "v13 1A: dropping blue tire during PARK revokes credit")
	t.assert_eq(int(mc_deb.compute_score()["blue_pickup_pts"]), 0, "v13 1A: revoked blue tire awards 0 pts")

	# 4. Once phase == "DONE", blue pickup credit is preserved
	var mc_done := MissionController.new()
	mc_done.reset(world, cfg, lay, {"controller_mode": "sensed_recovery", "pit_align_entry": true, "catalog": catalog})
	mc_done._phase = "EXIT_PIT"
	mc_done._laps = 2
	mc_done._exchange_sm.exchange_result = "done"
	mc_done._update_physical_tires({
		"blue_tire_carried": true,
		"blue_tire_source_box": world.assigned_box,
	}, Vector3(17.0, 9.0, 0.0), 1.0 / 120.0)
	t.assert_true(mc_done._exchange_sm.blue_acquired, "v13 1A: carrying past pit exit locks blue_acquired")
	mc_done._phase = "DONE"
	mc_done._laps = 3
	mc_done._update_physical_tires({"blue_tire_carried": false}, Vector3(7.0, 9.0, PI), 1.0 / 120.0)
	t.assert_false(mc_done._exchange_sm.blue_revoked, "v13 1A: credit stays locked once phase == DONE")
	t.assert_eq(int(mc_done.compute_score()["blue_pickup_pts"]), 40, "v13 1A: DONE preserves +40 blue_pickup_pts")

	# 5. Pre-grasp align_blue accidental tire hop must NOT lock blue_acquired, and dropping during an EXCHANGE retry resets cleanly without permanently revoking retry #2
	var mc_retry := MissionController.new()
	mc_retry.reset(world, cfg, lay, {"controller_mode": "sensed_recovery", "pit_align_entry": true, "catalog": catalog})
	mc_retry._phase = "EXCHANGE"
	mc_retry._laps = 2
	mc_retry._exchange_sm.exchange_result = ""
	mc_retry._exchange_sm.exchange_subphase = "align_blue"
	for i in range(40):
		mc_retry._t = 50.0 + float(i) * (1.0 / 120.0)
		mc_retry._update_physical_tires({
			"blue_tire_carried": true,
			"blue_tire_source_box": world.assigned_box,
		}, Vector3(8.5, 9.0, PI), 1.0 / 120.0)
	t.assert_false(mc_retry._exchange_sm.blue_acquired, "v13 1A: align_blue accidental hop does not lock blue_acquired")
	t.assert_eq(int(mc_retry.compute_score()["blue_pickup_pts"]), 0, "v13 1A: align_blue hop awards 0 pts")
	# Now acquire during lift_blue, drop during EXCHANGE retry -> must reset without permanently setting blue_revoked
	mc_retry._exchange_sm.exchange_subphase = "lift_blue"
	for i in range(32):
		mc_retry._t = 51.0 + float(i) * (1.0 / 120.0)
		mc_retry._update_physical_tires({
			"blue_tire_carried": true,
			"blue_tire_source_box": world.assigned_box,
		}, Vector3(8.5, 9.0, PI), 1.0 / 120.0)
	t.assert_true(mc_retry._exchange_sm.blue_acquired, "v13 1A: sustained carry in lift_blue locks blue_acquired")
	mc_retry._update_physical_tires({"blue_tire_carried": false}, Vector3(8.5, 9.0, PI), 1.0 / 120.0)
	t.assert_false(mc_retry._exchange_sm.blue_acquired, "v13 1A: drop during EXCHANGE retry resets blue_acquired")
	t.assert_false(mc_retry._exchange_sm.blue_revoked, "v13 1A: drop during EXCHANGE retry does not permanently revoke retry #2")
	for i in range(32):
		mc_retry._t = 53.0 + float(i) * (1.0 / 120.0)
		mc_retry._update_physical_tires({
			"blue_tire_carried": true,
			"blue_tire_source_box": world.assigned_box,
		}, Vector3(8.5, 9.0, PI), 1.0 / 120.0)
	t.assert_true(mc_retry._exchange_sm.blue_acquired, "v13 1A: retry #2 re-acquires blue tire cleanly")
	t.assert_eq(int(mc_retry.compute_score()["blue_pickup_pts"]), 40, "v13 1A: retry #2 awards +40 pts")


func _test_v13_park_86pct_abandoned_tire_fallback(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return
	var world := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 103, "single_plush")
	var cfg := RobotConfig.default_config(catalog)
	var lay := ArenaLayoutModel.from_world(world)
	var box := world.get_pit_box(world.assigned_box)
	var box_cy := 0.5 * (float(box["y0"]) + float(box["y1"]))

	# 1. Stalled at x=9.30 in (~87% overlap, front_tof=3.30 in > 2.65 in):
	#    Must NOT confirm while still moving or before 0.4 s stall, and MUST confirm once stalled >= 0.4 s.
	var mc_ok := MissionController.new()
	mc_ok.reset(world, cfg, lay, {"controller_mode": "sensed_recovery", "pit_align_entry": true, "catalog": catalog})
	mc_ok._resolved_box = world.assigned_box
	mc_ok._box_source = "tag"
	mc_ok._phase = "PARK"
	mc_ok._set_route_for_phase("PARK")
	mc_ok._laps = 3
	mc_ok._pit_stage = "enter"
	mc_ok._route_done = true
	var stall_pose := Vector3(9.30, box_cy, PI)
	mc_ok._ekf.init_pose(stall_pose, 0.05, 0.05, 0.005)
	# First 0.25 s while moving (encoder delta nonzero -> v_sensed ~ 3 in/s) -> must remain in PARK
	for i in range(30):
		mc_ok.step({
			"pose_in": stall_pose,
			"encoder_delta": Vector2(12.0, 12.0),
			"gyro_rad_s": 0.0,
			"flag_up": true,
			"sim_time_s": 80.0 + float(i) * (1.0 / 120.0),
		}, 1.0 / 120.0)
	t.assert_eq(mc_ok._phase, "PARK", "v13 1C: moving robot at front_tof=3.30 in does not confirm prematurely")
	# Stall for 0.30 s (< 0.40 s) -> still PARK
	for i in range(36):
		mc_ok.step({
			"pose_in": stall_pose,
			"encoder_delta": Vector2.ZERO,
			"gyro_rad_s": 0.0,
			"flag_up": true,
			"sim_time_s": 81.0 + float(i) * (1.0 / 120.0),
		}, 1.0 / 120.0)
	t.assert_eq(mc_ok._phase, "PARK", "v13 1C: stalled < 0.4 s at front_tof=3.30 in does not confirm yet")
	# Continue stalling past 0.40 s (accounting for _sensed_v_in_s 40 ms LPF settling from moving phase) -> confirms DONE
	for i in range(48):
		mc_ok.step({
			"pose_in": stall_pose,
			"encoder_delta": Vector2.ZERO,
			"gyro_rad_s": 0.0,
			"flag_up": true,
			"sim_time_s": 81.30 + float(i) * (1.0 / 120.0),
		}, 1.0 / 120.0)
		if mc_ok._phase == "DONE":
			break
	t.assert_eq(mc_ok._phase, "DONE", "v13 1C: stalled >= 0.4 s at ~87% overlap (front_tof=3.30 in) confirms DONE")
	t.assert_true(mc_ok._parked, "v13 1C: confirmed 87% park sets _parked = true")
	t.assert_gt(mc_ok._park_overlap_frac, 0.85, "v13 1C: true overlap is > 85%")
	t.assert_eq(mc_ok._oracle_reads_count, 0, "v13 1C: stalled park confirmation uses 0 oracle reads")

	# 2. Shallow stall (< 75% overlap, x=10.7 in -> ~73% overlap, front_tof=4.7 in) MUST be strictly rejected
	var mc_bad := MissionController.new()
	mc_bad.reset(world, cfg, lay, {"controller_mode": "sensed_recovery", "pit_align_entry": true, "catalog": catalog})
	mc_bad._resolved_box = world.assigned_box
	mc_bad._box_source = "tag"
	mc_bad._phase = "PARK"
	mc_bad._set_route_for_phase("PARK")
	mc_bad._laps = 3
	mc_bad._pit_stage = "enter"
	mc_bad._route_done = true
	var shallow_pose := Vector3(10.70, box_cy, PI)
	mc_bad._ekf.init_pose(shallow_pose, 0.05, 0.05, 0.005)
	for i in range(120):
		mc_bad.step({
			"pose_in": shallow_pose,
			"encoder_delta": Vector2.ZERO,
			"gyro_rad_s": 0.0,
			"flag_up": true,
			"sim_time_s": 85.0 + float(i) * (1.0 / 120.0),
		}, 1.0 / 120.0)
	t.assert_eq(mc_bad._phase, "PARK", "v13 1C: shallow < 75% stall is strictly rejected (never false DONE)")
	t.assert_false(mc_bad._parked, "v13 1C: shallow < 75% stall never sets _parked")


func _test_v13_pocket_sensor_and_compact_scaling(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return
	var cfg_base := RobotConfig.default_config(catalog)
	t.assert_false(cfg_base.has_pocket_sensor, "v13 1D: has_pocket_sensor defaults to false")
	t.assert_false(cfg_base.to_dict().has("has_pocket_sensor"), "v13 1D: false has_pocket_sensor omitted from to_dict for backward compatibility")
	var base_mass := cfg_base.get_total_mass_kg()

	var cfg_ps := cfg_base.clone()
	var patch_res := cfg_ps.apply_patch({"has_pocket_sensor": true})
	t.assert_true(bool(patch_res.get("ok", false)), "v13 1D: apply_patch accepts has_pocket_sensor=true")
	t.assert_true(cfg_ps.has_pocket_sensor, "v13 1D: has_pocket_sensor set to true")
	t.assert_near(cfg_ps.get_total_mass_kg() - base_mass, 0.008, 1e-4, "v13 1D: pocket sensor adds 8 g mass budget")
	var ps_dict := cfg_ps.to_dict()
	t.assert_true(bool(ps_dict.get("has_pocket_sensor", false)), "v13 1D: true has_pocket_sensor serialized in to_dict")
	var rt_res := RobotConfig.from_dict(ps_dict, catalog)
	t.assert_true(bool(rt_res.get("ok", false)), "v13 1D: from_dict succeeds with has_pocket_sensor=true")
	var cfg_rt: RobotConfig = rt_res.get("config", null) as RobotConfig
	t.assert_true(cfg_rt != null and cfg_rt.has_pocket_sensor, "v13 1D: has_pocket_sensor round-trips via from_dict")

	# SensorSuite.sample_pocket_sensor (zero-oracle physical range at carriage height)
	var pocket_x_m := 0.082
	var r_seated := SensorSuite.sample_pocket_sensor([Vector3(pocket_x_m, 0.015, 0.0)], 0.004, pocket_x_m, null, 0.0, 0.0)
	t.assert_true(bool(r_seated["detected"]), "v13 1D: seated tire detected by pocket sensor")
	t.assert_true(bool(r_seated["seated"]), "v13 1D: seated tire within 14.5 mm marks seated=true")
	t.assert_lt(float(r_seated["range_mm"]), SensorSuite.POCKET_SENSOR_SEATED_MM, "v13 1D: seated range_mm < 14.5 mm")

	var r_approach := SensorSuite.sample_pocket_sensor([Vector3(pocket_x_m + 0.045, 0.015, 0.005)], 0.004, pocket_x_m, null, 0.0, 0.0)
	t.assert_true(bool(r_approach["detected"]), "v13 1D: approaching tire at +45 mm detected in blind zone")
	t.assert_false(bool(r_approach["seated"]), "v13 1D: approaching tire at +45 mm is not yet seated")

	var r_missed := SensorSuite.sample_pocket_sensor([Vector3(pocket_x_m, 0.002, 0.0)], 0.040, pocket_x_m, null, 0.0, 0.0)
	t.assert_false(bool(r_missed["detected"]), "v13 1D: floor tire under lifted carriage (40 mm) not detected by carriage-mounted pocket sensor")

	var r_offaxis := SensorSuite.sample_pocket_sensor([Vector3(pocket_x_m, 0.015, 0.080)], 0.004, pocket_x_m, null, 0.0, 0.0)
	t.assert_false(bool(r_offaxis["detected"]), "v13 1D: tire outside +/-52 mm fork throat not detected")

	# MissionExchangeSm blind-zone creep + pocket_sensor_seated gate close + lift drop retry
	var world := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100, "single_plush")
	var sm := MissionExchangeSm.new()
	sm.configure(world, cfg_ps, {"physical_exchange": true, "pit_align_entry": true, "attempt_exchange": true, "resolved_box": 2})
	sm.reset_state(Vector2(19.479, 39.0))
	sm.exchange_started_s = 49.0
	sm.exchange_subphase = "align_blue"
	var cmd_blind := sm.exchange_subphase_command({
		"sensed_pose_in": Vector3(11.0, 22.0, PI),
		"cam_read": {"blue_tire_visible": false},
		"has_pocket_sensor": true,
		"pocket_sensor_detected": true,
		"pocket_sensor_range_mm": 40.0,
		"pocket_sensor_seated": false,
		"oracle_free": true,
		"live_physics": true,
		"resolved_box": 2,
	})
	t.assert_gt(float(cmd_blind.get("v_cmd", 0.0)), 0.05, "v13 1D: pocket sensor creeps forward straight in camera blind zone")
	t.assert_lt(absf(float(cmd_blind.get("w_cmd", 1.0))), 0.15, "v13 1D: blind-zone creep holds straight west heading")
	# Single-tick 120 Hz noisy seated spike (8.3 ms < 35 ms debounce) must NOT close gate prematurely
	sm.step_exchange_machine({
		"state": {},
		"sensed_pose_in": Vector3(10.0, 22.0, PI),
		"lift_m": 0.004,
		"gate_open": 1.0,
		"t_s": 49.95,
		"sim_v_in_s": 1.0,
		"phase": "EXCHANGE",
		"has_pocket_sensor": true,
		"pocket_sensor_detected": true,
		"pocket_sensor_range_mm": 13.8,
		"pocket_sensor_seated": true,
		"oracle_free": true,
		"live_physics": true,
	}, 1.0 / 120.0)
	t.assert_eq(sm.exchange_subphase, "align_blue", "v13 1D: single 8.3 ms noisy pocket_sensor_seated spike does not prematurely close gate")
	sm.step_exchange_machine({
		"state": {},
		"sensed_pose_in": Vector3(10.0, 22.0, PI),
		"lift_m": 0.004,
		"gate_open": 1.0,
		"t_s": 50.0,
		"sim_v_in_s": 1.0,
		"phase": "EXCHANGE",
		"has_pocket_sensor": true,
		"pocket_sensor_detected": true,
		"pocket_sensor_range_mm": 10.5,
		"pocket_sensor_seated": true,
		"oracle_free": true,
		"live_physics": true,
	}, 0.05)
	t.assert_eq(sm.exchange_subphase, "close_gate", "v13 1D: sustained pocket_sensor_seated transitions align_blue -> close_gate")
	t.assert_eq(sm.blue_close_reason, "pocket_sensor_seated", "v13 1D: close_reason recorded as pocket_sensor_seated")
	sm.exchange_subphase = "lift_blue"
	sm.subphase_t = 0.0
	for _k in range(16):
		sm.step_exchange_machine({
			"state": {},
			"sensed_pose_in": Vector3(10.0, 22.0, PI),
			"lift_m": 0.042,
			"gate_open": 0.0,
			"t_s": 51.0,
			"sim_v_in_s": 0.0,
			"phase": "EXCHANGE",
			"has_pocket_sensor": true,
			"pocket_sensor_detected": false,
			"pocket_sensor_range_mm": -1.0,
			"pocket_sensor_seated": false,
			"oracle_free": true,
			"live_physics": true,
		}, 0.05)
	t.assert_ne(sm.exchange_result, "done", "v13 1D: lift_blue does not falsely declare done when pocket sensor sees no tire")
	# Stalled lift (lift_m=0.004 < 0.030) with unlifted tire still in pocket MUST NOT falsely declare done
	var sm_stall := MissionExchangeSm.new()
	sm_stall.configure(world, cfg_ps, {"physical_exchange": true, "pit_align_entry": true, "attempt_exchange": true, "resolved_box": 2})
	sm_stall.reset_state(Vector2(19.479, 39.0))
	sm_stall.exchange_started_s = 49.0
	sm_stall.exchange_subphase = "lift_blue"
	sm_stall.subphase_t = 0.0
	for _ks in range(16):
		sm_stall.step_exchange_machine({
			"state": {},
			"sensed_pose_in": Vector3(10.0, 22.0, PI),
			"lift_m": 0.004,
			"gate_open": 0.0,
			"t_s": 51.0,
			"sim_v_in_s": 0.0,
			"phase": "EXCHANGE",
			"has_pocket_sensor": true,
			"pocket_sensor_detected": true,
			"pocket_sensor_range_mm": 10.5,
			"pocket_sensor_seated": true,
			"oracle_free": true,
			"live_physics": true,
		}, 0.05)
	t.assert_ne(sm_stall.exchange_result, "done", "v13 1D: stalled lift_m=0.004 with pocket_detected=true does not falsely declare done")

	# Compact round_8_5in sensor origin scaling vs unchanged 10x10 square
	t.assert_near(SensorSuite.get_camera_forward_in(10.0), 4.5, 1e-6, "v13 1D: 10 in chassis keeps legacy camera forward=4.5 in")
	t.assert_near(SensorSuite.get_camera_forward_in(8.5), 3.778, 1e-3, "v13 1D: 8.5 in chassis recesses camera forward to 3.778 in")
	var rays_10 := SensorSuite.get_tof_rays("tof_5ray_plus_cam", 10.0, 10.0, "square")
	for i in range(rays_10.size()):
		t.assert_near(float(rays_10[i]["forward_in"]), float(SensorSuite.VEHICLE_RAYS_5[i]["forward_in"]), 1e-6, "v13 1D: 10 in square ToF ray %d unchanged" % i)
	var rays_85 := SensorSuite.get_tof_rays("tof_5ray_plus_cam", 8.5, 8.5, "round")
	for r85 in rays_85:
		var rad := Vector2(float(r85["forward_in"]), float(r85["lateral_in"])).length()
		t.assert_true(rad <= 4.25 + 1e-4, "v13 1D: round_8_5in ToF ray origin inside 4.25 in shell (r=%.3f)" % rad)
	var wrays_85 := SensorSuite.get_ekf_wall_rays(8.5, 8.5, "round")
	for w85 in wrays_85:
		var wrad := Vector2(float(w85["forward_in"]), float(w85["lateral_in"])).length()
		t.assert_true(wrad <= 4.25 + 1e-4, "v13 1D: round_8_5in EKF wall ray origin inside 4.25 in shell (r=%.3f)" % wrad)
	var refl_85 := SensorSuite.get_reflectance_offsets(8.5, 8.5, "round")
	for rp85 in refl_85:
		t.assert_true(rp85.length() <= 4.25 + 1e-4, "v13 1D: round_8_5in reflectance sensor inside 4.25 in shell (r=%.3f)" % rp85.length())
	var cfg_r85_hb := cfg_base.clone()
	cfg_r85_hb.apply_patch({"chassis_id": "round_8_5in", "track_mm": 202.0})
	var ft_r85_py := HardwareBridge.format_pico2_field_tables_py(world, cfg_r85_hb)
	var ft_sq10_py := HardwareBridge.format_pico2_field_tables_py(world, cfg_base)
	t.assert_true(ft_sq10_py.contains("[5.000000000000000, 2.000000000000000"), "v13 1D: square_10in Pico 2 field_tables export preserves legacy EKF_WALL_RAYS")
	t.assert_false(ft_r85_py.contains("[5.000000000000000, 2.000000000000000"), "v13 1D: round_8_5in Pico 2 field_tables export scales EKF_WALL_RAYS inside 8.5 in shell")
	t.assert_false(ft_r85_py.contains("[4.500000000000000, -2.100000000000000]"), "v13 1D: round_8_5in Pico 2 field_tables export scales REFLECTANCE_OFFSETS inside 8.5 in shell")


func _test_v13_track1e_pit_transfer_watchdog_and_park_alt(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return
	var w_cw := RulesetWorld.build(catalog, "world-cw-line-sq-adv-align", "cad_1x1", 1.0, 116, "single_plush", {"apriltag_mount_variant": "west_wall"})
	var cfg := RobotConfig.default_config(catalog)
	w_cw.assigned_box = 3
	var mc := MissionController.new()
	mc.reset(w_cw, cfg, ArenaLayoutModel.from_world(w_cw), {
		"controller_mode": "sensed_recovery",
		"physical_exchange": true,
		"contact_aware_lanes": true,
		"pit_align_entry": true,
		"catalog": catalog,
	})
	mc._phase = "TO_PIT"
	mc._box_source = "fallback"
	mc._set_route_for_phase("TO_PIT")
	# Robot is already on pit side of pit_divider (x=21.7, y=13.7) when west_wall resolves Box 3
	var pit_pose := Vector3(21.7, 13.7, PI)
	mc._ekf.init_pose(pit_pose, 0.1, 0.01, 0.01)
	mc._tag_votes = {3: 4}
	mc._resolve_box(pit_pose)
	t.assert_eq(mc._resolved_box, 3, "v13 1E: _resolve_box updates resolved box to 3")
	var xfer_r: MissionController.RoutePath = mc._routes["TO_PIT"]
	var max_xfer_x := -INF
	for p in xfer_r.pts:
		max_xfer_x = maxf(max_xfer_x, p.x)
	t.assert_true(max_xfer_x <= 24.5, "v13 1E: pit-side _resolve_box stays west of pit_divider (max_x=%.2f <= 24.5)" % max_xfer_x)
	t.assert_near(xfer_r.pts[xfer_r.pts.size() - 1].y, 39.0, 1.0, "v13 1E: pit-side transfer terminates at Box 3 (y~39)")

	# MissionWatchdog region stall oscillation tracker
	var wd := MissionWatchdog.new()
	wd.reset(Vector3(65.0, 8.5, 0.0), 0.0)
	var r_wd1 := wd.update_stall_watchdog({
		"odometry_pose_in": Vector3(65.0, 8.5, 0.0),
		"pose_in": Vector3(65.0, 8.5, 0.0),
		"phase": "LAP",
		"t_s": 2.0,
		"has_live_obs": true,
		"active_obstacles": [],
		"encoder_delta": Vector2.ZERO,
		"tilt_deg": 0.0,
		"target_pt": Vector2(75.0, 8.5),
		"oracle_free": true,
	}, {"v_cmd": 0.5, "w_cmd": 0.0}, 0.05)
	t.assert_true(bool(r_wd1.get("triggered_stall", false)), "v13 1E: first stall triggers recovery")
	t.assert_eq(wd.stall_spot_count, 1, "v13 1E: first stall sets stall_spot_count=1")
	t.assert_eq(wd.region_stall_count, 1, "v13 1E: first stall sets region_stall_count=1")
	# Second stall shifted 10 in away (> 6.0 in spot radius, < 18 in region radius)
	wd.recovery_phase = ""
	wd.reset_anchors(Vector3(75.0, 8.5, 0.0), 4.0)
	var r_wd2 := wd.update_stall_watchdog({
		"odometry_pose_in": Vector3(75.0, 8.5, 0.0),
		"pose_in": Vector3(75.0, 8.5, 0.0),
		"phase": "LAP",
		"t_s": 6.0,
		"has_live_obs": true,
		"active_obstacles": [],
		"encoder_delta": Vector2.ZERO,
		"tilt_deg": 0.0,
		"target_pt": Vector2(82.0, 8.5),
		"oracle_free": true,
	}, {"v_cmd": 0.5, "w_cmd": 0.0}, 0.05)
	t.assert_true(bool(r_wd2.get("triggered_stall", false)), "v13 1E: second stall triggers recovery")
	t.assert_eq(wd.stall_spot_count, 1, "v13 1E: 10-in shift resets tight stall_spot_count=1")
	t.assert_eq(wd.region_stall_count, 2, "v13 1E: 10-in shift increments region_stall_count=2")
	# Enforced lanes must NOT escalate recovery_v using region_stall_count when stall_spot_count == 1
	var wd_enf := MissionWatchdog.new()
	wd_enf.reset(Vector3(65.0, 8.5, 0.0), 0.0)
	wd_enf.update_stall_watchdog({
		"odometry_pose_in": Vector3(65.0, 8.5, 0.0),
		"pose_in": Vector3(65.0, 8.5, 0.0),
		"phase": "LAP",
		"t_s": 2.0,
		"has_live_obs": true,
		"active_obstacles": [],
		"encoder_delta": Vector2.ZERO,
		"tilt_deg": 0.0,
		"target_pt": Vector2(75.0, 8.5),
		"enforced_lanes": true,
		"oracle_free": true,
	}, {"v_cmd": 0.5, "w_cmd": 0.0}, 0.05)
	wd_enf.recovery_phase = ""
	wd_enf.reset_anchors(Vector3(75.0, 8.5, 0.0), 4.0)
	wd_enf.update_stall_watchdog({
		"odometry_pose_in": Vector3(75.0, 8.5, 0.0),
		"pose_in": Vector3(75.0, 8.5, 0.0),
		"phase": "LAP",
		"t_s": 6.0,
		"has_live_obs": true,
		"active_obstacles": [],
		"encoder_delta": Vector2.ZERO,
		"tilt_deg": 0.0,
		"target_pt": Vector2(82.0, 8.5),
		"enforced_lanes": true,
		"oracle_free": true,
	}, {"v_cmd": 0.5, "w_cmd": 0.0}, 0.05)
	t.assert_near(wd_enf.recovery_v, -0.35, 1e-4, "v13 1E: enforced_lanes ignores region_stall_count escalation (keeps gentle -0.35 reverse)")

	# MissionExchangeSm park_y_alt_offset cycling & deflection escape
	var w_ccw := RulesetWorld.build(catalog, "world-ccw-line-sq-enf-align", "cad_1x1", 1.0, 110, "single_plush")
	var sm_pk := MissionExchangeSm.new()
	sm_pk.configure(w_ccw, cfg, {"physical_exchange": true, "pit_align_entry": true, "attempt_exchange": true, "resolved_box": 1})
	sm_pk.reset_state(Vector2(19.479, 39.0))
	var alt1 := sm_pk.advance_park_y_alt_offset()
	t.assert_near(alt1, 4.4, 1e-6, "v13 1E: first park_y alt offset shifts north by +4.4 in")
	var cg_alt := sm_pk.pit_corner_and_goal("PARK")
	var alt_y := (cg_alt[1] as Vector2).y
	t.assert_true(alt_y >= 11.3 and alt_y <= 11.5, "v13 1E: Box 1 park_y clamped safely within box_cy+2.45 (got %.2f)" % alt_y)
	# Two lateral > 1.8 deflections during PARK enter advance park_y_alt_offset automatically
	sm_pk.pit_entry_command(Vector3(12.0, alt_y + 2.1, PI), 0.045, 1.0, "PARK", "enter")
	sm_pk.pit_entry_command(Vector3(12.0, alt_y + 2.1, PI), 0.045, 1.0, "PARK", "enter")
	t.assert_near(sm_pk.park_y_alt_offset_in, 2.2, 1e-6, "v13 1E: repeated PARK enter lateral deflections advance park_y_alt_offset")
