extends RefCounted


func run(t: TestHarness) -> void:
	_test_zero_oracle_exchange_sm(t)
	_test_zero_oracle_watchdog(t)
	_test_cov_inflated_route_planner_and_zero_oracle_replan(t)
	_test_qual_card_gm1_4_7_1_and_r03_switch_hold(t)
	_test_rl_ekf_tof_zero_oracle_poison_invariance(t)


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
