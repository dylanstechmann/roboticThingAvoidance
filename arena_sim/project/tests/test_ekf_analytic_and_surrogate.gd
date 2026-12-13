extends RefCounted


func _make_fixture() -> Dictionary:
	var catalog := ArenaCatalog.load_default()
	var world := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100)
	var cfg := RobotConfig.default_config(catalog)
	var layout := ArenaLayoutModel.from_world(world)
	return {"catalog": catalog, "world": world, "cfg": cfg, "layout": layout}


func _fd_reference_update_range_wall(
	state: Vector3,
	P: Array,
	ray_origin_local_in: Vector2,
	ray_angle_local: float,
	measured_in: float,
	barriers_polys: Array[PackedVector2Array],
	range_noise_in: float,
	gate_sigma: float,
	max_range_in: float
) -> Dictionary:
	var h0 := _fd_pred_range(state, ray_origin_local_in, ray_angle_local, barriers_polys, max_range_in)
	if h0 < 0.0:
		return {"accepted": false, "state": state, "P": P}

	var eps := 0.01
	var ang_eps := 0.0005
	var hx_p := _fd_pred_range(Vector3(state.x + eps, state.y, state.z), ray_origin_local_in, ray_angle_local, barriers_polys, max_range_in)
	var hx_m := _fd_pred_range(Vector3(state.x - eps, state.y, state.z), ray_origin_local_in, ray_angle_local, barriers_polys, max_range_in)
	var hy_p := _fd_pred_range(Vector3(state.x, state.y + eps, state.z), ray_origin_local_in, ray_angle_local, barriers_polys, max_range_in)
	var hy_m := _fd_pred_range(Vector3(state.x, state.y - eps, state.z), ray_origin_local_in, ray_angle_local, barriers_polys, max_range_in)
	var ht_p := _fd_pred_range(Vector3(state.x, state.y, state.z + ang_eps), ray_origin_local_in, ray_angle_local, barriers_polys, max_range_in)
	var ht_m := _fd_pred_range(Vector3(state.x, state.y, state.z - ang_eps), ray_origin_local_in, ray_angle_local, barriers_polys, max_range_in)
	if hx_p < 0.0 or hx_m < 0.0 or hy_p < 0.0 or hy_m < 0.0 or ht_p < 0.0 or ht_m < 0.0:
		return {"accepted": false, "state": state, "P": P}

	var H := [
		(hx_p - hx_m) / (2.0 * eps),
		(hy_p - hy_m) / (2.0 * eps),
		(ht_p - ht_m) / (2.0 * ang_eps),
	]
	if absf(H[0]) > 25.0 or absf(H[1]) > 25.0 or absf(H[2]) > 400.0:
		return {"accepted": false, "state": state, "P": P, "corner_jump": true}

	var R := range_noise_in * range_noise_in
	var HP := [0.0, 0.0, 0.0]
	for j in range(3):
		HP[j] = H[0] * float(P[0][j]) + H[1] * float(P[1][j]) + H[2] * float(P[2][j])
	var S: float = HP[0] * H[0] + HP[1] * H[1] + HP[2] * H[2] + R
	if S <= 1e-12:
		return {"accepted": false, "state": state, "P": P}

	var innov := measured_in - h0
	if innov * innov > gate_sigma * gate_sigma * S:
		return {"accepted": false, "state": state, "P": P}

	var K := [0.0, 0.0, 0.0]
	for i in range(3):
		K[i] = (float(P[i][0]) * H[0] + float(P[i][1]) * H[1] + float(P[i][2]) * H[2]) / S
	var new_state := Vector3(
		state.x + K[0] * innov,
		state.y + K[1] * innov,
		SensorSuite.wrap_angle(state.z + K[2] * innov)
	)
	var P_new := []
	for i in range(3):
		P_new.append([
			float(P[i][0]) - K[i] * HP[0],
			float(P[i][1]) - K[i] * HP[1],
			float(P[i][2]) - K[i] * HP[2],
		])
	return {"accepted": true, "state": new_state, "P": P_new}


func _fd_pred_range(
	pose_in: Vector3,
	ray_origin_local_in: Vector2,
	ray_angle_local: float,
	barriers_polys: Array[PackedVector2Array],
	max_range_in: float
) -> float:
	var wo := SensorSuite.to_world(pose_in, ray_origin_local_in)
	return SensorSuite.ray_cast_polygons(wo, pose_in.z + ray_angle_local, barriers_polys, max_range_in)


func _test_ekf_analytic_jacobians_and_cov_trace(t: TestHarness) -> void:
	var fx := _make_fixture()
	var world: RulesetWorld = fx["world"]
	var barriers_polys := SensorSuite.barriers_to_polygons(world.barriers_in)

	var ekf := EkfEstimator.new()
	var init_pose := Vector3(24.0, 16.5, 0.25)
	ekf.init_pose(init_pose)

	var fd_state := init_pose
	var fd_P: Array = ekf._P.duplicate(true)
	var initial_trace := ekf.get_covariance_xy_trace()
	t.assert_near(initial_trace, float(fd_P[0][0]) + float(fd_P[1][1]), 1e-6, "M3A cov xy trace matches P_xx + P_yy initially")

	# Exercise cached raycast & multiple analytic wall range updates over an oval path
	var dt := 1.0 / 120.0
	var per_count := TAU * ekf.wheel_radius_in / float(maxi(1, ekf.counts_per_rev))
	var true_pose := init_pose
	var max_pose_err := 0.0
	var max_trace_err := 0.0
	for step_i in range(240):
		var v_in := 10.0
		var w_rad := 0.45 * sin(float(step_i) * 0.04)
		true_pose = Vector3(
			true_pose.x + v_in * cos(true_pose.z) * dt,
			true_pose.y + v_in * sin(true_pose.z) * dt,
			SensorSuite.wrap_angle(true_pose.z + w_rad * dt)
		)
		var enc_cnt := (v_in * dt) / per_count
		ekf.predict(Vector2(enc_cnt, enc_cnt), w_rad, dt)
		fd_state = ekf.get_pose_in()
		fd_P = ekf._P.duplicate(true)

		for wr in SensorSuite.EKF_WALL_RAYS:
			var orig_local := Vector2(float(wr["forward_in"]), float(wr["lateral_in"]))
			var ang_local := float(wr["angle_rad"])
			var meas := _fd_pred_range(true_pose, orig_local, ang_local, barriers_polys, SensorSuite.MAX_RANGE_IN)
			if meas < 0.0:
				continue
			var wo := SensorSuite.to_world(ekf.get_pose_in(), orig_local)
			var wa := ekf.get_pose_in().z + ang_local
			var c_hit := ekf._ray_cast_barriers_cached(wo, wa, world.barriers_in, SensorSuite.MAX_RANGE_IN)
			var p_dist := SensorSuite.ray_cast_polygons(wo, wa, barriers_polys, SensorSuite.MAX_RANGE_IN)
			t.assert_near(float(c_hit["hit_dist"]), p_dist, 1e-4, "M3A cached slab raycast matches polygon raycast step=%d" % step_i)

			var a_ok := ekf.update_range_wall(orig_local, ang_local, meas, world.barriers_in, EkfEstimator.TOF_RANGE_NOISE_IN)
			var fd_res := _fd_reference_update_range_wall(fd_state, fd_P, orig_local, ang_local, meas, barriers_polys, EkfEstimator.TOF_RANGE_NOISE_IN, EkfEstimator.TOF_GATE_SIGMA, SensorSuite.MAX_RANGE_IN)
			# Skip asserting gate parity on artificial FD probe discontinuities where a 0.01 in finite-diff step crosses onto a nearby corner while exact analytic hit is smooth
			var fd_corner_jump := (not bool(fd_res["accepted"])) and a_ok and bool(fd_res.get("corner_jump", false))
			if fd_corner_jump:
				fd_state = ekf.get_pose_in()
				fd_P = ekf._P.duplicate(true)
				continue
			t.assert_eq(a_ok, bool(fd_res["accepted"]), "M3A analytic EKF gate parity at step %d" % step_i)
			if a_ok:
				fd_state = fd_res["state"]
				fd_P = fd_res["P"]
				var ap := ekf.get_pose_in()
				var pos_err := Vector2(ap.x - fd_state.x, ap.y - fd_state.y).length()
				var ang_err := absf(SensorSuite.wrap_angle(ap.z - fd_state.z))
				max_pose_err = maxf(max_pose_err, maxf(pos_err, ang_err))
				var fd_trace := float(fd_P[0][0]) + float(fd_P[1][1])
				max_trace_err = maxf(max_trace_err, absf(ekf.get_covariance_xy_trace() - fd_trace))

	t.assert_lt(max_pose_err, 1e-4, "M3A analytic EKF pose matches FD reference within 1e-4 (got %.6f)" % max_pose_err)
	t.assert_lt(max_trace_err, 1e-4, "M3A analytic EKF covariance trace matches FD reference within 1e-4 (got %.6f)" % max_trace_err)

	# Verify exterior-corner grazing rejection at (70.0, 24.5)
	var ekf_graze := EkfEstimator.new()
	ekf_graze.init_pose(Vector3(70.0, 24.5, 0.0))
	var pose_before_graze := ekf_graze.get_pose_in()
	var accepted_graze := ekf_graze.update_range_wall(Vector2.ZERO, 0.0, 4.0, world.barriers_in)
	t.assert_false(accepted_graze, "M3A analytic EKF rejects divider corner grazing hit")
	t.assert_near(ekf_graze.get_pose_in().distance_to(pose_before_graze), 0.0, 1e-6, "M3A rejected grazing hit leaves pose unchanged")


func _test_sensed_recovery_ekf_fix_and_80hz_surrogate(t: TestHarness) -> void:
	var fx := _make_fixture()
	var catalog: ArenaCatalog = fx["catalog"]
	var world: RulesetWorld = fx["world"]
	var cfg: RobotConfig = fx["cfg"]
	var layout: ArenaLayoutModel = fx["layout"]

	# 1. Complete sensed_recovery mission in internal kinematics mode & verify zero-oracle audit
	var ctrl := MissionController.new()
	ctrl.reset(world, cfg, layout, {
		"catalog": catalog,
		"controller_mode": "sensed_recovery",
		"preset": "aggressive",
		"contact_aware_lanes": true,
		"pit_align_entry": true,
		"exchange_success": true,
	})
	var dt := 0.05
	var last_out: Dictionary = {}
	for _i in range(3600):
		last_out = ctrl.step({"flag_up": ctrl._phase != "WAIT_START" or _i >= 15}, dt)
		var ph := str(last_out["phase"])
		if ph == "DONE" or ph == "STOPPED":
			break
	t.assert_eq(str(last_out["phase"]), "DONE", "M3A sensed_recovery internal-kinematics reaches DONE (stop=%s)" % str(last_out.get("stop_reason", "")))
	var audit: Dictionary = last_out["zero_oracle_audit"]
	t.assert_true(bool(audit["active"]), "M3A zero_oracle_audit active in sensed_recovery")
	t.assert_true(bool(audit["controller_oracle_free"]), "M3A zero_oracle_audit controller_oracle_free")
	t.assert_eq(int(audit["oracle_reads_count"]), 0, "M3A sensed_recovery oracle_reads_count == 0")
	t.assert_gt(float(last_out.get("ekf_cov_xy_trace", 0.0)), 0.0, "M3A step exposes positive ekf_cov_xy_trace")

	# 2. Verify lines 796-820 fix: control & replanning react to EKF pose rather than ground truth when EKF is offset
	var ctrl_ekf := MissionController.new()
	ctrl_ekf.reset(world, cfg, layout, {
		"catalog": catalog,
		"controller_mode": "sensed_recovery",
		"contact_aware_lanes": true,
	})
	for i in range(80):
		ctrl_ekf.step({"flag_up": i >= 15}, dt)
	var pre_cov := ctrl_ekf._ekf.get_covariance_xy_trace()
	t.assert_gt(pre_cov, 0.0, "M3A ctrl _ekf cov trace positive mid-run")
	var p_now := ctrl_ekf._ekf.get_pose_in()
	ctrl_ekf._ekf.init_pose(Vector3(p_now.x, p_now.y, 0.55))
	var out_tilted := ctrl_ekf.step({"flag_up": true}, dt)
	t.assert_lt(float(out_tilted["w_cmd"]), -0.2, "M3A sensed_recovery steers negative w from tilted EKF pose instead of flat ground truth")

	# 3. Verify 80 Hz surrogate rigid-barrier sliding (no wall tunneling)
	var ctrl_wall := MissionController.new()
	ctrl_wall.reset(world, cfg, layout, {
		"catalog": catalog,
		"controller_mode": "manual_teleop",
		"movable_plush": true,
	})
	ctrl_wall._sim_pose_in = Vector3(24.0, 5.5, -PI * 0.5)
	ctrl_wall._prev_pose_in = ctrl_wall._sim_pose_in
	ctrl_wall._ekf.init_pose(ctrl_wall._sim_pose_in)
	ctrl_wall._phase = "LAP"
	for _i in range(40):
		ctrl_wall.step({"flag_up": true, "manual_v": 1.0, "manual_w": 0.0}, dt)
	t.assert_gt(ctrl_wall._sim_pose_in.y, 2.0, "M3A 80 Hz surrogate prevents wall tunneling through south boundary (y=%.2f)" % ctrl_wall._sim_pose_in.y)

	# 4. Movable plush impulse test
	var ctrl_plush := MissionController.new()
	ctrl_plush.reset(world, cfg, layout, {
		"catalog": catalog,
		"controller_mode": "manual_teleop",
		"movable_plush": true,
	})
	var plush_arr: Array = ctrl_plush._sim_plush_live
	t.assert_gt(plush_arr.size(), 0, "M3A nominal layout includes plush obstacles")
	var p0: Dictionary = plush_arr[0]
	var orig_p := Vector2(float(p0["cx_in"]), float(p0["cy_in"]))
	ctrl_plush._sim_pose_in = Vector3(orig_p.x - 6.0, orig_p.y, 0.0)
	ctrl_plush._prev_pose_in = ctrl_plush._sim_pose_in
	ctrl_plush._ekf.init_pose(ctrl_plush._sim_pose_in)
	ctrl_plush._phase = "LAP"
	var last_plush_out: Dictionary = {}
	for _i in range(25):
		last_plush_out = ctrl_plush.step({"flag_up": true, "manual_v": 1.0, "manual_w": 0.0}, dt)
	var live_after: Array = last_plush_out["plush_obstacles_live"]
	var moved_p := Vector2(float(live_after[0]["cx_in"]), float(live_after[0]["cy_in"]))
	t.assert_gt(moved_p.x - orig_p.x, 0.15, "M3A 80 Hz surrogate pushes movable plush obstacle forward (dx=%.3f in)" % (moved_p.x - orig_p.x))

	# 5. Intake alignment envelope checks (±12.7 mm = ±0.50 in lateral, ±10 deg yaw)
	var al_ok := ctrl_plush.evaluate_intake_alignment(Vector3(20.0, 24.0, 0.0), Vector2(22.0, 24.25))
	t.assert_true(bool(al_ok["aligned"]), "M3A intake alignment accepts 0.25 in lateral offset within 0.50 in envelope")
	var al_bad_lat := ctrl_plush.evaluate_intake_alignment(Vector3(20.0, 24.0, 0.0), Vector2(22.0, 24.85))
	t.assert_false(bool(al_bad_lat["aligned"]), "M3A intake alignment rejects 0.85 in lateral offset (> 0.50 in)")
	var al_bad_yaw := ctrl_plush.evaluate_intake_alignment(Vector3(20.0, 24.0, deg_to_rad(14.0)), Vector2(22.0, 24.0))
	t.assert_false(bool(al_bad_yaw["aligned"]), "M3A intake alignment rejects 14 deg yaw offset (> 10 deg)")


func _test_item5_tof_variance_wall_rays_and_flags(t: TestHarness) -> void:
	var fx := _make_fixture()
	var catalog: ArenaCatalog = fx["catalog"]
	var world: RulesetWorld = fx["world"]
	var cfg: RobotConfig = fx["cfg"]
	var layout: ArenaLayoutModel = fx["layout"]

	# 1. Compare single-step EKF posterior covariance reduction under nominal (0.3 in sigma) vs harsh_floor (0.85 in sigma, ~8x variance)
	var p_static := Vector3(24.0, 16.5, 0.0)
	var c_nom := MissionController.new()
	c_nom.reset(world, cfg, layout, {"catalog": catalog, "controller_mode": "sensed_recovery", "hardware_noise": HardwareNoiseProfile.sample_realization("nominal", 1)})
	c_nom._prev_pose_in = p_static
	c_nom._ekf.init_pose(p_static)
	c_nom._ekf._P[0][0] = 0.25
	c_nom._ekf._P[1][1] = 0.25
	c_nom.step({"pose_in": p_static, "encoder_delta": Vector2.ZERO, "gyro_rad_s": 0.0, "flag_up": false}, 0.05)
	var post_tr_nom := c_nom._ekf.get_covariance_xy_trace()

	var hw_harsh_clean := HardwareNoiseProfile.sample_realization("harsh_floor", 2)
	hw_harsh_clean["tof_dropout"] = 0.0
	var c_harsh := MissionController.new()
	c_harsh.reset(world, cfg, layout, {"catalog": catalog, "controller_mode": "sensed_recovery", "hardware_noise": hw_harsh_clean})
	c_harsh._prev_pose_in = p_static
	c_harsh._ekf.init_pose(p_static)
	c_harsh._ekf._P[0][0] = 0.25
	c_harsh._ekf._P[1][1] = 0.25
	c_harsh.step({"pose_in": p_static, "encoder_delta": Vector2.ZERO, "gyro_rad_s": 0.0, "flag_up": false}, 0.05)
	var post_tr_harsh := c_harsh._ekf.get_covariance_xy_trace()
	t.assert_gt(post_tr_harsh, post_tr_nom * 1.5, "M3A harsh_floor passes 0.85 in ToF sigma (~8x R) leaving larger posterior covariance than nominal")

	# 2. Verify EKF_WALL_RAYS in _mlog_last_wall_tof stays deterministic in nominal & varies/drops in harsh_floor
	c_nom.step({"pose_in": Vector3(24.0, 16.5, 0.0), "flag_up": false}, 0.05)
	var nom_wall_1: Array = c_nom._mlog_last_wall_tof.duplicate()
	var c_nom2 := MissionController.new()
	c_nom2.reset(world, cfg, layout, {"catalog": catalog, "controller_mode": "sensed_recovery", "hardware_noise": HardwareNoiseProfile.sample_realization("nominal", 99)})
	c_nom2.step({"pose_in": Vector3(24.0, 16.5, 0.0), "flag_up": false}, 0.05)
	t.assert_eq(nom_wall_1, c_nom2._mlog_last_wall_tof, "M3A nominal wall ToF remains deterministic and identical across runs")

	var saw_variation_or_null := false
	var first_harsh_wall: Array = []
	for k in range(12):
		c_harsh.step({"pose_in": Vector3(24.0, 3.5, deg_to_rad(20.0)), "flag_up": false}, 0.05)
		var cur_w: Array = c_harsh._mlog_last_wall_tof
		if k == 0:
			first_harsh_wall = cur_w.duplicate()
		else:
			if cur_w != first_harsh_wall or (null in cur_w):
				saw_variation_or_null = true
				break
	t.assert_true(saw_variation_or_null, "M3A harsh_floor injects wall-ray noise/dropout into _mlog_last_wall_tof")

	# 3. Verify optional realistic_i2c_tof (25 Hz hold across 120 Hz ticks + 3-subray 20 deg cone) and reflectance_scuff_dropout
	var hw_i2c := HardwareNoiseProfile.sample_realization("nominal", 123, {"realistic_i2c_tof": true, "reflectance_scuff_dropout": true})
	t.assert_true(bool(hw_i2c.get("realistic_i2c_tof", false)), "M3A HardwareNoiseProfile exposes realistic_i2c_tof override")
	var c_i2c := MissionController.new()
	c_i2c.reset(world, cfg, layout, {"catalog": catalog, "controller_mode": "sensed_recovery", "hardware_noise": hw_i2c})
	var i2c_dt := 1.0 / 120.0
	var out_t0 := c_i2c.step({"pose_in": Vector3(24.0, 16.5, 0.0), "flag_up": false}, i2c_dt)
	var hits_t0: Array = out_t0["tof_hits"]
	var out_t1 := c_i2c.step({"pose_in": Vector3(24.0, 16.5, 0.15), "flag_up": false}, i2c_dt)
	var hits_t1: Array = out_t1["tof_hits"]
	t.assert_eq(float(hits_t0[0]["range_in"]), float(hits_t1[0]["range_in"]), "M3A 25 Hz realistic_i2c_tof holds cached sample between 120 Hz frames")


func _test_sensed_rl_obs_gating_and_start_triggers(t: TestHarness) -> void:
	var fx := _make_fixture()
	var catalog: ArenaCatalog = fx["catalog"]
	var world: RulesetWorld = fx["world"]
	var cfg: RobotConfig = fx["cfg"]
	var layout: ArenaLayoutModel = fx["layout"]

	# 1. sensed_rl_enabled feeds EKF + VehicleMap into RL policy with oracle_reads_count == 0
	var c_rl := MissionController.new()
	c_rl.reset(world, cfg, layout, {
		"catalog": catalog,
		"controller_mode": "rl_v3_primary_policy",
		"sensed_rl_enabled": true,
	})
	var rl_out: Dictionary = {}
	for i in range(40):
		rl_out = c_rl.step({"flag_up": i >= 15}, 0.05)
	var audit_rl: Dictionary = rl_out["zero_oracle_audit"]
	t.assert_true(bool(audit_rl["active"]), "M3A sensed_rl_enabled activates zero-oracle audit")
	t.assert_true(bool(audit_rl["sensed_rl_enabled"]), "M3A audit reports sensed_rl_enabled == true")
	t.assert_eq(int(audit_rl["oracle_reads_count"]), 0, "M3A sensed_rl_enabled keeps oracle_reads_count == 0")

	# 2. Observation gating: classical skips 18-feature allocation when inspector preview is off
	var c_cls := MissionController.new()
	c_cls.reset(world, cfg, layout, {"catalog": catalog, "controller_mode": "classical", "inspector_preview_enabled": false})
	for i in range(25):
		c_cls.step({"flag_up": i >= 15}, 0.05)
	t.assert_eq(c_cls._last_obs_vec.size(), 0, "M3A classical mode skips observation building when inspector preview is disabled")
	c_cls.set_inspector_preview_enabled(true)
	c_cls.step({"flag_up": true}, 0.05)
	t.assert_eq(c_cls._last_obs_vec.size(), MissionController.OBS_LEN, "M3A classical mode builds observation when inspector preview is enabled")

	# 3. start_trigger_mode: flag_lower waits for falling edge; switch_hold_5s uses 5 s SWITCH_HOLD
	var c_lower := MissionController.new()
	c_lower.reset(world, cfg, layout, {"catalog": catalog, "controller_mode": "classical", "start_trigger_mode": "flag_lower"})
	for _i in range(10):
		c_lower.step({"flag_up": true}, 0.05)
	t.assert_eq(c_lower._phase, "WAIT_START", "M3A flag_lower stays in WAIT_START while flag remains up")
	for _i in range(6):
		c_lower.step({"flag_up": false}, 0.05)
	t.assert_eq(c_lower._phase, "ENTER", "M3A flag_lower triggers ENTER after flag falls")

	var c_sw := MissionController.new()
	c_sw.reset(world, cfg, layout, {"catalog": catalog, "controller_mode": "classical", "start_trigger_mode": "switch_hold_5s"})
	c_sw.step({"flag_up": false, "start_switch": true}, 0.05)
	t.assert_eq(c_sw._phase, "SWITCH_HOLD", "M3A switch_hold_5s enters SWITCH_HOLD on start_switch=true")
	for _i in range(95):
		c_sw.step({"flag_up": false, "start_switch": true}, 0.05)
	t.assert_eq(c_sw._phase, "SWITCH_HOLD", "M3A switch_hold_5s holds for full 5 s before ENTER")
	for _i in range(10):
		c_sw.step({"flag_up": false, "start_switch": true}, 0.05)
	t.assert_eq(c_sw._phase, "ENTER", "M3A switch_hold_5s enters ENTER after >= 5.0 s hold")


func _mlp_forward_raw(weights: Array[float], hdim: int, obs: Array[float]) -> Vector2:
	var w1_len := hdim * MissionController.OBS_LEN
	var b1_off := w1_len
	var w2_off := b1_off + hdim
	var b2_off := w2_off + 2 * hdim
	var z_v := weights[b2_off]
	var z_w := weights[b2_off + 1]
	for j in range(hdim):
		var acc := weights[b1_off + j]
		var row := j * MissionController.OBS_LEN
		for i in range(MissionController.OBS_LEN):
			acc += weights[row + i] * obs[i]
		var hj := tanh(acc)
		z_v += weights[w2_off + j] * hj
		z_w += weights[w2_off + hdim + j] * hj
	return Vector2(tanh(z_v), tanh(z_w))


func _test_item16_pico2_loop_and_item20_mlp_jacobian(t: TestHarness) -> void:
	var fx := _make_fixture()
	var catalog: ArenaCatalog = fx["catalog"]
	var world: RulesetWorld = fx["world"]
	var cfg: RobotConfig = fx["cfg"]
	var layout: ArenaLayoutModel = fx["layout"]

	# 1. Pico 2 200 Hz DriveShaper + PI loop smoothing
	var c_p2 := MissionController.new()
	c_p2.reset(world, cfg, layout, {"catalog": catalog, "controller_mode": "manual_teleop", "pico2_firmware_loop_enabled": true})
	c_p2._phase = "LAP"
	var speeds: Array[float] = []
	for _i in range(10):
		c_p2.step({"flag_up": true, "manual_v": 1.0, "manual_w": 0.0}, 0.05)
		speeds.append(c_p2._sim_v_in_s)
	t.assert_gt(speeds[9], speeds[0], "M3A Pico 2 200 Hz loop ramps speed smoothly under DriveShaper + PI")
	t.assert_gt(speeds[9], 6.0, "M3A Pico 2 200 Hz loop tracks target cruise speed after ramp (v=%.2f in/s)" % speeds[9])

	# 2. Item 20 exact MLP Jacobian in get_policy_inspection()
	var hdim := 4
	var total_w := hdim * (MissionController.OBS_LEN + 3) + 2
	var weights: Array = []
	weights.resize(total_w)
	for k in range(total_w):
		weights[k] = 0.35 * sin(float(k) * 0.73 + 0.2)
	var weights_f: Array[float] = []
	for wv in weights:
		weights_f.append(float(wv))
	var policy_dict := {
		"schema": "rl-policy/2",
		"policy_id": "test_mlp_jac",
		"arch": "mlp",
		"hidden_dim": hdim,
		"v_max_in_s": 12.0,
		"w_max_rad_s": 2.5,
		"weights": weights,
	}
	var c_mlp := MissionController.new()
	c_mlp.reset(world, cfg, layout, {"catalog": catalog, "controller_mode": "custom_rl_policy", "inspector_preview_enabled": true})
	var load_res := c_mlp.load_custom_policy_json(JSON.stringify(policy_dict))
	t.assert_true(bool(load_res["ok"]), "M3A synthetic rl-policy/2 MLP loads cleanly")

	for i in range(30):
		c_mlp.step({"flag_up": i >= 10}, 0.05)
	var insp := c_mlp.get_policy_inspection()
	t.assert_eq(str(insp["arch"]), "mlp", "M3A inspection reports mlp arch")
	var hid: Array = insp["hidden_activations"]
	t.assert_eq(hid.size(), hdim, "M3A inspection exposes hidden_activations")
	var top_v: Array = insp["top_v_contrib"]
	var top_w: Array = insp["top_w_contrib"]
	t.assert_eq(top_v.size(), 3, "M3A inspection reports top 3 v Jacobian contributors")
	t.assert_eq(top_w.size(), 3, "M3A inspection reports top 3 w Jacobian contributors")

	var obs_arr: Array[float] = []
	for v_obs in c_mlp._last_obs_vec:
		obs_arr.append(float(v_obs))
	var eps := 1e-4
	var idx_v0 := int(top_v[0]["idx"])
	var obs_vp := obs_arr.duplicate()
	var obs_vm := obs_arr.duplicate()
	obs_vp[idx_v0] += eps
	obs_vm[idx_v0] -= eps
	var fd_dv := ((_mlp_forward_raw(weights_f, hdim, obs_vp).x - _mlp_forward_raw(weights_f, hdim, obs_vm).x) / (2.0 * eps)) * obs_arr[idx_v0]
	t.assert_near(float(top_v[0]["contrib"]), snappedf(fd_dv, 0.001), 0.002, "M3A MLP Jacobian top_v matches central finite difference")

	var idx_w0 := int(top_w[0]["idx"])
	var obs_wp := obs_arr.duplicate()
	var obs_wm := obs_arr.duplicate()
	obs_wp[idx_w0] += eps
	obs_wm[idx_w0] -= eps
	var fd_dw := ((_mlp_forward_raw(weights_f, hdim, obs_wp).y - _mlp_forward_raw(weights_f, hdim, obs_wm).y) / (2.0 * eps)) * obs_arr[idx_w0]
	t.assert_near(float(top_w[0]["contrib"]), snappedf(fd_dw, 0.001), 0.002, "M3A MLP Jacobian top_w matches central finite difference")


func _mat4_mul(A: Array, B: Array) -> Array:
	var C: Array = []
	for i in range(4):
		var row: Array = [0.0, 0.0, 0.0, 0.0]
		for j in range(4):
			var s := 0.0
			for k in range(4):
				s += float(A[i][k]) * float(B[k][j])
			row[j] = s
		C.append(row)
	return C


func _mat4_transpose(A: Array) -> Array:
	var T: Array = []
	for i in range(4):
		T.append([float(A[0][i]), float(A[1][i]), float(A[2][i]), float(A[3][i])])
	return T


func _ref_ekf_predict(x: Array, P: Array, encoder_delta: Vector2, gyro_z: float, dt: float, wheel_radius_in: float, counts_per_rev: int) -> Dictionary:
	var per_count := TAU * wheel_radius_in / float(maxi(1, counts_per_rev))
	var ds := 0.5 * (encoder_delta.x + encoder_delta.y) * per_count
	var th := float(x[2])
	var b := float(x[3])
	var d_th := (gyro_z - b) * dt
	var th_mid := th + 0.5 * d_th
	var c := cos(th_mid)
	var s := sin(th_mid)
	var x_new := [
		float(x[0]) + ds * c,
		float(x[1]) + ds * s,
		SensorSuite.wrap_angle(th + d_th),
		b,
	]
	var F := [
		[1.0, 0.0, -ds * s, 0.5 * ds * s * dt],
		[0.0, 1.0, ds * c, -0.5 * ds * c * dt],
		[0.0, 0.0, 1.0, -dt],
		[0.0, 0.0, 0.0, 1.0],
	]
	var qs_base := 0.02 * absf(ds) + per_count
	var q_s := qs_base * qs_base
	var qth_a := 0.02 * dt
	var qth_b := 0.002 * absf(d_th)
	var q_th := qth_a * qth_a + qth_b * qth_b
	var q_b := 1e-8
	var FP := _mat4_mul(F, P)
	var P_new := _mat4_mul(FP, _mat4_transpose(F))
	P_new[0][0] += q_s
	P_new[1][1] += q_s
	P_new[2][2] += q_th
	P_new[3][3] += q_b
	return {"x": x_new, "P": P_new}


func _ref_ekf_scalar_update(x: Array, P: Array, H: Array, innov: float, r_var: float, gate_sigma: float) -> Dictionary:
	var HP := [0.0, 0.0, 0.0, 0.0]
	for j in range(4):
		for i in range(4):
			HP[j] += float(H[i]) * float(P[i][j])
	var S := r_var
	for i in range(4):
		S += float(HP[i]) * float(H[i])
	if S <= 1e-12:
		return {"accepted": false, "x": x, "P": P}
	var maha := absf(innov) / sqrt(S)
	if maha > gate_sigma:
		return {"accepted": false, "x": x, "P": P}
	var K := [0.0, 0.0, 0.0, 0.0]
	for i in range(4):
		var ph := 0.0
		for j in range(4):
			ph += float(P[i][j]) * float(H[j])
		K[i] = ph / S
	var x_new := [
		float(x[0]) + float(K[0]) * innov,
		float(x[1]) + float(K[1]) * innov,
		wrapf(float(x[2]) + float(K[2]) * innov, -PI, PI),
		float(x[3]) + float(K[3]) * innov,
	]
	var I_KH := [
		[1.0 - float(K[0]) * float(H[0]), -float(K[0]) * float(H[1]), -float(K[0]) * float(H[2]), -float(K[0]) * float(H[3])],
		[-float(K[1]) * float(H[0]), 1.0 - float(K[1]) * float(H[1]), -float(K[1]) * float(H[2]), -float(K[1]) * float(H[3])],
		[-float(K[2]) * float(H[0]), -float(K[2]) * float(H[1]), 1.0 - float(K[2]) * float(H[2]), -float(K[2]) * float(H[3])],
		[-float(K[3]) * float(H[0]), -float(K[3]) * float(H[1]), -float(K[3]) * float(H[2]), 1.0 - float(K[3]) * float(H[3])],
	]
	var tmp := _mat4_mul(I_KH, P)
	var P_new := _mat4_mul(tmp, _mat4_transpose(I_KH))
	for i in range(4):
		for j in range(4):
			P_new[i][j] = float(P_new[i][j]) + float(K[i]) * r_var * float(K[j])
	for i in range(4):
		for j in range(i + 1, 4):
			var avg := 0.5 * (float(P_new[i][j]) + float(P_new[j][i]))
			P_new[i][j] = avg
			P_new[j][i] = avg
	return {"accepted": true, "x": x_new, "P": P_new}


func _spawn_and_drop_controllers(catalog: ArenaCatalog, world: RulesetWorld, cfg: RobotConfig, layout: ArenaLayoutModel, count: int) -> void:
	for i in range(count):
		var mc := MissionController.new()
		mc.reset(world, cfg, layout, {"catalog": catalog, "controller_mode": "sensed_recovery"})
		for k in range(6):
			mc.step({"flag_up": k >= 2}, 0.05)


func _count_mesh_instances(node: Node) -> int:
	var n := 1 if node is MeshInstance3D else 0
	for child in node.get_children():
		n += _count_mesh_instances(child)
	return n


func _count_collision_shapes(node: Node) -> int:
	var n := 1 if node is CollisionShape3D else 0
	for child in node.get_children():
		n += _count_collision_shapes(child)
	return n


func _test_wave1_zero_leak_persistent_workers_ekf_parity_and_physics_only(t: TestHarness) -> void:
	var fx := _make_fixture()
	var catalog: ArenaCatalog = fx["catalog"]
	var world: RulesetWorld = fx["world"]
	var cfg: RobotConfig = fx["cfg"]
	var layout: ArenaLayoutModel = fx["layout"]

	# 1. Zero-leak MissionController lifecycle (no RefCounted cycle leak)
	_spawn_and_drop_controllers(catalog, world, cfg, layout, 1)  # Warm static caches
	var obj_before := int(Performance.get_monitor(Performance.OBJECT_COUNT))
	_spawn_and_drop_controllers(catalog, world, cfg, layout, 10)
	var obj_after := int(Performance.get_monitor(Performance.OBJECT_COUNT))
	t.assert_eq(obj_after, obj_before, "Wave 1 creating/stepping/dropping 10 MissionControllers leaks 0 ObjectDB instances")

	# 2. Persistent worker reuse in BrowserCemTrainer
	var trainer := BrowserCemTrainer.new()
	var start_res := trainer.start(catalog, world, cfg, {
		"generations": 1,
		"pop_size": 3,
		"train_seeds": [0, 1],
	})
	t.assert_true(bool(start_res.get("ok", false)), "Wave 1 BrowserCemTrainer starts cleanly")
	var default_state := trainer.get_state()
	t.assert_eq(int(default_state.get("physics_hz", 0)), 80, "Rate copy: default trainer state exposes structured physics_hz == 80")
	t.assert_eq(int(default_state.get("control_hz", 0)), 20, "Rate copy: default trainer state keeps structured control_hz == 20")
	t.assert_contains(str(default_state.get("physics_desc", "")), "4x substepped 2.5D", "Rate copy: default trainer state physics_desc labels 4x substepped 2.5D")
	t.assert_eq(str(default_state.get("physics_label", "")), "80 Hz 2.5D", "Rate copy: default trainer state physics_label is 80 Hz 2.5D")
	var first_worker_id := 0
	var saw_reused_across_episodes := false
	var prev_completed := 0
	var wid_checks := 0
	var ticks_run := 0
	if trainer._worker_mc != null:
		first_worker_id = trainer._worker_mc.get_instance_id()
	for _tick in range(120):
		ticks_run += 1
		var st := trainer.step_budget(250)
		var state_d: Dictionary = st.get("state", {})
		var comp := int(state_d.get("completed_evals", 0))
		if trainer._worker_mc != null:
			var wid := trainer._worker_mc.get_instance_id()
			wid_checks += 1
			if first_worker_id == 0:
				first_worker_id = wid
			else:
				t.assert_eq(wid, first_worker_id, "Wave 1 BrowserCemTrainer reuses same MissionController worker across episodes")
			if comp > prev_completed:
				saw_reused_across_episodes = true
				prev_completed = comp
				break
		prev_completed = comp
		if not trainer.is_active():
			break
	t.assert_true(first_worker_id != 0 and saw_reused_across_episodes, "Wave 1 BrowserCemTrainer evaluated multiple episodes using one persistent worker (ticks=%d wid_checks=%d comp=%d active=%s)" % [ticks_run, wid_checks, prev_completed, str(trainer.is_active())])
	trainer.cancel()
	t.assert_true(trainer._worker_mc == null, "Wave 1 BrowserCemTrainer releases worker on finish/cancel")
	t.assert_eq(trainer._eval_world_cache.size(), 0, "Wave 1 BrowserCemTrainer clears cached worlds on finish/cancel")

	# 2b. Pico 2 200 Hz firmware loop provenance survives trainer state and policy export
	var trainer_200 := BrowserCemTrainer.new()
	var start_200 := trainer_200.start(catalog, world, cfg, {
		"generations": 1,
		"pop_size": 3,
		"train_seeds": [0],
		"master_seed": 42,
		"pico2_firmware_loop_enabled": true,
	})
	t.assert_true(bool(start_200.get("ok", false)), "Wave 1 BrowserCemTrainer starts with pico2 200 Hz firmware loop enabled")
	var state_200: Dictionary = trainer_200.get_state()
	t.assert_eq(int(state_200.get("physics_hz", 0)), 200, "Rate copy: pico2 trainer state exposes structured physics_hz == 200")
	t.assert_eq(int(state_200.get("control_hz", 0)), 20, "Rate copy: pico2 trainer state keeps structured control_hz == 20")
	t.assert_contains(str(state_200.get("physics_desc", "")), "10x substepped pico2", "Rate copy: pico2 trainer state physics_desc labels 10x substepped pico2")
	t.assert_eq(str(state_200.get("physics_label", "")), "200 Hz pico2", "Rate copy: pico2 trainer state physics_label is 200 Hz pico2")
	var chart_200 := CemFitnessChartPanel.new()
	t.tree.root.add_child(chart_200)
	chart_200.update_trainer_state(state_200)
	var cap_200 := str(chart_200.get_chart_summary().get("caption", ""))
	t.assert_contains(cap_200, "200 Hz pico2", "Rate copy: chart caption follows pico2 trainer state to 200 Hz pico2")
	t.assert_contains(cap_200, "20 Hz CEM", "Rate copy: pico2 chart caption preserves 20 Hz CEM cadence")
	t.tree.root.remove_child(chart_200)
	chart_200.free()
	trainer_200.step_budget(60)
	t.assert_true(trainer_200._worker_mc != null and trainer_200._worker_mc.pico2_firmware_loop_enabled, "Wave 1 200 Hz trainer flag reaches the worker physics")
	var prov_200: Dictionary = trainer_200.export_policy_dict().get("provenance", {}) as Dictionary
	t.assert_eq(int(prov_200.get("physics_hz", 0)), 200, "Wave 1 200 Hz trainer policy provenance physics_hz == 200")
	t.assert_eq(int(prov_200.get("control_hz", 0)), 20, "Wave 1 200 Hz trainer policy provenance control_hz == 20")
	t.assert_contains(str(prov_200.get("sim_backend", "")), "200hz", "Wave 1 200 Hz trainer policy provenance sim_backend marks 200hz")
	t.assert_contains(str(trainer_200.get_state().get("provenance", "")), "200 Hz (10x substepped pico2, 20 Hz control)", "Wave 1 200 Hz trainer provenance string labels the substepped 200 Hz / 20 Hz backend")
	trainer_200.cancel()

	# 3. Unrolled scalar EKF predict() + Joseph-form _scalar_update() strict < 1e-9 parity
	var ekf := EkfEstimator.new()
	ekf.init_pose(Vector3(24.0, 16.5, 0.25))
	ekf._P[0][1] = 0.04
	ekf._P[1][0] = 0.04
	ekf._P[0][2] = -0.005
	ekf._P[2][0] = -0.005
	ekf._P[2][3] = 0.0003
	ekf._P[3][2] = 0.0003
	var ref_x := [ekf._x[0], ekf._x[1], ekf._x[2], ekf._x[3]]
	var ref_P: Array = []
	for r in range(4):
		ref_P.append([ekf._P[r][0], ekf._P[r][1], ekf._P[r][2], ekf._P[r][3]])

	var steps := [
		{"enc": Vector2(45.0, 48.0), "gyro": 0.65, "dt": 0.05, "H": [0.72, -0.69, 1.35, 0.0], "innov": 0.14, "R": 0.09},
		{"enc": Vector2(32.0, 29.0), "gyro": -0.25, "dt": 0.05, "H": [-0.15, 0.98, -0.82, 0.0], "innov": -0.09, "R": 0.16},
		{"enc": Vector2.ZERO, "gyro": 0.002, "dt": 0.05, "H": [0.0, 0.0, 0.0, 1.0], "innov": 0.002, "R": 1e-4},
		{"enc": Vector2(-28.0, -24.0), "gyro": -0.45, "dt": 0.05, "H": [0.40, 0.55, -2.10, 0.01], "innov": 0.22, "R": 0.25},
	]
	for st in steps:
		ekf.predict(st["enc"], float(st["gyro"]), float(st["dt"]))
		var pr := _ref_ekf_predict(ref_x, ref_P, st["enc"], float(st["gyro"]), float(st["dt"]), ekf.wheel_radius_in, ekf.counts_per_rev)
		ref_x = pr["x"]
		ref_P = pr["P"]
		var h_typed: Array[float] = []
		for hv in (st["H"] as Array):
			h_typed.append(float(hv))
		var ok_ekf := ekf._scalar_update(h_typed, float(st["innov"]), float(st["R"]), 10.0)
		var ur := _ref_ekf_scalar_update(ref_x, ref_P, st["H"], float(st["innov"]), float(st["R"]), 10.0)
		t.assert_eq(ok_ekf, bool(ur["accepted"]), "Wave 1 scalar EKF acceptance matches matrix reference")
		ref_x = ur["x"]
		ref_P = ur["P"]
		for i in range(4):
			t.assert_near(float(ekf._x[i]), float(ref_x[i]), 1e-9, "Wave 1 EKF state x[%d] matches textbook matrix ref (< 1e-9)" % i)
			t.assert_gt(float(ekf._P[i][i]), 0.0, "Wave 1 EKF diagonal covariance P[%d][%d] remains positive" % [i, i])
			for j in range(4):
				t.assert_near(float(ekf._P[i][j]), float(ref_P[i][j]), 1e-9, "Wave 1 EKF covariance P[%d][%d] matches Joseph ref (< 1e-9)" % [i, j])
				t.assert_near(float(ekf._P[i][j]), float(ekf._P[j][i]), 1e-12, "Wave 1 EKF covariance remains symmetric")

	# 4. Cached RulesetWorld nominal/physical barrier polygons (including dyaw_rad)
	var nom_polys := world.get_nominal_barrier_polygons()
	var phys_polys := world.get_physical_barrier_polygons()
	t.assert_eq(nom_polys.size(), world.barriers_in.size(), "Wave 1 cached nominal barrier polygon count matches barriers_in")
	t.assert_eq(phys_polys.size(), world.barriers_in.size(), "Wave 1 cached physical barrier polygon count matches barriers_in")
	var w_g02 := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 107, "single_plush", {"g02_tolerance_in": 1.0})
	var nom_g02 := w_g02.get_nominal_barrier_polygons()
	var phys_g02 := w_g02.get_physical_barrier_polygons()
	t.assert_eq(nom_g02[0], nom_polys[0], "Wave 1 nominal cached barrier polygons stay unperturbed under G02=1.0 in")
	var any_phys_diff := false
	for bi in range(phys_g02.size()):
		if phys_g02[bi] != nom_g02[bi]:
			any_phys_diff = true
			break
	t.assert_true(any_phys_diff, "Wave 1 physical cached barrier polygons reflect G02 perturbations")

	# 5. physics_only = true on ArenaBuilder & RobotRig3D skips visuals while preserving gameplay colliders
	var ab_vis := ArenaBuilder.new()
	ab_vis.rebuild_arena(world, layout, true, true)
	var ab_phys := ArenaBuilder.new()
	ab_phys.set_physics_only(true)
	ab_phys.rebuild_arena(world, layout, true, true)
	t.assert_gt(_count_mesh_instances(ab_vis), 20, "Wave 1 visual ArenaBuilder builds scene meshes")
	t.assert_eq(_count_mesh_instances(ab_phys), 0, "Wave 1 physics_only ArenaBuilder builds 0 MeshInstance3D nodes")
	t.assert_eq(ab_phys.get_barrier_bodies().size(), ab_vis.get_barrier_bodies().size(), "Wave 1 physics_only ArenaBuilder preserves exact barrier count")
	t.assert_eq(ab_phys.get_plush_bodies().size(), ab_vis.get_plush_bodies().size(), "Wave 1 physics_only ArenaBuilder preserves exact plush count")
	t.assert_eq(ab_phys.get_pit_rail_bodies().size(), ab_vis.get_pit_rail_bodies().size(), "Wave 1 physics_only ArenaBuilder preserves exact pit rail count")
	t.assert_eq(_count_collision_shapes(ab_phys.get_red_tire()), _count_collision_shapes(ab_vis.get_red_tire()), "Wave 1 physics_only ArenaBuilder preserves exact RedSpareTire 12-segment colliders")
	t.assert_eq(_count_collision_shapes(ab_phys.get_blue_tire()), _count_collision_shapes(ab_vis.get_blue_tire()), "Wave 1 physics_only ArenaBuilder preserves exact BlueSpareTire 12-segment colliders")
	t.assert_not_null(ab_phys.get_table_body().get_node_or_null("BoardCollider"), "Wave 1 physics_only ArenaBuilder preserves table BoardCollider")

	var rig_vis := RobotRig3D.new()
	rig_vis.rebuild_from_config(cfg, Vector3(19.479, 39.0, 0.0), ArenaBuilder.ARENA_SURFACE_Y)
	var rig_phys := RobotRig3D.new()
	rig_phys.set_physics_only(true)
	rig_phys.rebuild_from_config(cfg, Vector3(19.479, 39.0, 0.0), ArenaBuilder.ARENA_SURFACE_Y)
	t.assert_gt(_count_mesh_instances(rig_vis), 5, "Wave 1 visual RobotRig3D builds chassis/wheel/mechanism meshes")
	t.assert_eq(_count_mesh_instances(rig_phys), 0, "Wave 1 physics_only RobotRig3D builds 0 MeshInstance3D nodes")
	t.assert_eq(_count_collision_shapes(rig_phys), _count_collision_shapes(rig_vis), "Wave 1 physics_only RobotRig3D preserves exact CollisionShape3D count")

	ab_vis.free()
	ab_phys.free()
	rig_vis.free()
	rig_phys.free()

	# 6. Time-aware reflectance scuff debounce (20 Hz surrogate does not drop 100% of crossings) & _exchange_subphase_command live_physics parity
	var mc_scuff := MissionController.new()
	var hw_scuff := HardwareNoiseProfile.sample_realization("nominal", 101, {"reflectance_scuff_dropout": true})
	hw_scuff["reflectance_scuff_prob"] = 0.0
	hw_scuff["reflectance_edge_jitter_in"] = 0.0
	mc_scuff.reset(world, cfg, layout, {"controller_mode": "sensed_recovery", "hardware_noise": hw_scuff, "catalog": catalog})
	# Place robot approaching the low white band (y=11.98) head-on (heading +PI/2) so crossing is perpendicular
	var pre_cross := Vector3(60.0, 7.0, PI * 0.5)
	var on_band := Vector3(60.0, 7.75, PI * 0.5)
	mc_scuff._ekf.init_pose(pre_cross)
	mc_scuff._update_ekf_lines(pre_cross, 0.05)
	mc_scuff._ekf.predict(Vector2(180.0, 180.0), 0.0, 0.05)
	var init_lu := mc_scuff._ekf.line_updates
	# Cross outer white line at 20 Hz (dt=0.05 -> 1-frame debounce window)
	mc_scuff._update_ekf_lines(on_band, 0.05)
	t.assert_gt(mc_scuff._ekf.line_updates, init_lu, "20 Hz surrogate scuff debounce still accepts real white-band edge crossings")
	# At 120 Hz (dt=1/120 -> 3-frame debounce), a single-frame spike does not trigger an update
	var mc_scuff120 := MissionController.new()
	mc_scuff120.reset(world, cfg, layout, {"controller_mode": "sensed_recovery", "hardware_noise": hw_scuff, "catalog": catalog})
	mc_scuff120._ekf.init_pose(pre_cross)
	mc_scuff120._update_ekf_lines(pre_cross, 1.0 / 120.0)
	mc_scuff120._ekf.predict(Vector2(180.0, 180.0), 0.0, 0.05)
	var base120 := mc_scuff120._ekf.line_updates
	mc_scuff120._update_ekf_lines(on_band, 1.0 / 120.0)
	t.assert_eq(mc_scuff120._ekf.line_updates, base120, "120 Hz scuff debounce rejects single-frame edge spikes")
	mc_scuff120._update_ekf_lines(on_band, 1.0 / 120.0)
	mc_scuff120._update_ekf_lines(on_band, 1.0 / 120.0)
	t.assert_gt(mc_scuff120._ekf.line_updates, base120, "120 Hz scuff debounce accepts 3-frame sustained crossings")
	# Surrogate zero-oracle _exchange_subphase_command passes live_physics=false
	mc_scuff._phase = "EXCHANGE"
	mc_scuff._exchange_subphase = "align_blue"
	var cmd_surr := mc_scuff._exchange_subphase_command({}, Vector3(11.0, 22.0, PI))
	t.assert_true(cmd_surr.has("v_cmd") and is_finite(float(cmd_surr["v_cmd"])), "Zero-oracle surrogate _exchange_subphase_command returns finite command with live_physics=false")


func _test_wave0_ekf_contact_heading_spike_repro(t: TestHarness) -> void:
	# Reproduces and guards the harsh_floor seed 103 contact-heading spike and range_rejected lockout regime:
	# 1. Inflating contact covariance grows P_xx toward ~9..10 in^2 while keeping P_tt bounded (<= 0.035 rad^2).
	# 2. Feeding an oblique grazing / plush-contaminated ToF hit with contact suppression leaves heading protected.
	# 3. A 25 deg heading offset with collapsed P_tt reproduces a range_rejected streak, which recover_yaw_from_tof_rays clears within < 3 deg.
	var fx := _make_fixture()
	var world: RulesetWorld = fx["world"]
	var ekf := EkfEstimator.new()
	var true_pose := Vector3(72.0, 12.6, deg_to_rad(-14.0))
	ekf.init_pose(true_pose)
	for _i in range(180):
		ekf.inflate_contact_uncertainty(1.0 / 120.0)
	t.assert_gt(float(ekf._P[0][0]), 8.0, "Wave 1 contact inflation grows P_xx into contact uncertainty regime")
	t.assert_lt(float(ekf._P[2][2]), 0.035, "Wave 1 contact inflation caps P_tt heading variance (<= 0.035 rad^2)")

	# Simulate oblique ray hitting a nearby unclustered obstacle 3.5 in closer than the wall under contact suppression
	var fwd_orig := Vector2(4.0, 0.0)
	var wall_pred := SensorSuite.ray_cast_polygons(
		SensorSuite.to_world(true_pose, fwd_orig),
		true_pose.z + deg_to_rad(30.0),
		world.get_nominal_barrier_polygons(),
		SensorSuite.MAX_RANGE_IN
	)
	if wall_pred > 5.0:
		ekf.update_range_wall(fwd_orig, deg_to_rad(30.0), wall_pred - 3.5, world.barriers_in, 1.35, 3.0, SensorSuite.MAX_RANGE_IN, 0.0, 1, 16.0, true)
	var spike_deg := rad_to_deg(absf(SensorSuite.wrap_angle(ekf.get_pose_in().z - true_pose.z)))
	t.assert_lt(spike_deg, 3.0, "Wave 1 contact-suppressed outlier ray causes < 3 deg heading perturbation (got %.2f deg)" % spike_deg)
	for r in range(4):
		t.assert_true(is_finite(float(ekf._x[r])), "Wave 1 EKF state x[%d] stays finite under contact-inflated outlier" % r)
		t.assert_gt(float(ekf._P[r][r]), 0.0, "Wave 1 EKF covariance P[%d][%d] remains positive" % [r, r])

	# Now reproduce the range_rejected streak lockout observed at t=24s when heading drifted ~25 deg with tight P_tt
	var ekf_lock := EkfEstimator.new(0.4, 0.015, 0.005)
	var locked_pose := Vector3(75.8, 17.0, deg_to_rad(55.0))
	var truth_lock := Vector3(75.8, 17.0, deg_to_rad(80.0))
	ekf_lock.init_pose(locked_pose, 0.4, 0.015, 0.005)
	var true_hits := SensorSuite.scan_tof(truth_lock, world, [], "tof_5ray_plus_cam", null)
	var rej_before := ekf_lock.range_rejected
	var rec_samples: Array[Dictionary] = []
	for h in true_hits:
		var r := float(h.get("range_in", -1.0))
		if r >= 0.0:
			rec_samples.append({"origin_local_in": h["origin_local_in"], "angle_local_rad": float(h["angle_local_rad"]), "range_in": r})
	for _step in range(3):
		for rs in rec_samples:
			ekf_lock.update_range_wall(rs["origin_local_in"], float(rs["angle_local_rad"]), float(rs["range_in"]), world.barriers_in, 0.3, 3.0)
	t.assert_gt(ekf_lock.range_rejected - rej_before, 5, "Wave 1 reproduces range_rejected streak lockout when heading offset == 25 deg")
	var rec_out := ekf_lock.recover_yaw_from_tof_rays(rec_samples, world.barriers_in)
	t.assert_true(bool(rec_out.get("applied", false)), "Wave 1 ToF yaw recovery resolves range_rejected streak")
	var rec_herr_deg := rad_to_deg(absf(SensorSuite.wrap_angle(ekf_lock.get_pose_in().z - truth_lock.z)))
	t.assert_lt(rec_herr_deg, 3.0, "Wave 1 ToF yaw recovery restores heading within 3 deg (got %.2f deg)" % rec_herr_deg)


func _test_v12_wave2_ekf_antiflip_and_cone_scoring(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	t.assert_not_null(catalog, "catalog loads for Wave 2 EKF anti-flip tests")
	if catalog == null:
		return
	var world := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100, "single_plush")
	t.assert_not_null(world, "world builds for Wave 2 EKF anti-flip tests")
	if world == null:
		return

	# 1. Fewer than 4 rays must be rejected cleanly
	var ekf_min := EkfEstimator.new(0.4, 0.015, 0.005)
	ekf_min.init_pose(Vector3(60.0, 15.0, 0.0), 0.4, 0.015, 0.005)
	var tiny_res := ekf_min.recover_yaw_from_tof_rays([
		{"origin_local_in": Vector2(5.0, 0.0), "angle_local_rad": 0.0, "range_in": 20.0},
		{"origin_local_in": Vector2(0.0, 5.0), "angle_local_rad": 1.57, "range_in": 4.0},
		{"origin_local_in": Vector2(0.0, -5.0), "angle_local_rad": -1.57, "range_in": 9.0},
	], world.barriers_in)
	t.assert_false(bool(tiny_res.get("applied", true)), "Wave 2: recover_yaw_from_tof_rays rejects < 4 ray samples")

	# 2. Bounded covariance must refuse a false 180-deg flip in a symmetric straightaway corridor
	var ekf_sym := EkfEstimator.new(0.4, 0.015, 0.005)
	var sym_pose := Vector3(62.0, 12.25, 0.0)
	ekf_sym.init_pose(sym_pose, 0.5, 0.02, 0.005)
	var flipped_truth := Vector3(62.0, 12.25, PI)
	var flipped_hits := SensorSuite.scan_tof(flipped_truth, world, [], "tof_5ray_plus_cam", null)
	var flip_samples: Array[Dictionary] = []
	for fh in flipped_hits:
		var fr := float(fh.get("range_in", -1.0))
		if fr >= 0.0:
			flip_samples.append({"origin_local_in": fh["origin_local_in"], "angle_local_rad": float(fh["angle_local_rad"]), "range_in": fr})
	var flip_res := ekf_sym.recover_yaw_from_tof_rays(flip_samples, world.barriers_in)
	t.assert_false(bool(flip_res.get("applied", true)), "Wave 2: bounded-cov EKF refuses spurious >90 deg symmetry flip")
	t.assert_lt(absf(rad_to_deg(SensorSuite.wrap_angle(ekf_sym.get_pose_in().z - sym_pose.z))), 1.0, "Wave 2: heading untouched when >90 deg flip rejected")

	# 2b. A genuine 180-deg flip against a nearby asymmetric wall is accepted, proving the ambiguity check above
	# distinguishes mirrored straightaway symmetry from real flips. Unbounded covariance enables the wide sweep.
	var ekf_genuine := EkfEstimator.new(0.4, 0.015, 0.005)
	var genuine_assumed := Vector3(10.0, 12.0, 0.0)
	ekf_genuine.init_pose(genuine_assumed, 6.0, 0.05, 0.005)
	var genuine_truth := Vector3(10.0, 12.0, PI)
	var genuine_hits := SensorSuite.scan_tof(genuine_truth, world, [], "tof_5ray_plus_cam", null)
	var genuine_samples: Array[Dictionary] = []
	for gh in genuine_hits:
		var gr := float(gh.get("range_in", -1.0))
		if gr >= 0.0:
			genuine_samples.append({"origin_local_in": gh["origin_local_in"], "angle_local_rad": float(gh["angle_local_rad"]), "range_in": gr})
	t.assert_eq(genuine_samples.size(), 5, "Wave 2: genuine flip fixture yields all five consistent wall rays")
	var genuine_res := ekf_genuine.recover_yaw_from_tof_rays(genuine_samples, world.barriers_in)
	t.assert_true(bool(genuine_res.get("applied", false)), "Wave 2: genuine 180-deg flip with asymmetric wall rays is accepted")
	t.assert_gt(absf(float(genuine_res.get("yaw_shift_deg", 0.0))), 170.0, "Wave 2: accepted genuine case is a real ~180-deg flip")
	var genuine_herr := rad_to_deg(absf(SensorSuite.wrap_angle(ekf_genuine.get_pose_in().z - genuine_truth.z)))
	t.assert_lt(genuine_herr, 3.0, "Wave 2: genuine 180-deg flip restores heading within 3 deg (got %.2f deg)" % genuine_herr)

	# 3. Real 25-deg drift under 20-deg I2C cone recovers cleanly with conservative post-snap covariance (P_xy >= 1.5, P_th >= 0.08)
	var ekf_cone := EkfEstimator.new(0.4, 0.015, 0.005)
	var truth_c := Vector3(75.8, 17.0, deg_to_rad(80.0))
	var drifted_c := Vector3(75.8, 17.0, deg_to_rad(55.0))
	ekf_cone.init_pose(drifted_c, 0.4, 0.015, 0.005)
	var cone_samples: Array[Dictionary] = []
	var half_c := deg_to_rad(10.0)
	for r_spec in SensorSuite.get_tof_rays("tof_5ray_plus_cam"):
		var lo := Vector2(float(r_spec["forward_in"]), float(r_spec["lateral_in"]))
		var al := float(r_spec["angle_rad"])
		var ro := SensorSuite.to_world(truth_c, lo)
		var min_d := INF
		for si in range(3):
			var frac := -1.0 + float(si)
			var d_s := ekf_cone._ray_cast_barriers_fast(ro, truth_c.z + al + frac * half_c, world.barriers_in, SensorSuite.MAX_RANGE_IN, world.barriers_version)
			if d_s >= 0.0 and d_s < min_d:
				min_d = d_s
		if not is_inf(min_d):
			cone_samples.append({"origin_local_in": lo, "angle_local_rad": al, "range_in": min_d})
	var cone_res := ekf_cone.recover_yaw_from_tof_rays(cone_samples, world.barriers_in, SensorSuite.MAX_RANGE_IN, 20.0, 3, world.barriers_version)
	t.assert_true(bool(cone_res.get("applied", false)), "Wave 2: 20-deg cone ToF recovery resolves genuine 25-deg yaw drift")
	var cone_herr := rad_to_deg(absf(SensorSuite.wrap_angle(ekf_cone.get_pose_in().z - truth_c.z)))
	t.assert_lt(cone_herr, 3.0, "Wave 2: 20-deg cone ToF recovery restores heading within 3 deg (got %.2f deg)" % cone_herr)
	t.assert_true(float(ekf_cone._P[0][0]) >= 1.5, "Wave 2: conservative post-snap P_xx >= 1.5")
	t.assert_true(float(ekf_cone._P[1][1]) >= 1.5, "Wave 2: conservative post-snap P_yy >= 1.5")
	t.assert_true(float(ekf_cone._P[2][2]) >= 0.08, "Wave 2: conservative post-snap P_th >= 0.08")


func _test_v12_wave6_ekf_h2_gate_floor(t: TestHarness) -> void:
	var fx := _make_fixture()
	var world: RulesetWorld = fx["world"]
	var barriers_polys := SensorSuite.barriers_to_polygons(world.barriers_in)
	var wall_x := world.walls_inner_in.position.x
	var heading_to_wall := PI
	var scan_ang := 0.12

	# Control: a head-on wall ray has ~zero h2 lever, so the default gate and the sub-1.0 floor both accept.
	var ctrl_pose := Vector3(wall_x + 1.0, 10.0, heading_to_wall)
	var ctrl_meas := SensorSuite.ray_cast_polygons(SensorSuite.to_world(ctrl_pose, Vector2.ZERO), ctrl_pose.z, barriers_polys, SensorSuite.MAX_RANGE_IN)
	t.assert_gt(ctrl_meas, 0.0, "Wave 6: head-on wall ray hits for the small-h2 control")
	var ctrl_ekf := EkfEstimator.new()
	ctrl_ekf.init_pose(ctrl_pose)
	t.assert_true(ctrl_ekf.update_range_wall(Vector2.ZERO, 0.0, ctrl_meas, world.barriers_in), "Wave 6: default max_h2 gate accepts a small-h2 head-on wall ray")
	var ctrl_tight := EkfEstimator.new()
	ctrl_tight.init_pose(ctrl_pose)
	t.assert_true(ctrl_tight.update_range_wall(Vector2.ZERO, 0.0, ctrl_meas, world.barriers_in, EkfEstimator.TOF_RANGE_NOISE_IN, EkfEstimator.TOF_GATE_SIGMA, SensorSuite.MAX_RANGE_IN, 0.0, 1, 0.4), "Wave 6: 0.4 max_h2 floor still accepts small-h2 head-on ray")

	# Direct fixed tight case: 3.5 in off the west wall face at y=10.0, 0.12 rad ray. The h2 lever is
	# ~0.42, above the 0.4 tight gate yet well under the old 1.0 floor, so the split must happen here
	# without depending on scan order.
	var tight_pose := Vector3(wall_x + 3.5, 10.0, heading_to_wall)
	var tight_meas := SensorSuite.ray_cast_polygons(SensorSuite.to_world(tight_pose, Vector2.ZERO), tight_pose.z + scan_ang, barriers_polys, SensorSuite.MAX_RANGE_IN)
	t.assert_gt(tight_meas, 0.0, "Wave 6: fixed 3.5 in offset ray hits the west wall")
	var tight_lever := tight_meas * tan(scan_ang)
	t.assert_lt(tight_lever, 1.0, "Wave 6: fixed 3.5 in case keeps h2 lever %.3f under the old 1.0 floor" % tight_lever)
	t.assert_true(tight_lever > 0.4 and tight_lever < 0.6, "Wave 6: fixed 3.5 in case h2 lever %.3f stays inside the 0.4-0.6 split band" % tight_lever)
	var tight_low := EkfEstimator.new()
	var tight_hi := EkfEstimator.new()
	var tight_sentinel := EkfEstimator.new()
	tight_low.init_pose(tight_pose)
	tight_hi.init_pose(tight_pose)
	tight_sentinel.init_pose(tight_pose)
	t.assert_false(tight_low.update_range_wall(Vector2.ZERO, scan_ang, tight_meas, world.barriers_in, EkfEstimator.TOF_RANGE_NOISE_IN, EkfEstimator.TOF_GATE_SIGMA, SensorSuite.MAX_RANGE_IN, 0.0, 1, 0.4), "Wave 6: 0.4 tight gate rejects the fixed 3.5 in oblique wall ray")
	t.assert_true(tight_hi.update_range_wall(Vector2.ZERO, scan_ang, tight_meas, world.barriers_in, EkfEstimator.TOF_RANGE_NOISE_IN, EkfEstimator.TOF_GATE_SIGMA, SensorSuite.MAX_RANGE_IN, 0.0, 1, 400.0), "Wave 6: 400.0 gate accepts the identical fixed 3.5 in oblique wall ray")
	t.assert_true(tight_sentinel.update_range_wall(Vector2.ZERO, scan_ang, tight_meas, world.barriers_in, EkfEstimator.TOF_RANGE_NOISE_IN, EkfEstimator.TOF_GATE_SIGMA, SensorSuite.MAX_RANGE_IN, 0.0, 1, 0.0), "Wave 6: max_h2_jac 0.0 sentinel accepts the tight ray via default 400 semantics")

	# Self-validating scan along the west wall: an oblique ray grows the h2 lever with range until the 0.4
	# gate rejects while the 400.0 gate (default) still accepts the identical pose/covariance/ray inputs.
	var found := {}
	for oi in range(19):
		var offset := 1.0 + 0.5 * float(oi)
		for yi in range(61):
			var wy := 10.0 + 0.5 * float(yi)
			var pose := Vector3(wall_x + offset, wy, heading_to_wall)
			var meas := SensorSuite.ray_cast_polygons(SensorSuite.to_world(pose, Vector2.ZERO), pose.z + scan_ang, barriers_polys, SensorSuite.MAX_RANGE_IN)
			if meas < 0.0:
				continue
			var e_low := EkfEstimator.new()
			var e_hi := EkfEstimator.new()
			e_low.init_pose(pose)
			e_hi.init_pose(pose)
			var same_state := (e_low._x == e_hi._x) and (e_low._P == e_hi._P)
			var low_ok := e_low.update_range_wall(Vector2.ZERO, scan_ang, meas, world.barriers_in, EkfEstimator.TOF_RANGE_NOISE_IN, EkfEstimator.TOF_GATE_SIGMA, SensorSuite.MAX_RANGE_IN, 0.0, 1, 0.4)
			var hi_ok := e_hi.update_range_wall(Vector2.ZERO, scan_ang, meas, world.barriers_in, EkfEstimator.TOF_RANGE_NOISE_IN, EkfEstimator.TOF_GATE_SIGMA, SensorSuite.MAX_RANGE_IN, 0.0, 1, 400.0)
			if hi_ok and not low_ok:
				found = {"offset": offset, "y": wy, "meas": meas, "same_state": same_state}
				break
		if not found.is_empty():
			break
	t.assert_false(found.is_empty(), "Wave 6: wall scan finds a pose where max_h2=400 accepts and max_h2=0.4 rejects")
	if found.is_empty():
		return
	t.assert_lt(float(found["meas"]) * tan(scan_ang), 1.0, "H2 gate: found case has lever < old 1.0 floor (got %.3f)" % (float(found["meas"]) * tan(scan_ang)))
	t.assert_true(bool(found["same_state"]), "Wave 6: both EKFs share identical pose/covariance inputs before the gate split")
	t.assert_true(float(found["offset"]) >= 1.0 and float(found["offset"]) <= 10.0, "Wave 6: found case offset stays inside the 1.0-10.0 in scan bound")
	t.assert_eq(float(found["offset"]), 3.5, "Wave 6: first qualifying scan case is the deterministic 3.5 in offset")
	t.assert_eq(float(found["y"]), 10.0, "Wave 6: first qualifying scan case is the deterministic y=10.0 row")
	t.assert_true(float(found["y"]) >= 10.0 and float(found["y"]) <= 40.0, "Wave 6: found case y stays inside the 10-40 in scan bound")
	t.assert_gt(float(found["meas"]) * tan(scan_ang), 0.4, "Wave 6: found rejection case has h2 lever %.3f above the 0.4 floor" % (float(found["meas"]) * tan(scan_ang)))
	t.assert_lt(float(found["meas"]), 10.0, "Wave 6: found rejection case stays inside the short-range scan bound (range %.2f in)" % float(found["meas"]))


func _test_v12_wave4_pico2_200hz_accumulator_slipped_enc_and_shaping(t: TestHarness) -> void:
	var fx := _make_fixture()
	var catalog: ArenaCatalog = fx["catalog"]
	var world: RulesetWorld = fx["world"]
	var cfg: RobotConfig = fx["cfg"]
	var layout: ArenaLayoutModel = fx["layout"]

	# 1. Exact 200 Hz (5.0 ms) accumulator across 120 Hz (8.333 ms) ticks: 3 frames -> 5 ticks (1-2-2), 120 frames -> 200 ticks
	var mc := MissionController.new()
	mc.reset(world, cfg, layout, {"catalog": catalog, "controller_mode": "sensed_recovery", "pico2_firmware_loop_enabled": true})
	var dt_120 := 1.0 / 120.0
	mc._step_pico2_firmware_loop(0.8, 0.0, 0.0, 0.0, dt_120, Vector2.ZERO)
	t.assert_eq(mc._pico2_tick_count, 1, "Wave 4: 1st 120 Hz tick runs exactly 1 x 5.0 ms Pico 2 step")
	mc._step_pico2_firmware_loop(0.8, 0.0, 0.0, 0.0, dt_120, Vector2.ZERO)
	t.assert_eq(mc._pico2_tick_count, 3, "Wave 4: 2nd 120 Hz tick runs exactly 2 x 5.0 ms Pico 2 steps (cum=3)")
	mc._step_pico2_firmware_loop(0.8, 0.0, 0.0, 0.0, dt_120, Vector2.ZERO)
	t.assert_eq(mc._pico2_tick_count, 5, "Wave 4: 3rd 120 Hz tick runs exactly 2 x 5.0 ms Pico 2 steps (cum=5)")
	for _k in range(117):
		mc._step_pico2_firmware_loop(0.8, 0.0, 0.0, 0.0, dt_120, Vector2.ZERO)
	t.assert_eq(mc._pico2_tick_count, 200, "Wave 4: 120 ticks at 120 Hz (1.000 s) run exactly 200 x 5.0 ms Pico 2 ticks")

	# 2. Slipped encoder_delta genuinely drives the 200 Hz WheelSpeedController PI error
	var mc_slip := MissionController.new()
	mc_slip.reset(world, cfg, layout, {"catalog": catalog, "controller_mode": "sensed_recovery", "pico2_firmware_loop_enabled": true})
	var mc_fast := MissionController.new()
	mc_fast.reset(world, cfg, layout, {"catalog": catalog, "controller_mode": "sensed_recovery", "pico2_firmware_loop_enabled": true})
	# Identical fallback cur_v_m_s=0.4, but mc_slip receives 0 encoder ticks (stalled wheel) while mc_fast receives high encoder ticks
	for _s in range(12):
		mc_slip._step_pico2_firmware_loop(0.6, 0.0, 0.4, 0.0, dt_120, Vector2.ZERO)
		mc_fast._step_pico2_firmware_loop(0.6, 0.0, 0.4, 0.0, dt_120, Vector2(28.0, 28.0))
	t.assert_gt(mc_slip._pico2_pi_int_l, mc_fast._pico2_pi_int_l + 0.01, "Wave 4: slipped encoder_delta=0 winds PI integrator higher than fast encoder ticks")
	t.assert_gt(mc_slip._pico2_last_duty_l, mc_fast._pico2_last_duty_l + 0.05, "Wave 4: slipped encoder_delta genuinely shifts 200 Hz PWM duty output")

	# 3. _reset_pico2_loop_state cleanly zeroes DriveShaper + PI state on stall/phase transitions
	mc_slip._reset_pico2_loop_state()
	t.assert_near(mc_slip._pico2_shaper_speed_m_s, 0.0, 1e-9, "Wave 4: reset clears DriveShaper speed")
	t.assert_near(mc_slip._pico2_shaper_yaw_rad_s, 0.0, 1e-9, "Wave 4: reset clears DriveShaper yaw_rate")
	t.assert_near(mc_slip._pico2_pi_int_l, 0.0, 1e-9, "Wave 4: reset clears left PI integrator")
	t.assert_near(mc_slip._pico2_pi_int_r, 0.0, 1e-9, "Wave 4: reset clears right PI integrator")

	# 3b. step() internal branch keeps Pico 2 state across LAP ticks but resets it on an EXCHANGE subphase switch
	var mc_ik := MissionController.new()
	mc_ik.reset(world, cfg, layout, {"catalog": catalog, "controller_mode": "sensed_recovery", "pico2_firmware_loop_enabled": true})
	mc_ik._phase = "LAP"
	mc_ik._pico2_prev_phase = "LAP"
	mc_ik._pico2_prev_rec_phase = ""
	mc_ik._pico2_tick_count = 500
	mc_ik._pico2_pi_int_l = 99.0
	# Preset an over-speed roll so the saturated PI integrator is not held flat by anti-windup on the kept-state leg
	mc_ik._sim_vx_m_s = 1.0
	mc_ik.step({"phase_override": "LAP", "encoder_delta": Vector2.ZERO, "sim_time_s": 1.0, "flag_up": false}, dt_120)
	t.assert_gt(mc_ik._pico2_tick_count, 500, "Wave 4: LAP-to-LAP step() internal branch keeps _pico2_tick_count (only the call's substeps add)")
	t.assert_ne(mc_ik._pico2_pi_int_l, 99.0, "Wave 4: LAP-to-LAP step() internal branch keeps PI state and its 200 Hz loop still integrates")
	mc_ik._phase = "EXCHANGE"
	mc_ik._exchange_subphase = "stage_blue"
	mc_ik._pico2_tick_count = 999
	mc_ik._pico2_pi_int_l = 99.0
	mc_ik.step({"phase_override": "EXCHANGE", "encoder_delta": Vector2.ZERO, "sim_time_s": 1.1, "flag_up": false}, dt_120)
	t.assert_lt(mc_ik._pico2_tick_count, 10, "Wave 4: EXCHANGE subphase switch resets _pico2_tick_count before the call's substeps")
	t.assert_eq(mc_ik._pico2_prev_phase, "EXCHANGE", "Wave 4: step() internal branch records the switched prev phase")
	t.assert_eq(mc_ik._pico2_prev_exch_sub, "stage_blue", "Wave 4: step() internal branch records the switched prev exchange subphase")
	t.assert_ne(mc_ik._pico2_pi_int_l, 99.0, "Wave 4: EXCHANGE subphase switch resets the left PI integrator")

	# 4. Wider EXIT_PIT divider arc when pico2_loop is enabled
	var mc_p2 := MissionController.new()
	mc_p2.reset(world, cfg, layout, {"catalog": catalog, "controller_mode": "sensed_recovery", "contact_aware_lanes": true, "pit_align_entry": true, "pico2_firmware_loop_enabled": true})
	mc_p2._route_planner.rebuild_exit_pit_route(Vector3(10.0, 24.0, PI), [], 0.0)
	var ex_r: MissionController.RoutePath = mc_p2._routes["EXIT_PIT"]
	var max_y_top := 0.0
	for p in ex_r.pts:
		if p.x >= 23.0 and p.x <= 32.0:
			max_y_top = maxf(max_y_top, p.y)
	t.assert_true(max_y_top >= 39.5, "Wave 4: pico2_loop EXIT_PIT widens north divider arc (max_y=%.2f >= 39.5)" % max_y_top)

	# 5. step() feeds the 200 Hz loop from 120 Hz external-pose frames, then the setter reset must clear all extended state
	var mc_step := MissionController.new()
	mc_step.reset(world, cfg, layout, {"catalog": catalog, "controller_mode": "sensed_recovery", "pico2_firmware_loop_enabled": true})
	mc_step._phase = "LAP"
	mc_step._set_route_for_phase("LAP")
	mc_step._last_v_cmd = 0.6
	var step_pose := mc_step._sim_pose_in
	var step_state := {"pose_in": step_pose, "encoder_delta": Vector2(20.0, 20.0), "v_in_s": 0.0, "w_rad_s": 0.0, "flag_up": true}
	var accum_advance := 0.0
	var prev_accum := mc_step._pico2_accum_s
	var prev_ticks := mc_step._pico2_tick_count
	for _i in range(3):
		mc_step.step(step_state, dt_120)
		accum_advance += (mc_step._pico2_accum_s - prev_accum) + float(mc_step._pico2_tick_count - prev_ticks) * MissionController.PICO2_DT_S
		prev_accum = mc_step._pico2_accum_s
		prev_ticks = mc_step._pico2_tick_count
	t.assert_near(accum_advance, 3.0 * dt_120, 1e-9, "Wave 4: step() advances _pico2_accum_s by ~3/120 s of 120 Hz frame time")
	t.assert_true(mc_step._pico2_accum_s >= 0.0 and mc_step._pico2_accum_s < MissionController.PICO2_DT_S, "Wave 4: residual pico2 accumulator stays inside one 5 ms tick")
	t.assert_eq(mc_step._pico2_tick_count, 5, "Wave 4: step() runs 5 x 200 Hz Pico 2 ticks across 3 x 120 Hz frames")
	t.assert_gt(mc_step._pico2_shaper_speed_m_s, 0.0, "Wave 4: step()-driven DriveShaper speed is nonzero")
	mc_step._pico2_accum_s = 0.123
	mc_step._pico2_tick_count = 77
	mc_step.set_pico2_firmware_loop_enabled(false)
	t.assert_false(mc_step.pico2_firmware_loop_enabled, "Wave 4: setter disables pico2 firmware loop")
	t.assert_near(mc_step._pico2_accum_s, 0.0, 1e-12, "Wave 4: setter reset clears _pico2_accum_s")
	t.assert_eq(mc_step._pico2_carry_enc, Vector2.ZERO, "Wave 4: setter reset clears _pico2_carry_enc")
	t.assert_eq(mc_step._pico2_enc_accum, Vector2.ZERO, "Wave 4: setter reset clears _pico2_enc_accum")
	t.assert_eq(mc_step._pico2_enc_counts, Vector2i.ZERO, "Wave 4: setter reset clears _pico2_enc_counts")
	t.assert_eq(mc_step._pico2_tick_count, 0, "Wave 4: setter reset clears _pico2_tick_count")
	t.assert_eq(mc_step._pico2_prev_phase, "", "Wave 4: setter reset clears _pico2_prev_phase")
	t.assert_eq(mc_step._pico2_prev_rec_phase, "", "Wave 4: setter reset clears _pico2_prev_rec_phase")
	t.assert_eq(mc_step._pico2_prev_exch_sub, "", "Wave 4: setter reset clears _pico2_prev_exch_sub")


func _test_v13_ekf_plush_occlusion_and_large_jump_consensus(t: TestHarness) -> void:
	var fx := _make_fixture()
	var world: RulesetWorld = fx["world"]
	var cfg: RobotConfig = fx["cfg"]
	var lay: ArenaLayoutModel = fx["layout"]

	# 1. _is_ray_occluded_by_sensed_polys catches close-range plush hits even when sensor origin
	#    lies INSIDE the 0.75-in padded VehicleMap polygon (where ray_cast_polygons hits the far face).
	var mc := MissionController.new()
	mc.reset(world, cfg, lay, {"controller_mode": "sensed_recovery", "catalog": fx["catalog"]})
	var plush_obs := [{"id": "p0", "kind": "plush_guide", "cx_in": 70.8, "cy_in": 8.4, "yaw_rad": 0.0, "length_in": 8.4, "width_in": 4.8}]
	var sensed_polys := SensorSuite.obstacles_to_polygons(plush_obs, 0.75)
	var ro_inside := Vector2(66.1, 8.35)
	t.assert_true(SensorSuite.point_in_convex(ro_inside, sensed_polys[0]), "v13 1E: fixture origin lies inside padded vmap polygon")
	t.assert_true(
		mc._is_ray_occluded_by_sensed_polys(ro_inside, 0.075, 2.5, 28.9, sensed_polys),
		"v13 1E: close plush ray with origin inside padded polygon is recognized as occluded"
	)
	t.assert_false(
		mc._is_ray_occluded_by_sensed_polys(Vector2(61.3, 3.0), -0.5 * PI, 2.15, 2.13, sensed_polys),
		"v13 1E: unobstructed south-wall ray is NOT falsely occluded"
	)
	t.assert_false(
		mc._is_ray_occluded_by_sensed_polys(ro_inside, 0.075, 2.5, 4.7, sensed_polys),
		"v13 1E: close drifted real-wall ray (< 5.0 in short of d_wall_ekf) is NOT falsely swallowed"
	)
	t.assert_false(
		mc._is_ray_occluded_by_sensed_polys(Vector2(65.0, 8.35), 0.075, 2.5, 10.0, []),
		"v13 1E: empty sensed_polys never occludes"
	)

	# 2. recover_yaw_from_tof_rays rejects a 78-deg wall-aliasing hallucination when bounded EKF pose
	#    is accurate (cur_inliers >= 3) and only 5/9 rays (4 short plush hits + 1 wall) match the bogus heading.
	var ekf := EkfEstimator.new(0.4, 0.015, 0.005)
	var true_pose := Vector3(62.07, 8.13, deg_to_rad(4.0))
	var est_pose := Vector3(61.11, 7.98, deg_to_rad(4.3))
	ekf.init_pose(est_pose, 2.2, 0.01, 0.005)
	var cluttered_samples: Array[Dictionary] = [
		{"origin_local_in": Vector2(5.0, 0.0), "angle_local_rad": 0.0, "range_in": 2.5},
		{"origin_local_in": Vector2(5.0, 0.0), "angle_local_rad": deg_to_rad(20.0), "range_in": 2.9},
		{"origin_local_in": Vector2(5.0, 0.0), "angle_local_rad": deg_to_rad(-20.0), "range_in": 2.5},
		{"origin_local_in": Vector2(5.0, 0.0), "angle_local_rad": deg_to_rad(32.0), "range_in": 3.8},
		{"origin_local_in": Vector2(5.0, 0.0), "angle_local_rad": deg_to_rad(-32.0), "range_in": 10.3},
		{"origin_local_in": Vector2(5.0, 2.0), "angle_local_rad": deg_to_rad(30.0), "range_in": 33.856},
		{"origin_local_in": Vector2(5.0, -2.0), "angle_local_rad": deg_to_rad(-30.0), "range_in": 2.656},
		{"origin_local_in": Vector2(0.0, 5.0), "angle_local_rad": 0.5 * PI, "range_in": 2.384},
		{"origin_local_in": Vector2(0.0, -5.0), "angle_local_rad": -0.5 * PI, "range_in": 2.146},
	]
	var rec_clutter := ekf.recover_yaw_from_tof_rays(cluttered_samples, world.barriers_in)
	t.assert_false(bool(rec_clutter.get("applied", true)), "v13 1E: bounded EKF rejects 78-deg plush-clutter yaw hallucination")
	var herr_after := rad_to_deg(absf(SensorSuite.wrap_angle(ekf.get_pose_in().z - true_pose.z)))
	t.assert_lt(herr_after, 1.0, "v13 1E: accurate gyro heading preserved under plush clutter (herr=%.2f deg)" % herr_after)


func run(t: TestHarness) -> void:
	_test_ekf_analytic_jacobians_and_cov_trace(t)
	_test_sensed_recovery_ekf_fix_and_80hz_surrogate(t)
	_test_item5_tof_variance_wall_rays_and_flags(t)
	_test_sensed_rl_obs_gating_and_start_triggers(t)
	_test_item16_pico2_loop_and_item20_mlp_jacobian(t)
	_test_wave1_zero_leak_persistent_workers_ekf_parity_and_physics_only(t)
	_test_v12_wave2_ekf_antiflip_and_cone_scoring(t)
	_test_v12_wave6_ekf_h2_gate_floor(t)
	_test_v12_wave4_pico2_200hz_accumulator_slipped_enc_and_shaping(t)
	_test_wave0_ekf_contact_heading_spike_repro(t)
	_test_v13_ekf_plush_occlusion_and_large_jump_consensus(t)
