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


func run(t: TestHarness) -> void:
	_test_ekf_analytic_jacobians_and_cov_trace(t)
	_test_sensed_recovery_ekf_fix_and_80hz_surrogate(t)
	_test_item5_tof_variance_wall_rays_and_flags(t)
	_test_sensed_rl_obs_gating_and_start_triggers(t)
	_test_item16_pico2_loop_and_item20_mlp_jacobian(t)
