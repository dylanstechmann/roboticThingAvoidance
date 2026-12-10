extends RefCounted


func run(t: TestHarness) -> void:
	_test_elliptic_friction_circle_and_load_transfer(t)
	_test_wheelspin_encoder_slip_and_lr_asymmetry(t)
	_test_energy_and_thermal_helpers(t)
	_test_hardware_noise_profile_extensions(t)
	await _test_robot_rig_stall_com_slip_energy_and_bare_floor_presets(t)


func _test_elliptic_friction_circle_and_load_transfer(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	t.assert_not_null(catalog, "catalog loads")
	if catalog == null:
		return
	var cfg := RobotConfig.default_config(catalog)
	var mu := 0.50

	# 1. Straight motion: symmetric normal loads and pure Coulomb cap
	var straight := RobotDynamics.wheel_commands_to_forces(cfg, 0.8, 0.0, 0.30, 0.0, mu)
	t.assert_near(float(straight["normal_l_n"]), float(straight["normal_r_n"]), 1e-5, "straight motion keeps N_L == N_R")
	t.assert_near(float(straight["lat_force_total_n"]), 0.0, 1e-5, "straight motion has zero lateral force")
	t.assert_near(
		float(straight["long_cap_l_n"]),
		mu * float(straight["normal_l_n"]),
		1e-5,
		"straight motion longitudinal cap equals mu * N_L"
	)

	# 2. Lateral load transfer during CCW turn (v > 0, w > 0 => ay > 0 => outer right wheel gains load)
	var ccw_turn := RobotDynamics.wheel_commands_to_forces(cfg, 0.6, 0.3, 0.45, 2.2, mu)
	t.assert_gt(float(ccw_turn["normal_r_n"]), float(ccw_turn["normal_l_n"]), "CCW turn transfers normal load to right wheel")
	t.assert_near(
		float(ccw_turn["normal_l_n"]) + float(ccw_turn["normal_r_n"]),
		float(straight["normal_l_n"]) + float(straight["normal_r_n"]),
		1e-4,
		"lateral load transfer conserves total driven normal load"
	)

	# CW turn (v > 0, w < 0 => ay < 0 => outer left wheel gains load)
	var cw_turn := RobotDynamics.wheel_commands_to_forces(cfg, 0.6, -0.3, 0.45, -2.2, mu)
	t.assert_gt(float(cw_turn["normal_l_n"]), float(cw_turn["normal_r_n"]), "CW turn transfers normal load to left wheel")

	# 3. Elliptic friction circle reduces longitudinal traction cap when lateral cornering force is high
	var lat_cap_l := mu * float(ccw_turn["normal_l_n"])
	var expected_elliptic_l := mu * float(ccw_turn["normal_l_n"]) * sqrt(maxf(0.0, 1.0 - pow(float(ccw_turn["lat_force_l_n"]) / maxf(1e-6, lat_cap_l), 2.0)))
	t.assert_near(float(ccw_turn["long_cap_l_n"]), expected_elliptic_l, 1e-4, "left wheel longitudinal cap follows elliptic friction circle")
	t.assert_lt(float(ccw_turn["long_cap_l_n"]), mu * float(ccw_turn["normal_l_n"]) - 1e-3, "cornering lateral load reduces left longitudinal traction cap")

	# Heavy lateral scrub saturates elliptic circle strongly
	var high_scrub := RobotDynamics.wheel_commands_to_forces(cfg, 1.0, 0.0, 0.30, 0.0, 0.35, {}, {"current_lat_m_s": 0.40})
	t.assert_lt(float(high_scrub["long_cap_l_n"]), 0.25 * mu * float(high_scrub["normal_l_n"]), "heavy lateral slip sharply shrinks longitudinal elliptic cap")

	# 4. Longitudinal acceleration load transfer (ax > 0 vs ax < 0)
	var accel_fwd := RobotDynamics.wheel_commands_to_forces(cfg, 0.8, 0.0, 0.2, 0.0, mu, {}, {"ax_m_s2": 4.0})
	var brake_fwd := RobotDynamics.wheel_commands_to_forces(cfg, -0.8, 0.0, 0.2, 0.0, mu, {}, {"ax_m_s2": -4.0})
	t.assert_lt(
		float(accel_fwd["normal_l_n"]) + float(accel_fwd["normal_r_n"]),
		float(brake_fwd["normal_l_n"]) + float(brake_fwd["normal_r_n"]),
		"forward acceleration vs braking shifts normal load via ax"
	)


func _test_wheelspin_encoder_slip_and_lr_asymmetry(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return
	var cfg := RobotConfig.default_config(catalog)

	# Wheelspin on low-mu floor causes omega_enc > omega_ground
	var spin_dyn := RobotDynamics.wheel_commands_to_forces(cfg, 1.0, 0.0, 0.25, 0.0, 0.12)
	t.assert_gt(float(spin_dyn["slip_ratio_l"]), 0.2, "low mu full throttle produces wheelspin slip_ratio_l > 0.2")
	t.assert_gt(float(spin_dyn["omega_enc_l"]), float(spin_dyn["omega_ground_l"]), "wheelspin causes omega_enc_l to over-report vs omega_ground_l")
	var expected_omega_enc := float(spin_dyn["omega_ground_l"]) * (1.0 + 0.35 * float(spin_dyn["slip_ratio_l"]))
	t.assert_near(float(spin_dyn["omega_enc_l"]), expected_omega_enc, 1e-5, "omega_enc matches omega_ground * (1 + sign(omega*u)*0.35*s)")

	# Wave 0 v12: reverse wheelspin must ALSO over-report magnitude (|omega_enc| > |omega_ground|),
	# while opposing-direction braking lockup under-reports magnitude (|omega_enc| < |omega_ground|).
	var rev_spin_dyn := RobotDynamics.wheel_commands_to_forces(cfg, -1.0, 0.0, -0.25, 0.0, 0.12)
	t.assert_gt(float(rev_spin_dyn["slip_ratio_l"]), 0.2, "Wave 0: low mu full reverse produces wheelspin slip_ratio_l > 0.2")
	t.assert_lt(float(rev_spin_dyn["omega_enc_l"]), float(rev_spin_dyn["omega_ground_l"]), "Wave 0: reverse wheelspin makes omega_enc_l more negative than omega_ground_l")
	t.assert_gt(absf(float(rev_spin_dyn["omega_enc_l"])), absf(float(rev_spin_dyn["omega_ground_l"])), "Wave 0: reverse wheelspin over-reports wheel speed magnitude")
	var expected_rev_enc := float(rev_spin_dyn["omega_ground_l"]) * (1.0 + 0.35 * float(rev_spin_dyn["slip_ratio_l"]))
	t.assert_near(float(rev_spin_dyn["omega_enc_l"]), expected_rev_enc, 1e-5, "Wave 0: reverse wheelspin matches omega_ground * (1 + 0.35*s)")
	var fwd_brake_enc := RobotDynamics.compute_slipped_encoder_omega(10.0, -1.0, 0.5)
	var rev_brake_enc := RobotDynamics.compute_slipped_encoder_omega(-10.0, 1.0, 0.5)
	t.assert_near(fwd_brake_enc, 10.0 * (1.0 - 0.35 * 0.5), 1e-5, "Wave 0: forward braking slip under-reports speed")
	t.assert_near(rev_brake_enc, -10.0 * (1.0 - 0.35 * 0.5), 1e-5, "Wave 0: reverse braking slip under-reports speed magnitude")

	# High-mu gentle cruise has zero wheelspin and exact encoder match
	var grip_dyn := RobotDynamics.wheel_commands_to_forces(cfg, 0.25, 0.0, 0.14, 0.0, 1.2)
	t.assert_near(float(grip_dyn["slip_ratio_l"]), 0.0, 1e-6, "high mu gentle cruise has zero left slip")
	t.assert_near(float(grip_dyn["omega_enc_l"]), float(grip_dyn["omega_ground_l"]), 1e-6, "zero slip gives omega_enc == omega_ground")

	# Asymmetric k_rpm_per_duty_l/r at speed causes differential pull
	var asym_dyn := RobotDynamics.wheel_commands_to_forces(
		cfg, 0.7, 0.0, 0.35, 0.0, 1.0,
		{"is_nominal": false, "k_rpm_per_duty_l": 168.0, "k_rpm_per_duty_r": 132.0}
	)
	t.assert_gt(float(asym_dyn["left_force_n"]), float(asym_dyn["right_force_n"]), "higher k_rpm_per_duty_l pulls harder at speed than right")
	t.assert_lt(float(asym_dyn["yaw_torque_nm"]), 0.0, "higher left drive force yields negative yaw torque (veers right)")

	# Asymmetric deadband_duty_l/r blocks sub-deadband left command while driving right
	var db_dyn := RobotDynamics.wheel_commands_to_forces(
		cfg, 0.12, 0.0, 0.0, 0.0, 1.0,
		{"is_nominal": false, "deadband_duty_l": 0.18, "deadband_duty_r": 0.02}
	)
	t.assert_near(float(db_dyn["eff_duty_l"]), 0.0, 1e-6, "command below deadband_duty_l yields zero eff_duty_l")
	t.assert_near(float(db_dyn["left_force_n"]), 0.0, 1e-6, "command below deadband_duty_l yields zero left force")
	t.assert_gt(float(db_dyn["right_force_n"]), 0.0, "command above deadband_duty_r drives right wheel")

	# Per-side tau_s first-order lag filter
	var lag_dyn := RobotDynamics.wheel_commands_to_forces(
		cfg, 1.0, 0.0, 0.0, 0.0, 1.0,
		{"is_nominal": false, "tau_s_l": 0.12, "tau_s_r": 0.0},
		{"prev_duty_l": 0.0, "prev_duty_r": 0.0, "dt": 0.01}
	)
	t.assert_lt(float(lag_dyn["lagged_duty_l"]), 0.20, "tau_s_l=0.12s lags step command at dt=0.01s")
	t.assert_near(float(lag_dyn["lagged_duty_r"]), 1.0, 1e-6, "tau_s_r=0.0s tracks step command immediately")


func _test_energy_and_thermal_helpers(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return
	var cfg := RobotConfig.default_config(catalog)
	var r_arm := RobotDynamics.compute_winding_armature_ohm(cfg)
	t.assert_near(r_arm, 12.0 / 5.5, 1e-3, "armature resistance derived from V_rated / I_stall")

	var e_mwh := 0.0
	e_mwh = RobotDynamics.step_energy_mwh(e_mwh, 36.0, 1.0)
	t.assert_near(e_mwh, 10.0, 1e-5, "36 W for 1 s consumes exactly 10.0 mWh")

	var dt_c := 0.0
	for _i in range(40):
		dt_c = RobotDynamics.step_thermal_delta_c(dt_c, 5.0, 5.0, r_arm, 0.1)
	t.assert_gt(dt_c, 5.0, "sustained 5 A per motor raises winding delta_T")

	var cooled := RobotDynamics.step_thermal_delta_c(dt_c, 0.0, 0.0, r_arm, 0.2)
	t.assert_lt(cooled, dt_c, "zero current cools winding delta_T via thermal resistance")


func _test_hardware_noise_profile_extensions(t: TestHarness) -> void:
	var h_nom := HardwareNoiseProfile.sample_realization("nominal", 100)
	t.assert_true(bool(h_nom.get("is_nominal", false)), "nominal realization stays is_nominal=true")
	t.assert_near(float(h_nom.get("tof_noise_in", 99.0)), 0.0, 1e-6, "nominal tof_noise_in == 0")
	t.assert_near(float(h_nom.get("tof_dropout_prob", 99.0)), 0.0, 1e-6, "nominal tof_dropout_prob == 0")
	t.assert_near(float(h_nom.get("tof_grazing_dropout_prob", 99.0)), 0.0, 1e-6, "nominal grazing dropout == 0")
	t.assert_false(bool(h_nom.get("reflectance_scuff_dropout", true)), "nominal reflectance_scuff_dropout == false")
	t.assert_false(bool(h_nom.get("realistic_i2c_tof", true)), "nominal realistic_i2c_tof == false")
	t.assert_near(float(h_nom.get("motor_scale_l", 0.0)), 1.0, 1e-6, "nominal motor_scale_l == 1.0")
	t.assert_near(float(h_nom.get("tau_s_l", 99.0)), 0.0, 1e-6, "nominal tau_s_l == 0.0")
	t.assert_near(HardwareNoiseProfile.oblique_tof_dropout_prob(85.0, h_nom), 0.0, 1e-6, "nominal oblique grazing dropout stays 0")

	var h_bc := HardwareNoiseProfile.sample_realization("bench_conservative", 104)
	var p_perp := HardwareNoiseProfile.oblique_tof_dropout_prob(15.0, h_bc)
	var p_grazing := HardwareNoiseProfile.oblique_tof_dropout_prob(82.0, h_bc)
	t.assert_near(p_perp, float(h_bc["tof_dropout"]), 1e-6, "normal incidence uses base tof_dropout")
	t.assert_gt(p_grazing, p_perp + 0.15, "oblique incidence > 68 deg increases ToF dropout probability")
	t.assert_gt(float(h_bc.get("tau_s_l", 0.0)), 0.0, "bench_conservative exposes tau_s_l")
	t.assert_gt(float(h_bc.get("deadband_duty_l", 0.0)), 0.0, "bench_conservative exposes deadband_duty_l")

	var h_opt := HardwareNoiseProfile.sample_realization("nominal", 100, {
		"reflectance_scuff_dropout": true,
		"realistic_i2c_tof": true,
	})
	var ref_opts := HardwareNoiseProfile.get_reflectance_options(h_opt)
	var i2c_opts := HardwareNoiseProfile.get_i2c_tof_options(h_opt)
	t.assert_true(bool(ref_opts["enabled"]), "reflectance_scuff_dropout option enabled")
	t.assert_near(float(ref_opts["edge_jitter_in"]), 0.25, 1e-4, "reflectance edge jitter defaults to 0.25 in")
	t.assert_true(bool(i2c_opts["enabled"]), "realistic_i2c_tof option enabled")
	t.assert_near(float(i2c_opts["hz"]), 25.0, 1e-4, "realistic_i2c_tof runs at 25 Hz")
	t.assert_near(float(i2c_opts["fov_cone_deg"]), 20.0, 1e-4, "realistic_i2c_tof cone is 20 deg")
	t.assert_eq(int(i2c_opts["subray_count"]), 3, "realistic_i2c_tof uses 3 subrays")

	var scuff_rng := RandomNumberGenerator.new()
	scuff_rng.seed = 42
	var sample_bits: Array[bool] = [true, true, true, true, true, true, true, true]
	var h_scuff := HardwareNoiseProfile.sample_realization("harsh_floor", 100, {"reflectance_scuff_dropout": true, "reflectance_scuff_prob": 0.5})
	var scuffed := HardwareNoiseProfile.perturb_reflectance_bits(sample_bits, h_scuff, scuff_rng)
	var false_cnt := 0
	for b in scuffed:
		if not b:
			false_cnt += 1
	t.assert_gt(false_cnt, 0, "reflectance scuff dropout flips some white line readings to dark")


func _test_robot_rig_stall_com_slip_energy_and_bare_floor_presets(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	if catalog == null:
		return
	var world := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100, "single_plush")
	if world == null:
		return

	var base_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)
	var arena := ArenaBuilder.new()
	arena.asset_library.set_visual_tier("tier0")
	t.tree.root.add_child(arena)
	arena.rebuild_arena(world, null, false, true)

	var cfg := RobotConfig.default_config(catalog)
	var robot := RobotRig3D.new()
	robot.set_visual_tier("tier0")
	robot.set_arena_refs(arena)
	t.tree.root.add_child(robot)
	robot.rebuild_from_config(cfg, Vector3(48.0, 15.0, 0.0), arena.get_arena_surface_y())

	# 1. Carried-tire forward CoM shift (+0.078 kg at FORK_POCKET_X_M)
	var m_empty := robot.get_wheel_slip_metrics()
	var base_com: Vector3 = m_empty["base_com_local_m"]
	robot.set_carried_tire_state(true, 0.078)
	var m_carried := robot.get_wheel_slip_metrics()
	var carried_com: Vector3 = m_carried["com_local_m"]
	t.assert_near(float(m_carried["carried_tire_mass_kg"]), 0.078, 1e-5, "carried tire mass recorded as 0.078 kg")
	t.assert_gt(carried_com.x, base_com.x + 0.002, "carrying 78 g tire shifts CoM forward")
	robot.clear_carried_tire_override()

	# 2. Force-limited lift stall (~18-20 N cap)
	var dt := 1.0 / 120.0
	robot.apply_drive_command(0.0, 0.0, 0.010, 0.0, 0.5)
	var pre_stall_lift := float(robot.get_state_snapshot()["lift_height_m"])
	robot.set_lift_external_load_n(25.0)
	for _i in range(20):
		robot.apply_drive_command(0.0, 0.0, 0.060, 0.0, dt)
	var stalled_snap := robot.get_state_snapshot()
	var stalled_metrics := robot.get_wheel_slip_metrics()
	t.assert_true(bool(stalled_snap.get("lift_stalled", false)), "snapshot flags lift_stalled when load exceeds ~18-20 N cap")
	t.assert_true(bool(stalled_metrics.get("lift_stalled", false)), "metrics flag lift_stalled")
	t.assert_near(float(stalled_snap["lift_height_m"]), pre_stall_lift, 1e-4, "stalled lift stops advancing upward")
	robot.set_lift_external_load_n(0.0)
	for _i in range(25):
		robot.apply_drive_command(0.0, 0.0, 0.060, 0.0, dt)
	var unstalled_snap := robot.get_state_snapshot()
	t.assert_false(bool(unstalled_snap.get("lift_stalled", true)), "lift_stalled clears when overload removed")
	t.assert_gt(float(unstalled_snap["lift_height_m"]), pre_stall_lift + 0.015, "lift resumes advancing once unstalled")

	# 3. Low-mu Jolt drive: wheelspin encoder over-reporting + mWh + delta_T accumulation
	var slick_cfg := cfg.clone()
	slick_cfg.apply_patch({"surface_mu": 0.12})
	robot.rebuild_from_config(slick_cfg, Vector3(48.0, 15.0, 0.0), arena.get_arena_surface_y())
	for _i in range(36):
		robot.apply_drive_command(1.0, 0.0, 0.045, 0.0, dt)
		await t.tree.physics_frame
	var drive_metrics := robot.get_wheel_slip_metrics()
	var drive_snap := robot.get_state_snapshot()
	t.assert_gt(float(drive_metrics.get("energy_mwh", 0.0)), 0.0, "Jolt drive accumulates positive energy_mwh")
	t.assert_gt(float(drive_metrics.get("thermal_delta_t_c", 0.0)), 0.0, "Jolt drive accumulates positive thermal_delta_t_c")
	t.assert_gt(float(drive_metrics.get("slip_ratio", 0.0)), 0.1, "low-mu full throttle produces wheel slip in Jolt")
	var enc_ang: Vector2 = drive_metrics["encoder_angles_rad"]
	var travel_m := (float((drive_snap["pose_in"] as Vector3).x) - 48.0) * RobotConfig.IN_TO_M
	var ground_wheel_rad := travel_m / (slick_cfg.wheel_diameter_mm * 0.5 * 0.001)
	t.assert_gt(float(drive_metrics["omega_enc_l"]), float(drive_metrics["omega_ground_l"]), "wheelspin causes omega_enc_l to over-report vs omega_ground_l")
	t.assert_gt(enc_ang.x, ground_wheel_rad, "wheelspin causes cumulative encoder angle to over-report vs ground travel")
	t.assert_gt((drive_metrics["encoder_ticks"] as Vector2i).x, 0, "quadrature encoder ticks advance under wheelspin")
	t.assert_true(drive_snap.has("gate_touch"), "Wave 0: RobotRig3D snapshot exposes physical gate_touch boolean")

	# Wave 0 v12: live-3D slipped encoder_delta propagates into MissionController EKF prediction
	var mc_slip := MissionController.new()
	mc_slip.reset(world, slick_cfg, ArenaLayoutModel.from_world(world), {
		"controller_mode": "sensed_recovery",
		"catalog": catalog,
	})
	mc_slip._ekf.init_pose(Vector3(48.0, 15.0, 0.0), 0.1, 0.01, 0.01)
	var slipped_enc := Vector2(60.0, 60.0)
	mc_slip.step({
		"pose_in": Vector3(48.0, 15.0, 0.0),
		"v_in_s": 0.0,
		"w_rad_s": 0.0,
		"encoder_delta": slipped_enc,
		"gyro_rad_s": 0.0,
		"gate_touch": false,
		"sim_time_s": 1.0,
		"flag_up": true,
	}, dt)
	t.assert_gt(mc_slip._ekf.get_pose_in().x, 48.3, "Wave 0: live-3D slipped encoder_delta advances EKF even when ground v_in_s == 0")
	t.assert_near(mc_slip._last_encoder_delta_step.x, 60.0, 1e-6, "Wave 0: MissionController records forwarded live-3D encoder_delta")

	# 4. Bare-floor pickup preset: beveled_wedge_roller_scoop
	var wedge_cfg := cfg.clone()
	wedge_cfg.mechanism_id = "beveled_wedge_roller_scoop"
	wedge_cfg.has_pickup = true
	wedge_cfg.gate_travel_mm = 0.0
	robot.rebuild_from_config(wedge_cfg, Vector3(48.0, 15.0, 0.0), arena.get_arena_surface_y())
	var wedge_parts := robot.get_part_nodes()
	t.assert_true(wedge_parts.has("wedge_scoop"), "beveled_wedge_roller_scoop builds wedge_scoop visual")
	t.assert_true(wedge_parts.has("roller_scoop"), "beveled_wedge_roller_scoop builds roller_scoop visual")
	var found_wedge_col := false
	var found_roller_col := false
	for cs in robot.get_mechanism_colliders():
		if cs.name == "Col_BeveledWedgeScoop" and cs.shape is BoxShape3D:
			found_wedge_col = true
			var bdeg := float(cs.get_meta("bevel_deg", 99.0))
			t.assert_true(bdeg > 0.0 and bdeg <= 12.0, "beveled wedge angle <= 12 deg")
			var wbox := cs.shape as BoxShape3D
			var toe_y := RobotRig3D.CARRIAGE_BASE_Y_M + cs.position.y + (0.5 * wbox.size.x) * sin(cs.rotation.z) - (0.5 * wbox.size.y) * cos(cs.rotation.z)
			t.assert_near(toe_y, 0.0015, 0.0002, "beveled wedge toe skims 1.5 mm above floor at lift_m=0")
		elif cs.name == "Col_CompliantRoller" and cs.shape is CylinderShape3D:
			found_roller_col = true
	t.assert_true(found_wedge_col, "beveled_wedge_roller_scoop creates Col_BeveledWedgeScoop BoxShape3D")
	t.assert_true(found_roller_col, "beveled_wedge_roller_scoop creates Col_CompliantRoller CylinderShape3D")

	# 5. Bare-floor pickup preset: bore_mandrel_fork
	var mandrel_cfg := cfg.clone()
	mandrel_cfg.mechanism_id = "bore_mandrel_fork"
	mandrel_cfg.has_pickup = true
	mandrel_cfg.gate_travel_mm = 0.0
	robot.rebuild_from_config(mandrel_cfg, Vector3(48.0, 15.0, 0.0), arena.get_arena_surface_y())
	var mandrel_parts := robot.get_part_nodes()
	t.assert_true(mandrel_parts.has("mandrel_pin"), "bore_mandrel_fork builds mandrel_pin visual")
	t.assert_true(mandrel_parts.has("mandrel_collar"), "bore_mandrel_fork builds mandrel_collar visual")
	var found_pin_col := false
	var found_collar_col := false
	for cs in robot.get_mechanism_colliders():
		if cs.name == "Col_MandrelPin" and cs.shape is CylinderShape3D:
			found_pin_col = true
			var pcyl := cs.shape as CylinderShape3D
			t.assert_near(pcyl.radius * 2.0, 0.034, 1e-4, "mandrel pin diameter is 34 mm (fits inside 40.30 mm bore)")
		elif cs.name == "Col_MandrelCollar" and cs.shape is CylinderShape3D:
			found_collar_col = true
			var ccyl := cs.shape as CylinderShape3D
			t.assert_gt(ccyl.radius * 2.0, 0.0403, "mandrel collar OD > 40.30 mm bore to lift tire")
	t.assert_true(found_pin_col, "bore_mandrel_fork creates Col_MandrelPin CylinderShape3D")
	t.assert_true(found_collar_col, "bore_mandrel_fork creates Col_MandrelCollar CylinderShape3D")

	t.tree.root.remove_child(robot)
	robot.free()
	t.tree.root.remove_child(arena)
	arena.free()

	var end_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)
	t.assert_eq(int(end_orphans), int(base_orphans), "zero orphan nodes leaked")
