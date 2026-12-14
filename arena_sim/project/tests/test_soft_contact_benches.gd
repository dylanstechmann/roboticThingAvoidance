extends RefCounted


func run(t: TestHarness) -> void:
	_test_catalog_loading_and_mjcf_hashes(t)
	_test_tire_acquisition_nominal_and_hazards(t)
	_test_plush_obstacle_nominal_and_wedge_stall(t)
	_test_drivetrain_nominal_slip_and_tip_hazards(t)
	_test_flat_floor_tire_acquisition_nominal_and_hazards(t)
	_test_bore_mandrel_fork_nominal_and_hazards(t)
	_test_loopback_sidecar_url_guard(t)
	_test_mujoco_bridge_robot_config_propagation_and_snapshots(t)
	await _test_main_and_hud_soft_contact_integration(t)


func _test_catalog_loading_and_mjcf_hashes(t: TestHarness) -> void:
	var adapter := SoftContactSolverAdapter.new()
	var ids := adapter.get_bench_ids()
	t.assert_eq(ids.size(), 5, "soft-contact-benches.json provides 5 verified benches")
	t.assert_contains(ids, "tire_acquisition_bench", "tire_acquisition_bench present")
	t.assert_contains(ids, "plush_obstacle_contact_bench", "plush_obstacle_contact_bench present")
	t.assert_contains(ids, "drivetrain_traction_curb_bench", "drivetrain_traction_curb_bench present")
	t.assert_contains(ids, "flat_floor_tire_acquisition_bench", "flat_floor_tire_acquisition_bench present")
	t.assert_contains(ids, "bore_mandrel_fork_bench", "bore_mandrel_fork_bench present")
	t.assert_eq(adapter.get_mujoco_version(), "4.1.0", "MuJoCo version == 4.1.0")

	for bid in ids:
		var spec := adapter.get_bench_spec(bid)
		t.assert_eq(str(spec.get("id", "")), bid, "%s spec id matches" % bid)
		t.assert_gt(float(spec.get("effective_stiffness_n_per_m", 0.0)), 100.0, "%s positive stiffness" % bid)
		t.assert_gt(float(spec.get("effective_damping_ns_per_m", 0.0)), 1.0, "%s positive damping" % bid)
		t.assert_false(str(spec.get("xml_sha256", "")).is_empty(), "%s has xml_sha256" % bid)
		var xml := adapter.get_bench_mjcf_xml(bid)
		t.assert_true(xml.begins_with("<mujoco "), "%s MJCF XML starts cleanly" % bid)
		t.assert_contains(xml, "<worldbody>", "%s MJCF XML contains <worldbody>" % bid)
		t.assert_contains(xml, "<actuator>", "%s MJCF XML contains <actuator>" % bid)
		t.assert_contains(xml, "<sensor>", "%s MJCF XML contains <sensor>" % bid)
		var load_res := adapter.load_bench(bid, {})
		t.assert_true(bool(load_res.get("ok", false)), "load_bench('%s') succeeds" % bid)

	var bad_load := adapter.load_bench("nonexistent_bench", {})
	t.assert_false(bool(bad_load.get("ok", true)), "load_bench rejects unknown bench id")


func _test_tire_acquisition_nominal_and_hazards(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	var cfg := RobotConfig.default_config(catalog)
	var adapter := SoftContactSolverAdapter.new()
	adapter.load_bench("tire_acquisition_bench", cfg.to_mujoco_params())

	# 1. Nominal lift (8 N, centered, 54 mm gate) -> acquires & lifts cleanly with zero hazards
	var nom := adapter.step_analytical({
		"lift_force_n": 8.0,
		"gate_force_n": 4.0,
		"gate_stroke_mm": 54.0,
		"lateral_offset_mm": 0.0,
	}, 450)
	t.assert_true(bool(nom.get("all_finite", false)), "tire nominal all_finite == true")
	t.assert_gt(float(nom.get("displacement_mm", 0.0)), 12.0, "tire nominal lifts > 12 mm")
	t.assert_gt(float(nom.get("contact_force_n", 0.0)), 0.5, "tire nominal produces positive contact force")
	t.assert_gt(float(nom.get("compression_mm", 0.0)), 0.0, "tire nominal produces elastomer compression")
	t.assert_eq((nom.get("active_hazards", []) as Array).size(), 0, "tire nominal raises zero hazards")

	# 2. Underpowered lift (0.4 N) -> mujoco_lift_stall
	adapter.reset_bench()
	var stall := adapter.step_analytical({
		"lift_force_n": 0.4,
		"gate_force_n": 4.0,
		"gate_stroke_mm": 54.0,
		"lateral_offset_mm": 0.0,
	}, 450)
	t.assert_true(bool(stall.get("all_finite", false)), "tire stall all_finite == true")
	t.assert_contains(stall.get("active_hazards", []), "mujoco_lift_stall", "0.4 N lift triggers mujoco_lift_stall")
	t.assert_lt(float(stall.get("displacement_mm", 99.0)), 5.0, "0.4 N stall fails to lift tire")

	# 3. Excessive gate pinch (28 N) -> mujoco_gate_pinch_jam
	adapter.reset_bench()
	var pinch := adapter.step_analytical({
		"lift_force_n": 8.0,
		"gate_force_n": 28.0,
		"gate_stroke_mm": 54.0,
		"lateral_offset_mm": 0.0,
	}, 450)
	t.assert_true(bool(pinch.get("all_finite", false)), "tire pinch all_finite == true")
	t.assert_contains(pinch.get("active_hazards", []), "mujoco_gate_pinch_jam", "28 N gate pinch triggers mujoco_gate_pinch_jam")
	t.assert_gt(float(pinch.get("peak_force_n", 0.0)), 15.0, "28 N pinch peak_force_n exceeds 15 N")

	# 4. Extreme lateral offset (35 mm) -> mujoco_tire_drop
	adapter.reset_bench()
	var drop := adapter.step_analytical({
		"lift_force_n": 8.0,
		"gate_force_n": 4.0,
		"gate_stroke_mm": 54.0,
		"lateral_offset_mm": 35.0,
	}, 450)
	t.assert_true(bool(drop.get("all_finite", false)), "tire drop all_finite == true")
	t.assert_contains(drop.get("active_hazards", []), "mujoco_tire_drop", "35 mm offset triggers mujoco_tire_drop")

	# 5. Higher safe lift force (15 N) with gentle gate (4 N) must NOT false-trigger mujoco_gate_pinch_jam
	adapter.reset_bench()
	var hi_lift := adapter.step_analytical({
		"lift_force_n": 15.0,
		"gate_force_n": 4.0,
		"gate_stroke_mm": 54.0,
		"lateral_offset_mm": 0.0,
	}, 450)
	t.assert_true(bool(hi_lift.get("all_finite", false)), "15 N lift all_finite == true")
	t.assert_gt(float(hi_lift.get("displacement_mm", 0.0)), 12.0, "15 N lift acquires & lifts cleanly")
	t.assert_lt(float(hi_lift.get("peak_force_n", 99.0)), 30.0, "15 N lift stays under double gate pinch limit")
	t.assert_eq((hi_lift.get("active_hazards", ["x"]) as Array).size(), 0, "15 N lift with 4 N gate raises zero false gate_pinch_jam")

	# Reset clears hazards cleanly
	var rst := adapter.reset_bench()
	t.assert_eq((rst.get("active_hazards", ["x"]) as Array).size(), 0, "reset_bench clears tire hazards")
	t.assert_near(float(rst.get("peak_force_n", 1.0)), 0.0, 1e-6, "reset_bench clears peak_force_n")

	# Atomic reset_first clears prior overload hazards & steps nominal cleanly in one call
	adapter.step_analytical({"lift_force_n": 8.0, "gate_force_n": 28.0, "gate_stroke_mm": 54.0, "lateral_offset_mm": 0.0}, 450)
	t.assert_contains(adapter.active_hazards, "mujoco_gate_pinch_jam", "overload prerequisite fired pinch hazard")
	var atomic_nom := adapter.step_analytical({"lift_force_n": 8.0, "gate_force_n": 4.0, "gate_stroke_mm": 54.0, "lateral_offset_mm": 0.0}, 450, true)
	t.assert_eq((atomic_nom.get("active_hazards", ["x"]) as Array).size(), 0, "step_analytical(..., reset_first=true) clears prior hazards atomically")
	t.assert_lt(float(atomic_nom.get("peak_force_n", 99.0)), 15.0, "atomic reset_first restores nominal peak_force_n")

	# Non-finite command rejected cleanly
	var nan_res := adapter.step_analytical({"lift_force_n": NAN}, 25)
	t.assert_false(bool(nan_res.get("ok", true)), "NaN lift_force_n rejected cleanly")


func _test_plush_obstacle_nominal_and_wedge_stall(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	var cfg := RobotConfig.default_config(catalog)
	var adapter := SoftContactSolverAdapter.new()
	adapter.load_bench("plush_obstacle_contact_bench", cfg.to_mujoco_params())

	# Nominal gentle nudge (0.25 m/s) -> deflects cleanly with zero stall
	var nom := adapter.step_analytical({
		"approach_speed_m_s": 0.25,
		"lateral_offset_mm": 15.0,
	}, 350)
	t.assert_true(bool(nom.get("all_finite", false)), "plush nominal all_finite == true")
	t.assert_gt(float(nom.get("displacement_mm", 0.0)), 5.0, "plush nominal deflects > 5 mm")
	t.assert_gt(float(nom.get("compression_mm", 0.0)), 0.1, "plush nominal compresses cushion")
	t.assert_lt(float(nom.get("peak_force_n", 99.0)), 18.0, "plush nominal peak force < 18 N")
	t.assert_eq((nom.get("active_hazards", []) as Array).size(), 0, "plush nominal raises zero hazards")

	# High-speed off-center slam (1.0 m/s, 45 mm) -> mujoco_plush_wedge_stall
	adapter.reset_bench()
	var slam := adapter.step_analytical({
		"approach_speed_m_s": 1.0,
		"lateral_offset_mm": 45.0,
	}, 350)
	t.assert_true(bool(slam.get("all_finite", false)), "plush slam all_finite == true")
	t.assert_contains(slam.get("active_hazards", []), "mujoco_plush_wedge_stall", "1.0 m/s slam triggers mujoco_plush_wedge_stall")
	t.assert_gt(float(slam.get("peak_force_n", 0.0)), 18.0, "plush slam peak_force_n > 18 N")
	t.assert_gt(float(slam.get("yaw_kick_deg", 0.0)), 5.0, "plush slam generates significant yaw_kick_deg")

	var rst := adapter.reset_bench()
	t.assert_eq((rst.get("active_hazards", ["x"]) as Array).size(), 0, "reset_bench clears plush hazards")


func _test_drivetrain_nominal_slip_and_tip_hazards(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	var cfg := RobotConfig.default_config(catalog)
	var adapter := SoftContactSolverAdapter.new()
	adapter.load_bench("drivetrain_traction_curb_bench", cfg.to_mujoco_params())

	# Nominal acceleration (0.30 m/s, mu=0.35, curb=0)
	var nom := adapter.step_analytical({
		"approach_speed_m_s": 0.30,
		"surface_mu": 0.35,
		"curb_height_mm": 0.0,
	}, 450)
	t.assert_true(bool(nom.get("all_finite", false)), "drivetrain nominal all_finite == true")
	t.assert_gt(float(nom.get("displacement_mm", 0.0)), 40.0, "drivetrain nominal drives forward > 40 mm")
	t.assert_lt(float(nom.get("slip_ratio", 1.0)), 0.35, "drivetrain nominal slip_ratio < 0.35")
	t.assert_lt(float(nom.get("tip_deg", 90.0)), 5.0, "drivetrain nominal tip_deg < 5 deg")
	t.assert_eq((nom.get("active_hazards", []) as Array).size(), 0, "drivetrain nominal raises zero hazards")

	# Max torque on low traction (mu=0.25) -> mujoco_wheel_slip_limit
	adapter.reset_bench()
	var slip := adapter.step_analytical({
		"approach_speed_m_s": 1.20,
		"surface_mu": 0.25,
		"curb_height_mm": 0.0,
		"max_torque_mode": true,
	}, 450)
	t.assert_true(bool(slip.get("all_finite", false)), "drivetrain slip all_finite == true")
	t.assert_contains(slip.get("active_hazards", []), "mujoco_wheel_slip_limit", "mu=0.25 max torque triggers mujoco_wheel_slip_limit")
	t.assert_gt(float(slip.get("slip_ratio", 0.0)), 0.35, "slip_ratio > 0.35 on low traction max torque")

	# Hard curb impact (25.4 mm divider edge at 0.95 m/s) -> mujoco_chassis_tip_risk
	adapter.reset_bench()
	var tip := adapter.step_analytical({
		"approach_speed_m_s": 0.95,
		"surface_mu": 0.55,
		"curb_height_mm": 25.4,
	}, 450)
	t.assert_true(bool(tip.get("all_finite", false)), "drivetrain tip all_finite == true")
	t.assert_contains(tip.get("active_hazards", []), "mujoco_chassis_tip_risk", "hard curb impact triggers mujoco_chassis_tip_risk")
	t.assert_gt(float(tip.get("tip_deg", 0.0)), 4.0, "hard curb impact tilts chassis")


func _test_flat_floor_tire_acquisition_nominal_and_hazards(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	var cfg := RobotConfig.default_config(catalog)
	var adapter := SoftContactSolverAdapter.new()
	adapter.load_bench("flat_floor_tire_acquisition_bench", cfg.to_mujoco_params())

	var spec := adapter.get_bench_spec("flat_floor_tire_acquisition_bench")
	t.assert_near(float(spec.get("rail_span_mm", -1.0)), 0.0, 1e-6, "flat_floor bench has 0 mm pit rails")
	t.assert_near(float(spec.get("tire_id_mm", 0.0)), 40.30, 1e-2, "flat_floor bench models 40.30 mm hollow bore")

	# 1. Nominal bare-floor beveled-wedge acquisition (0.22 m/s, mu=0.65, 8 N lift, 4 N gate)
	var nom := adapter.step_analytical({
		"lift_force_n": 8.0,
		"gate_force_n": 4.0,
		"gate_stroke_mm": 54.0,
		"lateral_offset_mm": 0.0,
		"approach_speed_m_s": 0.22,
		"surface_mu": 0.65,
		"curb_height_mm": 0.0,
	}, 450)
	t.assert_true(bool(nom.get("all_finite", false)), "flat_floor nominal all_finite == true")
	t.assert_gt(float(nom.get("displacement_mm", 0.0)), 12.0, "flat_floor nominal lifts > 12 mm")
	t.assert_gt(float(nom.get("contact_force_n", 0.0)), 0.5, "flat_floor nominal produces positive contact force")
	t.assert_gt(float(nom.get("compression_mm", 0.0)), 0.0, "flat_floor nominal produces elastomer compression")
	t.assert_eq((nom.get("active_hazards", []) as Array).size(), 0, "flat_floor nominal raises zero hazards")

	# 2. Low-traction fast push-away -> mujoco_tire_push_away
	var push_away := adapter.step_analytical({
		"lift_force_n": 8.0,
		"gate_force_n": 4.0,
		"gate_stroke_mm": 54.0,
		"lateral_offset_mm": 0.0,
		"approach_speed_m_s": 0.55,
		"surface_mu": 0.15,
		"curb_height_mm": 0.0,
	}, 450, true)
	t.assert_true(bool(push_away.get("all_finite", false)), "flat_floor push_away all_finite == true")
	t.assert_contains(push_away.get("active_hazards", []), "mujoco_tire_push_away", "low-mu push triggers mujoco_tire_push_away")
	t.assert_lt(float(push_away.get("displacement_mm", 99.0)), 5.0, "push_away fails to lift tire")

	# 3. Floor seam lip bind -> mujoco_scoop_floor_bind
	var bind := adapter.step_analytical({
		"lift_force_n": 8.0,
		"gate_force_n": 4.0,
		"gate_stroke_mm": 54.0,
		"lateral_offset_mm": 0.0,
		"approach_speed_m_s": 0.22,
		"surface_mu": 0.65,
		"curb_height_mm": 4.0,
	}, 450, true)
	t.assert_true(bool(bind.get("all_finite", false)), "flat_floor bind all_finite == true")
	t.assert_contains(bind.get("active_hazards", []), "mujoco_scoop_floor_bind", "4 mm floor lip triggers mujoco_scoop_floor_bind")
	t.assert_lt(float(bind.get("displacement_mm", 99.0)), 5.0, "floor bind fails to lift tire")

	# 4. Underpowered lift -> mujoco_lift_stall
	var stall := adapter.step_analytical({
		"lift_force_n": 0.4,
		"gate_force_n": 4.0,
		"gate_stroke_mm": 54.0,
		"lateral_offset_mm": 0.0,
		"approach_speed_m_s": 0.22,
		"surface_mu": 0.65,
		"curb_height_mm": 0.0,
	}, 450, true)
	t.assert_true(bool(stall.get("all_finite", false)), "flat_floor stall all_finite == true")
	t.assert_contains(stall.get("active_hazards", []), "mujoco_lift_stall", "0.4 N lift triggers mujoco_lift_stall")
	t.assert_lt(float(stall.get("displacement_mm", 99.0)), 5.0, "0.4 N lift stall fails to lift tire")

	# 5. Excessive gate pinch -> mujoco_gate_pinch_jam
	var pinch := adapter.step_analytical({
		"lift_force_n": 8.0,
		"gate_force_n": 28.0,
		"gate_stroke_mm": 54.0,
		"lateral_offset_mm": 0.0,
		"approach_speed_m_s": 0.22,
		"surface_mu": 0.65,
		"curb_height_mm": 0.0,
	}, 450, true)
	t.assert_true(bool(pinch.get("all_finite", false)), "flat_floor pinch all_finite == true")
	t.assert_contains(pinch.get("active_hazards", []), "mujoco_gate_pinch_jam", "28 N gate pinch triggers mujoco_gate_pinch_jam")
	t.assert_gt(float(pinch.get("peak_force_n", 0.0)), 15.0, "28 N pinch peak_force_n > 15 N")

	var rst := adapter.reset_bench()
	t.assert_eq((rst.get("active_hazards", ["x"]) as Array).size(), 0, "reset_bench clears flat_floor hazards")


func _test_bore_mandrel_fork_nominal_and_hazards(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	var cfg := RobotConfig.default_config(catalog)
	var adapter := SoftContactSolverAdapter.new()
	adapter.load_bench("bore_mandrel_fork_bench", cfg.to_mujoco_params())

	var spec := adapter.get_bench_spec("bore_mandrel_fork_bench")
	t.assert_near(float(spec.get("rail_span_mm", -1.0)), 0.0, 1e-6, "bore_mandrel bench has 0 mm pit rails")
	t.assert_near(float(spec.get("tire_id_mm", 0.0)), 40.30, 1e-2, "bore_mandrel bench models 40.30 mm hollow bore")
	t.assert_eq(int(spec.get("shoe_count", 0)), 3, "bore_mandrel bench models 3 radial shoes")

	# 1. Nominal bare-floor overhead bore-mandrel acquisition (10 N lift, 6 N radial clamp, 0 mm offset)
	var nom := adapter.step_analytical({
		"lift_force_n": 10.0,
		"gate_force_n": 6.0,
		"gate_stroke_mm": 54.0,
		"lateral_offset_mm": 0.0,
		"surface_mu": 0.65,
	}, 450)
	t.assert_true(bool(nom.get("all_finite", false)), "bore_mandrel nominal all_finite == true")
	t.assert_gt(float(nom.get("displacement_mm", 0.0)), 12.0, "bore_mandrel nominal lifts > 12 mm")
	t.assert_gt(float(nom.get("contact_force_n", 0.0)), 0.5, "bore_mandrel nominal produces positive contact force")
	t.assert_gt(float(nom.get("compression_mm", 0.0)), 0.0, "bore_mandrel nominal produces elastomer compression")
	t.assert_eq((nom.get("active_hazards", []) as Array).size(), 0, "bore_mandrel nominal raises zero hazards")

	# 2. Extreme lateral offset (24 mm) -> mujoco_mandrel_bore_miss
	var miss := adapter.step_analytical({
		"lift_force_n": 10.0,
		"gate_force_n": 6.0,
		"gate_stroke_mm": 54.0,
		"lateral_offset_mm": 24.0,
		"surface_mu": 0.65,
	}, 450, true)
	t.assert_true(bool(miss.get("all_finite", false)), "bore_mandrel miss all_finite == true")
	t.assert_contains(miss.get("active_hazards", []), "mujoco_mandrel_bore_miss", "24 mm offset triggers mujoco_mandrel_bore_miss")
	t.assert_lt(float(miss.get("displacement_mm", 99.0)), 5.0, "bore miss fails to lift tire")

	# 3. Excessive radial shoe clamp (30 N) -> mujoco_shoe_overclamp_jam
	var overclamp := adapter.step_analytical({
		"lift_force_n": 10.0,
		"gate_force_n": 30.0,
		"gate_stroke_mm": 54.0,
		"lateral_offset_mm": 0.0,
		"surface_mu": 0.65,
	}, 450, true)
	t.assert_true(bool(overclamp.get("all_finite", false)), "bore_mandrel overclamp all_finite == true")
	t.assert_contains(overclamp.get("active_hazards", []), "mujoco_shoe_overclamp_jam", "30 N clamp triggers mujoco_shoe_overclamp_jam")
	t.assert_gt(float(overclamp.get("peak_force_n", 0.0)), 18.0, "30 N overclamp peak_force_n > 18 N")

	# 4. Underpowered lift (0.4 N) -> mujoco_lift_stall
	var stall := adapter.step_analytical({
		"lift_force_n": 0.4,
		"gate_force_n": 6.0,
		"gate_stroke_mm": 54.0,
		"lateral_offset_mm": 0.0,
		"surface_mu": 0.65,
	}, 450, true)
	t.assert_true(bool(stall.get("all_finite", false)), "bore_mandrel stall all_finite == true")
	t.assert_contains(stall.get("active_hazards", []), "mujoco_lift_stall", "0.4 N lift triggers mujoco_lift_stall")
	t.assert_lt(float(stall.get("displacement_mm", 99.0)), 5.0, "0.4 N lift stall fails to lift tire")

	# 5. Insufficient radial clamp (0.4 N) -> mujoco_tire_drop
	var drop := adapter.step_analytical({
		"lift_force_n": 10.0,
		"gate_force_n": 0.4,
		"gate_stroke_mm": 54.0,
		"lateral_offset_mm": 0.0,
		"surface_mu": 0.65,
	}, 450, true)
	t.assert_true(bool(drop.get("all_finite", false)), "bore_mandrel drop all_finite == true")
	t.assert_contains(drop.get("active_hazards", []), "mujoco_tire_drop", "0.4 N clamp triggers mujoco_tire_drop")
	t.assert_lt(float(drop.get("displacement_mm", 99.0)), 5.0, "0.4 N clamp drops tire")

	var rst := adapter.reset_bench()
	t.assert_eq((rst.get("active_hazards", ["x"]) as Array).size(), 0, "reset_bench clears bore_mandrel hazards")


func _test_loopback_sidecar_url_guard(t: TestHarness) -> void:
	var bridge := MuJoCoBridge.new()
	t.assert_eq(bridge.get_sidecar_url(), "http://127.0.0.1:8765", "default sidecar URL is loopback")

	for bad_url in [
		"",
		"http://example.com:8765",
		"https://evil.example.com/step",
		"http://127.0.0.1@evil.com:8765",
		"http://localhost.evil.com:8765",
		"http://127.0.0.1\\@evil.com:8765",
		"http://0.0.0.0:8765",
		"http://192.168.1.25:8765",
		"ftp://127.0.0.1:8765",
		"http://127.0.0.1:99999",
		"http://[::1]evil.com:8765",
		"http://127.0.0.1:8765?q=1",
		"http://127.0.0.1:8765#frag",
	]:
		var res := bridge.set_sidecar_url(bad_url)
		t.assert_false(bool(res.get("ok", true)), "rejects non-loopback URL: %s" % bad_url)
		t.assert_eq(bridge.get_sidecar_url(), "http://127.0.0.1:8765", "preserves loopback default after rejecting %s" % bad_url)

	for good_url in [
		"http://127.0.0.1:8765",
		"http://localhost:8765",
		"http://[::1]:8765",
	]:
		var res := bridge.set_sidecar_url(good_url)
		t.assert_true(bool(res.get("ok", false)), "accepts valid loopback URL: %s" % good_url)
		t.assert_eq(bridge.get_sidecar_url(), good_url, "updates sidecar URL to %s" % good_url)

	bridge.free()


func _test_mujoco_bridge_robot_config_propagation_and_snapshots(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	var cfg := RobotConfig.default_config(catalog)
	var bridge := MuJoCoBridge.new()
	if t.tree != null:
		t.tree.root.add_child(bridge)

	# Boot state: worker strictly lazy (unstarted)
	var st0 := bridge.get_state()
	t.assert_false(bool(st0.get("worker_started", true)), "MuJoCoBridge worker_started == false at boot")
	t.assert_eq(str(st0.get("backend", "")), "analytical_fallback", "default backend in headless is analytical_fallback")

	# Backend validation & desktop UI sync (preferred_backend matches effective backend when WASM unavailable)
	var wasm_d := bridge.set_backend("wasm_worker")
	t.assert_true(bool(wasm_d.get("ok", false)), "set_backend('wasm_worker') handled cleanly")
	t.assert_eq(str(wasm_d.get("preferred_backend", "")), "analytical_fallback", "desktop unavailable WASM syncs preferred_backend to analytical_fallback")
	t.assert_true(bool(bridge.set_backend("local_sidecar").get("ok", false)), "set_backend('local_sidecar') accepted")
	t.assert_true(bool(bridge.set_backend("analytical_fallback").get("ok", false)), "set_backend('analytical_fallback') accepted")
	t.assert_false(bool(bridge.set_backend("remote_cloud_gpu").get("ok", true)), "invalid backend rejected")

	# Web runtime simulation: defaults lazy to wasm_worker, yet explicitly honors analytical_fallback without forcing worker
	bridge._set_web_override_for_test(1)
	bridge.setup(cfg)
	var web_boot := bridge.get_state()
	t.assert_eq(str(web_boot.get("preferred_backend", "")), "wasm_worker", "Web boot defaults preferred_backend to wasm_worker")
	t.assert_false(bool(web_boot.get("worker_started", true)), "Web boot keeps worker_started == false (lazy)")
	var web_ana := bridge.set_backend("analytical_fallback")
	t.assert_eq(str(web_ana.get("preferred_backend", "")), "analytical_fallback", "explicit Web analytical_fallback updates preferred_backend")
	var web_open := bridge.open_bench("tire_acquisition_bench", cfg)
	t.assert_eq(str(web_open.get("preferred_backend", "")), "analytical_fallback", "Web open_bench preserves explicit analytical_fallback")
	t.assert_eq(str(web_open.get("backend", "")), "analytical_fallback", "Web open_bench runs analytical_fallback when selected")
	t.assert_false(bool(web_open.get("worker_started", true)), "Web analytical_fallback open_bench never starts worker")
	var web_step := bridge.step_bench({"lift_force_n": 8.0, "gate_force_n": 4.0}, 100)
	t.assert_eq(str(web_step.get("backend", "")), "analytical_fallback", "Web step_bench honors explicit analytical_fallback")
	t.assert_false(bool(web_step.get("worker_started", true)), "Web analytical_fallback step_bench never starts worker")
	bridge._set_web_override_for_test(-1)
	bridge.setup(cfg)

	# Sidecar epoch & busy queue guard: rapid reset + step keeps hazard/epoch safe without fallback downgrade
	bridge._set_headless_override_for_test(0)
	bridge.set_backend("local_sidecar")
	# 1) Busy socket: rapid reset_bench() + step_bench(..., false) queues /step with reset_first=true promoted
	var stale_epoch := bridge._sidecar_epoch
	bridge._sidecar_busy = true
	bridge._inflight_sidecar_epoch = stale_epoch
	bridge.reset_bench()
	bridge.step_bench({"lift_force_n": 8.0, "gate_force_n": 28.0}, 450, false)
	t.assert_gt(bridge._sidecar_epoch, stale_epoch, "superseding step_bench bumps _sidecar_epoch")
	t.assert_eq(str(bridge._pending_sidecar_req.get("endpoint", "")), "/step", "busy sidecar queues /step instead of dropping")
	t.assert_true(bool((bridge._pending_sidecar_req.get("body", {}) as Dictionary).get("reset_first", false)), "queued reset_bench + step_bench promotes reset_first=true atomically")
	t.assert_eq(str(bridge.get_state().get("preferred_backend", "")), "local_sidecar", "queued /step preserves local_sidecar without downgrading")
	# 2) Simulate active overload telemetry while delayed stale /reset completion arrives with stale_epoch -> ignored cleanly
	bridge._pending_sidecar_req.clear() # avoid dispatching real HTTP during offline unit test
	bridge.ingest_external_snapshot({
		"backend": "local_sidecar",
		"bench_id": "tire_acquisition_bench",
		"peak_force_n": 85.89,
		"active_hazards": ["mujoco_gate_pinch_jam"],
		"all_finite": true,
	})
	bridge._sidecar_busy = true
	bridge._inflight_sidecar_epoch = stale_epoch
	var clean_reset_bytes := JSON.stringify({"ok": true, "backend": "local_sidecar", "bench_id": "tire_acquisition_bench", "peak_force_n": 0.0, "active_hazards": [], "all_finite": true}).to_utf8_buffer()
	bridge._on_sidecar_http_completed(HTTPRequest.RESULT_SUCCESS, 200, PackedStringArray(), clean_reset_bytes)
	t.assert_eq(str(bridge.get_state().get("backend", "")), "local_sidecar", "stale completion ignored cleanly without fallback overwrite")
	t.assert_contains(bridge.get_state().get("active_hazards", []), "mujoco_gate_pinch_jam", "stale reset completion preserves active hazard")
	t.assert_near(float(bridge.get_state().get("peak_force_n", 0.0)), 85.89, 1e-2, "stale reset completion preserves peak_force_n")
	# 3) Direct atomic step_bench(..., reset_first=true) wipes prior hazards and steps nominal cleanly
	t.assert_contains(bridge.get_state().get("active_hazards", []), "mujoco_gate_pinch_jam", "prior pinch hazard active before atomic reset_first step")
	bridge._set_headless_override_for_test(-1)
	bridge.set_backend("analytical_fallback")
	var atomic_bridge_nom := bridge.step_bench({"lift_force_n": 8.0, "gate_force_n": 4.0, "gate_stroke_mm": 54.0, "lateral_offset_mm": 0.0}, 450, true)
	t.assert_eq((atomic_bridge_nom.get("active_hazards", ["x"]) as Array).size(), 0, "bridge.step_bench(..., reset_first=true) clears prior hazards atomically")
	t.assert_lt(float(atomic_bridge_nom.get("peak_force_n", 99.0)), 15.0, "bridge.step_bench(..., reset_first=true) produces nominal peak force")

	# Item 3a: set_backend("wasm_worker") desktop fallback bumps epoch & clears queued sidecar state
	bridge._set_headless_override_for_test(0)
	bridge.set_backend("local_sidecar")
	var wasm_fb_epoch := bridge._sidecar_epoch
	bridge._sidecar_busy = true
	bridge._inflight_sidecar_epoch = wasm_fb_epoch
	bridge._pending_sidecar_req = {"endpoint": "/step", "body": {"reset_first": true}, "epoch": wasm_fb_epoch}
	bridge._pending_reset_before_step = true
	var wasm_fb := bridge.set_backend("wasm_worker")
	t.assert_eq(str(wasm_fb.get("backend", "")), "analytical_fallback", "desktop set_backend('wasm_worker') falls back to analytical_fallback")
	t.assert_gt(bridge._sidecar_epoch, wasm_fb_epoch, "set_backend('wasm_worker') desktop fallback bumps _sidecar_epoch")
	t.assert_true(bridge._pending_sidecar_req.is_empty(), "set_backend('wasm_worker') clears _pending_sidecar_req")
	t.assert_false(bridge._pending_reset_before_step, "set_backend('wasm_worker') clears _pending_reset_before_step")
	var stale_sidecar_bytes := JSON.stringify({"ok": true, "backend": "local_sidecar", "bench_id": "tire_acquisition_bench", "all_finite": true}).to_utf8_buffer()
	bridge._on_sidecar_http_completed(HTTPRequest.RESULT_SUCCESS, 200, PackedStringArray(), stale_sidecar_bytes)
	t.assert_eq(str(bridge.get_state().get("backend", "")), "analytical_fallback", "stale local_sidecar completion cannot flip backend back after wasm_worker fallback")

	# Item 3b: Multiple queued /step calls while _sidecar_busy preserve reset_first=true until dispatch
	bridge.set_backend("local_sidecar")
	bridge._sidecar_busy = true
	bridge._inflight_sidecar_epoch = bridge._sidecar_epoch
	bridge.step_bench({"lift_force_n": 8.0, "gate_force_n": 4.0}, 450, true)
	t.assert_true(bool((bridge._pending_sidecar_req.get("body", {}) as Dictionary).get("reset_first", false)), "first queued /step records reset_first=true")
	bridge.step_bench({"lift_force_n": 9.0, "gate_force_n": 4.0}, 200, false)
	t.assert_true(bool((bridge._pending_sidecar_req.get("body", {}) as Dictionary).get("reset_first", false)), "second queued /step(reset_first=false) preserves pending reset_first=true")
	t.assert_true(bridge._pending_reset_before_step, "_pending_reset_before_step stays true until actual HTTP dispatch")
	bridge._pending_sidecar_req.clear()
	bridge._pending_reset_before_step = false
	bridge._sidecar_busy = false
	bridge._set_headless_override_for_test(-1)
	bridge.setup(cfg)

	# Open drivetrain bench with default Pololu #4754 config
	bridge.open_bench("drivetrain_traction_curb_bench", cfg)
	var p0: Dictionary = bridge.get_state().get("robot_params", {})
	t.assert_near(float(p0.get("motor_stall_torque_nm", 0.0)), 27.0 * 0.0980665, 1e-3, "default stall torque propagated")
	t.assert_near(float(p0.get("total_mass_kg", 0.0)), cfg.get_total_mass_kg(), 1e-3, "default mass propagated")

	# Swap motor/wheel/mass -> updated bench parameters reflected & change dynamics
	cfg.apply_patch({
		"motor_id": "high_torque_100to1",
		"wheel_id": "60mm_high_grip",
		"chassis_mass_kg": 0.65,
	})
	bridge.open_bench("drivetrain_traction_curb_bench", cfg)
	var p1: Dictionary = bridge.get_state().get("robot_params", {})
	t.assert_eq(str(p1.get("motor_id", "")), "high_torque_100to1", "swapped motor_id propagated to MuJoCoBridge")
	t.assert_near(float(p1.get("motor_stall_torque_nm", 0.0)), 38.0 * 0.0980665, 1e-3, "100:1 torque propagated")
	t.assert_near(float(p1.get("surface_mu", 0.0)), 0.55, 1e-3, "60mm_high_grip mu=0.55 propagated")
	t.assert_gt(float(p1.get("total_mass_kg", 0.0)), 1.60, "increased chassis mass propagated")

	# External WASM snapshot ingestion & non-finite guard
	bridge.open_bench("tire_acquisition_bench", cfg)
	var snap_ok := bridge.ingest_external_snapshot({
		"backend": "wasm_worker",
		"mujoco_version": "4.1.0",
		"bench_id": "tire_acquisition_bench",
		"contact_force_n": 6.4,
		"peak_force_n": 29.1,
		"compression_mm": 5.8,
		"displacement_mm": 54.1,
		"active_hazards": ["mujoco_gate_pinch_jam"],
		"all_finite": true,
	})
	t.assert_true(bool(snap_ok.get("ok", false)), "valid external WASM snapshot ingested")
	t.assert_true(bridge.worker_started, "worker_started becomes true after WASM snapshot")
	t.assert_contains(bridge.get_state().get("active_hazards", []), "mujoco_gate_pinch_jam", "external hazard ingested")

	var snap_bad := bridge.ingest_external_snapshot({
		"backend": "wasm_worker",
		"bench_id": "tire_acquisition_bench",
		"peak_force_n": NAN,
		"all_finite": false,
	})
	t.assert_false(bool(snap_bad.get("ok", true)), "non-finite external snapshot rejected")
	t.assert_near(float(bridge.get_state().get("peak_force_n", 0.0)), 29.1, 1e-3, "rejected snapshot preserves previous peak_force_n")

	bridge.reset_bench()
	t.assert_eq((bridge.get_state().get("active_hazards", ["x"]) as Array).size(), 0, "reset_bench clears ingested hazard")

	if bridge.get_parent() != null:
		bridge.get_parent().remove_child(bridge)
	bridge.free()


func _test_main_and_hud_soft_contact_integration(t: TestHarness) -> void:
	var base_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)
	var packed := ResourceLoader.load("res://scenes/main.tscn") as PackedScene
	t.assert_not_null(packed, "scenes/main.tscn loads")
	if packed == null:
		return

	var main := packed.instantiate()
	t.tree.root.add_child(main)
	await t.tree.physics_frame

	var d0: Dictionary = main.get_diagnostics()
	t.assert_true(bool(d0.get("soft_contact_slot_ready", false)), "soft_contact_slot_ready == true")
	var sc0: Dictionary = d0.get("soft_contact_state", {})
	t.assert_false(bool(sc0.get("worker_started", true)), "boot worker_started == false")

	# Swap parts on Main -> propagates to MuJoCoBridge
	main.apply_robot_patch({"motor_id": "high_torque_100to1", "wheel_id": "60mm_high_grip"})
	var d_swapped: Dictionary = main.get_diagnostics()
	var sc_params: Dictionary = (d_swapped.get("soft_contact_state", {}) as Dictionary).get("robot_params", {})
	t.assert_eq(str(sc_params.get("motor_id", "")), "high_torque_100to1", "Main.apply_robot_patch propagates motor_id to MuJoCoBridge")

	# Open & step via Main / JS bridge dispatcher
	var open_r: Variant = main.invoke_bridge_method("openSoftContactBench", ["plush_obstacle_contact_bench"])
	t.assert_true(bool((open_r as Dictionary).get("ok", false)), "bridge openSoftContactBench succeeds")
	var open_nom: Dictionary = (open_r as Dictionary).get("nominal_reference", {})
	var open_delta: Dictionary = (open_r as Dictionary).get("delta_vs_nominal", {})
	t.assert_gt(float(open_nom.get("peak_force_n", 0.0)), 1.0, "Wave 35: plush bench exposes verified MuJoCo 4.1.0 nominal_reference")
	t.assert_false(bool(open_delta.get("has_delta", true)), "Wave 35: delta_vs_nominal.has_delta is false before stepping")
	var step_r: Variant = main.invoke_bridge_method("stepSoftContactBench", [{"approach_speed_m_s": 1.0, "lateral_offset_mm": 45.0}, 350])
	t.assert_true(bool((step_r as Dictionary).get("ok", false)), "bridge stepSoftContactBench succeeds")
	var step_delta: Dictionary = (step_r as Dictionary).get("delta_vs_nominal", {})
	t.assert_true(bool(step_delta.get("has_delta", false)), "Wave 35: delta_vs_nominal.has_delta is true after stepping")
	t.assert_gt(float(step_delta.get("peak_force_n", 0.0)), 15.0, "Wave 35: overload step shows large positive peak force delta vs nominal")
	t.assert_contains((step_r as Dictionary).get("active_hazards", []), "mujoco_plush_wedge_stall", "bridge step triggers plush wedge stall")

	var rst_r: Variant = main.invoke_bridge_method("resetSoftContactBench", [])
	t.assert_true(bool((rst_r as Dictionary).get("ok", false)), "bridge resetSoftContactBench succeeds")
	t.assert_eq(((rst_r as Dictionary).get("active_hazards", ["x"]) as Array).size(), 0, "bridge reset clears active hazards")

	var url_bad: Variant = main.invoke_bridge_method("setSoftContactSidecarUrl", ["http://example.com:8765"])
	t.assert_false(bool((url_bad as Dictionary).get("ok", true)), "bridge rejects non-loopback sidecar URL")

	# HUD Soft-Contact controls wired inside SoftContactBenchSlot
	var hud := main.get_node_or_null("HudLayer") as HudController
	t.assert_not_null(hud, "HudLayer present")
	if hud != null:
		main.apply_preset("soft_contact_bench")
		var bench_opt := hud.find_child("SoftBenchSelectOption", true, false) as OptionButton
		var backend_opt := hud.find_child("SoftBenchBackendOption", true, false) as OptionButton
		var step_btn := hud.find_child("SoftBenchStepBtn", true, false) as Button
		var overload_btn := hud.find_child("SoftBenchOverloadBtn", true, false) as Button
		var reset_btn := hud.find_child("SoftBenchResetBtn", true, false) as Button
		var hazard_banner := hud.find_child("SoftBenchHazardBanner", true, false) as PanelContainer
		var soft_viz := hud.get_soft_contact_visualizer()
		t.assert_not_null(bench_opt, "SoftBenchSelectOption present in HUD")
		t.assert_not_null(backend_opt, "SoftBenchBackendOption present in HUD")
		t.assert_not_null(step_btn, "SoftBenchStepBtn present in HUD")
		t.assert_not_null(overload_btn, "SoftBenchOverloadBtn present in HUD")
		t.assert_not_null(reset_btn, "SoftBenchResetBtn present in HUD")
		t.assert_not_null(hazard_banner, "SoftBenchHazardBanner present in HUD")
		t.assert_not_null(soft_viz, "Wave 58: SoftContactVisualizerPanel present in Soft Bench tab")
		if overload_btn != null and hazard_banner != null and reset_btn != null:
			overload_btn.pressed.emit()
			t.assert_true(hazard_banner.visible, "SoftBenchOverloadBtn triggers visible red hazard banner")
			if soft_viz != null:
				t.assert_true(soft_viz.is_hazard_highlighted(), "Wave 58: SoftContactVisualizerPanel highlights active hazard on overload")
			var scroll := hud.find_child("DrawerScroll", true, false) as ScrollContainer
			if scroll != null:
				await t.tree.process_frame
				var sr := scroll.get_global_rect()
				for abtn_v in [step_btn, overload_btn, reset_btn]:
					var abtn := abtn_v as Button
					var abr := abtn.get_global_rect()
					t.assert_true(abr.position.y >= sr.position.y - 1.0 and abr.end.y <= sr.end.y + 1.0, "Soft Bench action button '%s' stays visible above fold even with hazard banner (btn_end=%.1f <= scroll_end=%.1f)" % [abtn.name, abr.end.y, sr.end.y])
				if soft_viz != null:
					t.assert_true(soft_viz.size.x >= 200.0 and soft_viz.size.y >= 140.0, "Wave 58: SoftContactVisualizerPanel has non-zero layout dimensions (%.0fx%.0f)" % [soft_viz.size.x, soft_viz.size.y])
			reset_btn.pressed.emit()
			t.assert_false(hazard_banner.visible, "SoftBenchResetBtn clears hazard banner")
			if soft_viz != null:
				t.assert_false(soft_viz.is_hazard_highlighted(), "Wave 58: SoftContactVisualizerPanel clears hazard highlight on reset")

		# Wave 58: Verify visualizer tracks all 3 focus benches cleanly
		if soft_viz != null:
			for bid in SoftContactSolverAdapter.BENCH_ORDER:
				main.open_soft_contact_bench(bid)
				main.step_soft_contact_bench({}, 50, false)
				hud.refresh_from_diagnostics(main.get_diagnostics())
				await t.tree.process_frame
				t.assert_eq(soft_viz.get_active_bench_id(), bid, "Wave 58: SoftContactVisualizerPanel tracks active bench '%s'" % bid)
				t.assert_gt(int(soft_viz.get_soft_state().get("step_count", 0)), 0, "Wave 58: SoftContactVisualizerPanel receives live stepped state for '%s'" % bid)

		# Item 2: surface_mu slider & spinbox sync cleanly after Main.apply_robot_patch() wheel swap
		main.apply_robot_patch({"wheel_id": "80mm_rubber"})
		main.open_soft_contact_bench("drivetrain_traction_curb_bench")
		hud.refresh_from_diagnostics(main.get_diagnostics())
		var mu_spin := hud.find_child("SoftBenchSpin_surface_mu", true, false) as SpinBox
		var mu_slider := hud.find_child("SoftBenchSlider_surface_mu", true, false) as HSlider
		var lift_spin := hud.find_child("SoftBenchSpin_lift_force_n", true, false) as SpinBox
		t.assert_not_null(mu_spin, "SoftBenchSpin_surface_mu present in HUD")
		t.assert_not_null(mu_slider, "SoftBenchSlider_surface_mu present in HUD")
		if mu_spin != null and mu_slider != null:
			t.assert_near(mu_spin.value, 0.35, 1e-4, "80mm_rubber sets SoftBenchSpin_surface_mu to 0.35")
			t.assert_near(mu_slider.value, 0.35, 1e-4, "80mm_rubber sets SoftBenchSlider_surface_mu to 0.35")
			main.apply_robot_patch({"wheel_id": "60mm_high_grip"})
			hud.refresh_from_diagnostics(main.get_diagnostics())
			t.assert_near(mu_spin.value, 0.55, 1e-4, "live 60mm_high_grip swap updates SoftBenchSpin_surface_mu to 0.55")
			t.assert_near(mu_slider.value, 0.55, 1e-4, "live 60mm_high_grip swap updates SoftBenchSlider_surface_mu to 0.55")
			# Manual user slider edits survive ordinary 10 Hz refreshes without clobbering
			mu_spin.value = 0.45
			if lift_spin != null:
				lift_spin.value = 11.5
			for _tick in range(4):
				hud.refresh_from_diagnostics(main.get_diagnostics())
				await t.tree.process_frame
			t.assert_near(mu_spin.value, 0.45, 1e-4, "manual SoftBenchSpin_surface_mu edit survives 10 Hz refresh")
			if lift_spin != null:
				t.assert_near(lift_spin.value, 11.5, 1e-4, "manual SoftBenchSpin_lift_force_n edit survives 10 Hz refresh")

		# Verify mobile portrait touch panels do not overlap horizontally at 430x932
		hud.set_touch_controls_forced(true)
		hud.apply_responsive_mobile_layout(Vector2(430.0, 932.0))
		await t.tree.process_frame
		var dpad := hud.find_child("MobileDpadPanel", true, false) as PanelContainer
		var act := hud.find_child("MobileActionPanel", true, false) as PanelContainer
		if dpad != null and act != null:
			t.assert_lt(dpad.offset_right, 430.0 + act.offset_left, "MobileDpadPanel & MobileActionPanel do not overlap at 430x932")
		hud.set_touch_controls_forced(false)

	# Wave 4 Track E2: Live mid-match Jolt tire override sync + MuJoCo tire focus bench override sync
	main.set_tire_mass_g(125.0)
	main.set_tire_ground_mu(0.42)
	var red_tb: RigidBody3D = main.arena_builder.get_red_tire()
	var blue_tb: RigidBody3D = main.arena_builder.get_blue_tire()
	t.assert_not_null(red_tb, "Wave 4: live RedSpareTire RigidBody3D present")
	t.assert_not_null(blue_tb, "Wave 4: live BlueSpareTire RigidBody3D present")
	if red_tb != null and blue_tb != null:
		t.assert_near(red_tb.mass, 0.125, 1e-4, "Wave 4: set_tire_mass_g updates live Jolt RedSpareTire mass immediately")
		t.assert_near(blue_tb.mass, 0.125, 1e-4, "Wave 4: set_tire_mass_g updates live Jolt BlueSpareTire mass immediately")
		t.assert_near(red_tb.physics_material_override.friction, 0.42, 1e-4, "Wave 4: set_tire_ground_mu updates live Jolt RedSpareTire friction immediately")
		t.assert_near(blue_tb.physics_material_override.friction, 0.42, 1e-4, "Wave 4: set_tire_ground_mu updates live Jolt BlueSpareTire friction immediately")
	for tbid in ["tire_acquisition_bench", "flat_floor_tire_acquisition_bench", "bore_mandrel_fork_bench"]:
		var ob: Dictionary = main.open_soft_contact_bench(tbid)
		var rp_ob: Dictionary = ob.get("robot_params", {}) as Dictionary
		t.assert_near(float(rp_ob.get("tire_mass_g", 0.0)), 125.0, 0.1, "Wave 4: %s receives tire_mass_g=125" % tbid)
		t.assert_near(float(rp_ob.get("tire_ground_mu", 0.0)), 0.42, 0.01, "Wave 4: %s receives tire_ground_mu=0.42" % tbid)

	t.tree.root.remove_child(main)
	main.free()
	var end_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)
	t.assert_eq(int(end_orphans), int(base_orphans), "Main + MuJoCoBridge + SoftBench HUD leaks zero orphan nodes")
