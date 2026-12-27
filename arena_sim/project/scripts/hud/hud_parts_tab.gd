class_name HudPartsTab
extends RefCounted

## Swap Parts drawer tab builder, diagnostics presenter, and bench fit editor.


func build(parent: Control, refs: Dictionary, call_main: Callable) -> void:
	var page := HudThemeHelpers.make_drawer_page(parent, "parts", refs)

	# Gate Badges
	var gate_row := HBoxContainer.new()
	gate_row.add_theme_constant_override("separation", 8)
	page.add_child(gate_row)

	var badge_sizing_box := PanelContainer.new()
	badge_sizing_box.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	badge_sizing_box.add_theme_stylebox_override(
		"panel",
		HudThemeHelpers.make_panel_style(HudThemeHelpers.COL_BG_CARD, HudThemeHelpers.COL_EMERALD, 6, 2, 8, 6)
	)
	gate_row.add_child(badge_sizing_box)
	refs["badge_sizing_box"] = badge_sizing_box

	var lbl_sizing_box := HudThemeHelpers.make_label("10 in Box: PASS", HudThemeHelpers.COL_EMERALD, 12)
	lbl_sizing_box.name = "PartsSizingBoxBadgeLabel"
	lbl_sizing_box.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	badge_sizing_box.add_child(lbl_sizing_box)
	refs["lbl_sizing_box"] = lbl_sizing_box

	var badge_motor_gap := PanelContainer.new()
	badge_motor_gap.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	badge_motor_gap.add_theme_stylebox_override(
		"panel",
		HudThemeHelpers.make_panel_style(HudThemeHelpers.COL_BG_CARD, HudThemeHelpers.COL_RED, 6, 2, 8, 6)
	)
	gate_row.add_child(badge_motor_gap)
	refs["badge_motor_gap"] = badge_motor_gap

	var lbl_motor_gap := HudThemeHelpers.make_label("8 mm Motor Gap: FAIL", HudThemeHelpers.COL_RED, 12)
	lbl_motor_gap.name = "PartsMotorGapBadgeLabel"
	lbl_motor_gap.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	badge_motor_gap.add_child(lbl_motor_gap)
	refs["lbl_motor_gap"] = lbl_motor_gap

	var btn_auto_fix_motor_gap := HudThemeHelpers.make_chip_button(
		"Auto-Fix Motor Gap: Widen Track -> 202 mm (PASS)",
		"AutoFixMotorGapBtn",
		HudThemeHelpers.COL_EMERALD,
		true
	)
	btn_auto_fix_motor_gap.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	btn_auto_fix_motor_gap.pressed.connect(func() -> void:
		refs["last_synced_robot_sig"] = ""
		call_main.call("apply_robot_patch", [{"track_mm": 202.0}])
	)
	page.add_child(btn_auto_fix_motor_gap)
	refs["btn_auto_fix_motor_gap"] = btn_auto_fix_motor_gap

	var prof_card := HudThemeHelpers.make_section_card(page, "Quick Build Profiles (One-Tap A/B)")
	var prof_row := HFlowContainer.new()
	prof_row.add_theme_constant_override("h_separation", 4)
	prof_row.add_theme_constant_override("v_separation", 4)
	prof_card.add_child(prof_row)
	var quick_profiles: Array[Dictionary] = [
		{
			"id": "baseline_190",
			"label": "Baseline 190mm (CAD)",
			"patch": {
				"chassis_id": "square_10in",
				"motor_id": "pololu_4754_70to1",
				"wheel_id": "80mm_rubber",
				"track_mm": 190.0,
				"source_voltage_v": 12.0,
				"mechanism_id": "fork_and_54mm_gate",
				"sensor_suite_id": "tof_5ray_plus_cam",
			},
		},
		{
			"id": "mule_202",
			"label": "Mule Square 202mm",
			"patch": {
				"chassis_id": "square_10in",
				"motor_id": "pololu_4754_70to1",
				"wheel_id": "80mm_rubber",
				"track_mm": 202.0,
				"source_voltage_v": 12.0,
				"mechanism_id": "fork_and_54mm_gate",
				"sensor_suite_id": "tof_5ray_plus_cam",
			},
		},
		{
			"id": "round_scoop_202",
			"label": "Round + Scoop 202mm",
			"patch": {
				"chassis_id": "round_10in",
				"motor_id": "pololu_4754_70to1",
				"wheel_id": "80mm_rubber",
				"track_mm": 202.0,
				"source_voltage_v": 12.0,
				"mechanism_id": "compliant_roller_scoop",
				"sensor_suite_id": "tof_5ray_plus_cam",
			},
		},
		{
			"id": "compact_round_8_5",
			"label": "Compact Round 8.5\" (202mm)",
			"patch": {
				"chassis_id": "round_8_5in",
				"motor_id": "pololu_4754_70to1",
				"wheel_id": "80mm_rubber",
				"track_mm": 202.0,
				"source_voltage_v": 12.0,
				"mechanism_id": "compliant_roller_scoop",
				"sensor_suite_id": "tof_5ray_plus_cam",
			},
		},
		{
			"id": "bare_wedge_202",
			"label": "Bare-Floor Wedge 202mm",
			"patch": {
				"chassis_id": "square_10in",
				"motor_id": "pololu_4754_70to1",
				"wheel_id": "80mm_rubber",
				"track_mm": 202.0,
				"source_voltage_v": 12.0,
				"mechanism_id": "beveled_wedge_roller_scoop",
				"sensor_suite_id": "tof_5ray_plus_cam",
			},
		},
		{
			"id": "bare_mandrel_202",
			"label": "Bare-Floor Mandrel 202mm",
			"patch": {
				"chassis_id": "square_10in",
				"motor_id": "pololu_4754_70to1",
				"wheel_id": "80mm_rubber",
				"track_mm": 202.0,
				"source_voltage_v": 12.0,
				"mechanism_id": "bore_mandrel_fork",
				"sensor_suite_id": "tof_5ray_plus_cam",
			},
		},
	]
	var quick_profile_buttons: Dictionary = {}
	for pdef in quick_profiles:
		var pid := str(pdef["id"])
		var p_patch: Dictionary = pdef["patch"] as Dictionary
		var pbtn := HudThemeHelpers.make_chip_button(str(pdef["label"]), "QuickProfileBtn_%s" % pid, HudThemeHelpers.COL_BORDER, false)
		var clears_pit_fixture := pid in ["bare_mandrel_202", "bare_wedge_202"]
		pbtn.pressed.connect(func() -> void:
			refs["last_synced_robot_sig"] = ""
			call_main.call("apply_robot_patch", [p_patch.duplicate(true)])
			if clears_pit_fixture:
				call_main.call("set_pit_fixture_enabled", [false])
		)
		prof_row.add_child(pbtn)
		quick_profile_buttons[pid] = pbtn
	refs["quick_profile_buttons"] = quick_profile_buttons

	# Chassis
	var ch_card := HudThemeHelpers.make_section_card(page, "Chassis Base")
	var chassis_opt := HudThemeHelpers.add_labeled_option(ch_card, "Preset", "ChassisOption")
	var chassis_ids: Array[String] = []
	for cid in RobotConfig.list_chassis_presets():
		chassis_ids.append(cid)
		chassis_opt.add_item(cid)
	chassis_opt.item_selected.connect(func(idx: int) -> void:
		if bool(refs.get("syncing_ui", false)) or idx < 0 or idx >= chassis_ids.size():
			return
		var cid := chassis_ids[idx]
		if cid != "custom":
			refs["last_synced_robot_sig"] = ""
			call_main.call("apply_robot_patch", [{"chassis_id": cid}])
	)
	refs["chassis_opt"] = chassis_opt
	refs["chassis_ids"] = chassis_ids

	var ch_grid := GridContainer.new()
	ch_grid.columns = 2
	ch_grid.add_theme_constant_override("h_separation", 8)
	ch_grid.add_theme_constant_override("v_separation", 4)
	ch_card.add_child(ch_grid)
	var chassis_w_spin := HudThemeHelpers.add_grid_spin(ch_grid, "Width (in)", 4.0, 16.0, 0.25, 10.0, "ChassisWidthSpin")
	var chassis_l_spin := HudThemeHelpers.add_grid_spin(ch_grid, "Length (in)", 4.0, 16.0, 0.25, 10.0, "ChassisLengthSpin")
	var chassis_mass_spin := HudThemeHelpers.add_grid_spin(ch_grid, "Chassis Mass (kg)", 0.1, 3.0, 0.02, 0.32, "ChassisMassSpin")
	refs["chassis_w_spin"] = chassis_w_spin
	refs["chassis_l_spin"] = chassis_l_spin
	refs["chassis_mass_spin"] = chassis_mass_spin

	var apply_ch := HudThemeHelpers.make_chip_button("Apply Custom Chassis", "ApplyChassisBtn", HudThemeHelpers.COL_CYAN, false)
	apply_ch.pressed.connect(func() -> void:
		for sb in [chassis_w_spin, chassis_l_spin, chassis_mass_spin]:
			sb.apply()
		refs["last_synced_robot_sig"] = ""
		call_main.call("apply_robot_patch", [{
			"chassis_id": "custom",
			"chassis_width_in": chassis_w_spin.value,
			"chassis_length_in": chassis_l_spin.value,
			"chassis_mass_kg": chassis_mass_spin.value,
		}])
	)
	ch_card.add_child(apply_ch)

	# Motor
	var m_card := HudThemeHelpers.make_section_card(page, "Drive Gearmotors (x2)")
	var motor_opt := HudThemeHelpers.add_labeled_option(m_card, "Motor Preset", "MotorOption")
	var motor_ids: Array[String] = []
	for mid in RobotConfig.list_motor_presets():
		motor_ids.append(mid)
		motor_opt.add_item(mid)
	motor_opt.item_selected.connect(func(idx: int) -> void:
		if bool(refs.get("syncing_ui", false)) or idx < 0 or idx >= motor_ids.size():
			return
		var mid := motor_ids[idx]
		if mid != "custom":
			refs["last_synced_robot_sig"] = ""
			call_main.call("apply_robot_patch", [{"motor_id": mid}])
	)
	refs["motor_opt"] = motor_opt
	refs["motor_ids"] = motor_ids

	var lbl_motor_spec := HudThemeHelpers.make_label("Pololu #4754: 12V | 150 RPM | 27 kg*cm | 37Dx70L mm", HudThemeHelpers.COL_MUTED, 11)
	lbl_motor_spec.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	lbl_motor_spec.custom_minimum_size = Vector2(40.0, 0.0)
	lbl_motor_spec.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	m_card.add_child(lbl_motor_spec)
	refs["lbl_motor_spec"] = lbl_motor_spec

	# Wheels & Track
	var wh_card := HudThemeHelpers.make_section_card(page, "Wheels, Track & Surface Traction")
	var wheel_opt := HudThemeHelpers.add_labeled_option(wh_card, "Wheel Preset", "WheelOption")
	var wheel_ids: Array[String] = []
	for wid in RobotConfig.list_wheel_presets():
		wheel_ids.append(wid)
		wheel_opt.add_item(wid)
	wheel_opt.item_selected.connect(func(idx: int) -> void:
		if bool(refs.get("syncing_ui", false)) or idx < 0 or idx >= wheel_ids.size():
			return
		var wid := wheel_ids[idx]
		if wid != "custom":
			refs["last_synced_robot_sig"] = ""
			call_main.call("apply_robot_patch", [{"wheel_id": wid}])
	)
	refs["wheel_opt"] = wheel_opt
	refs["wheel_ids"] = wheel_ids

	var wh_grid := GridContainer.new()
	wh_grid.columns = 2
	wh_grid.add_theme_constant_override("h_separation", 8)
	wh_grid.add_theme_constant_override("v_separation", 4)
	wh_card.add_child(wh_grid)
	var wheel_d_spin := HudThemeHelpers.add_grid_spin(wh_grid, "Wheel Dia (mm)", 30.0, 140.0, 2.0, 80.0, "WheelDiaSpin")
	var track_spin := HudThemeHelpers.add_grid_spin(wh_grid, "Track Width (mm)", 120.0, 260.0, 2.0, 190.0, "TrackMmSpin")
	var mu_spin := HudThemeHelpers.add_grid_spin(wh_grid, "Tire Friction mu", 0.10, 1.20, 0.02, 0.35, "SurfaceMuSpin")
	refs["wheel_d_spin"] = wheel_d_spin
	refs["track_spin"] = track_spin
	refs["mu_spin"] = mu_spin

	var apply_wh := HudThemeHelpers.make_chip_button("Apply Wheel / Track / mu", "ApplyWheelsBtn", HudThemeHelpers.COL_CYAN, false)
	apply_wh.pressed.connect(func() -> void:
		for sb in [wheel_d_spin, track_spin, mu_spin]:
			sb.apply()
		refs["last_synced_robot_sig"] = ""
		call_main.call("apply_robot_patch", [{
			"wheel_diameter_mm": wheel_d_spin.value,
			"track_mm": track_spin.value,
			"surface_mu": mu_spin.value,
		}])
	)
	wh_card.add_child(apply_wh)

	# Mechanism & Sensor Suite
	var ms_card := HudThemeHelpers.make_section_card(page, "Pickup Mechanism & Sensor Suite")
	var mech_opt := HudThemeHelpers.add_labeled_option(ms_card, "Mechanism", "MechanismOption")
	var mech_ids: Array[String] = []
	for pk in RobotConfig.list_mechanism_presets():
		mech_ids.append(pk)
		mech_opt.add_item(pk)
	mech_opt.item_selected.connect(func(idx: int) -> void:
		if bool(refs.get("syncing_ui", false)) or idx < 0 or idx >= mech_ids.size():
			return
		call_main.call("apply_robot_patch", [{"mechanism_id": mech_ids[idx]}])
	)
	refs["mech_opt"] = mech_opt
	refs["mech_ids"] = mech_ids

	var lbl_mech_spec := HudThemeHelpers.make_label("Mechanism: fork_and_54mm_gate (10x10x3 frame clearance; D-shaft fit OK)", HudThemeHelpers.COL_MUTED, 11)
	lbl_mech_spec.name = "MechanismSpecLabel"
	lbl_mech_spec.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	lbl_mech_spec.custom_minimum_size = Vector2(40.0, 0.0)
	lbl_mech_spec.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	ms_card.add_child(lbl_mech_spec)
	refs["lbl_mech_spec"] = lbl_mech_spec

	var sensor_opt := HudThemeHelpers.add_labeled_option(ms_card, "Sensor Suite", "SensorSuiteOption")
	var sensor_ids: Array[String] = []
	for sk in RobotConfig.list_sensor_presets():
		sensor_ids.append(sk)
		sensor_opt.add_item(sk)
	sensor_opt.item_selected.connect(func(idx: int) -> void:
		if bool(refs.get("syncing_ui", false)) or idx < 0 or idx >= sensor_ids.size():
			return
		call_main.call("apply_robot_patch", [{"sensor_suite_id": sensor_ids[idx]}])
	)
	refs["sensor_opt"] = sensor_opt
	refs["sensor_ids"] = sensor_ids

	var env_card := HudThemeHelpers.make_section_card(page, "Mass & Performance Envelope")
	var lbl_parts_envelope := HudThemeHelpers.make_rich_label("PartsEnvelopeLabel", 86.0)
	env_card.add_child(lbl_parts_envelope)
	refs["lbl_parts_envelope"] = lbl_parts_envelope

	var exp_btn := HudThemeHelpers.make_chip_button("Export robot-config/1 JSON", "ExportRobotConfigBtn", HudThemeHelpers.COL_EMERALD, true)
	exp_btn.pressed.connect(func() -> void:
		var cb: Variant = refs.get("on_export_robot_config")
		if cb is Callable:
			(cb as Callable).call()
	)
	env_card.add_child(exp_btn)

	# Wave 65: Collapsible Interactive Workbench Calibration Editor (E02/E03 caliper & bench overrides)
	var cal_card := HudThemeHelpers.make_section_card(page, "Workbench Calibration Overrides (E02/E03)")
	var btn_bench_cal_toggle := HudThemeHelpers.make_chip_button("Show Bench Fit Editor", "BenchCalToggleBtn", HudThemeHelpers.COL_AMBER, false)
	btn_bench_cal_toggle.tooltip_text = "Expand interactive E02/E03 caliper & floor trial overrides (wheel OD, track, RPM, bus V, mu, chassis mass)"
	var bench_cal_panel := VBoxContainer.new()
	bench_cal_panel.name = "BenchCalPanel"
	bench_cal_panel.visible = false
	bench_cal_panel.add_theme_constant_override("separation", 6)
	btn_bench_cal_toggle.pressed.connect(func() -> void:
		bench_cal_panel.visible = not bench_cal_panel.visible
		btn_bench_cal_toggle.text = "Hide Bench Fit Editor" if bench_cal_panel.visible else "Show Bench Fit Editor"
		HudThemeHelpers.style_chip_button(btn_bench_cal_toggle, HudThemeHelpers.COL_AMBER, bench_cal_panel.visible)
	)
	cal_card.add_child(btn_bench_cal_toggle)
	cal_card.add_child(bench_cal_panel)
	refs["btn_bench_cal_toggle"] = btn_bench_cal_toggle
	refs["bench_cal_panel"] = bench_cal_panel

	var cal_note := HudThemeHelpers.make_label(
		"UNMEASURED / USER BENCH OVERRIDE — enter caliper & E02/E03 trial numbers; never overwrites repo files.",
		HudThemeHelpers.COL_MUTED,
		10
	)
	cal_note.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	cal_note.custom_minimum_size = Vector2(40.0, 0.0)
	cal_note.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	bench_cal_panel.add_child(cal_note)

	var cal_grid := GridContainer.new()
	cal_grid.columns = 2
	cal_grid.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	cal_grid.add_theme_constant_override("h_separation", 6)
	cal_grid.add_theme_constant_override("v_separation", 4)
	bench_cal_panel.add_child(cal_grid)

	var spin_bench_wheel_dia := HudThemeHelpers.add_grid_spin(cal_grid, "Wheel OD (mm)", 30.0, 140.0, 0.2, 80.0, "BenchWheelDiaSpin")
	var spin_bench_track := HudThemeHelpers.add_grid_spin(cal_grid, "Track (mm)", 120.0, 260.0, 0.5, 190.0, "BenchTrackSpin")
	var spin_bench_motor_rpm := HudThemeHelpers.add_grid_spin(cal_grid, "Motor RPM", 30.0, 600.0, 1.0, 150.0, "BenchMotorRpmSpin")
	var spin_bench_bus_v := HudThemeHelpers.add_grid_spin(cal_grid, "Bus Volts (V)", 6.0, 18.0, 0.1, 12.0, "BenchBusVoltSpin")
	var spin_bench_mu := HudThemeHelpers.add_grid_spin(cal_grid, "Surface mu", 0.10, 1.20, 0.02, 0.35, "BenchMuSpin")
	var spin_bench_mass := HudThemeHelpers.add_grid_spin(cal_grid, "Chassis (kg)", 0.20, 3.00, 0.02, 0.45, "BenchMassSpin")
	refs["spin_bench_wheel_dia"] = spin_bench_wheel_dia
	refs["spin_bench_track"] = spin_bench_track
	refs["spin_bench_motor_rpm"] = spin_bench_motor_rpm
	refs["spin_bench_bus_v"] = spin_bench_bus_v
	refs["spin_bench_mu"] = spin_bench_mu
	refs["spin_bench_mass"] = spin_bench_mass
	for bsp in [spin_bench_wheel_dia, spin_bench_track, spin_bench_motor_rpm, spin_bench_bus_v, spin_bench_mu, spin_bench_mass]:
		(bsp as SpinBox).value_changed.connect(func(_v: float) -> void:
			if not bool(refs.get("syncing_ui", false)):
				refs["bench_cal_dirty"] = true
		)

	var cal_btn_row := HFlowContainer.new()
	cal_btn_row.add_theme_constant_override("h_separation", 6)
	cal_btn_row.add_theme_constant_override("v_separation", 4)
	bench_cal_panel.add_child(cal_btn_row)

	var apply_cal_btn := HudThemeHelpers.make_chip_button("Apply Bench Fit", "ApplyBenchFitBtn", HudThemeHelpers.COL_EMERALD, true)
	apply_cal_btn.pressed.connect(func() -> void:
		on_apply_bench_fit(refs.get("main", null) as Node, refs)
	)
	cal_btn_row.add_child(apply_cal_btn)

	var exp_cal_btn := HudThemeHelpers.make_chip_button("Export caliper-bench/1", "ExportBenchJsonBtn", HudThemeHelpers.COL_CYAN, false)
	exp_cal_btn.pressed.connect(func() -> void:
		var cb: Variant = refs.get("on_export_caliper_bench")
		if cb is Callable:
			(cb as Callable).call()
	)
	cal_btn_row.add_child(exp_cal_btn)

	var rst_cal_btn := HudThemeHelpers.make_chip_button("Reset Nominal", "ResetBenchNominalBtn", HudThemeHelpers.COL_AMBER, false)
	rst_cal_btn.pressed.connect(func() -> void:
		on_reset_bench_nominal(refs, call_main)
	)
	cal_btn_row.add_child(rst_cal_btn)

	var e02_e03_btn := HudThemeHelpers.make_chip_button("Run Virtual E02/E03 Lab", "VirtualE02E03BenchBtn", HudThemeHelpers.COL_CYAN, false)
	e02_e03_btn.tooltip_text = "Run synthetic E02 motor KV/omega & E03 floor-friction mu bench fit in-browser"
	var lbl_e02_e03_res := HudThemeHelpers.make_label("Virtual E02/E03 Bench: click Run Virtual E02/E03 Lab to inspect synthetic KV & mu.", HudThemeHelpers.COL_MUTED, 10)
	lbl_e02_e03_res.name = "VirtualE02E03ResultLabel"
	lbl_e02_e03_res.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	lbl_e02_e03_res.custom_minimum_size = Vector2(40.0, 0.0)
	lbl_e02_e03_res.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	e02_e03_btn.pressed.connect(func() -> void:
		var m_node := refs.get("main") as Node
		if m_node != null and m_node.has_method("run_virtual_e02_e03_bench"):
			var r_var: Variant = m_node.call("run_virtual_e02_e03_bench", {})
			if r_var is Dictionary:
				var rd := r_var as Dictionary
				var e02_steps_cnt := (rd.get("e02_steps", []) as Array).size() if rd.get("e02_steps") is Array else int(rd.get("e02_steps", 0))
				var fit_d: Dictionary = rd.get("e02_fit", {}) as Dictionary
				var fit_note := ""
				if bool(fit_d.get("ok", false)):
					var lf: Dictionary = fit_d.get("left", {}) as Dictionary
					var rf: Dictionary = fit_d.get("right", {}) as Dictionary
					var kl := float(lf.get("k_rpm_per_duty", 0.0))
					var kr := float(rf.get("k_rpm_per_duty", 0.0))
					var dbl := float(lf.get("deadband_duty", 0.0))
					var dbr := float(rf.get("deadband_duty", 0.0))
					var asym_pct := (absf(kl - kr) / maxf(1e-6, 0.5 * (kl + kr))) * 100.0
					fit_note = " | Fit L/R k=%.1f/%.1f (%.1f%% asym), db=%.3f/%.3f" % [kl, kr, asym_pct, dbl, dbr]
				lbl_e02_e03_res.text = "Virtual Lab (Synthetic): E02 %d steps (%d recs) | E03 %.2f m, %.1f deg | %.2f mWh, +%.2f C%s" % [
					e02_steps_cnt,
					int(rd.get("e02_record_count", 0)),
					float(rd.get("e03_straight_distance_m", 0.0)),
					float(rd.get("e03_spin_yaw_deg", 0.0)),
					float(rd.get("energy_mwh", 0.0)),
					float(rd.get("thermal_delta_t_c", 0.0)),
					fit_note,
				]
				lbl_e02_e03_res.add_theme_color_override("font_color", HudThemeHelpers.COL_EMERALD)
				refs["e02_e03_source"] = "lab"
	)
	cal_btn_row.add_child(e02_e03_btn)

	var autofit_btn := HudThemeHelpers.make_chip_button("Auto-Fit L/R Motors", "AutoFitLrMotorsBtn", HudThemeHelpers.COL_EMERALD, false)
	autofit_btn.tooltip_text = "Run least-squares L/R motor-calibration/v1 fit (matching tools/bench/fit_motor.py) on Virtual E02 telemetry and apply to RobotConfig"
	autofit_btn.pressed.connect(func() -> void:
		var m_node := refs.get("main") as Node
		if m_node != null and m_node.has_method("fit_and_apply_virtual_e02_motor_cal"):
			var f_var: Variant = m_node.call("fit_and_apply_virtual_e02_motor_cal", "")
			if f_var is Dictionary and bool((f_var as Dictionary).get("ok", false)):
				var fd := f_var as Dictionary
				lbl_e02_e03_res.text = "Applied L/R Fit (Synthetic): %s" % str(fd.get("summary", "applied"))
				lbl_e02_e03_res.add_theme_color_override("font_color", HudThemeHelpers.COL_EMERALD)
				refs["e02_e03_source"] = "autofit"
	)
	cal_btn_row.add_child(autofit_btn)

	var dl_e02_btn := HudThemeHelpers.make_chip_button("Download E02 (.jsonl)", "DownloadVirtualE02Btn", HudThemeHelpers.COL_BORDER, false)
	dl_e02_btn.tooltip_text = "Download Virtual E02 telemetry-v1.json JSONL (compatible with tools/bench/fit_motor.py)"
	dl_e02_btn.pressed.connect(func() -> void:
		var cb: Variant = refs.get("on_export_virtual_e02_jsonl")
		if cb is Callable:
			(cb as Callable).call()
	)
	cal_btn_row.add_child(dl_e02_btn)

	var dl_e03_btn := HudThemeHelpers.make_chip_button("Download E03 (.jsonl)", "DownloadVirtualE03Btn", HudThemeHelpers.COL_BORDER, false)
	dl_e03_btn.tooltip_text = "Download Virtual E03 floor-trial telemetry-v1.json JSONL"
	dl_e03_btn.pressed.connect(func() -> void:
		var cb: Variant = refs.get("on_export_virtual_e03_jsonl")
		if cb is Callable:
			(cb as Callable).call()
	)
	cal_btn_row.add_child(dl_e03_btn)

	var preflight_btn := HudThemeHelpers.make_chip_button("Run Bench Preflight", "RunVirtualPreflightBtn", HudThemeHelpers.COL_AMBER, false)
	preflight_btn.tooltip_text = "Run synthetic 6-check bench preflight mirroring firmware/pico2/preflight_v2.py (bus voltage, safety latch, nudge polarity, ToF, RT10 routes, RL policy)"
	preflight_btn.pressed.connect(func() -> void:
		var m_node := refs.get("main") as Node
		if m_node != null and m_node.has_method("run_virtual_bench_preflight"):
			var pf_var: Variant = m_node.call("run_virtual_bench_preflight", {})
			if pf_var is Dictionary:
				var pfd := pf_var as Dictionary
				var ordered_tags: Array = [
					["battery_voltage", "BUS"],
					["safety_latch", "ESTOP"],
					["encoder_nudge", "MOTORS"],
					["tof_bus", "TOF"],
					["routes", "ROUTES"],
					["rl_policy", "RL"],
				]
				var tokens: PackedStringArray = PackedStringArray()
				var chk_var: Variant = pfd.get("checks", {})
				if chk_var is Dictionary:
					var chkd := chk_var as Dictionary
					for pair in ordered_tags:
						var k := str(pair[0])
						var lbl_tag := str(pair[1])
						if chkd.has(k) and (chkd[k] is Dictionary):
							var cd := chkd[k] as Dictionary
							var st := "SKIP" if bool(cd.get("skipped_for_safety", false)) else ("PASS" if bool(cd.get("ok", false)) else "FAIL")
							tokens.append("%s:%s" % [lbl_tag, st])
				var summary_txt := str(pfd.get("summary", "Virtual Preflight complete"))
				lbl_e02_e03_res.text = (summary_txt + "\n" + " · ".join(tokens)) if not tokens.is_empty() else summary_txt
				lbl_e02_e03_res.add_theme_color_override(
					"font_color",
					HudThemeHelpers.COL_EMERALD if bool(pfd.get("ok", false)) else HudThemeHelpers.COL_AMBER
				)
				refs["e02_e03_source"] = "preflight"
	)
	cal_btn_row.add_child(preflight_btn)

	bench_cal_panel.add_child(lbl_e02_e03_res)
	refs["lbl_e02_e03_res"] = lbl_e02_e03_res
	refs["e02_e03_source"] = "default"
	refs["last_e03_sig"] = ""


func on_apply_bench_fit(main: Node, refs: Dictionary) -> void:
	var spin_bench_wheel_dia := refs.get("spin_bench_wheel_dia") as SpinBox
	if spin_bench_wheel_dia == null:
		return
	var spin_bench_track := refs.get("spin_bench_track") as SpinBox
	var spin_bench_motor_rpm := refs.get("spin_bench_motor_rpm") as SpinBox
	var spin_bench_bus_v := refs.get("spin_bench_bus_v") as SpinBox
	var spin_bench_mu := refs.get("spin_bench_mu") as SpinBox
	var spin_bench_mass := refs.get("spin_bench_mass") as SpinBox
	var patch := {
		"wheel_diameter_mm": snappedf(spin_bench_wheel_dia.value, 0.1),
		"track_mm": snappedf(spin_bench_track.value, 0.1),
		"motor_no_load_rpm": snappedf(spin_bench_motor_rpm.value, 0.1),
		"source_voltage_v": snappedf(spin_bench_bus_v.value, 0.05),
		"surface_mu": snappedf(spin_bench_mu.value, 0.01),
		"chassis_mass_kg": snappedf(spin_bench_mass.value, 0.005),
	}
	refs["bench_cal_dirty"] = false
	if main == null or not main.has_method("apply_robot_patch"):
		return
	var res: Variant = main.call("apply_robot_patch", patch)
	var toast_cb: Variant = refs.get("show_toast")
	if res is Dictionary and bool((res as Dictionary).get("ok", false)):
		if toast_cb is Callable:
			(toast_cb as Callable).call("Applied E02/E03 bench overrides (wheel=%.1fmm, track=%.1fmm, mu=%.2f)." % [
				float(patch["wheel_diameter_mm"]), float(patch["track_mm"]), float(patch["surface_mu"])
			], false)
	elif res is Dictionary and toast_cb is Callable:
		(toast_cb as Callable).call("Bench override rejected: %s" % str((res as Dictionary).get("error", "invalid")), true)


func on_reset_bench_nominal(refs: Dictionary, call_main: Callable) -> void:
	var last_diag: Dictionary = refs.get("last_diag", {}) as Dictionary
	var rc: Dictionary = last_diag.get("robot_config", {})
	var ch_id := str(rc.get("chassis_id", "square_10in"))
	var m_id := str(rc.get("motor_id", "pololu_4754_70to1"))
	var w_id := str(rc.get("wheel_id", "80mm_rubber"))
	if ch_id == "custom" or not (ch_id in RobotConfig.list_chassis_presets()):
		ch_id = "square_10in"
	if m_id == "custom" or not (m_id in RobotConfig.list_motor_presets()):
		m_id = "pololu_4754_70to1"
	if w_id == "custom" or not (w_id in RobotConfig.list_wheel_presets()):
		w_id = "80mm_rubber"
	refs["bench_cal_dirty"] = false
	refs["last_synced_robot_sig"] = ""
	call_main.call("apply_robot_patch", [{
		"chassis_id": ch_id,
		"motor_id": m_id,
		"wheel_id": w_id,
		"track_mm": 190.0,
		"source_voltage_v": 12.0,
		"k_rpm_per_duty_l": 0.0,
		"k_rpm_per_duty_r": 0.0,
		"deadband_duty_l": 0.0,
		"deadband_duty_r": 0.0,
		"tau_s_l": 0.0,
		"tau_s_r": 0.0,
	}])
	var toast_cb: Variant = refs.get("show_toast")
	if toast_cb is Callable:
		(toast_cb as Callable).call("Restored active preset to nominal catalog specs.", false)


func refresh(diag: Dictionary, _main: Node, refs: Dictionary) -> void:
	var rc: Dictionary = diag.get("robot_config", {})
	var gates: Dictionary = diag.get("gates", {})
	if rc.is_empty():
		return

	var box_pass := bool(gates.get("sizing_box_pass", true))
	var ow := float(gates.get("overall_width_in", 10.0))
	var ol := float(gates.get("overall_length_in", 10.0))
	var oh := float(gates.get("overall_height_in", 8.2))
	var badge_sizing_box := refs.get("badge_sizing_box") as PanelContainer
	var lbl_sizing_box := refs.get("lbl_sizing_box") as Label
	if badge_sizing_box != null and lbl_sizing_box != null:
		HudThemeHelpers.apply_gate_badge_style(badge_sizing_box, lbl_sizing_box, box_pass)
		lbl_sizing_box.text = "10 in Sizing Box: %s\n%.2f x %.2f x %.2f in" % ["PASS" if box_pass else "FAIL", ow, ol, oh]

	var gap_mm := float(gates.get("motor_gap_mm", 0.0))
	var gap_pass := bool(gates.get("motor_gap_pass", false))
	var badge_motor_gap := refs.get("badge_motor_gap") as PanelContainer
	var lbl_motor_gap := refs.get("lbl_motor_gap") as Label
	if badge_motor_gap != null and lbl_motor_gap != null:
		HudThemeHelpers.apply_gate_badge_style(badge_motor_gap, lbl_motor_gap, gap_pass)
		lbl_motor_gap.text = "8 mm Motor Gap: %s\n%.2f mm (req >= 8.00 mm)" % ["PASS" if gap_pass else "FAIL", gap_mm]
	var btn_auto_fix_motor_gap := refs.get("btn_auto_fix_motor_gap") as Button
	if btn_auto_fix_motor_gap != null:
		btn_auto_fix_motor_gap.visible = not gap_pass

	var cur_ch := str(rc.get("chassis_id", ""))
	var cur_mot := str(rc.get("motor_id", ""))
	var cur_wh := str(rc.get("wheel_id", ""))
	var cur_mech := str(rc.get("mechanism_id", ""))
	var cur_trk := float(rc.get("track_mm", 0.0))
	var active_prof := ""
	if cur_mot == "pololu_4754_70to1" and cur_wh == "80mm_rubber":
		if cur_ch == "square_10in" and cur_mech == "fork_and_54mm_gate" and absf(cur_trk - 190.0) < 0.2:
			active_prof = "baseline_190"
		elif cur_ch == "square_10in" and cur_mech == "fork_and_54mm_gate" and absf(cur_trk - 202.0) < 0.2:
			active_prof = "mule_202"
		elif cur_ch == "round_10in" and cur_mech == "compliant_roller_scoop" and absf(cur_trk - 202.0) < 0.2:
			active_prof = "round_scoop_202"
		elif cur_ch == "round_8_5in" and cur_mech == "compliant_roller_scoop" and absf(cur_trk - 202.0) < 0.2:
			active_prof = "compact_round_8_5"
		elif cur_ch == "square_10in" and cur_mech == "beveled_wedge_roller_scoop" and absf(cur_trk - 202.0) < 0.2:
			active_prof = "bare_wedge_202"
		elif cur_ch == "square_10in" and cur_mech == "bore_mandrel_fork" and absf(cur_trk - 202.0) < 0.2:
			active_prof = "bare_mandrel_202"
	var quick_profile_buttons: Dictionary = refs.get("quick_profile_buttons", {}) as Dictionary
	for pid in quick_profile_buttons.keys():
		var pbtn := quick_profile_buttons[pid] as Button
		if pbtn != null:
			var is_act := (str(pid) == active_prof)
			HudThemeHelpers.style_chip_button(pbtn, HudThemeHelpers.COL_CYAN if is_act else HudThemeHelpers.COL_BORDER, is_act)

	var robot_sig := str(diag.get("robot_config_sha256", ""))
	if robot_sig.is_empty():
		robot_sig = JSON.stringify(rc)
	if robot_sig != str(refs.get("last_synced_robot_sig", "")):
		refs["last_synced_robot_sig"] = robot_sig
		HudThemeHelpers.select_option_by_id(refs.get("chassis_opt") as OptionButton, refs.get("chassis_ids", []) as Array, str(rc.get("chassis_id", "square_10in")))
		HudThemeHelpers.set_spin_if_diff(refs.get("chassis_w_spin") as SpinBox, float(rc.get("chassis_width_in", 10.0)))
		HudThemeHelpers.set_spin_if_diff(refs.get("chassis_l_spin") as SpinBox, float(rc.get("chassis_length_in", 10.0)))
		HudThemeHelpers.set_spin_if_diff(refs.get("chassis_mass_spin") as SpinBox, float(rc.get("chassis_mass_kg", 0.32)))

		HudThemeHelpers.select_option_by_id(refs.get("motor_opt") as OptionButton, refs.get("motor_ids", []) as Array, str(rc.get("motor_id", "pololu_4754_70to1")))
		HudThemeHelpers.select_option_by_id(refs.get("wheel_opt") as OptionButton, refs.get("wheel_ids", []) as Array, str(rc.get("wheel_id", "80mm_rubber")))
		HudThemeHelpers.set_spin_if_diff(refs.get("wheel_d_spin") as SpinBox, float(rc.get("wheel_diameter_mm", 80.0)))
		HudThemeHelpers.set_spin_if_diff(refs.get("track_spin") as SpinBox, float(rc.get("track_mm", 190.0)))
		HudThemeHelpers.set_spin_if_diff(refs.get("mu_spin") as SpinBox, float(rc.get("surface_mu", 0.35)))

		HudThemeHelpers.select_option_by_id(refs.get("mech_opt") as OptionButton, refs.get("mech_ids", []) as Array, str(rc.get("mechanism_id", "fork_and_54mm_gate")))
		HudThemeHelpers.select_option_by_id(refs.get("sensor_opt") as OptionButton, refs.get("sensor_ids", []) as Array, str(rc.get("sensor_suite_id", "tof_5ray_plus_cam")))

	var lbl_motor_spec := refs.get("lbl_motor_spec") as Label
	if lbl_motor_spec != null:
		lbl_motor_spec.text = "%s | %.0fV | %.0f RPM | %.1f kg*cm stall | %.0fg | %.0fDx%.0fL mm (%.0fx%.0fmm D-shaft, %d CPR)" % [
			str(rc.get("motor_id", "")),
			float(rc.get("motor_voltage_v", 12.0)),
			float(rc.get("motor_no_load_rpm", 150.0)),
			float(rc.get("motor_stall_kg_cm", 27.0)),
			float(rc.get("motor_mass_g", 205.0)),
			float(rc.get("motor_d_mm", 37.0)),
			float(rc.get("motor_l_mm", 70.0)),
			float(rc.get("motor_shaft_d_mm", 6.0)),
			float(rc.get("motor_shaft_l_mm", 16.0)),
			int(rc.get("motor_output_cpr", 4480)),
		]

	var lbl_mech_spec := refs.get("lbl_mech_spec") as Label
	if lbl_mech_spec != null:
		var mid_s := str(rc.get("mechanism_id", "fork_and_54mm_gate"))
		var shaft_l := float(rc.get("motor_shaft_l_mm", 16.0))
		var shaft_flag := "16mm D-shaft" if shaft_l <= 18.0 else ("%.0fmm long-shaft (>16mm)" % shaft_l)
		var bare_ok := "bare-floor OK" if mid_s in ["beveled_wedge_roller_scoop", "bore_mandrel_fork"] else ("no pickup (race-only)" if mid_s == "none_race_only" else "needs 14mm pit rail")
		lbl_mech_spec.text = "%s | %s | 10x10x3 frame %s | %s" % [
			mid_s,
			bare_ok,
			"PASS" if bool(gates.get("sizing_box_pass", true)) else "FAIL",
			shaft_flag,
		]

	var lbl_parts_envelope := refs.get("lbl_parts_envelope") as RichTextLabel
	if lbl_parts_envelope != null:
		lbl_parts_envelope.text = (
			"Total Mass: %.3f kg | Max Wheel Speed: %.3f m/s (%.1f in/s)\n"
			+ "Max Accel: %.2f m/s^2 | 7.5 in U-Turn Limit: %.3f m/s\n"
			+ "ToF Rays: %d | Camera: %s | Pickup: %s"
		) % [
			float(gates.get("total_mass_kg", 1.33)),
			float(gates.get("max_wheel_speed_m_s", 0.628)),
			float(gates.get("max_wheel_speed_m_s", 0.628)) * RobotConfig.M_TO_IN,
			float(gates.get("max_accel_m_s2", 0.0)),
			float(gates.get("uturn_speed_limit_m_s", 0.0)),
			int(rc.get("tof_ray_count", 5)),
			"YES" if bool(rc.get("has_camera", true)) else "NO",
			"YES" if bool(rc.get("has_pickup", true)) else "NO",
		]

	var spin_bench_wheel_dia := refs.get("spin_bench_wheel_dia") as SpinBox
	var rc_sha_now := str(diag.get("robot_config_sha256", ""))
	if spin_bench_wheel_dia != null and (not bool(refs.get("bench_cal_dirty", false)) or rc_sha_now != str(refs.get("last_bench_rc_sha", ""))):
		refs["last_bench_rc_sha"] = rc_sha_now
		refs["bench_cal_dirty"] = false
		spin_bench_wheel_dia.set_value_no_signal(float(rc.get("wheel_diameter_mm", 80.0)))
		var spin_bench_track := refs.get("spin_bench_track") as SpinBox
		var spin_bench_motor_rpm := refs.get("spin_bench_motor_rpm") as SpinBox
		var spin_bench_bus_v := refs.get("spin_bench_bus_v") as SpinBox
		var spin_bench_mu := refs.get("spin_bench_mu") as SpinBox
		var spin_bench_mass := refs.get("spin_bench_mass") as SpinBox
		if spin_bench_track != null:
			spin_bench_track.set_value_no_signal(float(rc.get("track_mm", 190.0)))
		if spin_bench_motor_rpm != null:
			spin_bench_motor_rpm.set_value_no_signal(float(rc.get("motor_no_load_rpm", 150.0)))
		if spin_bench_bus_v != null:
			spin_bench_bus_v.set_value_no_signal(float(rc.get("source_voltage_v", 12.0)))
		if spin_bench_mu != null:
			spin_bench_mu.set_value_no_signal(float(rc.get("surface_mu", 0.35)))
		if spin_bench_mass != null:
			spin_bench_mass.set_value_no_signal(float(rc.get("chassis_mass_kg", 0.32)))

	var e03_raw: Variant = diag.get("virtual_e03_analysis", {})
	var has_e03 := (e03_raw is Dictionary) and not (e03_raw as Dictionary).is_empty()
	var had_e03 := bool(refs.get("has_virtual_e03_analysis", false))
	refs["has_virtual_e03_analysis"] = has_e03
	var lbl_e02_e03_res := refs.get("lbl_e02_e03_res") as Label
	if has_e03:
		var e03_d := e03_raw as Dictionary
		var m_node := refs.get("main") as Node
		var rev_val := int(m_node.get("_virtual_e03_rev")) if (m_node != null and m_node.get("_virtual_e03_rev") is int) else -1
		var e03_sig := "%d|%d|%s|%s|%s|%s" % [
			rev_val,
			int(e03_d.get("drive_records", 0)),
			str(e03_d.get("summary", "")),
			str(e03_d.get("track_apply_reason", "")),
			str(e03_d.get("track_apply_error", "")),
			str(e03_d.get("has_fault_or_gap", false)),
		]
		if lbl_e02_e03_res != null and e03_sig != str(refs.get("last_e03_sig", "")):
			var applied_track := bool(e03_d.get("applied_suggested_track", false))
			var track_reason := str(e03_d.get("track_apply_reason", "not_requested"))
			var track_err := str(e03_d.get("track_apply_error", ""))
			var req_apply := bool(e03_d.get("apply_requested", track_reason != "not_requested"))
			var track_tag := "[display-only]"
			if applied_track:
				track_tag = "[track applied]"
			elif req_apply:
				track_tag = "[track skipped: %s]" % (
					track_reason if track_err.is_empty() else ("%s (%s)" % [track_reason, track_err])
				)
			var has_fault := bool(e03_d.get("has_fault_or_gap", false))
			lbl_e02_e03_res.text = "E03 Drive Analysis (%d recs): %s %s" % [
				int(e03_d.get("drive_records", 0)),
				str(e03_d.get("summary", "")),
				track_tag,
			]
			var tone_col := HudThemeHelpers.COL_RED_TEXT if has_fault else (
				HudThemeHelpers.COL_AMBER if (req_apply and not applied_track) else HudThemeHelpers.COL_CYAN
			)
			lbl_e02_e03_res.add_theme_color_override("font_color", tone_col)
			refs["last_e03_sig"] = e03_sig
			refs["e02_e03_source"] = "e03"
	else:
		refs["last_e03_sig"] = ""
		if had_e03 and str(refs.get("e02_e03_source", "")) == "e03" and lbl_e02_e03_res != null:
			lbl_e02_e03_res.text = "Virtual E02/E03 Bench: click Run Virtual E02/E03 Lab to inspect synthetic KV & mu."
			lbl_e02_e03_res.add_theme_color_override("font_color", HudThemeHelpers.COL_MUTED)
			refs["e02_e03_source"] = "default"
