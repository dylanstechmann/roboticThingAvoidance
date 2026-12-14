class_name HudSoftContactTab
extends RefCounted

## MuJoCo 4.1.0 Soft-Contact Focus Benches drawer tab builder and presenter.

const SOFT_BENCH_DEFS: Array[Dictionary] = [
	{"id": "tire_acquisition_bench", "label": "Tire Acquisition (Forks + 54mm Gate)"},
	{"id": "plush_obstacle_contact_bench", "label": "Plush Obstacle Corridor Contact"},
	{"id": "drivetrain_traction_curb_bench", "label": "Pololu #4754 Drivetrain & Curb"},
	{"id": "flat_floor_tire_acquisition_bench", "label": "Flat-Floor Tire Acquisition (Bare Floor)"},
	{"id": "bore_mandrel_fork_bench", "label": "Bore-Mandrel Radial Shoes (Bare Floor)"},
]

const SOFT_BACKEND_DEFS: Array[Dictionary] = [
	{"id": "analytical_fallback", "label": "Analytical Kelvin-Voigt (Fallback)"},
	{"id": "wasm_worker", "label": "MuJoCo 4.1.0 WASM Worker (Web Lazy)"},
	{"id": "local_sidecar", "label": "Local Python Sidecar (Loopback)"},
]

const SOFT_CMD_DEFS: Array[Dictionary] = [
	{"key": "lift_force_n", "label": "Lift Force (N)", "min": 0.0, "max": 40.0, "step": 0.1, "def": 8.0},
	{"key": "gate_force_n", "label": "Gate Force (N)", "min": 0.0, "max": 40.0, "step": 0.2, "def": 4.0},
	{"key": "gate_stroke_mm", "label": "Gate Stroke (mm)", "min": 0.0, "max": 80.0, "step": 0.5, "def": 54.0},
	{"key": "lateral_offset_mm", "label": "Lateral Offset (mm)", "min": -50.0, "max": 50.0, "step": 0.5, "def": 0.0},
	{"key": "approach_speed_m_s", "label": "Approach Speed (m/s)", "min": 0.0, "max": 2.5, "step": 0.05, "def": 0.30},
	{"key": "surface_mu", "label": "Surface Traction (mu)", "min": 0.05, "max": 1.20, "step": 0.05, "def": 0.35},
	{"key": "curb_height_mm", "label": "Curb Height (mm)", "min": 0.0, "max": 40.0, "step": 0.5, "def": 0.0},
]


func build(parent: Control, refs: Dictionary, _call_main: Callable) -> void:
	var page := HudThemeHelpers.make_drawer_page(parent, "soft_contact", refs)
	var soft_contact_slot := VBoxContainer.new()
	soft_contact_slot.name = "SoftContactBenchSlot"
	soft_contact_slot.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	soft_contact_slot.add_theme_constant_override("separation", 6)
	page.add_child(soft_contact_slot)
	refs["soft_contact_slot"] = soft_contact_slot

	var cfg_card := HudThemeHelpers.make_section_card(soft_contact_slot, "MuJoCo 4.1.0 Soft-Contact Focus Benches")
	cfg_card.add_theme_constant_override("separation", 4)
	var soft_bench_opt := HudThemeHelpers.add_labeled_option(cfg_card, "Focus Bench", "SoftBenchSelectOption")
	for bdef in SOFT_BENCH_DEFS:
		soft_bench_opt.add_item(str(bdef["label"]))
	soft_bench_opt.item_selected.connect(func(idx: int) -> void:
		_on_soft_bench_selected(idx, refs)
	)
	refs["soft_bench_opt"] = soft_bench_opt

	var soft_backend_opt := HudThemeHelpers.add_labeled_option(cfg_card, "Solver Backend", "SoftBenchBackendOption")
	for bkdef in SOFT_BACKEND_DEFS:
		soft_backend_opt.add_item(str(bkdef["label"]))
	soft_backend_opt.item_selected.connect(func(idx: int) -> void:
		_on_soft_backend_selected(idx, refs)
	)
	refs["soft_backend_opt"] = soft_backend_opt

	var url_row := HBoxContainer.new()
	url_row.add_theme_constant_override("separation", 6)
	cfg_card.add_child(url_row)
	var url_lbl := HudThemeHelpers.make_label("Sidecar:", HudThemeHelpers.COL_MUTED, 12)
	url_lbl.custom_minimum_size = Vector2(62.0, 0.0)
	url_row.add_child(url_lbl)
	var soft_sidecar_edit := LineEdit.new()
	soft_sidecar_edit.name = "SoftBenchSidecarEdit"
	soft_sidecar_edit.text = SoftContactSolverAdapter.DEFAULT_SIDECAR_URL
	soft_sidecar_edit.placeholder_text = "http://127.0.0.1:8765"
	soft_sidecar_edit.custom_minimum_size = Vector2(60.0, 24.0)
	soft_sidecar_edit.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	soft_sidecar_edit.add_theme_font_size_override("font_size", 11)
	url_row.add_child(soft_sidecar_edit)
	refs["soft_sidecar_edit"] = soft_sidecar_edit

	var soft_sidecar_btn := HudThemeHelpers.make_chip_button("Set URL", "SoftBenchSidecarBtn", HudThemeHelpers.COL_CYAN, false)
	soft_sidecar_btn.pressed.connect(func() -> void:
		_on_soft_sidecar_apply_pressed(refs)
	)
	url_row.add_child(soft_sidecar_btn)
	refs["soft_sidecar_btn"] = soft_sidecar_btn

	# Pinned above hazard banner and parameter sliders so Step/Overload/Reset stay visible above the fold at 1280x720
	var act_row := HFlowContainer.new()
	act_row.name = "SoftBenchActionBar"
	act_row.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	act_row.add_theme_constant_override("h_separation", 6)
	act_row.add_theme_constant_override("v_separation", 4)
	cfg_card.add_child(act_row)

	var soft_step_btn := HudThemeHelpers.make_chip_button("Step (200)", "SoftBenchStepBtn", HudThemeHelpers.COL_EMERALD, false)
	soft_step_btn.pressed.connect(func() -> void: _on_soft_step_pressed(refs))
	act_row.add_child(soft_step_btn)
	refs["soft_step_btn"] = soft_step_btn

	var soft_nominal_btn := HudThemeHelpers.make_chip_button("Nominal Test", "SoftBenchNominalBtn", HudThemeHelpers.COL_CYAN, false)
	soft_nominal_btn.pressed.connect(func() -> void: _on_soft_nominal_pressed(refs))
	act_row.add_child(soft_nominal_btn)
	refs["soft_nominal_btn"] = soft_nominal_btn

	var soft_overload_btn := HudThemeHelpers.make_chip_button("Overload Test", "SoftBenchOverloadBtn", HudThemeHelpers.COL_RED, false)
	soft_overload_btn.pressed.connect(func() -> void: _on_soft_overload_pressed(refs))
	act_row.add_child(soft_overload_btn)
	refs["soft_overload_btn"] = soft_overload_btn

	var soft_reset_btn := HudThemeHelpers.make_chip_button("Reset", "SoftBenchResetBtn", HudThemeHelpers.COL_BORDER, false)
	soft_reset_btn.pressed.connect(func() -> void: _on_soft_reset_pressed(refs))
	act_row.add_child(soft_reset_btn)
	refs["soft_reset_btn"] = soft_reset_btn

	var soft_hazard_banner := PanelContainer.new()
	soft_hazard_banner.name = "SoftBenchHazardBanner"
	soft_hazard_banner.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	soft_hazard_banner.visible = false
	soft_hazard_banner.add_theme_stylebox_override(
		"panel",
		HudThemeHelpers.make_panel_style(Color(0.32, 0.05, 0.06, 0.96), HudThemeHelpers.COL_RED, 6, 2, 8, 6)
	)
	soft_contact_slot.add_child(soft_hazard_banner)
	refs["soft_hazard_banner"] = soft_hazard_banner

	var soft_hazard_lbl := HudThemeHelpers.make_label("HAZARD DETECTED", Color(1.0, 0.85, 0.85), 12)
	soft_hazard_lbl.name = "SoftBenchHazardLabel"
	soft_hazard_lbl.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	soft_hazard_lbl.custom_minimum_size = Vector2(40.0, 0.0)
	soft_hazard_lbl.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	soft_hazard_banner.add_child(soft_hazard_lbl)
	refs["soft_hazard_lbl"] = soft_hazard_lbl

	var viz_card := HudThemeHelpers.make_section_card(soft_contact_slot, "Live Soft-Contact Physics Cross-Section")
	var soft_contact_viz := SoftContactVisualizerPanel.new()
	viz_card.add_child(soft_contact_viz)
	refs["soft_contact_viz"] = soft_contact_viz

	var cmd_card := HudThemeHelpers.make_section_card(soft_contact_slot, "Unclamped Commands & Sweep Controls")
	cmd_card.add_theme_constant_override("separation", 4)
	var soft_cmd_sliders: Dictionary = {}
	var soft_cmd_spins: Dictionary = {}
	for pdef in SOFT_CMD_DEFS:
		var key := str(pdef["key"])
		var row := HBoxContainer.new()
		row.add_theme_constant_override("separation", 6)
		cmd_card.add_child(row)

		var plbl := HudThemeHelpers.make_label(str(pdef["label"]), HudThemeHelpers.COL_MUTED, 11)
		plbl.custom_minimum_size = Vector2(126.0, 0.0)
		row.add_child(plbl)

		var sl := HSlider.new()
		sl.name = "SoftBenchSlider_%s" % key
		sl.min_value = float(pdef["min"])
		sl.max_value = float(pdef["max"])
		sl.step = float(pdef["step"])
		sl.value = float(pdef["def"])
		sl.size_flags_horizontal = Control.SIZE_EXPAND_FILL
		row.add_child(sl)

		var sb := HudThemeHelpers.make_spinbox(float(pdef["min"]), float(pdef["max"]), float(pdef["step"]), float(pdef["def"]), "SoftBenchSpin_%s" % key)
		sb.allow_greater = true
		if key == "lateral_offset_mm":
			sb.allow_lesser = true
		sb.custom_minimum_size = Vector2(72.0, 22.0)
		row.add_child(sb)

		sl.value_changed.connect(func(v: float) -> void:
			if bool(refs.get("syncing_ui", false)):
				return
			sb.set_value_no_signal(v)
		)
		sb.value_changed.connect(func(v: float) -> void:
			if bool(refs.get("syncing_ui", false)):
				return
			sl.set_value_no_signal(clampf(v, sl.min_value, sl.max_value))
		)

		soft_cmd_sliders[key] = sl
		soft_cmd_spins[key] = sb
	refs["soft_cmd_sliders"] = soft_cmd_sliders
	refs["soft_cmd_spins"] = soft_cmd_spins

	var soft_chk_max_torque := CheckBox.new()
	soft_chk_max_torque.name = "SoftBenchMaxTorqueCheck"
	soft_chk_max_torque.text = "Max Motor Torque Mode (Low-Traction Wheel Slip Test)"
	soft_chk_max_torque.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	soft_chk_max_torque.custom_minimum_size = Vector2(40.0, 0.0)
	soft_chk_max_torque.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	soft_chk_max_torque.focus_mode = Control.FOCUS_NONE
	soft_chk_max_torque.add_theme_font_size_override("font_size", 11)
	cmd_card.add_child(soft_chk_max_torque)
	refs["soft_chk_max_torque"] = soft_chk_max_torque

	var out_card := HudThemeHelpers.make_section_card(soft_contact_slot, "Live Soft-Contact Readouts & RobotConfig Projection")
	var soft_readout_lbl := HudThemeHelpers.make_rich_label("SoftBenchReadoutLabel", 114.0)
	out_card.add_child(soft_readout_lbl)
	refs["soft_readout_lbl"] = soft_readout_lbl

	var sb_exp_btn := HudThemeHelpers.make_chip_button("Export Bench JSON", "SoftBenchExportJsonBtn", HudThemeHelpers.COL_CYAN, false)
	sb_exp_btn.tooltip_text = "Download the active MuJoCo 4.1.0 soft-contact bench snapshot as JSON"
	sb_exp_btn.pressed.connect(func() -> void:
		var cb: Variant = refs.get("on_export_soft_contact_json")
		if cb is Callable:
			(cb as Callable).call()
	)
	out_card.add_child(sb_exp_btn)

	var soft_contact_placeholder_lbl := HudThemeHelpers.make_rich_label("SoftContactSlotStatusLabel", 140.0)
	out_card.add_child(soft_contact_placeholder_lbl)
	refs["soft_contact_placeholder_lbl"] = soft_contact_placeholder_lbl


func set_soft_contact_slot_content(custom_panel: Control, refs: Dictionary) -> void:
	var soft_contact_slot := refs.get("soft_contact_slot") as VBoxContainer
	if soft_contact_slot == null:
		return
	for ch in soft_contact_slot.get_children():
		soft_contact_slot.remove_child(ch)
		ch.free()
	refs["soft_contact_placeholder_lbl"] = null
	refs["soft_bench_opt"] = null
	refs["soft_backend_opt"] = null
	refs["soft_sidecar_edit"] = null
	refs["soft_sidecar_btn"] = null
	var sliders: Dictionary = refs.get("soft_cmd_sliders", {}) as Dictionary
	sliders.clear()
	var spins: Dictionary = refs.get("soft_cmd_spins", {}) as Dictionary
	spins.clear()
	refs["soft_chk_max_torque"] = null
	refs["soft_step_btn"] = null
	refs["soft_nominal_btn"] = null
	refs["soft_overload_btn"] = null
	refs["soft_reset_btn"] = null
	refs["soft_hazard_banner"] = null
	refs["soft_hazard_lbl"] = null
	refs["soft_contact_viz"] = null
	refs["soft_readout_lbl"] = null
	refs["last_synced_soft_bench_id"] = ""
	refs["last_synced_soft_mu_sig"] = ""
	if custom_panel != null:
		soft_contact_slot.add_child(custom_panel)


func refresh(diag: Dictionary, _main: Node, refs: Dictionary) -> void:
	var sc: Dictionary = diag.get("soft_contact_state", {})
	var mp: Dictionary = sc.get("robot_params", diag.get("mujoco_params", {}))
	var bench_id := str(sc.get("bench_id", "tire_acquisition_bench"))
	var backend := str(sc.get("backend", "analytical_fallback"))
	var pref_backend := str(sc.get("preferred_backend", backend))

	var soft_bench_opt := refs.get("soft_bench_opt") as OptionButton
	if soft_bench_opt != null:
		for i in range(SOFT_BENCH_DEFS.size()):
			if str(SOFT_BENCH_DEFS[i]["id"]) == bench_id:
				if soft_bench_opt.selected != i:
					soft_bench_opt.select(i)
				break

	var soft_backend_opt := refs.get("soft_backend_opt") as OptionButton
	if soft_backend_opt != null:
		for i in range(SOFT_BACKEND_DEFS.size()):
			if str(SOFT_BACKEND_DEFS[i]["id"]) == pref_backend:
				if soft_backend_opt.selected != i:
					soft_backend_opt.select(i)
				break

	var soft_sidecar_edit := refs.get("soft_sidecar_edit") as LineEdit
	if soft_sidecar_edit != null and not soft_sidecar_edit.has_focus():
		var surl := str(sc.get("sidecar_url", SoftContactSolverAdapter.DEFAULT_SIDECAR_URL))
		if soft_sidecar_edit.text != surl:
			soft_sidecar_edit.text = surl

	var mu_sig := "%s|%.4f" % [str(diag.get("robot_config_sha256", "")), float(mp.get("surface_mu", 0.35))] if mp.has("surface_mu") else ""
	var cmd_init: Dictionary = sc.get("current_cmd", {})
	if bench_id != str(refs.get("last_synced_soft_bench_id", "")):
		refs["last_synced_soft_bench_id"] = bench_id
		refs["last_synced_soft_mu_sig"] = mu_sig
		_apply_soft_cmd_to_controls(cmd_init, refs)
	elif not mu_sig.is_empty() and mu_sig != str(refs.get("last_synced_soft_mu_sig", "")):
		refs["last_synced_soft_mu_sig"] = mu_sig
		if cmd_init.has("surface_mu"):
			_apply_soft_cmd_to_controls({"surface_mu": float(cmd_init["surface_mu"])}, refs)

	var hazards: Array = sc.get("active_hazards", [])
	var soft_hazard_banner := refs.get("soft_hazard_banner") as PanelContainer
	var soft_hazard_lbl := refs.get("soft_hazard_lbl") as Label
	if soft_hazard_banner != null and soft_hazard_lbl != null:
		soft_hazard_banner.visible = not hazards.is_empty()
		if not hazards.is_empty():
			var haz_names: PackedStringArray = []
			for h in hazards:
				haz_names.append(str(h))
			soft_hazard_lbl.text = "HAZARD FIRED: %s (peak=%.2f N, comp=%.2f mm, disp=%.2f mm)" % [
				", ".join(haz_names),
				float(sc.get("peak_force_n", 0.0)),
				float(sc.get("compression_mm", 0.0)),
				float(sc.get("displacement_mm", 0.0)),
			]

	var soft_contact_viz := refs.get("soft_contact_viz") as SoftContactVisualizerPanel
	if soft_contact_viz != null:
		soft_contact_viz.update_soft_state(sc)

	var soft_readout_lbl := refs.get("soft_readout_lbl") as RichTextLabel
	if soft_readout_lbl != null:
		var delta_line := ""
		var delta_nom: Dictionary = sc.get("delta_vs_nominal", {}) as Dictionary
		var nom_ref: Dictionary = sc.get("nominal_reference", {}) as Dictionary
		if bool(delta_nom.get("has_delta", false)):
			delta_line = "\nDelta vs MuJoCo Nominal: Peak %+.2f N | Comp %+.2f mm | Disp %+.2f mm | Slip %+.3f | Tip %+.2f deg" % [
				float(delta_nom.get("peak_force_n", 0.0)),
				float(delta_nom.get("compression_mm", 0.0)),
				float(delta_nom.get("displacement_mm", 0.0)),
				float(delta_nom.get("slip_ratio", 0.0)),
				float(delta_nom.get("tip_deg", 0.0)),
			]
		elif not nom_ref.is_empty():
			delta_line = "\nMuJoCo 4.1.0 Nominal Ref: Peak %.2f N | Comp %.2f mm | Disp %.2f mm | Slip %.3f" % [
				float(nom_ref.get("peak_force_n", 0.0)),
				float(nom_ref.get("compression_mm", 0.0)),
				float(nom_ref.get("displacement_mm", 0.0)),
				float(nom_ref.get("slip_ratio", 0.0)),
			]
		soft_readout_lbl.text = (
			"Bench: %s | t=%.3fs (steps=%d, contacts=%d, all_finite=%s)\n"
			+ "Contact Force: %.2f N | Peak Force: %.2f N | Compression: %.2f mm\n"
			+ "Displacement: %.2f mm | Yaw Kick: %.2f deg | Slip Ratio: %.3f | Tip: %.2f deg%s\n"
			+ "Status: %s"
		) % [
			bench_id,
			float(sc.get("sim_time_s", 0.0)),
			int(sc.get("step_count", 0)),
			int(sc.get("active_contacts", 0)),
			"true" if bool(sc.get("all_finite", true)) else "FALSE",
			float(sc.get("contact_force_n", 0.0)),
			float(sc.get("peak_force_n", 0.0)),
			float(sc.get("compression_mm", 0.0)),
			float(sc.get("displacement_mm", 0.0)),
			float(sc.get("yaw_kick_deg", 0.0)),
			float(sc.get("slip_ratio", 0.0)),
			float(sc.get("tip_deg", 0.0)),
			delta_line,
			str(sc.get("status_message", "Ready")),
		]

	var soft_contact_placeholder_lbl := refs.get("soft_contact_placeholder_lbl") as RichTextLabel
	if soft_contact_placeholder_lbl != null:
		var xml_sha := str(sc.get("xml_sha256", ""))
		var sha_short := xml_sha.substr(0, 12) if xml_sha.length() > 12 else xml_sha
		soft_contact_placeholder_lbl.text = (
			"Backend: %s | MuJoCo: %s | Worker Started: %s | SHA: %s\n"
			+ "Active RobotConfig Projection (to_mujoco_params):\n"
			+ "• Chassis: %s (%.3f x %.3f m) | Mass: %.3f kg\n"
			+ "• Motor: %s (Stall: %.2f N*m, No-Load: %.2f rad/s)\n"
			+ "• Wheel: %s (R=%.3f m, Track=%.3f m, mu=%.2f)\n"
			+ "• Mechanism: %s (Pickup=%s, Gate=%.3f m)\n"
			+ "Simulation only — verify on calibrated bench hardware before qualification."
		) % [
			backend,
			str(sc.get("mujoco_version", "4.1.0")),
			"true" if bool(sc.get("worker_started", false)) else "false (lazy)",
			sha_short,
			str(mp.get("chassis_id", "")),
			float(mp.get("chassis_length_m", 0.254)),
			float(mp.get("chassis_width_m", 0.254)),
			float(mp.get("total_mass_kg", 1.33)),
			str(mp.get("motor_id", "")),
			float(mp.get("motor_stall_torque_nm", 2.65)),
			float(mp.get("motor_no_load_omega_rad_s", 15.7)),
			str(mp.get("wheel_id", "")),
			float(mp.get("wheel_radius_m", 0.04)),
			float(mp.get("track_m", 0.19)),
			float(mp.get("surface_mu", 0.35)),
			str(mp.get("mechanism_id", "")),
			"YES" if bool(mp.get("has_pickup", true)) else "NO",
			float(mp.get("gate_travel_m", 0.054)),
		]


func _collect_soft_cmd_from_controls(refs: Dictionary) -> Dictionary:
	var cmd := {}
	var soft_cmd_spins: Dictionary = refs.get("soft_cmd_spins", {}) as Dictionary
	for key in soft_cmd_spins.keys():
		var sb := soft_cmd_spins[key] as SpinBox
		if sb != null:
			sb.apply()
			cmd[str(key)] = sb.value
	var soft_chk_max_torque := refs.get("soft_chk_max_torque") as CheckBox
	if soft_chk_max_torque != null:
		cmd["max_torque_mode"] = soft_chk_max_torque.button_pressed
	return cmd


func _apply_soft_cmd_to_controls(cmd: Dictionary, refs: Dictionary) -> void:
	var prev := bool(refs.get("syncing_ui", false))
	refs["syncing_ui"] = true
	var soft_cmd_spins: Dictionary = refs.get("soft_cmd_spins", {}) as Dictionary
	var soft_cmd_sliders: Dictionary = refs.get("soft_cmd_sliders", {}) as Dictionary
	for key in soft_cmd_spins.keys():
		if not cmd.has(key):
			continue
		var v := float(cmd[key])
		var sb := soft_cmd_spins[key] as SpinBox
		var sl := soft_cmd_sliders.get(key, null) as HSlider
		if sb != null:
			sb.set_value_no_signal(v)
		if sl != null:
			sl.set_value_no_signal(clampf(v, sl.min_value, sl.max_value))
	var soft_chk_max_torque := refs.get("soft_chk_max_torque") as CheckBox
	if soft_chk_max_torque != null and cmd.has("max_torque_mode"):
		soft_chk_max_torque.set_pressed_no_signal(bool(cmd["max_torque_mode"]))
	refs["syncing_ui"] = prev


func _on_soft_bench_selected(idx: int, refs: Dictionary) -> void:
	if bool(refs.get("syncing_ui", false)) or idx < 0 or idx >= SOFT_BENCH_DEFS.size():
		return
	var bid := str(SOFT_BENCH_DEFS[idx]["id"])
	refs["last_synced_soft_bench_id"] = ""
	refs["last_synced_soft_mu_sig"] = ""
	var main := refs.get("main") as Node
	if main != null and main.has_method("open_soft_contact_bench"):
		main.call("open_soft_contact_bench", bid)


func _on_soft_backend_selected(idx: int, refs: Dictionary) -> void:
	if bool(refs.get("syncing_ui", false)) or idx < 0 or idx >= SOFT_BACKEND_DEFS.size():
		return
	var mode := str(SOFT_BACKEND_DEFS[idx]["id"])
	var main := refs.get("main") as Node
	if main != null and main.has_method("set_soft_contact_backend"):
		main.call("set_soft_contact_backend", mode)


func _on_soft_sidecar_apply_pressed(refs: Dictionary) -> void:
	var soft_sidecar_edit := refs.get("soft_sidecar_edit") as LineEdit
	var main := refs.get("main") as Node
	if soft_sidecar_edit == null or main == null or not main.has_method("set_soft_contact_sidecar_url"):
		return
	var res: Dictionary = main.call("set_soft_contact_sidecar_url", soft_sidecar_edit.text)
	var toast_cb: Variant = refs.get("show_toast")
	if toast_cb is Callable:
		if bool(res.get("ok", false)):
			(toast_cb as Callable).call("Loopback sidecar URL updated.", false)
		else:
			(toast_cb as Callable).call("Rejected non-loopback sidecar URL (%s)." % str(res.get("error", "invalid")), true)


func _on_soft_step_pressed(refs: Dictionary) -> void:
	var main := refs.get("main") as Node
	if main == null or not main.has_method("step_soft_contact_bench"):
		return
	var cmd := _collect_soft_cmd_from_controls(refs)
	main.call("step_soft_contact_bench", cmd, 200)


func _on_soft_nominal_pressed(refs: Dictionary) -> void:
	var main := refs.get("main") as Node
	if main == null:
		return
	var cur_bench := "tire_acquisition_bench"
	var soft_bench_opt := refs.get("soft_bench_opt") as OptionButton
	if soft_bench_opt != null and soft_bench_opt.selected >= 0 and soft_bench_opt.selected < SOFT_BENCH_DEFS.size():
		cur_bench = str(SOFT_BENCH_DEFS[soft_bench_opt.selected]["id"])
	var cmd := {}
	match cur_bench:
		"tire_acquisition_bench":
			cmd = {"lift_force_n": 8.0, "gate_force_n": 4.0, "gate_stroke_mm": 54.0, "lateral_offset_mm": 0.0}
		"plush_obstacle_contact_bench":
			cmd = {"approach_speed_m_s": 0.25, "lateral_offset_mm": 15.0}
		"drivetrain_traction_curb_bench":
			cmd = {"approach_speed_m_s": 0.30, "surface_mu": 0.35, "curb_height_mm": 0.0, "max_torque_mode": false}
		"flat_floor_tire_acquisition_bench":
			cmd = {"lift_force_n": 10.0, "gate_force_n": 6.0, "gate_stroke_mm": 54.0, "lateral_offset_mm": 0.0}
		"bore_mandrel_fork_bench":
			cmd = {"lift_force_n": 10.0, "gate_force_n": 6.0, "gate_stroke_mm": 54.0, "lateral_offset_mm": 0.0}
	_apply_soft_cmd_to_controls(cmd, refs)
	if main.has_method("step_soft_contact_bench"):
		main.call("step_soft_contact_bench", cmd, 200, true)


func _on_soft_overload_pressed(refs: Dictionary) -> void:
	var main := refs.get("main") as Node
	if main == null:
		return
	var cur_bench := "tire_acquisition_bench"
	var soft_bench_opt := refs.get("soft_bench_opt") as OptionButton
	if soft_bench_opt != null and soft_bench_opt.selected >= 0 and soft_bench_opt.selected < SOFT_BENCH_DEFS.size():
		cur_bench = str(SOFT_BENCH_DEFS[soft_bench_opt.selected]["id"])
	var cmd := {}
	var substeps := 450
	match cur_bench:
		"tire_acquisition_bench":
			cmd = {"lift_force_n": 8.0, "gate_force_n": 28.0, "gate_stroke_mm": 54.0, "lateral_offset_mm": 0.0}
		"plush_obstacle_contact_bench":
			cmd = {"approach_speed_m_s": 1.0, "lateral_offset_mm": 45.0}
			substeps = 350
		"drivetrain_traction_curb_bench":
			cmd = {"approach_speed_m_s": 0.95, "surface_mu": 0.25, "curb_height_mm": 25.4, "max_torque_mode": true}
		"flat_floor_tire_acquisition_bench":
			cmd = {"lift_force_n": 6.0, "gate_force_n": 24.0, "gate_stroke_mm": 54.0, "lateral_offset_mm": 12.0}
			substeps = 350
		"bore_mandrel_fork_bench":
			cmd = {"lift_force_n": 10.0, "gate_force_n": 30.0, "gate_stroke_mm": 54.0, "lateral_offset_mm": 0.0}
			substeps = 450
	_apply_soft_cmd_to_controls(cmd, refs)
	if main.has_method("step_soft_contact_bench"):
		main.call("step_soft_contact_bench", cmd, substeps, true)


func _on_soft_reset_pressed(refs: Dictionary) -> void:
	var main := refs.get("main") as Node
	if main == null or not main.has_method("reset_soft_contact_bench"):
		return
	refs["last_synced_soft_bench_id"] = ""
	refs["last_synced_soft_mu_sig"] = ""
	main.call("reset_soft_contact_bench")
