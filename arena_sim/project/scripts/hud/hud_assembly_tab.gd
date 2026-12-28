class_name HudAssemblyTab
extends RefCounted

## Assembly & BOM drawer tab builder, blueprint toolbar presenter, and build sheet formatter.

const CALIPER_CHECKLIST_ITEMS: Array[String] = [
	"Caliper-measure received gearmotors (37D x 70L mm body; check 16 mm vs 22 mm D-shaft).",
	"Confirm >= 8.0 mm inboard motor-body gap at chosen wheel track (widen track or recess hubs if FAIL).",
	"Drop-test assembled chassis inside physical 10.0 x 10.0 x 10.0 in sizing box before cutting plate.",
	"Bench-polish 54 mm gate stroke, cam release angle, and fork tine clearance over 14 mm pit rails.",
	"Re-weigh completed robot and measure plywood tire friction mu before physical RL deployment.",
]


func build(parent: Control, refs: Dictionary, call_main: Callable) -> void:
	var page := HudThemeHelpers.make_drawer_page(parent, "assembly", refs)

	var anim_card := HudThemeHelpers.make_section_card(page, "Exploded Assembly View")
	var sl_row := HBoxContainer.new()
	sl_row.add_theme_constant_override("separation", 8)
	anim_card.add_child(sl_row)
	sl_row.add_child(HudThemeHelpers.make_label("Exploded:", HudThemeHelpers.COL_MUTED, 12))

	var exploded_slider := HSlider.new()
	exploded_slider.name = "ExplodedSlider"
	exploded_slider.min_value = 0.0
	exploded_slider.max_value = 1.0
	exploded_slider.step = 0.01
	exploded_slider.value = 0.0
	exploded_slider.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	exploded_slider.focus_mode = Control.FOCUS_NONE
	exploded_slider.value_changed.connect(func(v: float) -> void:
		if not bool(refs.get("syncing_ui", false)):
			refs["exploded_anim_playing"] = false
			call_main.call("set_exploded_factor", [v])
	)
	sl_row.add_child(exploded_slider)
	refs["exploded_slider"] = exploded_slider

	var lbl_exploded_val := HudThemeHelpers.make_label("0%", HudThemeHelpers.COL_CYAN, 12)
	lbl_exploded_val.custom_minimum_size = Vector2(40.0, 0.0)
	sl_row.add_child(lbl_exploded_val)
	refs["lbl_exploded_val"] = lbl_exploded_val

	var btn_row := HFlowContainer.new()
	btn_row.add_theme_constant_override("h_separation", 6)
	btn_row.add_theme_constant_override("v_separation", 4)
	anim_card.add_child(btn_row)

	var btn_exploded_play := HudThemeHelpers.make_chip_button("Play Assembly", "ExplodedPlayBtn", HudThemeHelpers.COL_CYAN, false)
	btn_exploded_play.pressed.connect(func() -> void:
		var ld: Dictionary = refs.get("last_diag", {}) as Dictionary
		var cur := float(ld.get("exploded_factor", 0.0))
		if bool(refs.get("exploded_anim_playing", false)):
			refs["exploded_anim_playing"] = false
		else:
			refs["exploded_anim_dir"] = -1.0 if cur >= 0.5 else 1.0
			refs["exploded_anim_playing"] = true
	)
	btn_row.add_child(btn_exploded_play)
	refs["btn_exploded_play"] = btn_exploded_play

	var rst_asm := HudThemeHelpers.make_chip_button("Snap Assembled (0%)", "ExplodedSnap0Btn", HudThemeHelpers.COL_BORDER, false)
	rst_asm.pressed.connect(func() -> void:
		refs["exploded_anim_playing"] = false
		call_main.call("set_exploded_factor", [0.0])
	)
	btn_row.add_child(rst_asm)

	var exp_asm := HudThemeHelpers.make_chip_button("Full Explode (100%)", "ExplodedSnap1Btn", HudThemeHelpers.COL_BORDER, false)
	exp_asm.pressed.connect(func() -> void:
		refs["exploded_anim_playing"] = false
		call_main.call("set_exploded_factor", [1.0])
	)
	btn_row.add_child(exp_asm)

	var chk_assembly_sizing_box := CheckBox.new()
	chk_assembly_sizing_box.name = "AssemblySizingBoxChk"
	chk_assembly_sizing_box.text = "Show 10.0 in (0.254 m) Sizing Box Cage"
	chk_assembly_sizing_box.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	chk_assembly_sizing_box.custom_minimum_size = Vector2(40.0, 0.0)
	chk_assembly_sizing_box.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	chk_assembly_sizing_box.focus_mode = Control.FOCUS_NONE
	chk_assembly_sizing_box.toggled.connect(func(on: bool) -> void:
		if not bool(refs.get("syncing_ui", false)):
			call_main.call("set_sizing_box_visible", [on])
	)
	anim_card.add_child(chk_assembly_sizing_box)
	refs["chk_assembly_sizing_box"] = chk_assembly_sizing_box

	var bp_card := HudThemeHelpers.make_section_card(page, "Live 2D Parametric CAD Deck Blueprint")
	var bp_view_bar := HFlowContainer.new()
	bp_view_bar.name = "DeckBlueprintViewBar"
	bp_view_bar.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	bp_view_bar.add_theme_constant_override("h_separation", 4)
	bp_view_bar.add_theme_constant_override("v_separation", 4)
	bp_card.add_child(bp_view_bar)

	var bp_bar := HFlowContainer.new()
	bp_bar.name = "DeckBlueprintToolbar"
	bp_bar.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	bp_bar.add_theme_constant_override("h_separation", 4)
	bp_bar.add_theme_constant_override("v_separation", 4)
	bp_card.add_child(bp_bar)

	var deck_blueprint_panel := DeckBlueprintPanel.new()
	refs["deck_blueprint_panel"] = deck_blueprint_panel

	var view_defs: Array[Array] = [
		["top", "Top X-Y", "BlueprintViewTopBtn"],
		["side", "Side X-Z", "BlueprintViewSideBtn"],
		["axle", "Axle Y-Z", "BlueprintViewAxleBtn"],
	]
	var view_btns: Dictionary = {}
	for vdef in view_defs:
		var vid := str(vdef[0])
		var vbtn := HudThemeHelpers.make_chip_button(str(vdef[1]), str(vdef[2]), HudThemeHelpers.COL_CYAN if vid == "top" else HudThemeHelpers.COL_BORDER, vid == "top")
		vbtn.set_meta("chip_compact", true)
		HudThemeHelpers.style_chip_button(vbtn, HudThemeHelpers.COL_CYAN if vid == "top" else HudThemeHelpers.COL_BORDER, vid == "top")
		vbtn.pressed.connect(func() -> void:
			if deck_blueprint_panel != null:
				deck_blueprint_panel.set_view_mode(vid)
				sync_blueprint_toolbar_state(refs)
		)
		bp_view_bar.add_child(vbtn)
		view_btns[vid] = vbtn
	refs["bp_view_btns"] = view_btns

	var btn_bp_measure := HudThemeHelpers.make_chip_button("Measure (mm)", "BlueprintMeasureBtn", HudThemeHelpers.COL_AMBER, false)
	btn_bp_measure.tooltip_text = "Click two holes or points on the 2D blueprint to measure center distance and edge-to-edge ligament in mm"
	btn_bp_measure.pressed.connect(func() -> void:
		if deck_blueprint_panel != null:
			var cur := bool(deck_blueprint_panel.get_blueprint_summary().get("measure_mode", false))
			deck_blueprint_panel.set_blueprint_options({"measure_mode": not cur})
			sync_blueprint_toolbar_state(refs)
	)
	bp_bar.add_child(btn_bp_measure)
	refs["btn_bp_measure"] = btn_bp_measure

	var btn_bp_wheel_sweep := HudThemeHelpers.make_chip_button("Wheel Sweep", "BlueprintWheelSweepBtn", HudThemeHelpers.COL_CYAN, true)
	btn_bp_wheel_sweep.tooltip_text = "Toggle drive wheel footprint & clearance slot sweep envelope overlay"
	btn_bp_wheel_sweep.pressed.connect(func() -> void:
		if deck_blueprint_panel != null:
			var cur := bool(deck_blueprint_panel.get_blueprint_summary().get("show_wheel_sweep", true))
			deck_blueprint_panel.set_blueprint_options({"show_wheel_sweep": not cur})
			sync_blueprint_toolbar_state(refs)
	)
	bp_bar.add_child(btn_bp_wheel_sweep)
	refs["btn_bp_wheel_sweep"] = btn_bp_wheel_sweep

	var btn_bp_motor_bodies := HudThemeHelpers.make_chip_button("Motor Bodies", "BlueprintMotorBodiesBtn", HudThemeHelpers.COL_CYAN, false)
	btn_bp_motor_bodies.tooltip_text = "Toggle physical gearmotor body envelopes & inboard motor-gap caliper"
	btn_bp_motor_bodies.pressed.connect(func() -> void:
		if deck_blueprint_panel != null:
			var cur := bool(deck_blueprint_panel.get_blueprint_summary().get("show_motor_bodies", false))
			deck_blueprint_panel.set_blueprint_options({"show_motor_bodies": not cur})
			sync_blueprint_toolbar_state(refs)
	)
	bp_bar.add_child(btn_bp_motor_bodies)
	refs["btn_bp_motor_bodies"] = btn_bp_motor_bodies

	var btn_bp_sizing_box := HudThemeHelpers.make_chip_button("254mm Box", "BlueprintSizingBoxBtn", HudThemeHelpers.COL_EMERALD, false)
	btn_bp_sizing_box.tooltip_text = "Toggle 254.0 mm (10.0 in) competition sizing-box boundary overlay"
	btn_bp_sizing_box.pressed.connect(func() -> void:
		if deck_blueprint_panel != null:
			var cur := bool(deck_blueprint_panel.get_blueprint_summary().get("show_sizing_box", false))
			deck_blueprint_panel.set_blueprint_options({"show_sizing_box": not cur})
			sync_blueprint_toolbar_state(refs)
	)
	bp_bar.add_child(btn_bp_sizing_box)
	refs["btn_bp_sizing_box"] = btn_bp_sizing_box

	var btn_bp_clear_meas := HudThemeHelpers.make_chip_button("Clear Meas", "BlueprintClearMeasBtn", HudThemeHelpers.COL_BORDER, false)
	btn_bp_clear_meas.disabled = true
	btn_bp_clear_meas.pressed.connect(func() -> void:
		if deck_blueprint_panel != null:
			deck_blueprint_panel.clear_measurement()
			sync_blueprint_toolbar_state(refs)
	)
	bp_bar.add_child(btn_bp_clear_meas)
	refs["btn_bp_clear_meas"] = btn_bp_clear_meas

	deck_blueprint_panel.blueprint_state_changed.connect(func() -> void:
		sync_blueprint_toolbar_state(refs)
	)
	bp_card.add_child(deck_blueprint_panel)

	var lbl_bp_tolerance := HudThemeHelpers.make_label("Tolerances: — (SYNTHETIC / UNMEASURED CAD TEMPLATE)", HudThemeHelpers.COL_MUTED, 10)
	lbl_bp_tolerance.name = "BlueprintToleranceLabel"
	lbl_bp_tolerance.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	lbl_bp_tolerance.custom_minimum_size = Vector2(40.0, 0.0)
	lbl_bp_tolerance.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	bp_card.add_child(lbl_bp_tolerance)
	refs["lbl_bp_tolerance"] = lbl_bp_tolerance

	var bom_card := HudThemeHelpers.make_section_card(page, "Open-Source Parametric BOM & Part Dimensions (Zero Vendor CAD)")
	var lbl_bom_table := HudThemeHelpers.make_rich_label("BomTableLabel", 230.0)
	bom_card.add_child(lbl_bom_table)
	refs["lbl_bom_table"] = lbl_bom_table

	var chk_card := HudThemeHelpers.make_section_card(page, "Pre-Build Caliper & Bench Polishing Checklist")
	var caliper_checks: Array[CheckBox] = []
	for i in range(CALIPER_CHECKLIST_ITEMS.size()):
		var cb := CheckBox.new()
		cb.name = "CaliperCheck_%d" % i
		cb.text = CALIPER_CHECKLIST_ITEMS[i]
		cb.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
		cb.custom_minimum_size = Vector2(40.0, 0.0)
		cb.size_flags_horizontal = Control.SIZE_EXPAND_FILL
		cb.focus_mode = Control.FOCUS_NONE
		cb.add_theme_font_size_override("font_size", 12)
		chk_card.add_child(cb)
		caliper_checks.append(cb)
	refs["caliper_checks"] = caliper_checks

	var asm_exp_row := HFlowContainer.new()
	asm_exp_row.add_theme_constant_override("h_separation", 6)
	asm_exp_row.add_theme_constant_override("v_separation", 4)
	chk_card.add_child(asm_exp_row)

	var exp_zip_btn := HudThemeHelpers.make_chip_button("Download Fab Pack (.zip · 9 files)", "ExportFabPackZipBtn", HudThemeHelpers.COL_EMERALD, true)
	exp_zip_btn.tooltip_text = "Download complete 9-file browser-generated DIY fabrication ZIP (3 watertight STLs, 1:1 Drill SVG, Pico 2 Wiring SVG, R12 DXF, Fit Report JSON, config_sim_export.py, Bench Checklist — synthetic/unmeasured)"
	exp_zip_btn.pressed.connect(func() -> void: _invoke_cb(refs, "on_export_fab_pack_zip"))
	asm_exp_row.add_child(exp_zip_btn)

	var exp_md_btn := HudThemeHelpers.make_chip_button("Export Build Sheet (.md)", "ExportBuildSheetBtn", HudThemeHelpers.COL_CYAN, false)
	exp_md_btn.pressed.connect(func() -> void: _invoke_cb(refs, "on_export_build_sheet"))
	asm_exp_row.add_child(exp_md_btn)

	var exp_pico_btn := HudThemeHelpers.make_chip_button("Export Pico 2 config (.py)", "ExportPico2ConfigBtn", HudThemeHelpers.COL_EMERALD, false)
	exp_pico_btn.tooltip_text = "Export simulation-derived Pico 2 config_sim_export.py mapped 1:1 to firmware/pico2/config.py (unvalidated starting values)"
	exp_pico_btn.pressed.connect(func() -> void: _invoke_cb(refs, "on_export_pico2_config"))
	asm_exp_row.add_child(exp_pico_btn)

	var exp_fw_json_btn := HudThemeHelpers.make_chip_button("Export Firmware JSON", "ExportFirmwareParamsBtn", HudThemeHelpers.COL_CYAN, false)
	exp_fw_json_btn.tooltip_text = "Export arena-sim/firmware-params/1 JSON matching firmware/pico2/config.py constants"
	exp_fw_json_btn.pressed.connect(func() -> void: _invoke_cb(refs, "on_export_firmware_params"))
	asm_exp_row.add_child(exp_fw_json_btn)

	var exp_svg_btn := HudThemeHelpers.make_chip_button("Export Deck Drill SVG (1:1)", "ExportDeckDrillSvgBtn", HudThemeHelpers.COL_EMERALD, false)
	exp_svg_btn.tooltip_text = "Download true-scale 1:1 mm SVG deck drill template with 100.0 mm calibration check bar (synthetic/unmeasured — verify with calipers; use export_compact_deck.py for watertight STL/DXF)"
	exp_svg_btn.pressed.connect(func() -> void: _invoke_cb(refs, "on_export_deck_drill_svg"))
	asm_exp_row.add_child(exp_svg_btn)

	var exp_wire_btn := HudThemeHelpers.make_chip_button("Export Pico 2 Wiring SVG", "ExportPico2WiringSvgBtn", HudThemeHelpers.COL_CYAN, false)
	exp_wire_btn.tooltip_text = "Download provisional Raspberry Pi Pico 2 (RP2350) wiring & GPIO pinout SVG matching firmware/pico2/config.py (5V to 3.3V encoder level-shifting required)"
	exp_wire_btn.pressed.connect(func() -> void: _invoke_cb(refs, "on_export_pico2_wiring_svg"))
	asm_exp_row.add_child(exp_wire_btn)

	var exp_stl_btn := HudThemeHelpers.make_chip_button("Export Deck STL (3D)", "ExportDeckStlBtn", HudThemeHelpers.COL_EMERALD, false)
	exp_stl_btn.tooltip_text = "Download watertight closed 2-manifold binary STL of the active parametric deck directly from the browser (synthetic/unmeasured — verify with calipers before printing)"
	exp_stl_btn.pressed.connect(func() -> void: _invoke_cb(refs, "on_export_deck_stl"))
	asm_exp_row.add_child(exp_stl_btn)

	var exp_riser_stl_btn := HudThemeHelpers.make_chip_button("Export Caster Riser (.stl)", "ExportCasterRiserStlBtn", HudThemeHelpers.COL_EMERALD, false)
	exp_riser_stl_btn.tooltip_text = "Download watertight shaft-down rear ball-caster riser binary STL (exact caster_riser_mm spacer — synthetic/unmeasured)"
	exp_riser_stl_btn.pressed.connect(func() -> void: _invoke_cb(refs, "on_export_caster_riser_stl"))
	asm_exp_row.add_child(exp_riser_stl_btn)

	var exp_scoop_stl_btn := HudThemeHelpers.make_chip_button("Export Scoop Bracket (.stl)", "ExportScoopBracketStlBtn", HudThemeHelpers.COL_EMERALD, false)
	exp_scoop_stl_btn.tooltip_text = "Download watertight 5.0 mm front recessed-intake scoop mount bracket binary STL (synthetic/unmeasured)"
	exp_scoop_stl_btn.pressed.connect(func() -> void: _invoke_cb(refs, "on_export_scoop_bracket_stl"))
	asm_exp_row.add_child(exp_scoop_stl_btn)

	var exp_dxf_btn := HudThemeHelpers.make_chip_button("Export Deck DXF (R12)", "ExportDeckDxfBtn", HudThemeHelpers.COL_CYAN, false)
	exp_dxf_btn.tooltip_text = "Download ASCII R12 2D DXF contour (OUTLINE + HOLES layers, mm) for laser cutting or CNC routing (synthetic/unmeasured)"
	exp_dxf_btn.pressed.connect(func() -> void: _invoke_cb(refs, "on_export_deck_dxf"))
	asm_exp_row.add_child(exp_dxf_btn)

	var imp_cal_open_btn := HudThemeHelpers.make_chip_button("Import Caliper / Bench JSON", "OpenBenchImportBtn", HudThemeHelpers.COL_AMBER, false)
	imp_cal_open_btn.tooltip_text = "Open Save & RL tab with a caliper-bench/1 template (also accepts tools/bench/fit_motor.py motor-calibration/v1)"
	imp_cal_open_btn.pressed.connect(func() -> void:
		var json_edit := refs.get("json_text_edit") as TextEdit
		if json_edit != null and json_edit.text.strip_edges().is_empty():
			json_edit.text = HardwareBridge.sample_caliper_bench_json()
		var req_cb: Variant = refs.get("request_drawer")
		if req_cb is Callable:
			(req_cb as Callable).call("save_rl")
		var toast_cb: Variant = refs.get("show_toast")
		if toast_cb is Callable:
			(toast_cb as Callable).call("Paste caliper-bench/1 or fit_motor.py JSON and click Import Bench JSON.", false)
	)
	asm_exp_row.add_child(imp_cal_open_btn)


func _invoke_cb(refs: Dictionary, key: String) -> void:
	var cb: Variant = refs.get(key)
	if cb is Callable:
		(cb as Callable).call()


func refresh(diag: Dictionary, main: Node, refs: Dictionary) -> void:
	var exp_f := float(diag.get("exploded_factor", 0.0))
	var exploded_slider := refs.get("exploded_slider") as HSlider
	if exploded_slider != null and not is_equal_approx(exploded_slider.value, exp_f):
		exploded_slider.value = exp_f
	var lbl_exploded_val := refs.get("lbl_exploded_val") as Label
	if lbl_exploded_val != null:
		lbl_exploded_val.text = "%d%%" % int(roundf(exp_f * 100.0))
	var btn_exploded_play := refs.get("btn_exploded_play") as Button
	if btn_exploded_play != null:
		var anim_playing := bool(refs.get("exploded_anim_playing", false))
		btn_exploded_play.text = "Pause Anim" if anim_playing else ("Assemble" if exp_f >= 0.5 else "Explode Play")
	var chk_assembly_sizing_box := refs.get("chk_assembly_sizing_box") as CheckBox
	if chk_assembly_sizing_box != null:
		chk_assembly_sizing_box.button_pressed = bool(diag.get("sizing_box_visible", false))

	var rc: Dictionary = diag.get("robot_config", {})
	var gates: Dictionary = diag.get("gates", {})
	var deck_blueprint_panel := refs.get("deck_blueprint_panel") as DeckBlueprintPanel
	var catalog: ArenaCatalog = refs.get("catalog") as ArenaCatalog
	if deck_blueprint_panel != null:
		if main != null and main.has_method("get_robot_config"):
			deck_blueprint_panel.update_from_config(main.call("get_robot_config") as RobotConfig)
		elif not rc.is_empty():
			deck_blueprint_panel.update_from_dict(rc, catalog)
		var div_var := str(diag.get("divider_variant", "cad_1x1"))
		var div_h_mm := 38.1 if div_var == "v3_1x2_on_edge_actual" else (19.05 if div_var == "v3_1x2_flat_actual" else 25.4)
		var rail_h_mm := 14.0 if bool(diag.get("pit_fixture_enabled", true)) else 0.0
		var cur_sum := deck_blueprint_panel.get_blueprint_summary()
		var cur_st: Dictionary = cur_sum.get("stackup_checks", {}) as Dictionary
		if absf(float(cur_st.get("active_divider_height_mm", 25.4)) - div_h_mm) > 0.05 or absf(float(cur_st.get("pit_rail_height_mm", 14.0)) - rail_h_mm) > 0.05:
			deck_blueprint_panel.set_blueprint_options({"divider_height_mm": div_h_mm, "pit_rail_height_mm": rail_h_mm})
		sync_blueprint_toolbar_state(refs)

	var lbl_bom_table := refs.get("lbl_bom_table") as RichTextLabel
	if lbl_bom_table != null and not rc.is_empty():
		var w_mm := float(rc.get("chassis_width_in", 10.0)) * 25.4
		var l_mm := float(rc.get("chassis_length_in", 10.0)) * 25.4
		var deck_mm := float(rc.get("deck_height_mm", 28.6))
		var mech_id := str(rc.get("mechanism_id", "fork_and_54mm_gate"))
		var mech_line := (
			"x1 Lift Mast + Forks + 54 mm Gate | %.0f mm intake | %.2f kg [open_source_parametric]" % [
				float(rc.get("intake_width_mm", 126.0)), float(rc.get("mechanism_mass_kg", 0.26))
			]
		)
		if mech_id == "compliant_roller_scoop":
			mech_line = "x1 Compliant Roller Scoop (14 mm Rail) | %.0f mm intake | %.2f kg [open_source_parametric]" % [
				float(rc.get("intake_width_mm", 152.0)), float(rc.get("mechanism_mass_kg", 0.32))
			]
		elif mech_id == "beveled_wedge_roller_scoop":
			mech_line = "x1 Beveled Wedge Roller Scoop (Bare-Floor) | %.0f mm intake | %.2f kg [open_source_parametric]" % [
				float(rc.get("intake_width_mm", 142.0)), float(rc.get("mechanism_mass_kg", 0.29))
			]
		elif mech_id == "bore_mandrel_fork":
			mech_line = "x1 Bore-Mandrel Fork (Bare-Floor) | %.0f mm intake | %.2f kg [open_source_parametric]" % [
				float(rc.get("intake_width_mm", 118.0)), float(rc.get("mechanism_mass_kg", 0.24))
			]
		elif mech_id == "none_race_only":
			mech_line = "None (Race-Only Configuration) | 0.00 kg [open_source_parametric]"

		lbl_bom_table.text = (
			"• Chassis Plate (%s): %.1f x %.1f mm @ deck %.1f mm | %.2f kg [open_source_parametric]\n"
			+ "• Risers + Electronics + 12V Pack: 100x120x24 mm | %.2f kg [open_source_parametric]\n"
			+ "• Drive Motors x2 (%s): %.0fD x %.0fL mm, %.0fx%.0f mm D-shaft | %.0f g ea [published_spec_not_measured]\n"
			+ "• Hubs x2 + Wheels x2 (%s): Dia %.1f x %.1f mm, track %.1f mm | %.0f g ea [open_source_parametric]\n"
			+ "• Rear Ball Caster + Front Skids: 24 mm ball / 20 mm skids [open_source_parametric]\n"
			+ "• Pickup Assembly: %s\n"
			+ "• Sensor Bar + Cam Mast + Flag Servo (%s): %d ToF + 8-ch Line | %.2f kg [open_source_parametric]\n"
			+ "Rollup: Mass %.3f kg | Motor Gap %.2f mm (%s) | Box %s"
		) % [
			str(rc.get("chassis_id", "square_10in")), w_mm, l_mm, deck_mm, float(rc.get("chassis_mass_kg", 0.32)),
			float(rc.get("electronics_mass_kg", 0.20)),
			str(rc.get("motor_id", "pololu_4754_70to1")),
			float(rc.get("motor_d_mm", 37.0)), float(rc.get("motor_l_mm", 70.0)),
			float(rc.get("motor_shaft_d_mm", 6.0)), float(rc.get("motor_shaft_l_mm", 16.0)),
			float(rc.get("motor_mass_g", 205.0)),
			str(rc.get("wheel_id", "80mm_rubber")),
			float(rc.get("wheel_diameter_mm", 80.0)), float(rc.get("wheel_width_mm", 13.5)),
			float(rc.get("track_mm", 190.0)), float(rc.get("wheel_mass_g", 36.0)),
			mech_line,
			str(rc.get("sensor_suite_id", "tof_5ray_plus_cam")), int(rc.get("tof_ray_count", 5)),
			float(rc.get("sensor_mass_kg", 0.09)),
			float(gates.get("total_mass_kg", 1.33)),
			float(gates.get("motor_gap_mm", 0.0)),
			"PASS" if bool(gates.get("motor_gap_pass", false)) else "FAIL",
			"PASS" if bool(gates.get("sizing_box_pass", false)) else "FAIL",
		]


func sync_blueprint_toolbar_state(refs: Dictionary) -> void:
	var deck_blueprint_panel := refs.get("deck_blueprint_panel") as DeckBlueprintPanel
	if deck_blueprint_panel == null:
		return
	var bp := deck_blueprint_panel.get_blueprint_summary()
	var view_mode := str(bp.get("view_mode", "top"))
	var view_btns: Variant = refs.get("bp_view_btns", {})
	if view_btns is Dictionary:
		for vid in (view_btns as Dictionary).keys():
			var vb := (view_btns as Dictionary)[vid] as Button
			if vb != null:
				var active_v := (str(vid) == view_mode)
				HudThemeHelpers.style_chip_button(vb, HudThemeHelpers.COL_CYAN if active_v else HudThemeHelpers.COL_BORDER, active_v)
	var m_on := bool(bp.get("measure_mode", false))
	var ws_on := bool(bp.get("show_wheel_sweep", true))
	var mb_on := bool(bp.get("show_motor_bodies", false))
	var sb_on := bool(bp.get("show_sizing_box", false))
	var meas: Dictionary = bp.get("measurement", {}) as Dictionary if (bp.get("measurement", null) is Dictionary) else {}
	var tol: Dictionary = bp.get("tolerance_checks", {}) as Dictionary if (bp.get("tolerance_checks", null) is Dictionary) else {}

	var btn_bp_measure := refs.get("btn_bp_measure") as Button
	if btn_bp_measure != null:
		btn_bp_measure.text = "Measure: ON" if m_on else "Measure (mm)"
		HudThemeHelpers.style_chip_button(btn_bp_measure, HudThemeHelpers.COL_AMBER if m_on else HudThemeHelpers.COL_BORDER, m_on)
	var btn_bp_wheel_sweep := refs.get("btn_bp_wheel_sweep") as Button
	if btn_bp_wheel_sweep != null:
		HudThemeHelpers.style_chip_button(btn_bp_wheel_sweep, HudThemeHelpers.COL_CYAN if ws_on else HudThemeHelpers.COL_BORDER, ws_on)
	var btn_bp_motor_bodies := refs.get("btn_bp_motor_bodies") as Button
	if btn_bp_motor_bodies != null:
		HudThemeHelpers.style_chip_button(btn_bp_motor_bodies, HudThemeHelpers.COL_CYAN if mb_on else HudThemeHelpers.COL_BORDER, mb_on)
	var btn_bp_sizing_box := refs.get("btn_bp_sizing_box") as Button
	if btn_bp_sizing_box != null:
		HudThemeHelpers.style_chip_button(btn_bp_sizing_box, HudThemeHelpers.COL_EMERALD if sb_on else HudThemeHelpers.COL_BORDER, sb_on)
	var btn_bp_clear_meas := refs.get("btn_bp_clear_meas") as Button
	if btn_bp_clear_meas != null:
		btn_bp_clear_meas.disabled = not bool(meas.get("has_a", false))
	var lbl_bp_tolerance := refs.get("lbl_bp_tolerance") as Label
	if lbl_bp_tolerance != null:
		var meas_prefix := ""
		if bool(meas.get("active", false)):
			var lig_part := (" · Lig %.1fmm" % float(meas.get("ligament_mm", 0.0))) if bool(meas.get("has_ligament", false)) else ""
			meas_prefix = "Meas %s->%s: %.1fmm%s (dx %.1f, dy %.1f) | " % [
				str(meas.get("label_a", "A")),
				str(meas.get("label_b", "B")),
				float(meas.get("center_dist_mm", 0.0)),
				lig_part,
				absf(float(meas.get("dx_mm", 0.0))),
				absf(float(meas.get("dy_mm", 0.0))),
			]
		var tol_stat := str(tol.get("overall_status", "PASS"))
		lbl_bp_tolerance.text = "%sTol %s: Edge %.1fmm | Hole %.1fmm | Slot %.1fmm | Gap %.1fmm | Box Margin %+.1fmm (synthetic template)" % [
			meas_prefix,
			tol_stat,
			float(tol.get("edge_ligament_mm", 0.0)),
			float(tol.get("hole_ligament_mm", 0.0)),
			float(tol.get("wheel_slot_clearance_mm", 0.0)),
			float(tol.get("motor_gap_mm", 0.0)),
			float(tol.get("sizing_box_margin_mm", 0.0)),
		]
		lbl_bp_tolerance.add_theme_color_override("font_color", HudThemeHelpers.COL_EMERALD if tol_stat == "PASS" else HudThemeHelpers.COL_AMBER)


func build_markdown_build_sheet(refs: Dictionary) -> String:
	var last_diag: Dictionary = refs.get("last_diag", {}) as Dictionary
	var rc: Dictionary = last_diag.get("robot_config", {})
	var gates: Dictionary = last_diag.get("gates", {})
	var box_pass := bool(gates.get("sizing_box_pass", false))
	var gap_pass := bool(gates.get("motor_gap_pass", false))
	var gap_mm := float(gates.get("motor_gap_mm", 0.0))
	var caliper_checks: Array = refs.get("caliper_checks", []) as Array
	var checked_cnt := 0
	var chk_lines: Array[String] = []
	for i in range(caliper_checks.size()):
		var cb := caliper_checks[i] as CheckBox
		var on := cb != null and cb.button_pressed
		if on:
			checked_cnt += 1
		var txt := cb.text if cb != null else CALIPER_CHECKLIST_ITEMS[i]
		chk_lines.append("- [%s] %s" % ["x" if on else " ", txt])
	var lbl_bom_table := refs.get("lbl_bom_table") as RichTextLabel
	var bom_txt := lbl_bom_table.text if lbl_bom_table != null else ""
	var lines: Array[String] = [
		"# Arena Sim Robot Build Sheet & Pre-Build Caliper Checklist",
		"",
		"> %s" % HudThemeHelpers.PROVENANCE_NOTICE,
		"",
		"## Compliance Gates & Selected Configuration",
		"- **Chassis:** `%s` (`%.2f x %.2f x %.2f in`) — 10 in Sizing Box: **%s**" % [
			str(rc.get("chassis_id", "square_10in")),
			float(gates.get("overall_width_in", 10.0)),
			float(gates.get("overall_length_in", 10.0)),
			float(gates.get("overall_height_in", 8.2)),
			"PASS" if box_pass else "FAIL",
		],
		"- **Drivetrain:** `%s` + `%s` (`track %.1f mm`, `mu=%.2f`) — >= 8 mm Motor Gap: **%s** (`%.2f mm`)" % [
			str(rc.get("motor_id", "pololu_4754_70to1")),
			str(rc.get("wheel_id", "80mm_rubber")),
			float(rc.get("track_mm", 190.0)),
			float(rc.get("surface_mu", 0.35)),
			"PASS" if gap_pass else "FAIL",
			gap_mm,
		],
		"- **Pickup & Sensors:** `%s` | `%s`" % [
			str(rc.get("mechanism_id", "fork_and_54mm_gate")),
			str(rc.get("sensor_suite_id", "tof_5ray_plus_cam")),
		],
		"- **Config SHA-256:** `%s`" % str(last_diag.get("robot_config_sha256", "")),
		"",
		"## Open-Source Parametric BOM (Zero Vendor CAD)",
		bom_txt,
		"",
		"## Pre-Build Caliper & Bench Polishing Checklist (%d/%d)" % [checked_cnt, caliper_checks.size()],
		"\n".join(chk_lines),
	]
	return "\n".join(lines) + "\n"
