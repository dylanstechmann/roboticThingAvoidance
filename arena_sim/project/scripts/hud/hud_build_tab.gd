class_name HudBuildTab
extends RefCounted

## Edit Arena (Build Mode) drawer tab builder and diagnostics presenter.

const BUILD_PALETTE: Array[Dictionary] = [
	{"kind": "plush_single", "label": "Single Plush"},
	{"kind": "plush_guide", "label": "4-Pack Box"},
	{"kind": "plush_small", "label": "Small Toy"},
	{"kind": "human_disc", "label": "Human Disc"},
	{"kind": "tag_post", "label": "AprilTag Post"},
	{"kind": "flag_post", "label": "Flag Post"},
	{"kind": "pit_rail", "label": "Pit Rail"},
]


func build(parent: Control, refs: Dictionary, call_main: Callable) -> void:
	var page := HudThemeHelpers.make_drawer_page(parent, "build", refs)

	var mode_card := HudThemeHelpers.make_section_card(page, "Arena Editor (Build Mode · Key B)")
	var chk_build_active := CheckButton.new()
	chk_build_active.name = "BuildModeToggle"
	chk_build_active.text = "Build Mode Active (Click / Drag 3D Arena)"
	chk_build_active.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	chk_build_active.custom_minimum_size = Vector2(40.0, 0.0)
	chk_build_active.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	chk_build_active.focus_mode = Control.FOCUS_NONE
	chk_build_active.toggled.connect(func(on: bool) -> void:
		if not bool(refs.get("syncing_ui", false)):
			call_main.call("set_build_mode", [on])
	)
	mode_card.add_child(chk_build_active)
	refs["chk_build_active"] = chk_build_active

	var pal := HFlowContainer.new()
	pal.add_theme_constant_override("h_separation", 4)
	pal.add_theme_constant_override("v_separation", 4)
	mode_card.add_child(pal)
	var build_kind_buttons: Dictionary = {}
	for bdef in BUILD_PALETTE:
		var kind := str(bdef["kind"])
		var bbtn := HudThemeHelpers.make_chip_button(str(bdef["label"]), "BuildKindBtn_%s" % kind, HudThemeHelpers.COL_BORDER, false)
		bbtn.pressed.connect(func() -> void: call_main.call("set_build_kind", [kind]))
		pal.add_child(bbtn)
		build_kind_buttons[kind] = bbtn
	refs["build_kind_buttons"] = build_kind_buttons

	var snap_row := HBoxContainer.new()
	snap_row.add_theme_constant_override("separation", 6)
	mode_card.add_child(snap_row)
	var chk_build_snap := CheckBox.new()
	chk_build_snap.name = "BuildRotateSnapChk"
	chk_build_snap.text = "Snap 15°"
	chk_build_snap.tooltip_text = "Snap obstacle rotation to 15 degree increments"
	chk_build_snap.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	chk_build_snap.focus_mode = Control.FOCUS_NONE
	chk_build_snap.toggled.connect(func(on: bool) -> void:
		var bm := refs.get("build_mode") as BuildModeController
		if not bool(refs.get("syncing_ui", false)) and bm != null:
			bm.set_rotation_snap(on, 15.0)
	)
	snap_row.add_child(chk_build_snap)
	refs["chk_build_snap"] = chk_build_snap

	var btn_build_undo := HudThemeHelpers.make_chip_button("Undo", "BuildUndoBtn", HudThemeHelpers.COL_CYAN, false)
	btn_build_undo.tooltip_text = "Undo last Build Mode edit (Ctrl+Z)"
	btn_build_undo.disabled = true
	btn_build_undo.pressed.connect(func() -> void: call_main.call("undo_build_edit", []))
	snap_row.add_child(btn_build_undo)
	refs["btn_build_undo"] = btn_build_undo

	var btn_build_redo := HudThemeHelpers.make_chip_button("Redo", "BuildRedoBtn", HudThemeHelpers.COL_EMERALD, false)
	btn_build_redo.tooltip_text = "Redo undone Build Mode edit (Ctrl+Y / Ctrl+Shift+Z)"
	btn_build_redo.disabled = true
	btn_build_redo.pressed.connect(func() -> void: call_main.call("redo_build_edit", []))
	snap_row.add_child(btn_build_redo)
	refs["btn_build_redo"] = btn_build_redo

	var place_row := HBoxContainer.new()
	place_row.add_theme_constant_override("separation", 6)
	mode_card.add_child(place_row)
	place_row.add_child(HudThemeHelpers.make_label("X/Y (in):", HudThemeHelpers.COL_MUTED, 11))
	var build_pos_x_spin := HudThemeHelpers.make_spinbox(1.0, 95.0, 0.5, 62.0, "BuildPosXSpin")
	var build_pos_y_spin := HudThemeHelpers.make_spinbox(1.0, 47.0, 0.5, 16.5, "BuildPosYSpin")
	place_row.add_child(build_pos_x_spin)
	place_row.add_child(build_pos_y_spin)
	refs["build_pos_x_spin"] = build_pos_x_spin
	refs["build_pos_y_spin"] = build_pos_y_spin

	var place_btn := HudThemeHelpers.make_chip_button("Place", "BuildPlaceBtn", HudThemeHelpers.COL_EMERALD, false)
	place_btn.pressed.connect(func() -> void:
		build_pos_x_spin.apply()
		build_pos_y_spin.apply()
		var bm := refs.get("build_mode") as BuildModeController
		var kind := bm.get_selected_kind() if bm != null else "plush_guide"
		call_main.call("place_build_item", [kind, build_pos_x_spin.value, build_pos_y_spin.value, 0.0])
	)
	place_row.add_child(place_btn)

	var sel_card := HudThemeHelpers.make_section_card(page, "Selected Item & Corridor Clearance")
	var lbl_build_selected := HudThemeHelpers.make_rich_label("BuildSelectedLabel", 62.0)
	sel_card.add_child(lbl_build_selected)
	refs["lbl_build_selected"] = lbl_build_selected

	var edit_row := HFlowContainer.new()
	edit_row.add_theme_constant_override("h_separation", 4)
	edit_row.add_theme_constant_override("v_separation", 4)
	sel_card.add_child(edit_row)
	var rot_l := HudThemeHelpers.make_chip_button("Rot -15°", "BuildRotLeftBtn", HudThemeHelpers.COL_BORDER, false)
	rot_l.pressed.connect(func() -> void: call_main.call("rotate_selected_build_item", [-15.0]))
	edit_row.add_child(rot_l)
	var rot_r := HudThemeHelpers.make_chip_button("Rot +15°", "BuildRotRightBtn", HudThemeHelpers.COL_BORDER, false)
	rot_r.pressed.connect(func() -> void: call_main.call("rotate_selected_build_item", [15.0]))
	edit_row.add_child(rot_r)
	var del_btn := HudThemeHelpers.make_chip_button("Delete", "BuildDeleteBtn", HudThemeHelpers.COL_RED, false)
	del_btn.pressed.connect(func() -> void: call_main.call("delete_selected_build_item", []))
	edit_row.add_child(del_btn)
	var rst_layout_btn := HudThemeHelpers.make_chip_button("Reset Layout", "BuildResetLayoutBtn", HudThemeHelpers.COL_AMBER, false)
	rst_layout_btn.tooltip_text = "Restore the active seed's default obstacle layout while staying in Build Mode"
	rst_layout_btn.pressed.connect(func() -> void: call_main.call("reset_build_layout", []))
	edit_row.add_child(rst_layout_btn)

	var sz_row := HBoxContainer.new()
	sz_row.add_theme_constant_override("separation", 6)
	sel_card.add_child(sz_row)
	sz_row.add_child(HudThemeHelpers.make_label("L/W (in):", HudThemeHelpers.COL_MUTED, 11))
	var build_size_l_spin := HudThemeHelpers.make_spinbox(1.0, 36.0, 0.05, 8.55, "BuildSizeLSpin")
	var build_size_w_spin := HudThemeHelpers.make_spinbox(1.0, 36.0, 0.05, 8.20, "BuildSizeWSpin")
	sz_row.add_child(build_size_l_spin)
	sz_row.add_child(build_size_w_spin)
	refs["build_size_l_spin"] = build_size_l_spin
	refs["build_size_w_spin"] = build_size_w_spin

	var resz_btn := HudThemeHelpers.make_chip_button("Resize", "BuildResizeBtn", HudThemeHelpers.COL_CYAN, false)
	resz_btn.pressed.connect(func() -> void:
		build_size_l_spin.apply()
		build_size_w_spin.apply()
		refs["last_synced_build_item_sig"] = ""
		call_main.call("resize_selected_build_item", [build_size_l_spin.value, build_size_w_spin.value])
	)
	sz_row.add_child(resz_btn)

	var resz_all_btn := HudThemeHelpers.make_chip_button("Apply All", "BuildResizeAllBtn", HudThemeHelpers.COL_EMERALD, false)
	resz_all_btn.tooltip_text = "Apply custom caliper L x W (in) to all track plush obstacles at once (undoable via Ctrl+Z)"
	resz_all_btn.pressed.connect(func() -> void:
		build_size_l_spin.apply()
		build_size_w_spin.apply()
		refs["last_synced_build_item_sig"] = ""
		call_main.call("resize_all_obstacles", [build_size_l_spin.value, build_size_w_spin.value])
	)
	sz_row.add_child(resz_all_btn)

	var lbl_build_warnings := HudThemeHelpers.make_rich_label("BuildWarningsLabel", 96.0)
	sel_card.add_child(lbl_build_warnings)
	refs["lbl_build_warnings"] = lbl_build_warnings


func refresh(diag: Dictionary, _main: Node, refs: Dictionary) -> void:
	var chk_build_active := refs.get("chk_build_active") as CheckButton
	if chk_build_active != null:
		chk_build_active.button_pressed = bool(diag.get("build_mode_active", false))

	var bm := refs.get("build_mode") as BuildModeController
	var skind := bm.get_selected_kind() if bm != null else str(diag.get("build_selected_kind", "plush_guide"))
	var build_kind_buttons: Dictionary = refs.get("build_kind_buttons", {}) as Dictionary
	for k in build_kind_buttons.keys():
		var btn := build_kind_buttons[k] as Button
		if btn != null:
			HudThemeHelpers.style_chip_button(btn, HudThemeHelpers.COL_CYAN if str(k) == skind else HudThemeHelpers.COL_BORDER, str(k) == skind)

	var chk_build_snap := refs.get("chk_build_snap") as CheckBox
	if chk_build_snap != null and bm != null:
		chk_build_snap.button_pressed = bm.is_rotation_snap_enabled()

	var btn_build_undo := refs.get("btn_build_undo") as Button
	if btn_build_undo != null:
		var ucnt := bm.get_undo_count() if bm != null else int(diag.get("build_undo_count", 0))
		btn_build_undo.disabled = (ucnt <= 0)
		btn_build_undo.text = ("Undo (%d)" % ucnt) if ucnt > 0 else "Undo"
		HudThemeHelpers.style_chip_button(btn_build_undo, HudThemeHelpers.COL_CYAN if ucnt > 0 else HudThemeHelpers.COL_BORDER, false)

	var btn_build_redo := refs.get("btn_build_redo") as Button
	if btn_build_redo != null:
		var rcnt := bm.get_redo_count() if bm != null else int(diag.get("build_redo_count", 0))
		btn_build_redo.disabled = (rcnt <= 0)
		btn_build_redo.text = ("Redo (%d)" % rcnt) if rcnt > 0 else "Redo"
		HudThemeHelpers.style_chip_button(btn_build_redo, HudThemeHelpers.COL_EMERALD if rcnt > 0 else HudThemeHelpers.COL_BORDER, false)

	var lbl_build_selected := refs.get("lbl_build_selected") as RichTextLabel
	if lbl_build_selected != null:
		var sel: Dictionary = bm.get_selected_item() if bm != null else {}
		if sel.is_empty():
			lbl_build_selected.text = "Selected: none (click an arena item or place one above)"
			refs["last_synced_build_item_sig"] = ""
		else:
			var sel_id := str(sel.get("id", ""))
			var sel_len := float(sel.get("length_in", 0.0))
			var sel_wid := float(sel.get("width_in", 0.0))
			lbl_build_selected.text = "Selected: %s [%s]\nCenter: (%.2f, %.2f) in | Yaw: %.1f deg | Size: %.2f x %.2f in" % [
				sel_id,
				str(sel.get("kind", "")),
				float(sel.get("cx_in", 0.0)),
				float(sel.get("cy_in", 0.0)),
				rad_to_deg(float(sel.get("yaw_rad", 0.0))),
				sel_len,
				sel_wid,
			]
			var build_sig := "%s|%.4f|%.4f" % [sel_id, sel_len, sel_wid]
			if build_sig != str(refs.get("last_synced_build_item_sig", "")):
				refs["last_synced_build_item_sig"] = build_sig
				HudThemeHelpers.set_spin_if_diff(refs.get("build_size_l_spin") as SpinBox, sel_len)
				HudThemeHelpers.set_spin_if_diff(refs.get("build_size_w_spin") as SpinBox, sel_wid)

	var lbl_build_warnings := refs.get("lbl_build_warnings") as RichTextLabel
	if lbl_build_warnings != null:
		var pit_rail_s := "14 mm Pit Rails ON" if bool(diag.get("pit_fixture_enabled", true)) else "0 mm Bare Floor"
		var g02_tol := float(diag.get("g02_tolerance_in", 0.0))
		var header_s := "Fixture: %s | G02 Tol: +/-%.1f in | QA02: %s" % [pit_rail_s, g02_tol, str(diag.get("quadrant_reading_mode", "offsets"))]
		var warns: Array = bm.get_clearance_warnings() if bm != null else diag.get("clearance_warnings", [])
		if warns.is_empty():
			lbl_build_warnings.text = "%s\nCorridor Clearances: OK (no tight-corridor squeeze warnings)." % header_s
		else:
			var lines: PackedStringArray = [header_s, "Clearance Warnings (%d):" % warns.size()]
			for w in warns:
				if w is Dictionary:
					lines.append("• %s" % str((w as Dictionary).get("message", "")))
			lbl_build_warnings.text = "\n".join(lines)
