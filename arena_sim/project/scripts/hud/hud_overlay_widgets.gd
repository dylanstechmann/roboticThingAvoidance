class_name HudOverlayWidgets
extends RefCounted

## Top bar, side drawer shell, bottom strip, live mode pill, replay bar,
## PiP FPV panel, minimap panel, status toast, help modal, mobile touch HUD,
## and responsive layout / viewport scaling coordinator.

const PRESET_DEFS: Array[Dictionary] = [
	{"id": "run_match", "label": "Run Match"},
	{"id": "swap_parts", "label": "Swap Parts"},
	{"id": "exploded_assembly", "label": "Exploded"},
	{"id": "soft_contact_bench", "label": "Soft Bench"},
	{"id": "edit_arena", "label": "Edit Arena"},
	{"id": "drive_manually", "label": "Drive"},
]

const DRAWER_TABS: Array[Dictionary] = [
	{"id": "world", "label": "World & Run"},
	{"id": "parts", "label": "Swap Parts"},
	{"id": "assembly", "label": "Assembly & BOM"},
	{"id": "build", "label": "Edit Arena"},
	{"id": "soft_contact", "label": "Soft Bench"},
	{"id": "save_rl", "label": "Save & RL"},
]

const TOAST_DEFAULT_DURATION_S := 4.5
const TOAST_ERROR_DURATION_S := 6.5
const TOAST_FADE_S := 0.45
const PIP_REFRESH_INTERVAL_S := 1.0 / 30.0


func build_top_bar(root: Control, refs: Dictionary, call_main: Callable) -> void:
	var top_bar := PanelContainer.new()
	top_bar.name = "TopPitWallBar"
	top_bar.anchor_left = 0.0
	top_bar.anchor_right = 1.0
	top_bar.anchor_top = 0.0
	top_bar.anchor_bottom = 0.0
	top_bar.offset_left = 8.0
	top_bar.offset_right = -8.0
	top_bar.offset_top = 6.0
	top_bar.offset_bottom = 72.0
	top_bar.mouse_filter = Control.MOUSE_FILTER_STOP
	top_bar.add_theme_stylebox_override(
		"panel",
		HudThemeHelpers.make_panel_style(HudThemeHelpers.COL_BG_DARK, HudThemeHelpers.COL_BORDER, 8, 1, 8, 5)
	)
	top_bar.minimum_size_changed.connect(func() -> void:
		sync_top_bar_layout_bounds(refs)
	)
	top_bar.resized.connect(func() -> void:
		sync_top_bar_layout_bounds(refs)
	)
	root.add_child(top_bar)
	refs["top_bar"] = top_bar

	var vbox := VBoxContainer.new()
	vbox.name = "TopBarVBox"
	vbox.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	vbox.add_theme_constant_override("separation", 4)
	top_bar.add_child(vbox)

	# Row 1: Wrapping action/preset flow so narrow mobile viewports (390-430 px) never clip buttons
	var top_action_flow := HFlowContainer.new()
	top_action_flow.name = "TopActionFlow"
	top_action_flow.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	top_action_flow.add_theme_constant_override("h_separation", 6)
	top_action_flow.add_theme_constant_override("v_separation", 4)
	vbox.add_child(top_action_flow)
	refs["top_action_flow"] = top_action_flow

	var top_title_lbl := Label.new()
	top_title_lbl.name = "BrandLabel"
	top_title_lbl.text = "ARENA SIM"
	top_title_lbl.add_theme_font_size_override("font_size", 14)
	top_title_lbl.add_theme_color_override("font_color", HudThemeHelpers.COL_CYAN)
	top_action_flow.add_child(top_title_lbl)
	refs["top_title_lbl"] = top_title_lbl

	var top_bar_buttons: Array[Button] = []
	var preset_buttons: Dictionary = {}
	for pdef in PRESET_DEFS:
		var pid := str(pdef["id"])
		var btn := HudThemeHelpers.make_chip_button(str(pdef["label"]), "PresetBtn_%s" % pid, HudThemeHelpers.COL_BORDER, false)
		btn.pressed.connect(func() -> void:
			var cb: Variant = refs.get("on_preset_pressed")
			if cb is Callable:
				(cb as Callable).call(pid)
		)
		top_action_flow.add_child(btn)
		preset_buttons[pid] = btn
		top_bar_buttons.append(btn)
	refs["preset_buttons"] = preset_buttons

	var btn_top_pause := HudThemeHelpers.make_chip_button("Pause", "TopPauseButton", HudThemeHelpers.COL_AMBER, false)
	btn_top_pause.pressed.connect(func() -> void:
		var ld: Dictionary = refs.get("last_diag", {}) as Dictionary
		var cur_p := bool(ld.get("paused", false))
		call_main.call("set_paused", [not cur_p])
	)
	top_action_flow.add_child(btn_top_pause)
	top_bar_buttons.append(btn_top_pause)
	refs["btn_top_pause"] = btn_top_pause

	var btn_top_speed := HudThemeHelpers.make_chip_button("1x", "TopSpeedButton", HudThemeHelpers.COL_BORDER, false)
	btn_top_speed.pressed.connect(func() -> void:
		var cycle: Array[float] = [1.0, 2.0, 4.0, 8.0, 0.5]
		var ld: Dictionary = refs.get("last_diag", {}) as Dictionary
		var cur_s := float(ld.get("sim_speed", 1.0))
		var cur_idx := 0
		for i in range(cycle.size()):
			if absf(cur_s - cycle[i]) < 0.05:
				cur_idx = i
				break
		call_main.call("set_sim_speed", [cycle[(cur_idx + 1) % cycle.size()]])
	)
	top_action_flow.add_child(btn_top_speed)
	top_bar_buttons.append(btn_top_speed)
	refs["btn_top_speed"] = btn_top_speed

	var btn_top_camera := HudThemeHelpers.make_chip_button("Cam: Orbit", "TopCameraButton", HudThemeHelpers.COL_BORDER, false)
	btn_top_camera.tooltip_text = "Cycle camera view (1 Orbit, 2 Chase, 3 Onboard FPV, 4 Workshop Walk)"
	btn_top_camera.pressed.connect(func() -> void:
		var order: Array[String] = ["orbit", "chase", "onboard", "walk"]
		var ld: Dictionary = refs.get("last_diag", {}) as Dictionary
		var cur_cam := str(ld.get("camera_mode", "orbit"))
		var idx := order.find(cur_cam)
		var nxt := order[(idx + 1) % order.size()] if idx >= 0 else "chase"
		call_main.call("set_camera_mode", [nxt])
	)
	top_action_flow.add_child(btn_top_camera)
	top_bar_buttons.append(btn_top_camera)
	refs["btn_top_camera"] = btn_top_camera

	var reset_btn := HudThemeHelpers.make_chip_button("Reset", "TopResetButton", HudThemeHelpers.COL_BORDER, false)
	reset_btn.pressed.connect(func() -> void: call_main.call("reset_match", []))
	top_action_flow.add_child(reset_btn)
	top_bar_buttons.append(reset_btn)

	var btn_top_drawer_toggle := HudThemeHelpers.make_chip_button("Pit-Wall Panel", "TopDrawerToggleButton", HudThemeHelpers.COL_CYAN, false)
	btn_top_drawer_toggle.pressed.connect(func() -> void:
		var cb: Variant = refs.get("request_drawer")
		if cb is Callable:
			var ad := str(refs.get("active_drawer", ""))
			(cb as Callable).call("world" if ad.is_empty() else "")
	)
	top_action_flow.add_child(btn_top_drawer_toggle)
	top_bar_buttons.append(btn_top_drawer_toggle)
	refs["btn_top_drawer_toggle"] = btn_top_drawer_toggle

	var btn_top_audio := HudThemeHelpers.make_chip_button("Audio: OFF", "TopAudioButton", HudThemeHelpers.COL_BORDER, false)
	btn_top_audio.tooltip_text = "Toggle procedural PWM & contact telemetry audio (key U — muted at boot)"
	btn_top_audio.pressed.connect(func() -> void:
		var ld: Dictionary = refs.get("last_diag", {}) as Dictionary
		call_main.call("set_audio_enabled", [not bool(ld.get("audio_enabled", false))])
	)
	top_action_flow.add_child(btn_top_audio)
	top_bar_buttons.append(btn_top_audio)
	refs["btn_top_audio"] = btn_top_audio

	var btn_top_help := HudThemeHelpers.make_chip_button("?", "TopHelpButton", HudThemeHelpers.COL_BORDER, false)
	btn_top_help.tooltip_text = "Controls & GM2 V3.1 quick reference (? or H)"
	btn_top_help.pressed.connect(func() -> void:
		var cb: Variant = refs.get("toggle_help_modal")
		if cb is Callable:
			(cb as Callable).call()
	)
	top_action_flow.add_child(btn_top_help)
	top_bar_buttons.append(btn_top_help)
	refs["btn_top_help"] = btn_top_help
	refs["top_bar_buttons"] = top_bar_buttons

	# Row 2: Full-width clipped telemetry readout + compliance gate badges
	var status_row := HBoxContainer.new()
	status_row.name = "TopStatusRow"
	status_row.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	status_row.add_theme_constant_override("separation", 8)
	vbox.add_child(status_row)

	var lbl_top_status := Label.new()
	lbl_top_status.name = "TopStatusLabel"
	lbl_top_status.text = "t=0.0s | WAIT_START | Laps 0/3 | 0/390 pts | EKF 0.00 in"
	lbl_top_status.custom_minimum_size = Vector2(40.0, 0.0)
	lbl_top_status.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	lbl_top_status.clip_text = true
	lbl_top_status.add_theme_font_size_override("font_size", 13)
	lbl_top_status.add_theme_color_override("font_color", HudThemeHelpers.COL_TEXT)
	status_row.add_child(lbl_top_status)
	refs["lbl_top_status"] = lbl_top_status

	var lbl_gate_10in_top := Label.new()
	lbl_gate_10in_top.name = "TopGate10InBadge"
	lbl_gate_10in_top.text = "10in:PASS"
	lbl_gate_10in_top.add_theme_font_size_override("font_size", 12)
	status_row.add_child(lbl_gate_10in_top)
	refs["lbl_gate_10in_top"] = lbl_gate_10in_top

	var lbl_gate_gap_top := Label.new()
	lbl_gate_gap_top.name = "TopGateMotorGapBadge"
	lbl_gate_gap_top.text = "Gap:FAIL"
	lbl_gate_gap_top.add_theme_font_size_override("font_size", 12)
	status_row.add_child(lbl_gate_gap_top)
	refs["lbl_gate_gap_top"] = lbl_gate_gap_top


func build_side_drawer_shell(root: Control, refs: Dictionary) -> VBoxContainer:
	var side_drawer := PanelContainer.new()
	side_drawer.name = "SideDrawer"
	side_drawer.anchor_left = 1.0
	side_drawer.anchor_right = 1.0
	side_drawer.anchor_top = 0.0
	side_drawer.anchor_bottom = 1.0
	side_drawer.offset_left = -432.0
	side_drawer.offset_right = -12.0
	side_drawer.offset_top = 78.0
	side_drawer.offset_bottom = -46.0
	side_drawer.visible = false
	side_drawer.mouse_filter = Control.MOUSE_FILTER_STOP
	side_drawer.add_theme_stylebox_override(
		"panel",
		HudThemeHelpers.make_panel_style(HudThemeHelpers.COL_BG_DARK, HudThemeHelpers.COL_BORDER, 10, 1, 10, 10)
	)
	root.add_child(side_drawer)
	refs["side_drawer"] = side_drawer

	var vbox := VBoxContainer.new()
	vbox.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	vbox.add_theme_constant_override("separation", 8)
	side_drawer.add_child(vbox)

	var tab_row := HFlowContainer.new()
	tab_row.name = "DrawerTabBar"
	tab_row.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	tab_row.add_theme_constant_override("h_separation", 4)
	tab_row.add_theme_constant_override("v_separation", 4)
	vbox.add_child(tab_row)

	var drawer_tab_buttons: Dictionary = {}
	for tdef in DRAWER_TABS:
		var did := str(tdef["id"])
		var tbtn := HudThemeHelpers.make_chip_button(str(tdef["label"]), "TabBtn_%s" % did, HudThemeHelpers.COL_BORDER, false)
		tbtn.pressed.connect(func() -> void:
			var cb: Variant = refs.get("request_drawer")
			if cb is Callable:
				(cb as Callable).call(did)
		)
		tab_row.add_child(tbtn)
		drawer_tab_buttons[did] = tbtn
	refs["drawer_tab_buttons"] = drawer_tab_buttons

	var close_btn := HudThemeHelpers.make_chip_button("Hide", "DrawerHideBtn", HudThemeHelpers.COL_BORDER, false)
	close_btn.pressed.connect(func() -> void:
		var cb: Variant = refs.get("request_drawer")
		if cb is Callable:
			(cb as Callable).call("")
	)
	tab_row.add_child(close_btn)

	var drawer_scroll := ScrollContainer.new()
	drawer_scroll.name = "DrawerScroll"
	drawer_scroll.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	drawer_scroll.size_flags_vertical = Control.SIZE_EXPAND_FILL
	drawer_scroll.horizontal_scroll_mode = ScrollContainer.SCROLL_MODE_DISABLED
	vbox.add_child(drawer_scroll)
	refs["drawer_scroll"] = drawer_scroll

	var pages_host := VBoxContainer.new()
	pages_host.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	pages_host.add_theme_constant_override("separation", 8)
	drawer_scroll.add_child(pages_host)
	return pages_host


func build_bottom_strip(root: Control, refs: Dictionary) -> void:
	var bottom_strip := PanelContainer.new()
	bottom_strip.name = "BottomProvenanceBar"
	bottom_strip.anchor_left = 0.0
	bottom_strip.anchor_right = 1.0
	bottom_strip.anchor_top = 1.0
	bottom_strip.anchor_bottom = 1.0
	bottom_strip.offset_left = 8.0
	bottom_strip.offset_right = -8.0
	bottom_strip.offset_top = -34.0
	bottom_strip.offset_bottom = -6.0
	bottom_strip.mouse_filter = Control.MOUSE_FILTER_STOP
	bottom_strip.add_theme_stylebox_override(
		"panel",
		HudThemeHelpers.make_panel_style(Color(0.04, 0.06, 0.10, 0.85), HudThemeHelpers.COL_BORDER, 6, 1, 10, 3)
	)
	root.add_child(bottom_strip)
	refs["bottom_strip"] = bottom_strip

	var hb := HBoxContainer.new()
	hb.add_theme_constant_override("separation", 12)
	bottom_strip.add_child(hb)

	var bottom_prov_lbl := HudThemeHelpers.make_label(HudThemeHelpers.PROVENANCE_NOTICE, HudThemeHelpers.COL_MUTED, 11)
	bottom_prov_lbl.name = "BottomProvenanceLabel"
	bottom_prov_lbl.custom_minimum_size = Vector2(40.0, 0.0)
	bottom_prov_lbl.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	bottom_prov_lbl.clip_text = true
	hb.add_child(bottom_prov_lbl)
	refs["bottom_prov_lbl"] = bottom_prov_lbl

	var bottom_keys_lbl := HudThemeHelpers.make_label(
		"1-4 Cam | I PiP | M Map | WASD | Q/E Lift | F Gate | B Build | [/] Seed | +/- Spd | R | P | ? Help",
		HudThemeHelpers.COL_CYAN,
		11
	)
	hb.add_child(bottom_keys_lbl)
	refs["bottom_keys_lbl"] = bottom_keys_lbl


func build_live_mode_pill(root: Control, refs: Dictionary) -> void:
	var live_mode_pill := PanelContainer.new()
	live_mode_pill.name = "LiveModePill"
	live_mode_pill.anchor_left = 0.5
	live_mode_pill.anchor_right = 0.5
	live_mode_pill.anchor_top = 1.0
	live_mode_pill.anchor_bottom = 1.0
	live_mode_pill.offset_left = -370.0
	live_mode_pill.offset_right = 370.0
	live_mode_pill.offset_top = -72.0
	live_mode_pill.offset_bottom = -40.0
	live_mode_pill.visible = false
	live_mode_pill.mouse_filter = Control.MOUSE_FILTER_IGNORE
	live_mode_pill.add_theme_stylebox_override(
		"panel",
		HudThemeHelpers.make_panel_style(Color(0.05, 0.08, 0.13, 0.90), HudThemeHelpers.COL_CYAN, 8, 1, 12, 4)
	)
	root.add_child(live_mode_pill)
	refs["live_mode_pill"] = live_mode_pill

	var live_mode_pill_label := HudThemeHelpers.make_label("", HudThemeHelpers.COL_TEXT, 12)
	live_mode_pill_label.name = "LiveModePillLabel"
	live_mode_pill_label.horizontal_alignment = HORIZONTAL_ALIGNMENT_CENTER
	live_mode_pill_label.clip_text = true
	live_mode_pill_label.text_overrun_behavior = TextServer.OVERRUN_TRIM_ELLIPSIS
	live_mode_pill_label.mouse_filter = Control.MOUSE_FILTER_IGNORE
	live_mode_pill.add_child(live_mode_pill_label)
	refs["live_mode_pill_label"] = live_mode_pill_label


func build_replay_bar(root: Control, refs: Dictionary, call_main: Callable) -> void:
	var replay_bar := PanelContainer.new()
	replay_bar.name = "ReplayScrubberBar"
	replay_bar.anchor_left = 0.5
	replay_bar.anchor_right = 0.5
	replay_bar.anchor_top = 1.0
	replay_bar.anchor_bottom = 1.0
	replay_bar.offset_left = -380.0
	replay_bar.offset_right = 380.0
	replay_bar.offset_top = -168.0
	replay_bar.offset_bottom = -40.0
	replay_bar.visible = false
	replay_bar.mouse_filter = Control.MOUSE_FILTER_STOP
	replay_bar.add_theme_stylebox_override(
		"panel",
		HudThemeHelpers.make_panel_style(Color(0.05, 0.08, 0.13, 0.95), HudThemeHelpers.COL_AMBER, 8, 2, 10, 6)
	)
	root.add_child(replay_bar)
	refs["replay_bar"] = replay_bar

	var vb := VBoxContainer.new()
	vb.add_theme_constant_override("separation", 4)
	replay_bar.add_child(vb)

	# Dedicated full-width replay status row so phase/time/score never truncates
	var status_row_rep := HBoxContainer.new()
	status_row_rep.name = "ReplayStatusRow"
	status_row_rep.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	status_row_rep.add_theme_constant_override("separation", 8)
	vb.add_child(status_row_rep)

	var lbl_replay_info := HudThemeHelpers.make_label("REPLAY 0.0s / 0.0s | WAIT_START | L0 | 0/390", HudThemeHelpers.COL_TEXT, 12)
	lbl_replay_info.name = "ReplayInfoLabel"
	lbl_replay_info.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	lbl_replay_info.clip_text = true
	lbl_replay_info.text_overrun_behavior = TextServer.OVERRUN_TRIM_ELLIPSIS
	status_row_rep.add_child(lbl_replay_info)
	refs["lbl_replay_info"] = lbl_replay_info

	var row := HFlowContainer.new()
	row.name = "ReplayControlRow"
	row.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	row.add_theme_constant_override("h_separation", 6)
	row.add_theme_constant_override("v_separation", 4)
	vb.add_child(row)

	var btn_replay_play := HudThemeHelpers.make_chip_button("Play", "ReplayPlayBtn", HudThemeHelpers.COL_EMERALD, false)
	btn_replay_play.pressed.connect(func() -> void:
		var ld: Dictionary = refs.get("last_diag", {}) as Dictionary
		var playing := bool(ld.get("replay_playing", false))
		call_main.call("set_replay_playing", [not playing])
	)
	row.add_child(btn_replay_play)
	refs["btn_replay_play"] = btn_replay_play

	var btn_replay_speed := HudThemeHelpers.make_chip_button("1x", "ReplaySpeedBtn", HudThemeHelpers.COL_CYAN, false)
	btn_replay_speed.tooltip_text = "Cycle replay playback speed (0.25x, 0.5x, 1x, 2x)"
	btn_replay_speed.pressed.connect(func() -> void:
		var cycle: Array[float] = [0.25, 0.5, 1.0, 2.0]
		var ld: Dictionary = refs.get("last_diag", {}) as Dictionary
		var cur_sp := float(ld.get("replay_speed", 1.0))
		var ci := 2
		for i in range(cycle.size()):
			if absf(cur_sp - cycle[i]) < 0.05:
				ci = i
				break
		call_main.call("set_replay_speed", [cycle[(ci + 1) % cycle.size()]])
	)
	row.add_child(btn_replay_speed)
	refs["btn_replay_speed"] = btn_replay_speed

	var btn_replay_prev_contact := HudThemeHelpers.make_chip_button("< Contact", "ReplayPrevContactBtn", HudThemeHelpers.COL_RED, false)
	btn_replay_prev_contact.tooltip_text = "Jump to previous gray-wall or vehicle contact event"
	btn_replay_prev_contact.pressed.connect(func() -> void: call_main.call("jump_replay_contact", [-1]))
	row.add_child(btn_replay_prev_contact)
	refs["btn_replay_prev_contact"] = btn_replay_prev_contact

	var btn_replay_next_contact := HudThemeHelpers.make_chip_button("Contact >", "ReplayNextContactBtn", HudThemeHelpers.COL_RED, false)
	btn_replay_next_contact.tooltip_text = "Jump to next gray-wall or vehicle contact event"
	btn_replay_next_contact.pressed.connect(func() -> void: call_main.call("jump_replay_contact", [1]))
	row.add_child(btn_replay_next_contact)
	refs["btn_replay_next_contact"] = btn_replay_next_contact

	var btn_replay_prev_event := HudThemeHelpers.make_chip_button("< Event", "ReplayPrevEventBtn", HudThemeHelpers.COL_CYAN, false)
	btn_replay_prev_event.tooltip_text = "Jump to previous lap, exchange, park, or contact event"
	btn_replay_prev_event.pressed.connect(func() -> void: call_main.call("jump_replay_event", [-1]))
	row.add_child(btn_replay_prev_event)
	refs["btn_replay_prev_event"] = btn_replay_prev_event

	var btn_replay_next_event := HudThemeHelpers.make_chip_button("Event >", "ReplayNextEventBtn", HudThemeHelpers.COL_CYAN, false)
	btn_replay_next_event.tooltip_text = "Jump to next lap, exchange, park, or contact event"
	btn_replay_next_event.pressed.connect(func() -> void: call_main.call("jump_replay_event", [1]))
	row.add_child(btn_replay_next_event)
	refs["btn_replay_next_event"] = btn_replay_next_event

	var btn_rep_pin := HudThemeHelpers.make_chip_button("Pin Ref", "ReplayPinRefBtn", HudThemeHelpers.COL_AMBER, false)
	btn_rep_pin.tooltip_text = "Pin this recorded or imported replay as the 3D gold Reference Ghost"
	btn_rep_pin.pressed.connect(func() -> void:
		var m_node := refs.get("main") as Node
		if m_node != null and m_node.has_method("pin_reference_ghost"):
			var res: Variant = m_node.call("pin_reference_ghost", "")
			if res is Dictionary and not bool((res as Dictionary).get("ok", false)):
				var toast_cb: Variant = refs.get("show_toast")
				if toast_cb is Callable:
					(toast_cb as Callable).call("Pin failed: %s" % str((res as Dictionary).get("error", "no frames")), true)
	)
	row.add_child(btn_rep_pin)

	var btn_rep_exp := HudThemeHelpers.make_chip_button("Export", "ReplayExportBtn", HudThemeHelpers.COL_EMERALD, false)
	btn_rep_exp.tooltip_text = "Download recorded 20 Hz arena-sim/replay/1 JSON trace"
	btn_rep_exp.pressed.connect(func() -> void:
		var cb: Variant = refs.get("on_export_replay_json")
		if cb is Callable:
			(cb as Callable).call()
	)
	row.add_child(btn_rep_exp)

	var btn_replay_exit := HudThemeHelpers.make_chip_button("Exit Live", "ReplayExitBtn", HudThemeHelpers.COL_CYAN, true)
	btn_replay_exit.tooltip_text = "Exit replay and restore exact live physics state (Esc)"
	btn_replay_exit.pressed.connect(func() -> void: call_main.call("set_replay_active", [false]))
	row.add_child(btn_replay_exit)
	refs["btn_replay_exit"] = btn_replay_exit

	var replay_timeline_bar := ReplayTimelineBar.new()
	replay_timeline_bar.scrub_requested.connect(func(idx: int) -> void:
		if not bool(refs.get("syncing_ui", false)):
			call_main.call("scrub_replay_index", [idx])
	)
	replay_timeline_bar.fork_live_requested.connect(func() -> void:
		call_main.call("fork_replay_live", [])
	)
	vb.add_child(replay_timeline_bar)
	refs["replay_timeline_bar"] = replay_timeline_bar

	var replay_slider := HSlider.new()
	replay_slider.name = "ReplayTimelineSlider"
	replay_slider.min_value = 0.0
	replay_slider.max_value = 1.0
	replay_slider.step = 1.0
	replay_slider.value = 0.0
	replay_slider.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	replay_slider.focus_mode = Control.FOCUS_NONE
	replay_slider.value_changed.connect(func(v: float) -> void:
		if not bool(refs.get("syncing_ui", false)):
			call_main.call("scrub_replay_index", [int(roundf(v))])
	)
	vb.add_child(replay_slider)
	refs["replay_slider"] = replay_slider


func build_pip_fpv_panel(root: Control, refs: Dictionary, call_main: Callable) -> void:
	var pip_fpv_panel := PanelContainer.new()
	pip_fpv_panel.name = "PipFpvPanel"
	pip_fpv_panel.anchor_left = 1.0
	pip_fpv_panel.anchor_right = 1.0
	pip_fpv_panel.anchor_top = 1.0
	pip_fpv_panel.anchor_bottom = 1.0
	pip_fpv_panel.offset_left = -280.0
	pip_fpv_panel.offset_right = -12.0
	pip_fpv_panel.offset_top = -224.0
	pip_fpv_panel.offset_bottom = -42.0
	pip_fpv_panel.visible = false
	pip_fpv_panel.mouse_filter = Control.MOUSE_FILTER_STOP
	pip_fpv_panel.add_theme_stylebox_override(
		"panel",
		HudThemeHelpers.make_panel_style(Color(0.05, 0.08, 0.13, 0.94), HudThemeHelpers.COL_CYAN, 8, 2, 6, 5)
	)
	root.add_child(pip_fpv_panel)
	refs["pip_fpv_panel"] = pip_fpv_panel

	var vb := VBoxContainer.new()
	vb.add_theme_constant_override("separation", 4)
	pip_fpv_panel.add_child(vb)

	var hdr := HBoxContainer.new()
	hdr.add_theme_constant_override("separation", 6)
	vb.add_child(hdr)

	var title := HudThemeHelpers.make_label("ONBOARD FPV (90°)", HudThemeHelpers.COL_CYAN, 11)
	title.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	hdr.add_child(title)

	var pip_fpv_tag_lbl := HudThemeHelpers.make_label("Tag --", HudThemeHelpers.COL_MUTED, 11)
	pip_fpv_tag_lbl.name = "PipFpvTagLabel"
	hdr.add_child(pip_fpv_tag_lbl)
	refs["pip_fpv_tag_lbl"] = pip_fpv_tag_lbl

	var btn_exp := HudThemeHelpers.make_chip_button("3", "PipFpvExpandBtn", HudThemeHelpers.COL_CYAN, false)
	btn_exp.tooltip_text = "Switch main view to full-screen Onboard FPV (key 3)"
	btn_exp.set_meta("chip_compact", true)
	HudThemeHelpers.style_chip_button(btn_exp, HudThemeHelpers.COL_CYAN, false)
	btn_exp.pressed.connect(func() -> void: call_main.call("set_camera_mode", ["onboard"]))
	hdr.add_child(btn_exp)

	var btn_cls := HudThemeHelpers.make_chip_button("x", "PipFpvCloseBtn", HudThemeHelpers.COL_BORDER, false)
	btn_cls.tooltip_text = "Hide PiP FPV feed (key I)"
	btn_cls.set_meta("chip_compact", true)
	HudThemeHelpers.style_chip_button(btn_cls, HudThemeHelpers.COL_BORDER, false)
	btn_cls.pressed.connect(func() -> void: call_main.call("set_pip_fpv_enabled", [false]))
	hdr.add_child(btn_cls)

	var pip_frame := Control.new()
	pip_frame.name = "PipFpvFrame"
	pip_frame.custom_minimum_size = Vector2(252.0, 142.0)
	pip_frame.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	pip_frame.size_flags_vertical = Control.SIZE_EXPAND_FILL
	vb.add_child(pip_frame)

	var svc := SubViewportContainer.new()
	svc.name = "PipFpvContainer"
	svc.stretch = true
	svc.set_anchors_preset(Control.PRESET_FULL_RECT)
	svc.tooltip_text = "Click to switch to full-screen Onboard FPV (key 3)"
	svc.gui_input.connect(func(ev: InputEvent) -> void:
		if ev is InputEventMouseButton:
			var mb := ev as InputEventMouseButton
			if mb.pressed and mb.button_index == MOUSE_BUTTON_LEFT:
				call_main.call("set_camera_mode", ["onboard"])
	)
	pip_frame.add_child(svc)

	var pip_reticle_overlay := FpvReticleOverlay.new()
	pip_reticle_overlay.name = "PipFpvReticleOverlay"
	pip_reticle_overlay.compact = true
	pip_frame.add_child(pip_reticle_overlay)
	refs["pip_reticle_overlay"] = pip_reticle_overlay

	var pip_fpv_viewport := SubViewport.new()
	pip_fpv_viewport.name = "PipFpvViewport"
	pip_fpv_viewport.size = Vector2i(252, 142)
	pip_fpv_viewport.own_world_3d = false
	pip_fpv_viewport.handle_input_locally = false
	pip_fpv_viewport.msaa_3d = Viewport.MSAA_DISABLED
	pip_fpv_viewport.render_target_update_mode = SubViewport.UPDATE_DISABLED
	svc.add_child(pip_fpv_viewport)
	refs["pip_fpv_viewport"] = pip_fpv_viewport

	var pip_fpv_camera := Camera3D.new()
	pip_fpv_camera.name = "PipFpvCamera"
	pip_fpv_camera.fov = CameraRig.ONBOARD_FOV_DEG
	pip_fpv_camera.keep_aspect = Camera3D.KEEP_WIDTH
	pip_fpv_camera.near = 0.02
	pip_fpv_camera.far = 40.0
	pip_fpv_camera.current = true
	pip_fpv_viewport.add_child(pip_fpv_camera)
	refs["pip_fpv_camera"] = pip_fpv_camera


func sync_pip_fpv_camera_and_render(main: Node, refs: Dictionary) -> void:
	var pip_fpv_viewport := refs.get("pip_fpv_viewport") as SubViewport
	var pip_fpv_camera := refs.get("pip_fpv_camera") as Camera3D
	if pip_fpv_viewport == null or pip_fpv_camera == null:
		return
	if main != null:
		var rig_v: Variant = main.get("robot_rig")
		if rig_v is RobotRig3D and is_instance_valid(rig_v):
			var rig := rig_v as RobotRig3D
			var anchor := rig.get_onboard_camera_anchor()
			if anchor != null and is_instance_valid(anchor):
				if anchor.is_inside_tree() and pip_fpv_camera.is_inside_tree():
					pip_fpv_camera.global_transform = anchor.global_transform
				else:
					var r_xf := rig.global_transform if rig.is_inside_tree() else rig.transform
					pip_fpv_camera.transform = r_xf * anchor.transform
	pip_fpv_viewport.render_target_update_mode = SubViewport.UPDATE_ONCE


func refresh_pip_fpv(diag: Dictionary, main: Node, refs: Dictionary) -> void:
	var pip_fpv_panel := refs.get("pip_fpv_panel") as PanelContainer
	var pip_fpv_viewport := refs.get("pip_fpv_viewport") as SubViewport
	if pip_fpv_panel == null or pip_fpv_viewport == null:
		return
	var pip_req := bool(diag.get("pip_fpv_enabled", false))
	var cam_mode := str(diag.get("camera_mode", "orbit"))
	var mobile_touch_hud := refs.get("mobile_touch_hud") as Control
	var touch_vis := mobile_touch_hud != null and mobile_touch_hud.visible
	var should_show := pip_req and cam_mode != "onboard" and not bool(refs.get("portrait_layout_active", false)) and not touch_vis
	pip_fpv_panel.visible = should_show
	if not should_show:
		pip_fpv_viewport.render_target_update_mode = SubViewport.UPDATE_DISABLED
	else:
		sync_pip_fpv_camera_and_render(main, refs)
	var pip_fpv_tag_lbl := refs.get("pip_fpv_tag_lbl") as Label
	if pip_fpv_tag_lbl != null:
		var cr_raw: Variant = diag.get("camera_read", {})
		var cr: Dictionary = cr_raw as Dictionary if cr_raw is Dictionary else {}
		var tv := bool(cr.get("tag_visible", false))
		var tid := int(cr.get("tag_id", 0))
		if tv and tid > 0:
			pip_fpv_tag_lbl.text = "Tag #%d" % tid
			pip_fpv_tag_lbl.add_theme_color_override("font_color", HudThemeHelpers.COL_EMERALD)
		else:
			pip_fpv_tag_lbl.text = "Tag --"
			pip_fpv_tag_lbl.add_theme_color_override("font_color", HudThemeHelpers.COL_MUTED)


func build_minimap_panel(root: Control, refs: Dictionary, call_main: Callable) -> void:
	var minimap_panel := PanelContainer.new()
	minimap_panel.name = "MinimapPanel"
	minimap_panel.anchor_left = 0.0
	minimap_panel.anchor_right = 0.0
	minimap_panel.anchor_top = 1.0
	minimap_panel.anchor_bottom = 1.0
	minimap_panel.offset_left = 12.0
	minimap_panel.offset_right = 264.0
	minimap_panel.offset_top = -194.0
	minimap_panel.offset_bottom = -42.0
	minimap_panel.visible = false
	minimap_panel.mouse_filter = Control.MOUSE_FILTER_STOP
	minimap_panel.add_theme_stylebox_override(
		"panel",
		HudThemeHelpers.make_panel_style(Color(0.05, 0.08, 0.13, 0.94), HudThemeHelpers.COL_EMERALD, 8, 2, 6, 5)
	)
	root.add_child(minimap_panel)
	refs["minimap_panel"] = minimap_panel

	var vb := VBoxContainer.new()
	vb.add_theme_constant_override("separation", 3)
	minimap_panel.add_child(vb)

	var hdr := HBoxContainer.new()
	hdr.add_theme_constant_override("separation", 4)
	vb.add_child(hdr)

	var minimap_hdr_lbl := HudThemeHelpers.make_label("TACTICAL MAP · CCW", HudThemeHelpers.COL_EMERALD, 10)
	minimap_hdr_lbl.name = "MinimapHeaderLabel"
	minimap_hdr_lbl.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	hdr.add_child(minimap_hdr_lbl)
	refs["minimap_hdr_lbl"] = minimap_hdr_lbl

	var btn_cls := HudThemeHelpers.make_chip_button("x", "MinimapCloseBtn", HudThemeHelpers.COL_BORDER, false)
	btn_cls.tooltip_text = "Hide 2D Tactical Minimap (key M)"
	btn_cls.set_meta("chip_compact", true)
	HudThemeHelpers.style_chip_button(btn_cls, HudThemeHelpers.COL_BORDER, false)
	btn_cls.pressed.connect(func() -> void: call_main.call("set_minimap_enabled", [false]))
	hdr.add_child(btn_cls)

	var minimap_canvas := TacticalMinimapPanel.new()
	minimap_canvas.minimap_clicked.connect(func(arena_pt_in: Vector2) -> void:
		call_main.call("focus_camera_from_minimap", [arena_pt_in])
	)
	vb.add_child(minimap_canvas)
	refs["minimap_canvas"] = minimap_canvas


func refresh_minimap(diag: Dictionary, refs: Dictionary) -> void:
	var minimap_panel := refs.get("minimap_panel") as PanelContainer
	var minimap_canvas := refs.get("minimap_canvas") as TacticalMinimapPanel
	if minimap_panel == null or minimap_canvas == null:
		return
	var mm_req := bool(diag.get("minimap_enabled", false))
	var mobile_touch_hud := refs.get("mobile_touch_hud") as Control
	var touch_vis := mobile_touch_hud != null and mobile_touch_hud.visible
	var should_show := mm_req and not bool(refs.get("portrait_layout_active", false)) and not touch_vis
	minimap_panel.visible = should_show
	if not should_show:
		return
	var mdata_raw: Variant = diag.get("minimap_data", {})
	var mdata: Dictionary = mdata_raw as Dictionary if mdata_raw is Dictionary else {}
	minimap_canvas.update_minimap(mdata)
	var minimap_hdr_lbl := refs.get("minimap_hdr_lbl") as Label
	if minimap_hdr_lbl != null:
		var dir_s := str(mdata.get("direction", "ccw")).to_upper()
		var b_num := int(mdata.get("assigned_box", 1))
		var ph := str(diag.get("phase", "WAIT_START"))
		minimap_hdr_lbl.text = "TACTICAL MAP · %s · BOX #%d · %s" % [dir_s, b_num, ph]


func refresh_replay_bar(diag: Dictionary, refs: Dictionary) -> void:
	var replay_bar := refs.get("replay_bar") as PanelContainer
	if replay_bar == null:
		return
	var rep_active := bool(diag.get("replay_active", false))
	replay_bar.visible = rep_active
	if not rep_active:
		return
	var rep_playing := bool(diag.get("replay_playing", false))
	var rep_idx := int(diag.get("replay_index", 0))
	var rep_sp := float(diag.get("replay_speed", 1.0))
	var rsum: Dictionary = diag.get("replay_summary", {}) as Dictionary
	var rfr: Dictionary = diag.get("replay_frame", {}) as Dictionary
	var fcnt := maxi(1, int(rsum.get("frame_count", 1)))
	var dur_s := float(rsum.get("duration_s", 0.0))
	var c_cnt := int(rsum.get("contact_event_count", 0))

	var btn_replay_play := refs.get("btn_replay_play") as Button
	if btn_replay_play != null:
		btn_replay_play.text = "Pause" if rep_playing else "Play"
		HudThemeHelpers.style_chip_button(btn_replay_play, HudThemeHelpers.COL_AMBER if rep_playing else HudThemeHelpers.COL_EMERALD, rep_playing)

	var btn_replay_speed := refs.get("btn_replay_speed") as Button
	if btn_replay_speed != null:
		if absf(rep_sp - 0.25) < 0.05:
			btn_replay_speed.text = "0.25x"
		elif rep_sp < 1.0:
			btn_replay_speed.text = "%.1fx" % rep_sp
		else:
			btn_replay_speed.text = "%dx" % int(roundf(rep_sp))

	var rmarkers: Array = diag.get("replay_markers", []) as Array
	var rspans: Array = diag.get("replay_phase_spans", []) as Array
	var btn_replay_prev_contact := refs.get("btn_replay_prev_contact") as Button
	var btn_replay_next_contact := refs.get("btn_replay_next_contact") as Button
	var btn_replay_prev_event := refs.get("btn_replay_prev_event") as Button
	var btn_replay_next_event := refs.get("btn_replay_next_event") as Button
	if btn_replay_prev_contact != null:
		btn_replay_prev_contact.disabled = (c_cnt <= 0)
	if btn_replay_next_contact != null:
		btn_replay_next_contact.disabled = (c_cnt <= 0)
	if btn_replay_prev_event != null:
		btn_replay_prev_event.disabled = rmarkers.is_empty()
	if btn_replay_next_event != null:
		btn_replay_next_event.disabled = rmarkers.is_empty()

	var replay_timeline_bar := refs.get("replay_timeline_bar") as ReplayTimelineBar
	if replay_timeline_bar != null:
		replay_timeline_bar.set_timeline_data(fcnt, rep_idx, rmarkers, rspans)
	var replay_slider := refs.get("replay_slider") as HSlider
	if replay_slider != null:
		replay_slider.max_value = float(maxi(1, fcnt - 1))
		replay_slider.set_value_no_signal(float(clampi(rep_idx, 0, fcnt - 1)))
	var lbl_replay_info := refs.get("lbl_replay_info") as Label
	if lbl_replay_info != null:
		var ft := float(rfr.get("time_s", 0.0))
		var fph := str(rfr.get("phase", "WAIT_START"))
		var fl := int(rfr.get("laps", 0))
		var fsc := int(rfr.get("score_total", 0))
		var ctag := ""
		if bool(rfr.get("wall_contact", false)):
			ctag = " [GRAY WALL]"
		elif bool(rfr.get("vehicle_contact", false)):
			ctag = " [PLUSH HIT]"
		lbl_replay_info.text = "REPLAY %.1fs / %.1fs | %s | L%d | %d/390 | Contacts: %d%s" % [
			ft, dur_s, fph, fl, fsc, c_cnt, ctag
		]


func refresh_live_mode_pill(diag: Dictionary, refs: Dictionary) -> void:
	var live_mode_pill := refs.get("live_mode_pill") as PanelContainer
	var live_mode_pill_label := refs.get("live_mode_pill_label") as Label
	if live_mode_pill == null or live_mode_pill_label == null:
		return
	var mobile_touch_hud := refs.get("mobile_touch_hud") as Control
	var touch_vis := mobile_touch_hud != null and mobile_touch_hud.visible
	if touch_vis or bool(refs.get("portrait_layout_active", false)) or bool(diag.get("replay_active", false)):
		live_mode_pill.visible = false
		return
	var cam_mode := str(diag.get("camera_mode", "orbit"))
	var ctrl_mode := str(diag.get("controller_mode", "classical"))
	if cam_mode == "walk":
		var persp := "3rd-Person" if str(diag.get("walk_perspective", "first_person")) == "third_person" else "1st-Person"
		live_mode_pill_label.text = "WORKSHOP WALK (%s) | WASD Move | Shift Sprint | C Crouch | V Toggle 1P/3P" % persp
		live_mode_pill.add_theme_stylebox_override(
			"panel",
			HudThemeHelpers.make_panel_style(Color(0.05, 0.08, 0.13, 0.90), HudThemeHelpers.COL_CYAN, 8, 1, 12, 4)
		)
		live_mode_pill.visible = true
	elif ctrl_mode == "manual_teleop":
		var rs: Dictionary = diag.get("robot_state", {})
		var rc: Dictionary = diag.get("robot_config", {})
		var spd_in := absf(float(rs.get("v_in_s", 0.0)))
		var has_pick := bool(rc.get("has_pickup", true))
		if has_pick:
			var lift_mm := float(rs.get("lift_height_m", 0.0)) * 1000.0
			var gate_open := float(rs.get("gate_open", 0.0)) > 0.5
			var red_c := bool(rs.get("red_tire_carried", false))
			var blue_c := bool(rs.get("blue_tire_carried", false))
			var carry_txt := "None"
			if red_c and blue_c:
				carry_txt = "Red+Blue"
			elif red_c:
				carry_txt = "Red"
			elif blue_c:
				carry_txt = "Blue"
			live_mode_pill_label.text = "MANUAL DRIVE | %.1f in/s | Lift: %.0f mm (Q/E) | Gate: %s (F) | Carry: %s | Space: Brake" % [
				spd_in, lift_mm, "OPEN" if gate_open else "CLOSED", carry_txt
			]
			live_mode_pill.add_theme_stylebox_override(
				"panel",
				HudThemeHelpers.make_panel_style(Color(0.05, 0.08, 0.13, 0.90), HudThemeHelpers.COL_AMBER if gate_open else HudThemeHelpers.COL_EMERALD, 8, 1, 12, 4)
			)
		else:
			live_mode_pill_label.text = "MANUAL DRIVE | %.1f in/s | WASD/Arrows Steer | Space: Brake" % spd_in
			live_mode_pill.add_theme_stylebox_override(
				"panel",
				HudThemeHelpers.make_panel_style(Color(0.05, 0.08, 0.13, 0.90), HudThemeHelpers.COL_EMERALD, 8, 1, 12, 4)
			)
		live_mode_pill.visible = true
	elif cam_mode == "onboard":
		var rs_fpv: Dictionary = diag.get("robot_state", {})
		var cr_fpv_raw: Variant = diag.get("camera_read", {})
		var cr_fpv: Dictionary = cr_fpv_raw as Dictionary if cr_fpv_raw is Dictionary else {}
		var spd_fpv := absf(float(rs_fpv.get("v_in_s", 0.0)))
		var laps_fpv := int(diag.get("laps", 0))
		var tag_vis := bool(cr_fpv.get("tag_visible", false))
		var tag_id := int(cr_fpv.get("tag_id", 0))
		var tag_rng := float(cr_fpv.get("tag_range_in", -1.0))
		var tag_txt := "ID #%d (%.1f in)" % [tag_id, tag_rng] if (tag_vis and tag_id > 0) else "--"
		live_mode_pill_label.text = "ONBOARD FPV (+4.5 in, 90 deg FOV) | %.1f in/s | Tag: %s | Laps: %d/3 | 1/2/4 Cam" % [
			spd_fpv, tag_txt, laps_fpv
		]
		live_mode_pill.add_theme_stylebox_override(
			"panel",
			HudThemeHelpers.make_panel_style(Color(0.05, 0.08, 0.13, 0.90), HudThemeHelpers.COL_EMERALD if tag_vis else HudThemeHelpers.COL_CYAN, 8, 1, 12, 4)
		)
		live_mode_pill.visible = true
	else:
		live_mode_pill.visible = false


func build_status_toast(root: Control, refs: Dictionary) -> void:
	var status_toast := PanelContainer.new()
	status_toast.name = "StatusToast"
	status_toast.anchor_left = 0.5
	status_toast.anchor_right = 0.5
	status_toast.anchor_top = 0.0
	status_toast.anchor_bottom = 0.0
	status_toast.offset_left = -260.0
	status_toast.offset_right = 260.0
	status_toast.offset_top = 56.0
	status_toast.offset_bottom = 90.0
	status_toast.visible = false
	status_toast.mouse_filter = Control.MOUSE_FILTER_IGNORE
	root.add_child(status_toast)
	refs["status_toast"] = status_toast

	var status_toast_label := HudThemeHelpers.make_label("", HudThemeHelpers.COL_TEXT, 12)
	status_toast_label.horizontal_alignment = HORIZONTAL_ALIGNMENT_CENTER
	status_toast_label.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	status_toast.add_child(status_toast_label)
	refs["status_toast_label"] = status_toast_label


func build_help_modal(root: Control, refs: Dictionary) -> void:
	var help_modal := ColorRect.new()
	help_modal.name = "HelpModalOverlay"
	help_modal.set_anchors_preset(Control.PRESET_FULL_RECT)
	help_modal.color = Color(0.02, 0.04, 0.08, 0.72)
	help_modal.visible = false
	help_modal.mouse_filter = Control.MOUSE_FILTER_STOP
	help_modal.gui_input.connect(func(ev: InputEvent) -> void:
		if ev is InputEventMouseButton and (ev as InputEventMouseButton).pressed and (ev as InputEventMouseButton).button_index == MOUSE_BUTTON_LEFT:
			var cb: Variant = refs.get("set_help_modal_visible")
			if cb is Callable:
				(cb as Callable).call(false)
	)
	root.add_child(help_modal)
	refs["help_modal"] = help_modal

	var center := CenterContainer.new()
	center.set_anchors_preset(Control.PRESET_FULL_RECT)
	center.mouse_filter = Control.MOUSE_FILTER_IGNORE
	help_modal.add_child(center)

	var card := PanelContainer.new()
	card.name = "HelpModalCard"
	card.custom_minimum_size = Vector2(560.0, 420.0)
	card.mouse_filter = Control.MOUSE_FILTER_STOP
	card.add_theme_stylebox_override(
		"panel",
		HudThemeHelpers.make_panel_style(Color(0.06, 0.09, 0.14, 0.98), HudThemeHelpers.COL_CYAN, 10, 2, 16, 14)
	)
	center.add_child(card)
	refs["help_modal_card"] = card

	var vb := VBoxContainer.new()
	vb.add_theme_constant_override("separation", 10)
	card.add_child(vb)

	var hdr := HBoxContainer.new()
	hdr.add_theme_constant_override("separation", 8)
	vb.add_child(hdr)

	var title := HudThemeHelpers.make_label("Arena Sim — Controls & GM2 V3.1 Quick Reference", HudThemeHelpers.COL_CYAN, 15)
	title.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	hdr.add_child(title)

	var close_btn := HudThemeHelpers.make_chip_button("Close (Esc)", "HelpModalCloseBtn", HudThemeHelpers.COL_CYAN, false)
	close_btn.pressed.connect(func() -> void:
		var cb: Variant = refs.get("set_help_modal_visible")
		if cb is Callable:
			(cb as Callable).call(false)
	)
	hdr.add_child(close_btn)

	var body := RichTextLabel.new()
	body.name = "HelpModalBody"
	body.bbcode_enabled = true
	body.fit_content = false
	body.scroll_active = true
	body.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	body.size_flags_vertical = Control.SIZE_EXPAND_FILL
	body.add_theme_font_size_override("normal_font_size", 12)
	body.add_theme_color_override("default_color", HudThemeHelpers.COL_TEXT)
	body.text = (
		"[color=#38bdf8][b]Cameras & Navigation[/b][/color]\n"
		+ "• [b]1[/b] Pit-Wall Orbit   [b]2[/b] Chase   [b]3[/b] Onboard FPV (+4.5 in, 90 deg FOV, AprilTag lock)   [b]4[/b] Workshop Walk   [b]I[/b] PiP FPV   [b]M[/b] 2D Minimap\n"
		+ "• Drag to orbit/pan, scroll to zoom, [b]0 / Home[/b] re-center camera; in Walk use [b]WASD[/b], [b]Shift[/b] sprint, [b]C[/b] crouch, [b]V[/b] 1P/3P.\n\n"
		+ "[color=#38bdf8][b]Match, Speed, Replay, Demos & Seed Shortcuts[/b][/color]\n"
		+ "• [b]P[/b] Pause/Resume   [b]. / Shift+.[/b] Step +0.1s / 1 tick   [b]R[/b] Reset   [b]+ / -[/b] Speed (0.5x-8x)   [b][ / ][/b] Eval seed   [b]U[/b] Audio   [b]? / H[/b] Help\n"
		+ "• [b]Replay[/b] (in World & Run): scrub 20 Hz recorded match frames, jump between gray-wall/plush contact events, press [b]K[/b] to Fork Live, and restore live state with [b]Esc[/b].\n"
		+ "• Shareable URLs auto-sync in the browser bar; try [b]?demo=compact_8_5_round[/b] or [b]Copy Link[/b] in World & Run.\n\n"
		+ "[color=#38bdf8][b]Manual Drive, Gamepad & Build Mode[/b][/color]\n"
		+ "• Drive ([b]Drive[/b] preset): [b]WASD[/b] / Arrows steer, [b]Q / E[/b] fork lift, [b]F[/b] 54 mm retention gate, [b]Space[/b] brake; Gamepad dual sticks + triggers lift, [b]A[/b] gate, [b]B[/b] brake.\n"
		+ "• Build Mode ([b]B[/b]): Click/drag, [b]Tab[/b] select, [b]Arrows[/b] nudge 0.5/0.1 in, [b][ / ][/b] or [b]R[/b] rotate, [b]Ctrl+D[/b] dup, [b]Del[/b] del, [b]Ctrl+Z/Y[/b] undo/redo, [b]Esc[/b] close.\n\n"
		+ "[color=#38bdf8][b]GM2 V3.1 Scoring Model (390 Robot Points + 10 Off-Field Publicity = 400)[/b][/color]\n"
		+ "• [b]+25[/b] Enter course   [b]+10[/b] Green-flag start (-2 early)   [b]+100[/b] 3 laps <= 180 s   [b]+30[/b] Speed bonus < 165 s\n"
		+ "• [b]+25[/b] Red spare dropped in assigned Pit Box (+12 other)   [b]+40[/b] Blue tire acquired from assigned box (+20 other)\n"
		+ "• [b]+25[/b] School flag raised on final lap   [b]+15[/b] Final pit-box park (>75% overlap; 178 s auto-stop; instant abort on human disc)\n"
		+ "• [b]+15/lap (45 max)[/b] No gray course-wall contact   [b]+25/lap (75 max)[/b] No vehicle obstacle contact (clean laps = 120 pts!).\n\n"
		+ "[color=#93a6bc][i]Personal hobby & learning project (AI-assisted synthetic 120 Hz Jolt & MuJoCo 4.1.0 WASM simulation — not physically measured or competition-qualified hardware).[/i][/color]"
	)
	vb.add_child(body)


func build_mobile_touch_hud(root: Control, refs: Dictionary, call_main: Callable) -> void:
	var mobile_touch_hud := Control.new()
	mobile_touch_hud.name = "MobileTouchHud"
	mobile_touch_hud.set_anchors_preset(Control.PRESET_FULL_RECT)
	mobile_touch_hud.mouse_filter = Control.MOUSE_FILTER_IGNORE
	mobile_touch_hud.visible = false
	root.add_child(mobile_touch_hud)
	refs["mobile_touch_hud"] = mobile_touch_hud

	if not refs.has("touch_dpad_held"):
		refs["touch_dpad_held"] = {"up": false, "down": false, "left": false, "right": false}
	if not refs.has("touch_joystick_vec"):
		refs["touch_joystick_vec"] = Vector2.ZERO
	if not refs.has("touch_lift_dir"):
		refs["touch_lift_dir"] = 0
	if not refs.has("touch_gate_toggle_queued"):
		refs["touch_gate_toggle_queued"] = false

	# Left D-Pad / Virtual Drive & Walk Pad
	var mobile_dpad_panel := PanelContainer.new()
	mobile_dpad_panel.name = "MobileDpadPanel"
	mobile_dpad_panel.anchor_left = 0.0
	mobile_dpad_panel.anchor_right = 0.0
	mobile_dpad_panel.anchor_top = 1.0
	mobile_dpad_panel.anchor_bottom = 1.0
	mobile_dpad_panel.mouse_filter = Control.MOUSE_FILTER_STOP
	mobile_dpad_panel.add_theme_stylebox_override(
		"panel",
		HudThemeHelpers.make_panel_style(Color(0.06, 0.09, 0.13, 0.72), HudThemeHelpers.COL_BORDER, 14, 1, 8, 8)
	)
	mobile_touch_hud.add_child(mobile_dpad_panel)
	refs["mobile_dpad_panel"] = mobile_dpad_panel

	var mobile_dpad_grid := GridContainer.new()
	mobile_dpad_grid.columns = 3
	mobile_dpad_panel.add_child(mobile_dpad_grid)
	refs["mobile_dpad_grid"] = mobile_dpad_grid

	var dpad_layout := [
		["", ""], ["^", "up"], ["", ""],
		["<", "left"], ["*", "center"], [">", "right"],
		["", ""], ["v", "down"], ["", ""],
	]
	var mobile_dpad_cells: Array[Control] = []
	var mobile_dpad_buttons: Array[Button] = []
	for cell_spec in dpad_layout:
		var lbl := str(cell_spec[0])
		var dir_key := str(cell_spec[1])
		if lbl.is_empty():
			var spacer := Control.new()
			spacer.mouse_filter = Control.MOUSE_FILTER_IGNORE
			mobile_dpad_grid.add_child(spacer)
			mobile_dpad_cells.append(spacer)
		elif dir_key == "center":
			var pad := ColorRect.new()
			pad.name = "TouchJoystickCenter"
			pad.color = Color(0.14, 0.22, 0.30, 0.75)
			pad.gui_input.connect(func(ev: InputEvent) -> void:
				_on_touch_joystick_gui_input(ev, refs)
			)
			mobile_dpad_grid.add_child(pad)
			mobile_dpad_cells.append(pad)
		else:
			var dbtn := HudThemeHelpers.make_chip_button(lbl, "TouchDir_%s" % dir_key, HudThemeHelpers.COL_CYAN, false)
			dbtn.button_down.connect(func() -> void:
				var held: Dictionary = refs.get("touch_dpad_held", {}) as Dictionary
				held[dir_key] = true
			)
			dbtn.button_up.connect(func() -> void:
				var held: Dictionary = refs.get("touch_dpad_held", {}) as Dictionary
				held[dir_key] = false
			)
			mobile_dpad_grid.add_child(dbtn)
			mobile_dpad_cells.append(dbtn)
			mobile_dpad_buttons.append(dbtn)
	refs["mobile_dpad_cells"] = mobile_dpad_cells
	refs["mobile_dpad_buttons"] = mobile_dpad_buttons

	# Right Action Pad (Lift Up/Down, Gate Toggle, Camera Switch, Pause)
	var mobile_act_panel := PanelContainer.new()
	mobile_act_panel.name = "MobileActionPanel"
	mobile_act_panel.anchor_left = 1.0
	mobile_act_panel.anchor_right = 1.0
	mobile_act_panel.anchor_top = 1.0
	mobile_act_panel.anchor_bottom = 1.0
	mobile_act_panel.mouse_filter = Control.MOUSE_FILTER_STOP
	mobile_act_panel.add_theme_stylebox_override(
		"panel",
		HudThemeHelpers.make_panel_style(Color(0.06, 0.09, 0.13, 0.72), HudThemeHelpers.COL_BORDER, 14, 1, 8, 8)
	)
	mobile_touch_hud.add_child(mobile_act_panel)
	refs["mobile_act_panel"] = mobile_act_panel

	var mobile_act_grid := GridContainer.new()
	mobile_act_grid.columns = 2
	mobile_act_panel.add_child(mobile_act_grid)
	refs["mobile_act_grid"] = mobile_act_grid

	var mobile_act_buttons: Array[Button] = []
	var btn_lift_up := HudThemeHelpers.make_chip_button("Lift Up", "TouchLiftUpBtn", HudThemeHelpers.COL_EMERALD, false)
	btn_lift_up.button_down.connect(func() -> void: refs["touch_lift_dir"] = 1)
	btn_lift_up.button_up.connect(func() -> void:
		if int(refs.get("touch_lift_dir", 0)) == 1:
			refs["touch_lift_dir"] = 0
	)
	mobile_act_grid.add_child(btn_lift_up)
	mobile_act_buttons.append(btn_lift_up)

	var btn_lift_dn := HudThemeHelpers.make_chip_button("Lift Dn", "TouchLiftDnBtn", HudThemeHelpers.COL_AMBER, false)
	btn_lift_dn.button_down.connect(func() -> void: refs["touch_lift_dir"] = -1)
	btn_lift_dn.button_up.connect(func() -> void:
		if int(refs.get("touch_lift_dir", 0)) == -1:
			refs["touch_lift_dir"] = 0
	)
	mobile_act_grid.add_child(btn_lift_dn)
	mobile_act_buttons.append(btn_lift_dn)

	var btn_gate := HudThemeHelpers.make_chip_button("Gate", "TouchGateBtn", HudThemeHelpers.COL_CYAN, false)
	btn_gate.pressed.connect(func() -> void: refs["touch_gate_toggle_queued"] = true)
	mobile_act_grid.add_child(btn_gate)
	mobile_act_buttons.append(btn_gate)

	var btn_cam := HudThemeHelpers.make_chip_button("Cam", "TouchCamBtn", HudThemeHelpers.COL_BORDER, false)
	btn_cam.pressed.connect(func() -> void:
		var order := CameraRig.VALID_MODES
		var ld: Dictionary = refs.get("last_diag", {}) as Dictionary
		var cur := str(ld.get("camera_mode", "orbit"))
		var idx := order.find(cur)
		var next_mode := order[(idx + 1) % order.size()]
		call_main.call("set_camera_mode", [next_mode])
	)
	mobile_act_grid.add_child(btn_cam)
	mobile_act_buttons.append(btn_cam)

	var mobile_btn_pause := HudThemeHelpers.make_chip_button("Pause", "TouchPauseBtn", HudThemeHelpers.COL_AMBER, false)
	mobile_btn_pause.pressed.connect(func() -> void:
		var ld: Dictionary = refs.get("last_diag", {}) as Dictionary
		call_main.call("set_paused", [not bool(ld.get("paused", false))])
	)
	mobile_act_grid.add_child(mobile_btn_pause)
	mobile_act_buttons.append(mobile_btn_pause)
	refs["mobile_btn_pause"] = mobile_btn_pause

	var mobile_btn_help := HudThemeHelpers.make_chip_button("? Help", "TouchHelpBtn", HudThemeHelpers.COL_CYAN, false)
	mobile_btn_help.pressed.connect(func() -> void:
		var cb: Variant = refs.get("toggle_help_modal")
		if cb is Callable:
			(cb as Callable).call()
	)
	mobile_act_grid.add_child(mobile_btn_help)
	mobile_act_buttons.append(mobile_btn_help)
	refs["mobile_btn_help"] = mobile_btn_help
	refs["mobile_act_buttons"] = mobile_act_buttons


func refresh_top_bar(diag: Dictionary, refs: Dictionary) -> void:
	var t_s := float(diag.get("sim_time_s", 0.0))
	var phase := str(diag.get("phase", "WAIT_START"))
	var stop_reason := str(diag.get("stop_reason", ""))
	var score: Dictionary = diag.get("score_breakdown", {})
	var park_ov := float(score.get("park_overlap_frac", 0.0))
	var phase_disp := phase
	if phase == "STOPPED" and not stop_reason.is_empty():
		phase_disp = "%s(%s)" % [phase, stop_reason]
	elif phase == "PARK" and park_ov > 0.005:
		phase_disp = "PARK (%d%%)" % int(roundf(park_ov * 100.0))
	var laps := int(diag.get("laps", 0))
	var total_pts := int(score.get("total_pts", 0))
	var ekf_err: Dictionary = diag.get("ekf_errors", {})
	var rms := float(ekf_err.get("rms_position_error_in", 0.0))
	var wid := str(diag.get("world_id", ""))
	var opreset := str(diag.get("obstacle_preset", "single_plush"))
	var preset_short := "Single Plush" if opreset == "single_plush" else ("4-Pack Box" if opreset == "guide_4pack" else "Catalog")
	var box_num := int(diag.get("assigned_box", 1))
	var wc_arr: Array = score.get("wall_contacts", [0, 0, 0])
	var vc_arr: Array = score.get("vehicle_contacts", [0, 0, 0])
	var w_laps := 0
	var v_laps := 0
	for c in wc_arr:
		if int(c) > 0:
			w_laps += 1
	for c in vc_arr:
		if int(c) > 0:
			v_laps += 1
	var is_exp := bool(diag.get("experimental_placeholder", false))
	var exp_tag := " [PLACEHOLDER]" if is_exp else ""
	var recov_count := int(diag.get("stall_recoveries", 0))
	var recov_tag := " | Recov %d" % recov_count if recov_count > 0 else ""
	var recov_active_tag := " [RECOVERING]" if not str(diag.get("recovery_phase", "")).is_empty() else ""
	var pause_tag := " [PAUSED]" if bool(diag.get("paused", false)) else ""

	var lbl_top_status := refs.get("lbl_top_status") as Label
	if lbl_top_status != null:
		if bool(refs.get("compact_top_bar", false)):
			var short_wid := wid.trim_prefix("world-").replace("-adv-align", "").replace("-adv-", "-").replace("-align", "")
			var short_phase := phase_disp.replace("WAIT_START", "READY")
			lbl_top_status.text = "%s | %.1fs | %s | L%d | %d/390%s" % [
				short_wid, t_s, short_phase, laps, total_pts, " [P]" if bool(diag.get("paused", false)) else ""
			]
		else:
			lbl_top_status.text = "%s%s (%s) | t=%.1fs | %s | L%d/3 | Box #%d | %d/390 pts | W:%d V:%d | EKF %.2fin%s%s%s" % [
				wid, exp_tag, preset_short, t_s, phase_disp, laps, box_num, total_pts, w_laps, v_laps, rms, recov_tag, recov_active_tag, pause_tag
			]

	var last_hud_phase := str(refs.get("last_hud_phase", ""))
	if phase != last_hud_phase:
		if phase == "WAIT_START" and (last_hud_phase in ["DONE", "STOPPED"]):
			var toast_cb: Variant = refs.get("show_toast")
			if toast_cb is Callable:
				(toast_cb as Callable).call("", false)
		refs["last_hud_phase"] = phase

	var btn_top_pause := refs.get("btn_top_pause") as Button
	if btn_top_pause != null:
		var paused := bool(diag.get("paused", false))
		btn_top_pause.text = "Resume" if paused else "Pause"
		HudThemeHelpers.style_chip_button(btn_top_pause, HudThemeHelpers.COL_RED if paused else HudThemeHelpers.COL_AMBER, paused)
	var btn_top_speed := refs.get("btn_top_speed") as Button
	if btn_top_speed != null:
		var top_spd := float(diag.get("sim_speed", 1.0))
		btn_top_speed.text = ("%.1fx" % top_spd) if top_spd < 1.0 else ("%dx" % int(roundf(top_spd)))
		var boosted := not is_equal_approx(top_spd, 1.0)
		HudThemeHelpers.style_chip_button(btn_top_speed, HudThemeHelpers.COL_CYAN if boosted else HudThemeHelpers.COL_BORDER, boosted)
	var btn_top_camera := refs.get("btn_top_camera") as Button
	if btn_top_camera != null:
		var top_cam := str(diag.get("camera_mode", "orbit"))
		var cam_short := "Orbit"
		match top_cam:
			"chase":
				cam_short = "Chase"
			"onboard":
				cam_short = "FPV"
			"walk":
				cam_short = "Walk"
		btn_top_camera.text = "Cam: %s" % cam_short
		HudThemeHelpers.style_chip_button(btn_top_camera, HudThemeHelpers.COL_CYAN if top_cam != "orbit" else HudThemeHelpers.COL_BORDER, false)

	var btn_top_audio := refs.get("btn_top_audio") as Button
	if btn_top_audio != null:
		var a_on := bool(diag.get("audio_enabled", false))
		btn_top_audio.text = "Audio: ON" if a_on else "Audio: OFF"
		HudThemeHelpers.style_chip_button(btn_top_audio, HudThemeHelpers.COL_EMERALD if a_on else HudThemeHelpers.COL_BORDER, a_on)

	var gates: Dictionary = diag.get("gates", {})
	var box_pass := bool(gates.get("sizing_box_pass", true))
	var gap_pass := bool(gates.get("motor_gap_pass", false))
	var lbl_gate_10in_top := refs.get("lbl_gate_10in_top") as Label
	if lbl_gate_10in_top != null:
		lbl_gate_10in_top.text = "10in:%s" % ("PASS" if box_pass else "FAIL")
		lbl_gate_10in_top.add_theme_color_override("font_color", HudThemeHelpers.COL_EMERALD if box_pass else HudThemeHelpers.COL_RED)
	var lbl_gate_gap_top := refs.get("lbl_gate_gap_top") as Label
	if lbl_gate_gap_top != null:
		lbl_gate_gap_top.text = "Gap:%s" % ("PASS" if gap_pass else "FAIL")
		lbl_gate_gap_top.add_theme_color_override("font_color", HudThemeHelpers.COL_EMERALD if gap_pass else HudThemeHelpers.COL_RED)


func process_tick(delta: float, main: Node, refs: Dictionary, call_main: Callable) -> void:
	var real_dt := clampf(delta / maxf(0.01, Engine.time_scale), 0.0, 0.1)
	if bool(refs.get("exploded_anim_playing", false)) and main != null:
		var ld: Dictionary = refs.get("last_diag", {}) as Dictionary
		var cur := float(ld.get("exploded_factor", 0.0))
		var anim_dir := float(refs.get("exploded_anim_dir", 1.0))
		var nxt := cur + anim_dir * real_dt * 0.75
		if nxt >= 1.0:
			nxt = 1.0
			refs["exploded_anim_playing"] = false
		elif nxt <= 0.0:
			nxt = 0.0
			refs["exploded_anim_playing"] = false
		call_main.call("set_exploded_factor", [nxt])

	var status_toast := refs.get("status_toast") as PanelContainer
	var toast_rem := float(refs.get("toast_remaining_s", 0.0))
	if status_toast != null and status_toast.visible and toast_rem > 0.0:
		toast_rem = maxf(0.0, toast_rem - real_dt)
		refs["toast_remaining_s"] = toast_rem
		if toast_rem <= 0.0:
			status_toast.visible = false
			status_toast.modulate.a = 1.0
		elif toast_rem < TOAST_FADE_S:
			status_toast.modulate.a = clampf(toast_rem / TOAST_FADE_S, 0.0, 1.0)
		else:
			status_toast.modulate.a = 1.0

	var pip_fpv_panel := refs.get("pip_fpv_panel") as PanelContainer
	var pip_fpv_viewport := refs.get("pip_fpv_viewport") as SubViewport
	if pip_fpv_panel != null and pip_fpv_panel.visible and pip_fpv_viewport != null:
		var accum := float(refs.get("pip_refresh_accum", 0.0)) + real_dt
		if accum >= PIP_REFRESH_INTERVAL_S:
			accum = 0.0
			sync_pip_fpv_camera_and_render(main, refs)
		refs["pip_refresh_accum"] = accum


func set_active_drawer(owner_node: Node, drawer_id: String, refs: Dictionary) -> Dictionary:
	var drawer_pages: Dictionary = refs.get("drawer_pages", {}) as Dictionary
	var clean := drawer_id.strip_edges().to_lower()
	if not clean.is_empty() and not drawer_pages.has(clean):
		return {"valid": false, "changed": false}
	var prev_drawer := str(refs.get("active_drawer", ""))
	var changed := (prev_drawer != clean)
	refs["active_drawer"] = clean
	var side_drawer := refs.get("side_drawer") as PanelContainer
	if side_drawer != null:
		side_drawer.visible = not clean.is_empty()
	for did in drawer_pages.keys():
		var page := drawer_pages[did] as Control
		if page != null:
			page.visible = (str(did) == clean)
	var drawer_scroll := refs.get("drawer_scroll") as ScrollContainer
	if changed and drawer_scroll != null:
		drawer_scroll.scroll_vertical = 0
		drawer_scroll.scroll_horizontal = 0
	var drawer_tab_buttons: Dictionary = refs.get("drawer_tab_buttons", {}) as Dictionary
	for did in drawer_tab_buttons.keys():
		var btn := drawer_tab_buttons[did] as Button
		if btn != null:
			var active := (str(did) == clean)
			HudThemeHelpers.style_chip_button(btn, HudThemeHelpers.COL_CYAN if active else HudThemeHelpers.COL_BORDER, active)
	var btn_top_drawer_toggle := refs.get("btn_top_drawer_toggle") as Button
	if btn_top_drawer_toggle != null:
		btn_top_drawer_toggle.text = "Close Panel" if not clean.is_empty() else "Pit-Wall Panel"
	sync_touch_visibility(owner_node, refs)
	sync_center_overlay_bounds(owner_node, refs)
	sync_top_bar_layout_bounds(refs)
	return {"valid": true, "changed": changed, "active_drawer": clean}


func set_active_preset_highlight(preset_id: String, refs: Dictionary) -> void:
	refs["active_preset"] = preset_id
	var preset_buttons: Dictionary = refs.get("preset_buttons", {}) as Dictionary
	for pid in preset_buttons.keys():
		var btn := preset_buttons[pid] as Button
		if btn != null:
			var is_cur := (str(pid) == preset_id)
			HudThemeHelpers.style_chip_button(btn, HudThemeHelpers.COL_EMERALD if is_cur else HudThemeHelpers.COL_BORDER, is_cur)


func show_toast(owner_node: Node, message: String, is_error: bool, duration_s: float, refs: Dictionary) -> void:
	var status_toast := refs.get("status_toast") as PanelContainer
	var status_toast_label := refs.get("status_toast_label") as Label
	if status_toast == null or status_toast_label == null:
		return
	var clean_msg := ""
	if not message.is_empty():
		clean_msg = HardwareBridge.sanitize_echo_token(message, 241)
		if clean_msg.length() > 240:
			clean_msg = clean_msg.substr(0, 237) + "..."
	status_toast_label.text = clean_msg
	var show_it := not clean_msg.is_empty()
	status_toast.visible = show_it
	status_toast.modulate.a = 1.0
	if show_it:
		refs["toast_remaining_s"] = duration_s if duration_s > 0.0 else (TOAST_ERROR_DURATION_S if is_error else TOAST_DEFAULT_DURATION_S)
	else:
		refs["toast_remaining_s"] = 0.0
	var accent := HudThemeHelpers.COL_RED if is_error else HudThemeHelpers.COL_EMERALD
	status_toast.add_theme_stylebox_override(
		"panel",
		HudThemeHelpers.make_panel_style(Color(0.06, 0.09, 0.14, 0.96), accent, 6, 2, 10, 6)
	)
	status_toast_label.add_theme_color_override("font_color", Color(1.0, 0.85, 0.85) if is_error else Color(0.86, 1.0, 0.90))
	sync_center_overlay_bounds(owner_node, refs)


func hide_toast(refs: Dictionary) -> void:
	refs["toast_remaining_s"] = 0.0
	var status_toast := refs.get("status_toast") as PanelContainer
	if status_toast != null:
		status_toast.visible = false
		status_toast.modulate.a = 1.0


func set_help_modal_visible(vis: bool, refs: Dictionary) -> void:
	var help_modal := refs.get("help_modal") as ColorRect
	if help_modal != null:
		help_modal.visible = vis
	var btn_top_help := refs.get("btn_top_help") as Button
	if btn_top_help != null:
		HudThemeHelpers.style_chip_button(btn_top_help, HudThemeHelpers.COL_CYAN if vis else HudThemeHelpers.COL_BORDER, vis)
	var mobile_btn_help := refs.get("mobile_btn_help") as Button
	if mobile_btn_help != null:
		HudThemeHelpers.style_chip_button(mobile_btn_help, HudThemeHelpers.COL_CYAN, vis)


func is_help_modal_visible(refs: Dictionary) -> bool:
	var help_modal := refs.get("help_modal") as ColorRect
	return help_modal != null and help_modal.visible


static func compute_responsive_content_scale(
	css_size: Vector2,
	base_size: Vector2 = Vector2(1280.0, 720.0)
) -> float:
	if css_size.x <= 0.0 or css_size.y <= 0.0 or base_size.x <= 0.0 or base_size.y <= 0.0:
		return 1.0
	var is_portrait := css_size.y > css_size.x
	var is_narrow := css_size.x < 1024.0 or css_size.y < 600.0
	if not is_portrait and not is_narrow:
		return 1.0
	var base_aspect := base_size.x / base_size.y
	var win_aspect := css_size.x / css_size.y
	var unscaled_w := (base_size.y * win_aspect) if (win_aspect >= base_aspect) else base_size.x
	var target_w := maxf(css_size.x, 360.0)
	return clampf(unscaled_w / target_w, 1.0, 4.0)


func query_css_viewport_size() -> Vector2:
	if OS.has_feature("web"):
		var w_val: Variant = JavaScriptBridge.eval(
			"Number((document.getElementById('canvas') && document.getElementById('canvas').clientWidth) || window.innerWidth || 0)"
		)
		var h_val: Variant = JavaScriptBridge.eval(
			"Number((document.getElementById('canvas') && document.getElementById('canvas').clientHeight) || window.innerHeight || 0)"
		)
		var cw := float(w_val) if (typeof(w_val) == TYPE_INT or typeof(w_val) == TYPE_FLOAT) else 0.0
		var ch := float(h_val) if (typeof(h_val) == TYPE_INT or typeof(h_val) == TYPE_FLOAT) else 0.0
		if cw > 0.0 and ch > 0.0:
			return Vector2(cw, ch)
	var win_sz := Vector2(DisplayServer.window_get_size())
	var scr_scale := maxf(1.0, DisplayServer.screen_get_scale())
	if win_sz.x > 0.0 and win_sz.y > 0.0:
		return win_sz / scr_scale
	return Vector2.ZERO


func sync_root_content_scale(owner_node: Node) -> void:
	if owner_node == null or not owner_node.is_inside_tree():
		return
	var tree := owner_node.get_tree()
	if tree == null or tree.root == null:
		return
	if owner_node.get_viewport() != tree.root:
		return
	var css_sz := query_css_viewport_size()
	if css_sz.x <= 0.0 or css_sz.y <= 0.0:
		return
	var target_scale := compute_responsive_content_scale(css_sz)
	if absf(tree.root.content_scale_factor - target_scale) > 0.005:
		tree.root.content_scale_factor = target_scale


func detect_touch_platform(refs: Dictionary) -> void:
	refs["touch_auto_enabled"] = (
		DisplayServer.is_touchscreen_available()
		or OS.has_feature("mobile")
		or OS.has_feature("ios")
		or OS.has_feature("android")
		or OS.has_feature("web_ios")
		or OS.has_feature("web_android")
	)


func is_touch_enabled(refs: Dictionary) -> bool:
	var ov := int(refs.get("touch_override", -1))
	if ov == 1:
		return true
	if ov == 0:
		return false
	return bool(refs.get("touch_auto_enabled", false))


func should_hide_touch_for_drawer(vp: Vector2, refs: Dictionary) -> bool:
	if str(refs.get("active_drawer", "")).is_empty():
		return false
	return (vp.y > vp.x) or (vp.x < 960.0)


func clear_touch_inputs(refs: Dictionary) -> void:
	var held: Dictionary = refs.get("touch_dpad_held", {}) as Dictionary
	for k in held.keys():
		held[k] = false
	refs["touch_joystick_vec"] = Vector2.ZERO
	refs["touch_lift_dir"] = 0
	refs["touch_gate_toggle_queued"] = false


func sync_touch_visibility(owner_node: Node, refs: Dictionary, vp_override: Vector2 = Vector2.ZERO) -> void:
	var mobile_touch_hud := refs.get("mobile_touch_hud") as Control
	if mobile_touch_hud == null:
		return
	var vp := vp_override
	var last_layout_vp: Vector2 = refs.get("last_layout_vp", Vector2.ZERO) as Vector2
	if vp.x <= 0.0 or vp.y <= 0.0:
		if last_layout_vp.x > 0.0 and last_layout_vp.y > 0.0:
			vp = last_layout_vp
		elif owner_node != null and owner_node.is_inside_tree() and owner_node.get_viewport() != null:
			vp = owner_node.get_viewport().get_visible_rect().size
		else:
			vp = Vector2(1280.0, 720.0)
	var show_touch := is_touch_enabled(refs) and not should_hide_touch_for_drawer(vp, refs)
	if mobile_touch_hud.visible and not show_touch:
		clear_touch_inputs(refs)
	mobile_touch_hud.visible = show_touch


func get_virtual_drive_input(refs: Dictionary) -> Dictionary:
	var jv: Vector2 = refs.get("touch_joystick_vec", Vector2.ZERO) as Vector2
	var x := jv.x
	var y := jv.y
	var held: Dictionary = refs.get("touch_dpad_held", {"up": false, "down": false, "left": false, "right": false}) as Dictionary
	if absf(x) < 1e-4 and absf(y) < 1e-4:
		x = (1.0 if bool(held.get("right", false)) else 0.0) - (1.0 if bool(held.get("left", false)) else 0.0)
		y = (1.0 if bool(held.get("up", false)) else 0.0) - (1.0 if bool(held.get("down", false)) else 0.0)
	var gate_trig := bool(refs.get("touch_gate_toggle_queued", false))
	refs["touch_gate_toggle_queued"] = false
	return {
		"forward": clampf(y, -1.0, 1.0),
		"strafe": clampf(x, -1.0, 1.0),
		"turn": clampf(-x, -1.0, 1.0),
		"lift_dir": int(refs.get("touch_lift_dir", 0)),
		"gate_toggle": gate_trig,
	}


func _on_touch_joystick_gui_input(event: InputEvent, refs: Dictionary) -> void:
	if event is InputEventScreenTouch:
		var st := event as InputEventScreenTouch
		if not st.pressed:
			refs["touch_joystick_vec"] = Vector2.ZERO
		else:
			_update_touch_joystick_from_pos(st.position, refs)
	elif event is InputEventScreenDrag:
		var sd := event as InputEventScreenDrag
		_update_touch_joystick_from_pos(sd.position, refs)
	elif event is InputEventMouseButton:
		var mb := event as InputEventMouseButton
		if mb.button_index == MOUSE_BUTTON_LEFT and not mb.pressed:
			refs["touch_joystick_vec"] = Vector2.ZERO
		elif mb.button_index == MOUSE_BUTTON_LEFT and mb.pressed:
			_update_touch_joystick_from_pos(mb.position, refs)
	elif event is InputEventMouseMotion and Input.is_mouse_button_pressed(MOUSE_BUTTON_LEFT):
		var mm := event as InputEventMouseMotion
		_update_touch_joystick_from_pos(mm.position, refs)


func _update_touch_joystick_from_pos(local_pos: Vector2, refs: Dictionary) -> void:
	var mobile_dpad_panel := refs.get("mobile_dpad_panel") as PanelContainer
	var pad := mobile_dpad_panel.find_child("TouchJoystickCenter", true, false) as Control if mobile_dpad_panel != null else null
	if pad == null:
		return
	var half := pad.size * 0.5
	if half.x <= 1.0 or half.y <= 1.0:
		return
	var rel := Vector2(
		(local_pos.x - half.x) / half.x,
		(half.y - local_pos.y) / half.y
	)
	if rel.length() > 1.0:
		rel = rel.normalized()
	refs["touch_joystick_vec"] = rel


func apply_responsive_mobile_layout(owner_node: Node, refs: Dictionary, viewport_size: Vector2 = Vector2.ZERO) -> bool:
	var vp := viewport_size
	if vp.x <= 0.0 or vp.y <= 0.0:
		sync_root_content_scale(owner_node)
		if owner_node != null and owner_node.is_inside_tree() and owner_node.get_viewport() != null:
			vp = owner_node.get_viewport().get_visible_rect().size
		else:
			vp = Vector2(1280.0, 720.0)
	refs["last_layout_vp"] = vp

	var touch_enabled := is_touch_enabled(refs)
	sync_touch_visibility(owner_node, refs, vp)
	var portrait_or_narrow := (vp.y > vp.x) or (minf(vp.x, vp.y) > 0.0 and minf(vp.x, vp.y) < 700.0)
	var use_portrait := touch_enabled and portrait_or_narrow
	var use_compact := vp.x < 760.0

	var compact_init := bool(refs.get("compact_initialized", false))
	var prev_compact := bool(refs.get("compact_top_bar", false))
	if not compact_init or use_compact != prev_compact:
		refs["compact_initialized"] = true
		refs["compact_top_bar"] = use_compact
		var top_bar := refs.get("top_bar") as PanelContainer
		if top_bar != null:
			top_bar.add_theme_stylebox_override(
				"panel",
				HudThemeHelpers.make_panel_style(HudThemeHelpers.COL_BG_DARK, HudThemeHelpers.COL_BORDER, 8, 1, 6 if use_compact else 8, 4 if use_compact else 5)
			)
		var top_action_flow := refs.get("top_action_flow") as HFlowContainer
		if top_action_flow != null:
			top_action_flow.add_theme_constant_override("h_separation", 4 if use_compact else 6)
			top_action_flow.add_theme_constant_override("v_separation", 3 if use_compact else 4)
		var top_title_lbl := refs.get("top_title_lbl") as Label
		if top_title_lbl != null:
			top_title_lbl.add_theme_font_size_override("font_size", 12 if use_compact else 14)
		var lbl_top_status := refs.get("lbl_top_status") as Label
		if lbl_top_status != null:
			lbl_top_status.add_theme_font_size_override("font_size", 11 if use_compact else 13)
		for g_lbl in [refs.get("lbl_gate_10in_top"), refs.get("lbl_gate_gap_top")]:
			if g_lbl != null:
				(g_lbl as Label).add_theme_font_size_override("font_size", 11 if use_compact else 12)
		var top_bar_buttons: Array = refs.get("top_bar_buttons", []) as Array
		for tb_v in top_bar_buttons:
			var tb := tb_v as Button
			if tb != null:
				tb.set_meta("chip_compact", use_compact)
				tb.add_theme_font_size_override("font_size", 11 if use_compact else 12)
				var acc: Color = tb.get_meta("chip_accent", HudThemeHelpers.COL_BORDER) as Color if tb.has_meta("chip_accent") else HudThemeHelpers.COL_BORDER
				var fil: bool = bool(tb.get_meta("chip_filled", false)) if tb.has_meta("chip_filled") else false
				HudThemeHelpers.style_chip_button(tb, acc, fil)
		var bottom_prov_lbl := refs.get("bottom_prov_lbl") as Label
		if bottom_prov_lbl != null:
			bottom_prov_lbl.text = HudThemeHelpers.PROVENANCE_NOTICE_COMPACT if use_compact else HudThemeHelpers.PROVENANCE_NOTICE
			bottom_prov_lbl.add_theme_font_size_override("font_size", 10 if use_compact else 11)
		var btn_top_camera := refs.get("btn_top_camera") as Button
		if btn_top_camera != null:
			btn_top_camera.visible = not use_compact
		var btn_top_help := refs.get("btn_top_help") as Button
		if btn_top_help != null:
			btn_top_help.visible = not use_compact
		var ld: Dictionary = refs.get("last_diag", {}) as Dictionary
		if not ld.is_empty():
			refresh_top_bar(ld, refs)

	var bottom_keys_lbl := refs.get("bottom_keys_lbl") as Label
	if bottom_keys_lbl != null:
		bottom_keys_lbl.visible = not (use_compact or touch_enabled)

	var side_drawer := refs.get("side_drawer") as PanelContainer
	if side_drawer != null:
		var drawer_w := clampf(vp.x - 24.0, 280.0, 420.0)
		side_drawer.offset_left = -drawer_w - 12.0
		side_drawer.offset_right = -12.0
		if vp.y < 600.0:
			side_drawer.offset_bottom = -42.0
		else:
			side_drawer.offset_bottom = -46.0

	var help_modal_card := refs.get("help_modal_card") as PanelContainer
	if help_modal_card != null:
		var modal_w := minf(560.0, maxf(296.0, vp.x - 24.0))
		var modal_h := minf(420.0, maxf(260.0, vp.y - 88.0))
		help_modal_card.custom_minimum_size = Vector2(modal_w, modal_h)

	sync_center_overlay_bounds(owner_node, refs, vp)
	sync_top_bar_layout_bounds(refs)

	var layout_sig := "%s|%d|%d" % ["1" if use_portrait else "0", int(roundf(vp.x)), int(roundf(vp.y))]
	if bool(refs.get("layout_initialized", false)) and layout_sig == str(refs.get("last_layout_sig", "")):
		return bool(refs.get("portrait_layout_active", false))

	refs["layout_initialized"] = true
	refs["last_layout_sig"] = layout_sig
	refs["portrait_layout_active"] = use_portrait

	var mobile_dpad_panel := refs.get("mobile_dpad_panel") as PanelContainer
	var mobile_dpad_grid := refs.get("mobile_dpad_grid") as GridContainer
	var mobile_dpad_cells: Array = refs.get("mobile_dpad_cells", []) as Array
	var mobile_dpad_buttons: Array = refs.get("mobile_dpad_buttons", []) as Array
	var mobile_act_panel := refs.get("mobile_act_panel") as PanelContainer
	var mobile_act_grid := refs.get("mobile_act_grid") as GridContainer
	var mobile_act_buttons: Array = refs.get("mobile_act_buttons", []) as Array

	if use_portrait:
		var margin_x := 10.0 if vp.x < 405.0 else 12.0
		var panel_w := minf(176.0, floorf(vp.x * 0.44))
		var panel_pad := 6 if vp.x < 410.0 else 7
		var dpad_sep := 4
		var dpad_cell := maxf(44.0, floorf((panel_w - 2.0 * float(panel_pad) - 2.0 * float(dpad_sep)) / 3.0))
		var dpad_span := 3.0 * dpad_cell + 2.0 * float(dpad_sep) + 2.0 * float(panel_pad)
		var eff_dpad_w := maxf(panel_w, dpad_span)
		var panel_bottom := -44.0

		if mobile_dpad_panel != null:
			mobile_dpad_panel.add_theme_stylebox_override(
				"panel",
				HudThemeHelpers.make_panel_style(Color(0.06, 0.09, 0.13, 0.72), HudThemeHelpers.COL_BORDER, 14, 1, panel_pad, panel_pad)
			)
			mobile_dpad_panel.offset_left = margin_x
			mobile_dpad_panel.offset_right = margin_x + eff_dpad_w
			mobile_dpad_panel.offset_top = panel_bottom - dpad_span
			mobile_dpad_panel.offset_bottom = panel_bottom
		if mobile_dpad_grid != null:
			mobile_dpad_grid.add_theme_constant_override("h_separation", dpad_sep)
			mobile_dpad_grid.add_theme_constant_override("v_separation", dpad_sep)
		for cell_v in mobile_dpad_cells:
			var cell := cell_v as Control
			if cell != null:
				cell.custom_minimum_size = Vector2(dpad_cell, dpad_cell)
		for dbtn_v in mobile_dpad_buttons:
			var dbtn := dbtn_v as Button
			if dbtn != null:
				dbtn.set_meta("chip_compact", true)
				dbtn.add_theme_font_size_override("font_size", 18)
				var d_acc: Color = dbtn.get_meta("chip_accent", HudThemeHelpers.COL_CYAN) as Color if dbtn.has_meta("chip_accent") else HudThemeHelpers.COL_CYAN
				var d_fil: bool = bool(dbtn.get_meta("chip_filled", false)) if dbtn.has_meta("chip_filled") else false
				HudThemeHelpers.style_chip_button(dbtn, d_acc, d_fil)

		var act_sep := 4
		var act_btn_w := floorf((panel_w - 2.0 * float(panel_pad) - float(act_sep)) * 0.5)
		var act_btn_h := clampf(floorf((dpad_span - 2.0 * float(panel_pad) - 2.0 * float(act_sep)) / 3.0), 44.0, 52.0)
		var act_h := 3.0 * act_btn_h + 2.0 * float(act_sep) + 2.0 * float(panel_pad)
		if mobile_act_panel != null:
			mobile_act_panel.add_theme_stylebox_override(
				"panel",
				HudThemeHelpers.make_panel_style(Color(0.06, 0.09, 0.13, 0.72), HudThemeHelpers.COL_BORDER, 14, 1, panel_pad, panel_pad)
			)
			mobile_act_panel.offset_left = -margin_x - panel_w
			mobile_act_panel.offset_right = -margin_x
			mobile_act_panel.offset_top = panel_bottom - act_h
			mobile_act_panel.offset_bottom = panel_bottom
		if mobile_act_grid != null:
			mobile_act_grid.add_theme_constant_override("h_separation", act_sep)
			mobile_act_grid.add_theme_constant_override("v_separation", act_sep)
		var act_font := 13 if vp.x < 405.0 else 14
		for abtn_v in mobile_act_buttons:
			var abtn := abtn_v as Button
			if abtn != null:
				abtn.set_meta("chip_compact", true)
				abtn.custom_minimum_size = Vector2(act_btn_w, act_btn_h)
				abtn.add_theme_font_size_override("font_size", act_font)
				var a_acc: Color = abtn.get_meta("chip_accent", HudThemeHelpers.COL_BORDER) as Color if abtn.has_meta("chip_accent") else HudThemeHelpers.COL_BORDER
				var a_fil: bool = bool(abtn.get_meta("chip_filled", false)) if abtn.has_meta("chip_filled") else false
				HudThemeHelpers.style_chip_button(abtn, a_acc, a_fil)
	else:
		if mobile_dpad_panel != null:
			mobile_dpad_panel.add_theme_stylebox_override(
				"panel",
				HudThemeHelpers.make_panel_style(Color(0.06, 0.09, 0.13, 0.72), HudThemeHelpers.COL_BORDER, 14, 1, 8, 8)
			)
			mobile_dpad_panel.offset_left = 16.0
			mobile_dpad_panel.offset_right = 186.0
			mobile_dpad_panel.offset_top = -222.0
			mobile_dpad_panel.offset_bottom = -52.0
		if mobile_dpad_grid != null:
			mobile_dpad_grid.add_theme_constant_override("h_separation", 4)
			mobile_dpad_grid.add_theme_constant_override("v_separation", 4)
		for cell_v in mobile_dpad_cells:
			var cell := cell_v as Control
			if cell != null:
				cell.custom_minimum_size = Vector2(48.0, 48.0)
		for dbtn_v in mobile_dpad_buttons:
			var dbtn := dbtn_v as Button
			if dbtn != null:
				dbtn.set_meta("chip_compact", false)
				dbtn.add_theme_font_size_override("font_size", 16)
				var d_acc: Color = dbtn.get_meta("chip_accent", HudThemeHelpers.COL_CYAN) as Color if dbtn.has_meta("chip_accent") else HudThemeHelpers.COL_CYAN
				var d_fil: bool = bool(dbtn.get_meta("chip_filled", false)) if dbtn.has_meta("chip_filled") else false
				HudThemeHelpers.style_chip_button(dbtn, d_acc, d_fil)

		if mobile_act_panel != null:
			mobile_act_panel.add_theme_stylebox_override(
				"panel",
				HudThemeHelpers.make_panel_style(Color(0.06, 0.09, 0.13, 0.72), HudThemeHelpers.COL_BORDER, 14, 1, 8, 8)
			)
			mobile_act_panel.offset_left = -228.0
			mobile_act_panel.offset_right = -16.0
			mobile_act_panel.offset_top = -200.0
			mobile_act_panel.offset_bottom = -52.0
		if mobile_act_grid != null:
			mobile_act_grid.add_theme_constant_override("h_separation", 6)
			mobile_act_grid.add_theme_constant_override("v_separation", 6)
		for abtn_v in mobile_act_buttons:
			var abtn := abtn_v as Button
			if abtn != null:
				abtn.set_meta("chip_compact", false)
				abtn.custom_minimum_size = Vector2(96.0, 42.0)
				abtn.add_theme_font_size_override("font_size", 13)
				var a_acc: Color = abtn.get_meta("chip_accent", HudThemeHelpers.COL_BORDER) as Color if abtn.has_meta("chip_accent") else HudThemeHelpers.COL_BORDER
				var a_fil: bool = bool(abtn.get_meta("chip_filled", false)) if abtn.has_meta("chip_filled") else false
				HudThemeHelpers.style_chip_button(abtn, a_acc, a_fil)

	return use_portrait


func sync_center_overlay_bounds(owner_node: Node, refs: Dictionary, viewport_size: Vector2 = Vector2.ZERO) -> void:
	var vp := viewport_size
	var last_layout_vp: Vector2 = refs.get("last_layout_vp", Vector2.ZERO) as Vector2
	if vp.x <= 0.0 or vp.y <= 0.0:
		if last_layout_vp.x > 0.0 and last_layout_vp.y > 0.0:
			vp = last_layout_vp
		elif owner_node != null and owner_node.is_inside_tree() and owner_node.get_viewport() != null:
			vp = owner_node.get_viewport().get_visible_rect().size
		else:
			vp = Vector2(1280.0, 720.0)
	var side_drawer := refs.get("side_drawer") as PanelContainer
	var drawer_open_desktop := (side_drawer != null and side_drawer.visible and vp.x >= 760.0)
	var avail_left := 12.0
	var avail_right := vp.x - 12.0
	if drawer_open_desktop:
		var drawer_w := clampf(vp.x - 24.0, 280.0, 420.0)
		avail_right = maxf(avail_left + 240.0, vp.x - drawer_w - 24.0)
	var avail_w := maxf(240.0, avail_right - avail_left)
	var center_shift := ((avail_left + avail_right) * 0.5) - (vp.x * 0.5)
	var pip_fpv_panel := refs.get("pip_fpv_panel") as PanelContainer
	if pip_fpv_panel != null:
		var pip_w := 268.0
		var pip_right_edge := avail_right
		pip_fpv_panel.offset_right = pip_right_edge - vp.x
		pip_fpv_panel.offset_left = pip_fpv_panel.offset_right - pip_w
	var status_toast := refs.get("status_toast") as PanelContainer
	if status_toast != null:
		var toast_half := minf(260.0, avail_w * 0.5)
		status_toast.offset_left = center_shift - toast_half
		status_toast.offset_right = center_shift + toast_half
	var bottom_right_limit := avail_right
	if pip_fpv_panel != null and pip_fpv_panel.visible and vp.x >= 760.0:
		bottom_right_limit = maxf(avail_left + 260.0, avail_right - 280.0)
	var bottom_w := maxf(240.0, bottom_right_limit - avail_left)
	var bottom_center_shift := ((avail_left + bottom_right_limit) * 0.5) - (vp.x * 0.5)
	var live_mode_pill := refs.get("live_mode_pill") as PanelContainer
	if live_mode_pill != null:
		var pill_half := minf(370.0, bottom_w * 0.5)
		live_mode_pill.offset_left = bottom_center_shift - pill_half
		live_mode_pill.offset_right = bottom_center_shift + pill_half
	var replay_bar := refs.get("replay_bar") as PanelContainer
	if replay_bar != null:
		var rep_half := minf(360.0, bottom_w * 0.5)
		replay_bar.offset_left = bottom_center_shift - rep_half
		replay_bar.offset_right = bottom_center_shift + rep_half


func sync_top_bar_layout_bounds(refs: Dictionary) -> void:
	var top_bar := refs.get("top_bar") as PanelContainer
	if top_bar == null:
		return
	var min_h := top_bar.get_combined_minimum_size().y
	if top_bar.get_child_count() > 0:
		var ch0 := top_bar.get_child(0) as Control
		if ch0 != null:
			min_h = maxf(min_h, ch0.get_combined_minimum_size().y + 12.0)
	var top_h := maxf(36.0, min_h)
	top_bar.offset_bottom = top_bar.offset_top + top_h
	var below_y := top_bar.offset_bottom + 8.0
	var side_drawer := refs.get("side_drawer") as PanelContainer
	if side_drawer != null:
		side_drawer.offset_top = below_y
	var status_toast := refs.get("status_toast") as PanelContainer
	if status_toast != null:
		status_toast.offset_top = below_y
		status_toast.offset_bottom = below_y + 34.0
