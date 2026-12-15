class_name HudWorldTab
extends RefCounted

## World & Run drawer tab builder and diagnostics presenter.

const CONTROLLER_DEFS: Array[Dictionary] = [
	{"id": "classical", "label": "Classical Planner"},
	{"id": "sensed_recovery", "label": "Sensed Recovery (ToF + Cam)"},
	{"id": "rl_single_plush_policy", "label": "RL CEM (Single Plush 3D-Safe, Synthetic)"},
	{"id": "rl_compact_8_5_policy", "label": "RL CEM (Compact 8.5\" Bidir, Synthetic)"},
	{"id": "rl_mlp_sensed_pico2_policy", "label": "RL MLP-6 (Sensed Pico 2, Synthetic)"},
	{"id": "rl_v2_policy", "label": "RL v2 (Legacy 2D; stalls 0/5, 10/390 in 120 Hz Jolt)"},
	{"id": "rl_v3_primary_policy", "label": "RL v3 (Legacy 2D; stalls 0/5, 10/390 in 120 Hz Jolt)"},
	{"id": "custom_rl_policy", "label": "Custom rl-policy/1"},
	{"id": "manual_teleop", "label": "Manual Teleop"},
]

const DIVIDER_LABELS := {
	"cad_1x1": "cad_1x1 (1.00 x 1.00 in)",
	"v3_1x2_on_edge_actual": "v3_1x2_on_edge_actual (0.75 x 1.50 in)",
	"v3_1x2_flat_actual": "v3_1x2_flat_actual (1.50 x 0.75 in)",
}

const SPEED_PRESETS: Array[float] = [0.5, 1.0, 2.0, 4.0, 8.0]

const CAMERA_MODES: Array[Dictionary] = [
	{"id": "orbit", "label": "1 Orbit"},
	{"id": "chase", "label": "2 Chase"},
	{"id": "onboard", "label": "3 Onboard"},
	{"id": "walk", "label": "4 Walk"},
]

const OVERLAY_DEFS: Array[Dictionary] = [
	{"id": "tof_rays", "label": "ToF Rays"},
	{"id": "camera_cone", "label": "Camera Cone"},
	{"id": "ekf_ghost", "label": "EKF Ghost"},
	{"id": "planned_path", "label": "Planned Path"},
	{"id": "driven_trail", "label": "Driven Trail"},
	{"id": "reference_ghost", "label": "Ref Ghost"},
	{"id": "sensed_map", "label": "Sensed Map"},
	{"id": "contact_heatmap", "label": "Contact Heatmap"},
	{"id": "clearance_gaps", "label": "Clearance Gaps"},
	{"id": "sizing_box", "label": "10 in Sizing Box"},
	{"id": "colliders", "label": "Jolt Colliders"},
]

const ORBIT_VIEWPOINT_DEFS: Array[Dictionary] = [
	{"id": "overview", "label": "Overview"},
	{"id": "pit_exchange", "label": "Pit Box"},
	{"id": "east_hairpin", "label": "Hairpin"},
	{"id": "start_box", "label": "Start"},
]

const LIGHTING_MOOD_DEFS: Array[Dictionary] = [
	{"id": "studio_bright", "label": "Studio Bright"},
	{"id": "pit_contrast", "label": "Pit Contrast"},
]

const OBSTACLE_PRESET_DEFS: Array[Dictionary] = [
	{"id": "single_plush", "label": "Single Plush Car (~5.0 x 4.2 in, GM2 photo est.)"},
	{"id": "guide_4pack", "label": "Build Guide p.11 Literal (8.55 x 8.2 in, 4-pack box)"},
	{"id": "world_default", "label": "World Catalog Default (legacy study parity)"},
]

const BATCH_DUEL_IDS: Array[String] = [
	"rl_compact_8_5_policy",
	"rl_mlp_sensed_pico2_policy",
	"sensed_recovery",
	"rl_single_plush_policy",
	"classical",
	"rl_v3_primary_policy",
	"custom_rl_policy",
]


func build(parent: Control, refs: Dictionary, call_main: Callable) -> void:
	var page := HudThemeHelpers.make_drawer_page(parent, "world", refs)

	# Experimental Placeholder Banner (enf-align & adv-small)
	var placeholder_banner := PanelContainer.new()
	placeholder_banner.name = "ExperimentalPlaceholderBanner"
	placeholder_banner.visible = false
	placeholder_banner.add_theme_stylebox_override(
		"panel",
		HudThemeHelpers.make_panel_style(Color(0.28, 0.14, 0.04, 0.96), HudThemeHelpers.COL_AMBER, 6, 2, 8, 6)
	)
	page.add_child(placeholder_banner)
	refs["placeholder_banner"] = placeholder_banner

	var placeholder_label := Label.new()
	placeholder_label.name = "ExperimentalPlaceholderLabel"
	placeholder_label.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	placeholder_label.custom_minimum_size = Vector2(40.0, 0.0)
	placeholder_label.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	placeholder_label.text = "Experimental placeholder — not an organizer ruling"
	placeholder_label.add_theme_color_override("font_color", Color(1.0, 0.92, 0.72))
	placeholder_label.add_theme_font_size_override("font_size", 12)
	placeholder_banner.add_child(placeholder_label)
	refs["placeholder_label"] = placeholder_label

	var demo_card := HudThemeHelpers.make_section_card(page, "Quick Showcase Demos (1-Click)")
	var demo_row := HFlowContainer.new()
	demo_row.add_theme_constant_override("h_separation", 4)
	demo_row.add_theme_constant_override("v_separation", 4)
	demo_card.add_child(demo_row)
	var demo_specs: Array[Dictionary] = [
		{"id": "rl_cem_single", "label": "RL CEM (20/20)", "accent": HudThemeHelpers.COL_CYAN},
		{"id": "sensed_map_live", "label": "Sensed Map", "accent": Color.html("#d946ef")},
		{"id": "cw_tangential", "label": "CW Race", "accent": HudThemeHelpers.COL_EMERALD},
		{"id": "round_scoop_fpv", "label": "Round+Scoop FPV", "accent": HudThemeHelpers.COL_CYAN},
		{"id": "compact_8_5_round", "label": "Compact 8.5\" 390", "accent": HudThemeHelpers.COL_EMERALD},
		{"id": "guide_4pack_stress", "label": "4-Pack Stress", "accent": HudThemeHelpers.COL_AMBER},
	]
	var demo_buttons: Dictionary = {}
	for dspec in demo_specs:
		var did := str(dspec["id"])
		var acc_c: Color = dspec["accent"] as Color
		var dbtn := HudThemeHelpers.make_chip_button(str(dspec["label"]), "DemoBtn_%s" % did, acc_c, false)
		dbtn.set_meta("demo_accent", acc_c)
		dbtn.pressed.connect(func() -> void:
			set_active_demo_highlight(did, refs)
			call_main.call("apply_demo_scenario", [did])
		)
		demo_row.add_child(dbtn)
		demo_buttons[did] = dbtn
	refs["demo_buttons"] = demo_buttons

	var world_copy_btn := HudThemeHelpers.make_chip_button("Copy Link", "WorldCopyShareLinkBtn", HudThemeHelpers.COL_BORDER, false)
	world_copy_btn.pressed.connect(func() -> void:
		var cb: Variant = refs.get("on_copy_share_link")
		if cb is Callable:
			(cb as Callable).call()
	)
	demo_row.add_child(world_copy_btn)

	var w_card := HudThemeHelpers.make_section_card(page, "Ruleset World & Arena Geometry")
	var world_opt := HudThemeHelpers.add_labeled_option(w_card, "World", "WorldOption")
	refs["world_opt"] = world_opt
	refs["world_ids"] = []
	world_opt.item_selected.connect(func(idx: int) -> void:
		var w_ids: Array = refs.get("world_ids", []) as Array
		if bool(refs.get("syncing_ui", false)) or idx < 0 or idx >= w_ids.size():
			return
		var sb: SpinBox = refs.get("seed_spin") as SpinBox
		call_main.call("set_world", [w_ids[idx], int(sb.value) if sb != null else -1])
	)

	var divider_opt := HudThemeHelpers.add_labeled_option(w_card, "Center Divider", "DividerOption")
	refs["divider_opt"] = divider_opt
	refs["divider_ids"] = []
	divider_opt.item_selected.connect(func(idx: int) -> void:
		var d_ids: Array = refs.get("divider_ids", []) as Array
		if bool(refs.get("syncing_ui", false)) or idx < 0 or idx >= d_ids.size():
			return
		call_main.call("set_divider_variant", [d_ids[idx]])
	)

	var wall_opt := HudThemeHelpers.add_labeled_option(w_card, "Outer Walls", "WallOption")
	wall_opt.add_item("1.00 in CAD nominal")
	wall_opt.add_item("0.75 in actual 1x4 lumber")
	wall_opt.item_selected.connect(func(idx: int) -> void:
		if bool(refs.get("syncing_ui", false)):
			return
		call_main.call("set_wall_thickness", [0.75 if idx == 1 else 1.0])
	)
	refs["wall_opt"] = wall_opt

	var obstacle_opt := HudThemeHelpers.add_labeled_option(w_card, "Obstacle Scale", "ObstaclePresetOption")
	var obs_ids: Array[String] = []
	for odef in OBSTACLE_PRESET_DEFS:
		obs_ids.append(str(odef["id"]))
		obstacle_opt.add_item(str(odef["label"]))
	obstacle_opt.item_selected.connect(func(idx: int) -> void:
		if bool(refs.get("syncing_ui", false)) or idx < 0 or idx >= obs_ids.size():
			return
		call_main.call("set_obstacle_preset", [obs_ids[idx]])
	)
	refs["obstacle_opt"] = obstacle_opt
	refs["obstacle_preset_ids"] = obs_ids

	var lbl_obstacle_note := HudThemeHelpers.make_label(
		"Note: Build Guide p.11 (8.55x8.2 in) matches the 4-pack case (ASIN B00EX5K1GG); GM2 App. E photo cars are ~5.0x4.2 in (unmeasured).",
		HudThemeHelpers.COL_MUTED,
		11
	)
	lbl_obstacle_note.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	w_card.add_child(lbl_obstacle_note)
	refs["lbl_obstacle_note"] = lbl_obstacle_note

	var seed_row := HFlowContainer.new()
	seed_row.add_theme_constant_override("h_separation", 6)
	seed_row.add_theme_constant_override("v_separation", 4)
	w_card.add_child(seed_row)
	seed_row.add_child(HudThemeHelpers.make_label("Seed (0..119):", HudThemeHelpers.COL_MUTED, 12))
	var seed_spin := HudThemeHelpers.make_spinbox(0.0, 999.0, 1.0, 100.0, "SeedSpin")
	seed_spin.value_changed.connect(func(val: float) -> void:
		if bool(refs.get("syncing_ui", false)):
			return
		var ld: Dictionary = refs.get("last_diag", {}) as Dictionary
		var wid := str(ld.get("world_id", "world-ccw-line-sq-adv-align"))
		call_main.call("set_world", [wid, int(roundf(val))])
	)
	seed_row.add_child(seed_spin)
	refs["seed_spin"] = seed_spin

	var prev_seed_btn := HudThemeHelpers.make_chip_button("Prev Seed", "PrevSeedBtn", HudThemeHelpers.COL_BORDER, false)
	prev_seed_btn.pressed.connect(func() -> void:
		var ld: Dictionary = refs.get("last_diag", {}) as Dictionary
		var wid := str(ld.get("world_id", "world-ccw-line-sq-adv-align"))
		var cur_seed := int(ld.get("seed", int(roundf(seed_spin.value))))
		var prv := 119 if (cur_seed <= 100 or cur_seed > 119) else (cur_seed - 1)
		call_main.call("set_world", [wid, prv])
	)
	seed_row.add_child(prev_seed_btn)

	var next_seed_btn := HudThemeHelpers.make_chip_button("Next Seed", "NextSeedBtn", HudThemeHelpers.COL_CYAN, false)
	next_seed_btn.pressed.connect(func() -> void:
		var ld: Dictionary = refs.get("last_diag", {}) as Dictionary
		var wid := str(ld.get("world_id", "world-ccw-line-sq-adv-align"))
		var cur_seed := int(ld.get("seed", int(roundf(seed_spin.value))))
		var nxt := 100 if (cur_seed < 100 or cur_seed >= 119) else (cur_seed + 1)
		call_main.call("set_world", [wid, nxt])
	)
	seed_row.add_child(next_seed_btn)

	var seed_split_lbl := HudThemeHelpers.make_label("Split: eval (100-119)", HudThemeHelpers.COL_CYAN, 12)
	seed_row.add_child(seed_split_lbl)
	refs["seed_split_lbl"] = seed_split_lbl

	# Wave 2-4 Arena Variants: Pit Fixture (14 mm vs 0 mm Bare Floor), Tire Physics, G02 Tolerance, QA02/QA03/QA08
	var chk_pit_fixture := CheckButton.new()
	chk_pit_fixture.name = "PitFixtureToggle"
	chk_pit_fixture.text = "14 mm Pit Rails ON (off = 0 mm Bare Floor)"
	chk_pit_fixture.button_pressed = true
	chk_pit_fixture.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	chk_pit_fixture.custom_minimum_size = Vector2(40.0, 0.0)
	chk_pit_fixture.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	chk_pit_fixture.focus_mode = Control.FOCUS_NONE
	chk_pit_fixture.toggled.connect(func(on: bool) -> void:
		if not bool(refs.get("syncing_ui", false)):
			call_main.call("set_pit_fixture_enabled", [on])
	)
	w_card.add_child(chk_pit_fixture)
	refs["chk_pit_fixture"] = chk_pit_fixture

	var g02_tol_opt := HudThemeHelpers.add_labeled_option(w_card, "G02 Tolerance", "G02ToleranceOption")
	g02_tol_opt.add_item("0.0 in Exact (GM2 V3.1)")
	g02_tol_opt.add_item("+/-0.5 in Arena Tolerance")
	g02_tol_opt.add_item("+/-1.0 in Harsh Tolerance")
	g02_tol_opt.item_selected.connect(func(idx: int) -> void:
		if bool(refs.get("syncing_ui", false)):
			return
		var vals: Array[float] = [0.0, 0.5, 1.0]
		call_main.call("set_g02_tolerance_in", [vals[clampi(idx, 0, vals.size() - 1)]])
	)
	refs["g02_tol_opt"] = g02_tol_opt

	var tire_row := HFlowContainer.new()
	tire_row.add_theme_constant_override("h_separation", 6)
	tire_row.add_theme_constant_override("v_separation", 4)
	w_card.add_child(tire_row)
	tire_row.add_child(HudThemeHelpers.make_label("Tire g:", HudThemeHelpers.COL_MUTED, 11))
	var tire_mass_spin := HudThemeHelpers.make_spinbox(60.0, 160.0, 2.0, 78.0, "TireMassSpin")
	tire_mass_spin.value_changed.connect(func(v: float) -> void:
		if not bool(refs.get("syncing_ui", false)):
			call_main.call("set_tire_mass_g", [v])
	)
	tire_row.add_child(tire_mass_spin)
	refs["tire_mass_spin"] = tire_mass_spin
	tire_row.add_child(HudThemeHelpers.make_label("Mu:", HudThemeHelpers.COL_MUTED, 11))
	var tire_mu_spin := HudThemeHelpers.make_spinbox(0.35, 0.90, 0.05, 0.65, "TireMuSpin")
	tire_mu_spin.value_changed.connect(func(v: float) -> void:
		if not bool(refs.get("syncing_ui", false)):
			call_main.call("set_tire_ground_mu", [v])
	)
	tire_row.add_child(tire_mu_spin)
	refs["tire_mu_spin"] = tire_mu_spin

	var qa03_opt := HudThemeHelpers.add_labeled_option(w_card, "QA03 Quadrants", "QuadrantReadingOption")
	for qm in Main.VALID_QUADRANT_MODES:
		qa03_opt.add_item(qm)
	qa03_opt.item_selected.connect(func(idx: int) -> void:
		if not bool(refs.get("syncing_ui", false)) and idx >= 0 and idx < Main.VALID_QUADRANT_MODES.size():
			call_main.call("set_quadrant_reading_mode", [Main.VALID_QUADRANT_MODES[idx]])
	)
	refs["qa03_opt"] = qa03_opt

	var qa02_opt := HudThemeHelpers.add_labeled_option(w_card, "QA02 Tag Mount", "ApriltagMountOption")
	for am in Main.VALID_APRILTAG_MOUNTS:
		qa02_opt.add_item(am)
	qa02_opt.item_selected.connect(func(idx: int) -> void:
		if not bool(refs.get("syncing_ui", false)) and idx >= 0 and idx < Main.VALID_APRILTAG_MOUNTS.size():
			call_main.call("set_apriltag_mount_variant", [Main.VALID_APRILTAG_MOUNTS[idx]])
	)
	refs["qa02_opt"] = qa02_opt

	var qa08_opt := HudThemeHelpers.add_labeled_option(w_card, "QA08 Start", "StartTriggerOption")
	for st in Main.VALID_START_TRIGGERS:
		qa08_opt.add_item(st)
	qa08_opt.item_selected.connect(func(idx: int) -> void:
		if not bool(refs.get("syncing_ui", false)) and idx >= 0 and idx < Main.VALID_START_TRIGGERS.size():
			call_main.call("set_start_trigger_mode", [Main.VALID_START_TRIGGERS[idx]])
	)
	refs["qa08_opt"] = qa08_opt

	var run_card := HudThemeHelpers.make_section_card(page, "Controller & Simulation Modes")
	var ctrl_opt := HudThemeHelpers.add_labeled_option(run_card, "Controller", "ControllerOption")
	var ctrl_ids: Array[String] = []
	for cdef in CONTROLLER_DEFS:
		ctrl_ids.append(str(cdef["id"]))
		ctrl_opt.add_item(str(cdef["label"]))
	ctrl_opt.item_selected.connect(func(idx: int) -> void:
		if bool(refs.get("syncing_ui", false)) or idx < 0 or idx >= ctrl_ids.size():
			return
		call_main.call("set_controller", [ctrl_ids[idx]])
	)
	refs["ctrl_opt"] = ctrl_opt
	refs["ctrl_ids"] = ctrl_ids

	var hw_noise_opt := HudThemeHelpers.add_labeled_option(run_card, "Sim-to-Real", "HardwareNoiseOption")
	var hw_noise_ids: Array[String] = []
	for pid in HardwareNoiseProfile.PROFILE_ORDER:
		hw_noise_ids.append(pid)
		hw_noise_opt.add_item(HardwareNoiseProfile.get_profile_label(pid))
	hw_noise_opt.item_selected.connect(func(idx: int) -> void:
		if bool(refs.get("syncing_ui", false)) or idx < 0 or idx >= hw_noise_ids.size():
			return
		call_main.call("set_hardware_noise_profile", [hw_noise_ids[idx]])
	)
	refs["hw_noise_opt"] = hw_noise_opt
	refs["hw_noise_ids"] = hw_noise_ids

	var lbl_hw_noise_info := HudThemeHelpers.make_label("Noise: nominal (clean 120 Hz baseline, 0 bias).", HudThemeHelpers.COL_MUTED, 11)
	lbl_hw_noise_info.name = "HardwareNoiseInfoLabel"
	lbl_hw_noise_info.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	run_card.add_child(lbl_hw_noise_info)
	refs["lbl_hw_noise_info"] = lbl_hw_noise_info

	var chk_physical_exchange := CheckButton.new()
	chk_physical_exchange.name = "PhysicalExchangeToggle"
	chk_physical_exchange.text = "Physical Jolt Tire Exchange (off = 8.0s Timed Parity)"
	chk_physical_exchange.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	chk_physical_exchange.custom_minimum_size = Vector2(40.0, 0.0)
	chk_physical_exchange.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	chk_physical_exchange.focus_mode = Control.FOCUS_NONE
	chk_physical_exchange.toggled.connect(func(on: bool) -> void:
		if not bool(refs.get("syncing_ui", false)):
			call_main.call("set_exchange_mode", [on])
	)
	run_card.add_child(chk_physical_exchange)
	refs["chk_physical_exchange"] = chk_physical_exchange

	var chk_movable_plush := CheckButton.new()
	chk_movable_plush.name = "MovablePlushToggle"
	chk_movable_plush.text = "Movable Plush (0.20 kg) (off = Rigid Blocker)"
	chk_movable_plush.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	chk_movable_plush.custom_minimum_size = Vector2(40.0, 0.0)
	chk_movable_plush.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	chk_movable_plush.focus_mode = Control.FOCUS_NONE
	chk_movable_plush.toggled.connect(func(on: bool) -> void:
		if not bool(refs.get("syncing_ui", false)):
			call_main.call("set_movable_plush", [on])
	)
	run_card.add_child(chk_movable_plush)
	refs["chk_movable_plush"] = chk_movable_plush

	var lbl_zero_oracle_badge := HudThemeHelpers.make_label("Zero-Oracle Audit: Standby (Oracle RL baseline)", HudThemeHelpers.COL_MUTED, 11)
	lbl_zero_oracle_badge.name = "ZeroOracleAuditBadge"
	lbl_zero_oracle_badge.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	lbl_zero_oracle_badge.custom_minimum_size = Vector2(40.0, 0.0)
	lbl_zero_oracle_badge.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	run_card.add_child(lbl_zero_oracle_badge)
	refs["lbl_zero_oracle_badge"] = lbl_zero_oracle_badge

	var chk_sensed_rl := CheckButton.new()
	chk_sensed_rl.name = "SensedRlToggle"
	chk_sensed_rl.text = "RL + EKF/ToF Zero-Oracle Mode (opt-in)"
	chk_sensed_rl.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	chk_sensed_rl.custom_minimum_size = Vector2(40.0, 0.0)
	chk_sensed_rl.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	chk_sensed_rl.focus_mode = Control.FOCUS_NONE
	chk_sensed_rl.toggled.connect(func(on: bool) -> void:
		if not bool(refs.get("syncing_ui", false)):
			call_main.call("set_sensed_rl_enabled", [on])
	)
	run_card.add_child(chk_sensed_rl)
	refs["chk_sensed_rl"] = chk_sensed_rl

	var chk_pico2_loop := CheckButton.new()
	chk_pico2_loop.name = "Pico2FirmwareLoopToggle"
	chk_pico2_loop.text = "Pico 2 200 Hz Fixed-Point Firmware Loop"
	chk_pico2_loop.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	chk_pico2_loop.custom_minimum_size = Vector2(40.0, 0.0)
	chk_pico2_loop.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	chk_pico2_loop.focus_mode = Control.FOCUS_NONE
	chk_pico2_loop.toggled.connect(func(on: bool) -> void:
		if not bool(refs.get("syncing_ui", false)):
			call_main.call("set_pico2_firmware_loop_enabled", [on])
	)
	run_card.add_child(chk_pico2_loop)
	refs["chk_pico2_loop"] = chk_pico2_loop

	var chk_scuff_dropout := CheckButton.new()
	chk_scuff_dropout.name = "ReflectanceDropoutToggle"
	chk_scuff_dropout.text = "Reflectance Scuff Dropout"
	chk_scuff_dropout.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	chk_scuff_dropout.custom_minimum_size = Vector2(40.0, 0.0)
	chk_scuff_dropout.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	chk_scuff_dropout.focus_mode = Control.FOCUS_NONE
	chk_scuff_dropout.toggled.connect(func(on: bool) -> void:
		if not bool(refs.get("syncing_ui", false)):
			call_main.call("set_sensor_realism_options", [{"reflectance_scuff_dropout": on}])
	)
	run_card.add_child(chk_scuff_dropout)
	refs["chk_scuff_dropout"] = chk_scuff_dropout

	var chk_realistic_tof := CheckButton.new()
	chk_realistic_tof.name = "RealisticI2cTofToggle"
	chk_realistic_tof.text = "Realistic I2C ToF Cadence & Stale Hold"
	chk_realistic_tof.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	chk_realistic_tof.custom_minimum_size = Vector2(40.0, 0.0)
	chk_realistic_tof.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	chk_realistic_tof.focus_mode = Control.FOCUS_NONE
	chk_realistic_tof.toggled.connect(func(on: bool) -> void:
		if not bool(refs.get("syncing_ui", false)):
			call_main.call("set_sensor_realism_options", [{"realistic_i2c_tof": on}])
	)
	run_card.add_child(chk_realistic_tof)
	refs["chk_realistic_tof"] = chk_realistic_tof

	var spd_row := HFlowContainer.new()
	spd_row.add_theme_constant_override("h_separation", 4)
	spd_row.add_theme_constant_override("v_separation", 4)
	run_card.add_child(spd_row)

	var btn_pause_world := HudThemeHelpers.make_chip_button("Pause", "WorldPauseBtn", HudThemeHelpers.COL_AMBER, false)
	btn_pause_world.pressed.connect(func() -> void:
		var ld: Dictionary = refs.get("last_diag", {}) as Dictionary
		call_main.call("set_paused", [not bool(ld.get("paused", false))])
	)
	spd_row.add_child(btn_pause_world)
	refs["btn_pause_world"] = btn_pause_world

	var step_btn := HudThemeHelpers.make_chip_button("Step +0.1s", "WorldStepBtn", HudThemeHelpers.COL_CYAN, false)
	step_btn.tooltip_text = "Step real 120 Hz Jolt physics forward +0.10 s (12 ticks) while paused (key . or Shift+. for 1 tick)"
	step_btn.pressed.connect(func() -> void: call_main.call("step_paused_ticks", [12]))
	spd_row.add_child(step_btn)

	var speed_buttons: Dictionary = {}
	for sp in SPEED_PRESETS:
		var lbl := "%.1fx" % sp if sp < 1.0 else "%dx" % int(sp)
		var sbtn := HudThemeHelpers.make_chip_button(lbl, "SpeedBtn_%s" % lbl, HudThemeHelpers.COL_BORDER, false)
		sbtn.pressed.connect(func() -> void: call_main.call("set_sim_speed", [sp]))
		spd_row.add_child(sbtn)
		speed_buttons[sp] = sbtn
	refs["speed_buttons"] = speed_buttons

	var rst_btn := HudThemeHelpers.make_chip_button("Reset", "WorldResetBtn", HudThemeHelpers.COL_BORDER, false)
	rst_btn.pressed.connect(func() -> void: call_main.call("reset_match", []))
	spd_row.add_child(rst_btn)

	var btn_start_flag := HudThemeHelpers.make_chip_button("Flag: Auto", "StartFlagBtn", HudThemeHelpers.COL_BORDER, false)
	btn_start_flag.pressed.connect(func() -> void:
		var ld: Dictionary = refs.get("last_diag", {}) as Dictionary
		var cur_up := bool(ld.get("start_flag_up", false))
		call_main.call("set_start_flag_up", [not cur_up])
	)
	spd_row.add_child(btn_start_flag)
	refs["btn_start_flag"] = btn_start_flag

	# Camera, Overlays & Quality
	var vis_card := HudThemeHelpers.make_section_card(page, "Camera, Overlays & Graphics")
	var cam_row := HFlowContainer.new()
	cam_row.add_theme_constant_override("h_separation", 4)
	cam_row.add_theme_constant_override("v_separation", 4)
	vis_card.add_child(cam_row)
	var cam_buttons: Dictionary = {}
	for cdef in CAMERA_MODES:
		var cid := str(cdef["id"])
		var cbtn := HudThemeHelpers.make_chip_button(str(cdef["label"]), "CamBtn_%s" % cid, HudThemeHelpers.COL_BORDER, false)
		cbtn.pressed.connect(func() -> void: call_main.call("set_camera_mode", [cid]))
		cam_row.add_child(cbtn)
		cam_buttons[cid] = cbtn
	refs["cam_buttons"] = cam_buttons

	var btn_walk_persp := HudThemeHelpers.make_chip_button("V: 1P/3P", "WalkPerspBtn", HudThemeHelpers.COL_BORDER, false)
	btn_walk_persp.pressed.connect(func() -> void: call_main.call("toggle_walk_perspective", []))
	cam_row.add_child(btn_walk_persp)
	refs["btn_walk_persp"] = btn_walk_persp

	var btn_pip_fpv := HudThemeHelpers.make_chip_button("PiP FPV (I)", "PipFpvToggleBtn", HudThemeHelpers.COL_CYAN, false)
	btn_pip_fpv.tooltip_text = "Toggle bottom-right Picture-in-Picture Onboard FPV camera feed (key I)"
	btn_pip_fpv.pressed.connect(func() -> void:
		var ld: Dictionary = refs.get("last_diag", {}) as Dictionary
		var cur_pip := bool(ld.get("pip_fpv_enabled", false))
		call_main.call("set_pip_fpv_enabled", [not cur_pip])
	)
	cam_row.add_child(btn_pip_fpv)
	refs["btn_pip_fpv"] = btn_pip_fpv

	var btn_minimap_toggle := HudThemeHelpers.make_chip_button("Minimap (M)", "MinimapToggleBtn", HudThemeHelpers.COL_EMERALD, false)
	btn_minimap_toggle.tooltip_text = "Toggle bottom-left 2D Tactical Track Radar minimap (key M)"
	btn_minimap_toggle.pressed.connect(func() -> void:
		var ld: Dictionary = refs.get("last_diag", {}) as Dictionary
		var cur_mm := bool(ld.get("minimap_enabled", false))
		call_main.call("set_minimap_enabled", [not cur_mm])
	)
	cam_row.add_child(btn_minimap_toggle)
	refs["btn_minimap_toggle"] = btn_minimap_toggle

	var btn_replay_toggle := HudThemeHelpers.make_chip_button("Replay", "ReplayToggleBtn", HudThemeHelpers.COL_AMBER, false)
	btn_replay_toggle.tooltip_text = "Open 20 Hz Match Replay & Contact-Event Scrubber"
	btn_replay_toggle.pressed.connect(func() -> void:
		var ld: Dictionary = refs.get("last_diag", {}) as Dictionary
		var cur_rep := bool(ld.get("replay_active", false))
		call_main.call("set_replay_active", [not cur_rep])
	)
	cam_row.add_child(btn_replay_toggle)
	refs["btn_replay_toggle"] = btn_replay_toggle

	# Wave 49: Smooth Workshop Camera Tour Viewpoints
	var vp_row := HFlowContainer.new()
	vp_row.add_theme_constant_override("h_separation", 4)
	vp_row.add_theme_constant_override("v_separation", 4)
	vis_card.add_child(vp_row)
	var viewpoint_buttons: Dictionary = {}
	for vpdef in ORBIT_VIEWPOINT_DEFS:
		var vpid := str(vpdef["id"])
		var vpbtn := HudThemeHelpers.make_chip_button(str(vpdef["label"]), "ViewpointBtn_%s" % vpid, HudThemeHelpers.COL_BORDER, false)
		vpbtn.tooltip_text = "Smoothly glide orbit camera to %s viewpoint" % str(vpdef["label"])
		vpbtn.pressed.connect(func() -> void: call_main.call("set_orbit_viewpoint", [vpid]))
		vp_row.add_child(vpbtn)
		viewpoint_buttons[vpid] = vpbtn
	refs["viewpoint_buttons"] = viewpoint_buttons

	var ov_grid := GridContainer.new()
	ov_grid.columns = 2
	ov_grid.add_theme_constant_override("h_separation", 8)
	ov_grid.add_theme_constant_override("v_separation", 2)
	vis_card.add_child(ov_grid)
	var overlay_checks: Dictionary = {}
	for odef in OVERLAY_DEFS:
		var oid := str(odef["id"])
		var ochk := CheckBox.new()
		ochk.name = "OverlayChk_%s" % oid
		ochk.text = str(odef["label"])
		ochk.focus_mode = Control.FOCUS_NONE
		ochk.toggled.connect(func(on: bool) -> void:
			if not bool(refs.get("syncing_ui", false)):
				call_main.call("set_overlay_flags", [{oid: on}])
		)
		ov_grid.add_child(ochk)
		overlay_checks[oid] = ochk
	refs["overlay_checks"] = overlay_checks

	var tq_row := HFlowContainer.new()
	tq_row.add_theme_constant_override("h_separation", 4)
	tq_row.add_theme_constant_override("v_separation", 4)
	vis_card.add_child(tq_row)
	var tier_buttons: Dictionary = {}
	for tid in ["tier1", "tier0"]:
		var tbtn := HudThemeHelpers.make_chip_button("Tier-1 PBR" if tid == "tier1" else "Tier-0 Block", "VisualTierBtn_%s" % tid, HudThemeHelpers.COL_BORDER, false)
		tbtn.pressed.connect(func() -> void: call_main.call("set_visual_tier", [tid]))
		tq_row.add_child(tbtn)
		tier_buttons[tid] = tbtn
	refs["tier_buttons"] = tier_buttons

	var quality_buttons: Dictionary = {}
	for qid in ["low", "medium", "high"]:
		var qbtn := HudThemeHelpers.make_chip_button(qid.capitalize(), "QualityBtn_%s" % qid, HudThemeHelpers.COL_BORDER, false)
		qbtn.pressed.connect(func() -> void: call_main.call("set_quality_preset", [qid]))
		tq_row.add_child(qbtn)
		quality_buttons[qid] = qbtn
	refs["quality_buttons"] = quality_buttons

	var lighting_buttons: Dictionary = {}
	for lmdef in LIGHTING_MOOD_DEFS:
		var lmid := str(lmdef["id"])
		var lmbtn := HudThemeHelpers.make_chip_button(str(lmdef["label"]), "LightingBtn_%s" % lmid, HudThemeHelpers.COL_BORDER, false)
		lmbtn.tooltip_text = "Switch workshop lighting mood (%s)" % str(lmdef["label"])
		lmbtn.pressed.connect(func() -> void: call_main.call("set_lighting_mood", [lmid]))
		tq_row.add_child(lmbtn)
		lighting_buttons[lmid] = lmbtn
	refs["lighting_buttons"] = lighting_buttons

	var chk_adaptive_fps := CheckButton.new()
	chk_adaptive_fps.name = "AdaptiveFpsGovernorToggle"
	chk_adaptive_fps.text = "Adaptive FPS Governor (step down >28 ms ST WASM)"
	chk_adaptive_fps.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	chk_adaptive_fps.custom_minimum_size = Vector2(40.0, 0.0)
	chk_adaptive_fps.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	chk_adaptive_fps.focus_mode = Control.FOCUS_NONE
	chk_adaptive_fps.toggled.connect(func(on: bool) -> void:
		if not bool(refs.get("syncing_ui", false)):
			call_main.call("set_adaptive_fps_governor", [on])
	)
	vis_card.add_child(chk_adaptive_fps)
	refs["chk_adaptive_fps"] = chk_adaptive_fps

	# Live GM2 V3 Score & EKF Errors
	var score_card := HudThemeHelpers.make_section_card(page, "Live GM2 V3 Score & 4-State EKF")
	var lbl_score_breakdown := HudThemeHelpers.make_rich_label("ScoreBreakdownLabel", 174.0)
	score_card.add_child(lbl_score_breakdown)
	refs["lbl_score_breakdown"] = lbl_score_breakdown
	var lbl_ekf_errors := HudThemeHelpers.make_rich_label("EkfErrorsLabel", 72.0)
	score_card.add_child(lbl_ekf_errors)
	refs["lbl_ekf_errors"] = lbl_ekf_errors

	# Wave 48: Pit-Wall 4-Channel Telemetry Sparklines (10 Hz rolling 15 s)
	var chart_card := HudThemeHelpers.make_section_card(page, "Pit-Wall Telemetry Sparklines (10 Hz)")
	var telemetry_chart := TelemetryChartPanel.new()
	chart_card.add_child(telemetry_chart)
	refs["telemetry_chart"] = telemetry_chart
	var chart_row := HBoxContainer.new()
	chart_row.add_theme_constant_override("separation", 6)
	chart_card.add_child(chart_row)
	var chart_hint := HudThemeHelpers.make_label("15 s rolling: Speed, Bus V (10.5V ref), Slip, EKF Err", HudThemeHelpers.COL_MUTED, 11)
	chart_hint.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	chart_hint.custom_minimum_size = Vector2(40.0, 0.0)
	chart_hint.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	chart_row.add_child(chart_hint)
	var clr_chart_btn := HudThemeHelpers.make_chip_button("Clear", "ClearSparklinesBtn", HudThemeHelpers.COL_BORDER, false)
	clr_chart_btn.pressed.connect(func() -> void:
		if telemetry_chart != null:
			telemetry_chart.clear_samples()
	)
	chart_row.add_child(clr_chart_btn)

	var ref_card := HudThemeHelpers.make_section_card(page, "Reference Ghost Comparison & Split-Delta")
	var ref_row := HFlowContainer.new()
	ref_row.add_theme_constant_override("h_separation", 6)
	ref_row.add_theme_constant_override("v_separation", 4)
	ref_card.add_child(ref_row)
	var btn_pin_ref_ghost := HudThemeHelpers.make_chip_button("Pin Ref Ghost", "PinRefGhostBtn", HudThemeHelpers.COL_AMBER, false)
	btn_pin_ref_ghost.tooltip_text = "Pin the current completed, live, or imported replay trajectory as a gold 3D Reference Ghost"
	btn_pin_ref_ghost.pressed.connect(func() -> void:
		var m_node: Node = refs.get("main", null) as Node
		if m_node != null and m_node.has_method("pin_reference_ghost"):
			var res: Variant = m_node.call("pin_reference_ghost", "")
			if res is Dictionary and not bool((res as Dictionary).get("ok", false)):
				var toast_cb: Variant = refs.get("show_toast")
				if toast_cb is Callable:
					(toast_cb as Callable).call("Pin failed: %s" % str((res as Dictionary).get("error", "no run recorded yet")), true)
	)
	ref_row.add_child(btn_pin_ref_ghost)
	refs["btn_pin_ref_ghost"] = btn_pin_ref_ghost

	var btn_toggle_ref_ghost := HudThemeHelpers.make_chip_button("Overlay: OFF", "ToggleRefGhostBtn", HudThemeHelpers.COL_BORDER, false)
	btn_toggle_ref_ghost.disabled = true
	btn_toggle_ref_ghost.tooltip_text = "Toggle 3D gold reference ghost trajectory & synced ghost ring (OFF by default at boot)"
	btn_toggle_ref_ghost.pressed.connect(func() -> void:
		var ld: Dictionary = refs.get("last_diag", {}) as Dictionary
		var cur_vis := bool(ld.get("reference_ghost_visible", false))
		call_main.call("set_reference_ghost_visible", [not cur_vis])
	)
	ref_row.add_child(btn_toggle_ref_ghost)
	refs["btn_toggle_ref_ghost"] = btn_toggle_ref_ghost

	var btn_clear_ref_ghost := HudThemeHelpers.make_chip_button("Clear Ref", "ClearRefGhostBtn", HudThemeHelpers.COL_BORDER, false)
	btn_clear_ref_ghost.disabled = true
	btn_clear_ref_ghost.pressed.connect(func() -> void: call_main.call("clear_reference_ghost", []))
	ref_row.add_child(btn_clear_ref_ghost)
	refs["btn_clear_ref_ghost"] = btn_clear_ref_ghost

	var lbl_ref_ghost_delta := HudThemeHelpers.make_rich_label("RefGhostDeltaLabel", 78.0)
	lbl_ref_ghost_delta.text = "No reference ghost pinned (OFF at boot). Complete, run, or import a replay and click Pin Ref Ghost to overlay & track split-deltas."
	ref_card.add_child(lbl_ref_ghost_delta)
	refs["lbl_ref_ghost_delta"] = lbl_ref_ghost_delta

	var hist_card := HudThemeHelpers.make_section_card(page, "Session Run Ledger (A/B Compare)")
	var lbl_qual_card := HudThemeHelpers.make_label("GM1 §4.7.1 3-Match Qual Card: Complete matches to score Set #1 (Yellow 0 / Red 0).", HudThemeHelpers.COL_CYAN, 11)
	lbl_qual_card.name = "QualCardSummaryLabel"
	lbl_qual_card.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	lbl_qual_card.custom_minimum_size = Vector2(40.0, 0.0)
	lbl_qual_card.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	hist_card.add_child(lbl_qual_card)
	refs["lbl_qual_card"] = lbl_qual_card

	var lbl_run_history := HudThemeHelpers.make_rich_label("RunHistoryLabel", 84.0)
	hist_card.add_child(lbl_run_history)
	refs["lbl_run_history"] = lbl_run_history
	var hist_row := HFlowContainer.new()
	hist_row.add_theme_constant_override("h_separation", 6)
	hist_row.add_theme_constant_override("v_separation", 4)
	hist_card.add_child(hist_row)
	var exp_csv_btn := HudThemeHelpers.make_chip_button("Export CSV", "ExportLedgerCsvBtn", HudThemeHelpers.COL_CYAN, false)
	exp_csv_btn.tooltip_text = "Download Session Run Ledger as RFC 4180 CSV for spreadsheets or pandas"
	exp_csv_btn.pressed.connect(func() -> void:
		var cb: Variant = refs.get("on_export_ledger_csv")
		if cb is Callable:
			(cb as Callable).call()
	)
	hist_row.add_child(exp_csv_btn)
	var copy_md_btn := HudThemeHelpers.make_chip_button("Copy Markdown", "CopyLedgerMdBtn", HudThemeHelpers.COL_EMERALD, false)
	copy_md_btn.tooltip_text = "Copy Session Run Ledger as a GitHub-ready Markdown table"
	copy_md_btn.pressed.connect(func() -> void:
		var cb: Variant = refs.get("on_copy_ledger_md")
		if cb is Callable:
			(cb as Callable).call()
	)
	hist_row.add_child(copy_md_btn)
	var clr_hist_btn := HudThemeHelpers.make_chip_button("Clear Ledger", "ClearLedgerBtn", HudThemeHelpers.COL_BORDER, false)
	clr_hist_btn.pressed.connect(func() -> void: call_main.call("clear_run_history", []))
	hist_row.add_child(clr_hist_btn)

	# Wave 48: Non-Blocking Browser Batch Sweep Lab (80–200 Hz 2.5D Fast-Kinematics Surrogate)
	var batch_card := HudThemeHelpers.make_section_card(page, "Browser Batch Sweep Lab (80–200 Hz 2.5D)")
	var batch_presets := HFlowContainer.new()
	batch_presets.add_theme_constant_override("h_separation", 6)
	batch_presets.add_theme_constant_override("v_separation", 4)
	batch_card.add_child(batch_presets)
	var b5_btn := HudThemeHelpers.make_chip_button("5-Seed Quick", "BatchSweep5Btn", HudThemeHelpers.COL_CYAN, false)
	b5_btn.tooltip_text = "Run non-blocking 5-seed (100-104) fast-kinematics sweep on current robot & controller"
	b5_btn.pressed.connect(func() -> void:
		call_main.call("start_batch_sweep", [[100, 101, 102, 103, 104], "", "5-Seed Quick"])
		var toast_cb: Variant = refs.get("show_toast")
		if toast_cb is Callable:
			(toast_cb as Callable).call("Started 5-seed browser fast-kinematics sweep (100-104).", false)
	)
	batch_presets.add_child(b5_btn)
	var b20_btn := HudThemeHelpers.make_chip_button("20-Seed Eval", "BatchSweep20Btn", HudThemeHelpers.COL_EMERALD, false)
	b20_btn.tooltip_text = "Run full 20-seed held-out eval (100-119) fast-kinematics sweep without blocking 3D view"
	b20_btn.pressed.connect(func() -> void:
		var seeds20: Array[int] = []
		for si in range(100, 120):
			seeds20.append(si)
		call_main.call("start_batch_sweep", [seeds20, "", "20-Seed Eval"])
		var toast_cb: Variant = refs.get("show_toast")
		if toast_cb is Callable:
			(toast_cb as Callable).call("Started 20-seed browser eval sweep (100-119).", false)
	)
	batch_presets.add_child(b20_btn)
	var bnoise_btn := HudThemeHelpers.make_chip_button("Harsh Noise (5)", "BatchSweepHarshBtn", HudThemeHelpers.COL_AMBER, false)
	bnoise_btn.tooltip_text = "Run 5-seed (100-104) sweep under harsh_floor hardware uncertainty profile"
	bnoise_btn.pressed.connect(func() -> void:
		call_main.call("start_batch_sweep", [[100, 101, 102, 103, 104], "harsh_floor", "Harsh Noise (5)"])
		var toast_cb: Variant = refs.get("show_toast")
		if toast_cb is Callable:
			(toast_cb as Callable).call("Started 5-seed harsh_floor stress sweep (100-104).", false)
	)
	batch_presets.add_child(bnoise_btn)
	var batch_cancel_btn := HudThemeHelpers.make_chip_button("Cancel", "BatchSweepCancelBtn", HudThemeHelpers.COL_RED, false)
	batch_cancel_btn.visible = false
	batch_cancel_btn.pressed.connect(func() -> void:
		call_main.call("cancel_batch_sweep", [])
		var toast_cb: Variant = refs.get("show_toast")
		if toast_cb is Callable:
			(toast_cb as Callable).call("Cancelled browser batch sweep.", false)
	)
	batch_presets.add_child(batch_cancel_btn)
	refs["batch_cancel_btn"] = batch_cancel_btn

	var batch_progress := ProgressBar.new()
	batch_progress.name = "BatchSweepProgress"
	batch_progress.min_value = 0.0
	batch_progress.max_value = 100.0
	batch_progress.value = 0.0
	batch_progress.show_percentage = false
	batch_progress.custom_minimum_size = Vector2(0.0, 8.0)
	batch_progress.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	batch_card.add_child(batch_progress)
	refs["batch_progress"] = batch_progress

	var batch_status_lbl := HudThemeHelpers.make_label("Idle — pick a preset to sweep current robot & controller across eval seeds.", HudThemeHelpers.COL_MUTED, 11)
	batch_status_lbl.name = "BatchSweepStatusLabel"
	batch_status_lbl.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	batch_status_lbl.custom_minimum_size = Vector2(40.0, 0.0)
	batch_status_lbl.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	batch_card.add_child(batch_status_lbl)
	refs["batch_status_lbl"] = batch_status_lbl

	var batch_summary_lbl := HudThemeHelpers.make_rich_label("BatchSweepSummaryLabel", 68.0)
	batch_summary_lbl.text = "No sweep results yet. Fast browser surrogate: 80 Hz default (4x substepped 2.5D), 200 Hz with pico2 loop enabled (use benchmark_suite.py for 120 Hz 3D Jolt)."
	batch_card.add_child(batch_summary_lbl)
	refs["batch_summary_lbl"] = batch_summary_lbl

	var batch_exp_row := HFlowContainer.new()
	batch_exp_row.add_theme_constant_override("h_separation", 6)
	batch_exp_row.add_theme_constant_override("v_separation", 4)
	batch_card.add_child(batch_exp_row)
	var b_csv_btn := HudThemeHelpers.make_chip_button("Export Sweep CSV", "ExportBatchCsvBtn", HudThemeHelpers.COL_CYAN, false)
	b_csv_btn.pressed.connect(func() -> void:
		var cb: Variant = refs.get("on_export_batch_csv")
		if cb is Callable:
			(cb as Callable).call()
	)
	batch_exp_row.add_child(b_csv_btn)
	var b_md_btn := HudThemeHelpers.make_chip_button("Copy Sweep MD", "CopyBatchMdBtn", HudThemeHelpers.COL_EMERALD, false)
	b_md_btn.pressed.connect(func() -> void:
		var cb: Variant = refs.get("on_copy_batch_md")
		if cb is Callable:
			(cb as Callable).call()
	)
	batch_exp_row.add_child(b_md_btn)
	var duel_md_btn := HudThemeHelpers.make_chip_button("Copy Duel MD", "CopyDuelMdBtn", HudThemeHelpers.COL_EMERALD, false)
	duel_md_btn.tooltip_text = "Copy paired-CRN A/B duel table as GitHub Markdown"
	duel_md_btn.pressed.connect(func() -> void:
		var cb: Variant = refs.get("on_copy_duel_md")
		if cb is Callable:
			(cb as Callable).call()
	)
	batch_exp_row.add_child(duel_md_btn)

	var verify_jolt_btn := HudThemeHelpers.make_chip_button("Verify Selected Seeds in 120 Hz 3D Jolt", "VerifyBatchJoltBtn", HudThemeHelpers.COL_AMBER, false)
	verify_jolt_btn.tooltip_text = "Queue current batch sweep seeds (or active seed) into an isolated 120 Hz 3D Jolt worker & compare against 80 Hz default (4x substepped 2.5D) surrogate, 200 Hz with pico2 loop enabled"
	verify_jolt_btn.pressed.connect(func() -> void:
		call_main.call("verify_batch_seeds_in_jolt", [null, {}])
		var toast_cb: Variant = refs.get("show_toast")
		if toast_cb is Callable:
			(toast_cb as Callable).call("Queued selected seeds for 120 Hz 3D Jolt verification.", false)
	)
	batch_exp_row.add_child(verify_jolt_btn)
	refs["verify_jolt_btn"] = verify_jolt_btn

	var batch_jolt_lbl := HudThemeHelpers.make_rich_label("BatchJoltVerifyLabel", 58.0)
	batch_jolt_lbl.text = "120 Hz Jolt Verify: Idle (click Verify Selected Seeds in 120 Hz 3D Jolt after a sweep or on live seed)."
	batch_card.add_child(batch_jolt_lbl)
	refs["batch_jolt_lbl"] = batch_jolt_lbl

	# Wave 59: Paired-CRN A/B Controller Duel inside Browser Batch Sweep Lab
	var duel_row := HBoxContainer.new()
	duel_row.add_theme_constant_override("separation", 6)
	batch_card.add_child(duel_row)
	duel_row.add_child(HudThemeHelpers.make_label("Duel vs:", HudThemeHelpers.COL_MUTED, 11))
	var batch_duel_opt := OptionButton.new()
	batch_duel_opt.name = "BatchDuelTargetOption"
	batch_duel_opt.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	batch_duel_opt.fit_to_longest_item = false
	batch_duel_opt.clip_text = true
	batch_duel_opt.text_overrun_behavior = TextServer.OVERRUN_TRIM_ELLIPSIS
	batch_duel_opt.focus_mode = Control.FOCUS_NONE
	batch_duel_opt.add_theme_font_size_override("font_size", 11)
	for did in BATCH_DUEL_IDS:
		batch_duel_opt.add_item(did)
	batch_duel_opt.select(0)
	duel_row.add_child(batch_duel_opt)
	refs["batch_duel_opt"] = batch_duel_opt

	var duel_btn := HudThemeHelpers.make_chip_button("Duel A vs B (5)", "BatchDuel5Btn", HudThemeHelpers.COL_CYAN, false)
	duel_btn.tooltip_text = "Run paired Common Random Numbers (CRN) A/B duel over seeds 100-104 (active controller vs selected opponent)"
	duel_btn.pressed.connect(func() -> void:
		var idx := batch_duel_opt.selected if batch_duel_opt != null else 0
		var ctrl_b := BATCH_DUEL_IDS[clampi(idx, 0, BATCH_DUEL_IDS.size() - 1)]
		call_main.call("start_batch_duel", ["", ctrl_b, [100, 101, 102, 103, 104], "", ""])
		var toast_cb: Variant = refs.get("show_toast")
		if toast_cb is Callable:
			(toast_cb as Callable).call("Started 5-seed paired-CRN A/B duel vs %s." % ctrl_b, false)
	)
	duel_row.add_child(duel_btn)


func populate_catalog(catalog: ArenaCatalog, refs: Dictionary) -> void:
	if catalog == null or not catalog.is_valid():
		return
	var world_opt := refs.get("world_opt") as OptionButton
	if world_opt != null:
		world_opt.clear()
		var w_ids: Array[String] = catalog.list_world_ids()
		refs["world_ids"] = w_ids
		for wid in w_ids:
			var spec := catalog.get_world(wid)
			var prefix := "[PLACEHOLDER] " if bool(spec.get("experimental_placeholder", false)) else ""
			world_opt.add_item("%s%s" % [prefix, wid])
	var divider_opt := refs.get("divider_opt") as OptionButton
	if divider_opt != null:
		divider_opt.clear()
		var d_ids: Array[String] = RulesetWorld.list_divider_variants(catalog)
		refs["divider_ids"] = d_ids
		for dvid in d_ids:
			divider_opt.add_item(str(DIVIDER_LABELS.get(dvid, dvid)))


func set_active_demo_highlight(demo_id: String, refs: Dictionary) -> void:
	var clean := demo_id.strip_edges().to_lower()
	refs["active_demo_id"] = clean
	var demo_buttons: Dictionary = refs.get("demo_buttons", {}) as Dictionary
	for did in demo_buttons.keys():
		var btn := demo_buttons[did] as Button
		if btn != null:
			var acc: Color = btn.get_meta("demo_accent", HudThemeHelpers.COL_CYAN) as Color if btn.has_meta("demo_accent") else HudThemeHelpers.COL_CYAN
			HudThemeHelpers.style_chip_button(btn, acc, str(did) == clean)


func refresh(diag: Dictionary, _main: Node, refs: Dictionary) -> void:
	var world_opt := refs.get("world_opt") as OptionButton
	var world_ids: Array = refs.get("world_ids", []) as Array
	var wid := str(diag.get("world_id", ""))
	if world_opt != null and world_ids.has(wid):
		world_opt.select(world_ids.find(wid))

	var is_exp := bool(diag.get("experimental_placeholder", false))
	var placeholder_banner := refs.get("placeholder_banner") as PanelContainer
	var placeholder_label := refs.get("placeholder_label") as Label
	if placeholder_banner != null:
		placeholder_banner.visible = is_exp
	if placeholder_label != null and is_exp:
		var reason := str(diag.get("placeholder_reason", "")).strip_edges()
		if reason.is_empty():
			reason = "Experimental placeholder — not an organizer ruling"
		placeholder_label.text = "EXPERIMENTAL PLACEHOLDER — NOT AN ORGANIZER RULING\n%s" % reason

	var divider_opt := refs.get("divider_opt") as OptionButton
	var divider_ids: Array = refs.get("divider_ids", []) as Array
	var dvar := str(diag.get("divider_variant", "cad_1x1"))
	if divider_opt != null and divider_ids.has(dvar):
		divider_opt.select(divider_ids.find(dvar))

	var wall_opt := refs.get("wall_opt") as OptionButton
	if wall_opt != null:
		wall_opt.select(1 if absf(float(diag.get("wall_thickness_in", 1.0)) - 0.75) < 0.05 else 0)

	var obstacle_opt := refs.get("obstacle_opt") as OptionButton
	var obstacle_preset_ids: Array = refs.get("obstacle_preset_ids", []) as Array
	var opreset := str(diag.get("obstacle_preset", "single_plush"))
	if obstacle_opt != null and obstacle_preset_ids.has(opreset):
		obstacle_opt.select(obstacle_preset_ids.find(opreset))

	var seed_spin := refs.get("seed_spin") as SpinBox
	var world_sig := "%s|%d|%s|%.3f|%s" % [wid, int(diag.get("seed", 100)), dvar, float(diag.get("wall_thickness_in", 1.0)), opreset]
	if seed_spin != null and world_sig != str(refs.get("last_synced_world_sig", "")):
		refs["last_synced_world_sig"] = world_sig
		var seed_le := seed_spin.get_line_edit()
		if seed_le == null or not seed_le.has_focus():
			HudThemeHelpers.set_spin_if_diff(seed_spin, float(diag.get("seed", 100)))

	var seed_split_lbl := refs.get("seed_split_lbl") as Label
	if seed_split_lbl != null:
		seed_split_lbl.text = "Split: %s" % str(diag.get("seed_split", "eval"))

	var ctrl_opt := refs.get("ctrl_opt") as OptionButton
	var ctrl_ids: Array = refs.get("ctrl_ids", []) as Array
	var cmode := str(diag.get("controller_mode", "classical"))
	if ctrl_opt != null and ctrl_ids.has(cmode):
		ctrl_opt.select(ctrl_ids.find(cmode))

	var hw_noise_opt := refs.get("hw_noise_opt") as OptionButton
	var hw_noise_ids: Array = refs.get("hw_noise_ids", []) as Array
	var hnp := str(diag.get("hardware_noise_profile", "nominal"))
	if hw_noise_opt != null and hw_noise_ids.has(hnp):
		hw_noise_opt.select(hw_noise_ids.find(hnp))

	var lbl_hw_noise_info := refs.get("lbl_hw_noise_info") as Label
	if lbl_hw_noise_info != null:
		var hnr: Dictionary = diag.get("hardware_noise_realized", {}) as Dictionary
		if hnp == "nominal" or bool(hnr.get("is_nominal", true)):
			lbl_hw_noise_info.text = "Noise: nominal (clean 120 Hz baseline, zero sag/bias/dropout)."
			lbl_hw_noise_info.add_theme_color_override("font_color", HudThemeHelpers.COL_MUTED)
		else:
			lbl_hw_noise_info.text = (
				"Active (%s, seed %d): -%.1fV sag, mu x%.2f, enc L%.3f/R%.3f, gyro %+.3f rad/s, ToF %.0f%% drop" % [
					hnp,
					int(hnr.get("seed", 100)),
					float(hnr.get("voltage_drop_v", 0.0)),
					float(hnr.get("surface_mu_scale", 1.0)),
					float(hnr.get("enc_scale_left", 1.0)),
					float(hnr.get("enc_scale_right", 1.0)),
					float(hnr.get("gyro_bias_rad_s", 0.0)),
					float(hnr.get("tof_dropout", 0.0)) * 100.0,
				]
			)
			lbl_hw_noise_info.add_theme_color_override("font_color", HudThemeHelpers.COL_AMBER)

	var chk_physical_exchange := refs.get("chk_physical_exchange") as CheckButton
	if chk_physical_exchange != null:
		chk_physical_exchange.button_pressed = bool(diag.get("physical_exchange", true))
	var chk_movable_plush := refs.get("chk_movable_plush") as CheckButton
	if chk_movable_plush != null:
		chk_movable_plush.button_pressed = bool(diag.get("movable_plush", true))
	var chk_pit_fixture := refs.get("chk_pit_fixture") as CheckButton
	if chk_pit_fixture != null:
		chk_pit_fixture.button_pressed = bool(diag.get("pit_fixture_enabled", true))
	var g02_tol_opt := refs.get("g02_tol_opt") as OptionButton
	if g02_tol_opt != null:
		var gt := float(diag.get("g02_tolerance_in", 0.0))
		g02_tol_opt.select(2 if gt >= 0.75 else (1 if gt >= 0.25 else 0))
	var tire_mass_spin := refs.get("tire_mass_spin") as SpinBox
	if tire_mass_spin != null:
		HudThemeHelpers.set_spin_if_diff(tire_mass_spin, float(diag.get("tire_mass_g", 78.0)))
	var tire_mu_spin := refs.get("tire_mu_spin") as SpinBox
	if tire_mu_spin != null:
		HudThemeHelpers.set_spin_if_diff(tire_mu_spin, float(diag.get("tire_ground_mu", 0.65)))
	var qa02_opt := refs.get("qa02_opt") as OptionButton
	if qa02_opt != null:
		var am_cur := str(diag.get("apriltag_mount_variant", "pit_post"))
		var am_idx := Main.VALID_APRILTAG_MOUNTS.find(am_cur)
		if am_idx >= 0:
			qa02_opt.select(am_idx)
	var qa03_opt := refs.get("qa03_opt") as OptionButton
	if qa03_opt != null:
		var qm_cur := str(diag.get("quadrant_reading_mode", "offsets"))
		var qm_idx := Main.VALID_QUADRANT_MODES.find(qm_cur)
		if qm_idx >= 0:
			qa03_opt.select(qm_idx)
	var qa08_opt := refs.get("qa08_opt") as OptionButton
	if qa08_opt != null:
		var st_cur := str(diag.get("start_trigger_mode", "flag_raise"))
		var st_idx := Main.VALID_START_TRIGGERS.find(st_cur)
		if st_idx >= 0:
			qa08_opt.select(st_idx)

	var chk_sensed_rl := refs.get("chk_sensed_rl") as CheckButton
	if chk_sensed_rl != null:
		chk_sensed_rl.button_pressed = bool(diag.get("sensed_rl_enabled", false))
	var lbl_zero_oracle_badge := refs.get("lbl_zero_oracle_badge") as Label
	if lbl_zero_oracle_badge != null:
		var zoa: Dictionary = diag.get("zero_oracle_audit", {}) as Dictionary
		if (bool(zoa.get("active", false)) or bool(zoa.get("sensed_rl_enabled", false))) and bool(zoa.get("controller_oracle_free", false)):
			lbl_zero_oracle_badge.text = "Zero-Oracle Audit: PASS (%s, oracle reads=%d)" % [str(zoa.get("sensor_pipeline", "EKF/ToF")), int(zoa.get("oracle_reads_count", 0))]
			lbl_zero_oracle_badge.add_theme_color_override("font_color", HudThemeHelpers.COL_EMERALD)
		else:
			lbl_zero_oracle_badge.text = "Zero-Oracle Audit: Standby (enable RL + EKF/ToF for zero-oracle RL)"
			lbl_zero_oracle_badge.add_theme_color_override("font_color", HudThemeHelpers.COL_MUTED)
	var chk_pico2_loop := refs.get("chk_pico2_loop") as CheckButton
	if chk_pico2_loop != null:
		chk_pico2_loop.button_pressed = bool(diag.get("pico2_firmware_loop_enabled", false))
	var chk_scuff_dropout := refs.get("chk_scuff_dropout") as CheckButton
	if chk_scuff_dropout != null:
		chk_scuff_dropout.button_pressed = bool(diag.get("reflectance_scuff_dropout", false))
	var chk_realistic_tof := refs.get("chk_realistic_tof") as CheckButton
	if chk_realistic_tof != null:
		chk_realistic_tof.button_pressed = bool(diag.get("realistic_i2c_tof", false))
	var chk_adaptive_fps := refs.get("chk_adaptive_fps") as CheckButton
	if chk_adaptive_fps != null:
		chk_adaptive_fps.button_pressed = bool(diag.get("adaptive_fps_governor", false))

	var lbl_qual_card := refs.get("lbl_qual_card") as Label
	if lbl_qual_card != null:
		var qcs: Dictionary = diag.get("qual_card_summary", {}) as Dictionary
		var mc := int(qcs.get("match_count", 0))
		var yc := int(qcs.get("yellow_cards", 0))
		var rc := int(qcs.get("red_cards", 0))
		if mc == 0:
			lbl_qual_card.text = "GM1 §4.7.1 3-Match Qual Card: 0 matches logged (Yellow %d / Red %d)." % [yc, rc]
		else:
			lbl_qual_card.text = "GM1 §4.7.1 Qual (%d/3): Best %d · 2nd %d · 3rd %d | Y:%d R:%d | %s" % [
				mc,
				int(qcs.get("best_score", 0)),
				int(qcs.get("second_score", 0)),
				int(qcs.get("third_score", 0)),
				yc,
				rc,
				str(qcs.get("qualification_tier", "Complete")),
			]

	var paused := bool(diag.get("paused", false))
	var spd := float(diag.get("sim_speed", 1.0))
	var btn_pause_world := refs.get("btn_pause_world") as Button
	if btn_pause_world != null:
		btn_pause_world.text = "Resume" if paused else "Pause"
		HudThemeHelpers.style_chip_button(btn_pause_world, HudThemeHelpers.COL_RED if paused else HudThemeHelpers.COL_AMBER, paused)
	var speed_buttons: Dictionary = refs.get("speed_buttons", {}) as Dictionary
	for sp in speed_buttons.keys():
		var sbtn := speed_buttons[sp] as Button
		if sbtn != null:
			var act := (not paused) and is_equal_approx(float(sp), spd)
			HudThemeHelpers.style_chip_button(sbtn, HudThemeHelpers.COL_CYAN if act else HudThemeHelpers.COL_BORDER, act)
	var btn_start_flag := refs.get("btn_start_flag") as Button
	if btn_start_flag != null:
		var up := bool(diag.get("start_flag_up", false))
		btn_start_flag.text = "Flag: UP" if up else "Flag: DOWN"
		HudThemeHelpers.style_chip_button(btn_start_flag, HudThemeHelpers.COL_EMERALD if up else HudThemeHelpers.COL_BORDER, up)

	var cam_m := str(diag.get("camera_mode", "orbit"))
	var cam_buttons: Dictionary = refs.get("cam_buttons", {}) as Dictionary
	for cid in cam_buttons.keys():
		var cbtn := cam_buttons[cid] as Button
		if cbtn != null:
			HudThemeHelpers.style_chip_button(cbtn, HudThemeHelpers.COL_CYAN if str(cid) == cam_m else HudThemeHelpers.COL_BORDER, str(cid) == cam_m)
	var btn_walk_persp := refs.get("btn_walk_persp") as Button
	if btn_walk_persp != null:
		btn_walk_persp.disabled = (cam_m != "walk")
		btn_walk_persp.text = "V: 3P" if str(diag.get("walk_perspective", "first_person")) == "third_person" else "V: 1P"
	var btn_pip_fpv := refs.get("btn_pip_fpv") as Button
	if btn_pip_fpv != null:
		var pip_on := bool(diag.get("pip_fpv_enabled", false))
		btn_pip_fpv.text = "PiP FPV: ON" if pip_on else "PiP FPV (I)"
		HudThemeHelpers.style_chip_button(btn_pip_fpv, HudThemeHelpers.COL_CYAN if pip_on else HudThemeHelpers.COL_BORDER, pip_on)
	var btn_minimap_toggle := refs.get("btn_minimap_toggle") as Button
	if btn_minimap_toggle != null:
		var mm_on := bool(diag.get("minimap_enabled", false))
		btn_minimap_toggle.text = "Minimap: ON" if mm_on else "Minimap (M)"
		HudThemeHelpers.style_chip_button(btn_minimap_toggle, HudThemeHelpers.COL_EMERALD if mm_on else HudThemeHelpers.COL_BORDER, mm_on)
	var btn_replay_toggle := refs.get("btn_replay_toggle") as Button
	if btn_replay_toggle != null:
		var rep_on := bool(diag.get("replay_active", false))
		var rsum_w: Dictionary = diag.get("replay_summary", {}) as Dictionary
		var c_w := int(rsum_w.get("contact_event_count", 0))
		btn_replay_toggle.text = ("Exit Replay" if rep_on else ("Replay (%d hit)" % c_w if c_w > 0 else "Replay"))
		HudThemeHelpers.style_chip_button(btn_replay_toggle, HudThemeHelpers.COL_AMBER if rep_on else HudThemeHelpers.COL_BORDER, rep_on)

	var ov: Dictionary = diag.get("overlay_flags", {})
	var overlay_checks: Dictionary = refs.get("overlay_checks", {}) as Dictionary
	for oid in overlay_checks.keys():
		var ochk := overlay_checks[oid] as CheckBox
		if ochk != null and ov.has(oid):
			ochk.button_pressed = bool(ov[oid])

	var vtier := str(diag.get("visual_tier", "tier1"))
	var tier_buttons: Dictionary = refs.get("tier_buttons", {}) as Dictionary
	for tid in tier_buttons.keys():
		HudThemeHelpers.style_chip_button(tier_buttons[tid], HudThemeHelpers.COL_CYAN if str(tid) == vtier else HudThemeHelpers.COL_BORDER, str(tid) == vtier)
	var qpre := str(diag.get("quality_preset", "medium"))
	var quality_buttons: Dictionary = refs.get("quality_buttons", {}) as Dictionary
	for qid in quality_buttons.keys():
		HudThemeHelpers.style_chip_button(quality_buttons[qid], HudThemeHelpers.COL_CYAN if str(qid) == qpre else HudThemeHelpers.COL_BORDER, str(qid) == qpre)
	var ovp := str(diag.get("orbit_viewpoint", "overview"))
	var in_orbit := str(diag.get("camera_mode", "orbit")) == "orbit"
	var viewpoint_buttons: Dictionary = refs.get("viewpoint_buttons", {}) as Dictionary
	for vpid in viewpoint_buttons.keys():
		var active_vp := in_orbit and str(vpid) == ovp
		HudThemeHelpers.style_chip_button(viewpoint_buttons[vpid], HudThemeHelpers.COL_CYAN if active_vp else HudThemeHelpers.COL_BORDER, active_vp)
	var lmood := str(diag.get("lighting_mood", "studio_bright"))
	var lighting_buttons: Dictionary = refs.get("lighting_buttons", {}) as Dictionary
	for lmid in lighting_buttons.keys():
		HudThemeHelpers.style_chip_button(lighting_buttons[lmid], HudThemeHelpers.COL_AMBER if str(lmid) == lmood else HudThemeHelpers.COL_BORDER, str(lmid) == lmood)

	var cr_ret: Dictionary = (diag.get("camera_read", {}) as Dictionary).duplicate() if (diag.get("camera_read", {}) is Dictionary) else {}
	var rc_ret: Dictionary = diag.get("robot_config", {}) if (diag.get("robot_config", {}) is Dictionary) else {}
	if not cr_ret.has("cam_height_in"):
		cr_ret["cam_height_in"] = float(rc_ret.get("sensor_height_in", 4.5))
	var rstate_ret: Dictionary = diag.get("robot_state", {}) if (diag.get("robot_state", {}) is Dictionary) else {}
	var spd_ret := float(rstate_ret.get("v_in_s", 0.0))
	var sim_t_ret := float(diag.get("sim_time_s", 0.0))
	var tof_ret: Array = diag.get("tof_hits", []) if (diag.get("tof_hits", []) is Array) else []
	var att_ret := Vector2(float(rstate_ret.get("pitch_rad", 0.0)), float(rstate_ret.get("roll_rad", 0.0)))
	var pip_reticle_overlay := refs.get("pip_reticle_overlay") as FpvReticleOverlay
	if pip_reticle_overlay != null:
		pip_reticle_overlay.update_reticle(cr_ret, sim_t_ret, spd_ret, tof_ret, att_ret)
	var onboard_reticle_overlay := refs.get("onboard_reticle_overlay") as FpvReticleOverlay
	if onboard_reticle_overlay != null:
		var show_onboard_ret := str(diag.get("camera_mode", "orbit")) == "onboard"
		onboard_reticle_overlay.visible = show_onboard_ret
		if show_onboard_ret:
			onboard_reticle_overlay.update_reticle(cr_ret, sim_t_ret, spd_ret, tof_ret, att_ret)

	var lbl_score_breakdown := refs.get("lbl_score_breakdown") as RichTextLabel
	if lbl_score_breakdown != null:
		var sc: Dictionary = diag.get("score_breakdown", {})
		var rev := " [REVOKED]" if bool(sc.get("blue_revoked", false)) else ""
		var exch_line := (
			"Red Drop: +%d | Blue Pickup: +%d%s" % [int(sc.get("red_drop_pts", 0)), int(sc.get("blue_pickup_pts", 0)), rev]
			if bool(sc.get("physical_exchange", true))
			else "Timed Exchange (8.0s): +%d" % int(sc.get("timed_exchange_pts", 0))
		)
		var evs: Dictionary = diag.get("events", {}) if (diag.get("events", {}) is Dictionary) else {}
		var sim_t := float(diag.get("sim_time_s", 0.0))
		var s_l1 := "%.1fs" % float(evs["lap_1"]) if evs.has("lap_1") else "--"
		var s_l2 := "%.1fs" % float(evs["lap_2"]) if evs.has("lap_2") else "--"
		var s_ex := "%.1fs" % float(evs["exchange_done"]) if evs.has("exchange_done") else "--"
		var s_l3 := "%.1fs" % float(evs["lap_3"]) if evs.has("lap_3") else "--"
		var bonus_str := "%.1fs left" % maxf(0.0, 165.0 - sim_t)
		if evs.has("lap_3"):
			var l3_t := float(evs["lap_3"])
			bonus_str = ("LOCKED (%.1fs)" % l3_t) if int(sc.get("speed_bonus_pts", 0)) > 0 else ("MISSED (%.1fs)" % l3_t)
		var park_ov := float(sc.get("park_overlap_frac", 0.0))
		var park_str := (
			"+%d (%d%%)" % [int(sc.get("final_parking_pts", 0)), int(roundf(park_ov * 100.0))]
			if park_ov > 0.005
			else "+%d" % int(sc.get("final_parking_pts", 0))
		)
		var cm_disp := str(diag.get("controller_mode", "classical"))
		var sensed_extra := (" | Sensed: %d" % int(diag.get("sensed_vehicle_count", 0))) if cm_disp == "sensed_recovery" else ""
		var lost_w := int(sc.get("points_lost_wall", 0))
		var lost_v := int(sc.get("points_lost_vehicle", 0))
		var cur_laps := int(diag.get("laps", 0))
		var total_cur := int(sc.get("total_pts", 0))
		var lost_line := ""
		if cur_laps >= 3 and lost_w == 0 and lost_v == 0 and total_cur >= 390:
			lost_line = "Clean-Lap Loss: 0 pts (PERFECT 390/390!)"
		else:
			var pw_arr: Array = sc.get("pit_wall_contacts", [0, 0, 0])
			var pw_sum := 0
			for pwc in pw_arr:
				pw_sum += int(pwc)
			var pw_tag := (" | PitWall(black): %d" % pw_sum) if pw_sum > 0 else ""
			lost_line = "Lost: -%d GrayWall | -%d Veh%s" % [lost_w, lost_v, pw_tag]
		var cm_raw: Variant = diag.get("clearance_margins", {})
		var cm_d: Dictionary = (cm_raw as Dictionary) if (cm_raw is Dictionary) else {}
		var mw_in := float(cm_d.get("min_wall_in", -1.0))
		var mv_in := float(cm_d.get("min_veh_in", -1.0))
		var cw_in := float(cm_d.get("cur_wall_in", -1.0))
		var cv_in := float(cm_d.get("cur_veh_in", -1.0))
		var mw_s := ("%.2f\"" % mw_in) if mw_in >= 0.0 else "—"
		var mv_s := ("%.2f\"" % mv_in) if mv_in >= 0.0 else "—"
		var live_c := ""
		if (cw_in >= 0.0 and cw_in <= 6.0) or (cv_in >= 0.0 and cv_in <= 6.0):
			live_c = " (Live W:%s V:%s)" % [
				("%.2f\"" % cw_in) if cw_in >= 0.0 else "—",
				("%.2f\"" % cv_in) if cv_in >= 0.0 else "—",
			]
		lbl_score_breakdown.text = (
			"Total: %d / 390 pts (Box #%d) | Laps: %d/3 | Phase: %s (%s)\n"
			+ "Mode: %s | Obstacles: %s%s\n"
			+ "Start: %+d/10 | Entry: +%d/25 | Finish: +%d/100 | Speed(<165s): +%d/30 | Park: %s\n"
			+ "%s | Flag: +%d/25\n"
			+ "Gray Wall Clean: +%d/45 %s | Veh Clean: +%d/75 %s | LV: %d\n"
			+ "%s\n"
			+ "Splits: L1 %s | L2 %s | Exch %s | L3 %s | <165s: %s\n"
			+ "Min Clear: Wall %s | Plush %s%s"
		) % [
			total_cur,
			int(diag.get("assigned_box", 1)),
			cur_laps,
			str(diag.get("phase", "WAIT_START")),
			str(diag.get("exchange_subphase", "none")),
			cm_disp,
			str(diag.get("obstacle_preset", "single_plush")),
			sensed_extra,
			int(sc.get("green_start_pts", 0)),
			int(sc.get("course_entry_pts", 0)),
			int(sc.get("finish_3_laps_pts", 0)),
			int(sc.get("speed_bonus_pts", 0)),
			park_str,
			exch_line,
			int(sc.get("final_lap_flag_pts", 0)),
			int(sc.get("wall_clean_pts", 0)),
			str(sc.get("wall_contacts", [0, 0, 0])),
			int(sc.get("vehicle_clean_pts", 0)),
			str(sc.get("vehicle_contacts", [0, 0, 0])),
			int(sc.get("line_violations", 0)),
			lost_line,
			s_l1,
			s_l2,
			s_ex,
			s_l3,
			bonus_str,
			mw_s,
			mv_s,
			live_c,
		]

	var lbl_ekf_errors := refs.get("lbl_ekf_errors") as RichTextLabel
	if lbl_ekf_errors != null:
		var ee: Dictionary = diag.get("ekf_errors", {})
		lbl_ekf_errors.text = (
			"EKF Pos Err: %.3f in | RMS: %.3f in | Max: %.3f in | Head Err: %.2f deg\n"
			+ "Gyro Bias: %.5f rad/s | Range Upd/Rej: %d/%d | Line Upd: %d"
		) % [
			float(ee.get("position_error_in", 0.0)),
			float(ee.get("rms_position_error_in", 0.0)),
			float(ee.get("max_position_error_in", 0.0)),
			float(ee.get("heading_error_deg", 0.0)),
			float(ee.get("gyro_bias_rad_s", 0.0)),
			int(ee.get("range_updates", 0)),
			int(ee.get("range_rejected", 0)),
			int(ee.get("line_updates", 0)),
		]

	var rg_pinned := bool(diag.get("reference_ghost_pinned", false))
	var rg_vis := bool(diag.get("reference_ghost_visible", false))
	var rg_cmp: Dictionary = diag.get("reference_ghost_comparison", {}) as Dictionary if (diag.get("reference_ghost_comparison", null) is Dictionary) else {}
	var btn_toggle_ref_ghost := refs.get("btn_toggle_ref_ghost") as Button
	if btn_toggle_ref_ghost != null:
		btn_toggle_ref_ghost.disabled = not rg_pinned
		btn_toggle_ref_ghost.text = "Overlay: ON" if rg_vis else "Overlay: OFF"
		HudThemeHelpers.style_chip_button(btn_toggle_ref_ghost, HudThemeHelpers.COL_AMBER if rg_vis else HudThemeHelpers.COL_BORDER, rg_vis)
	var btn_clear_ref_ghost := refs.get("btn_clear_ref_ghost") as Button
	if btn_clear_ref_ghost != null:
		btn_clear_ref_ghost.disabled = not rg_pinned
	var lbl_ref_ghost_delta := refs.get("lbl_ref_ghost_delta") as RichTextLabel
	if lbl_ref_ghost_delta != null:
		if not rg_pinned or not bool(rg_cmp.get("pinned", false)):
			lbl_ref_ghost_delta.text = "No reference ghost pinned (OFF at boot). Complete, run, or import a replay and click Pin Ref Ghost to overlay & track split-deltas."
		else:
			var sc_d := int(rg_cmp.get("score_delta", 0))
			var sp_sc_d := int(rg_cmp.get("split_score_delta", 0))
			var t_d := float(rg_cmp.get("time_delta_s", 0.0))
			var c_d := int(rg_cmp.get("contact_count_delta", 0))
			var w_clr_str := ("%+.2f\"" % float(rg_cmp.get("min_wall_delta_in", 0.0))) if bool(rg_cmp.get("has_wall_clearance_delta", false)) else "n/a"
			var v_clr_str := ("%+.2f\"" % float(rg_cmp.get("min_veh_delta_in", 0.0))) if bool(rg_cmp.get("has_veh_clearance_delta", false)) else "n/a"
			var sc_tag := "%+d pts (split %+d)" % [sc_d, sp_sc_d]
			var t_tag := "%+.1fs (%.1fs vs %.1fs)" % [t_d, float(rg_cmp.get("cur_time_s", 0.0)), float(rg_cmp.get("ref_time_s", 0.0))]
			var c_tag := "%+d (W:%d/%d V:%d/%d)" % [
				c_d,
				int(rg_cmp.get("cur_wall_contacts", 0)),
				int(rg_cmp.get("ref_wall_contacts", 0)),
				int(rg_cmp.get("cur_veh_contacts", 0)),
				int(rg_cmp.get("ref_veh_contacts", 0)),
			]
			var ch_note := " [diff chassis]" if bool(rg_cmp.get("chassis_mismatch", false)) else ""
			var mis_line := ""
			if bool(rg_cmp.get("scenario_mismatch", false)):
				var raw_mr: Variant = rg_cmp.get("mismatch_reasons", [])
				var mr_parts: PackedStringArray = PackedStringArray()
				if raw_mr is Array:
					for r_v in (raw_mr as Array):
						mr_parts.append(str(r_v))
				var mr_txt := ", ".join(mr_parts) if not mr_parts.is_empty() else "scenario"
				mis_line = "\n⚠ Mismatch (%s): reference pinned from a different scenario!" % mr_txt
			lbl_ref_ghost_delta.text = (
				"Ref: %s (%s)%s\n"
				+ "Score Δ: %s | Time Δ: %s\n"
				+ "Min Clear Δ: Wall %s | Plush %s\n"
				+ "Contacts Δ: %s | Ghost Sep: %.1f\"%s"
			) % [
				str(rg_cmp.get("label", "Reference")),
				"3D ON" if rg_vis else "3D OFF",
				ch_note,
				sc_tag,
				t_tag,
				w_clr_str,
				v_clr_str,
				c_tag,
				float(rg_cmp.get("spatial_gap_in", 0.0)),
				mis_line,
			]

	var lbl_run_history := refs.get("lbl_run_history") as RichTextLabel
	if lbl_run_history != null:
		var raw_hist: Variant = diag.get("run_history", [])
		var hist: Array = (raw_hist as Array) if (raw_hist is Array) else []
		if hist.is_empty():
			lbl_run_history.text = "Complete or stop a match to log runs here for side-by-side comparison across controllers, parts, and seeds."
		else:
			var best_pts := -1
			for raw_h in hist:
				if raw_h is Dictionary:
					best_pts = maxi(best_pts, int((raw_h as Dictionary).get("total_pts", 0)))
			var base_dict: Dictionary = (hist[0] as Dictionary) if (hist[0] is Dictionary) else {}
			var base_pts := int(base_dict.get("total_pts", 0))
			var base_t := float(base_dict.get("sim_time_s", 0.0))
			var rows: Array[String] = []
			for i in range(hist.size() - 1, -1, -1):
				var item: Variant = hist[i]
				if not (item is Dictionary):
					continue
				var r: Dictionary = item as Dictionary
				var swid := str(r.get("world_id", "")).trim_prefix("world-").replace("-adv-align", "").replace("-adv-", "-").replace("-align", "")
				var cm := str(r.get("controller_mode", "classical")).replace("_policy", "").replace("rl_single_plush", "rl_cem").replace("rl_compact_8_5", "rl_8.5")
				var ch := str(r.get("chassis_id", "square_10in")).replace("_10in", "")
				var ph := str(r.get("phase", "DONE"))
				var sr := str(r.get("stop_reason", ""))
				var status_s := "%s(%s)" % [ph, sr] if (ph == "STOPPED" and not sr.is_empty()) else ph
				var cur_pts := int(r.get("total_pts", 0))
				var cur_t := float(r.get("sim_time_s", 0.0))
				var delta_s := ""
				if hist.size() >= 2 and i > 0:
					var d_pts := cur_pts - base_pts
					var d_t := cur_t - base_t
					delta_s = " (%+d, %+.1fs)" % [d_pts, d_t]
				var best_tag := " [BEST]" if (hist.size() >= 2 and cur_pts == best_pts) else ""
				var rh_mw := float(r.get("min_wall_clearance_in", -1.0))
				var rh_mv := float(r.get("min_veh_clearance_in", -1.0))
				var clr_tag := (" | Clr %.2f\"/%.2f\"" % [rh_mw, rh_mv]) if (rh_mw >= 0.0 and rh_mv >= 0.0) else ""
				rows.append(
					"#%d | %s #%d | %s · %s | %s %.1fs | %d/390%s%s | W:%d V:%d%s" % [
						int(r.get("run_num", i + 1)),
						swid,
						int(r.get("seed", 100)),
						cm,
						ch,
						status_s,
						cur_t,
						cur_pts,
						delta_s,
						best_tag,
						int(r.get("wall_contact_laps", 0)),
						int(r.get("vehicle_contact_laps", 0)),
						clr_tag,
					]
				)
			lbl_run_history.text = "\n".join(rows)

	var telemetry_chart := refs.get("telemetry_chart") as TelemetryChartPanel
	if telemetry_chart != null:
		var rstate: Dictionary = diag.get("robot_state", {})
		var ekf_e: Dictionary = diag.get("ekf_errors", {})
		var sim_t_v := float(diag.get("sim_time_s", 0.0))
		if bool(diag.get("replay_active", false)):
			var rf_d: Dictionary = diag.get("replay_frame", {})
			if not rf_d.is_empty():
				sim_t_v = float(rf_d.get("t_s", sim_t_v))
		telemetry_chart.push_sample(
			sim_t_v,
			float(rstate.get("v_in_s", 0.0)),
			float(rstate.get("bus_v", 12.0)),
			float(rstate.get("slip_ratio", 0.0)),
			float(ekf_e.get("pos_err_in", 0.0))
		)

	var batch_status_lbl := refs.get("batch_status_lbl") as Label
	var batch_progress := refs.get("batch_progress") as ProgressBar
	var batch_summary_lbl := refs.get("batch_summary_lbl") as RichTextLabel
	var batch_cancel_btn := refs.get("batch_cancel_btn") as Button
	if batch_status_lbl != null and batch_progress != null and batch_summary_lbl != null:
		var bs_raw: Variant = diag.get("batch_sweep", {})
		var bs: Dictionary = (bs_raw as Dictionary) if (bs_raw is Dictionary) else {}
		var bd_raw: Variant = diag.get("batch_duel", {})
		var bd: Dictionary = (bd_raw as Dictionary) if (bd_raw is Dictionary) else {}
		var is_duel := bool(bd.get("is_duel", false))
		var b_active := bool(bs.get("active", false))
		var b_comp := int(bs.get("completed", 0))
		var b_tot := int(bs.get("total", 0))
		var rate_hz := int(bd.get("surrogate_physics_hz", 80)) if is_duel else int(bs.get("surrogate_physics_hz", 80))
		var backend := "pico2" if rate_hz >= 200 else "2.5D"
		batch_progress.value = (float(bd.get("progress_frac", 0.0)) if is_duel else float(bs.get("progress_frac", 0.0))) * 100.0
		if batch_cancel_btn != null:
			batch_cancel_btn.visible = b_active
		if is_duel:
			var cp := int(bd.get("completed_pairs", 0))
			var tp := int(bd.get("total_pairs", 0))
			var ca := str(bd.get("controller_a", "A"))
			var cb := str(bd.get("controller_b", "B"))
			if b_active:
				batch_status_lbl.text = "Duel %d/%d CRN pairs: %s vs %s..." % [cp, tp, ca, cb]
				batch_status_lbl.add_theme_color_override("font_color", HudThemeHelpers.COL_CYAN)
			elif cp > 0:
				batch_status_lbl.text = "Duel (%d/%d): %.1f vs %.1f (%+.1f) · W/T/L %d/%d/%d" % [
					cp, tp,
					float(bd.get("mean_a", 0.0)),
					float(bd.get("mean_b", 0.0)),
					float(bd.get("delta_mean", 0.0)),
					int(bd.get("wins_b", 0)),
					int(bd.get("ties", 0)),
					int(bd.get("losses_b", 0)),
				]
				batch_status_lbl.add_theme_color_override("font_color", HudThemeHelpers.COL_EMERALD)
			var p_arr: Array = bd.get("pairs", [])
			if p_arr.is_empty():
				batch_summary_lbl.text = "Running paired CRN duel: %d Hz (%s) synthetic surrogate..." % [rate_hz, backend]
			else:
				var dchips: Array[String] = []
				for item in p_arr:
					if item is Dictionary:
						var pd := item as Dictionary
						dchips.append("#%d:%d/%d(%+d)" % [int(pd.get("seed", 0)), int(pd.get("pts_a", 0)), int(pd.get("pts_b", 0)), int(pd.get("delta_pts", 0))])
				batch_summary_lbl.text = (
					"A=%s (%.1fs, 390:%d) vs B=%s (%.1fs, 390:%d) [%d Hz (%s) CRN]\n%s" % [
						ca, float(bd.get("avg_time_a", 0.0)), int(bd.get("perfect_a", 0)),
						cb, float(bd.get("avg_time_b", 0.0)), int(bd.get("perfect_b", 0)),
						rate_hz, backend,
						"  ".join(dchips),
					]
				)
		elif b_active:
			batch_status_lbl.text = "Running %s: %d/%d seeds (%s · %s)..." % [
				str(bs.get("label", "Sweep")),
				b_comp,
				b_tot,
				str(bs.get("controller_mode", "")),
				str(bs.get("noise_profile", "nominal")),
			]
			batch_status_lbl.add_theme_color_override("font_color", HudThemeHelpers.COL_CYAN)
		elif b_comp > 0:
			var sm: Dictionary = bs.get("summary", {})
			batch_status_lbl.text = "Done %s (%d/%d): Mean %.1f/390 · Med %.1f · wc=0 %d/%d · 390 %d/%d" % [
				str(bs.get("label", "Sweep")),
				b_comp,
				b_tot,
				float(sm.get("mean_pts", 0.0)),
				float(sm.get("median_pts", 0.0)),
				int(sm.get("wc0", 0)),
				b_comp,
				int(sm.get("perfect_390", 0)),
				b_comp,
			]
			batch_status_lbl.add_theme_color_override("font_color", HudThemeHelpers.COL_EMERALD)
		else:
			batch_status_lbl.text = "Idle — pick a preset to sweep current robot & controller across eval seeds."
			batch_status_lbl.add_theme_color_override("font_color", HudThemeHelpers.COL_MUTED)

		if not is_duel:
			var b_res: Array = bs.get("results", [])
			if b_res.is_empty():
				batch_summary_lbl.text = "No sweep results yet. Fast browser surrogate: 80 Hz default (4x substepped 2.5D), 200 Hz with pico2 loop enabled (use benchmark_suite.py for 120 Hz 3D Jolt)."
			else:
				var chips: Array[String] = []
				for item in b_res:
					if item is Dictionary:
						var rd := item as Dictionary
						chips.append("#%d:%d" % [int(rd.get("seed", 0)), int(rd.get("total_pts", 0))])
				var sm2: Dictionary = bs.get("summary", {})
				batch_summary_lbl.text = (
					"DONE %d/%d | Avg %.1fs | Min %d / Max %d | Contacts %d | %d Hz (%s) synthetic\n%s" % [
						int(sm2.get("done", 0)),
						b_comp,
						float(sm2.get("avg_time_s", 0.0)),
						int(sm2.get("min_pts", 0)),
						int(sm2.get("max_pts", 0)),
						int(bs.get("contact_count", 0)),
						rate_hz, backend,
						"  ".join(chips),
					]
				)

		var batch_jolt_lbl := refs.get("batch_jolt_lbl") as RichTextLabel
		if batch_jolt_lbl != null:
			var j_rows: Array = bs.get("jolt_verify_comparison", [])
			var j_act := bool(bs.get("jolt_verify_active", false))
			var j_hz := int(bs.get("surrogate_physics_hz", 0))
			if j_hz <= 0:
				j_hz = 80
			if j_rows.is_empty():
				batch_jolt_lbl.text = "120 Hz Jolt Verify: Idle (click Verify Selected Seeds in 120 Hz 3D Jolt)."
			else:
				var jlines: Array[String] = [
					"120 Hz Jolt Verify (%s):" % ("RUNNING" if j_act else "DONE")
				]
				for jr_item in j_rows:
					if jr_item is Dictionary:
						var jr: Dictionary = jr_item as Dictionary
						var sur_txt := ("%d" % int(jr.get("surrogate_20hz_score", 0))) if jr.get("surrogate_20hz_score", null) != null else "--"
						var j_txt := ("%d/390" % int(jr.get("jolt_120hz_score", 0))) if jr.get("jolt_120hz_score", null) != null else str(jr.get("status", "queued"))
						var done_txt := "DONE" if bool(jr.get("jolt_done", false)) else str(jr.get("jolt_phase", ""))
						jlines.append("#%d: %dHz=%s | 120Hz=%s (%s, wc=%d, %.1fs)" % [
							int(jr.get("seed", 0)),
							j_hz,
							sur_txt,
							j_txt,
							done_txt,
							int(jr.get("jolt_wc", 0)),
							float(jr.get("jolt_time_s", 0.0)),
						])
				batch_jolt_lbl.text = "\n".join(jlines)
