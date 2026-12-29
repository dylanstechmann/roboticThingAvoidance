class_name HudSaveRlTab
extends RefCounted

## Save / RL / Browser CEM Trainer / Telemetry drawer tab builder and presenter.


func build(parent: Control, refs: Dictionary, call_main: Callable) -> void:
	var page := HudThemeHelpers.make_drawer_page(parent, "save_rl", refs)

	var rl_insp_card := HudThemeHelpers.make_section_card(page, "Live RL Observation & Action Inspector (18 Features)")
	var rl_inspector_panel := RlInspectorPanel.new()
	rl_insp_card.add_child(rl_inspector_panel)
	refs["rl_inspector_panel"] = rl_inspector_panel

	# Wave 70 + 79: Live In-Browser CEM RL Policy Trainer (Synthetic fast surrogate: 80 Hz default, 200 Hz with pico2 loop; Presets & Snapshots)
	var cem_card := HudThemeHelpers.make_section_card(page, "In-Browser RL Trainer (Synthetic 2.5D CEM · 80 Hz default / 200 Hz pico2 · Disjoint Seeds 0-3)")
	var preset_row := HBoxContainer.new()
	preset_row.add_theme_constant_override("separation", 6)
	cem_card.add_child(preset_row)
	preset_row.add_child(HudThemeHelpers.make_label("Preset:", HudThemeHelpers.COL_MUTED, 11))

	var cem_preset_opt := OptionButton.new()
	cem_preset_opt.name = "BrowserCemPresetOption"
	cem_preset_opt.custom_minimum_size = Vector2(60.0, 0.0)
	cem_preset_opt.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	cem_preset_opt.fit_to_longest_item = false
	cem_preset_opt.clip_text = true
	cem_preset_opt.text_overrun_behavior = TextServer.OVERRUN_TRIM_ELLIPSIS
	cem_preset_opt.focus_mode = Control.FOCUS_NONE
	cem_preset_opt.add_theme_font_size_override("font_size", 11)
	var cem_preset_ids: Array[String] = []
	for pdef in BrowserCemTrainer.list_presets():
		var pid_c := str(pdef.get("id", "quick_demo"))
		cem_preset_ids.append(pid_c)
		cem_preset_opt.add_item(str(pdef.get("label", pid_c)))
	cem_preset_opt.select(0)
	preset_row.add_child(cem_preset_opt)
	refs["cem_preset_opt"] = cem_preset_opt
	refs["cem_preset_ids"] = cem_preset_ids

	var cem_btn_row := HFlowContainer.new()
	cem_btn_row.add_theme_constant_override("h_separation", 6)
	cem_btn_row.add_theme_constant_override("v_separation", 4)
	cem_card.add_child(cem_btn_row)

	var cem_train_btn := HudThemeHelpers.make_chip_button("Train Custom RL", "BrowserCemTrainBtn", HudThemeHelpers.COL_EMERALD, false)
	cem_train_btn.tooltip_text = "Evolve a 38-weight ego-symmetric rl-policy/1 live in-browser using the selected preset on the synthetic fast surrogate (80 Hz default, 200 Hz with pico2 loop; 20 Hz control; strictly disjoint train seeds 0-3, eval 100-119 held out)"
	cem_train_btn.pressed.connect(func() -> void:
		var p_idx := cem_preset_opt.selected if cem_preset_opt != null else 0
		var sel_pid := cem_preset_ids[clampi(p_idx, 0, maxi(0, cem_preset_ids.size() - 1))] if not cem_preset_ids.is_empty() else "quick_demo"
		var m_seed := 42 + int(refs.get("cem_ui_run_counter", 0))
		refs["cem_ui_run_counter"] = int(refs.get("cem_ui_run_counter", 0)) + 1
		call_main.call("start_browser_cem_preset", [sel_pid, m_seed])
		var st_d: Dictionary = {}
		var m_node := refs.get("main") as Node
		if m_node != null and m_node.has_method("get_browser_cem_state"):
			var st_raw: Variant = m_node.call("get_browser_cem_state")
			if st_raw is Dictionary:
				st_d = st_raw as Dictionary
		var toast_cb: Variant = refs.get("show_toast")
		if toast_cb is Callable:
			(toast_cb as Callable).call("Started synthetic %s CEM preset '%s' (master seed %d)." % [_phys_desc(st_d), sel_pid, m_seed], false)
	)
	cem_btn_row.add_child(cem_train_btn)
	refs["cem_train_btn"] = cem_train_btn

	var cem_load_btn := HudThemeHelpers.make_chip_button("Load Trained Policy", "BrowserCemLoadBtn", HudThemeHelpers.COL_CYAN, false)
	cem_load_btn.disabled = true
	cem_load_btn.tooltip_text = "Load the best evolved in-browser CEM policy into live 3D Jolt and RL Inspector (also ready for Batch Duel on eval seeds 100-104)"
	cem_load_btn.pressed.connect(func() -> void:
		var m_node := refs.get("main") as Node
		if m_node != null and m_node.has_method("load_browser_cem_policy"):
			var res: Variant = m_node.call("load_browser_cem_policy")
			if res is Dictionary and not bool((res as Dictionary).get("ok", false)):
				var toast_cb: Variant = refs.get("show_toast")
				if toast_cb is Callable:
					(toast_cb as Callable).call("Load failed: %s" % str((res as Dictionary).get("error", "no policy")), true)
	)
	cem_btn_row.add_child(cem_load_btn)
	refs["cem_load_btn"] = cem_load_btn

	var cem_duel_btn := HudThemeHelpers.make_chip_button("Duel vs Classical (100-104)", "BrowserCemDuelBtn", HudThemeHelpers.COL_AMBER, false)
	cem_duel_btn.disabled = true
	cem_duel_btn.tooltip_text = "Load the evolved browser CEM policy and run a held-out paired-CRN A/B duel vs Classical on unseen eval seeds 100-104 (synthetic fast surrogate: 80 Hz default, 200 Hz with pico2 loop; 20 Hz control)"
	cem_duel_btn.pressed.connect(func() -> void:
		var m_node := refs.get("main") as Node
		if m_node != null and m_node.has_method("duel_browser_cem_vs_classical"):
			var res: Variant = m_node.call("duel_browser_cem_vs_classical", [100, 101, 102, 103, 104], "")
			if res is Dictionary and not bool((res as Dictionary).get("ok", false)):
				var toast_cb: Variant = refs.get("show_toast")
				if toast_cb is Callable:
					(toast_cb as Callable).call("Held-out duel failed: %s" % str((res as Dictionary).get("error", "not ready")), true)
	)
	cem_btn_row.add_child(cem_duel_btn)
	refs["cem_duel_btn"] = cem_duel_btn

	var cem_export_btn := HudThemeHelpers.make_chip_button("Export Trained JSON", "BrowserCemExportBtn", HudThemeHelpers.COL_BORDER, false)
	cem_export_btn.disabled = true
	cem_export_btn.tooltip_text = "Download the evolved rl-policy/1 or rl-policy/2 JSON (synthetic browser CEM: 80 Hz default, 200 Hz with pico2 loop; 20 Hz control)"
	cem_export_btn.pressed.connect(func() -> void: _invoke_cb(refs, "on_export_browser_cem"))
	cem_btn_row.add_child(cem_export_btn)
	refs["cem_export_btn"] = cem_export_btn

	var cem_cancel_btn := HudThemeHelpers.make_chip_button("Cancel", "BrowserCemCancelBtn", HudThemeHelpers.COL_RED, false)
	cem_cancel_btn.visible = false
	cem_cancel_btn.pressed.connect(func() -> void:
		call_main.call("cancel_browser_cem_train", [])
		var toast_cb: Variant = refs.get("show_toast")
		if toast_cb is Callable:
			(toast_cb as Callable).call("Cancelled in-browser CEM RL training.", false)
	)
	cem_btn_row.add_child(cem_cancel_btn)
	refs["cem_cancel_btn"] = cem_cancel_btn

	var cem_progress := ProgressBar.new()
	cem_progress.name = "BrowserCemProgress"
	cem_progress.min_value = 0.0
	cem_progress.max_value = 100.0
	cem_progress.value = 0.0
	cem_progress.show_percentage = false
	cem_progress.custom_minimum_size = Vector2(0.0, 8.0)
	cem_progress.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	cem_card.add_child(cem_progress)
	refs["cem_progress"] = cem_progress

	var cem_status_lbl := HudThemeHelpers.make_label("Idle — click Train Custom RL to evolve an ego-symmetric rl-policy/1 live in-browser.", HudThemeHelpers.COL_MUTED, 11)
	cem_status_lbl.name = "BrowserCemStatusLabel"
	cem_status_lbl.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	cem_status_lbl.custom_minimum_size = Vector2(40.0, 0.0)
	cem_status_lbl.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	cem_card.add_child(cem_status_lbl)
	refs["cem_status_lbl"] = cem_status_lbl

	var cem_chart_panel := CemFitnessChartPanel.new()
	cem_card.add_child(cem_chart_panel)
	refs["cem_chart_panel"] = cem_chart_panel

	var cem_duel_lbl := HudThemeHelpers.make_label("Held-out A/B eval (100-104): train first to duel vs Classical.", HudThemeHelpers.COL_MUTED, 11)
	cem_duel_lbl.name = "BrowserCemDuelStatusLabel"
	cem_duel_lbl.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	cem_duel_lbl.custom_minimum_size = Vector2(40.0, 0.0)
	cem_duel_lbl.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	cem_card.add_child(cem_duel_lbl)
	refs["cem_duel_lbl"] = cem_duel_lbl

	# Wave 79: In-Session Browser-Trained Policy Snapshot Switcher & Head-to-Head Compare
	var snap_row := HBoxContainer.new()
	snap_row.add_theme_constant_override("separation", 6)
	cem_card.add_child(snap_row)
	snap_row.add_child(HudThemeHelpers.make_label("Snapshots:", HudThemeHelpers.COL_MUTED, 11))
	var cem_snapshot_opt := OptionButton.new()
	cem_snapshot_opt.name = "BrowserCemSnapshotOption"
	cem_snapshot_opt.custom_minimum_size = Vector2(60.0, 0.0)
	cem_snapshot_opt.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	cem_snapshot_opt.fit_to_longest_item = false
	cem_snapshot_opt.clip_text = true
	cem_snapshot_opt.text_overrun_behavior = TextServer.OVERRUN_TRIM_ELLIPSIS
	cem_snapshot_opt.focus_mode = Control.FOCUS_NONE
	cem_snapshot_opt.add_theme_font_size_override("font_size", 11)
	cem_snapshot_opt.disabled = true
	cem_snapshot_opt.add_item("(no snapshots yet)")
	cem_snapshot_opt.item_selected.connect(func(idx: int) -> void:
		var snap_ids: Array = refs.get("cem_snapshot_ids", []) as Array
		if bool(refs.get("syncing_ui", false)) or idx < 0 or idx >= snap_ids.size():
			return
		call_main.call("select_browser_cem_snapshot", [snap_ids[idx], false])
	)
	snap_row.add_child(cem_snapshot_opt)
	refs["cem_snapshot_opt"] = cem_snapshot_opt
	refs["cem_snapshot_ids"] = []

	var snap_btn_row := HFlowContainer.new()
	snap_btn_row.add_theme_constant_override("h_separation", 6)
	snap_btn_row.add_theme_constant_override("v_separation", 4)
	cem_card.add_child(snap_btn_row)

	var cem_snap_load_btn := HudThemeHelpers.make_chip_button("Load Snap", "BrowserCemSnapLoadBtn", HudThemeHelpers.COL_CYAN, false)
	cem_snap_load_btn.disabled = true
	cem_snap_load_btn.tooltip_text = "Load selected in-session browser CEM snapshot into live 3D Jolt & RL Inspector"
	cem_snap_load_btn.pressed.connect(func() -> void:
		var snap_ids: Array = refs.get("cem_snapshot_ids", []) as Array
		var idx := cem_snapshot_opt.selected if cem_snapshot_opt != null else -1
		if idx >= 0 and idx < snap_ids.size():
			call_main.call("select_browser_cem_snapshot", [snap_ids[idx], true])
	)
	snap_btn_row.add_child(cem_snap_load_btn)
	refs["cem_snap_load_btn"] = cem_snap_load_btn

	var cem_snap_duel_btn := HudThemeHelpers.make_chip_button("Compare 2 Snapshots", "BrowserCemSnapCompareBtn", HudThemeHelpers.COL_AMBER, false)
	cem_snap_duel_btn.disabled = true
	cem_snap_duel_btn.tooltip_text = "Run held-out paired-CRN A/B duel (seeds 100-104) comparing two browser-trained snapshots"
	cem_snap_duel_btn.pressed.connect(func() -> void:
		var snap_ids: Array = refs.get("cem_snapshot_ids", []) as Array
		if snap_ids.size() >= 2:
			var id_b := str(snap_ids[snap_ids.size() - 1])
			var id_a := str(snap_ids[snap_ids.size() - 2])
			var sel_i := cem_snapshot_opt.selected if cem_snapshot_opt != null else -1
			if sel_i >= 0 and sel_i < snap_ids.size() and str(snap_ids[sel_i]) != id_b:
				id_a = str(snap_ids[sel_i])
			call_main.call("duel_browser_cem_snapshots", [id_a, id_b, [100, 101, 102, 103, 104], ""])
	)
	snap_btn_row.add_child(cem_snap_duel_btn)
	refs["cem_snap_duel_btn"] = cem_snap_duel_btn

	var cem_snapshots_lbl := HudThemeHelpers.make_label("Session snapshots (synthetic fast surrogate · 80 Hz default / 200 Hz pico2): train 1+ presets to switch or duel policies in-browser.", HudThemeHelpers.COL_MUTED, 10)
	cem_snapshots_lbl.name = "BrowserCemSnapshotsLabel"
	cem_snapshots_lbl.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	cem_snapshots_lbl.custom_minimum_size = Vector2(40.0, 0.0)
	cem_snapshots_lbl.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	cem_card.add_child(cem_snapshots_lbl)
	refs["cem_snapshots_lbl"] = cem_snapshots_lbl

	var act_card := HudThemeHelpers.make_section_card(page, "Save Scenario, Custom RL Policy & Telemetry")
	var btn_row := HFlowContainer.new()
	btn_row.add_theme_constant_override("h_separation", 6)
	btn_row.add_theme_constant_override("v_separation", 4)
	act_card.add_child(btn_row)

	var exp_save := HudThemeHelpers.make_chip_button("Export Save/1", "ExportSaveBtn", HudThemeHelpers.COL_CYAN, false)
	exp_save.pressed.connect(func() -> void: _invoke_cb(refs, "on_export_save"))
	btn_row.add_child(exp_save)

	var imp_save := HudThemeHelpers.make_chip_button("Import Save/1", "ImportSaveBtn", HudThemeHelpers.COL_EMERALD, false)
	imp_save.pressed.connect(func() -> void: _invoke_cb(refs, "on_import_save"))
	btn_row.add_child(imp_save)

	var imp_rl := HudThemeHelpers.make_chip_button("Import rl-policy/1|2", "ImportRlBtn", HudThemeHelpers.COL_EMERALD, false)
	imp_rl.pressed.connect(func() -> void: _invoke_cb(refs, "on_import_rl"))
	btn_row.add_child(imp_rl)

	var run_single_rl := HudThemeHelpers.make_chip_button("Run Single-Plush RL CEM", "RunSinglePlushRlBtn", HudThemeHelpers.COL_CYAN, false)
	run_single_rl.pressed.connect(func() -> void:
		call_main.call("set_obstacle_preset", ["single_plush"])
		call_main.call("set_controller", ["rl_single_plush_policy"])
		call_main.call("set_paused", [false])
		var toast_cb: Variant = refs.get("show_toast")
		if toast_cb is Callable:
			(toast_cb as Callable).call("Activated synthetic 3D-safe single_plush RL CEM policy.", false)
	)
	btn_row.add_child(run_single_rl)

	var exp_cfg := HudThemeHelpers.make_chip_button("Export robot-config/1", "ExportCfgSaveTabBtn", HudThemeHelpers.COL_BORDER, false)
	exp_cfg.pressed.connect(func() -> void: _invoke_cb(refs, "on_export_robot_config"))
	btn_row.add_child(exp_cfg)

	var exp_telem := HudThemeHelpers.make_chip_button("Download Telemetry JSON", "ExportTelemetryBtn", HudThemeHelpers.COL_AMBER, false)
	exp_telem.pressed.connect(func() -> void: _invoke_cb(refs, "on_export_telemetry"))
	btn_row.add_child(exp_telem)

	var copy_link := HudThemeHelpers.make_chip_button("Copy Share Link", "CopyShareLinkBtn", HudThemeHelpers.COL_CYAN, false)
	copy_link.tooltip_text = "Copy a direct URL linking to the active world, seed, controller, and camera"
	copy_link.pressed.connect(func() -> void: _invoke_cb(refs, "on_copy_share_link"))
	btn_row.add_child(copy_link)

	var imp_bench := HudThemeHelpers.make_chip_button("Import Bench JSON", "ImportBenchJsonBtn", HudThemeHelpers.COL_AMBER, false)
	imp_bench.tooltip_text = "Import caliper-bench/1 JSON, tools/bench/fit_motor.py motor-calibration/v1 JSON, or raw Pico 2 E02 telemetry-v1 JSONL (auto-fits L/R motors)"
	imp_bench.pressed.connect(func() -> void: _invoke_cb(refs, "on_import_bench_json"))
	btn_row.add_child(imp_bench)

	var load_file_btn := HudThemeHelpers.make_chip_button("Load File (.json/.jsonl)", "LoadLocalFileBtn", HudThemeHelpers.COL_EMERALD, false)
	load_file_btn.tooltip_text = "Pick a local .json or .jsonl file (or drag-and-drop onto the web simulator) to auto-import Save, Replay, RL Policy, Caliper/Motor Cal, E02/E03 JSONL, or Mission Log"
	load_file_btn.pressed.connect(func() -> void: _invoke_cb(refs, "on_load_local_file"))
	btn_row.add_child(load_file_btn)

	var auto_import_btn := HudThemeHelpers.make_chip_button("Auto-Import Editor Text", "AutoImportTextBtn", HudThemeHelpers.COL_CYAN, false)
	auto_import_btn.tooltip_text = "Auto-detect and import pasted text from the editor below (Save, Replay, RL Policy, Caliper/Motor Cal, E02/E03 DRIVE JSONL, or Mission Log)"
	auto_import_btn.pressed.connect(func() -> void: _invoke_cb(refs, "on_auto_import_text"))
	btn_row.add_child(auto_import_btn)

	var json_text_edit := TextEdit.new()
	json_text_edit.name = "SaveRlJsonTextEdit"
	json_text_edit.custom_minimum_size = Vector2(40.0, 200.0)
	json_text_edit.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	json_text_edit.placeholder_text = "Paste arena-sim/save/1, arena-sim/replay/1, rl-policy/1|2, caliper/motor-cal, E02/E03 JSONL, or mission-log-v1 here, or click Export..."
	json_text_edit.add_theme_font_size_override("font_size", 11)
	refs["json_text_edit"] = json_text_edit

	var tpl_bench := HudThemeHelpers.make_chip_button("Bench Template", "SampleBenchJsonBtn", HudThemeHelpers.COL_BORDER, false)
	tpl_bench.tooltip_text = "Populate editor with an example caliper-bench/1 JSON template"
	tpl_bench.pressed.connect(func() -> void:
		if json_text_edit != null:
			json_text_edit.text = HardwareBridge.sample_caliper_bench_json()
		var status_cb: Variant = refs.get("set_save_status_text")
		if status_cb is Callable:
			(status_cb as Callable).call("Loaded caliper-bench/1 template into editor.", false)
		var toast_cb: Variant = refs.get("show_toast")
		if toast_cb is Callable:
			(toast_cb as Callable).call("Loaded caliper-bench/1 template into editor.", false)
	)
	btn_row.add_child(tpl_bench)

	var exp_pico_save := HudThemeHelpers.make_chip_button("Export Pico 2 (.py)", "SaveExportPico2Btn", HudThemeHelpers.COL_EMERALD, false)
	exp_pico_save.pressed.connect(func() -> void: _invoke_cb(refs, "on_export_pico2_config"))
	btn_row.add_child(exp_pico_save)

	var exp_pico_zip := HudThemeHelpers.make_chip_button("Download Pico 2 Flash Bundle (.zip)", "Pico2FlashBundleBtn", HudThemeHelpers.COL_CYAN, false)
	exp_pico_zip.tooltip_text = "Download turnkey Pico 2 MicroPython flash bundle ZIP (routes/*.rt, field_tables_sim_export.py, config_sim_export.py)"
	exp_pico_zip.pressed.connect(func() -> void: _invoke_cb(refs, "on_export_pico2_flash_bundle"))
	btn_row.add_child(exp_pico_zip)

	var exp_rep_btn := HudThemeHelpers.make_chip_button("Export Replay JSON", "SaveExportReplayBtn", HudThemeHelpers.COL_AMBER, false)
	exp_rep_btn.tooltip_text = "Export recorded 20 Hz arena-sim/replay/1 JSON trace"
	exp_rep_btn.pressed.connect(func() -> void: _invoke_cb(refs, "on_export_replay_json"))
	btn_row.add_child(exp_rep_btn)

	var imp_rep_btn := HudThemeHelpers.make_chip_button("Import Replay JSON", "ImportReplayJsonBtn", HudThemeHelpers.COL_CYAN, false)
	imp_rep_btn.tooltip_text = "Load an arena-sim/replay/1 JSON trace from the editor and open Replay Scrubber"
	imp_rep_btn.pressed.connect(func() -> void: _invoke_cb(refs, "on_import_replay_json"))
	btn_row.add_child(imp_rep_btn)

	var exp_mlog_btn := HudThemeHelpers.make_chip_button("Export Mission Log (.jsonl)", "ExportMissionLogBtn", HudThemeHelpers.COL_EMERALD, false)
	exp_mlog_btn.tooltip_text = "Download canonical schemas/mission-log-v1.json JSONL compatible with software/stockcar/replay.py & tools/replay-log.py"
	exp_mlog_btn.pressed.connect(func() -> void: _invoke_cb(refs, "on_export_mission_log"))
	btn_row.add_child(exp_mlog_btn)

	var imp_mlog_btn := HudThemeHelpers.make_chip_button("Import Mission Log (.jsonl)", "ImportMissionLogBtn", HudThemeHelpers.COL_CYAN, false)
	imp_mlog_btn.tooltip_text = "Reconstruct and scrub a canonical schemas/mission-log-v1.json JSONL run in 3D via EKF replay"
	imp_mlog_btn.pressed.connect(func() -> void: _invoke_cb(refs, "on_import_mission_log"))
	btn_row.add_child(imp_mlog_btn)

	var chk_pico2_rl := CheckButton.new()
	chk_pico2_rl.name = "Pico2IncludeRlPolicyCheck"
	chk_pico2_rl.text = "Include Active RL Policy (rl_policy_sim_export.py)"
	chk_pico2_rl.button_pressed = false
	chk_pico2_rl.clip_text = true
	chk_pico2_rl.custom_minimum_size = Vector2(40.0, 26.0)
	chk_pico2_rl.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	chk_pico2_rl.add_theme_font_size_override("font_size", 11)
	chk_pico2_rl.tooltip_text = "Opt-in: append MicroPython-safe rl_policy_sim_export.py (11th entry) to the Pico 2 Flash Bundle ZIP when an RL controller is active"
	chk_pico2_rl.toggled.connect(func(on: bool) -> void:
		exp_pico_zip.tooltip_text = (
			"Download turnkey Pico 2 MicroPython flash bundle ZIP (11 files: routes/*.rt, field_tables_sim_export.py, config_sim_export.py + rl_policy_sim_export.py)"
			if on
			else "Download turnkey Pico 2 MicroPython flash bundle ZIP (10 files: routes/*.rt, field_tables_sim_export.py, config_sim_export.py)"
		)
		var status_msg := (
			"Pico 2 Flash Bundle set to 11 files (+ rl_policy_sim_export.py when RL controller is active)."
			if on
			else "Pico 2 Flash Bundle set to standard 10 files (routes + field tables + config)."
		)
		var set_status_cb: Variant = refs.get("set_save_status_text")
		if set_status_cb is Callable:
			(set_status_cb as Callable).call(status_msg, false)
		else:
			var st_lbl := refs.get("lbl_save_status") as Label
			if st_lbl != null:
				st_lbl.text = status_msg
				st_lbl.add_theme_color_override("font_color", HudThemeHelpers.COL_CYAN)
	)
	act_card.add_child(chk_pico2_rl)
	refs["chk_pico2_include_rl"] = chk_pico2_rl

	var lbl_custom_policy_meta := HudThemeHelpers.make_label("Custom RL: none loaded", HudThemeHelpers.COL_MUTED, 11)
	lbl_custom_policy_meta.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	lbl_custom_policy_meta.custom_minimum_size = Vector2(40.0, 0.0)
	lbl_custom_policy_meta.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	act_card.add_child(lbl_custom_policy_meta)
	refs["lbl_custom_policy_meta"] = lbl_custom_policy_meta

	var rl_hint := HudThemeHelpers.make_label(
		"Built-in synthetic CEM policies (disjoint train seeds 0-5; 120 Hz Jolt eval on arena seeds): rl_single_plush_cem.json & rl_compact_8_5_cem.json (read from policy metadata on refresh). Sealed legacy 2D catalog policies rl_v2 & rl_v3_primary stall at pre-flag WAIT_START in 120 Hz Jolt oracle (0/5, 10.0/390). Train via train_modular_rl.py.",
		HudThemeHelpers.COL_MUTED,
		11
	)
	rl_hint.name = "RlTrainerHintLabel"
	rl_hint.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	rl_hint.custom_minimum_size = Vector2(40.0, 0.0)
	rl_hint.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	act_card.add_child(rl_hint)
	refs["rl_hint"] = rl_hint

	act_card.add_child(json_text_edit)

	var lbl_save_status := HudThemeHelpers.make_label("", HudThemeHelpers.COL_CYAN, 11)
	lbl_save_status.name = "SaveStatusLabel"
	lbl_save_status.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	lbl_save_status.custom_minimum_size = Vector2(40.0, 0.0)
	lbl_save_status.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	act_card.add_child(lbl_save_status)
	refs["lbl_save_status"] = lbl_save_status

	# Item 22: Opt-in Browser Storage Vault (NEVER auto-restores over boot defaults!)
	var vault_card := HudThemeHelpers.make_section_card(page, "Browser Workspace Vault (Opt-In Only)")
	var vault_btn_row := HFlowContainer.new()
	vault_btn_row.add_theme_constant_override("h_separation", 6)
	vault_btn_row.add_theme_constant_override("v_separation", 4)
	vault_card.add_child(vault_btn_row)

	var btn_vault_save := HudThemeHelpers.make_chip_button("Save Workspace", "VaultSaveBtn", HudThemeHelpers.COL_EMERALD, false)
	btn_vault_save.tooltip_text = "Explicitly save scenario, run ledger, caliper fit, and CEM snapshots into browser storage"
	btn_vault_save.pressed.connect(func() -> void:
		var m_node := refs.get("main") as Node
		if m_node != null and m_node.has_method("save_workspace_to_vault"):
			var res: Variant = m_node.call("save_workspace_to_vault")
			var toast_cb: Variant = refs.get("show_toast")
			if toast_cb is Callable and res is Dictionary:
				var d := res as Dictionary
				if bool(d.get("blocked", false)):
					(toast_cb as Callable).call("Browser storage blocked (SecurityError/private mode) — workspace kept in memory only.", true)
				else:
					(toast_cb as Callable).call("Saved workspace to opt-in browser vault (%d B)." % int(d.get("bytes", 0)), false)
	)
	vault_btn_row.add_child(btn_vault_save)

	var btn_vault_restore := HudThemeHelpers.make_chip_button("Restore Saved Workspace", "VaultRestoreBtn", HudThemeHelpers.COL_CYAN, false)
	btn_vault_restore.tooltip_text = "Explicitly restore saved scenario, run ledger & CEM snapshots (never runs automatically on boot)"
	btn_vault_restore.pressed.connect(func() -> void:
		var m_node := refs.get("main") as Node
		if m_node != null and m_node.has_method("restore_workspace_from_vault"):
			var res: Variant = m_node.call("restore_workspace_from_vault")
			var toast_cb: Variant = refs.get("show_toast")
			if toast_cb is Callable and res is Dictionary:
				var d := res as Dictionary
				if bool(d.get("ok", false)):
					(toast_cb as Callable).call("Restored saved workspace (%d runs, %d CEM snapshots)." % [int(d.get("restored_runs", 0)), int(d.get("restored_snapshots", 0))], false)
				else:
					(toast_cb as Callable).call("Restore failed: %s" % str(d.get("error", "no saved workspace")), true)
	)
	vault_btn_row.add_child(btn_vault_restore)

	var btn_vault_clear := HudThemeHelpers.make_chip_button("Clear Saved Browser Data", "VaultClearBtn", HudThemeHelpers.COL_RED, false)
	btn_vault_clear.tooltip_text = "Erase saved arena_sim_vault_v1 data from browser storage"
	btn_vault_clear.pressed.connect(func() -> void:
		call_main.call("clear_workspace_vault", [])
		var toast_cb: Variant = refs.get("show_toast")
		if toast_cb is Callable:
			(toast_cb as Callable).call("Cleared saved browser vault data.", false)
	)
	vault_btn_row.add_child(btn_vault_clear)

	var lbl_vault_status := HudThemeHelpers.make_label("Opt-in vault idle (boot defaults preserved; never auto-restores).", HudThemeHelpers.COL_MUTED, 11)
	lbl_vault_status.name = "VaultStatusLabel"
	lbl_vault_status.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	lbl_vault_status.custom_minimum_size = Vector2(40.0, 0.0)
	lbl_vault_status.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	vault_card.add_child(lbl_vault_status)
	refs["lbl_vault_status"] = lbl_vault_status


func _phys_hz(state: Dictionary) -> int:
	var hz := int(state.get("physics_hz", 0))
	return hz if hz > 0 else 80


func _phys_desc(state: Dictionary) -> String:
	var desc := str(state.get("physics_desc", ""))
	if not desc.is_empty():
		return desc
	var hz := _phys_hz(state)
	return "%d Hz (%s, 20 Hz control)" % [hz, "10x substepped pico2" if hz >= 200 else "4x substepped 2.5D"]


func _phys_label(state: Dictionary) -> String:
	var label := str(state.get("physics_label", ""))
	if not label.is_empty():
		return label
	var hz := _phys_hz(state)
	return "%d Hz %s" % [hz, "pico2" if hz >= 200 else "2.5D"]


func _snap_phys_label(snapshot: Dictionary) -> String:
	var hz := int(snapshot.get("physics_hz", 0))
	if hz <= 0:
		hz = 80
	return "%d Hz %s" % [hz, "pico2" if hz >= 200 else "2.5D"]


func _invoke_cb(refs: Dictionary, key: String) -> void:
	var cb: Variant = refs.get(key)
	if cb is Callable:
		(cb as Callable).call()


func refresh(diag: Dictionary, _main: Node, refs: Dictionary) -> void:
	var rl_inspector_panel := refs.get("rl_inspector_panel") as RlInspectorPanel
	if rl_inspector_panel != null:
		var insp_raw: Variant = diag.get("policy_inspection", {})
		if insp_raw is Dictionary:
			rl_inspector_panel.update_inspection(insp_raw as Dictionary)

	var cem_status_lbl := refs.get("cem_status_lbl") as Label
	var cem_progress := refs.get("cem_progress") as ProgressBar
	if cem_status_lbl != null and cem_progress != null:
		var bc_raw: Variant = diag.get("browser_cem", {})
		var bc: Dictionary = (bc_raw as Dictionary) if (bc_raw is Dictionary) else {}
		var bd_raw: Variant = diag.get("batch_duel", {})
		var bd: Dictionary = (bd_raw as Dictionary) if (bd_raw is Dictionary) else {}
		var bs_raw: Variant = diag.get("batch_sweep", {})
		var bs_active := bool((bs_raw as Dictionary).get("active", false)) if (bs_raw is Dictionary) else false
		var bc_act := bool(bc.get("active", false))
		var bc_fin := bool(bc.get("finished", false))
		var bc_has := bool(bc.get("has_policy", false))
		var bc_phys_desc := _phys_desc(bc)
		var bc_phys_lbl := _phys_label(bc)
		var bc_hist_raw: Variant = bc.get("history", [])
		var bc_has_gen := (bc_hist_raw is Array) and not (bc_hist_raw as Array).is_empty()
		var bd_act := bool(bd.get("active", false))
		var bd_hz := int(bd.get("surrogate_physics_hz", 0))
		if bd_hz <= 0:
			bd_hz = 80
		var bd_phys := "%d Hz %s / 20 Hz ctrl" % [bd_hz, "pico2" if bd_hz >= 200 else "2.5D"]
		var raw_snaps: Variant = diag.get("browser_cem_snapshots", [])
		var snaps: Array = (raw_snaps as Array) if (raw_snaps is Array) else []
		var sel_id := str(diag.get("selected_cem_snapshot_id", ""))
		var has_selected_snap := (not snaps.is_empty()) and (not sel_id.is_empty())
		cem_progress.value = float(bc.get("progress_frac", 0.0)) * 100.0

		var cem_preset_opt := refs.get("cem_preset_opt") as OptionButton
		var cem_preset_ids: Array = refs.get("cem_preset_ids", []) as Array
		if cem_preset_opt != null:
			cem_preset_opt.disabled = bc_act
			var active_preset := str(bc.get("preset_id", ""))
			var p_match := cem_preset_ids.find(active_preset)
			if p_match >= 0 and p_match < cem_preset_opt.item_count and cem_preset_opt.selected != p_match and bc_act:
				cem_preset_opt.select(p_match)

		var cem_cancel_btn := refs.get("cem_cancel_btn") as Button
		if cem_cancel_btn != null:
			cem_cancel_btn.visible = bc_act
		var cem_train_btn := refs.get("cem_train_btn") as Button
		if cem_train_btn != null:
			cem_train_btn.disabled = bc_act
		var cem_load_btn := refs.get("cem_load_btn") as Button
		if cem_load_btn != null:
			cem_load_btn.disabled = (not bc_has and not has_selected_snap) or bc_act
		var cem_duel_btn := refs.get("cem_duel_btn") as Button
		if cem_duel_btn != null:
			cem_duel_btn.disabled = (not (bc_has and bc_has_gen) and not has_selected_snap) or bc_act or bd_act or bs_active
		var cem_export_btn := refs.get("cem_export_btn") as Button
		if cem_export_btn != null:
			cem_export_btn.disabled = (not bc_has and not has_selected_snap) or bc_act

		if bc_act:
			cem_status_lbl.text = "Training Gen %d/%d · Cand %d/%d (%d/%d evals) · Best %.1f/390 · synthetic %s..." % [
				int(bc.get("current_generation", 0)) + 1,
				int(bc.get("generations", 4)),
				int(bc.get("current_candidate", 0)) + 1,
				int(bc.get("pop_size", 8)),
				int(bc.get("completed_evals", 0)),
				int(bc.get("total_evals", 1)),
				float(bc.get("best_score", 0.0)),
				bc_phys_desc,
			]
			cem_status_lbl.add_theme_color_override("font_color", HudThemeHelpers.COL_CYAN)
		elif bc_fin and bc_has:
			cem_status_lbl.text = "Done — %d gen · synthetic %s · Best %.1f/390 (fit %.1f, DONE %d%%) — ready to Load & Duel!" % [
				int(bc.get("generations", 4)),
				bc_phys_desc,
				float(bc.get("best_score", 0.0)),
				float(bc.get("best_fitness", 0.0)),
				int(roundf(float(bc.get("best_done_rate", 0.0)) * 100.0)),
			]
			cem_status_lbl.add_theme_color_override("font_color", HudThemeHelpers.COL_EMERALD)
		elif bc_has:
			cem_status_lbl.text = "Paused/Stopped — synthetic %s · Best %.1f/390 (fit %.1f) available to Load." % [
				bc_phys_desc,
				float(bc.get("best_score", 0.0)),
				float(bc.get("best_fitness", 0.0)),
			]
			cem_status_lbl.add_theme_color_override("font_color", HudThemeHelpers.COL_AMBER)
		else:
			cem_status_lbl.text = "Idle — click Train Custom RL to evolve an ego-symmetric rl-policy/1 live in-browser on synthetic %s." % bc_phys_desc
			cem_status_lbl.add_theme_color_override("font_color", HudThemeHelpers.COL_MUTED)

		var cem_chart_panel := refs.get("cem_chart_panel") as CemFitnessChartPanel
		if cem_chart_panel != null:
			cem_chart_panel.update_trainer_state(bc)

		var cem_duel_lbl := refs.get("cem_duel_lbl") as Label
		if cem_duel_lbl != null:
			var bc_pid := str(bc.get("policy_id", ""))
			var sel_snap_id := str(diag.get("selected_cem_snapshot_id", ""))
			var active_cem_pid := sel_snap_id if not sel_snap_id.is_empty() else bc_pid
			var bd_src_pid := str(bd.get("source_policy_id", ""))
			var bd_src_pid_a := str(bd.get("source_policy_id_a", ""))
			var is_cem_duel := (
				bool(bd.get("is_duel", false))
				and str(bd.get("controller_b", "")) == "custom_rl_policy"
				and not bd_src_pid.is_empty()
				and (bd_src_pid == bc_pid or bd_src_pid == active_cem_pid)
			)
			if is_cem_duel and bd_act:
				var vs_tag := "Snap A vs Snap B" if not bd_src_pid_a.is_empty() else "Classical vs Browser CEM"
				cem_duel_lbl.text = "Held-Out Duel (%s, %s): %d/%d unseen pairs complete..." % [
					vs_tag,
					bd_phys,
					int(bd.get("completed_pairs", 0)),
					int(bd.get("total_pairs", 5)),
				]
				cem_duel_lbl.add_theme_color_override("font_color", HudThemeHelpers.COL_CYAN)
			elif is_cem_duel and int(bd.get("completed_pairs", 0)) > 0:
				var d_mean := float(bd.get("delta_mean", 0.0))
				var pair_tokens: PackedStringArray = PackedStringArray()
				for p_item in (bd.get("pairs", []) as Array):
					if p_item is Dictionary:
						var pd: Dictionary = p_item as Dictionary
						pair_tokens.append("%d:%d/%d" % [int(pd.get("seed", 0)), int(pd.get("pts_a", 0)), int(pd.get("pts_b", 0))])
				var per_seed_str := (" | Seeds(A/B): " + " · ".join(pair_tokens)) if not pair_tokens.is_empty() else ""
				var lbl_a := "SnapA" if not bd_src_pid_a.is_empty() else "Cls"
				var lbl_b := "SnapB" if not bd_src_pid_a.is_empty() else "CEM"
				cem_duel_lbl.text = "Held-Out Eval (%d seeds) [%s]: %s %.1f vs %s %.1f (Δ %+.1f · W/T/L %d/%d/%d)%s" % [
					int(bd.get("completed_pairs", 0)),
					bd_phys,
					lbl_a,
					float(bd.get("mean_a", 0.0)),
					lbl_b,
					float(bd.get("mean_b", 0.0)),
					d_mean,
					int(bd.get("wins_b", 0)),
					int(bd.get("ties", 0)),
					int(bd.get("losses_b", 0)),
					per_seed_str,
				]
				cem_duel_lbl.add_theme_color_override("font_color", HudThemeHelpers.COL_EMERALD if d_mean >= 0.0 else HudThemeHelpers.COL_AMBER)
			elif (bc_has and bc_has_gen) or has_selected_snap:
				cem_duel_lbl.text = "Held-out eval seeds 100-104 ready — click Duel vs Classical (100-104)."
				cem_duel_lbl.add_theme_color_override("font_color", HudThemeHelpers.COL_MUTED)
			else:
				cem_duel_lbl.text = "Held-out A/B eval (100-104): train first to duel vs Classical."
				cem_duel_lbl.add_theme_color_override("font_color", HudThemeHelpers.COL_MUTED)

		var cem_snapshot_opt := refs.get("cem_snapshot_opt") as OptionButton
		var cem_snapshot_ids: Array = refs.get("cem_snapshot_ids", []) as Array
		if cem_snapshot_opt != null:
			var new_ids: Array[String] = []
			var sig_parts: PackedStringArray = PackedStringArray()
			for sn_v in snaps:
				if sn_v is Dictionary:
					var sn_d: Dictionary = sn_v as Dictionary
					var pid_s := str(sn_d.get("policy_id", ""))
					var ev_s0: Dictionary = sn_d.get("eval_summary", {}) as Dictionary
					new_ids.append(pid_s)
					sig_parts.append("%s|%.1f|%d|%.1f|%s|%s|%d" % [
						pid_s,
						float(sn_d.get("best_score", 0.0)),
						int(ev_s0.get("completed_pairs", 0)),
						float(ev_s0.get("mean_b", 0.0)),
						"1" if bool(sn_d.get("world_mismatch", false)) else "0",
						"1" if bool(sn_d.get("chassis_mismatch", false)) else "0",
						int(sn_d.get("physics_hz", 0)),
					])
			var snap_sig := ";".join(sig_parts)
			if new_ids != cem_snapshot_ids or snap_sig != str(refs.get("cem_snapshot_sig", "")) or (cem_snapshot_opt.item_count == 0):
				refs["cem_snapshot_ids"] = new_ids
				cem_snapshot_ids = new_ids
				refs["cem_snapshot_sig"] = snap_sig
				cem_snapshot_opt.clear()
				if snaps.is_empty():
					cem_snapshot_opt.add_item("(no snapshots yet)")
				else:
					for sn_v in snaps:
						if sn_v is Dictionary:
							var sn: Dictionary = sn_v as Dictionary
							var ev_s: Dictionary = sn.get("eval_summary", {}) as Dictionary
							var ev_tag := (" · eval %.0f" % float(ev_s.get("mean_b", 0.0))) if int(ev_s.get("completed_pairs", 0)) > 0 else ""
							var mis_tag := ""
							if bool(sn.get("chassis_mismatch", false)) and bool(sn.get("world_mismatch", false)):
								mis_tag = " [diff chassis+world]"
							elif bool(sn.get("chassis_mismatch", false)):
								mis_tag = " [diff chassis]"
							elif bool(sn.get("world_mismatch", false)):
								mis_tag = " [diff world]"
							cem_snapshot_opt.add_item("%s s%d [%s] (%.0f%s)%s" % [
								str(sn.get("preset_id", "cem")),
								int(sn.get("master_seed", 42)),
								_snap_phys_label(sn),
								float(sn.get("best_score", 0.0)),
								ev_tag,
								mis_tag,
							])
			cem_snapshot_opt.disabled = snaps.is_empty() or bc_act
			var sel_idx := cem_snapshot_ids.find(sel_id)
			if sel_idx >= 0 and sel_idx < cem_snapshot_opt.item_count:
				cem_snapshot_opt.select(sel_idx)
			var cem_snap_load_btn := refs.get("cem_snap_load_btn") as Button
			if cem_snap_load_btn != null:
				cem_snap_load_btn.disabled = snaps.is_empty() or bc_act
			var cem_snap_duel_btn := refs.get("cem_snap_duel_btn") as Button
			if cem_snap_duel_btn != null:
				cem_snap_duel_btn.disabled = snaps.size() < 2 or bc_act or bd_act or bs_active
			var cem_snapshots_lbl := refs.get("cem_snapshots_lbl") as Label
			if cem_snapshots_lbl != null:
				if snaps.is_empty():
					cem_snapshots_lbl.text = "Session snapshots (synthetic %s): train 1+ presets to switch or duel policies in-browser." % bc_phys_lbl
				else:
					var lines_sn: PackedStringArray = PackedStringArray()
					for sn_v in snaps:
						if sn_v is Dictionary:
							var sn: Dictionary = sn_v as Dictionary
							var mark := "*" if str(sn.get("policy_id", "")) == sel_id else " "
							var ev_d: Dictionary = sn.get("eval_summary", {}) as Dictionary
							var ev_txt := (" | eval %.1f (Δ%+.1f)" % [float(ev_d.get("mean_b", 0.0)), float(ev_d.get("delta_mean", 0.0))]) if int(ev_d.get("completed_pairs", 0)) > 0 else ""
							var mis_s := ""
							if bool(sn.get("chassis_mismatch", false)) or bool(sn.get("world_mismatch", false)):
								mis_s = " [diff]"
							lines_sn.append("%s%s s%d [%s] train=%s %.0f%s%s" % [
								mark,
								str(sn.get("preset_id", "cem")),
								int(sn.get("master_seed", 42)),
								_snap_phys_label(sn),
								str(sn.get("train_seeds", [])),
								float(sn.get("best_score", 0.0)),
								ev_txt,
								mis_s,
							])
					cem_snapshots_lbl.text = "Snapshots (%d): %s" % [snaps.size(), " ; ".join(lines_sn)]

	var lbl_vault_status := refs.get("lbl_vault_status") as Label
	if lbl_vault_status != null:
		var v_saved := bool(diag.get("vault_has_saved", false))
		var v_stat := str(diag.get("vault_status", "idle"))
		lbl_vault_status.text = "Vault: %s | saved=%s | auto_restored=%s" % [
			v_stat,
			"YES" if v_saved else "NO",
			"YES" if bool(diag.get("vault_auto_restored", false)) else "NO (boot clean)",
		]
		lbl_vault_status.add_theme_color_override("font_color", HudThemeHelpers.COL_EMERALD if v_saved else HudThemeHelpers.COL_MUTED)

	var rl_hint_lbl := refs.get("rl_hint") as Label
	if rl_hint_lbl != null:
		var brl: Dictionary = diag.get("bundled_rl_summary", {}) as Dictionary
		if not brl.is_empty():
			var sp_meta: Dictionary = brl.get("rl_single_plush", {}) as Dictionary
			var c85_meta: Dictionary = brl.get("rl_compact_8_5", {}) as Dictionary
			var leg: Dictionary = brl.get("legacy_2d_jolt_oracle", {}) as Dictionary
			var sp_j: Dictionary = sp_meta.get("jolt_eval_120hz", {}) as Dictionary
			var c85_j: Dictionary = c85_meta.get("jolt_eval_120hz", {}) as Dictionary
			var sp_or: Dictionary = sp_j.get("oracle", {}) as Dictionary
			var sp_sr: Dictionary = sp_j.get("sensed_rl", {}) as Dictionary
			var c85_or: Dictionary = c85_j.get("oracle", {}) as Dictionary
			var c85_sr: Dictionary = c85_j.get("sensed_rl", {}) as Dictionary
			var v2_d: Dictionary = leg.get("rl_v2", {}) as Dictionary
			var v3_d: Dictionary = leg.get("rl_v3_primary", {}) as Dictionary
			rl_hint_lbl.text = "Built-in synthetic CEM (seeds 100-119 @ 120 Hz Jolt, 190mm): rl_single_plush_cem.json oracle %d/%d DONE (mean %.1f/390), --sensed-rl %d/%d (%.1f) | rl_compact_8_5_cem.json oracle %d/%d (mean %.1f/390, %.1fs), --sensed-rl %d/%d (%.1f). Legacy 2D catalog rl_v2 (%d/%d, %.1f/390) & rl_v3_primary (%d/%d, %.1f/390) stall at pre-flag WAIT_START in 120 Hz Jolt oracle." % [
				int(sp_or.get("done", 0)), int(sp_or.get("n", 0)), float(sp_or.get("mean_score", 0.0)),
				int(sp_sr.get("done", 0)), int(sp_sr.get("n", 0)), float(sp_sr.get("mean_score", 0.0)),
				int(c85_or.get("done", 0)), int(c85_or.get("n", 0)), float(c85_or.get("mean_score", 0.0)), float(c85_or.get("mean_done_s", 0.0)),
				int(c85_sr.get("done", 0)), int(c85_sr.get("n", 0)), float(c85_sr.get("mean_score", 0.0)),
				int(v2_d.get("done", 0)), int(v2_d.get("n", 5)), float(v2_d.get("mean_score", 10.0)),
				int(v3_d.get("done", 0)), int(v3_d.get("n", 5)), float(v3_d.get("mean_score", 10.0)),
			]

	var lbl_custom_policy_meta := refs.get("lbl_custom_policy_meta") as Label
	if lbl_custom_policy_meta == null:
		return
	var loaded := bool(diag.get("custom_policy_loaded", false))
	if not loaded:
		lbl_custom_policy_meta.text = "Custom RL: none loaded (trainable CEM: rl_single_plush, rl_compact_8_5; legacy 2D stall 0/5: rl_v2, rl_v3_primary)"
		lbl_custom_policy_meta.add_theme_color_override("font_color", HudThemeHelpers.COL_MUTED)
	else:
		var meta: Dictionary = diag.get("custom_policy_meta", {})
		lbl_custom_policy_meta.text = "Custom RL Loaded: %s | World: %s | robot_config_sha256: %s" % [
			str(meta.get("policy_id", "custom_rl")),
			str(meta.get("training_world_id", "")),
			str(meta.get("robot_config_sha256", "")),
		]
		lbl_custom_policy_meta.add_theme_color_override("font_color", HudThemeHelpers.COL_EMERALD)
