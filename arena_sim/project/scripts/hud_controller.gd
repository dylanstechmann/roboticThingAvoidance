class_name HudController
extends CanvasLayer

## Meeting-ready Pit-Wall HUD, modular configurator drawer, exploded BOM &
## caliper checklist, Build Mode controls, Soft-Contact slot, Save/RL/Telemetry
## modal, and adaptive mobile touch controls for arena_sim.
##
## Coordinates modular UI presenters under scripts/hud/:
##   HudThemeHelpers, HudOverlayWidgets, HudWorldTab, HudPartsTab,
##   HudAssemblyTab, HudBuildTab, HudSoftContactTab, HudSaveRlTab.

signal preset_requested(preset_id: String)
signal drawer_changed(drawer_id: String)

const PROVENANCE_NOTICE := HudThemeHelpers.PROVENANCE_NOTICE
const PROVENANCE_NOTICE_COMPACT := HudThemeHelpers.PROVENANCE_NOTICE_COMPACT

const PRESET_DEFS := HudOverlayWidgets.PRESET_DEFS
const DRAWER_TABS := HudOverlayWidgets.DRAWER_TABS
const CONTROLLER_DEFS := HudWorldTab.CONTROLLER_DEFS
const DIVIDER_LABELS := HudWorldTab.DIVIDER_LABELS
const SPEED_PRESETS := HudWorldTab.SPEED_PRESETS
const CAMERA_MODES := HudWorldTab.CAMERA_MODES
const OVERLAY_DEFS := HudWorldTab.OVERLAY_DEFS
const ORBIT_VIEWPOINT_DEFS := HudWorldTab.ORBIT_VIEWPOINT_DEFS
const LIGHTING_MOOD_DEFS := HudWorldTab.LIGHTING_MOOD_DEFS
const BUILD_PALETTE := HudBuildTab.BUILD_PALETTE
const OBSTACLE_PRESET_DEFS := HudWorldTab.OBSTACLE_PRESET_DEFS
const CALIPER_CHECKLIST_ITEMS := HudAssemblyTab.CALIPER_CHECKLIST_ITEMS
const SOFT_BENCH_DEFS := HudSoftContactTab.SOFT_BENCH_DEFS
const SOFT_BACKEND_DEFS := HudSoftContactTab.SOFT_BACKEND_DEFS
const SOFT_CMD_DEFS := HudSoftContactTab.SOFT_CMD_DEFS

const COL_BG_DARK := HudThemeHelpers.COL_BG_DARK
const COL_BG_CARD := HudThemeHelpers.COL_BG_CARD
const COL_BG_INPUT := HudThemeHelpers.COL_BG_INPUT
const COL_BORDER := HudThemeHelpers.COL_BORDER
const COL_TEXT := HudThemeHelpers.COL_TEXT
const COL_MUTED := HudThemeHelpers.COL_MUTED
const COL_EMERALD := HudThemeHelpers.COL_EMERALD
const COL_AMBER := HudThemeHelpers.COL_AMBER
const COL_RED := HudThemeHelpers.COL_RED
const COL_RED_TEXT := HudThemeHelpers.COL_RED_TEXT
const COL_CYAN := HudThemeHelpers.COL_CYAN

const TOAST_DEFAULT_DURATION_S := HudOverlayWidgets.TOAST_DEFAULT_DURATION_S
const TOAST_ERROR_DURATION_S := HudOverlayWidgets.TOAST_ERROR_DURATION_S
const TOAST_FADE_S := HudOverlayWidgets.TOAST_FADE_S
const PIP_REFRESH_INTERVAL_S := HudOverlayWidgets.PIP_REFRESH_INTERVAL_S

var _main: Node = null
var _catalog: ArenaCatalog = null
var _build_mode: BuildModeController = null

var _ui_built: bool = false
var _syncing_ui: bool = false
var _active_drawer: String = ""
var _active_preset: String = "run_match"
var _last_diag: Dictionary = {}
var _compact_top_bar: bool = false

var _overlays: HudOverlayWidgets = HudOverlayWidgets.new()
var _world_tab: HudWorldTab = HudWorldTab.new()
var _parts_tab: HudPartsTab = HudPartsTab.new()
var _assembly_tab: HudAssemblyTab = HudAssemblyTab.new()
var _build_tab: HudBuildTab = HudBuildTab.new()
var _soft_contact_tab: HudSoftContactTab = HudSoftContactTab.new()
var _save_rl_tab: HudSaveRlTab = HudSaveRlTab.new()

var _refs: Dictionary = {}
var _root: Control = null


func _ready() -> void:
	layer = 10
	_ensure_ui_built()
	_overlays.detect_touch_platform(_refs)
	_connect_viewport_resize()
	_overlays.sync_touch_visibility(self, _refs)
	apply_responsive_mobile_layout()


func _exit_tree() -> void:
	if is_inside_tree():
		var tree := get_tree()
		if tree != null and tree.root != null and get_viewport() == tree.root:
			tree.root.content_scale_factor = 1.0


func setup(
	main_node: Node,
	catalog: ArenaCatalog,
	build_mode: BuildModeController
) -> void:
	_main = main_node
	_catalog = catalog
	_refs["main"] = main_node
	_refs["catalog"] = catalog
	_bind_build_mode(build_mode)
	_ensure_ui_built()
	_overlays.detect_touch_platform(_refs)
	_connect_viewport_resize()
	_world_tab.populate_catalog(_catalog, _refs)
	_overlays.sync_touch_visibility(self, _refs)
	apply_responsive_mobile_layout()


func _process(delta: float) -> void:
	_overlays.process_tick(delta, _main, _refs, Callable(self, "_call_main"))


# ==============================================================================
# Public API (Main, Tests, and Task 8 Bridge)
# ==============================================================================

func get_active_drawer() -> String:
	return _active_drawer


func set_active_drawer(drawer_id: String) -> void:
	_ensure_ui_built()
	var res := _overlays.set_active_drawer(self, drawer_id, _refs)
	if not bool(res.get("valid", false)):
		return
	_active_drawer = str(res.get("active_drawer", ""))
	if bool(res.get("changed", false)):
		drawer_changed.emit(_active_drawer)


func set_active_preset_highlight(preset_id: String) -> void:
	_active_preset = preset_id
	_overlays.set_active_preset_highlight(preset_id, _refs)


func is_experimental_badge_visible() -> bool:
	var banner := _refs.get("placeholder_banner") as PanelContainer
	return banner != null and banner.visible


func is_touch_controls_visible() -> bool:
	var touch_hud := _refs.get("mobile_touch_hud") as Control
	return touch_hud != null and touch_hud.visible


func is_pip_fpv_visible() -> bool:
	var pip_panel := _refs.get("pip_fpv_panel") as PanelContainer
	return pip_panel != null and pip_panel.visible


func get_pip_fpv_viewport() -> SubViewport:
	return _refs.get("pip_fpv_viewport") as SubViewport


func is_replay_bar_visible() -> bool:
	var replay_bar := _refs.get("replay_bar") as PanelContainer
	return replay_bar != null and replay_bar.visible


func set_touch_controls_forced(forced: Variant) -> void:
	_ensure_ui_built()
	if forced == null:
		_refs["touch_override"] = -1
	elif bool(forced):
		_refs["touch_override"] = 1
	else:
		_refs["touch_override"] = 0
	_overlays.sync_touch_visibility(self, _refs)
	apply_responsive_mobile_layout()


func get_virtual_drive_input() -> Dictionary:
	return _overlays.get_virtual_drive_input(_refs)


func is_text_input_focused() -> bool:
	if not is_inside_tree():
		return false
	var vp := get_viewport()
	if vp == null:
		return false
	var fo := vp.gui_get_focus_owner()
	return fo != null and (fo is LineEdit or fo is TextEdit)


func get_soft_contact_slot() -> VBoxContainer:
	_ensure_ui_built()
	return _refs.get("soft_contact_slot") as VBoxContainer


func set_soft_contact_slot_content(custom_panel: Control) -> void:
	_ensure_ui_built()
	_soft_contact_tab.set_soft_contact_slot_content(custom_panel, _refs)


func show_toast(message: String, is_error: bool = false, duration_s: float = -1.0) -> void:
	_ensure_ui_built()
	_overlays.show_toast(self, message, is_error, duration_s, _refs)


func hide_toast() -> void:
	_overlays.hide_toast(_refs)


func set_save_status_text(message: String, is_error: bool = false) -> void:
	_ensure_ui_built()
	var lbl := _save_status_lbl()
	if lbl != null:
		lbl.text = HudThemeHelpers.clamp_toast_text(message, 240) if not message.is_empty() else ""
		lbl.add_theme_color_override("font_color", COL_RED_TEXT if is_error else COL_CYAN)


func set_active_demo_highlight(demo_id: String) -> void:
	_world_tab.set_active_demo_highlight(demo_id, _refs)


static func compute_responsive_content_scale(
	css_size: Vector2,
	base_size: Vector2 = Vector2(1280.0, 720.0)
) -> float:
	return HudOverlayWidgets.compute_responsive_content_scale(css_size, base_size)


func apply_responsive_mobile_layout(viewport_size: Vector2 = Vector2.ZERO) -> bool:
	_ensure_ui_built()
	var is_port := _overlays.apply_responsive_mobile_layout(self, _refs, viewport_size)
	_compact_top_bar = bool(_refs.get("compact_top_bar", false))
	return is_port


func refresh_from_diagnostics(diag: Dictionary) -> void:
	_ensure_ui_built()
	_last_diag = diag.duplicate(true)
	_refs["last_diag"] = _last_diag
	var prev_sync := _syncing_ui
	_syncing_ui = true
	_refs["syncing_ui"] = true

	_overlays.refresh_top_bar(diag, _refs)
	_world_tab.refresh(diag, _main, _refs)
	_parts_tab.refresh(diag, _main, _refs)
	_assembly_tab.refresh(diag, _main, _refs)
	_build_tab.refresh(diag, _main, _refs)
	_soft_contact_tab.refresh(diag, _main, _refs)
	_save_rl_tab.refresh(diag, _main, _refs)
	_overlays.refresh_replay_bar(diag, _refs)
	_overlays.refresh_pip_fpv(diag, _main, _refs)
	_overlays.refresh_minimap(diag, _refs)
	_overlays.refresh_live_mode_pill(diag, _refs)
	_overlays.sync_center_overlay_bounds(self, _refs)

	set_active_preset_highlight(str(diag.get("active_preset", "")))
	var wanted_drawer := str(diag.get("active_drawer", _active_drawer))
	if wanted_drawer != _active_drawer:
		set_active_drawer(wanted_drawer)

	var mobile_btn_pause := _refs.get("mobile_btn_pause") as Button
	if mobile_btn_pause != null:
		mobile_btn_pause.text = "Resume" if bool(diag.get("paused", false)) else "Pause"

	_syncing_ui = prev_sync
	_refs["syncing_ui"] = prev_sync


func refresh_build_selection_and_warnings() -> void:
	if _main != null and _main.has_method("get_diagnostics"):
		refresh_from_diagnostics(_main.call("get_diagnostics") as Dictionary)
		return
	var prev_sync := _syncing_ui
	_syncing_ui = true
	_refs["syncing_ui"] = true
	_build_tab.refresh(_last_diag, _main, _refs)
	_syncing_ui = prev_sync
	_refs["syncing_ui"] = prev_sync


func set_help_modal_visible(vis: bool) -> void:
	_ensure_ui_built()
	_overlays.set_help_modal_visible(vis, _refs)


func toggle_help_modal() -> void:
	set_help_modal_visible(not is_help_modal_visible())


func is_help_modal_visible() -> bool:
	return _overlays.is_help_modal_visible(_refs)


func build_markdown_build_sheet() -> String:
	return _assembly_tab.build_markdown_build_sheet(_refs)


func build_share_url() -> String:
	var q := ""
	if _main != null and _main.has_method("build_share_query"):
		q = str(_main.call("build_share_query"))
	if OS.has_feature("web"):
		var base_v: Variant = JavaScriptBridge.eval("window.location ? (window.location.origin + window.location.pathname) : ''", true)
		if base_v is String and not str(base_v).is_empty():
			return str(base_v) + q
	return "https://dylanstechmann.github.io/roboticThingAvoidance/" + q


func get_telemetry_chart() -> TelemetryChartPanel:
	return _refs.get("telemetry_chart") as TelemetryChartPanel


func get_rl_inspector_panel() -> RlInspectorPanel:
	return _refs.get("rl_inspector_panel") as RlInspectorPanel


func get_cem_fitness_chart_panel() -> CemFitnessChartPanel:
	return _refs.get("cem_chart_panel") as CemFitnessChartPanel


func get_deck_blueprint_panel() -> DeckBlueprintPanel:
	return _refs.get("deck_blueprint_panel") as DeckBlueprintPanel


func get_soft_contact_visualizer() -> SoftContactVisualizerPanel:
	return _refs.get("soft_contact_viz") as SoftContactVisualizerPanel


func get_replay_timeline_bar() -> ReplayTimelineBar:
	return _refs.get("replay_timeline_bar") as ReplayTimelineBar


# ==============================================================================
# Build UI Hierarchy
# ==============================================================================

func _init_refs() -> void:
	_refs["main"] = _main
	_refs["catalog"] = _catalog
	_refs["build_mode"] = _build_mode
	_refs["syncing_ui"] = _syncing_ui
	_refs["active_drawer"] = _active_drawer
	_refs["active_preset"] = _active_preset
	_refs["last_diag"] = _last_diag
	_refs["compact_top_bar"] = _compact_top_bar
	_refs["touch_override"] = -1
	_refs["touch_auto_enabled"] = false
	_refs["portrait_layout_active"] = false
	_refs["exploded_anim_playing"] = false
	_refs["exploded_anim_dir"] = 1.0
	_refs["toast_remaining_s"] = 0.0
	_refs["pip_refresh_accum"] = 0.0
	_refs["drawer_pages"] = {}
	_refs["drawer_tab_buttons"] = {}
	_refs["preset_buttons"] = {}
	_refs["show_toast"] = Callable(self, "show_toast")
	_refs["set_save_status_text"] = Callable(self, "set_save_status_text")
	_refs["request_drawer"] = Callable(self, "_request_drawer")
	_refs["on_preset_pressed"] = Callable(self, "_on_preset_pressed")
	_refs["toggle_help_modal"] = Callable(self, "toggle_help_modal")
	_refs["set_help_modal_visible"] = Callable(self, "set_help_modal_visible")
	_refs["set_active_demo_highlight"] = Callable(self, "set_active_demo_highlight")
	_refs["on_copy_share_link"] = Callable(self, "_on_copy_share_link_pressed")
	_refs["on_export_ledger_csv"] = Callable(self, "_on_export_ledger_csv_pressed")
	_refs["on_copy_ledger_md"] = Callable(self, "_on_copy_ledger_md_pressed")
	_refs["on_export_batch_csv"] = Callable(self, "_on_export_batch_csv_pressed")
	_refs["on_copy_batch_md"] = Callable(self, "_on_copy_batch_md_pressed")
	_refs["on_copy_duel_md"] = Callable(self, "_on_copy_duel_md_pressed")
	_refs["on_export_robot_config"] = Callable(self, "_on_export_robot_config_pressed")
	_refs["on_export_caliper_bench"] = Callable(self, "_on_export_caliper_bench_pressed")
	_refs["on_export_virtual_e02_jsonl"] = Callable(self, "_on_export_virtual_e02_jsonl_pressed")
	_refs["on_export_virtual_e03_jsonl"] = Callable(self, "_on_export_virtual_e03_jsonl_pressed")
	_refs["on_export_fab_pack_zip"] = Callable(self, "_on_export_fab_pack_zip_pressed")
	_refs["on_export_pico2_flash_bundle"] = Callable(self, "_on_export_pico2_flash_bundle_pressed")
	_refs["on_export_build_sheet"] = Callable(self, "_on_export_build_sheet_pressed")
	_refs["on_export_pico2_config"] = Callable(self, "_on_export_pico2_config_pressed")
	_refs["on_export_firmware_params"] = Callable(self, "_on_export_firmware_params_pressed")
	_refs["on_export_deck_drill_svg"] = Callable(self, "_on_export_deck_drill_svg_pressed")
	_refs["on_export_pico2_wiring_svg"] = Callable(self, "_on_export_pico2_wiring_svg_pressed")
	_refs["on_export_deck_stl"] = Callable(self, "_on_export_deck_stl_pressed")
	_refs["on_export_caster_riser_stl"] = Callable(self, "_on_export_caster_riser_stl_pressed")
	_refs["on_export_scoop_bracket_stl"] = Callable(self, "_on_export_scoop_bracket_stl_pressed")
	_refs["on_export_deck_dxf"] = Callable(self, "_on_export_deck_dxf_pressed")
	_refs["on_export_soft_contact_json"] = Callable(self, "_on_export_soft_contact_json_pressed")
	_refs["on_export_browser_cem"] = Callable(self, "_on_export_browser_cem_pressed")
	_refs["on_export_save"] = Callable(self, "_on_export_save_pressed")
	_refs["on_import_save"] = Callable(self, "_on_import_save_pressed")
	_refs["on_import_rl"] = Callable(self, "_on_import_rl_pressed")
	_refs["on_export_telemetry"] = Callable(self, "_on_export_telemetry_pressed")
	_refs["on_import_bench_json"] = Callable(self, "_on_import_bench_json_pressed")
	_refs["on_load_local_file"] = Callable(self, "_on_load_local_file_pressed")
	_refs["on_auto_import_text"] = Callable(self, "_on_auto_import_text_pressed")
	_refs["on_export_replay_json"] = Callable(self, "_on_export_replay_json_pressed")
	_refs["on_import_replay_json"] = Callable(self, "_on_import_replay_json_pressed")
	_refs["on_export_mission_log"] = Callable(self, "_on_export_mission_log_pressed")
	_refs["on_import_mission_log"] = Callable(self, "_on_import_mission_log_pressed")


func _ensure_ui_built() -> void:
	if _ui_built:
		return
	_ui_built = true
	_init_refs()

	_root = Control.new()
	_root.name = "HudRoot"
	_root.set_anchors_preset(Control.PRESET_FULL_RECT)
	_root.mouse_filter = Control.MOUSE_FILTER_IGNORE
	_root.theme = HudThemeHelpers.build_hud_theme()
	add_child(_root)
	_refs["root"] = _root

	var onboard_reticle_overlay := FpvReticleOverlay.new()
	onboard_reticle_overlay.name = "OnboardFpvReticleOverlay"
	onboard_reticle_overlay.compact = false
	onboard_reticle_overlay.visible = false
	_root.add_child(onboard_reticle_overlay)
	_refs["onboard_reticle_overlay"] = onboard_reticle_overlay

	var call_main := Callable(self, "_call_main")
	_overlays.build_top_bar(_root, _refs, call_main)
	var pages_host := _overlays.build_side_drawer_shell(_root, _refs)
	_world_tab.build(pages_host, _refs, call_main)
	_parts_tab.build(pages_host, _refs, call_main)
	_assembly_tab.build(pages_host, _refs, call_main)
	_build_tab.build(pages_host, _refs, call_main)
	_soft_contact_tab.build(pages_host, _refs, call_main)
	_save_rl_tab.build(pages_host, _refs, call_main)

	_overlays.build_bottom_strip(_root, _refs)
	_overlays.build_live_mode_pill(_root, _refs)
	_overlays.build_replay_bar(_root, _refs, call_main)
	_overlays.build_pip_fpv_panel(_root, _refs, call_main)
	_overlays.build_minimap_panel(_root, _refs, call_main)
	_overlays.build_status_toast(_root, _refs)
	_overlays.build_mobile_touch_hud(_root, _refs, call_main)
	_overlays.build_help_modal(_root, _refs)


# ==============================================================================
# Build Mode Binding & Action / Export Dispatch
# ==============================================================================

func _bind_build_mode(bm: BuildModeController) -> void:
	if _build_mode != null and is_instance_valid(_build_mode):
		if _build_mode.selection_changed.is_connected(_on_build_selection_changed):
			_build_mode.selection_changed.disconnect(_on_build_selection_changed)
		if _build_mode.layout_changed.is_connected(_on_build_layout_changed):
			_build_mode.layout_changed.disconnect(_on_build_layout_changed)
		if _build_mode.active_changed.is_connected(_on_build_active_changed):
			_build_mode.active_changed.disconnect(_on_build_active_changed)
		if _build_mode.placement_kind_changed.is_connected(_on_build_kind_changed):
			_build_mode.placement_kind_changed.disconnect(_on_build_kind_changed)
	_build_mode = bm
	_refs["build_mode"] = bm
	if _build_mode != null and is_instance_valid(_build_mode):
		_build_mode.selection_changed.connect(_on_build_selection_changed)
		_build_mode.layout_changed.connect(_on_build_layout_changed)
		_build_mode.active_changed.connect(_on_build_active_changed)
		_build_mode.placement_kind_changed.connect(_on_build_kind_changed)


func _on_build_selection_changed(_item_id: String, _item: Dictionary) -> void:
	refresh_build_selection_and_warnings()


func _on_build_layout_changed(_warnings: Array[Dictionary]) -> void:
	refresh_build_selection_and_warnings()


func _on_build_active_changed(_active: bool) -> void:
	refresh_build_selection_and_warnings()


func _on_build_kind_changed(_kind: String) -> void:
	refresh_build_selection_and_warnings()


func _on_preset_pressed(preset_id: String) -> void:
	if _main != null and _main.has_method("apply_preset"):
		_main.call("apply_preset", preset_id)
	else:
		preset_requested.emit(preset_id)


func _request_drawer(drawer_id: String) -> void:
	if _main != null and _main.has_method("set_active_drawer"):
		_main.call("set_active_drawer", drawer_id)
	else:
		set_active_drawer(drawer_id)


func _json_edit() -> TextEdit:
	return _refs.get("json_text_edit") as TextEdit


func _save_status_lbl() -> Label:
	return _refs.get("lbl_save_status") as Label


func _on_export_build_sheet_pressed() -> void:
	var md := build_markdown_build_sheet()
	var edit := _json_edit()
	if edit != null:
		edit.text = md
	_trigger_download_or_clipboard("arena-sim-build-sheet.md", md)
	show_toast("Exported Markdown build sheet (%d bytes)." % md.length(), false)


func _on_export_pico2_config_pressed() -> void:
	if _main == null or not _main.has_method("export_pico2_config_py"):
		return
	var py_str := str(_main.call("export_pico2_config_py"))
	var edit := _json_edit()
	if edit != null:
		edit.text = py_str
	_trigger_download_or_clipboard("config_sim_export.py", py_str)
	set_save_status_text("Exported config_sim_export.py (%d bytes — unvalidated starting values)" % py_str.length(), false)
	show_toast("Exported Pico 2 config_sim_export.py (unvalidated sim starting values).", false)


func _on_export_firmware_params_pressed() -> void:
	if _main == null or not _main.has_method("export_firmware_params_json"):
		return
	var json_str := str(_main.call("export_firmware_params_json"))
	var edit := _json_edit()
	if edit != null:
		edit.text = json_str
	_trigger_download_or_clipboard("arena-sim-firmware-params.json", json_str)
	set_save_status_text("Exported arena-sim/firmware-params/1 (%d bytes)" % json_str.length(), false)
	show_toast("Exported arena-sim/firmware-params/1 JSON.", false)


func _on_export_caliper_bench_pressed() -> void:
	if _main == null or not _main.has_method("export_caliper_bench_json"):
		return
	var json_str := str(_main.call("export_caliper_bench_json"))
	var edit := _json_edit()
	if edit != null:
		edit.text = json_str
	_trigger_download_or_clipboard("arena-sim-caliper-bench.json", json_str)
	set_save_status_text("Exported caliper-bench/1 (%d bytes)" % json_str.length(), false)
	show_toast("Exported caliper-bench/1 JSON (%d bytes)." % json_str.length(), false)


func _on_export_deck_drill_svg_pressed() -> void:
	if _main == null or not _main.has_method("export_deck_drill_svg"):
		return
	var svg_str := str(_main.call("export_deck_drill_svg"))
	_trigger_download_or_clipboard("arena-sim-deck-drill-1to1.svg", svg_str)
	set_save_status_text("Exported 1:1 Deck Drill SVG (%d bytes — print at 100%%, verify 100.0 mm bar)" % svg_str.length(), false)
	show_toast("Exported 1:1 Deck Drill SVG (verify 100.0 mm scale bar before drilling).", false)


func _on_export_pico2_wiring_svg_pressed() -> void:
	if _main == null or not _main.has_method("export_pico2_wiring_svg"):
		return
	var svg_str := str(_main.call("export_pico2_wiring_svg"))
	_trigger_download_or_clipboard("arena-sim-pico2-wiring.svg", svg_str)
	set_save_status_text("Exported Provisional Pico 2 Wiring SVG (%d bytes — verify 5V to 3.3V level shift)" % svg_str.length(), false)
	show_toast("Exported Provisional Pico 2 Wiring SVG (matches firmware/pico2/config.py).", false)


func _on_import_bench_json_pressed() -> void:
	var edit := _json_edit()
	if _main == null or not _main.has_method("import_caliper_bench_json") or edit == null:
		return
	var res: Dictionary = _main.call("import_caliper_bench_json", edit.text)
	if bool(res.get("ok", false)):
		set_save_status_text("Imported %s: %s" % [str(res.get("schema", "bench")), str(res.get("summary", "ok"))], false)
	else:
		var err := str(res.get("error", "Bench JSON rejected"))
		set_save_status_text("Rejected: %s" % err, true)
		show_toast("Bench JSON rejected: %s" % err, true)


func _on_auto_import_text_pressed() -> void:
	var edit := _json_edit()
	if _main == null or not _main.has_method("import_auto_detect_text") or edit == null:
		return
	_main.call("import_auto_detect_text", edit.text, "")


func _on_load_local_file_pressed() -> void:
	if OS.has_feature("web"):
		JavaScriptBridge.eval("if(window.__ARENA_SIM_OPEN_FILE_PICKER__){window.__ARENA_SIM_OPEN_FILE_PICKER__();}", true)
		return
	if DisplayServer.get_name() == "headless":
		_on_auto_import_text_pressed()
		return
	if DisplayServer.has_feature(DisplayServer.FEATURE_NATIVE_DIALOG_FILE):
		var err := DisplayServer.file_dialog_show(
			"Import Arena Sim File",
			"",
			"",
			false,
			DisplayServer.FILE_DIALOG_MODE_OPEN_FILE,
			PackedStringArray(["*.json,*.jsonl,*.txt ; Arena Sim JSON/JSONL"]),
			Callable(self, "_on_native_file_selected")
		)
		if err == OK:
			return
		var err_msg := "Native file dialog unavailable (%s) — paste into editor and click Auto-Import Editor Text." % error_string(err)
		set_save_status_text(err_msg, true)
		show_toast(err_msg, true)
		return
	var unavail_msg := "Native file dialog unavailable on this platform — paste into editor and click Auto-Import Editor Text."
	set_save_status_text(unavail_msg, true)
	show_toast(unavail_msg, true)


func _on_native_file_selected(
	status: bool,
	selected_paths: PackedStringArray,
	_selected_filter_index: int
) -> void:
	if not status or selected_paths.is_empty():
		return
	if _main != null and _main.has_method("import_auto_detect_file_path"):
		_main.call("import_auto_detect_file_path", str(selected_paths[0]))


func _on_export_robot_config_pressed() -> void:
	if _main == null or not _main.has_method("export_robot_config_json"):
		return
	var json_str := str(_main.call("export_robot_config_json"))
	var edit := _json_edit()
	if edit != null:
		edit.text = json_str
	_trigger_download_or_clipboard("robot-config.json", json_str)
	set_save_status_text("Exported robot-config/1 JSON (%d bytes)" % json_str.length(), false)
	show_toast("Exported robot-config/1 JSON.", false)


func _on_export_save_pressed() -> void:
	if _main == null or not _main.has_method("export_save_json"):
		return
	var json_str := str(_main.call("export_save_json"))
	var edit := _json_edit()
	if edit != null:
		edit.text = json_str
	_trigger_download_or_clipboard("arena-sim-save.json", json_str)
	set_save_status_text("Exported arena-sim/save/1 (%d bytes)" % json_str.length(), false)
	show_toast("Exported arena-sim/save/1 JSON.", false)


func _on_import_save_pressed() -> void:
	var edit := _json_edit()
	if _main == null or not _main.has_method("import_save_json") or edit == null:
		return
	var res: Dictionary = _main.call("import_save_json", edit.text)
	if bool(res.get("ok", false)):
		set_save_status_text("Imported save cleanly (%s)" % str(res.get("world_id", "")), false)
		show_toast("Imported arena-sim/save/1 cleanly.", false)
	else:
		var err := str(res.get("error", "Import rejected"))
		set_save_status_text("Rejected: %s" % err, true)
		show_toast("Save rejected: %s" % err, true)


func _on_import_rl_pressed() -> void:
	var edit := _json_edit()
	if _main == null or not _main.has_method("import_rl_policy_json") or edit == null:
		return
	var res: Dictionary = _main.call("import_rl_policy_json", edit.text)
	if bool(res.get("ok", false)):
		var sch_lbl := str(res.get("schema", "")).strip_edges()
		if sch_lbl.is_empty():
			sch_lbl = "rl-policy/2" if str(res.get("arch", "")) == "mlp" else "rl-policy/1"
		set_save_status_text("Loaded custom %s: %s" % [sch_lbl, str(res.get("policy_id", ""))], false)
		show_toast("Loaded %s (%s)." % [sch_lbl, str(res.get("policy_id", ""))], false)
	else:
		var err := str(res.get("error", "Policy rejected"))
		set_save_status_text("Rejected: %s" % err, true)
		show_toast("Policy rejected: %s" % err, true)


func _on_export_telemetry_pressed() -> void:
	if _main == null or not _main.has_method("export_run_telemetry_json"):
		return
	var json_str := str(_main.call("export_run_telemetry_json"))
	var edit := _json_edit()
	if edit != null:
		edit.text = json_str
	_trigger_download_or_clipboard("arena-sim-telemetry.json", json_str)
	set_save_status_text("Exported Run Telemetry JSON (%d bytes)" % json_str.length(), false)
	show_toast("Exported Run Telemetry JSON.", false)


func _on_export_replay_json_pressed() -> void:
	if _main == null or not _main.has_method("export_replay_json"):
		return
	var json_str := str(_main.call("export_replay_json"))
	var edit := _json_edit()
	if edit != null:
		edit.text = json_str
	_trigger_download_or_clipboard("arena-sim-replay.json", json_str)
	set_save_status_text("Exported arena-sim/replay/1 JSON (%d bytes)" % json_str.length(), false)
	show_toast("Exported 20 Hz Replay JSON (%d bytes)." % json_str.length(), false)


func _on_import_replay_json_pressed() -> void:
	var edit := _json_edit()
	if _main == null or not _main.has_method("import_replay_json") or edit == null:
		return
	var res: Dictionary = _main.call("import_replay_json", edit.text)
	if bool(res.get("ok", false)):
		var sm: Dictionary = res.get("summary", {}) as Dictionary
		set_save_status_text("Imported replay: %d frames (%.1fs)" % [int(sm.get("frame_count", 0)), float(sm.get("duration_s", 0.0))], false)
	else:
		var err := str(res.get("error", "invalid replay JSON"))
		set_save_status_text("Replay rejected: %s" % err, true)
		show_toast("Replay rejected: %s" % err, true)


func _on_copy_share_link_pressed() -> void:
	var url := build_share_url()
	var edit := _json_edit()
	if edit != null:
		edit.text = url
	set_save_status_text("Share link ready: %s" % url, false)
	_copy_text_to_clipboard(url)
	show_toast("Copied shareable scenario link.", false)


func _on_export_ledger_csv_pressed() -> void:
	if _main == null or not _main.has_method("export_run_ledger_csv"):
		return
	var csv_str := str(_main.call("export_run_ledger_csv"))
	_trigger_download_or_clipboard("arena-sim-run-ledger.csv", csv_str)
	var run_cnt := maxi(0, csv_str.strip_edges().split("\n", false).size() - 1)
	if run_cnt > 0:
		show_toast("Exported Session Run Ledger CSV (%d run%s)." % [run_cnt, "" if run_cnt == 1 else "s"], false)
	else:
		show_toast("Exported empty Run Ledger CSV header (complete a match to log rows).", false)


func _on_copy_ledger_md_pressed() -> void:
	if _main == null or not _main.has_method("export_run_ledger_markdown"):
		return
	var md_str := str(_main.call("export_run_ledger_markdown"))
	_copy_text_to_clipboard(md_str)
	show_toast("Copied Session Run Ledger Markdown table.", false)


func _on_export_batch_csv_pressed() -> void:
	if _main == null or not _main.has_method("export_batch_sweep_csv"):
		return
	var csv_str := str(_main.call("export_batch_sweep_csv"))
	_trigger_download_or_clipboard("arena-sim-batch-sweep.csv", csv_str)
	var rows := maxi(0, csv_str.strip_edges().split("\n", false).size() - 1)
	show_toast("Exported Browser Batch Sweep CSV (%d seed%s)." % [rows, "" if rows == 1 else "s"], false)


func _on_copy_batch_md_pressed() -> void:
	if _main == null or not _main.has_method("export_batch_sweep_markdown"):
		return
	var md_str := str(_main.call("export_batch_sweep_markdown"))
	_copy_text_to_clipboard(md_str)
	show_toast("Copied Browser Batch Sweep Markdown summary.", false)


func _on_copy_duel_md_pressed() -> void:
	if _main == null or not _main.has_method("export_batch_duel_markdown"):
		return
	var md_str := str(_main.call("export_batch_duel_markdown"))
	_copy_text_to_clipboard(md_str)
	show_toast("Copied Paired-CRN A/B Duel Markdown summary.", false)


func _on_export_soft_contact_json_pressed() -> void:
	if _main == null or not _main.has_method("export_soft_contact_json"):
		return
	var json_str := str(_main.call("export_soft_contact_json"))
	_trigger_download_or_clipboard("arena-sim-soft-contact.json", json_str)
	show_toast("Exported MuJoCo soft-contact bench JSON (%d bytes)." % json_str.length(), false)


func _on_export_deck_stl_pressed() -> void:
	if _main == null or not _main.has_method("export_deck_stl_bytes"):
		return
	var stl_bytes: PackedByteArray = _main.call("export_deck_stl_bytes")
	if stl_bytes.size() < 84:
		show_toast("Failed to build deck binary STL.", true)
		return
	var rc: Dictionary = _last_diag.get("robot_config", {})
	var ch_id := str(rc.get("chassis_id", "deck")).strip_edges()
	var fname := "%s_deck.stl" % (ch_id if not ch_id.is_empty() else "arena_sim")
	_trigger_binary_download(fname, stl_bytes, "model/stl")
	var tri_n := (stl_bytes.size() - 84) / 50
	show_toast("Exported watertight %s (%d tris, %d B) — synthetic/unmeasured template." % [fname, tri_n, stl_bytes.size()], false)


func _on_export_caster_riser_stl_pressed() -> void:
	if _main == null or not _main.has_method("export_caster_riser_stl_bytes"):
		return
	var stl_bytes: PackedByteArray = _main.call("export_caster_riser_stl_bytes")
	if stl_bytes.size() < 84:
		show_toast("Failed to build rear caster riser binary STL.", true)
		return
	_trigger_binary_download("rear_caster_riser.stl", stl_bytes, "model/stl")
	var tri_n := (stl_bytes.size() - 84) / 50
	show_toast("Exported watertight rear_caster_riser.stl (%d tris, %d B) — synthetic/unmeasured." % [tri_n, stl_bytes.size()], false)


func _on_export_scoop_bracket_stl_pressed() -> void:
	if _main == null or not _main.has_method("export_scoop_bracket_stl_bytes"):
		return
	var stl_bytes: PackedByteArray = _main.call("export_scoop_bracket_stl_bytes")
	if stl_bytes.size() < 84:
		show_toast("Failed to build scoop mount bracket binary STL.", true)
		return
	_trigger_binary_download("scoop_mount_bracket.stl", stl_bytes, "model/stl")
	var tri_n := (stl_bytes.size() - 84) / 50
	show_toast("Exported watertight scoop_mount_bracket.stl (%d tris, %d B) — synthetic/unmeasured." % [tri_n, stl_bytes.size()], false)


func _on_export_deck_dxf_pressed() -> void:
	if _main == null or not _main.has_method("export_deck_dxf"):
		return
	var dxf := str(_main.call("export_deck_dxf"))
	var ch_id := str((_last_diag.get("robot_config", {}) as Dictionary).get("chassis_id", "deck"))
	_trigger_download_or_clipboard("arena_sim_%s_2d.dxf" % ch_id, dxf)
	show_toast("Exported ASCII R12 DXF (%d bytes) — synthetic/unmeasured template." % dxf.length(), false)


func _on_export_fab_pack_zip_pressed() -> void:
	if _main == null or not _main.has_method("export_fabrication_zip_bytes"):
		return
	var zip_bytes: PackedByteArray = _main.call("export_fabrication_zip_bytes")
	if zip_bytes.size() < 64:
		show_toast("Failed to assemble 9-file fabrication ZIP pack.", true)
		return
	var ch_id := str((_last_diag.get("robot_config", {}) as Dictionary).get("chassis_id", "robot"))
	_trigger_binary_download("arena_sim_%s_fab_pack.zip" % ch_id, zip_bytes, "application/zip")
	show_toast("Downloaded 9-file Fabrication Pack ZIP (%.1f KB) — 3 STLs, 2 SVGs, DXF, Fit JSON, Pico 2 .py & Checklist." % (float(zip_bytes.size()) / 1024.0), false)


func _on_export_pico2_flash_bundle_pressed() -> void:
	if _main == null or not _main.has_method("export_pico2_flash_bundle_zip_bytes"):
		return
	var chk_rl := _refs.get("chk_pico2_include_rl") as CheckButton
	var include_rl := chk_rl != null and chk_rl.button_pressed
	var zip_bytes: PackedByteArray = _main.call("export_pico2_flash_bundle_zip_bytes", include_rl)
	if zip_bytes.size() < 64:
		set_save_status_text("Failed to assemble Pico 2 Flash Bundle ZIP.", true)
		show_toast("Failed to assemble Pico 2 Flash Bundle ZIP.", true)
		return
	var ch_id := str((_last_diag.get("robot_config", {}) as Dictionary).get("chassis_id", "robot"))
	_trigger_binary_download("arena_sim_%s_pico2_flash_bundle.zip" % ch_id, zip_bytes, "application/zip")
	var rl_suffix := ", rl_policy_sim_export.py" if include_rl else ""
	var bundle_kb := float(zip_bytes.size()) / 1024.0
	set_save_status_text("Downloaded Pico 2 Flash Bundle ZIP (%.1f KB%s)" % [bundle_kb, " + RL" if include_rl else ""], false)
	show_toast("Downloaded Pico 2 Flash Bundle ZIP (%.1f KB) — routes/*.rt, field_tables_sim_export.py, config_sim_export.py%s." % [bundle_kb, rl_suffix], false)


func _on_export_browser_cem_pressed() -> void:
	if _main == null or not _main.has_method("export_browser_cem_policy_json"):
		return
	var txt := str(_main.call("export_browser_cem_policy_json"))
	if txt.is_empty():
		set_save_status_text("Train a browser CEM policy first before exporting JSON.", true)
		show_toast("Train a browser CEM policy first before exporting JSON.", true)
		return
	var edit := _json_edit()
	if edit != null:
		edit.text = txt
	var schema_lbl := "rl-policy/2" if txt.contains("\"rl-policy/2\"") else "rl-policy/1"
	_trigger_download_or_clipboard("arena-sim-browser-cem-policy.json", txt)
	set_save_status_text("Exported browser-trained %s JSON (%d bytes)" % [schema_lbl, txt.length()], false)
	show_toast("Exported browser-trained %s JSON (%d bytes) — 20 Hz synthetic CEM." % [schema_lbl, txt.length()], false)


func _on_export_mission_log_pressed() -> void:
	if _main == null or not _main.has_method("export_mission_log_jsonl"):
		return
	var jsonl := str(_main.call("export_mission_log_jsonl"))
	var edit := _json_edit()
	if edit != null:
		edit.text = jsonl
	_trigger_download_or_clipboard("arena-sim-mission-log-v1.jsonl", jsonl)
	var line_cnt := maxi(0, jsonl.split("\n", false).size() - 1)
	set_save_status_text("Exported mission-log-v1 JSONL (%d records)" % line_cnt, false)
	show_toast("Exported schemas/mission-log-v1.json JSONL (%d records — compatible with tools/replay-log.py)." % line_cnt, false)


func _on_export_virtual_e02_jsonl_pressed() -> void:
	if _main == null or not _main.has_method("export_virtual_e02_jsonl"):
		return
	var jsonl := str(_main.call("export_virtual_e02_jsonl"))
	var edit := _json_edit()
	if edit != null:
		edit.text = jsonl
	_trigger_download_or_clipboard("arena-sim-virtual-e02.jsonl", jsonl)
	var line_cnt := jsonl.split("\n", false).size()
	set_save_status_text("Exported Virtual E02 JSONL (%d records)" % line_cnt, false)
	show_toast("Downloaded Virtual E02 telemetry JSONL (%d records — compatible with tools/bench/fit_motor.py)." % line_cnt, false)


func _on_export_virtual_e03_jsonl_pressed() -> void:
	if _main == null or not _main.has_method("export_virtual_e03_jsonl"):
		return
	var jsonl := str(_main.call("export_virtual_e03_jsonl"))
	var edit := _json_edit()
	if edit != null:
		edit.text = jsonl
	_trigger_download_or_clipboard("arena-sim-virtual-e03.jsonl", jsonl)
	var line_cnt := jsonl.split("\n", false).size()
	set_save_status_text("Exported Virtual E03 JSONL (%d records)" % line_cnt, false)
	show_toast("Downloaded Virtual E03 floor-trial JSONL (%d records — synthetic/unmeasured)." % line_cnt, false)


func _on_import_mission_log_pressed() -> void:
	if _main == null or not _main.has_method("import_mission_log_jsonl"):
		return
	var edit := _json_edit()
	var raw_txt := edit.text if edit != null else ""
	var res: Variant = _main.call("import_mission_log_jsonl", raw_txt)
	if res is Dictionary:
		var d := res as Dictionary
		if bool(d.get("ok", false)):
			var sm: Dictionary = d.get("summary", {}) as Dictionary
			set_save_status_text("Imported mission-log-v1 (%d frames, %.1fs)" % [int(sm.get("frame_count", 0)), float(sm.get("duration_s", 0.0))], false)
		else:
			var err := str(d.get("error", "invalid JSONL"))
			set_save_status_text("Mission log rejected: %s" % err, true)
			show_toast("Mission log import failed: %s" % err, true)


func _copy_text_to_clipboard(txt: String) -> void:
	if OS.has_feature("web"):
		JavaScriptBridge.eval("try { if (navigator.clipboard && navigator.clipboard.writeText) navigator.clipboard.writeText(%s); } catch (_) {}" % JSON.stringify(txt), true)
	elif DisplayServer.get_name() != "headless":
		DisplayServer.clipboard_set(txt)


func _infer_mime_type(filename: String) -> String:
	var low := filename.to_lower()
	if low.ends_with(".svg"):
		return "image/svg+xml;charset=utf-8"
	if low.ends_with(".csv"):
		return "text/csv;charset=utf-8"
	if low.ends_with(".py"):
		return "text/x-python;charset=utf-8"
	if low.ends_with(".md"):
		return "text/markdown;charset=utf-8"
	if low.ends_with(".jsonl"):
		return "application/x-ndjson;charset=utf-8"
	if low.ends_with(".dxf"):
		return "application/dxf;charset=utf-8"
	return "application/json;charset=utf-8"


func _trigger_download_or_clipboard(filename: String, content: String) -> void:
	if OS.has_feature("web"):
		var win := JavaScriptBridge.get_interface("window")
		if win != null:
			win._arenaSimDownloadPayload = content
			win._arenaSimDownloadFilename = filename
			win._arenaSimDownloadMime = _infer_mime_type(filename)
			JavaScriptBridge.eval("""
			(function() {
			  try {
			    var txt = String(window._arenaSimDownloadPayload || "");
			    var name = String(window._arenaSimDownloadFilename || "arena-sim.json");
			    var mime = String(window._arenaSimDownloadMime || "application/json;charset=utf-8");
			    var blob = new Blob([txt], {type: mime});
			    var url = URL.createObjectURL(blob);
			    var a = document.createElement("a");
			    a.href = url;
			    a.download = name;
			    document.body.appendChild(a);
			    a.click();
			    setTimeout(function() {
			      document.body.removeChild(a);
			      URL.revokeObjectURL(url);
			      window._arenaSimDownloadPayload = null;
			    }, 250);
			  } catch (e) {}
			})();
			""", true)
		return
	if DisplayServer.get_name() != "headless":
		DisplayServer.clipboard_set(content)


func _trigger_binary_download(filename: String, data: PackedByteArray, mime_type: String = "application/octet-stream") -> void:
	var b64 := Marshalls.raw_to_base64(data)
	if OS.has_feature("web"):
		var win := JavaScriptBridge.get_interface("window")
		if win != null:
			win._arenaSimBinaryB64 = b64
			win._arenaSimDownloadFilename = filename
			win._arenaSimDownloadMime = mime_type
			JavaScriptBridge.eval("""
			(function() {
			  try {
			    var b64 = String(window._arenaSimBinaryB64 || "");
			    var raw = atob(b64);
			    var arr = new Uint8Array(raw.length);
			    for (var i = 0; i < raw.length; i++) arr[i] = raw.charCodeAt(i);
			    var name = String(window._arenaSimDownloadFilename || "arena-sim.bin");
			    var mime = String(window._arenaSimDownloadMime || "application/octet-stream");
			    var blob = new Blob([arr], {type: mime});
			    var url = URL.createObjectURL(blob);
			    var a = document.createElement("a");
			    a.href = url;
			    a.download = name;
			    document.body.appendChild(a);
			    a.click();
			    setTimeout(function() {
			      document.body.removeChild(a);
			      URL.revokeObjectURL(url);
			      window._arenaSimBinaryB64 = null;
			    }, 250);
			  } catch (e) {}
			})();
			""", true)
		return
	if DisplayServer.get_name() != "headless":
		DisplayServer.clipboard_set(b64)


func _connect_viewport_resize() -> void:
	if not is_inside_tree():
		return
	var vp := get_viewport()
	if vp != null and not vp.size_changed.is_connected(_on_viewport_size_changed):
		vp.size_changed.connect(_on_viewport_size_changed)


func _on_viewport_size_changed() -> void:
	apply_responsive_mobile_layout()


func _call_main(method_name: String, args: Array) -> void:
	if _main != null and _main.has_method(method_name):
		_main.callv(method_name, args)
