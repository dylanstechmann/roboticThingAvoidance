class_name HudController
extends CanvasLayer

## Meeting-ready Pit-Wall HUD, modular configurator drawer, exploded BOM &
## caliper checklist, Build Mode controls, Soft-Contact slot, Save/RL/Telemetry
## modal, and adaptive mobile touch controls for arena_sim.

signal preset_requested(preset_id: String)
signal drawer_changed(drawer_id: String)

const PROVENANCE_NOTICE := (
	"AI-assisted digital simulation for personal hobby/learning project — "
	+ "not a physically measured or competition-qualified robot."
)
const PROVENANCE_NOTICE_COMPACT := "AI-assisted hobby sim — synthetic, not physical hardware."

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

const CONTROLLER_DEFS: Array[Dictionary] = [
	{"id": "classical", "label": "Classical Planner"},
	{"id": "sensed_recovery", "label": "Sensed Recovery (ToF + Cam)"},
	{"id": "rl_single_plush_policy", "label": "RL CEM (Single Plush 3D-Safe, Synthetic)"},
	{"id": "rl_compact_8_5_policy", "label": "RL CEM (Compact 8.5\" Bidir, Synthetic)"},
	{"id": "rl_v2_policy", "label": "RL v2 (Trained on v10 CCW gate)"},
	{"id": "rl_v3_primary_policy", "label": "RL v3 (Trained on world-ccw-line-sq-adv-align)"},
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

const BUILD_PALETTE: Array[Dictionary] = [
	{"kind": "plush_single", "label": "Single Plush"},
	{"kind": "plush_guide", "label": "4-Pack Box"},
	{"kind": "plush_small", "label": "Small Toy"},
	{"kind": "human_disc", "label": "Human Disc"},
	{"kind": "tag_post", "label": "AprilTag Post"},
	{"kind": "flag_post", "label": "Flag Post"},
	{"kind": "pit_rail", "label": "Pit Rail"},
]

const OBSTACLE_PRESET_DEFS: Array[Dictionary] = [
	{"id": "single_plush", "label": "Single Plush Car (~5.0 x 4.2 in, GM2 photo est.)"},
	{"id": "guide_4pack", "label": "Build Guide p.11 Literal (8.55 x 8.2 in, 4-pack box)"},
	{"id": "world_default", "label": "World Catalog Default (legacy study parity)"},
]

const CALIPER_CHECKLIST_ITEMS: Array[String] = [
	"Caliper-measure received gearmotors (37D x 70L mm body; check 16 mm vs 22 mm D-shaft).",
	"Confirm >= 8.0 mm inboard motor-body gap at chosen wheel track (widen track or recess hubs if FAIL).",
	"Drop-test assembled chassis inside physical 10.0 x 10.0 x 10.0 in sizing box before cutting plate.",
	"Bench-polish 54 mm gate stroke, cam release angle, and fork tine clearance over 14 mm pit rails.",
	"Re-weigh completed robot and measure plywood tire friction mu before physical RL deployment.",
]

const SOFT_BENCH_DEFS: Array[Dictionary] = [
	{"id": "tire_acquisition_bench", "label": "Tire Acquisition (Forks + 54mm Gate)"},
	{"id": "plush_obstacle_contact_bench", "label": "Plush Obstacle Corridor Contact"},
	{"id": "drivetrain_traction_curb_bench", "label": "Pololu #4754 Drivetrain & Curb"},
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

# High-contrast Pit-Wall Aerospace Engineering Palette
const COL_BG_DARK := Color(0.05, 0.08, 0.12, 0.92)
const COL_BG_CARD := Color(0.09, 0.13, 0.19, 0.94)
const COL_BG_INPUT := Color(0.04, 0.07, 0.11, 0.96)
const COL_BORDER := Color(0.24, 0.35, 0.48, 0.88)
const COL_TEXT := Color(0.94, 0.97, 1.0, 1.0)
const COL_MUTED := Color(0.64, 0.72, 0.81, 1.0)
const COL_EMERALD := Color(0.14, 0.80, 0.46, 1.0)
const COL_AMBER := Color(0.96, 0.66, 0.12, 1.0)
const COL_RED := Color(0.93, 0.26, 0.26, 1.0)
const COL_CYAN := Color(0.22, 0.78, 0.98, 1.0)

var _main: Node = null
var _catalog: ArenaCatalog = null
var _build_mode: BuildModeController = null

var _ui_built: bool = false
var _syncing_ui: bool = false
var _active_drawer: String = ""
var _active_preset: String = "run_match"
var _last_diag: Dictionary = {}
var _last_synced_robot_sig: String = ""
var _last_synced_build_item_sig: String = ""
var _last_synced_world_sig: String = ""
var _last_hud_phase: String = ""

# Touch control state (-1 = auto, 0 = forced off, 1 = forced on)
var _touch_auto_enabled: bool = false
var _touch_override: int = -1
var _portrait_layout_active: bool = false
var _layout_initialized: bool = false
var _last_layout_sig: String = ""
var _last_layout_vp: Vector2 = Vector2.ZERO
var _compact_top_bar: bool = false
var _compact_initialized: bool = false
var _touch_dpad_held: Dictionary = {"up": false, "down": false, "left": false, "right": false}
var _touch_joystick_vec: Vector2 = Vector2.ZERO
var _touch_lift_dir: int = 0
var _touch_gate_toggle_queued: bool = false

# Exploded assembly playback state
var _exploded_anim_playing: bool = false
var _exploded_anim_dir: float = 1.0

# Root layout
var _root: Control = null
var _top_bar: PanelContainer = null
var _side_drawer: PanelContainer = null
var _drawer_scroll: ScrollContainer = null
var _drawer_pages: Dictionary = {}
var _drawer_tab_buttons: Dictionary = {}
var _preset_buttons: Dictionary = {}
var _bottom_strip: PanelContainer = null
var _live_mode_pill: PanelContainer = null
var _live_mode_pill_label: Label = null
const TOAST_DEFAULT_DURATION_S := 4.5
const TOAST_ERROR_DURATION_S := 6.5
const TOAST_FADE_S := 0.45

var _status_toast: PanelContainer = null
var _status_toast_label: Label = null
var _toast_remaining_s: float = 0.0
var _demo_buttons: Dictionary = {}
var _active_demo_id: String = ""

# Top bar live readouts
var _top_title_lbl: Label = null
var _top_action_flow: HFlowContainer = null
var _top_bar_buttons: Array[Button] = []
var _lbl_top_status: Label = null
var _btn_top_pause: Button = null
var _btn_top_speed: Button = null
var _btn_top_camera: Button = null
var _btn_top_drawer_toggle: Button = null
var _btn_top_help: Button = null
var _help_modal: ColorRect = null
var _help_modal_card: PanelContainer = null
var _mobile_btn_help: Button = null
var _lbl_gate_10in_top: Label = null
var _lbl_gate_gap_top: Label = null
var _bottom_prov_lbl: Label = null
var _bottom_keys_lbl: Label = null

# World & Run controls
var _world_opt: OptionButton = null
var _world_ids: Array[String] = []
var _placeholder_banner: PanelContainer = null
var _placeholder_label: Label = null
var _divider_opt: OptionButton = null
var _divider_ids: Array[String] = []
var _wall_opt: OptionButton = null
var _obstacle_opt: OptionButton = null
var _obstacle_preset_ids: Array[String] = []
var _lbl_obstacle_note: Label = null
var _seed_spin: SpinBox = null
var _seed_split_lbl: Label = null
var _ctrl_opt: OptionButton = null
var _ctrl_ids: Array[String] = []
var _hw_noise_opt: OptionButton = null
var _hw_noise_ids: Array[String] = []
var _lbl_hw_noise_info: Label = null
var _chk_physical_exchange: CheckButton = null
var _chk_movable_plush: CheckButton = null
var _btn_start_flag: Button = null
var _speed_buttons: Dictionary = {}
var _btn_pause_world: Button = null
var _cam_buttons: Dictionary = {}
var _viewpoint_buttons: Dictionary = {}
var _lighting_buttons: Dictionary = {}
var _btn_walk_persp: Button = null
var _btn_pip_fpv: Button = null
var _btn_minimap_toggle: Button = null
var _btn_replay_toggle: Button = null
var _minimap_panel: PanelContainer = null
var _minimap_canvas: TacticalMinimapPanel = null
var _minimap_hdr_lbl: Label = null
var _pip_reticle_overlay: FpvReticleOverlay = null
var _onboard_reticle_overlay: FpvReticleOverlay = null
var _overlay_checks: Dictionary = {}
var _tier_buttons: Dictionary = {}
var _quality_buttons: Dictionary = {}
var _lbl_score_breakdown: RichTextLabel = null
var _lbl_ekf_errors: RichTextLabel = null
var _telemetry_chart: TelemetryChartPanel = null
var _lbl_ref_ghost_delta: RichTextLabel = null
var _btn_pin_ref_ghost: Button = null
var _btn_toggle_ref_ghost: Button = null
var _btn_clear_ref_ghost: Button = null
var _lbl_run_history: RichTextLabel = null
var _batch_status_lbl: Label = null
var _batch_progress: ProgressBar = null
var _batch_summary_lbl: RichTextLabel = null
var _batch_cancel_btn: Button = null
var _batch_duel_opt: OptionButton = null
var _batch_duel_ids: Array[String] = [
	"rl_compact_8_5_policy",
	"sensed_recovery",
	"rl_single_plush_policy",
	"classical",
	"rl_v3_primary_policy",
	"custom_rl_policy",
]

# Swap Parts Configurator controls
var _chassis_opt: OptionButton = null
var _chassis_ids: Array[String] = []
var _chassis_w_spin: SpinBox = null
var _chassis_l_spin: SpinBox = null
var _chassis_mass_spin: SpinBox = null
var _motor_opt: OptionButton = null
var _motor_ids: Array[String] = []
var _lbl_motor_spec: Label = null
var _wheel_opt: OptionButton = null
var _wheel_ids: Array[String] = []
var _wheel_d_spin: SpinBox = null
var _track_spin: SpinBox = null
var _mu_spin: SpinBox = null
var _mech_opt: OptionButton = null
var _mech_ids: Array[String] = []
var _sensor_opt: OptionButton = null
var _sensor_ids: Array[String] = []
var _badge_sizing_box: PanelContainer = null
var _lbl_sizing_box: Label = null
var _badge_motor_gap: PanelContainer = null
var _lbl_motor_gap: Label = null
var _btn_auto_fix_motor_gap: Button = null
var _quick_profile_buttons: Dictionary = {}
var _lbl_parts_envelope: RichTextLabel = null
var _btn_bench_cal_toggle: Button = null
var _bench_cal_panel: VBoxContainer = null
var _spin_bench_wheel_dia: SpinBox = null
var _spin_bench_track: SpinBox = null
var _spin_bench_motor_rpm: SpinBox = null
var _spin_bench_bus_v: SpinBox = null
var _spin_bench_mu: SpinBox = null
var _spin_bench_mass: SpinBox = null
var _bench_cal_dirty: bool = false
var _last_bench_rc_sha: String = ""

# Assembly & BOM controls
var _exploded_slider: HSlider = null
var _lbl_exploded_val: Label = null
var _btn_exploded_play: Button = null
var _chk_assembly_sizing_box: CheckBox = null
var _deck_blueprint_panel: DeckBlueprintPanel = null
var _btn_bp_measure: Button = null
var _btn_bp_wheel_sweep: Button = null
var _btn_bp_motor_bodies: Button = null
var _btn_bp_sizing_box: Button = null
var _btn_bp_clear_meas: Button = null
var _lbl_bp_tolerance: Label = null
var _lbl_bom_table: RichTextLabel = null
var _caliper_checks: Array[CheckBox] = []

# Edit Arena (Build Mode) controls
var _chk_build_active: CheckButton = null
var _build_kind_buttons: Dictionary = {}
var _chk_build_snap: CheckBox = null
var _btn_build_undo: Button = null
var _btn_build_redo: Button = null
var _lbl_build_selected: RichTextLabel = null
var _build_pos_x_spin: SpinBox = null
var _build_pos_y_spin: SpinBox = null
var _build_size_l_spin: SpinBox = null
var _build_size_w_spin: SpinBox = null
var _lbl_build_warnings: RichTextLabel = null

# Soft-Contact Bench slot (Task 8 MuJoCoBridge & interactive drawer)
var _soft_contact_slot: VBoxContainer = null
var _soft_contact_placeholder_lbl: RichTextLabel = null
var _soft_bench_opt: OptionButton = null
var _soft_backend_opt: OptionButton = null
var _soft_sidecar_edit: LineEdit = null
var _soft_sidecar_btn: Button = null
var _soft_cmd_sliders: Dictionary = {}
var _soft_cmd_spins: Dictionary = {}
var _soft_chk_max_torque: CheckBox = null
var _soft_step_btn: Button = null
var _soft_nominal_btn: Button = null
var _soft_overload_btn: Button = null
var _soft_reset_btn: Button = null
var _soft_hazard_banner: PanelContainer = null
var _soft_hazard_lbl: Label = null
var _soft_contact_viz: SoftContactVisualizerPanel = null
var _soft_readout_lbl: RichTextLabel = null
var _last_synced_soft_bench_id: String = ""
var _last_synced_soft_mu_sig: String = ""

# Save / RL / Telemetry controls
var _json_text_edit: TextEdit = null
var _lbl_custom_policy_meta: Label = null
var _rl_inspector_panel: RlInspectorPanel = null
var _cem_preset_opt: OptionButton = null
var _cem_preset_ids: Array[String] = []
var _cem_snapshot_opt: OptionButton = null
var _cem_snapshot_ids: Array[String] = []
var _cem_snapshot_sig: String = ""
var _cem_ui_run_counter: int = 0
var _cem_snap_load_btn: Button = null
var _cem_snap_duel_btn: Button = null
var _cem_snapshots_lbl: Label = null
var _cem_train_btn: Button = null
var _cem_load_btn: Button = null
var _cem_duel_btn: Button = null
var _cem_export_btn: Button = null
var _cem_cancel_btn: Button = null
var _cem_progress: ProgressBar = null
var _cem_status_lbl: Label = null
var _cem_chart_panel: CemFitnessChartPanel = null
var _cem_duel_lbl: Label = null
var _lbl_save_status: Label = null

# Mobile Touch HUD controls
var _mobile_touch_hud: Control = null
var _mobile_dpad_panel: PanelContainer = null
var _mobile_dpad_grid: GridContainer = null
var _mobile_dpad_cells: Array[Control] = []
var _mobile_dpad_buttons: Array[Button] = []
var _mobile_act_panel: PanelContainer = null
var _mobile_act_grid: GridContainer = null
var _mobile_act_buttons: Array[Button] = []
var _mobile_btn_pause: Button = null

# Picture-in-Picture (PiP) Onboard FPV viewport (opt-in, default OFF)
var _pip_fpv_panel: PanelContainer = null
var _pip_fpv_viewport: SubViewport = null
var _pip_fpv_camera: Camera3D = null
var _pip_fpv_tag_lbl: Label = null
var _pip_refresh_accum: float = 0.0
const PIP_REFRESH_INTERVAL_S := 1.0 / 30.0

# Match Replay & Contact-Event Scrubber bar
var _replay_bar: PanelContainer = null
var _btn_replay_play: Button = null
var _btn_replay_speed: Button = null
var _btn_replay_prev_contact: Button = null
var _btn_replay_next_contact: Button = null
var _btn_replay_prev_event: Button = null
var _btn_replay_next_event: Button = null
var _lbl_replay_info: Label = null
var _replay_timeline_bar: ReplayTimelineBar = null
var _replay_slider: HSlider = null
var _btn_replay_exit: Button = null


func _ready() -> void:
	layer = 10
	_ensure_ui_built()
	_detect_touch_platform()
	_connect_viewport_resize()
	_sync_touch_visibility()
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
	_bind_build_mode(build_mode)
	_ensure_ui_built()
	_detect_touch_platform()
	_connect_viewport_resize()
	_populate_catalog_options()
	_sync_touch_visibility()
	apply_responsive_mobile_layout()


func _process(delta: float) -> void:
	var real_dt := clampf(delta / maxf(0.01, Engine.time_scale), 0.0, 0.1)
	if _exploded_anim_playing and _main != null:
		var cur := float(_last_diag.get("exploded_factor", 0.0))
		var nxt := cur + _exploded_anim_dir * real_dt * 0.75
		if nxt >= 1.0:
			nxt = 1.0
			_exploded_anim_playing = false
		elif nxt <= 0.0:
			nxt = 0.0
			_exploded_anim_playing = false
		_call_main("set_exploded_factor", [nxt])
	if _status_toast != null and _status_toast.visible and _toast_remaining_s > 0.0:
		_toast_remaining_s = maxf(0.0, _toast_remaining_s - real_dt)
		if _toast_remaining_s <= 0.0:
			_status_toast.visible = false
			_status_toast.modulate.a = 1.0
		elif _toast_remaining_s < TOAST_FADE_S:
			_status_toast.modulate.a = clampf(_toast_remaining_s / TOAST_FADE_S, 0.0, 1.0)
		else:
			_status_toast.modulate.a = 1.0
	if _pip_fpv_panel != null and _pip_fpv_panel.visible and _pip_fpv_viewport != null:
		_pip_refresh_accum += real_dt
		if _pip_refresh_accum >= PIP_REFRESH_INTERVAL_S:
			_pip_refresh_accum = 0.0
			_sync_pip_fpv_camera_and_render()


# ==============================================================================
# Public API (Main, Tests, and Task 8 Bridge)
# ==============================================================================

func get_active_drawer() -> String:
	return _active_drawer


func set_active_drawer(drawer_id: String) -> void:
	_ensure_ui_built()
	var clean := drawer_id.strip_edges().to_lower()
	if not clean.is_empty() and not _drawer_pages.has(clean):
		return
	var changed := (_active_drawer != clean)
	_active_drawer = clean
	if _side_drawer != null:
		_side_drawer.visible = not _active_drawer.is_empty()
	for did in _drawer_pages.keys():
		var page := _drawer_pages[did] as Control
		if page != null:
			page.visible = (str(did) == _active_drawer)
	if changed and _drawer_scroll != null:
		_drawer_scroll.scroll_vertical = 0
		_drawer_scroll.scroll_horizontal = 0
	for did in _drawer_tab_buttons.keys():
		var btn := _drawer_tab_buttons[did] as Button
		if btn != null:
			var active := (str(did) == _active_drawer)
			_style_chip_button(btn, COL_CYAN if active else COL_BORDER, active)
	if _btn_top_drawer_toggle != null:
		_btn_top_drawer_toggle.text = "Close Panel" if not _active_drawer.is_empty() else "Pit-Wall Panel"
	_sync_touch_visibility()
	_sync_center_overlay_bounds()
	if changed:
		drawer_changed.emit(_active_drawer)


func set_active_preset_highlight(preset_id: String) -> void:
	_active_preset = preset_id
	for pid in _preset_buttons.keys():
		var btn := _preset_buttons[pid] as Button
		if btn != null:
			var is_cur := (str(pid) == preset_id)
			_style_chip_button(btn, COL_EMERALD if is_cur else COL_BORDER, is_cur)


func is_experimental_badge_visible() -> bool:
	return _placeholder_banner != null and _placeholder_banner.visible


func is_touch_controls_visible() -> bool:
	return _mobile_touch_hud != null and _mobile_touch_hud.visible


func is_pip_fpv_visible() -> bool:
	return _pip_fpv_panel != null and _pip_fpv_panel.visible


func get_pip_fpv_viewport() -> SubViewport:
	return _pip_fpv_viewport


func is_replay_bar_visible() -> bool:
	return _replay_bar != null and _replay_bar.visible


func set_touch_controls_forced(forced: Variant) -> void:
	_ensure_ui_built()
	if forced == null:
		_touch_override = -1
	elif bool(forced):
		_touch_override = 1
	else:
		_touch_override = 0
	_sync_touch_visibility()
	apply_responsive_mobile_layout()


func get_virtual_drive_input() -> Dictionary:
	var x := _touch_joystick_vec.x
	var y := _touch_joystick_vec.y
	if absf(x) < 1e-4 and absf(y) < 1e-4:
		x = (1.0 if bool(_touch_dpad_held["right"]) else 0.0) - (1.0 if bool(_touch_dpad_held["left"]) else 0.0)
		y = (1.0 if bool(_touch_dpad_held["up"]) else 0.0) - (1.0 if bool(_touch_dpad_held["down"]) else 0.0)
	var gate_trig := _touch_gate_toggle_queued
	_touch_gate_toggle_queued = false
	return {
		"forward": clampf(y, -1.0, 1.0),
		"strafe": clampf(x, -1.0, 1.0),
		"turn": clampf(-x, -1.0, 1.0),
		"lift_dir": _touch_lift_dir,
		"gate_toggle": gate_trig,
	}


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
	return _soft_contact_slot


func set_soft_contact_slot_content(custom_panel: Control) -> void:
	_ensure_ui_built()
	if _soft_contact_slot == null:
		return
	for ch in _soft_contact_slot.get_children():
		_soft_contact_slot.remove_child(ch)
		ch.free()
	_soft_contact_placeholder_lbl = null
	_soft_bench_opt = null
	_soft_backend_opt = null
	_soft_sidecar_edit = null
	_soft_sidecar_btn = null
	_soft_cmd_sliders.clear()
	_soft_cmd_spins.clear()
	_soft_chk_max_torque = null
	_soft_step_btn = null
	_soft_overload_btn = null
	_soft_reset_btn = null
	_soft_hazard_banner = null
	_soft_hazard_lbl = null
	_soft_contact_viz = null
	_soft_readout_lbl = null
	_last_synced_soft_bench_id = ""
	_last_synced_soft_mu_sig = ""
	if custom_panel != null:
		_soft_contact_slot.add_child(custom_panel)


func show_toast(message: String, is_error: bool = false, duration_s: float = -1.0) -> void:
	_ensure_ui_built()
	if _status_toast == null or _status_toast_label == null:
		return
	_status_toast_label.text = message
	var show_it := not message.is_empty()
	_status_toast.visible = show_it
	_status_toast.modulate.a = 1.0
	if show_it:
		_toast_remaining_s = duration_s if duration_s > 0.0 else (TOAST_ERROR_DURATION_S if is_error else TOAST_DEFAULT_DURATION_S)
	else:
		_toast_remaining_s = 0.0
	var accent := COL_RED if is_error else COL_EMERALD
	_status_toast.add_theme_stylebox_override("panel", _make_panel_style(Color(0.06, 0.09, 0.14, 0.96), accent, 6, 2, 10, 6))
	_status_toast_label.add_theme_color_override("font_color", Color(1.0, 0.85, 0.85) if is_error else Color(0.86, 1.0, 0.90))
	_sync_center_overlay_bounds()


func hide_toast() -> void:
	_toast_remaining_s = 0.0
	if _status_toast != null:
		_status_toast.visible = false
		_status_toast.modulate.a = 1.0


func set_active_demo_highlight(demo_id: String) -> void:
	_active_demo_id = demo_id.strip_edges().to_lower()
	for did in _demo_buttons.keys():
		var btn := _demo_buttons[did] as Button
		if btn != null:
			var acc: Color = btn.get_meta("demo_accent", COL_CYAN) as Color if btn.has_meta("demo_accent") else COL_CYAN
			_style_chip_button(btn, acc, str(did) == _active_demo_id)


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


func _query_css_viewport_size() -> Vector2:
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


func _sync_root_content_scale() -> void:
	if not is_inside_tree():
		return
	var tree := get_tree()
	if tree == null or tree.root == null:
		return
	if get_viewport() != tree.root:
		return
	var css_sz := _query_css_viewport_size()
	if css_sz.x <= 0.0 or css_sz.y <= 0.0:
		return
	var target_scale := compute_responsive_content_scale(css_sz)
	if absf(tree.root.content_scale_factor - target_scale) > 0.005:
		tree.root.content_scale_factor = target_scale


func apply_responsive_mobile_layout(viewport_size: Vector2 = Vector2.ZERO) -> bool:
	_ensure_ui_built()
	var vp := viewport_size
	if vp.x <= 0.0 or vp.y <= 0.0:
		_sync_root_content_scale()
		if is_inside_tree() and get_viewport() != null:
			vp = get_viewport().get_visible_rect().size
		else:
			vp = Vector2(1280.0, 720.0)
	_last_layout_vp = vp

	var touch_enabled := _is_touch_enabled()
	_sync_touch_visibility(vp)
	var portrait_or_narrow := (vp.y > vp.x) or (minf(vp.x, vp.y) > 0.0 and minf(vp.x, vp.y) < 700.0)
	var use_portrait := touch_enabled and portrait_or_narrow
	var use_compact := vp.x < 760.0

	if not _compact_initialized or use_compact != _compact_top_bar:
		_compact_initialized = true
		_compact_top_bar = use_compact
		if _top_bar != null:
			_top_bar.add_theme_stylebox_override(
				"panel",
				_make_panel_style(COL_BG_DARK, COL_BORDER, 8, 1, 6 if use_compact else 8, 4 if use_compact else 5)
			)
		if _top_action_flow != null:
			_top_action_flow.add_theme_constant_override("h_separation", 4 if use_compact else 6)
			_top_action_flow.add_theme_constant_override("v_separation", 3 if use_compact else 4)
		if _top_title_lbl != null:
			_top_title_lbl.add_theme_font_size_override("font_size", 12 if use_compact else 14)
		if _lbl_top_status != null:
			_lbl_top_status.add_theme_font_size_override("font_size", 11 if use_compact else 13)
		for g_lbl in [_lbl_gate_10in_top, _lbl_gate_gap_top]:
			if g_lbl != null:
				(g_lbl as Label).add_theme_font_size_override("font_size", 11 if use_compact else 12)
		for tb in _top_bar_buttons:
			if tb != null:
				tb.set_meta("chip_compact", use_compact)
				tb.add_theme_font_size_override("font_size", 11 if use_compact else 12)
				var acc: Color = tb.get_meta("chip_accent", COL_BORDER) as Color if tb.has_meta("chip_accent") else COL_BORDER
				var fil: bool = bool(tb.get_meta("chip_filled", false)) if tb.has_meta("chip_filled") else false
				_style_chip_button(tb, acc, fil)
		if _bottom_prov_lbl != null:
			_bottom_prov_lbl.text = PROVENANCE_NOTICE_COMPACT if use_compact else PROVENANCE_NOTICE
			_bottom_prov_lbl.add_theme_font_size_override("font_size", 10 if use_compact else 11)
		if _btn_top_camera != null:
			_btn_top_camera.visible = not use_compact
		if _btn_top_help != null:
			_btn_top_help.visible = not use_compact
		if not _last_diag.is_empty():
			_refresh_top_bar(_last_diag)

	if _bottom_keys_lbl != null:
		_bottom_keys_lbl.visible = not (use_compact or touch_enabled)

	if _side_drawer != null:
		var drawer_w := clampf(vp.x - 24.0, 280.0, 420.0)
		_side_drawer.offset_left = -drawer_w - 12.0
		_side_drawer.offset_right = -12.0
		if vp.y < 600.0:
			_side_drawer.offset_bottom = -42.0
		else:
			_side_drawer.offset_bottom = -46.0

	if _help_modal_card != null:
		var modal_w := minf(560.0, maxf(296.0, vp.x - 24.0))
		var modal_h := minf(420.0, maxf(260.0, vp.y - 88.0))
		_help_modal_card.custom_minimum_size = Vector2(modal_w, modal_h)

	_sync_center_overlay_bounds(vp)
	_sync_top_bar_layout_bounds()

	var layout_sig := "%s|%d|%d" % ["1" if use_portrait else "0", int(roundf(vp.x)), int(roundf(vp.y))]
	if _layout_initialized and layout_sig == _last_layout_sig:
		return _portrait_layout_active

	_layout_initialized = true
	_last_layout_sig = layout_sig
	_portrait_layout_active = use_portrait

	if use_portrait:
		var margin_x := 10.0 if vp.x < 405.0 else 12.0
		var panel_w := minf(176.0, floorf(vp.x * 0.44))
		var panel_pad := 6 if vp.x < 410.0 else 7
		var dpad_sep := 4
		var dpad_cell := maxf(44.0, floorf((panel_w - 2.0 * float(panel_pad) - 2.0 * float(dpad_sep)) / 3.0))
		var dpad_span := 3.0 * dpad_cell + 2.0 * float(dpad_sep) + 2.0 * float(panel_pad)
		var eff_dpad_w := maxf(panel_w, dpad_span)
		var panel_bottom := -44.0

		if _mobile_dpad_panel != null:
			_mobile_dpad_panel.add_theme_stylebox_override(
				"panel",
				_make_panel_style(Color(0.06, 0.09, 0.13, 0.72), COL_BORDER, 14, 1, panel_pad, panel_pad)
			)
			_mobile_dpad_panel.offset_left = margin_x
			_mobile_dpad_panel.offset_right = margin_x + eff_dpad_w
			_mobile_dpad_panel.offset_top = panel_bottom - dpad_span
			_mobile_dpad_panel.offset_bottom = panel_bottom
		if _mobile_dpad_grid != null:
			_mobile_dpad_grid.add_theme_constant_override("h_separation", dpad_sep)
			_mobile_dpad_grid.add_theme_constant_override("v_separation", dpad_sep)
		for cell in _mobile_dpad_cells:
			if cell != null:
				cell.custom_minimum_size = Vector2(dpad_cell, dpad_cell)
		for dbtn in _mobile_dpad_buttons:
			if dbtn != null:
				dbtn.set_meta("chip_compact", true)
				dbtn.add_theme_font_size_override("font_size", 18)
				var d_acc: Color = dbtn.get_meta("chip_accent", COL_CYAN) as Color if dbtn.has_meta("chip_accent") else COL_CYAN
				var d_fil: bool = bool(dbtn.get_meta("chip_filled", false)) if dbtn.has_meta("chip_filled") else false
				_style_chip_button(dbtn, d_acc, d_fil)

		var act_sep := 4
		var act_btn_w := floorf((panel_w - 2.0 * float(panel_pad) - float(act_sep)) * 0.5)
		var act_btn_h := clampf(floorf((dpad_span - 2.0 * float(panel_pad) - 2.0 * float(act_sep)) / 3.0), 44.0, 52.0)
		var act_h := 3.0 * act_btn_h + 2.0 * float(act_sep) + 2.0 * float(panel_pad)
		if _mobile_act_panel != null:
			_mobile_act_panel.add_theme_stylebox_override(
				"panel",
				_make_panel_style(Color(0.06, 0.09, 0.13, 0.72), COL_BORDER, 14, 1, panel_pad, panel_pad)
			)
			_mobile_act_panel.offset_left = -margin_x - panel_w
			_mobile_act_panel.offset_right = -margin_x
			_mobile_act_panel.offset_top = panel_bottom - act_h
			_mobile_act_panel.offset_bottom = panel_bottom
		if _mobile_act_grid != null:
			_mobile_act_grid.add_theme_constant_override("h_separation", act_sep)
			_mobile_act_grid.add_theme_constant_override("v_separation", act_sep)
		var act_font := 13 if vp.x < 405.0 else 14
		for abtn in _mobile_act_buttons:
			if abtn != null:
				abtn.set_meta("chip_compact", true)
				abtn.custom_minimum_size = Vector2(act_btn_w, act_btn_h)
				abtn.add_theme_font_size_override("font_size", act_font)
				var a_acc: Color = abtn.get_meta("chip_accent", COL_BORDER) as Color if abtn.has_meta("chip_accent") else COL_BORDER
				var a_fil: bool = bool(abtn.get_meta("chip_filled", false)) if abtn.has_meta("chip_filled") else false
				_style_chip_button(abtn, a_acc, a_fil)
	else:
		if _mobile_dpad_panel != null:
			_mobile_dpad_panel.add_theme_stylebox_override(
				"panel",
				_make_panel_style(Color(0.06, 0.09, 0.13, 0.72), COL_BORDER, 14, 1, 8, 8)
			)
			_mobile_dpad_panel.offset_left = 16.0
			_mobile_dpad_panel.offset_right = 186.0
			_mobile_dpad_panel.offset_top = -222.0
			_mobile_dpad_panel.offset_bottom = -52.0
		if _mobile_dpad_grid != null:
			_mobile_dpad_grid.add_theme_constant_override("h_separation", 4)
			_mobile_dpad_grid.add_theme_constant_override("v_separation", 4)
		for cell in _mobile_dpad_cells:
			if cell != null:
				cell.custom_minimum_size = Vector2(48.0, 48.0)
		for dbtn in _mobile_dpad_buttons:
			if dbtn != null:
				dbtn.set_meta("chip_compact", false)
				dbtn.add_theme_font_size_override("font_size", 16)
				var d_acc: Color = dbtn.get_meta("chip_accent", COL_CYAN) as Color if dbtn.has_meta("chip_accent") else COL_CYAN
				var d_fil: bool = bool(dbtn.get_meta("chip_filled", false)) if dbtn.has_meta("chip_filled") else false
				_style_chip_button(dbtn, d_acc, d_fil)

		if _mobile_act_panel != null:
			_mobile_act_panel.add_theme_stylebox_override(
				"panel",
				_make_panel_style(Color(0.06, 0.09, 0.13, 0.72), COL_BORDER, 14, 1, 8, 8)
			)
			_mobile_act_panel.offset_left = -228.0
			_mobile_act_panel.offset_right = -16.0
			_mobile_act_panel.offset_top = -200.0
			_mobile_act_panel.offset_bottom = -52.0
		if _mobile_act_grid != null:
			_mobile_act_grid.add_theme_constant_override("h_separation", 6)
			_mobile_act_grid.add_theme_constant_override("v_separation", 6)
		for abtn in _mobile_act_buttons:
			if abtn != null:
				abtn.set_meta("chip_compact", false)
				abtn.custom_minimum_size = Vector2(96.0, 42.0)
				abtn.add_theme_font_size_override("font_size", 13)
				var a_acc: Color = abtn.get_meta("chip_accent", COL_BORDER) as Color if abtn.has_meta("chip_accent") else COL_BORDER
				var a_fil: bool = bool(abtn.get_meta("chip_filled", false)) if abtn.has_meta("chip_filled") else false
				_style_chip_button(abtn, a_acc, a_fil)

	return _portrait_layout_active


func refresh_from_diagnostics(diag: Dictionary) -> void:
	_ensure_ui_built()
	_last_diag = diag.duplicate(true)
	var prev_sync := _syncing_ui
	_syncing_ui = true

	_refresh_top_bar(diag)
	_refresh_world_tab(diag)
	_refresh_parts_tab(diag)
	_refresh_assembly_tab(diag)
	_refresh_build_tab(diag)
	_refresh_soft_contact_slot(diag)
	_refresh_save_rl_tab(diag)
	_refresh_replay_bar(diag)
	_refresh_pip_fpv(diag)
	_refresh_minimap(diag)
	_refresh_live_mode_pill(diag)
	_sync_center_overlay_bounds()

	set_active_preset_highlight(str(diag.get("active_preset", "")))
	var wanted_drawer := str(diag.get("active_drawer", _active_drawer))
	if wanted_drawer != _active_drawer:
		set_active_drawer(wanted_drawer)

	if _mobile_btn_pause != null:
		_mobile_btn_pause.text = "Resume" if bool(diag.get("paused", false)) else "Pause"

	_syncing_ui = prev_sync


func refresh_build_selection_and_warnings() -> void:
	if _main != null and _main.has_method("get_diagnostics"):
		refresh_from_diagnostics(_main.call("get_diagnostics") as Dictionary)
		return
	var prev_sync := _syncing_ui
	_syncing_ui = true
	_refresh_build_tab(_last_diag)
	_syncing_ui = prev_sync


# ==============================================================================
# Build UI Hierarchy
# ==============================================================================

func _ensure_ui_built() -> void:
	if _ui_built:
		return
	_ui_built = true

	_root = Control.new()
	_root.name = "HudRoot"
	_root.set_anchors_preset(Control.PRESET_FULL_RECT)
	_root.mouse_filter = Control.MOUSE_FILTER_IGNORE
	_root.theme = _build_hud_theme()
	add_child(_root)

	_onboard_reticle_overlay = FpvReticleOverlay.new()
	_onboard_reticle_overlay.name = "OnboardFpvReticleOverlay"
	_onboard_reticle_overlay.compact = false
	_onboard_reticle_overlay.visible = false
	_root.add_child(_onboard_reticle_overlay)

	_build_top_bar()
	_build_side_drawer()
	_build_bottom_strip()
	_build_live_mode_pill()
	_build_replay_bar()
	_build_pip_fpv_panel()
	_build_minimap_panel()
	_build_status_toast()
	_build_mobile_touch_hud()
	_build_help_modal()


func _build_top_bar() -> void:
	_top_bar = PanelContainer.new()
	_top_bar.name = "TopPitWallBar"
	_top_bar.anchor_left = 0.0
	_top_bar.anchor_right = 1.0
	_top_bar.anchor_top = 0.0
	_top_bar.anchor_bottom = 0.0
	_top_bar.offset_left = 8.0
	_top_bar.offset_right = -8.0
	_top_bar.offset_top = 6.0
	_top_bar.offset_bottom = 72.0
	_top_bar.mouse_filter = Control.MOUSE_FILTER_STOP
	_top_bar.add_theme_stylebox_override("panel", _make_panel_style(COL_BG_DARK, COL_BORDER, 8, 1, 8, 5))
	_top_bar.minimum_size_changed.connect(_sync_top_bar_layout_bounds)
	_root.add_child(_top_bar)

	var vbox := VBoxContainer.new()
	vbox.name = "TopBarVBox"
	vbox.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	vbox.add_theme_constant_override("separation", 4)
	_top_bar.add_child(vbox)

	# Row 1: Wrapping action/preset flow so narrow mobile viewports (390-430 px) never clip buttons
	_top_action_flow = HFlowContainer.new()
	_top_action_flow.name = "TopActionFlow"
	_top_action_flow.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	_top_action_flow.add_theme_constant_override("h_separation", 6)
	_top_action_flow.add_theme_constant_override("v_separation", 4)
	vbox.add_child(_top_action_flow)

	_top_title_lbl = Label.new()
	_top_title_lbl.name = "BrandLabel"
	_top_title_lbl.text = "ARENA SIM"
	_top_title_lbl.add_theme_font_size_override("font_size", 14)
	_top_title_lbl.add_theme_color_override("font_color", COL_CYAN)
	_top_action_flow.add_child(_top_title_lbl)

	_top_bar_buttons.clear()
	for pdef in PRESET_DEFS:
		var pid := str(pdef["id"])
		var btn := _make_chip_button(str(pdef["label"]), "PresetBtn_%s" % pid, COL_BORDER, false)
		btn.pressed.connect(_on_preset_pressed.bind(pid))
		_top_action_flow.add_child(btn)
		_preset_buttons[pid] = btn
		_top_bar_buttons.append(btn)

	_btn_top_pause = _make_chip_button("Pause", "TopPauseButton", COL_AMBER, false)
	_btn_top_pause.pressed.connect(func() -> void:
		var cur_p := bool(_last_diag.get("paused", false))
		_call_main("set_paused", [not cur_p])
	)
	_top_action_flow.add_child(_btn_top_pause)
	_top_bar_buttons.append(_btn_top_pause)

	_btn_top_speed = _make_chip_button("1x", "TopSpeedButton", COL_BORDER, false)
	_btn_top_speed.pressed.connect(func() -> void:
		var cycle: Array[float] = [1.0, 2.0, 4.0, 8.0, 0.5]
		var cur_s := float(_last_diag.get("sim_speed", 1.0))
		var cur_idx := 0
		for i in range(cycle.size()):
			if absf(cur_s - cycle[i]) < 0.05:
				cur_idx = i
				break
		_call_main("set_sim_speed", [cycle[(cur_idx + 1) % cycle.size()]])
	)
	_top_action_flow.add_child(_btn_top_speed)
	_top_bar_buttons.append(_btn_top_speed)

	_btn_top_camera = _make_chip_button("Cam: Orbit", "TopCameraButton", COL_BORDER, false)
	_btn_top_camera.tooltip_text = "Cycle camera view (1 Orbit, 2 Chase, 3 Onboard FPV, 4 Workshop Walk)"
	_btn_top_camera.pressed.connect(func() -> void:
		var order: Array[String] = ["orbit", "chase", "onboard", "walk"]
		var cur_cam := str(_last_diag.get("camera_mode", "orbit"))
		var idx := order.find(cur_cam)
		var nxt := order[(idx + 1) % order.size()] if idx >= 0 else "chase"
		_call_main("set_camera_mode", [nxt])
	)
	_top_action_flow.add_child(_btn_top_camera)
	_top_bar_buttons.append(_btn_top_camera)

	var reset_btn := _make_chip_button("Reset", "TopResetButton", COL_BORDER, false)
	reset_btn.pressed.connect(func() -> void: _call_main("reset_match", []))
	_top_action_flow.add_child(reset_btn)
	_top_bar_buttons.append(reset_btn)

	_btn_top_drawer_toggle = _make_chip_button("Pit-Wall Panel", "TopDrawerToggleButton", COL_CYAN, false)
	_btn_top_drawer_toggle.pressed.connect(func() -> void:
		if _active_drawer.is_empty():
			_request_drawer("world")
		else:
			_request_drawer("")
	)
	_top_action_flow.add_child(_btn_top_drawer_toggle)
	_top_bar_buttons.append(_btn_top_drawer_toggle)

	_btn_top_help = _make_chip_button("?", "TopHelpButton", COL_BORDER, false)
	_btn_top_help.tooltip_text = "Controls & GM2 V3.1 quick reference (? or H)"
	_btn_top_help.pressed.connect(func() -> void: toggle_help_modal())
	_top_action_flow.add_child(_btn_top_help)
	_top_bar_buttons.append(_btn_top_help)

	# Row 2: Full-width clipped telemetry readout + compliance gate badges
	var status_row := HBoxContainer.new()
	status_row.name = "TopStatusRow"
	status_row.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	status_row.add_theme_constant_override("separation", 8)
	vbox.add_child(status_row)

	_lbl_top_status = Label.new()
	_lbl_top_status.name = "TopStatusLabel"
	_lbl_top_status.text = "t=0.0s | WAIT_START | Laps 0/3 | 0/390 pts | EKF 0.00 in"
	_lbl_top_status.custom_minimum_size = Vector2(40.0, 0.0)
	_lbl_top_status.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	_lbl_top_status.clip_text = true
	_lbl_top_status.add_theme_font_size_override("font_size", 13)
	_lbl_top_status.add_theme_color_override("font_color", COL_TEXT)
	status_row.add_child(_lbl_top_status)

	_lbl_gate_10in_top = Label.new()
	_lbl_gate_10in_top.name = "TopGate10InBadge"
	_lbl_gate_10in_top.text = "10in:PASS"
	_lbl_gate_10in_top.add_theme_font_size_override("font_size", 12)
	status_row.add_child(_lbl_gate_10in_top)

	_lbl_gate_gap_top = Label.new()
	_lbl_gate_gap_top.name = "TopGateMotorGapBadge"
	_lbl_gate_gap_top.text = "Gap:FAIL"
	_lbl_gate_gap_top.add_theme_font_size_override("font_size", 12)
	status_row.add_child(_lbl_gate_gap_top)


func _build_side_drawer() -> void:
	_side_drawer = PanelContainer.new()
	_side_drawer.name = "SideDrawer"
	_side_drawer.anchor_left = 1.0
	_side_drawer.anchor_right = 1.0
	_side_drawer.anchor_top = 0.0
	_side_drawer.anchor_bottom = 1.0
	_side_drawer.offset_left = -432.0
	_side_drawer.offset_right = -12.0
	_side_drawer.offset_top = 56.0
	_side_drawer.offset_bottom = -46.0
	_side_drawer.visible = false
	_side_drawer.mouse_filter = Control.MOUSE_FILTER_STOP
	_side_drawer.add_theme_stylebox_override("panel", _make_panel_style(COL_BG_DARK, COL_BORDER, 10, 1, 10, 10))
	_root.add_child(_side_drawer)

	var vbox := VBoxContainer.new()
	vbox.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	vbox.add_theme_constant_override("separation", 8)
	_side_drawer.add_child(vbox)

	var tab_row := HFlowContainer.new()
	tab_row.name = "DrawerTabBar"
	tab_row.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	tab_row.add_theme_constant_override("h_separation", 4)
	tab_row.add_theme_constant_override("v_separation", 4)
	vbox.add_child(tab_row)

	for tdef in DRAWER_TABS:
		var did := str(tdef["id"])
		var tbtn := _make_chip_button(str(tdef["label"]), "TabBtn_%s" % did, COL_BORDER, false)
		tbtn.pressed.connect(_request_drawer.bind(did))
		tab_row.add_child(tbtn)
		_drawer_tab_buttons[did] = tbtn

	var close_btn := _make_chip_button("Hide", "DrawerHideBtn", COL_BORDER, false)
	close_btn.pressed.connect(_request_drawer.bind(""))
	tab_row.add_child(close_btn)

	_drawer_scroll = ScrollContainer.new()
	_drawer_scroll.name = "DrawerScroll"
	_drawer_scroll.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	_drawer_scroll.size_flags_vertical = Control.SIZE_EXPAND_FILL
	_drawer_scroll.horizontal_scroll_mode = ScrollContainer.SCROLL_MODE_DISABLED
	vbox.add_child(_drawer_scroll)

	var pages_host := VBoxContainer.new()
	pages_host.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	pages_host.add_theme_constant_override("separation", 8)
	_drawer_scroll.add_child(pages_host)

	_build_world_tab(pages_host)
	_build_parts_tab(pages_host)
	_build_assembly_tab(pages_host)
	_build_build_tab(pages_host)
	_build_soft_contact_tab(pages_host)
	_build_save_rl_tab(pages_host)


func _make_drawer_page(parent: Control, id: String) -> VBoxContainer:
	var page := VBoxContainer.new()
	page.name = "DrawerPage_%s" % id
	page.visible = false
	page.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	page.add_theme_constant_override("separation", 8)
	parent.add_child(page)
	_drawer_pages[id] = page
	return page


func _build_world_tab(parent: Control) -> void:
	var page := _make_drawer_page(parent, "world")

	# Experimental Placeholder Banner (enf-align & adv-small)
	_placeholder_banner = PanelContainer.new()
	_placeholder_banner.name = "ExperimentalPlaceholderBanner"
	_placeholder_banner.visible = false
	_placeholder_banner.add_theme_stylebox_override("panel", _make_panel_style(Color(0.28, 0.14, 0.04, 0.96), COL_AMBER, 6, 2, 8, 6))
	page.add_child(_placeholder_banner)

	_placeholder_label = Label.new()
	_placeholder_label.name = "ExperimentalPlaceholderLabel"
	_placeholder_label.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	_placeholder_label.custom_minimum_size = Vector2(40.0, 0.0)
	_placeholder_label.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	_placeholder_label.text = "Experimental placeholder — not an organizer ruling"
	_placeholder_label.add_theme_color_override("font_color", Color(1.0, 0.92, 0.72))
	_placeholder_label.add_theme_font_size_override("font_size", 12)
	_placeholder_banner.add_child(_placeholder_label)

	var demo_card := _make_section_card(page, "Quick Showcase Demos (1-Click)")
	var demo_row := HFlowContainer.new()
	demo_row.add_theme_constant_override("h_separation", 4)
	demo_row.add_theme_constant_override("v_separation", 4)
	demo_card.add_child(demo_row)
	var demo_specs: Array[Dictionary] = [
		{"id": "rl_cem_single", "label": "RL CEM (20/20)", "accent": COL_CYAN},
		{"id": "sensed_map_live", "label": "Sensed Map", "accent": Color.html("#d946ef")},
		{"id": "cw_tangential", "label": "CW Race", "accent": COL_EMERALD},
		{"id": "round_scoop_fpv", "label": "Round+Scoop FPV", "accent": COL_CYAN},
		{"id": "compact_8_5_round", "label": "Compact 8.5\" 390", "accent": COL_EMERALD},
		{"id": "guide_4pack_stress", "label": "4-Pack Stress", "accent": COL_AMBER},
	]
	_demo_buttons.clear()
	for dspec in demo_specs:
		var did := str(dspec["id"])
		var acc_c: Color = dspec["accent"] as Color
		var dbtn := _make_chip_button(str(dspec["label"]), "DemoBtn_%s" % did, acc_c, false)
		dbtn.set_meta("demo_accent", acc_c)
		dbtn.pressed.connect(func() -> void:
			set_active_demo_highlight(did)
			_call_main("apply_demo_scenario", [did])
		)
		demo_row.add_child(dbtn)
		_demo_buttons[did] = dbtn
	var world_copy_btn := _make_chip_button("Copy Link", "WorldCopyShareLinkBtn", COL_BORDER, false)
	world_copy_btn.pressed.connect(_on_copy_share_link_pressed)
	demo_row.add_child(world_copy_btn)

	var w_card := _make_section_card(page, "Ruleset World & Arena Geometry")
	_world_opt = _add_labeled_option(w_card, "World", "WorldOption")
	_world_opt.item_selected.connect(func(idx: int) -> void:
		if _syncing_ui or idx < 0 or idx >= _world_ids.size():
			return
		_call_main("set_world", [_world_ids[idx], int(_seed_spin.value) if _seed_spin != null else -1])
	)

	_divider_opt = _add_labeled_option(w_card, "Center Divider", "DividerOption")
	_divider_opt.item_selected.connect(func(idx: int) -> void:
		if _syncing_ui or idx < 0 or idx >= _divider_ids.size():
			return
		_call_main("set_divider_variant", [_divider_ids[idx]])
	)

	_wall_opt = _add_labeled_option(w_card, "Outer Walls", "WallOption")
	_wall_opt.add_item("1.00 in CAD nominal")
	_wall_opt.add_item("0.75 in actual 1x4 lumber")
	_wall_opt.item_selected.connect(func(idx: int) -> void:
		if _syncing_ui:
			return
		_call_main("set_wall_thickness", [0.75 if idx == 1 else 1.0])
	)

	_obstacle_opt = _add_labeled_option(w_card, "Obstacle Scale", "ObstaclePresetOption")
	_obstacle_preset_ids.clear()
	for odef in OBSTACLE_PRESET_DEFS:
		_obstacle_preset_ids.append(str(odef["id"]))
		_obstacle_opt.add_item(str(odef["label"]))
	_obstacle_opt.item_selected.connect(func(idx: int) -> void:
		if _syncing_ui or idx < 0 or idx >= _obstacle_preset_ids.size():
			return
		_call_main("set_obstacle_preset", [_obstacle_preset_ids[idx]])
	)
	_lbl_obstacle_note = _make_label(
		"Note: Build Guide p.11 (8.55x8.2 in) matches the 4-pack case (ASIN B00EX5K1GG); GM2 App. E photo cars are ~5.0x4.2 in (unmeasured).",
		COL_MUTED,
		11
	)
	_lbl_obstacle_note.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	w_card.add_child(_lbl_obstacle_note)

	var seed_row := HFlowContainer.new()
	seed_row.add_theme_constant_override("h_separation", 6)
	seed_row.add_theme_constant_override("v_separation", 4)
	w_card.add_child(seed_row)
	seed_row.add_child(_make_label("Seed (0..119):", COL_MUTED, 12))
	_seed_spin = _make_spinbox(0.0, 999.0, 1.0, 100.0, "SeedSpin")
	_seed_spin.value_changed.connect(func(val: float) -> void:
		if _syncing_ui:
			return
		var wid := str(_last_diag.get("world_id", "world-ccw-line-sq-adv-align"))
		_call_main("set_world", [wid, int(roundf(val))])
	)
	seed_row.add_child(_seed_spin)
	var prev_seed_btn := _make_chip_button("Prev Seed", "PrevSeedBtn", COL_BORDER, false)
	prev_seed_btn.pressed.connect(func() -> void:
		var wid := str(_last_diag.get("world_id", "world-ccw-line-sq-adv-align"))
		var cur_seed := int(_last_diag.get("seed", int(roundf(_seed_spin.value))))
		var prv := 119 if (cur_seed <= 100 or cur_seed > 119) else (cur_seed - 1)
		_call_main("set_world", [wid, prv])
	)
	seed_row.add_child(prev_seed_btn)
	var next_seed_btn := _make_chip_button("Next Seed", "NextSeedBtn", COL_CYAN, false)
	next_seed_btn.pressed.connect(func() -> void:
		var wid := str(_last_diag.get("world_id", "world-ccw-line-sq-adv-align"))
		var cur_seed := int(_last_diag.get("seed", int(roundf(_seed_spin.value))))
		var nxt := 100 if (cur_seed < 100 or cur_seed >= 119) else (cur_seed + 1)
		_call_main("set_world", [wid, nxt])
	)
	seed_row.add_child(next_seed_btn)
	_seed_split_lbl = _make_label("Split: eval (100-119)", COL_CYAN, 12)
	seed_row.add_child(_seed_split_lbl)

	var run_card := _make_section_card(page, "Controller & Simulation Modes")
	_ctrl_opt = _add_labeled_option(run_card, "Controller", "ControllerOption")
	for cdef in CONTROLLER_DEFS:
		_ctrl_ids.append(str(cdef["id"]))
		_ctrl_opt.add_item(str(cdef["label"]))
	_ctrl_opt.item_selected.connect(func(idx: int) -> void:
		if _syncing_ui or idx < 0 or idx >= _ctrl_ids.size():
			return
		_call_main("set_controller", [_ctrl_ids[idx]])
	)

	_hw_noise_opt = _add_labeled_option(run_card, "Sim-to-Real", "HardwareNoiseOption")
	_hw_noise_ids.clear()
	for pid in HardwareNoiseProfile.PROFILE_ORDER:
		_hw_noise_ids.append(pid)
		_hw_noise_opt.add_item(HardwareNoiseProfile.get_profile_label(pid))
	_hw_noise_opt.item_selected.connect(func(idx: int) -> void:
		if _syncing_ui or idx < 0 or idx >= _hw_noise_ids.size():
			return
		_call_main("set_hardware_noise_profile", [_hw_noise_ids[idx]])
	)
	_lbl_hw_noise_info = _make_label("Noise: nominal (clean 120 Hz baseline, 0 bias).", COL_MUTED, 11)
	_lbl_hw_noise_info.name = "HardwareNoiseInfoLabel"
	_lbl_hw_noise_info.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	run_card.add_child(_lbl_hw_noise_info)

	_chk_physical_exchange = CheckButton.new()
	_chk_physical_exchange.name = "PhysicalExchangeToggle"
	_chk_physical_exchange.text = "Physical Jolt Tire Exchange (off = 8.0s Timed Parity)"
	_chk_physical_exchange.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	_chk_physical_exchange.custom_minimum_size = Vector2(40.0, 0.0)
	_chk_physical_exchange.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	_chk_physical_exchange.focus_mode = Control.FOCUS_NONE
	_chk_physical_exchange.toggled.connect(func(on: bool) -> void:
		if not _syncing_ui:
			_call_main("set_exchange_mode", [on])
	)
	run_card.add_child(_chk_physical_exchange)

	_chk_movable_plush = CheckButton.new()
	_chk_movable_plush.name = "MovablePlushToggle"
	_chk_movable_plush.text = "Movable Plush (0.20 kg) (off = Rigid Blocker)"
	_chk_movable_plush.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	_chk_movable_plush.custom_minimum_size = Vector2(40.0, 0.0)
	_chk_movable_plush.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	_chk_movable_plush.focus_mode = Control.FOCUS_NONE
	_chk_movable_plush.toggled.connect(func(on: bool) -> void:
		if not _syncing_ui:
			_call_main("set_movable_plush", [on])
	)
	run_card.add_child(_chk_movable_plush)

	var spd_row := HFlowContainer.new()
	spd_row.add_theme_constant_override("h_separation", 4)
	spd_row.add_theme_constant_override("v_separation", 4)
	run_card.add_child(spd_row)

	_btn_pause_world = _make_chip_button("Pause", "WorldPauseBtn", COL_AMBER, false)
	_btn_pause_world.pressed.connect(func() -> void:
		_call_main("set_paused", [not bool(_last_diag.get("paused", false))])
	)
	spd_row.add_child(_btn_pause_world)

	var step_btn := _make_chip_button("Step +0.1s", "WorldStepBtn", COL_CYAN, false)
	step_btn.tooltip_text = "Step real 120 Hz Jolt physics forward +0.10 s (12 ticks) while paused (key . or Shift+. for 1 tick)"
	step_btn.pressed.connect(func() -> void: _call_main("step_paused_ticks", [12]))
	spd_row.add_child(step_btn)

	for sp in SPEED_PRESETS:
		var lbl := "%.1fx" % sp if sp < 1.0 else "%dx" % int(sp)
		var sbtn := _make_chip_button(lbl, "SpeedBtn_%s" % lbl, COL_BORDER, false)
		sbtn.pressed.connect(func() -> void: _call_main("set_sim_speed", [sp]))
		spd_row.add_child(sbtn)
		_speed_buttons[sp] = sbtn

	var rst_btn := _make_chip_button("Reset", "WorldResetBtn", COL_BORDER, false)
	rst_btn.pressed.connect(func() -> void: _call_main("reset_match", []))
	spd_row.add_child(rst_btn)

	_btn_start_flag = _make_chip_button("Flag: Auto", "StartFlagBtn", COL_BORDER, false)
	_btn_start_flag.pressed.connect(func() -> void:
		var cur_up := bool(_last_diag.get("start_flag_up", false))
		_call_main("set_start_flag_up", [not cur_up])
	)
	spd_row.add_child(_btn_start_flag)

	# Camera, Overlays & Quality
	var vis_card := _make_section_card(page, "Camera, Overlays & Graphics")
	var cam_row := HFlowContainer.new()
	cam_row.add_theme_constant_override("h_separation", 4)
	cam_row.add_theme_constant_override("v_separation", 4)
	vis_card.add_child(cam_row)
	for cdef in CAMERA_MODES:
		var cid := str(cdef["id"])
		var cbtn := _make_chip_button(str(cdef["label"]), "CamBtn_%s" % cid, COL_BORDER, false)
		cbtn.pressed.connect(func() -> void: _call_main("set_camera_mode", [cid]))
		cam_row.add_child(cbtn)
		_cam_buttons[cid] = cbtn
	_btn_walk_persp = _make_chip_button("V: 1P/3P", "WalkPerspBtn", COL_BORDER, false)
	_btn_walk_persp.pressed.connect(func() -> void: _call_main("toggle_walk_perspective", []))
	cam_row.add_child(_btn_walk_persp)

	_btn_pip_fpv = _make_chip_button("PiP FPV (I)", "PipFpvToggleBtn", COL_CYAN, false)
	_btn_pip_fpv.tooltip_text = "Toggle bottom-right Picture-in-Picture Onboard FPV camera feed (key I)"
	_btn_pip_fpv.pressed.connect(func() -> void:
		var cur_pip := bool(_last_diag.get("pip_fpv_enabled", false))
		_call_main("set_pip_fpv_enabled", [not cur_pip])
	)
	cam_row.add_child(_btn_pip_fpv)

	_btn_minimap_toggle = _make_chip_button("Minimap (M)", "MinimapToggleBtn", COL_EMERALD, false)
	_btn_minimap_toggle.tooltip_text = "Toggle bottom-left 2D Tactical Track Radar minimap (key M)"
	_btn_minimap_toggle.pressed.connect(func() -> void:
		var cur_mm := bool(_last_diag.get("minimap_enabled", false))
		_call_main("set_minimap_enabled", [not cur_mm])
	)
	cam_row.add_child(_btn_minimap_toggle)

	_btn_replay_toggle = _make_chip_button("Replay", "ReplayToggleBtn", COL_AMBER, false)
	_btn_replay_toggle.tooltip_text = "Open 20 Hz Match Replay & Contact-Event Scrubber"
	_btn_replay_toggle.pressed.connect(func() -> void:
		var cur_rep := bool(_last_diag.get("replay_active", false))
		_call_main("set_replay_active", [not cur_rep])
	)
	cam_row.add_child(_btn_replay_toggle)

	# Wave 49: Smooth Workshop Camera Tour Viewpoints
	var vp_row := HFlowContainer.new()
	vp_row.add_theme_constant_override("h_separation", 4)
	vp_row.add_theme_constant_override("v_separation", 4)
	vis_card.add_child(vp_row)
	for vpdef in ORBIT_VIEWPOINT_DEFS:
		var vpid := str(vpdef["id"])
		var vpbtn := _make_chip_button(str(vpdef["label"]), "ViewpointBtn_%s" % vpid, COL_BORDER, false)
		vpbtn.tooltip_text = "Smoothly glide orbit camera to %s viewpoint" % str(vpdef["label"])
		vpbtn.pressed.connect(func() -> void: _call_main("set_orbit_viewpoint", [vpid]))
		vp_row.add_child(vpbtn)
		_viewpoint_buttons[vpid] = vpbtn

	var ov_grid := GridContainer.new()
	ov_grid.columns = 2
	ov_grid.add_theme_constant_override("h_separation", 8)
	ov_grid.add_theme_constant_override("v_separation", 2)
	vis_card.add_child(ov_grid)
	for odef in OVERLAY_DEFS:
		var oid := str(odef["id"])
		var ochk := CheckBox.new()
		ochk.name = "OverlayChk_%s" % oid
		ochk.text = str(odef["label"])
		ochk.focus_mode = Control.FOCUS_NONE
		ochk.toggled.connect(func(on: bool) -> void:
			if not _syncing_ui:
				_call_main("set_overlay_flags", [{oid: on}])
		)
		ov_grid.add_child(ochk)
		_overlay_checks[oid] = ochk

	var tq_row := HFlowContainer.new()
	tq_row.add_theme_constant_override("h_separation", 4)
	tq_row.add_theme_constant_override("v_separation", 4)
	vis_card.add_child(tq_row)
	for tid in ["tier1", "tier0"]:
		var tbtn := _make_chip_button("Tier-1 PBR" if tid == "tier1" else "Tier-0 Block", "VisualTierBtn_%s" % tid, COL_BORDER, false)
		tbtn.pressed.connect(func() -> void: _call_main("set_visual_tier", [tid]))
		tq_row.add_child(tbtn)
		_tier_buttons[tid] = tbtn
	for qid in ["low", "medium", "high"]:
		var qbtn := _make_chip_button(qid.capitalize(), "QualityBtn_%s" % qid, COL_BORDER, false)
		qbtn.pressed.connect(func() -> void: _call_main("set_quality_preset", [qid]))
		tq_row.add_child(qbtn)
		_quality_buttons[qid] = qbtn
	for lmdef in LIGHTING_MOOD_DEFS:
		var lmid := str(lmdef["id"])
		var lmbtn := _make_chip_button(str(lmdef["label"]), "LightingBtn_%s" % lmid, COL_BORDER, false)
		lmbtn.tooltip_text = "Switch workshop lighting mood (%s)" % str(lmdef["label"])
		lmbtn.pressed.connect(func() -> void: _call_main("set_lighting_mood", [lmid]))
		tq_row.add_child(lmbtn)
		_lighting_buttons[lmid] = lmbtn

	# Live GM2 V3 Score & EKF Errors
	var score_card := _make_section_card(page, "Live GM2 V3 Score & 4-State EKF")
	_lbl_score_breakdown = _make_rich_label("ScoreBreakdownLabel", 174.0)
	score_card.add_child(_lbl_score_breakdown)
	_lbl_ekf_errors = _make_rich_label("EkfErrorsLabel", 72.0)
	score_card.add_child(_lbl_ekf_errors)

	# Wave 48: Pit-Wall 4-Channel Telemetry Sparklines (10 Hz rolling 15 s)
	var chart_card := _make_section_card(page, "Pit-Wall Telemetry Sparklines (10 Hz)")
	_telemetry_chart = TelemetryChartPanel.new()
	chart_card.add_child(_telemetry_chart)
	var chart_row := HBoxContainer.new()
	chart_row.add_theme_constant_override("separation", 6)
	chart_card.add_child(chart_row)
	var chart_hint := _make_label("15 s rolling: Speed, Bus V (10.5V ref), Slip, EKF Err", COL_MUTED, 11)
	chart_hint.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	chart_hint.custom_minimum_size = Vector2(40.0, 0.0)
	chart_hint.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	chart_row.add_child(chart_hint)
	var clr_chart_btn := _make_chip_button("Clear", "ClearSparklinesBtn", COL_BORDER, false)
	clr_chart_btn.pressed.connect(func() -> void:
		if _telemetry_chart != null:
			_telemetry_chart.clear_samples()
	)
	chart_row.add_child(clr_chart_btn)

	var ref_card := _make_section_card(page, "Reference Ghost Comparison & Split-Delta")
	var ref_row := HFlowContainer.new()
	ref_row.add_theme_constant_override("h_separation", 6)
	ref_row.add_theme_constant_override("v_separation", 4)
	ref_card.add_child(ref_row)
	_btn_pin_ref_ghost = _make_chip_button("Pin Ref Ghost", "PinRefGhostBtn", COL_AMBER, false)
	_btn_pin_ref_ghost.tooltip_text = "Pin the current completed, live, or imported replay trajectory as a gold 3D Reference Ghost"
	_btn_pin_ref_ghost.pressed.connect(func() -> void:
		if _main != null and _main.has_method("pin_reference_ghost"):
			var res: Variant = _main.call("pin_reference_ghost", "")
			if res is Dictionary and not bool((res as Dictionary).get("ok", false)):
				show_toast("Pin failed: %s" % str((res as Dictionary).get("error", "no run recorded yet")), true)
	)
	ref_row.add_child(_btn_pin_ref_ghost)
	_btn_toggle_ref_ghost = _make_chip_button("Overlay: OFF", "ToggleRefGhostBtn", COL_BORDER, false)
	_btn_toggle_ref_ghost.disabled = true
	_btn_toggle_ref_ghost.tooltip_text = "Toggle 3D gold reference ghost trajectory & synced ghost ring (OFF by default at boot)"
	_btn_toggle_ref_ghost.pressed.connect(func() -> void:
		var cur_vis := bool(_last_diag.get("reference_ghost_visible", false))
		_call_main("set_reference_ghost_visible", [not cur_vis])
	)
	ref_row.add_child(_btn_toggle_ref_ghost)
	_btn_clear_ref_ghost = _make_chip_button("Clear Ref", "ClearRefGhostBtn", COL_BORDER, false)
	_btn_clear_ref_ghost.disabled = true
	_btn_clear_ref_ghost.pressed.connect(func() -> void: _call_main("clear_reference_ghost", []))
	ref_row.add_child(_btn_clear_ref_ghost)
	_lbl_ref_ghost_delta = _make_rich_label("RefGhostDeltaLabel", 78.0)
	_lbl_ref_ghost_delta.text = "No reference ghost pinned (OFF at boot). Complete, run, or import a replay and click Pin Ref Ghost to overlay & track split-deltas."
	ref_card.add_child(_lbl_ref_ghost_delta)

	var hist_card := _make_section_card(page, "Session Run Ledger (A/B Compare)")
	_lbl_run_history = _make_rich_label("RunHistoryLabel", 84.0)
	hist_card.add_child(_lbl_run_history)
	var hist_row := HFlowContainer.new()
	hist_row.add_theme_constant_override("h_separation", 6)
	hist_row.add_theme_constant_override("v_separation", 4)
	hist_card.add_child(hist_row)
	var exp_csv_btn := _make_chip_button("Export CSV", "ExportLedgerCsvBtn", COL_CYAN, false)
	exp_csv_btn.tooltip_text = "Download Session Run Ledger as RFC 4180 CSV for spreadsheets or pandas"
	exp_csv_btn.pressed.connect(_on_export_ledger_csv_pressed)
	hist_row.add_child(exp_csv_btn)
	var copy_md_btn := _make_chip_button("Copy Markdown", "CopyLedgerMdBtn", COL_EMERALD, false)
	copy_md_btn.tooltip_text = "Copy Session Run Ledger as a GitHub-ready Markdown table"
	copy_md_btn.pressed.connect(_on_copy_ledger_md_pressed)
	hist_row.add_child(copy_md_btn)
	var clr_hist_btn := _make_chip_button("Clear Ledger", "ClearLedgerBtn", COL_BORDER, false)
	clr_hist_btn.pressed.connect(func() -> void: _call_main("clear_run_history", []))
	hist_row.add_child(clr_hist_btn)

	# Wave 48: Non-Blocking Browser Batch Sweep Lab (20 Hz Fast-Kinematics Surrogate)
	var batch_card := _make_section_card(page, "Browser Batch Sweep Lab (20 Hz)")
	var batch_presets := HFlowContainer.new()
	batch_presets.add_theme_constant_override("h_separation", 6)
	batch_presets.add_theme_constant_override("v_separation", 4)
	batch_card.add_child(batch_presets)
	var b5_btn := _make_chip_button("5-Seed Quick", "BatchSweep5Btn", COL_CYAN, false)
	b5_btn.tooltip_text = "Run non-blocking 5-seed (100-104) fast-kinematics sweep on current robot & controller"
	b5_btn.pressed.connect(func() -> void:
		_call_main("start_batch_sweep", [[100, 101, 102, 103, 104], "", "5-Seed Quick"])
		show_toast("Started 5-seed browser fast-kinematics sweep (100-104).", false)
	)
	batch_presets.add_child(b5_btn)
	var b20_btn := _make_chip_button("20-Seed Eval", "BatchSweep20Btn", COL_EMERALD, false)
	b20_btn.tooltip_text = "Run full 20-seed held-out eval (100-119) fast-kinematics sweep without blocking 3D view"
	b20_btn.pressed.connect(func() -> void:
		var seeds20: Array[int] = []
		for si in range(100, 120):
			seeds20.append(si)
		_call_main("start_batch_sweep", [seeds20, "", "20-Seed Eval"])
		show_toast("Started 20-seed browser eval sweep (100-119).", false)
	)
	batch_presets.add_child(b20_btn)
	var bnoise_btn := _make_chip_button("Harsh Noise (5)", "BatchSweepHarshBtn", COL_AMBER, false)
	bnoise_btn.tooltip_text = "Run 5-seed (100-104) sweep under harsh_floor hardware uncertainty profile"
	bnoise_btn.pressed.connect(func() -> void:
		_call_main("start_batch_sweep", [[100, 101, 102, 103, 104], "harsh_floor", "Harsh Noise (5)"])
		show_toast("Started 5-seed harsh_floor stress sweep (100-104).", false)
	)
	batch_presets.add_child(bnoise_btn)
	_batch_cancel_btn = _make_chip_button("Cancel", "BatchSweepCancelBtn", COL_RED, false)
	_batch_cancel_btn.visible = false
	_batch_cancel_btn.pressed.connect(func() -> void:
		_call_main("cancel_batch_sweep", [])
		show_toast("Cancelled browser batch sweep.", false)
	)
	batch_presets.add_child(_batch_cancel_btn)

	_batch_progress = ProgressBar.new()
	_batch_progress.name = "BatchSweepProgress"
	_batch_progress.min_value = 0.0
	_batch_progress.max_value = 100.0
	_batch_progress.value = 0.0
	_batch_progress.show_percentage = false
	_batch_progress.custom_minimum_size = Vector2(0.0, 8.0)
	_batch_progress.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	batch_card.add_child(_batch_progress)

	_batch_status_lbl = _make_label("Idle — pick a preset to sweep current robot & controller across eval seeds.", COL_MUTED, 11)
	_batch_status_lbl.name = "BatchSweepStatusLabel"
	_batch_status_lbl.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	_batch_status_lbl.custom_minimum_size = Vector2(40.0, 0.0)
	_batch_status_lbl.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	batch_card.add_child(_batch_status_lbl)

	_batch_summary_lbl = _make_rich_label("BatchSweepSummaryLabel", 68.0)
	_batch_summary_lbl.text = "No sweep results yet. Fast 20 Hz browser surrogate (use benchmark_suite.py for 120 Hz 3D Jolt)."
	batch_card.add_child(_batch_summary_lbl)

	var batch_exp_row := HFlowContainer.new()
	batch_exp_row.add_theme_constant_override("h_separation", 6)
	batch_exp_row.add_theme_constant_override("v_separation", 4)
	batch_card.add_child(batch_exp_row)
	var b_csv_btn := _make_chip_button("Export Sweep CSV", "ExportBatchCsvBtn", COL_CYAN, false)
	b_csv_btn.pressed.connect(_on_export_batch_csv_pressed)
	batch_exp_row.add_child(b_csv_btn)
	var b_md_btn := _make_chip_button("Copy Sweep MD", "CopyBatchMdBtn", COL_EMERALD, false)
	b_md_btn.pressed.connect(_on_copy_batch_md_pressed)
	batch_exp_row.add_child(b_md_btn)
	var duel_md_btn := _make_chip_button("Copy Duel MD", "CopyDuelMdBtn", COL_EMERALD, false)
	duel_md_btn.tooltip_text = "Copy paired-CRN A/B duel table as GitHub Markdown"
	duel_md_btn.pressed.connect(_on_copy_duel_md_pressed)
	batch_exp_row.add_child(duel_md_btn)

	# Wave 59: Paired-CRN A/B Controller Duel inside Browser Batch Sweep Lab
	var duel_row := HBoxContainer.new()
	duel_row.add_theme_constant_override("separation", 6)
	batch_card.add_child(duel_row)
	duel_row.add_child(_make_label("Duel vs:", COL_MUTED, 11))
	_batch_duel_opt = OptionButton.new()
	_batch_duel_opt.name = "BatchDuelTargetOption"
	_batch_duel_opt.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	_batch_duel_opt.focus_mode = Control.FOCUS_NONE
	_batch_duel_opt.add_theme_font_size_override("font_size", 11)
	for did in _batch_duel_ids:
		_batch_duel_opt.add_item(did)
	_batch_duel_opt.select(0)
	duel_row.add_child(_batch_duel_opt)
	var duel_btn := _make_chip_button("Duel A vs B (5)", "BatchDuel5Btn", COL_CYAN, false)
	duel_btn.tooltip_text = "Run paired Common Random Numbers (CRN) A/B duel over seeds 100-104 (active controller vs selected opponent)"
	duel_btn.pressed.connect(func() -> void:
		var idx := _batch_duel_opt.selected if _batch_duel_opt != null else 0
		var ctrl_b := _batch_duel_ids[clampi(idx, 0, _batch_duel_ids.size() - 1)]
		_call_main("start_batch_duel", ["", ctrl_b, [100, 101, 102, 103, 104], "", ""])
		show_toast("Started 5-seed paired-CRN A/B duel vs %s." % ctrl_b, false)
	)
	duel_row.add_child(duel_btn)


func _build_parts_tab(parent: Control) -> void:
	var page := _make_drawer_page(parent, "parts")

	# Gate Badges
	var gate_row := HBoxContainer.new()
	gate_row.add_theme_constant_override("separation", 8)
	page.add_child(gate_row)

	_badge_sizing_box = PanelContainer.new()
	_badge_sizing_box.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	_badge_sizing_box.add_theme_stylebox_override("panel", _make_panel_style(COL_BG_CARD, COL_EMERALD, 6, 2, 8, 6))
	gate_row.add_child(_badge_sizing_box)
	_lbl_sizing_box = _make_label("10 in Box: PASS", COL_EMERALD, 12)
	_lbl_sizing_box.name = "PartsSizingBoxBadgeLabel"
	_lbl_sizing_box.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	_badge_sizing_box.add_child(_lbl_sizing_box)

	_badge_motor_gap = PanelContainer.new()
	_badge_motor_gap.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	_badge_motor_gap.add_theme_stylebox_override("panel", _make_panel_style(COL_BG_CARD, COL_RED, 6, 2, 8, 6))
	gate_row.add_child(_badge_motor_gap)
	_lbl_motor_gap = _make_label("8 mm Motor Gap: FAIL", COL_RED, 12)
	_lbl_motor_gap.name = "PartsMotorGapBadgeLabel"
	_lbl_motor_gap.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	_badge_motor_gap.add_child(_lbl_motor_gap)

	_btn_auto_fix_motor_gap = _make_chip_button(
		"Auto-Fix Motor Gap: Widen Track -> 202 mm (PASS)",
		"AutoFixMotorGapBtn",
		COL_EMERALD,
		true
	)
	_btn_auto_fix_motor_gap.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	_btn_auto_fix_motor_gap.pressed.connect(func() -> void:
		_last_synced_robot_sig = ""
		_call_main("apply_robot_patch", [{"track_mm": 202.0}])
	)
	page.add_child(_btn_auto_fix_motor_gap)

	var prof_card := _make_section_card(page, "Quick Build Profiles (One-Tap A/B)")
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
				"mechanism_id": "compliant_roller_scoop",
				"sensor_suite_id": "tof_5ray_plus_cam",
			},
		},
	]
	for pdef in quick_profiles:
		var pid := str(pdef["id"])
		var p_patch: Dictionary = pdef["patch"] as Dictionary
		var pbtn := _make_chip_button(str(pdef["label"]), "QuickProfileBtn_%s" % pid, COL_BORDER, false)
		pbtn.pressed.connect(func() -> void:
			_last_synced_robot_sig = ""
			_call_main("apply_robot_patch", [p_patch.duplicate(true)])
		)
		prof_row.add_child(pbtn)
		_quick_profile_buttons[pid] = pbtn

	# Chassis
	var ch_card := _make_section_card(page, "Chassis Base")
	_chassis_opt = _add_labeled_option(ch_card, "Preset", "ChassisOption")
	for cid in RobotConfig.list_chassis_presets():
		_chassis_ids.append(cid)
		_chassis_opt.add_item(cid)
	_chassis_opt.item_selected.connect(func(idx: int) -> void:
		if _syncing_ui or idx < 0 or idx >= _chassis_ids.size():
			return
		var cid := _chassis_ids[idx]
		if cid != "custom":
			_last_synced_robot_sig = ""
			_call_main("apply_robot_patch", [{"chassis_id": cid}])
	)
	var ch_grid := GridContainer.new()
	ch_grid.columns = 2
	ch_grid.add_theme_constant_override("h_separation", 8)
	ch_grid.add_theme_constant_override("v_separation", 4)
	ch_card.add_child(ch_grid)
	_chassis_w_spin = _add_grid_spin(ch_grid, "Width (in)", 4.0, 16.0, 0.25, 10.0, "ChassisWidthSpin")
	_chassis_l_spin = _add_grid_spin(ch_grid, "Length (in)", 4.0, 16.0, 0.25, 10.0, "ChassisLengthSpin")
	_chassis_mass_spin = _add_grid_spin(ch_grid, "Chassis Mass (kg)", 0.1, 3.0, 0.02, 0.32, "ChassisMassSpin")
	var apply_ch := _make_chip_button("Apply Custom Chassis", "ApplyChassisBtn", COL_CYAN, false)
	apply_ch.pressed.connect(func() -> void:
		for sb in [_chassis_w_spin, _chassis_l_spin, _chassis_mass_spin]:
			sb.apply()
		_last_synced_robot_sig = ""
		_call_main("apply_robot_patch", [{
			"chassis_id": "custom",
			"chassis_width_in": _chassis_w_spin.value,
			"chassis_length_in": _chassis_l_spin.value,
			"chassis_mass_kg": _chassis_mass_spin.value,
		}])
	)
	ch_card.add_child(apply_ch)

	# Motor
	var m_card := _make_section_card(page, "Drive Gearmotors (x2)")
	_motor_opt = _add_labeled_option(m_card, "Motor Preset", "MotorOption")
	for mid in RobotConfig.list_motor_presets():
		_motor_ids.append(mid)
		_motor_opt.add_item(mid)
	_motor_opt.item_selected.connect(func(idx: int) -> void:
		if _syncing_ui or idx < 0 or idx >= _motor_ids.size():
			return
		var mid := _motor_ids[idx]
		if mid != "custom":
			_last_synced_robot_sig = ""
			_call_main("apply_robot_patch", [{"motor_id": mid}])
	)
	_lbl_motor_spec = _make_label("Pololu #4754: 12V | 150 RPM | 27 kg*cm | 37Dx70L mm", COL_MUTED, 11)
	_lbl_motor_spec.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	_lbl_motor_spec.custom_minimum_size = Vector2(40.0, 0.0)
	_lbl_motor_spec.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	m_card.add_child(_lbl_motor_spec)

	# Wheels & Track
	var wh_card := _make_section_card(page, "Wheels, Track & Surface Traction")
	_wheel_opt = _add_labeled_option(wh_card, "Wheel Preset", "WheelOption")
	for wid in RobotConfig.list_wheel_presets():
		_wheel_ids.append(wid)
		_wheel_opt.add_item(wid)
	_wheel_opt.item_selected.connect(func(idx: int) -> void:
		if _syncing_ui or idx < 0 or idx >= _wheel_ids.size():
			return
		var wid := _wheel_ids[idx]
		if wid != "custom":
			_last_synced_robot_sig = ""
			_call_main("apply_robot_patch", [{"wheel_id": wid}])
	)
	var wh_grid := GridContainer.new()
	wh_grid.columns = 2
	wh_grid.add_theme_constant_override("h_separation", 8)
	wh_grid.add_theme_constant_override("v_separation", 4)
	wh_card.add_child(wh_grid)
	_wheel_d_spin = _add_grid_spin(wh_grid, "Wheel Dia (mm)", 30.0, 140.0, 2.0, 80.0, "WheelDiaSpin")
	_track_spin = _add_grid_spin(wh_grid, "Track Width (mm)", 120.0, 260.0, 2.0, 190.0, "TrackMmSpin")
	_mu_spin = _add_grid_spin(wh_grid, "Tire Friction mu", 0.10, 1.20, 0.02, 0.35, "SurfaceMuSpin")
	var apply_wh := _make_chip_button("Apply Wheel / Track / mu", "ApplyWheelsBtn", COL_CYAN, false)
	apply_wh.pressed.connect(func() -> void:
		for sb in [_wheel_d_spin, _track_spin, _mu_spin]:
			sb.apply()
		_last_synced_robot_sig = ""
		_call_main("apply_robot_patch", [{
			"wheel_diameter_mm": _wheel_d_spin.value,
			"track_mm": _track_spin.value,
			"surface_mu": _mu_spin.value,
		}])
	)
	wh_card.add_child(apply_wh)

	# Mechanism & Sensor Suite
	var ms_card := _make_section_card(page, "Pickup Mechanism & Sensor Suite")
	_mech_opt = _add_labeled_option(ms_card, "Mechanism", "MechanismOption")
	for pk in RobotConfig.list_mechanism_presets():
		_mech_ids.append(pk)
		_mech_opt.add_item(pk)
	_mech_opt.item_selected.connect(func(idx: int) -> void:
		if _syncing_ui or idx < 0 or idx >= _mech_ids.size():
			return
		_call_main("apply_robot_patch", [{"mechanism_id": _mech_ids[idx]}])
	)

	_sensor_opt = _add_labeled_option(ms_card, "Sensor Suite", "SensorSuiteOption")
	for sk in RobotConfig.list_sensor_presets():
		_sensor_ids.append(sk)
		_sensor_opt.add_item(sk)
	_sensor_opt.item_selected.connect(func(idx: int) -> void:
		if _syncing_ui or idx < 0 or idx >= _sensor_ids.size():
			return
		_call_main("apply_robot_patch", [{"sensor_suite_id": _sensor_ids[idx]}])
	)

	var env_card := _make_section_card(page, "Mass & Performance Envelope")
	_lbl_parts_envelope = _make_rich_label("PartsEnvelopeLabel", 86.0)
	env_card.add_child(_lbl_parts_envelope)

	var exp_btn := _make_chip_button("Export robot-config/1 JSON", "ExportRobotConfigBtn", COL_EMERALD, true)
	exp_btn.pressed.connect(_on_export_robot_config_pressed)
	env_card.add_child(exp_btn)

	# Wave 65: Collapsible Interactive Workbench Calibration Editor (E02/E03 caliper & bench overrides)
	var cal_card := _make_section_card(page, "Workbench Calibration Overrides (E02/E03)")
	_btn_bench_cal_toggle = _make_chip_button("Show Bench Fit Editor", "BenchCalToggleBtn", COL_AMBER, false)
	_btn_bench_cal_toggle.tooltip_text = "Expand interactive E02/E03 caliper & floor trial overrides (wheel OD, track, RPM, bus V, mu, chassis mass)"
	_btn_bench_cal_toggle.pressed.connect(func() -> void:
		if _bench_cal_panel != null:
			_bench_cal_panel.visible = not _bench_cal_panel.visible
			_btn_bench_cal_toggle.text = "Hide Bench Fit Editor" if _bench_cal_panel.visible else "Show Bench Fit Editor"
			_style_chip_button(_btn_bench_cal_toggle, COL_AMBER, _bench_cal_panel.visible)
	)
	cal_card.add_child(_btn_bench_cal_toggle)

	_bench_cal_panel = VBoxContainer.new()
	_bench_cal_panel.name = "BenchCalPanel"
	_bench_cal_panel.visible = false
	_bench_cal_panel.add_theme_constant_override("separation", 6)
	cal_card.add_child(_bench_cal_panel)

	var cal_note := _make_label(
		"UNMEASURED / USER BENCH OVERRIDE — enter caliper & E02/E03 trial numbers; never overwrites repo files.",
		COL_MUTED,
		10
	)
	cal_note.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	cal_note.custom_minimum_size = Vector2(40.0, 0.0)
	cal_note.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	_bench_cal_panel.add_child(cal_note)

	var cal_grid := GridContainer.new()
	cal_grid.columns = 2
	cal_grid.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	cal_grid.add_theme_constant_override("h_separation", 6)
	cal_grid.add_theme_constant_override("v_separation", 4)
	_bench_cal_panel.add_child(cal_grid)

	_spin_bench_wheel_dia = _add_grid_spin(cal_grid, "Wheel OD (mm)", 30.0, 120.0, 0.2, 80.0, "BenchWheelDiaSpin")
	_spin_bench_track = _add_grid_spin(cal_grid, "Track (mm)", 120.0, 240.0, 0.5, 190.0, "BenchTrackSpin")
	_spin_bench_motor_rpm = _add_grid_spin(cal_grid, "Motor RPM", 30.0, 600.0, 1.0, 150.0, "BenchMotorRpmSpin")
	_spin_bench_bus_v = _add_grid_spin(cal_grid, "Bus Volts (V)", 6.0, 18.0, 0.1, 12.0, "BenchBusVoltSpin")
	_spin_bench_mu = _add_grid_spin(cal_grid, "Surface mu", 0.10, 1.20, 0.02, 0.35, "BenchMuSpin")
	_spin_bench_mass = _add_grid_spin(cal_grid, "Chassis (kg)", 0.20, 3.00, 0.02, 0.45, "BenchMassSpin")
	for bsp in [_spin_bench_wheel_dia, _spin_bench_track, _spin_bench_motor_rpm, _spin_bench_bus_v, _spin_bench_mu, _spin_bench_mass]:
		(bsp as SpinBox).value_changed.connect(func(_v: float) -> void:
			if not _syncing_ui:
				_bench_cal_dirty = true
		)

	var cal_btn_row := HFlowContainer.new()
	cal_btn_row.add_theme_constant_override("h_separation", 6)
	cal_btn_row.add_theme_constant_override("v_separation", 4)
	_bench_cal_panel.add_child(cal_btn_row)

	var apply_cal_btn := _make_chip_button("Apply Bench Fit", "ApplyBenchFitBtn", COL_EMERALD, true)
	apply_cal_btn.pressed.connect(_on_apply_bench_fit_pressed)
	cal_btn_row.add_child(apply_cal_btn)

	var exp_cal_btn := _make_chip_button("Export caliper-bench/1", "ExportBenchJsonBtn", COL_CYAN, false)
	exp_cal_btn.pressed.connect(_on_export_caliper_bench_pressed)
	cal_btn_row.add_child(exp_cal_btn)

	var rst_cal_btn := _make_chip_button("Reset Nominal", "ResetBenchNominalBtn", COL_AMBER, false)
	rst_cal_btn.pressed.connect(_on_reset_bench_nominal_pressed)
	cal_btn_row.add_child(rst_cal_btn)


func _build_assembly_tab(parent: Control) -> void:
	var page := _make_drawer_page(parent, "assembly")

	var anim_card := _make_section_card(page, "Exploded Assembly View")
	var sl_row := HBoxContainer.new()
	sl_row.add_theme_constant_override("separation", 8)
	anim_card.add_child(sl_row)
	sl_row.add_child(_make_label("Exploded:", COL_MUTED, 12))
	_exploded_slider = HSlider.new()
	_exploded_slider.name = "ExplodedSlider"
	_exploded_slider.min_value = 0.0
	_exploded_slider.max_value = 1.0
	_exploded_slider.step = 0.01
	_exploded_slider.value = 0.0
	_exploded_slider.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	_exploded_slider.focus_mode = Control.FOCUS_NONE
	_exploded_slider.value_changed.connect(func(v: float) -> void:
		if not _syncing_ui:
			_exploded_anim_playing = false
			_call_main("set_exploded_factor", [v])
	)
	sl_row.add_child(_exploded_slider)
	_lbl_exploded_val = _make_label("0%", COL_CYAN, 12)
	_lbl_exploded_val.custom_minimum_size = Vector2(40.0, 0.0)
	sl_row.add_child(_lbl_exploded_val)

	var btn_row := HFlowContainer.new()
	btn_row.add_theme_constant_override("h_separation", 6)
	btn_row.add_theme_constant_override("v_separation", 4)
	anim_card.add_child(btn_row)

	_btn_exploded_play = _make_chip_button("Play Assembly", "ExplodedPlayBtn", COL_CYAN, false)
	_btn_exploded_play.pressed.connect(func() -> void:
		var cur := float(_last_diag.get("exploded_factor", 0.0))
		if _exploded_anim_playing:
			_exploded_anim_playing = false
		else:
			_exploded_anim_dir = -1.0 if cur >= 0.5 else 1.0
			_exploded_anim_playing = true
	)
	btn_row.add_child(_btn_exploded_play)

	var rst_asm := _make_chip_button("Snap Assembled (0%)", "ExplodedSnap0Btn", COL_BORDER, false)
	rst_asm.pressed.connect(func() -> void:
		_exploded_anim_playing = false
		_call_main("set_exploded_factor", [0.0])
	)
	btn_row.add_child(rst_asm)

	var exp_asm := _make_chip_button("Full Explode (100%)", "ExplodedSnap1Btn", COL_BORDER, false)
	exp_asm.pressed.connect(func() -> void:
		_exploded_anim_playing = false
		_call_main("set_exploded_factor", [1.0])
	)
	btn_row.add_child(exp_asm)

	_chk_assembly_sizing_box = CheckBox.new()
	_chk_assembly_sizing_box.name = "AssemblySizingBoxChk"
	_chk_assembly_sizing_box.text = "Show 10.0 in (0.254 m) Sizing Box Cage"
	_chk_assembly_sizing_box.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	_chk_assembly_sizing_box.custom_minimum_size = Vector2(40.0, 0.0)
	_chk_assembly_sizing_box.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	_chk_assembly_sizing_box.focus_mode = Control.FOCUS_NONE
	_chk_assembly_sizing_box.toggled.connect(func(on: bool) -> void:
		if not _syncing_ui:
			_call_main("set_sizing_box_visible", [on])
	)
	anim_card.add_child(_chk_assembly_sizing_box)

	var bp_card := _make_section_card(page, "Live 2D Parametric CAD Deck Blueprint")
	var bp_bar := HFlowContainer.new()
	bp_bar.name = "DeckBlueprintToolbar"
	bp_bar.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	bp_bar.add_theme_constant_override("h_separation", 4)
	bp_bar.add_theme_constant_override("v_separation", 4)
	bp_card.add_child(bp_bar)

	_btn_bp_measure = _make_chip_button("Measure (mm)", "BlueprintMeasureBtn", COL_AMBER, false)
	_btn_bp_measure.tooltip_text = "Click two holes or points on the 2D blueprint to measure center distance and edge-to-edge ligament in mm"
	_btn_bp_measure.pressed.connect(func() -> void:
		if _deck_blueprint_panel != null:
			var cur := bool(_deck_blueprint_panel.get_blueprint_summary().get("measure_mode", false))
			_deck_blueprint_panel.set_blueprint_options({"measure_mode": not cur})
			_sync_blueprint_toolbar_state()
	)
	bp_bar.add_child(_btn_bp_measure)

	_btn_bp_wheel_sweep = _make_chip_button("Wheel Sweep", "BlueprintWheelSweepBtn", COL_CYAN, true)
	_btn_bp_wheel_sweep.tooltip_text = "Toggle drive wheel footprint & clearance slot sweep envelope overlay"
	_btn_bp_wheel_sweep.pressed.connect(func() -> void:
		if _deck_blueprint_panel != null:
			var cur := bool(_deck_blueprint_panel.get_blueprint_summary().get("show_wheel_sweep", true))
			_deck_blueprint_panel.set_blueprint_options({"show_wheel_sweep": not cur})
			_sync_blueprint_toolbar_state()
	)
	bp_bar.add_child(_btn_bp_wheel_sweep)

	_btn_bp_motor_bodies = _make_chip_button("Motor Bodies", "BlueprintMotorBodiesBtn", COL_CYAN, false)
	_btn_bp_motor_bodies.tooltip_text = "Toggle physical gearmotor body envelopes & inboard motor-gap caliper"
	_btn_bp_motor_bodies.pressed.connect(func() -> void:
		if _deck_blueprint_panel != null:
			var cur := bool(_deck_blueprint_panel.get_blueprint_summary().get("show_motor_bodies", false))
			_deck_blueprint_panel.set_blueprint_options({"show_motor_bodies": not cur})
			_sync_blueprint_toolbar_state()
	)
	bp_bar.add_child(_btn_bp_motor_bodies)

	_btn_bp_sizing_box = _make_chip_button("254mm Box", "BlueprintSizingBoxBtn", COL_EMERALD, false)
	_btn_bp_sizing_box.tooltip_text = "Toggle 254.0 mm (10.0 in) competition sizing-box boundary overlay"
	_btn_bp_sizing_box.pressed.connect(func() -> void:
		if _deck_blueprint_panel != null:
			var cur := bool(_deck_blueprint_panel.get_blueprint_summary().get("show_sizing_box", false))
			_deck_blueprint_panel.set_blueprint_options({"show_sizing_box": not cur})
			_sync_blueprint_toolbar_state()
	)
	bp_bar.add_child(_btn_bp_sizing_box)

	_btn_bp_clear_meas = _make_chip_button("Clear Meas", "BlueprintClearMeasBtn", COL_BORDER, false)
	_btn_bp_clear_meas.disabled = true
	_btn_bp_clear_meas.pressed.connect(func() -> void:
		if _deck_blueprint_panel != null:
			_deck_blueprint_panel.clear_measurement()
			_sync_blueprint_toolbar_state()
	)
	bp_bar.add_child(_btn_bp_clear_meas)

	_deck_blueprint_panel = DeckBlueprintPanel.new()
	_deck_blueprint_panel.blueprint_state_changed.connect(_sync_blueprint_toolbar_state)
	bp_card.add_child(_deck_blueprint_panel)

	_lbl_bp_tolerance = _make_label("Tolerances: — (SYNTHETIC / UNMEASURED CAD TEMPLATE)", COL_MUTED, 10)
	_lbl_bp_tolerance.name = "BlueprintToleranceLabel"
	_lbl_bp_tolerance.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	_lbl_bp_tolerance.custom_minimum_size = Vector2(40.0, 0.0)
	_lbl_bp_tolerance.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	bp_card.add_child(_lbl_bp_tolerance)

	var bom_card := _make_section_card(page, "Open-Source Parametric BOM & Part Dimensions (Zero Vendor CAD)")
	_lbl_bom_table = _make_rich_label("BomTableLabel", 230.0)
	bom_card.add_child(_lbl_bom_table)

	var chk_card := _make_section_card(page, "Pre-Build Caliper & Bench Polishing Checklist")
	_caliper_checks.clear()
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
		_caliper_checks.append(cb)

	var asm_exp_row := HFlowContainer.new()
	asm_exp_row.add_theme_constant_override("h_separation", 6)
	asm_exp_row.add_theme_constant_override("v_separation", 4)
	chk_card.add_child(asm_exp_row)

	var exp_zip_btn := _make_chip_button("Download Fab Pack (.zip · 9 files)", "ExportFabPackZipBtn", COL_EMERALD, true)
	exp_zip_btn.tooltip_text = "Download complete 9-file browser-generated DIY fabrication ZIP (3 watertight STLs, 1:1 Drill SVG, Pico 2 Wiring SVG, R12 DXF, Fit Report JSON, config_sim_export.py, Bench Checklist — synthetic/unmeasured)"
	exp_zip_btn.pressed.connect(_on_export_fab_pack_zip_pressed)
	asm_exp_row.add_child(exp_zip_btn)

	var exp_md_btn := _make_chip_button("Export Build Sheet (.md)", "ExportBuildSheetBtn", COL_CYAN, false)
	exp_md_btn.pressed.connect(_on_export_build_sheet_pressed)
	asm_exp_row.add_child(exp_md_btn)

	var exp_pico_btn := _make_chip_button("Export Pico 2 config (.py)", "ExportPico2ConfigBtn", COL_EMERALD, false)
	exp_pico_btn.tooltip_text = "Export simulation-derived Pico 2 config_sim_export.py mapped 1:1 to firmware/pico2/config.py (unvalidated starting values)"
	exp_pico_btn.pressed.connect(_on_export_pico2_config_pressed)
	asm_exp_row.add_child(exp_pico_btn)

	var exp_fw_json_btn := _make_chip_button("Export Firmware JSON", "ExportFirmwareParamsBtn", COL_CYAN, false)
	exp_fw_json_btn.tooltip_text = "Export arena-sim/firmware-params/1 JSON matching firmware/pico2/config.py constants"
	exp_fw_json_btn.pressed.connect(_on_export_firmware_params_pressed)
	asm_exp_row.add_child(exp_fw_json_btn)

	var exp_svg_btn := _make_chip_button("Export Deck Drill SVG (1:1)", "ExportDeckDrillSvgBtn", COL_EMERALD, false)
	exp_svg_btn.tooltip_text = "Download true-scale 1:1 mm SVG deck drill template with 100.0 mm calibration check bar (synthetic/unmeasured — verify with calipers; use export_compact_deck.py for watertight STL/DXF)"
	exp_svg_btn.pressed.connect(_on_export_deck_drill_svg_pressed)
	asm_exp_row.add_child(exp_svg_btn)

	var exp_wire_btn := _make_chip_button("Export Pico 2 Wiring SVG", "ExportPico2WiringSvgBtn", COL_CYAN, false)
	exp_wire_btn.tooltip_text = "Download provisional Raspberry Pi Pico 2 (RP2350) wiring & GPIO pinout SVG matching firmware/pico2/config.py (5V to 3.3V encoder level-shifting required)"
	exp_wire_btn.pressed.connect(_on_export_pico2_wiring_svg_pressed)
	asm_exp_row.add_child(exp_wire_btn)

	var exp_stl_btn := _make_chip_button("Export Deck STL (3D)", "ExportDeckStlBtn", COL_EMERALD, false)
	exp_stl_btn.tooltip_text = "Download watertight closed 2-manifold binary STL of the active parametric deck directly from the browser (synthetic/unmeasured — verify with calipers before printing)"
	exp_stl_btn.pressed.connect(_on_export_deck_stl_pressed)
	asm_exp_row.add_child(exp_stl_btn)

	var exp_riser_stl_btn := _make_chip_button("Export Caster Riser (.stl)", "ExportCasterRiserStlBtn", COL_EMERALD, false)
	exp_riser_stl_btn.tooltip_text = "Download watertight shaft-down rear ball-caster riser binary STL (exact caster_riser_mm spacer — synthetic/unmeasured)"
	exp_riser_stl_btn.pressed.connect(_on_export_caster_riser_stl_pressed)
	asm_exp_row.add_child(exp_riser_stl_btn)

	var exp_scoop_stl_btn := _make_chip_button("Export Scoop Bracket (.stl)", "ExportScoopBracketStlBtn", COL_EMERALD, false)
	exp_scoop_stl_btn.tooltip_text = "Download watertight 5.0 mm front recessed-intake scoop mount bracket binary STL (synthetic/unmeasured)"
	exp_scoop_stl_btn.pressed.connect(_on_export_scoop_bracket_stl_pressed)
	asm_exp_row.add_child(exp_scoop_stl_btn)

	var exp_dxf_btn := _make_chip_button("Export Deck DXF (R12)", "ExportDeckDxfBtn", COL_CYAN, false)
	exp_dxf_btn.tooltip_text = "Download ASCII R12 2D DXF contour (OUTLINE + HOLES layers, mm) for laser cutting or CNC routing (synthetic/unmeasured)"
	exp_dxf_btn.pressed.connect(_on_export_deck_dxf_pressed)
	asm_exp_row.add_child(exp_dxf_btn)

	var imp_cal_open_btn := _make_chip_button("Import Caliper / Bench JSON", "OpenBenchImportBtn", COL_AMBER, false)
	imp_cal_open_btn.tooltip_text = "Open Save & RL tab with a caliper-bench/1 template (also accepts tools/bench/fit_motor.py motor-calibration/v1)"
	imp_cal_open_btn.pressed.connect(func() -> void:
		if _json_text_edit != null and _json_text_edit.text.strip_edges().is_empty():
			_json_text_edit.text = HardwareBridge.sample_caliper_bench_json()
		_request_drawer("save_rl")
		show_toast("Paste caliper-bench/1 or fit_motor.py JSON and click Import Bench JSON.", false)
	)
	asm_exp_row.add_child(imp_cal_open_btn)


func _build_build_tab(parent: Control) -> void:
	var page := _make_drawer_page(parent, "build")

	var mode_card := _make_section_card(page, "Arena Editor (Build Mode · Key B)")
	_chk_build_active = CheckButton.new()
	_chk_build_active.name = "BuildModeToggle"
	_chk_build_active.text = "Build Mode Active (Click / Drag 3D Arena)"
	_chk_build_active.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	_chk_build_active.custom_minimum_size = Vector2(40.0, 0.0)
	_chk_build_active.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	_chk_build_active.focus_mode = Control.FOCUS_NONE
	_chk_build_active.toggled.connect(func(on: bool) -> void:
		if not _syncing_ui:
			_call_main("set_build_mode", [on])
	)
	mode_card.add_child(_chk_build_active)

	var pal := HFlowContainer.new()
	pal.add_theme_constant_override("h_separation", 4)
	pal.add_theme_constant_override("v_separation", 4)
	mode_card.add_child(pal)
	for bdef in BUILD_PALETTE:
		var kind := str(bdef["kind"])
		var bbtn := _make_chip_button(str(bdef["label"]), "BuildKindBtn_%s" % kind, COL_BORDER, false)
		bbtn.pressed.connect(func() -> void: _call_main("set_build_kind", [kind]))
		pal.add_child(bbtn)
		_build_kind_buttons[kind] = bbtn

	var snap_row := HBoxContainer.new()
	snap_row.add_theme_constant_override("separation", 6)
	mode_card.add_child(snap_row)
	_chk_build_snap = CheckBox.new()
	_chk_build_snap.name = "BuildRotateSnapChk"
	_chk_build_snap.text = "Snap 15°"
	_chk_build_snap.tooltip_text = "Snap obstacle rotation to 15 degree increments"
	_chk_build_snap.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	_chk_build_snap.focus_mode = Control.FOCUS_NONE
	_chk_build_snap.toggled.connect(func(on: bool) -> void:
		if not _syncing_ui and _build_mode != null:
			_build_mode.set_rotation_snap(on, 15.0)
	)
	snap_row.add_child(_chk_build_snap)
	_btn_build_undo = _make_chip_button("Undo", "BuildUndoBtn", COL_CYAN, false)
	_btn_build_undo.tooltip_text = "Undo last Build Mode edit (Ctrl+Z)"
	_btn_build_undo.disabled = true
	_btn_build_undo.pressed.connect(func() -> void: _call_main("undo_build_edit", []))
	snap_row.add_child(_btn_build_undo)
	_btn_build_redo = _make_chip_button("Redo", "BuildRedoBtn", COL_EMERALD, false)
	_btn_build_redo.tooltip_text = "Redo undone Build Mode edit (Ctrl+Y / Ctrl+Shift+Z)"
	_btn_build_redo.disabled = true
	_btn_build_redo.pressed.connect(func() -> void: _call_main("redo_build_edit", []))
	snap_row.add_child(_btn_build_redo)

	var place_row := HBoxContainer.new()
	place_row.add_theme_constant_override("separation", 6)
	mode_card.add_child(place_row)
	place_row.add_child(_make_label("X/Y (in):", COL_MUTED, 11))
	_build_pos_x_spin = _make_spinbox(1.0, 95.0, 0.5, 62.0, "BuildPosXSpin")
	_build_pos_y_spin = _make_spinbox(1.0, 47.0, 0.5, 16.5, "BuildPosYSpin")
	place_row.add_child(_build_pos_x_spin)
	place_row.add_child(_build_pos_y_spin)
	var place_btn := _make_chip_button("Place", "BuildPlaceBtn", COL_EMERALD, false)
	place_btn.pressed.connect(func() -> void:
		_build_pos_x_spin.apply()
		_build_pos_y_spin.apply()
		var kind := _build_mode.get_selected_kind() if _build_mode != null else "plush_guide"
		_call_main("place_build_item", [kind, _build_pos_x_spin.value, _build_pos_y_spin.value, 0.0])
	)
	place_row.add_child(place_btn)

	var sel_card := _make_section_card(page, "Selected Item & Corridor Clearance")
	_lbl_build_selected = _make_rich_label("BuildSelectedLabel", 62.0)
	sel_card.add_child(_lbl_build_selected)

	var edit_row := HFlowContainer.new()
	edit_row.add_theme_constant_override("h_separation", 4)
	edit_row.add_theme_constant_override("v_separation", 4)
	sel_card.add_child(edit_row)
	var rot_l := _make_chip_button("Rot -15°", "BuildRotLeftBtn", COL_BORDER, false)
	rot_l.pressed.connect(func() -> void: _call_main("rotate_selected_build_item", [-15.0]))
	edit_row.add_child(rot_l)
	var rot_r := _make_chip_button("Rot +15°", "BuildRotRightBtn", COL_BORDER, false)
	rot_r.pressed.connect(func() -> void: _call_main("rotate_selected_build_item", [15.0]))
	edit_row.add_child(rot_r)
	var del_btn := _make_chip_button("Delete", "BuildDeleteBtn", COL_RED, false)
	del_btn.pressed.connect(func() -> void: _call_main("delete_selected_build_item", []))
	edit_row.add_child(del_btn)
	var rst_layout_btn := _make_chip_button("Reset Layout", "BuildResetLayoutBtn", COL_AMBER, false)
	rst_layout_btn.tooltip_text = "Restore the active seed's default obstacle layout while staying in Build Mode"
	rst_layout_btn.pressed.connect(func() -> void: _call_main("reset_build_layout", []))
	edit_row.add_child(rst_layout_btn)

	var sz_row := HBoxContainer.new()
	sz_row.add_theme_constant_override("separation", 6)
	sel_card.add_child(sz_row)
	sz_row.add_child(_make_label("L/W (in):", COL_MUTED, 11))
	_build_size_l_spin = _make_spinbox(1.0, 36.0, 0.05, 8.55, "BuildSizeLSpin")
	_build_size_w_spin = _make_spinbox(1.0, 36.0, 0.05, 8.20, "BuildSizeWSpin")
	sz_row.add_child(_build_size_l_spin)
	sz_row.add_child(_build_size_w_spin)
	var resz_btn := _make_chip_button("Resize", "BuildResizeBtn", COL_CYAN, false)
	resz_btn.pressed.connect(func() -> void:
		_build_size_l_spin.apply()
		_build_size_w_spin.apply()
		_last_synced_build_item_sig = ""
		_call_main("resize_selected_build_item", [_build_size_l_spin.value, _build_size_w_spin.value])
	)
	sz_row.add_child(resz_btn)

	var resz_all_btn := _make_chip_button("Apply All", "BuildResizeAllBtn", COL_EMERALD, false)
	resz_all_btn.tooltip_text = "Apply custom caliper L x W (in) to all track plush obstacles at once (undoable via Ctrl+Z)"
	resz_all_btn.pressed.connect(func() -> void:
		_build_size_l_spin.apply()
		_build_size_w_spin.apply()
		_last_synced_build_item_sig = ""
		_call_main("resize_all_obstacles", [_build_size_l_spin.value, _build_size_w_spin.value])
	)
	sz_row.add_child(resz_all_btn)

	_lbl_build_warnings = _make_rich_label("BuildWarningsLabel", 96.0)
	sel_card.add_child(_lbl_build_warnings)


func _build_soft_contact_tab(parent: Control) -> void:
	var page := _make_drawer_page(parent, "soft_contact")
	_soft_contact_slot = VBoxContainer.new()
	_soft_contact_slot.name = "SoftContactBenchSlot"
	_soft_contact_slot.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	_soft_contact_slot.add_theme_constant_override("separation", 6)
	page.add_child(_soft_contact_slot)

	var cfg_card := _make_section_card(_soft_contact_slot, "MuJoCo 4.1.0 Soft-Contact Focus Benches")
	cfg_card.add_theme_constant_override("separation", 4)
	_soft_bench_opt = _add_labeled_option(cfg_card, "Focus Bench", "SoftBenchSelectOption")
	for bdef in SOFT_BENCH_DEFS:
		_soft_bench_opt.add_item(str(bdef["label"]))
	_soft_bench_opt.item_selected.connect(_on_soft_bench_selected)

	_soft_backend_opt = _add_labeled_option(cfg_card, "Solver Backend", "SoftBenchBackendOption")
	for bkdef in SOFT_BACKEND_DEFS:
		_soft_backend_opt.add_item(str(bkdef["label"]))
	_soft_backend_opt.item_selected.connect(_on_soft_backend_selected)

	var url_row := HBoxContainer.new()
	url_row.add_theme_constant_override("separation", 6)
	cfg_card.add_child(url_row)
	var url_lbl := _make_label("Sidecar:", COL_MUTED, 12)
	url_lbl.custom_minimum_size = Vector2(62.0, 0.0)
	url_row.add_child(url_lbl)
	_soft_sidecar_edit = LineEdit.new()
	_soft_sidecar_edit.name = "SoftBenchSidecarEdit"
	_soft_sidecar_edit.text = SoftContactSolverAdapter.DEFAULT_SIDECAR_URL
	_soft_sidecar_edit.placeholder_text = "http://127.0.0.1:8765"
	_soft_sidecar_edit.custom_minimum_size = Vector2(60.0, 24.0)
	_soft_sidecar_edit.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	_soft_sidecar_edit.add_theme_font_size_override("font_size", 11)
	url_row.add_child(_soft_sidecar_edit)
	_soft_sidecar_btn = _make_chip_button("Set URL", "SoftBenchSidecarBtn", COL_CYAN, false)
	_soft_sidecar_btn.pressed.connect(_on_soft_sidecar_apply_pressed)
	url_row.add_child(_soft_sidecar_btn)

	# Pinned above hazard banner and parameter sliders so Step/Overload/Reset stay visible above the fold at 1280x720
	var act_row := HFlowContainer.new()
	act_row.name = "SoftBenchActionBar"
	act_row.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	act_row.add_theme_constant_override("h_separation", 6)
	act_row.add_theme_constant_override("v_separation", 4)
	cfg_card.add_child(act_row)

	_soft_step_btn = _make_chip_button("Step (200)", "SoftBenchStepBtn", COL_EMERALD, false)
	_soft_step_btn.pressed.connect(_on_soft_step_pressed)
	act_row.add_child(_soft_step_btn)

	_soft_nominal_btn = _make_chip_button("Nominal Test", "SoftBenchNominalBtn", COL_CYAN, false)
	_soft_nominal_btn.pressed.connect(_on_soft_nominal_pressed)
	act_row.add_child(_soft_nominal_btn)

	_soft_overload_btn = _make_chip_button("Overload Test", "SoftBenchOverloadBtn", COL_RED, false)
	_soft_overload_btn.pressed.connect(_on_soft_overload_pressed)
	act_row.add_child(_soft_overload_btn)

	_soft_reset_btn = _make_chip_button("Reset", "SoftBenchResetBtn", COL_BORDER, false)
	_soft_reset_btn.pressed.connect(_on_soft_reset_pressed)
	act_row.add_child(_soft_reset_btn)

	_soft_hazard_banner = PanelContainer.new()
	_soft_hazard_banner.name = "SoftBenchHazardBanner"
	_soft_hazard_banner.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	_soft_hazard_banner.visible = false
	_soft_hazard_banner.add_theme_stylebox_override("panel", _make_panel_style(Color(0.32, 0.05, 0.06, 0.96), COL_RED, 6, 2, 8, 6))
	_soft_contact_slot.add_child(_soft_hazard_banner)
	_soft_hazard_lbl = _make_label("HAZARD DETECTED", Color(1.0, 0.85, 0.85), 12)
	_soft_hazard_lbl.name = "SoftBenchHazardLabel"
	_soft_hazard_lbl.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	_soft_hazard_lbl.custom_minimum_size = Vector2(40.0, 0.0)
	_soft_hazard_lbl.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	_soft_hazard_banner.add_child(_soft_hazard_lbl)

	var viz_card := _make_section_card(_soft_contact_slot, "Live Soft-Contact Physics Cross-Section")
	_soft_contact_viz = SoftContactVisualizerPanel.new()
	viz_card.add_child(_soft_contact_viz)

	var cmd_card := _make_section_card(_soft_contact_slot, "Unclamped Commands & Sweep Controls")
	cmd_card.add_theme_constant_override("separation", 4)
	_soft_cmd_sliders.clear()
	_soft_cmd_spins.clear()
	for pdef in SOFT_CMD_DEFS:
		var key := str(pdef["key"])
		var row := HBoxContainer.new()
		row.add_theme_constant_override("separation", 6)
		cmd_card.add_child(row)

		var plbl := _make_label(str(pdef["label"]), COL_MUTED, 11)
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

		var sb := _make_spinbox(float(pdef["min"]), float(pdef["max"]), float(pdef["step"]), float(pdef["def"]), "SoftBenchSpin_%s" % key)
		sb.allow_greater = true
		if key == "lateral_offset_mm":
			sb.allow_lesser = true
		sb.custom_minimum_size = Vector2(72.0, 22.0)
		row.add_child(sb)

		sl.value_changed.connect(func(v: float) -> void:
			if _syncing_ui:
				return
			sb.set_value_no_signal(v)
		)
		sb.value_changed.connect(func(v: float) -> void:
			if _syncing_ui:
				return
			sl.set_value_no_signal(clampf(v, sl.min_value, sl.max_value))
		)

		_soft_cmd_sliders[key] = sl
		_soft_cmd_spins[key] = sb

	_soft_chk_max_torque = CheckBox.new()
	_soft_chk_max_torque.name = "SoftBenchMaxTorqueCheck"
	_soft_chk_max_torque.text = "Max Motor Torque Mode (Low-Traction Wheel Slip Test)"
	_soft_chk_max_torque.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	_soft_chk_max_torque.custom_minimum_size = Vector2(40.0, 0.0)
	_soft_chk_max_torque.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	_soft_chk_max_torque.focus_mode = Control.FOCUS_NONE
	_soft_chk_max_torque.add_theme_font_size_override("font_size", 11)
	cmd_card.add_child(_soft_chk_max_torque)

	var out_card := _make_section_card(_soft_contact_slot, "Live Soft-Contact Readouts & RobotConfig Projection")
	_soft_readout_lbl = _make_rich_label("SoftBenchReadoutLabel", 114.0)
	out_card.add_child(_soft_readout_lbl)

	var sb_exp_btn := _make_chip_button("Export Bench JSON", "SoftBenchExportJsonBtn", COL_CYAN, false)
	sb_exp_btn.tooltip_text = "Download the active MuJoCo 4.1.0 soft-contact bench snapshot as JSON"
	sb_exp_btn.pressed.connect(_on_export_soft_contact_json_pressed)
	out_card.add_child(sb_exp_btn)

	_soft_contact_placeholder_lbl = _make_rich_label("SoftContactSlotStatusLabel", 140.0)
	out_card.add_child(_soft_contact_placeholder_lbl)


func _build_save_rl_tab(parent: Control) -> void:
	var page := _make_drawer_page(parent, "save_rl")

	var rl_insp_card := _make_section_card(page, "Live RL Observation & Action Inspector (18 Features)")
	_rl_inspector_panel = RlInspectorPanel.new()
	rl_insp_card.add_child(_rl_inspector_panel)

	# Wave 70 + 79: Live In-Browser CEM RL Policy Trainer (Synthetic 20 Hz Surrogate, Presets & Snapshots)
	var cem_card := _make_section_card(page, "In-Browser RL Trainer (Synthetic 20 Hz CEM · Disjoint Seeds 0-3)")
	var preset_row := HBoxContainer.new()
	preset_row.add_theme_constant_override("separation", 6)
	cem_card.add_child(preset_row)
	preset_row.add_child(_make_label("Preset:", COL_MUTED, 11))
	_cem_preset_opt = OptionButton.new()
	_cem_preset_opt.name = "BrowserCemPresetOption"
	_cem_preset_opt.custom_minimum_size = Vector2(60.0, 0.0)
	_cem_preset_opt.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	_cem_preset_opt.fit_to_longest_item = false
	_cem_preset_opt.clip_text = true
	_cem_preset_opt.text_overrun_behavior = TextServer.OVERRUN_TRIM_ELLIPSIS
	_cem_preset_opt.focus_mode = Control.FOCUS_NONE
	_cem_preset_opt.add_theme_font_size_override("font_size", 11)
	_cem_preset_ids.clear()
	for pdef in BrowserCemTrainer.list_presets():
		var pid_c := str(pdef.get("id", "quick_demo"))
		_cem_preset_ids.append(pid_c)
		_cem_preset_opt.add_item(str(pdef.get("label", pid_c)))
	_cem_preset_opt.select(0)
	preset_row.add_child(_cem_preset_opt)

	var cem_btn_row := HFlowContainer.new()
	cem_btn_row.add_theme_constant_override("h_separation", 6)
	cem_btn_row.add_theme_constant_override("v_separation", 4)
	cem_card.add_child(cem_btn_row)

	_cem_train_btn = _make_chip_button("Train Custom RL", "BrowserCemTrainBtn", COL_EMERALD, false)
	_cem_train_btn.tooltip_text = "Evolve a 38-weight ego-symmetric rl-policy/1 live in-browser using the selected synthetic 20 Hz preset (strictly disjoint train seeds 0-3; eval 100-119 held out)"
	_cem_train_btn.pressed.connect(func() -> void:
		var p_idx := _cem_preset_opt.selected if _cem_preset_opt != null else 0
		var sel_pid := _cem_preset_ids[clampi(p_idx, 0, maxi(0, _cem_preset_ids.size() - 1))] if not _cem_preset_ids.is_empty() else "quick_demo"
		var m_seed := 42 + _cem_ui_run_counter
		_cem_ui_run_counter += 1
		_call_main("start_browser_cem_preset", [sel_pid, m_seed])
		show_toast("Started synthetic 20 Hz CEM preset '%s' (master seed %d)." % [sel_pid, m_seed], false)
	)
	cem_btn_row.add_child(_cem_train_btn)

	_cem_load_btn = _make_chip_button("Load Trained Policy", "BrowserCemLoadBtn", COL_CYAN, false)
	_cem_load_btn.disabled = true
	_cem_load_btn.tooltip_text = "Load the best evolved in-browser CEM policy into live 3D Jolt and RL Inspector (also ready for Batch Duel on eval seeds 100-104)"
	_cem_load_btn.pressed.connect(func() -> void:
		if _main != null and _main.has_method("load_browser_cem_policy"):
			var res: Variant = _main.call("load_browser_cem_policy")
			if res is Dictionary and not bool((res as Dictionary).get("ok", false)):
				show_toast("Load failed: %s" % str((res as Dictionary).get("error", "no policy")), true)
	)
	cem_btn_row.add_child(_cem_load_btn)

	_cem_duel_btn = _make_chip_button("Duel vs Classical (100-104)", "BrowserCemDuelBtn", COL_AMBER, false)
	_cem_duel_btn.disabled = true
	_cem_duel_btn.tooltip_text = "Load the evolved browser CEM policy and run a held-out paired-CRN A/B duel vs Classical on unseen eval seeds 100-104 (20 Hz synthetic)"
	_cem_duel_btn.pressed.connect(func() -> void:
		if _main != null and _main.has_method("duel_browser_cem_vs_classical"):
			var res: Variant = _main.call("duel_browser_cem_vs_classical", [100, 101, 102, 103, 104], "")
			if res is Dictionary and not bool((res as Dictionary).get("ok", false)):
				show_toast("Held-out duel failed: %s" % str((res as Dictionary).get("error", "not ready")), true)
	)
	cem_btn_row.add_child(_cem_duel_btn)

	_cem_export_btn = _make_chip_button("Export Trained JSON", "BrowserCemExportBtn", COL_BORDER, false)
	_cem_export_btn.disabled = true
	_cem_export_btn.tooltip_text = "Download the evolved rl-policy/1 JSON (synthetic 20 Hz browser CEM)"
	_cem_export_btn.pressed.connect(_on_export_browser_cem_pressed)
	cem_btn_row.add_child(_cem_export_btn)

	_cem_cancel_btn = _make_chip_button("Cancel", "BrowserCemCancelBtn", COL_RED, false)
	_cem_cancel_btn.visible = false
	_cem_cancel_btn.pressed.connect(func() -> void:
		_call_main("cancel_browser_cem_train", [])
		show_toast("Cancelled in-browser CEM RL training.", false)
	)
	cem_btn_row.add_child(_cem_cancel_btn)

	_cem_progress = ProgressBar.new()
	_cem_progress.name = "BrowserCemProgress"
	_cem_progress.min_value = 0.0
	_cem_progress.max_value = 100.0
	_cem_progress.value = 0.0
	_cem_progress.show_percentage = false
	_cem_progress.custom_minimum_size = Vector2(0.0, 8.0)
	_cem_progress.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	cem_card.add_child(_cem_progress)

	_cem_status_lbl = _make_label("Idle — click Train Custom RL to evolve an ego-symmetric rl-policy/1 live in-browser.", COL_MUTED, 11)
	_cem_status_lbl.name = "BrowserCemStatusLabel"
	_cem_status_lbl.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	_cem_status_lbl.custom_minimum_size = Vector2(40.0, 0.0)
	_cem_status_lbl.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	cem_card.add_child(_cem_status_lbl)

	_cem_chart_panel = CemFitnessChartPanel.new()
	cem_card.add_child(_cem_chart_panel)

	_cem_duel_lbl = _make_label("Held-out A/B eval (100-104): train first to duel vs Classical.", COL_MUTED, 11)
	_cem_duel_lbl.name = "BrowserCemDuelStatusLabel"
	_cem_duel_lbl.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	_cem_duel_lbl.custom_minimum_size = Vector2(40.0, 0.0)
	_cem_duel_lbl.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	cem_card.add_child(_cem_duel_lbl)

	# Wave 79: In-Session Browser-Trained Policy Snapshot Switcher & Head-to-Head Compare
	var snap_row := HBoxContainer.new()
	snap_row.add_theme_constant_override("separation", 6)
	cem_card.add_child(snap_row)
	snap_row.add_child(_make_label("Snapshots:", COL_MUTED, 11))
	_cem_snapshot_opt = OptionButton.new()
	_cem_snapshot_opt.name = "BrowserCemSnapshotOption"
	_cem_snapshot_opt.custom_minimum_size = Vector2(60.0, 0.0)
	_cem_snapshot_opt.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	_cem_snapshot_opt.fit_to_longest_item = false
	_cem_snapshot_opt.clip_text = true
	_cem_snapshot_opt.text_overrun_behavior = TextServer.OVERRUN_TRIM_ELLIPSIS
	_cem_snapshot_opt.focus_mode = Control.FOCUS_NONE
	_cem_snapshot_opt.add_theme_font_size_override("font_size", 11)
	_cem_snapshot_opt.disabled = true
	_cem_snapshot_opt.add_item("(no snapshots yet)")
	_cem_snapshot_opt.item_selected.connect(func(idx: int) -> void:
		if _syncing_ui or idx < 0 or idx >= _cem_snapshot_ids.size():
			return
		_call_main("select_browser_cem_snapshot", [_cem_snapshot_ids[idx], false])
	)
	snap_row.add_child(_cem_snapshot_opt)

	var snap_btn_row := HFlowContainer.new()
	snap_btn_row.add_theme_constant_override("h_separation", 6)
	snap_btn_row.add_theme_constant_override("v_separation", 4)
	cem_card.add_child(snap_btn_row)

	_cem_snap_load_btn = _make_chip_button("Load Snap", "BrowserCemSnapLoadBtn", COL_CYAN, false)
	_cem_snap_load_btn.disabled = true
	_cem_snap_load_btn.tooltip_text = "Load selected in-session browser CEM snapshot into live 3D Jolt & RL Inspector"
	_cem_snap_load_btn.pressed.connect(func() -> void:
		var idx := _cem_snapshot_opt.selected if _cem_snapshot_opt != null else -1
		if idx >= 0 and idx < _cem_snapshot_ids.size():
			_call_main("select_browser_cem_snapshot", [_cem_snapshot_ids[idx], true])
	)
	snap_btn_row.add_child(_cem_snap_load_btn)

	_cem_snap_duel_btn = _make_chip_button("Compare 2 Snapshots", "BrowserCemSnapCompareBtn", COL_AMBER, false)
	_cem_snap_duel_btn.disabled = true
	_cem_snap_duel_btn.tooltip_text = "Run held-out paired-CRN A/B duel (seeds 100-104) comparing two browser-trained snapshots"
	_cem_snap_duel_btn.pressed.connect(func() -> void:
		if _cem_snapshot_ids.size() >= 2:
			var id_b := _cem_snapshot_ids[_cem_snapshot_ids.size() - 1]
			var id_a := _cem_snapshot_ids[_cem_snapshot_ids.size() - 2]
			var sel_i := _cem_snapshot_opt.selected if _cem_snapshot_opt != null else -1
			if sel_i >= 0 and sel_i < _cem_snapshot_ids.size() and _cem_snapshot_ids[sel_i] != id_b:
				id_a = _cem_snapshot_ids[sel_i]
			_call_main("duel_browser_cem_snapshots", [id_a, id_b, [100, 101, 102, 103, 104], ""])
	)
	snap_btn_row.add_child(_cem_snap_duel_btn)

	_cem_snapshots_lbl = _make_label("Session snapshots (synthetic 20 Hz): train 1+ presets to switch or duel policies in-browser.", COL_MUTED, 10)
	_cem_snapshots_lbl.name = "BrowserCemSnapshotsLabel"
	_cem_snapshots_lbl.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	_cem_snapshots_lbl.custom_minimum_size = Vector2(40.0, 0.0)
	_cem_snapshots_lbl.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	cem_card.add_child(_cem_snapshots_lbl)

	var act_card := _make_section_card(page, "Save Scenario, Custom RL Policy & Telemetry")
	var btn_row := HFlowContainer.new()
	btn_row.add_theme_constant_override("h_separation", 6)
	btn_row.add_theme_constant_override("v_separation", 4)
	act_card.add_child(btn_row)

	var exp_save := _make_chip_button("Export Save/1", "ExportSaveBtn", COL_CYAN, false)
	exp_save.pressed.connect(_on_export_save_pressed)
	btn_row.add_child(exp_save)

	var imp_save := _make_chip_button("Import Save/1", "ImportSaveBtn", COL_EMERALD, false)
	imp_save.pressed.connect(_on_import_save_pressed)
	btn_row.add_child(imp_save)

	var imp_rl := _make_chip_button("Import rl-policy/1", "ImportRlBtn", COL_EMERALD, false)
	imp_rl.pressed.connect(_on_import_rl_pressed)
	btn_row.add_child(imp_rl)

	var run_single_rl := _make_chip_button("Run Single-Plush RL CEM", "RunSinglePlushRlBtn", COL_CYAN, false)
	run_single_rl.pressed.connect(func() -> void:
		_call_main("set_obstacle_preset", ["single_plush"])
		_call_main("set_controller", ["rl_single_plush_policy"])
		_call_main("set_paused", [false])
		show_toast("Activated synthetic 3D-safe single_plush RL CEM policy.", false)
	)
	btn_row.add_child(run_single_rl)

	var exp_cfg := _make_chip_button("Export robot-config/1", "ExportCfgSaveTabBtn", COL_BORDER, false)
	exp_cfg.pressed.connect(_on_export_robot_config_pressed)
	btn_row.add_child(exp_cfg)

	var exp_telem := _make_chip_button("Download Telemetry JSON", "ExportTelemetryBtn", COL_AMBER, false)
	exp_telem.pressed.connect(_on_export_telemetry_pressed)
	btn_row.add_child(exp_telem)

	var copy_link := _make_chip_button("Copy Share Link", "CopyShareLinkBtn", COL_CYAN, false)
	copy_link.tooltip_text = "Copy a direct URL linking to the active world, seed, controller, and camera"
	copy_link.pressed.connect(_on_copy_share_link_pressed)
	btn_row.add_child(copy_link)

	var imp_bench := _make_chip_button("Import Bench JSON", "ImportBenchJsonBtn", COL_AMBER, false)
	imp_bench.tooltip_text = "Import caliper-bench/1 or tools/bench/fit_motor.py motor-calibration/v1 JSON"
	imp_bench.pressed.connect(_on_import_bench_json_pressed)
	btn_row.add_child(imp_bench)

	var tpl_bench := _make_chip_button("Bench Template", "SampleBenchJsonBtn", COL_BORDER, false)
	tpl_bench.tooltip_text = "Populate editor with an example caliper-bench/1 JSON template"
	tpl_bench.pressed.connect(func() -> void:
		if _json_text_edit != null:
			_json_text_edit.text = HardwareBridge.sample_caliper_bench_json()
		show_toast("Loaded caliper-bench/1 template into editor.", false)
	)
	btn_row.add_child(tpl_bench)

	var exp_pico_save := _make_chip_button("Export Pico 2 (.py)", "SaveExportPico2Btn", COL_EMERALD, false)
	exp_pico_save.pressed.connect(_on_export_pico2_config_pressed)
	btn_row.add_child(exp_pico_save)

	var exp_rep_btn := _make_chip_button("Export Replay JSON", "SaveExportReplayBtn", COL_AMBER, false)
	exp_rep_btn.tooltip_text = "Export recorded 20 Hz arena-sim/replay/1 JSON trace"
	exp_rep_btn.pressed.connect(_on_export_replay_json_pressed)
	btn_row.add_child(exp_rep_btn)

	var imp_rep_btn := _make_chip_button("Import Replay JSON", "ImportReplayJsonBtn", COL_CYAN, false)
	imp_rep_btn.tooltip_text = "Load an arena-sim/replay/1 JSON trace from the editor and open Replay Scrubber"
	imp_rep_btn.pressed.connect(_on_import_replay_json_pressed)
	btn_row.add_child(imp_rep_btn)

	var exp_mlog_btn := _make_chip_button("Export Mission Log (.jsonl)", "ExportMissionLogBtn", COL_EMERALD, false)
	exp_mlog_btn.tooltip_text = "Download canonical schemas/mission-log-v1.json JSONL compatible with software/stockcar/replay.py & tools/replay-log.py"
	exp_mlog_btn.pressed.connect(_on_export_mission_log_pressed)
	btn_row.add_child(exp_mlog_btn)

	var imp_mlog_btn := _make_chip_button("Import Mission Log (.jsonl)", "ImportMissionLogBtn", COL_CYAN, false)
	imp_mlog_btn.tooltip_text = "Reconstruct and scrub a canonical schemas/mission-log-v1.json JSONL run in 3D via EKF replay"
	imp_mlog_btn.pressed.connect(_on_import_mission_log_pressed)
	btn_row.add_child(imp_mlog_btn)

	_lbl_custom_policy_meta = _make_label("Custom RL: none loaded", COL_MUTED, 11)
	_lbl_custom_policy_meta.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	_lbl_custom_policy_meta.custom_minimum_size = Vector2(40.0, 0.0)
	_lbl_custom_policy_meta.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	act_card.add_child(_lbl_custom_policy_meta)

	var rl_hint := _make_label(
		"Built-in synthetic CEM policies (disjoint train seeds 0-5, agent-run 120 Hz Jolt eval 100-119): rl_single_plush_cem.json (10\" sq: 20/20 DONE, mean 320.8/390) & rl_compact_8_5_cem.json (8.5\" round bidir: 20/20 DONE, 20/20 390/390, 63.0s). Train via train_modular_rl.py or sweep via benchmark_suite.py.",
		COL_MUTED,
		11
	)
	rl_hint.name = "RlTrainerHintLabel"
	rl_hint.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	rl_hint.custom_minimum_size = Vector2(40.0, 0.0)
	rl_hint.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	act_card.add_child(rl_hint)

	_json_text_edit = TextEdit.new()
	_json_text_edit.name = "SaveRlJsonTextEdit"
	_json_text_edit.custom_minimum_size = Vector2(40.0, 200.0)
	_json_text_edit.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	_json_text_edit.placeholder_text = "Paste arena-sim/save/1 or rl-policy/1 JSON here, or click Export..."
	_json_text_edit.add_theme_font_size_override("font_size", 11)
	act_card.add_child(_json_text_edit)

	_lbl_save_status = _make_label("", COL_CYAN, 11)
	_lbl_save_status.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	_lbl_save_status.custom_minimum_size = Vector2(40.0, 0.0)
	_lbl_save_status.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	act_card.add_child(_lbl_save_status)


func _build_bottom_strip() -> void:
	_bottom_strip = PanelContainer.new()
	_bottom_strip.name = "BottomProvenanceBar"
	_bottom_strip.anchor_left = 0.0
	_bottom_strip.anchor_right = 1.0
	_bottom_strip.anchor_top = 1.0
	_bottom_strip.anchor_bottom = 1.0
	_bottom_strip.offset_left = 8.0
	_bottom_strip.offset_right = -8.0
	_bottom_strip.offset_top = -34.0
	_bottom_strip.offset_bottom = -6.0
	_bottom_strip.mouse_filter = Control.MOUSE_FILTER_STOP
	_bottom_strip.add_theme_stylebox_override("panel", _make_panel_style(Color(0.04, 0.06, 0.10, 0.85), COL_BORDER, 6, 1, 10, 3))
	_root.add_child(_bottom_strip)

	var hb := HBoxContainer.new()
	hb.add_theme_constant_override("separation", 12)
	_bottom_strip.add_child(hb)

	_bottom_prov_lbl = _make_label(PROVENANCE_NOTICE, COL_MUTED, 11)
	_bottom_prov_lbl.name = "BottomProvenanceLabel"
	_bottom_prov_lbl.custom_minimum_size = Vector2(40.0, 0.0)
	_bottom_prov_lbl.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	_bottom_prov_lbl.clip_text = true
	hb.add_child(_bottom_prov_lbl)

	_bottom_keys_lbl = _make_label("1-4 Cam | I PiP | M Map | WASD | Q/E Lift | F Gate | B Build | [/] Seed | +/- Spd | R | P | ? Help", COL_CYAN, 11)
	hb.add_child(_bottom_keys_lbl)


func _build_live_mode_pill() -> void:
	_live_mode_pill = PanelContainer.new()
	_live_mode_pill.name = "LiveModePill"
	_live_mode_pill.anchor_left = 0.5
	_live_mode_pill.anchor_right = 0.5
	_live_mode_pill.anchor_top = 1.0
	_live_mode_pill.anchor_bottom = 1.0
	_live_mode_pill.offset_left = -370.0
	_live_mode_pill.offset_right = 370.0
	_live_mode_pill.offset_top = -72.0
	_live_mode_pill.offset_bottom = -40.0
	_live_mode_pill.visible = false
	_live_mode_pill.mouse_filter = Control.MOUSE_FILTER_IGNORE
	_live_mode_pill.add_theme_stylebox_override("panel", _make_panel_style(Color(0.05, 0.08, 0.13, 0.90), COL_CYAN, 8, 1, 12, 4))
	_root.add_child(_live_mode_pill)

	_live_mode_pill_label = _make_label("", COL_TEXT, 12)
	_live_mode_pill_label.name = "LiveModePillLabel"
	_live_mode_pill_label.horizontal_alignment = HORIZONTAL_ALIGNMENT_CENTER
	_live_mode_pill_label.clip_text = true
	_live_mode_pill_label.text_overrun_behavior = TextServer.OVERRUN_TRIM_ELLIPSIS
	_live_mode_pill_label.mouse_filter = Control.MOUSE_FILTER_IGNORE
	_live_mode_pill.add_child(_live_mode_pill_label)


func _build_replay_bar() -> void:
	_replay_bar = PanelContainer.new()
	_replay_bar.name = "ReplayScrubberBar"
	_replay_bar.anchor_left = 0.5
	_replay_bar.anchor_right = 0.5
	_replay_bar.anchor_top = 1.0
	_replay_bar.anchor_bottom = 1.0
	_replay_bar.offset_left = -380.0
	_replay_bar.offset_right = 380.0
	_replay_bar.offset_top = -142.0
	_replay_bar.offset_bottom = -40.0
	_replay_bar.visible = false
	_replay_bar.mouse_filter = Control.MOUSE_FILTER_STOP
	_replay_bar.add_theme_stylebox_override("panel", _make_panel_style(Color(0.05, 0.08, 0.13, 0.95), COL_AMBER, 8, 2, 10, 6))
	_root.add_child(_replay_bar)

	var vb := VBoxContainer.new()
	vb.add_theme_constant_override("separation", 4)
	_replay_bar.add_child(vb)

	var row := HBoxContainer.new()
	row.add_theme_constant_override("separation", 6)
	vb.add_child(row)

	_btn_replay_play = _make_chip_button("Play", "ReplayPlayBtn", COL_EMERALD, false)
	_btn_replay_play.pressed.connect(func() -> void:
		var playing := bool(_last_diag.get("replay_playing", false))
		_call_main("set_replay_playing", [not playing])
	)
	row.add_child(_btn_replay_play)

	_btn_replay_speed = _make_chip_button("1x", "ReplaySpeedBtn", COL_CYAN, false)
	_btn_replay_speed.tooltip_text = "Cycle replay playback speed (0.25x, 0.5x, 1x, 2x)"
	_btn_replay_speed.pressed.connect(func() -> void:
		var cycle: Array[float] = [0.25, 0.5, 1.0, 2.0]
		var cur_sp := float(_last_diag.get("replay_speed", 1.0))
		var ci := 2
		for i in range(cycle.size()):
			if absf(cur_sp - cycle[i]) < 0.05:
				ci = i
				break
		_call_main("set_replay_speed", [cycle[(ci + 1) % cycle.size()]])
	)
	row.add_child(_btn_replay_speed)

	_btn_replay_prev_contact = _make_chip_button("< Contact", "ReplayPrevContactBtn", COL_RED, false)
	_btn_replay_prev_contact.tooltip_text = "Jump to previous gray-wall or vehicle contact event"
	_btn_replay_prev_contact.pressed.connect(func() -> void: _call_main("jump_replay_contact", [-1]))
	row.add_child(_btn_replay_prev_contact)

	_btn_replay_next_contact = _make_chip_button("Contact >", "ReplayNextContactBtn", COL_RED, false)
	_btn_replay_next_contact.tooltip_text = "Jump to next gray-wall or vehicle contact event"
	_btn_replay_next_contact.pressed.connect(func() -> void: _call_main("jump_replay_contact", [1]))
	row.add_child(_btn_replay_next_contact)

	_btn_replay_prev_event = _make_chip_button("< Event", "ReplayPrevEventBtn", COL_CYAN, false)
	_btn_replay_prev_event.tooltip_text = "Jump to previous lap, exchange, park, or contact event"
	_btn_replay_prev_event.pressed.connect(func() -> void: _call_main("jump_replay_event", [-1]))
	row.add_child(_btn_replay_prev_event)

	_btn_replay_next_event = _make_chip_button("Event >", "ReplayNextEventBtn", COL_CYAN, false)
	_btn_replay_next_event.tooltip_text = "Jump to next lap, exchange, park, or contact event"
	_btn_replay_next_event.pressed.connect(func() -> void: _call_main("jump_replay_event", [1]))
	row.add_child(_btn_replay_next_event)

	_lbl_replay_info = _make_label("REPLAY 0.0s / 0.0s | WAIT_START | L0 | 0/390", COL_TEXT, 12)
	_lbl_replay_info.name = "ReplayInfoLabel"
	_lbl_replay_info.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	_lbl_replay_info.clip_text = true
	_lbl_replay_info.text_overrun_behavior = TextServer.OVERRUN_TRIM_ELLIPSIS
	row.add_child(_lbl_replay_info)

	var btn_rep_pin := _make_chip_button("Pin Ref", "ReplayPinRefBtn", COL_AMBER, false)
	btn_rep_pin.tooltip_text = "Pin this recorded or imported replay as the 3D gold Reference Ghost"
	btn_rep_pin.pressed.connect(func() -> void:
		if _main != null and _main.has_method("pin_reference_ghost"):
			var res: Variant = _main.call("pin_reference_ghost", "")
			if res is Dictionary and not bool((res as Dictionary).get("ok", false)):
				show_toast("Pin failed: %s" % str((res as Dictionary).get("error", "no frames")), true)
	)
	row.add_child(btn_rep_pin)

	var btn_rep_exp := _make_chip_button("Export", "ReplayExportBtn", COL_EMERALD, false)
	btn_rep_exp.tooltip_text = "Download recorded 20 Hz arena-sim/replay/1 JSON trace"
	btn_rep_exp.pressed.connect(_on_export_replay_json_pressed)
	row.add_child(btn_rep_exp)

	_btn_replay_exit = _make_chip_button("Exit Live", "ReplayExitBtn", COL_CYAN, true)
	_btn_replay_exit.tooltip_text = "Exit replay and restore exact live physics state (Esc)"
	_btn_replay_exit.pressed.connect(func() -> void: _call_main("set_replay_active", [false]))
	row.add_child(_btn_replay_exit)

	_replay_timeline_bar = ReplayTimelineBar.new()
	_replay_timeline_bar.scrub_requested.connect(func(idx: int) -> void:
		if not _syncing_ui:
			_call_main("scrub_replay_index", [idx])
	)
	vb.add_child(_replay_timeline_bar)

	_replay_slider = HSlider.new()
	_replay_slider.name = "ReplayTimelineSlider"
	_replay_slider.min_value = 0.0
	_replay_slider.max_value = 1.0
	_replay_slider.step = 1.0
	_replay_slider.value = 0.0
	_replay_slider.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	_replay_slider.focus_mode = Control.FOCUS_NONE
	_replay_slider.value_changed.connect(func(v: float) -> void:
		if not _syncing_ui:
			_call_main("scrub_replay_index", [int(roundf(v))])
	)
	vb.add_child(_replay_slider)


func _build_pip_fpv_panel() -> void:
	_pip_fpv_panel = PanelContainer.new()
	_pip_fpv_panel.name = "PipFpvPanel"
	_pip_fpv_panel.anchor_left = 1.0
	_pip_fpv_panel.anchor_right = 1.0
	_pip_fpv_panel.anchor_top = 1.0
	_pip_fpv_panel.anchor_bottom = 1.0
	_pip_fpv_panel.offset_left = -280.0
	_pip_fpv_panel.offset_right = -12.0
	_pip_fpv_panel.offset_top = -224.0
	_pip_fpv_panel.offset_bottom = -42.0
	_pip_fpv_panel.visible = false
	_pip_fpv_panel.mouse_filter = Control.MOUSE_FILTER_STOP
	_pip_fpv_panel.add_theme_stylebox_override("panel", _make_panel_style(Color(0.05, 0.08, 0.13, 0.94), COL_CYAN, 8, 2, 6, 5))
	_root.add_child(_pip_fpv_panel)

	var vb := VBoxContainer.new()
	vb.add_theme_constant_override("separation", 4)
	_pip_fpv_panel.add_child(vb)

	var hdr := HBoxContainer.new()
	hdr.add_theme_constant_override("separation", 6)
	vb.add_child(hdr)

	var title := _make_label("ONBOARD FPV (90°)", COL_CYAN, 11)
	title.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	hdr.add_child(title)

	_pip_fpv_tag_lbl = _make_label("Tag --", COL_MUTED, 11)
	_pip_fpv_tag_lbl.name = "PipFpvTagLabel"
	hdr.add_child(_pip_fpv_tag_lbl)

	var btn_exp := _make_chip_button("3", "PipFpvExpandBtn", COL_CYAN, false)
	btn_exp.tooltip_text = "Switch main view to full-screen Onboard FPV (key 3)"
	btn_exp.set_meta("chip_compact", true)
	_style_chip_button(btn_exp, COL_CYAN, false)
	btn_exp.pressed.connect(func() -> void: _call_main("set_camera_mode", ["onboard"]))
	hdr.add_child(btn_exp)

	var btn_cls := _make_chip_button("x", "PipFpvCloseBtn", COL_BORDER, false)
	btn_cls.tooltip_text = "Hide PiP FPV feed (key I)"
	btn_cls.set_meta("chip_compact", true)
	_style_chip_button(btn_cls, COL_BORDER, false)
	btn_cls.pressed.connect(func() -> void: _call_main("set_pip_fpv_enabled", [false]))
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
				_call_main("set_camera_mode", ["onboard"])
	)
	pip_frame.add_child(svc)

	_pip_reticle_overlay = FpvReticleOverlay.new()
	_pip_reticle_overlay.name = "PipFpvReticleOverlay"
	_pip_reticle_overlay.compact = true
	pip_frame.add_child(_pip_reticle_overlay)

	_pip_fpv_viewport = SubViewport.new()
	_pip_fpv_viewport.name = "PipFpvViewport"
	_pip_fpv_viewport.size = Vector2i(252, 142)
	_pip_fpv_viewport.own_world_3d = false
	_pip_fpv_viewport.handle_input_locally = false
	_pip_fpv_viewport.msaa_3d = Viewport.MSAA_DISABLED
	_pip_fpv_viewport.render_target_update_mode = SubViewport.UPDATE_DISABLED
	svc.add_child(_pip_fpv_viewport)

	_pip_fpv_camera = Camera3D.new()
	_pip_fpv_camera.name = "PipFpvCamera"
	_pip_fpv_camera.fov = CameraRig.ONBOARD_FOV_DEG
	_pip_fpv_camera.keep_aspect = Camera3D.KEEP_WIDTH
	_pip_fpv_camera.near = 0.02
	_pip_fpv_camera.far = 40.0
	_pip_fpv_camera.current = true
	_pip_fpv_viewport.add_child(_pip_fpv_camera)


func _sync_pip_fpv_camera_and_render() -> void:
	if _pip_fpv_viewport == null or _pip_fpv_camera == null:
		return
	if _main != null:
		var rig_v: Variant = _main.get("robot_rig")
		if rig_v is RobotRig3D and is_instance_valid(rig_v):
			var rig := rig_v as RobotRig3D
			var anchor := rig.get_onboard_camera_anchor()
			if anchor != null and is_instance_valid(anchor):
				if anchor.is_inside_tree() and _pip_fpv_camera.is_inside_tree():
					_pip_fpv_camera.global_transform = anchor.global_transform
				else:
					var r_xf := rig.global_transform if rig.is_inside_tree() else rig.transform
					_pip_fpv_camera.transform = r_xf * anchor.transform
	_pip_fpv_viewport.render_target_update_mode = SubViewport.UPDATE_ONCE


func _refresh_pip_fpv(diag: Dictionary) -> void:
	if _pip_fpv_panel == null or _pip_fpv_viewport == null:
		return
	var pip_req := bool(diag.get("pip_fpv_enabled", false))
	var cam_mode := str(diag.get("camera_mode", "orbit"))
	var should_show := pip_req and cam_mode != "onboard" and not _portrait_layout_active and not is_touch_controls_visible()
	_pip_fpv_panel.visible = should_show
	if not should_show:
		_pip_fpv_viewport.render_target_update_mode = SubViewport.UPDATE_DISABLED
	else:
		_sync_pip_fpv_camera_and_render()
	if _pip_fpv_tag_lbl != null:
		var cr_raw: Variant = diag.get("camera_read", {})
		var cr: Dictionary = cr_raw as Dictionary if cr_raw is Dictionary else {}
		var tv := bool(cr.get("tag_visible", false))
		var tid := int(cr.get("tag_id", 0))
		if tv and tid > 0:
			_pip_fpv_tag_lbl.text = "Tag #%d" % tid
			_pip_fpv_tag_lbl.add_theme_color_override("font_color", COL_EMERALD)
		else:
			_pip_fpv_tag_lbl.text = "Tag --"
			_pip_fpv_tag_lbl.add_theme_color_override("font_color", COL_MUTED)


func _build_minimap_panel() -> void:
	_minimap_panel = PanelContainer.new()
	_minimap_panel.name = "MinimapPanel"
	_minimap_panel.anchor_left = 0.0
	_minimap_panel.anchor_right = 0.0
	_minimap_panel.anchor_top = 1.0
	_minimap_panel.anchor_bottom = 1.0
	_minimap_panel.offset_left = 12.0
	_minimap_panel.offset_right = 264.0
	_minimap_panel.offset_top = -194.0
	_minimap_panel.offset_bottom = -42.0
	_minimap_panel.visible = false
	_minimap_panel.mouse_filter = Control.MOUSE_FILTER_STOP
	_minimap_panel.add_theme_stylebox_override("panel", _make_panel_style(Color(0.05, 0.08, 0.13, 0.94), COL_EMERALD, 8, 2, 6, 5))
	_root.add_child(_minimap_panel)

	var vb := VBoxContainer.new()
	vb.add_theme_constant_override("separation", 3)
	_minimap_panel.add_child(vb)

	var hdr := HBoxContainer.new()
	hdr.add_theme_constant_override("separation", 4)
	vb.add_child(hdr)

	_minimap_hdr_lbl = _make_label("TACTICAL MAP · CCW", COL_EMERALD, 10)
	_minimap_hdr_lbl.name = "MinimapHeaderLabel"
	_minimap_hdr_lbl.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	hdr.add_child(_minimap_hdr_lbl)

	var btn_cls := _make_chip_button("x", "MinimapCloseBtn", COL_BORDER, false)
	btn_cls.tooltip_text = "Hide 2D Tactical Minimap (key M)"
	btn_cls.set_meta("chip_compact", true)
	_style_chip_button(btn_cls, COL_BORDER, false)
	btn_cls.pressed.connect(func() -> void: _call_main("set_minimap_enabled", [false]))
	hdr.add_child(btn_cls)

	_minimap_canvas = TacticalMinimapPanel.new()
	vb.add_child(_minimap_canvas)


func _refresh_minimap(diag: Dictionary) -> void:
	if _minimap_panel == null or _minimap_canvas == null:
		return
	var mm_req := bool(diag.get("minimap_enabled", false))
	var should_show := mm_req and not _portrait_layout_active and not is_touch_controls_visible()
	_minimap_panel.visible = should_show
	if not should_show:
		return
	var mdata_raw: Variant = diag.get("minimap_data", {})
	var mdata: Dictionary = mdata_raw as Dictionary if mdata_raw is Dictionary else {}
	_minimap_canvas.update_minimap(mdata)
	if _minimap_hdr_lbl != null:
		var dir_s := str(mdata.get("direction", "ccw")).to_upper()
		var b_num := int(mdata.get("assigned_box", 1))
		var ph := str(diag.get("phase", "WAIT_START"))
		_minimap_hdr_lbl.text = "TACTICAL MAP · %s · BOX #%d · %s" % [dir_s, b_num, ph]


func _refresh_replay_bar(diag: Dictionary) -> void:
	if _replay_bar == null:
		return
	var rep_active := bool(diag.get("replay_active", false))
	_replay_bar.visible = rep_active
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
	if _btn_replay_play != null:
		_btn_replay_play.text = "Pause" if rep_playing else "Play"
		_style_chip_button(_btn_replay_play, COL_AMBER if rep_playing else COL_EMERALD, rep_playing)
	if _btn_replay_speed != null:
		if absf(rep_sp - 0.25) < 0.05:
			_btn_replay_speed.text = "0.25x"
		elif rep_sp < 1.0:
			_btn_replay_speed.text = "%.1fx" % rep_sp
		else:
			_btn_replay_speed.text = "%dx" % int(roundf(rep_sp))
	var rmarkers: Array = diag.get("replay_markers", []) as Array
	var rspans: Array = diag.get("replay_phase_spans", []) as Array
	if _btn_replay_prev_contact != null:
		_btn_replay_prev_contact.disabled = (c_cnt <= 0)
	if _btn_replay_next_contact != null:
		_btn_replay_next_contact.disabled = (c_cnt <= 0)
	if _btn_replay_prev_event != null:
		_btn_replay_prev_event.disabled = rmarkers.is_empty()
	if _btn_replay_next_event != null:
		_btn_replay_next_event.disabled = rmarkers.is_empty()
	if _replay_timeline_bar != null:
		_replay_timeline_bar.set_timeline_data(fcnt, rep_idx, rmarkers, rspans)
	if _replay_slider != null:
		_replay_slider.max_value = float(maxi(1, fcnt - 1))
		_replay_slider.set_value_no_signal(float(clampi(rep_idx, 0, fcnt - 1)))
	if _lbl_replay_info != null:
		var ft := float(rfr.get("time_s", 0.0))
		var fph := str(rfr.get("phase", "WAIT_START"))
		var fl := int(rfr.get("laps", 0))
		var fsc := int(rfr.get("score_total", 0))
		var ctag := ""
		if bool(rfr.get("wall_contact", false)):
			ctag = " [GRAY WALL]"
		elif bool(rfr.get("vehicle_contact", false)):
			ctag = " [PLUSH HIT]"
		_lbl_replay_info.text = "REPLAY %.1fs / %.1fs | %s | L%d | %d/390 | Contacts: %d%s" % [
			ft, dur_s, fph, fl, fsc, c_cnt, ctag
		]


func _refresh_live_mode_pill(diag: Dictionary) -> void:
	if _live_mode_pill == null or _live_mode_pill_label == null:
		return
	if is_touch_controls_visible() or _portrait_layout_active or bool(diag.get("replay_active", false)):
		_live_mode_pill.visible = false
		return
	var cam_mode := str(diag.get("camera_mode", "orbit"))
	var ctrl_mode := str(diag.get("controller_mode", "classical"))
	if cam_mode == "walk":
		var persp := "3rd-Person" if str(diag.get("walk_perspective", "first_person")) == "third_person" else "1st-Person"
		_live_mode_pill_label.text = "WORKSHOP WALK (%s) | WASD Move | Shift Sprint | C Crouch | V Toggle 1P/3P" % persp
		_live_mode_pill.add_theme_stylebox_override("panel", _make_panel_style(Color(0.05, 0.08, 0.13, 0.90), COL_CYAN, 8, 1, 12, 4))
		_live_mode_pill.visible = true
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
			_live_mode_pill_label.text = "MANUAL DRIVE | %.1f in/s | Lift: %.0f mm (Q/E) | Gate: %s (F) | Carry: %s | Space: Brake" % [
				spd_in, lift_mm, "OPEN" if gate_open else "CLOSED", carry_txt
			]
			_live_mode_pill.add_theme_stylebox_override(
				"panel",
				_make_panel_style(Color(0.05, 0.08, 0.13, 0.90), COL_AMBER if gate_open else COL_EMERALD, 8, 1, 12, 4)
			)
		else:
			_live_mode_pill_label.text = "MANUAL DRIVE | %.1f in/s | WASD/Arrows Steer | Space: Brake" % spd_in
			_live_mode_pill.add_theme_stylebox_override("panel", _make_panel_style(Color(0.05, 0.08, 0.13, 0.90), COL_EMERALD, 8, 1, 12, 4))
		_live_mode_pill.visible = true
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
		_live_mode_pill_label.text = "ONBOARD FPV (+4.5 in, 90 deg FOV) | %.1f in/s | Tag: %s | Laps: %d/3 | 1/2/4 Cam" % [
			spd_fpv, tag_txt, laps_fpv
		]
		_live_mode_pill.add_theme_stylebox_override(
			"panel",
			_make_panel_style(Color(0.05, 0.08, 0.13, 0.90), COL_EMERALD if tag_vis else COL_CYAN, 8, 1, 12, 4)
		)
		_live_mode_pill.visible = true
	else:
		_live_mode_pill.visible = false


func _build_status_toast() -> void:
	_status_toast = PanelContainer.new()
	_status_toast.name = "StatusToast"
	_status_toast.anchor_left = 0.5
	_status_toast.anchor_right = 0.5
	_status_toast.anchor_top = 0.0
	_status_toast.anchor_bottom = 0.0
	_status_toast.offset_left = -260.0
	_status_toast.offset_right = 260.0
	_status_toast.offset_top = 56.0
	_status_toast.offset_bottom = 90.0
	_status_toast.visible = false
	_status_toast.mouse_filter = Control.MOUSE_FILTER_IGNORE
	_root.add_child(_status_toast)

	_status_toast_label = _make_label("", COL_TEXT, 12)
	_status_toast_label.horizontal_alignment = HORIZONTAL_ALIGNMENT_CENTER
	_status_toast_label.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	_status_toast.add_child(_status_toast_label)


func _build_help_modal() -> void:
	_help_modal = ColorRect.new()
	_help_modal.name = "HelpModalOverlay"
	_help_modal.set_anchors_preset(Control.PRESET_FULL_RECT)
	_help_modal.color = Color(0.02, 0.04, 0.08, 0.72)
	_help_modal.visible = false
	_help_modal.mouse_filter = Control.MOUSE_FILTER_STOP
	_help_modal.gui_input.connect(func(ev: InputEvent) -> void:
		if ev is InputEventMouseButton and (ev as InputEventMouseButton).pressed and (ev as InputEventMouseButton).button_index == MOUSE_BUTTON_LEFT:
			set_help_modal_visible(false)
	)
	_root.add_child(_help_modal)

	var center := CenterContainer.new()
	center.set_anchors_preset(Control.PRESET_FULL_RECT)
	center.mouse_filter = Control.MOUSE_FILTER_IGNORE
	_help_modal.add_child(center)

	var card := PanelContainer.new()
	card.name = "HelpModalCard"
	card.custom_minimum_size = Vector2(560.0, 420.0)
	card.mouse_filter = Control.MOUSE_FILTER_STOP
	card.add_theme_stylebox_override("panel", _make_panel_style(Color(0.06, 0.09, 0.14, 0.98), COL_CYAN, 10, 2, 16, 14))
	center.add_child(card)
	_help_modal_card = card

	var vb := VBoxContainer.new()
	vb.add_theme_constant_override("separation", 10)
	card.add_child(vb)

	var hdr := HBoxContainer.new()
	hdr.add_theme_constant_override("separation", 8)
	vb.add_child(hdr)

	var title := _make_label("Arena Sim — Controls & GM2 V3.1 Quick Reference", COL_CYAN, 15)
	title.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	hdr.add_child(title)

	var close_btn := _make_chip_button("Close (Esc)", "HelpModalCloseBtn", COL_CYAN, false)
	close_btn.pressed.connect(func() -> void: set_help_modal_visible(false))
	hdr.add_child(close_btn)

	var body := RichTextLabel.new()
	body.name = "HelpModalBody"
	body.bbcode_enabled = true
	body.fit_content = false
	body.scroll_active = true
	body.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	body.size_flags_vertical = Control.SIZE_EXPAND_FILL
	body.add_theme_font_size_override("normal_font_size", 12)
	body.add_theme_color_override("default_color", COL_TEXT)
	body.text = (
		"[color=#38bdf8][b]Cameras & Navigation[/b][/color]\n"
		+ "• [b]1[/b] Pit-Wall Orbit   [b]2[/b] Chase   [b]3[/b] Onboard FPV (+4.5 in, 90 deg FOV, AprilTag lock)   [b]4[/b] Workshop Walk   [b]I[/b] PiP FPV   [b]M[/b] 2D Minimap\n"
		+ "• Drag to orbit/pan, scroll to zoom, [b]0 / Home[/b] re-center camera; in Walk use [b]WASD[/b], [b]Shift[/b] sprint, [b]C[/b] crouch, [b]V[/b] 1P/3P.\n\n"
		+ "[color=#38bdf8][b]Match, Speed, Replay, Demos & Seed Shortcuts[/b][/color]\n"
		+ "• [b]P[/b] Pause/Resume   [b]. / Shift+.[/b] Step +0.1s / 1 tick   [b]R[/b] Reset   [b]+ / -[/b] Speed (0.5x-8x)   [b][ / ][/b] Eval seed   [b]? / H[/b] Help\n"
		+ "• [b]Replay[/b] (in World & Run): scrub 20 Hz recorded match frames, jump between gray-wall/plush contact events, and restore live state with [b]Esc[/b].\n"
		+ "• Shareable URLs auto-sync in the browser bar; try [b]?demo=compact_8_5_round[/b] or [b]Copy Link[/b] in World & Run.\n\n"
		+ "[color=#38bdf8][b]Manual Drive & Build Mode[/b][/color]\n"
		+ "• Drive ([b]Drive[/b] preset): [b]WASD[/b] / Arrows steer, [b]Q / E[/b] fork lift, [b]F[/b] 54 mm retention gate, [b]Space[/b] brake.\n"
		+ "• Build Mode ([b]B[/b]): Click/drag, [b]Tab[/b] select, [b]Arrows[/b] nudge 0.5/0.1 in, [b][ / ][/b] or [b]R[/b] rotate, [b]Ctrl+D[/b] dup, [b]Del[/b] del, [b]Ctrl+Z/Y[/b] undo/redo, [b]Esc[/b] close.\n\n"
		+ "[color=#38bdf8][b]GM2 V3.1 Scoring Model (390 Robot Points + 10 Off-Field Publicity = 400)[/b][/color]\n"
		+ "• [b]+25[/b] Enter course   [b]+10[/b] Green-flag start (-2 early)   [b]+100[/b] 3 laps <= 180 s   [b]+30[/b] Speed bonus < 165 s\n"
		+ "• [b]+25[/b] Red spare dropped in assigned Pit Box (+12 other)   [b]+40[/b] Blue tire acquired from assigned box (+20 other)\n"
		+ "• [b]+25[/b] School flag raised on final lap   [b]+15[/b] Final pit-box park (>75% overlap; 178 s auto-stop; instant abort on human disc)\n"
		+ "• [b]+15/lap (45 max)[/b] No gray course-wall contact   [b]+25/lap (75 max)[/b] No vehicle obstacle contact (clean laps = 120 pts!).\n\n"
		+ "[color=#93a6bc][i]Personal hobby & learning project (AI-assisted synthetic 120 Hz Jolt & MuJoCo 4.1.0 WASM simulation — not physically measured or competition-qualified hardware).[/i][/color]"
	)
	vb.add_child(body)


func set_help_modal_visible(vis: bool) -> void:
	_ensure_ui_built()
	if _help_modal != null:
		_help_modal.visible = vis
	if _btn_top_help != null:
		_style_chip_button(_btn_top_help, COL_CYAN if vis else COL_BORDER, vis)
	if _mobile_btn_help != null:
		_style_chip_button(_mobile_btn_help, COL_CYAN, vis)


func toggle_help_modal() -> void:
	set_help_modal_visible(not is_help_modal_visible())


func is_help_modal_visible() -> bool:
	return _help_modal != null and _help_modal.visible


func _build_mobile_touch_hud() -> void:
	_mobile_touch_hud = Control.new()
	_mobile_touch_hud.name = "MobileTouchHud"
	_mobile_touch_hud.set_anchors_preset(Control.PRESET_FULL_RECT)
	_mobile_touch_hud.mouse_filter = Control.MOUSE_FILTER_IGNORE
	_mobile_touch_hud.visible = false
	_root.add_child(_mobile_touch_hud)

	# Left D-Pad / Virtual Drive & Walk Pad
	_mobile_dpad_panel = PanelContainer.new()
	_mobile_dpad_panel.name = "MobileDpadPanel"
	_mobile_dpad_panel.anchor_left = 0.0
	_mobile_dpad_panel.anchor_right = 0.0
	_mobile_dpad_panel.anchor_top = 1.0
	_mobile_dpad_panel.anchor_bottom = 1.0
	_mobile_dpad_panel.mouse_filter = Control.MOUSE_FILTER_STOP
	_mobile_dpad_panel.add_theme_stylebox_override("panel", _make_panel_style(Color(0.06, 0.09, 0.13, 0.72), COL_BORDER, 14, 1, 8, 8))
	_mobile_touch_hud.add_child(_mobile_dpad_panel)

	_mobile_dpad_grid = GridContainer.new()
	_mobile_dpad_grid.columns = 3
	_mobile_dpad_panel.add_child(_mobile_dpad_grid)

	var dpad_layout := [
		["", ""], ["^", "up"], ["", ""],
		["<", "left"], ["*", "center"], [">", "right"],
		["", ""], ["v", "down"], ["", ""],
	]
	_mobile_dpad_cells.clear()
	_mobile_dpad_buttons.clear()
	for cell_spec in dpad_layout:
		var lbl := str(cell_spec[0])
		var dir_key := str(cell_spec[1])
		if lbl.is_empty():
			var spacer := Control.new()
			spacer.mouse_filter = Control.MOUSE_FILTER_IGNORE
			_mobile_dpad_grid.add_child(spacer)
			_mobile_dpad_cells.append(spacer)
		elif dir_key == "center":
			var pad := ColorRect.new()
			pad.name = "TouchJoystickCenter"
			pad.color = Color(0.14, 0.22, 0.30, 0.75)
			pad.gui_input.connect(_on_touch_joystick_gui_input)
			_mobile_dpad_grid.add_child(pad)
			_mobile_dpad_cells.append(pad)
		else:
			var dbtn := _make_chip_button(lbl, "TouchDir_%s" % dir_key, COL_CYAN, false)
			dbtn.button_down.connect(func() -> void: _touch_dpad_held[dir_key] = true)
			dbtn.button_up.connect(func() -> void: _touch_dpad_held[dir_key] = false)
			_mobile_dpad_grid.add_child(dbtn)
			_mobile_dpad_cells.append(dbtn)
			_mobile_dpad_buttons.append(dbtn)

	# Right Action Pad (Lift Up/Down, Gate Toggle, Camera Switch, Pause)
	_mobile_act_panel = PanelContainer.new()
	_mobile_act_panel.name = "MobileActionPanel"
	_mobile_act_panel.anchor_left = 1.0
	_mobile_act_panel.anchor_right = 1.0
	_mobile_act_panel.anchor_top = 1.0
	_mobile_act_panel.anchor_bottom = 1.0
	_mobile_act_panel.mouse_filter = Control.MOUSE_FILTER_STOP
	_mobile_act_panel.add_theme_stylebox_override("panel", _make_panel_style(Color(0.06, 0.09, 0.13, 0.72), COL_BORDER, 14, 1, 8, 8))
	_mobile_touch_hud.add_child(_mobile_act_panel)

	_mobile_act_grid = GridContainer.new()
	_mobile_act_grid.columns = 2
	_mobile_act_panel.add_child(_mobile_act_grid)

	_mobile_act_buttons.clear()
	var btn_lift_up := _make_chip_button("Lift Up", "TouchLiftUpBtn", COL_EMERALD, false)
	btn_lift_up.button_down.connect(func() -> void: _touch_lift_dir = 1)
	btn_lift_up.button_up.connect(func() -> void:
		if _touch_lift_dir == 1:
			_touch_lift_dir = 0
	)
	_mobile_act_grid.add_child(btn_lift_up)
	_mobile_act_buttons.append(btn_lift_up)

	var btn_lift_dn := _make_chip_button("Lift Dn", "TouchLiftDnBtn", COL_AMBER, false)
	btn_lift_dn.button_down.connect(func() -> void: _touch_lift_dir = -1)
	btn_lift_dn.button_up.connect(func() -> void:
		if _touch_lift_dir == -1:
			_touch_lift_dir = 0
	)
	_mobile_act_grid.add_child(btn_lift_dn)
	_mobile_act_buttons.append(btn_lift_dn)

	var btn_gate := _make_chip_button("Gate", "TouchGateBtn", COL_CYAN, false)
	btn_gate.pressed.connect(func() -> void: _touch_gate_toggle_queued = true)
	_mobile_act_grid.add_child(btn_gate)
	_mobile_act_buttons.append(btn_gate)

	var btn_cam := _make_chip_button("Cam", "TouchCamBtn", COL_BORDER, false)
	btn_cam.pressed.connect(_on_mobile_cycle_camera)
	_mobile_act_grid.add_child(btn_cam)
	_mobile_act_buttons.append(btn_cam)

	_mobile_btn_pause = _make_chip_button("Pause", "TouchPauseBtn", COL_AMBER, false)
	_mobile_btn_pause.pressed.connect(func() -> void:
		_call_main("set_paused", [not bool(_last_diag.get("paused", false))])
	)
	_mobile_act_grid.add_child(_mobile_btn_pause)
	_mobile_act_buttons.append(_mobile_btn_pause)

	_mobile_btn_help = _make_chip_button("? Help", "TouchHelpBtn", COL_CYAN, false)
	_mobile_btn_help.pressed.connect(func() -> void: toggle_help_modal())
	_mobile_act_grid.add_child(_mobile_btn_help)
	_mobile_act_buttons.append(_mobile_btn_help)


# ==============================================================================
# Refresh Methods
# ==============================================================================

func _refresh_top_bar(diag: Dictionary) -> void:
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
	if _lbl_top_status != null:
		if _compact_top_bar:
			var short_wid := wid.trim_prefix("world-").replace("-adv-align", "").replace("-adv-", "-").replace("-align", "")
			var short_phase := phase_disp.replace("WAIT_START", "READY")
			_lbl_top_status.text = "%s | %.1fs | %s | L%d | %d/390%s" % [
				short_wid, t_s, short_phase, laps, total_pts, " [P]" if bool(diag.get("paused", false)) else ""
			]
		else:
			_lbl_top_status.text = "%s%s (%s) | t=%.1fs | %s | L%d/3 | Box #%d | %d/390 pts | W:%d V:%d | EKF %.2fin%s%s%s" % [
				wid, exp_tag, preset_short, t_s, phase_disp, laps, box_num, total_pts, w_laps, v_laps, rms, recov_tag, recov_active_tag, pause_tag
			]
	if phase != _last_hud_phase:
		if phase == "WAIT_START" and (_last_hud_phase in ["DONE", "STOPPED"]):
			show_toast("", false)
		_last_hud_phase = phase
	if _btn_top_pause != null:
		var paused := bool(diag.get("paused", false))
		_btn_top_pause.text = "Resume" if paused else "Pause"
		_style_chip_button(_btn_top_pause, COL_RED if paused else COL_AMBER, paused)
	if _btn_top_speed != null:
		var top_spd := float(diag.get("sim_speed", 1.0))
		_btn_top_speed.text = ("%.1fx" % top_spd) if top_spd < 1.0 else ("%dx" % int(roundf(top_spd)))
		var boosted := not is_equal_approx(top_spd, 1.0)
		_style_chip_button(_btn_top_speed, COL_CYAN if boosted else COL_BORDER, boosted)
	if _btn_top_camera != null:
		var top_cam := str(diag.get("camera_mode", "orbit"))
		var cam_short := "Orbit"
		match top_cam:
			"chase":
				cam_short = "Chase"
			"onboard":
				cam_short = "FPV"
			"walk":
				cam_short = "Walk"
		_btn_top_camera.text = "Cam: %s" % cam_short
		_style_chip_button(_btn_top_camera, COL_CYAN if top_cam != "orbit" else COL_BORDER, false)

	var gates: Dictionary = diag.get("gates", {})
	var box_pass := bool(gates.get("sizing_box_pass", true))
	var gap_pass := bool(gates.get("motor_gap_pass", false))
	if _lbl_gate_10in_top != null:
		_lbl_gate_10in_top.text = "10in:%s" % ("PASS" if box_pass else "FAIL")
		_lbl_gate_10in_top.add_theme_color_override("font_color", COL_EMERALD if box_pass else COL_RED)
	if _lbl_gate_gap_top != null:
		_lbl_gate_gap_top.text = "Gap:%s" % ("PASS" if gap_pass else "FAIL")
		_lbl_gate_gap_top.add_theme_color_override("font_color", COL_EMERALD if gap_pass else COL_RED)


func _refresh_world_tab(diag: Dictionary) -> void:
	var wid := str(diag.get("world_id", ""))
	if _world_opt != null and _world_ids.has(wid):
		_world_opt.select(_world_ids.find(wid))

	var is_exp := bool(diag.get("experimental_placeholder", false))
	if _placeholder_banner != null:
		_placeholder_banner.visible = is_exp
	if _placeholder_label != null and is_exp:
		var reason := str(diag.get("placeholder_reason", "")).strip_edges()
		if reason.is_empty():
			reason = "Experimental placeholder — not an organizer ruling"
		_placeholder_label.text = "EXPERIMENTAL PLACEHOLDER — NOT AN ORGANIZER RULING\n%s" % reason

	var dvar := str(diag.get("divider_variant", "cad_1x1"))
	if _divider_opt != null and _divider_ids.has(dvar):
		_divider_opt.select(_divider_ids.find(dvar))
	if _wall_opt != null:
		_wall_opt.select(1 if absf(float(diag.get("wall_thickness_in", 1.0)) - 0.75) < 0.05 else 0)
	var opreset := str(diag.get("obstacle_preset", "single_plush"))
	if _obstacle_opt != null and _obstacle_preset_ids.has(opreset):
		_obstacle_opt.select(_obstacle_preset_ids.find(opreset))
	var world_sig := "%s|%d|%s|%.3f|%s" % [wid, int(diag.get("seed", 100)), dvar, float(diag.get("wall_thickness_in", 1.0)), opreset]
	if _seed_spin != null and world_sig != _last_synced_world_sig:
		_last_synced_world_sig = world_sig
		var seed_le := _seed_spin.get_line_edit()
		if seed_le == null or not seed_le.has_focus():
			_set_spin_if_diff(_seed_spin, float(diag.get("seed", 100)))
	if _seed_split_lbl != null:
		_seed_split_lbl.text = "Split: %s" % str(diag.get("seed_split", "eval"))

	var cmode := str(diag.get("controller_mode", "classical"))
	if _ctrl_opt != null and _ctrl_ids.has(cmode):
		_ctrl_opt.select(_ctrl_ids.find(cmode))
	var hnp := str(diag.get("hardware_noise_profile", "nominal"))
	if _hw_noise_opt != null and _hw_noise_ids.has(hnp):
		_hw_noise_opt.select(_hw_noise_ids.find(hnp))
	if _lbl_hw_noise_info != null:
		var hnr: Dictionary = diag.get("hardware_noise_realized", {}) as Dictionary
		if hnp == "nominal" or bool(hnr.get("is_nominal", true)):
			_lbl_hw_noise_info.text = "Noise: nominal (clean 120 Hz baseline, zero sag/bias/dropout)."
			_lbl_hw_noise_info.add_theme_color_override("font_color", COL_MUTED)
		else:
			_lbl_hw_noise_info.text = (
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
			_lbl_hw_noise_info.add_theme_color_override("font_color", COL_AMBER)
	if _chk_physical_exchange != null:
		_chk_physical_exchange.button_pressed = bool(diag.get("physical_exchange", true))
	if _chk_movable_plush != null:
		_chk_movable_plush.button_pressed = bool(diag.get("movable_plush", true))

	var paused := bool(diag.get("paused", false))
	var spd := float(diag.get("sim_speed", 1.0))
	if _btn_pause_world != null:
		_btn_pause_world.text = "Resume" if paused else "Pause"
		_style_chip_button(_btn_pause_world, COL_RED if paused else COL_AMBER, paused)
	for sp in _speed_buttons.keys():
		var sbtn := _speed_buttons[sp] as Button
		if sbtn != null:
			var act := (not paused) and is_equal_approx(float(sp), spd)
			_style_chip_button(sbtn, COL_CYAN if act else COL_BORDER, act)
	if _btn_start_flag != null:
		var up := bool(diag.get("start_flag_up", false))
		_btn_start_flag.text = "Flag: UP" if up else "Flag: DOWN"
		_style_chip_button(_btn_start_flag, COL_EMERALD if up else COL_BORDER, up)

	var cam_m := str(diag.get("camera_mode", "orbit"))
	for cid in _cam_buttons.keys():
		var cbtn := _cam_buttons[cid] as Button
		if cbtn != null:
			_style_chip_button(cbtn, COL_CYAN if str(cid) == cam_m else COL_BORDER, str(cid) == cam_m)
	if _btn_walk_persp != null:
		_btn_walk_persp.disabled = (cam_m != "walk")
		_btn_walk_persp.text = "V: 3P" if str(diag.get("walk_perspective", "first_person")) == "third_person" else "V: 1P"
	if _btn_pip_fpv != null:
		var pip_on := bool(diag.get("pip_fpv_enabled", false))
		_btn_pip_fpv.text = "PiP FPV: ON" if pip_on else "PiP FPV (I)"
		_style_chip_button(_btn_pip_fpv, COL_CYAN if pip_on else COL_BORDER, pip_on)
	if _btn_minimap_toggle != null:
		var mm_on := bool(diag.get("minimap_enabled", false))
		_btn_minimap_toggle.text = "Minimap: ON" if mm_on else "Minimap (M)"
		_style_chip_button(_btn_minimap_toggle, COL_EMERALD if mm_on else COL_BORDER, mm_on)
	if _btn_replay_toggle != null:
		var rep_on := bool(diag.get("replay_active", false))
		var rsum_w: Dictionary = diag.get("replay_summary", {}) as Dictionary
		var c_w := int(rsum_w.get("contact_event_count", 0))
		_btn_replay_toggle.text = ("Exit Replay" if rep_on else ("Replay (%d hit)" % c_w if c_w > 0 else "Replay"))
		_style_chip_button(_btn_replay_toggle, COL_AMBER if rep_on else COL_BORDER, rep_on)

	var ov: Dictionary = diag.get("overlay_flags", {})
	for oid in _overlay_checks.keys():
		var ochk := _overlay_checks[oid] as CheckBox
		if ochk != null and ov.has(oid):
			ochk.button_pressed = bool(ov[oid])

	var vtier := str(diag.get("visual_tier", "tier1"))
	for tid in _tier_buttons.keys():
		_style_chip_button(_tier_buttons[tid], COL_CYAN if str(tid) == vtier else COL_BORDER, str(tid) == vtier)
	var qpre := str(diag.get("quality_preset", "medium"))
	for qid in _quality_buttons.keys():
		_style_chip_button(_quality_buttons[qid], COL_CYAN if str(qid) == qpre else COL_BORDER, str(qid) == qpre)
	var ovp := str(diag.get("orbit_viewpoint", "overview"))
	var in_orbit := str(diag.get("camera_mode", "orbit")) == "orbit"
	for vpid in _viewpoint_buttons.keys():
		var active_vp := in_orbit and str(vpid) == ovp
		_style_chip_button(_viewpoint_buttons[vpid], COL_CYAN if active_vp else COL_BORDER, active_vp)
	var lmood := str(diag.get("lighting_mood", "studio_bright"))
	for lmid in _lighting_buttons.keys():
		_style_chip_button(_lighting_buttons[lmid], COL_AMBER if str(lmid) == lmood else COL_BORDER, str(lmid) == lmood)

	var cr_ret: Dictionary = diag.get("camera_read", {}) if (diag.get("camera_read", {}) is Dictionary) else {}
	var spd_ret := float((diag.get("robot_state", {}) as Dictionary).get("v_in_s", 0.0))
	var sim_t_ret := float(diag.get("sim_time_s", 0.0))
	if _pip_reticle_overlay != null:
		_pip_reticle_overlay.update_reticle(cr_ret, sim_t_ret, spd_ret)
	if _onboard_reticle_overlay != null:
		var show_onboard_ret := str(diag.get("camera_mode", "orbit")) == "onboard"
		_onboard_reticle_overlay.visible = show_onboard_ret
		if show_onboard_ret:
			_onboard_reticle_overlay.update_reticle(cr_ret, sim_t_ret, spd_ret)

	if _lbl_score_breakdown != null:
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
		_lbl_score_breakdown.text = (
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

	if _lbl_ekf_errors != null:
		var ee: Dictionary = diag.get("ekf_errors", {})
		_lbl_ekf_errors.text = (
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
	if _btn_toggle_ref_ghost != null:
		_btn_toggle_ref_ghost.disabled = not rg_pinned
		_btn_toggle_ref_ghost.text = "Overlay: ON" if rg_vis else "Overlay: OFF"
		_style_chip_button(_btn_toggle_ref_ghost, COL_AMBER if rg_vis else COL_BORDER, rg_vis)
	if _btn_clear_ref_ghost != null:
		_btn_clear_ref_ghost.disabled = not rg_pinned
	if _lbl_ref_ghost_delta != null:
		if not rg_pinned or not bool(rg_cmp.get("pinned", false)):
			_lbl_ref_ghost_delta.text = "No reference ghost pinned (OFF at boot). Complete, run, or import a replay and click Pin Ref Ghost to overlay & track split-deltas."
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
			_lbl_ref_ghost_delta.text = (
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

	if _lbl_run_history != null:
		var raw_hist: Variant = diag.get("run_history", [])
		var hist: Array = (raw_hist as Array) if (raw_hist is Array) else []
		if hist.is_empty():
			_lbl_run_history.text = "Complete or stop a match to log runs here for side-by-side comparison across controllers, parts, and seeds."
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
			_lbl_run_history.text = "\n".join(rows)

	if _telemetry_chart != null:
		var rstate: Dictionary = diag.get("robot_state", {})
		var ekf_e: Dictionary = diag.get("ekf_errors", {})
		var sim_t_v := float(diag.get("sim_time_s", 0.0))
		if bool(diag.get("replay_active", false)):
			var rf_d: Dictionary = diag.get("replay_frame", {})
			if not rf_d.is_empty():
				sim_t_v = float(rf_d.get("t_s", sim_t_v))
		_telemetry_chart.push_sample(
			sim_t_v,
			float(rstate.get("v_in_s", 0.0)),
			float(rstate.get("bus_v", 12.0)),
			float(rstate.get("slip_ratio", 0.0)),
			float(ekf_e.get("pos_err_in", 0.0))
		)

	if _batch_status_lbl != null and _batch_progress != null and _batch_summary_lbl != null:
		var bs_raw: Variant = diag.get("batch_sweep", {})
		var bs: Dictionary = (bs_raw as Dictionary) if (bs_raw is Dictionary) else {}
		var bd_raw: Variant = diag.get("batch_duel", {})
		var bd: Dictionary = (bd_raw as Dictionary) if (bd_raw is Dictionary) else {}
		var is_duel := bool(bd.get("is_duel", false))
		var b_active := bool(bs.get("active", false))
		var b_comp := int(bs.get("completed", 0))
		var b_tot := int(bs.get("total", 0))
		_batch_progress.value = (float(bd.get("progress_frac", 0.0)) if is_duel else float(bs.get("progress_frac", 0.0))) * 100.0
		if _batch_cancel_btn != null:
			_batch_cancel_btn.visible = b_active
		if is_duel:
			var cp := int(bd.get("completed_pairs", 0))
			var tp := int(bd.get("total_pairs", 0))
			var ca := str(bd.get("controller_a", "A"))
			var cb := str(bd.get("controller_b", "B"))
			if b_active:
				_batch_status_lbl.text = "Duel %d/%d CRN pairs: %s vs %s..." % [cp, tp, ca, cb]
				_batch_status_lbl.add_theme_color_override("font_color", COL_CYAN)
			elif cp > 0:
				_batch_status_lbl.text = "Duel (%d/%d): %.1f vs %.1f (%+.1f) · W/T/L %d/%d/%d" % [
					cp, tp,
					float(bd.get("mean_a", 0.0)),
					float(bd.get("mean_b", 0.0)),
					float(bd.get("delta_mean", 0.0)),
					int(bd.get("wins_b", 0)),
					int(bd.get("ties", 0)),
					int(bd.get("losses_b", 0)),
				]
				_batch_status_lbl.add_theme_color_override("font_color", COL_EMERALD)
			var p_arr: Array = bd.get("pairs", [])
			if p_arr.is_empty():
				_batch_summary_lbl.text = "Running paired CRN duel (20 Hz synthetic surrogate)..."
			else:
				var dchips: Array[String] = []
				for item in p_arr:
					if item is Dictionary:
						var pd := item as Dictionary
						dchips.append("#%d:%d/%d(%+d)" % [int(pd.get("seed", 0)), int(pd.get("pts_a", 0)), int(pd.get("pts_b", 0)), int(pd.get("delta_pts", 0))])
				_batch_summary_lbl.text = (
					"A=%s (%.1fs, 390:%d) vs B=%s (%.1fs, 390:%d) [20 Hz CRN]\n%s" % [
						ca, float(bd.get("avg_time_a", 0.0)), int(bd.get("perfect_a", 0)),
						cb, float(bd.get("avg_time_b", 0.0)), int(bd.get("perfect_b", 0)),
						"  ".join(dchips),
					]
				)
		elif b_active:
			_batch_status_lbl.text = "Running %s: %d/%d seeds (%s · %s)..." % [
				str(bs.get("label", "Sweep")),
				b_comp,
				b_tot,
				str(bs.get("controller_mode", "")),
				str(bs.get("noise_profile", "nominal")),
			]
			_batch_status_lbl.add_theme_color_override("font_color", COL_CYAN)
		elif b_comp > 0:
			var sm: Dictionary = bs.get("summary", {})
			_batch_status_lbl.text = "Done %s (%d/%d): Mean %.1f/390 · Med %.1f · wc=0 %d/%d · 390 %d/%d" % [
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
			_batch_status_lbl.add_theme_color_override("font_color", COL_EMERALD)
		else:
			_batch_status_lbl.text = "Idle — pick a preset to sweep current robot & controller across eval seeds."
			_batch_status_lbl.add_theme_color_override("font_color", COL_MUTED)

		if not is_duel:
			var b_res: Array = bs.get("results", [])
			if b_res.is_empty():
				_batch_summary_lbl.text = "No sweep results yet. Fast 20 Hz browser surrogate (use benchmark_suite.py for 120 Hz 3D Jolt)."
			else:
				var chips: Array[String] = []
				for item in b_res:
					if item is Dictionary:
						var rd := item as Dictionary
						chips.append("#%d:%d" % [int(rd.get("seed", 0)), int(rd.get("total_pts", 0))])
				var sm2: Dictionary = bs.get("summary", {})
				_batch_summary_lbl.text = (
					"DONE %d/%d | Avg %.1fs | Min %d / Max %d | Contacts %d (20 Hz synthetic)\n%s" % [
						int(sm2.get("done", 0)),
						b_comp,
						float(sm2.get("avg_time_s", 0.0)),
						int(sm2.get("min_pts", 0)),
						int(sm2.get("max_pts", 0)),
						int(bs.get("contact_count", 0)),
						"  ".join(chips),
					]
				)


func _refresh_parts_tab(diag: Dictionary) -> void:
	var rc: Dictionary = diag.get("robot_config", {})
	var gates: Dictionary = diag.get("gates", {})
	if rc.is_empty():
		return

	var box_pass := bool(gates.get("sizing_box_pass", true))
	var ow := float(gates.get("overall_width_in", 10.0))
	var ol := float(gates.get("overall_length_in", 10.0))
	var oh := float(gates.get("overall_height_in", 8.2))
	if _badge_sizing_box != null and _lbl_sizing_box != null:
		_apply_gate_badge_style(_badge_sizing_box, _lbl_sizing_box, box_pass)
		_lbl_sizing_box.text = "10 in Sizing Box: %s\n%.2f x %.2f x %.2f in" % ["PASS" if box_pass else "FAIL", ow, ol, oh]

	var gap_mm := float(gates.get("motor_gap_mm", 0.0))
	var gap_pass := bool(gates.get("motor_gap_pass", false))
	if _badge_motor_gap != null and _lbl_motor_gap != null:
		_apply_gate_badge_style(_badge_motor_gap, _lbl_motor_gap, gap_pass)
		_lbl_motor_gap.text = "8 mm Motor Gap: %s\n%.2f mm (req >= 8.00 mm)" % ["PASS" if gap_pass else "FAIL", gap_mm]
	if _btn_auto_fix_motor_gap != null:
		_btn_auto_fix_motor_gap.visible = not gap_pass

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
	for pid in _quick_profile_buttons.keys():
		var pbtn := _quick_profile_buttons[pid] as Button
		if pbtn != null:
			var is_act := (str(pid) == active_prof)
			_style_chip_button(pbtn, COL_CYAN if is_act else COL_BORDER, is_act)

	var robot_sig := str(diag.get("robot_config_sha256", ""))
	if robot_sig.is_empty():
		robot_sig = JSON.stringify(rc)
	if robot_sig != _last_synced_robot_sig:
		_last_synced_robot_sig = robot_sig
		_select_option_by_id(_chassis_opt, _chassis_ids, str(rc.get("chassis_id", "square_10in")))
		_set_spin_if_diff(_chassis_w_spin, float(rc.get("chassis_width_in", 10.0)))
		_set_spin_if_diff(_chassis_l_spin, float(rc.get("chassis_length_in", 10.0)))
		_set_spin_if_diff(_chassis_mass_spin, float(rc.get("chassis_mass_kg", 0.32)))

		_select_option_by_id(_motor_opt, _motor_ids, str(rc.get("motor_id", "pololu_4754_70to1")))
		_select_option_by_id(_wheel_opt, _wheel_ids, str(rc.get("wheel_id", "80mm_rubber")))
		_set_spin_if_diff(_wheel_d_spin, float(rc.get("wheel_diameter_mm", 80.0)))
		_set_spin_if_diff(_track_spin, float(rc.get("track_mm", 190.0)))
		_set_spin_if_diff(_mu_spin, float(rc.get("surface_mu", 0.35)))

		_select_option_by_id(_mech_opt, _mech_ids, str(rc.get("mechanism_id", "fork_and_54mm_gate")))
		_select_option_by_id(_sensor_opt, _sensor_ids, str(rc.get("sensor_suite_id", "tof_5ray_plus_cam")))

	if _lbl_motor_spec != null:
		_lbl_motor_spec.text = "%s | %.0fV | %.0f RPM | %.1f kg*cm stall | %.0fg | %.0fDx%.0fL mm (%.0fx%.0fmm D-shaft, %d CPR)" % [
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

	if _lbl_parts_envelope != null:
		_lbl_parts_envelope.text = (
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

	var rc_sha_now := str(diag.get("robot_config_sha256", ""))
	if _spin_bench_wheel_dia != null and (not _bench_cal_dirty or rc_sha_now != _last_bench_rc_sha):
		_last_bench_rc_sha = rc_sha_now
		_bench_cal_dirty = false
		_spin_bench_wheel_dia.set_value_no_signal(float(rc.get("wheel_diameter_mm", 80.0)))
		_spin_bench_track.set_value_no_signal(float(rc.get("track_mm", 190.0)))
		_spin_bench_motor_rpm.set_value_no_signal(float(rc.get("motor_no_load_rpm", 150.0)))
		_spin_bench_bus_v.set_value_no_signal(float(rc.get("source_voltage_v", 12.0)))
		_spin_bench_mu.set_value_no_signal(float(rc.get("surface_mu", 0.35)))
		_spin_bench_mass.set_value_no_signal(float(rc.get("chassis_mass_kg", 0.45)))


func _refresh_assembly_tab(diag: Dictionary) -> void:
	var exp_f := float(diag.get("exploded_factor", 0.0))
	if _exploded_slider != null and not is_equal_approx(_exploded_slider.value, exp_f):
		_exploded_slider.value = exp_f
	if _lbl_exploded_val != null:
		_lbl_exploded_val.text = "%d%%" % int(roundf(exp_f * 100.0))
	if _btn_exploded_play != null:
		_btn_exploded_play.text = "Pause Anim" if _exploded_anim_playing else ("Assemble" if exp_f >= 0.5 else "Explode Play")
	if _chk_assembly_sizing_box != null:
		_chk_assembly_sizing_box.button_pressed = bool(diag.get("sizing_box_visible", false))

	var rc: Dictionary = diag.get("robot_config", {})
	var gates: Dictionary = diag.get("gates", {})
	if _deck_blueprint_panel != null:
		if _main != null and _main.has_method("get_robot_config"):
			_deck_blueprint_panel.update_from_config(_main.call("get_robot_config") as RobotConfig)
		elif not rc.is_empty():
			_deck_blueprint_panel.update_from_dict(rc, _catalog)
		_sync_blueprint_toolbar_state()
	if _lbl_bom_table != null and not rc.is_empty():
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
			mech_line = "x1 Compliant Roller Scoop | %.0f mm intake | %.2f kg [open_source_parametric]" % [
				float(rc.get("intake_width_mm", 152.0)), float(rc.get("mechanism_mass_kg", 0.32))
			]
		elif mech_id == "none_race_only":
			mech_line = "None (Race-Only Configuration) | 0.00 kg [open_source_parametric]"

		_lbl_bom_table.text = (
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
			"PASS" if bool(gates.get("sizing_box_pass", true)) else "FAIL",
		]


func _sync_blueprint_toolbar_state() -> void:
	if _deck_blueprint_panel == null:
		return
	var bp := _deck_blueprint_panel.get_blueprint_summary()
	var m_on := bool(bp.get("measure_mode", false))
	var ws_on := bool(bp.get("show_wheel_sweep", true))
	var mb_on := bool(bp.get("show_motor_bodies", false))
	var sb_on := bool(bp.get("show_sizing_box", false))
	var meas: Dictionary = bp.get("measurement", {}) as Dictionary if (bp.get("measurement", null) is Dictionary) else {}
	var tol: Dictionary = bp.get("tolerance_checks", {}) as Dictionary if (bp.get("tolerance_checks", null) is Dictionary) else {}
	if _btn_bp_measure != null:
		_btn_bp_measure.text = "Measure: ON" if m_on else "Measure (mm)"
		_style_chip_button(_btn_bp_measure, COL_AMBER if m_on else COL_BORDER, m_on)
	if _btn_bp_wheel_sweep != null:
		_style_chip_button(_btn_bp_wheel_sweep, COL_CYAN if ws_on else COL_BORDER, ws_on)
	if _btn_bp_motor_bodies != null:
		_style_chip_button(_btn_bp_motor_bodies, COL_CYAN if mb_on else COL_BORDER, mb_on)
	if _btn_bp_sizing_box != null:
		_style_chip_button(_btn_bp_sizing_box, COL_EMERALD if sb_on else COL_BORDER, sb_on)
	if _btn_bp_clear_meas != null:
		_btn_bp_clear_meas.disabled = not bool(meas.get("has_a", false))
	if _lbl_bp_tolerance != null:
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
		_lbl_bp_tolerance.text = "%sTol %s: Edge %.1fmm | Hole %.1fmm | Slot %.1fmm | Gap %.1fmm | Box Margin %+.1fmm (synthetic template)" % [
			meas_prefix,
			tol_stat,
			float(tol.get("edge_ligament_mm", 0.0)),
			float(tol.get("hole_ligament_mm", 0.0)),
			float(tol.get("wheel_slot_clearance_mm", 0.0)),
			float(tol.get("motor_gap_mm", 0.0)),
			float(tol.get("sizing_box_margin_mm", 0.0)),
		]
		_lbl_bp_tolerance.add_theme_color_override("font_color", COL_EMERALD if tol_stat == "PASS" else COL_AMBER)


func _refresh_build_tab(diag: Dictionary) -> void:
	if _chk_build_active != null:
		_chk_build_active.button_pressed = bool(diag.get("build_mode_active", false))

	var skind := _build_mode.get_selected_kind() if _build_mode != null else str(diag.get("build_selected_kind", "plush_guide"))
	for k in _build_kind_buttons.keys():
		var btn := _build_kind_buttons[k] as Button
		if btn != null:
			_style_chip_button(btn, COL_CYAN if str(k) == skind else COL_BORDER, str(k) == skind)

	if _chk_build_snap != null and _build_mode != null:
		_chk_build_snap.button_pressed = _build_mode.is_rotation_snap_enabled()
	if _btn_build_undo != null:
		var ucnt := _build_mode.get_undo_count() if _build_mode != null else int(diag.get("build_undo_count", 0))
		_btn_build_undo.disabled = (ucnt <= 0)
		_btn_build_undo.text = ("Undo (%d)" % ucnt) if ucnt > 0 else "Undo"
		_style_chip_button(_btn_build_undo, COL_CYAN if ucnt > 0 else COL_BORDER, false)
	if _btn_build_redo != null:
		var rcnt := _build_mode.get_redo_count() if _build_mode != null else int(diag.get("build_redo_count", 0))
		_btn_build_redo.disabled = (rcnt <= 0)
		_btn_build_redo.text = ("Redo (%d)" % rcnt) if rcnt > 0 else "Redo"
		_style_chip_button(_btn_build_redo, COL_EMERALD if rcnt > 0 else COL_BORDER, false)

	if _lbl_build_selected != null:
		var sel: Dictionary = _build_mode.get_selected_item() if _build_mode != null else {}
		if sel.is_empty():
			_lbl_build_selected.text = "Selected: none (click an arena item or place one above)"
			_last_synced_build_item_sig = ""
		else:
			var sel_id := str(sel.get("id", ""))
			var sel_len := float(sel.get("length_in", 0.0))
			var sel_wid := float(sel.get("width_in", 0.0))
			_lbl_build_selected.text = "Selected: %s [%s]\nCenter: (%.2f, %.2f) in | Yaw: %.1f deg | Size: %.2f x %.2f in" % [
				sel_id,
				str(sel.get("kind", "")),
				float(sel.get("cx_in", 0.0)),
				float(sel.get("cy_in", 0.0)),
				rad_to_deg(float(sel.get("yaw_rad", 0.0))),
				sel_len,
				sel_wid,
			]
			var build_sig := "%s|%.4f|%.4f" % [sel_id, sel_len, sel_wid]
			if build_sig != _last_synced_build_item_sig:
				_last_synced_build_item_sig = build_sig
				_set_spin_if_diff(_build_size_l_spin, sel_len)
				_set_spin_if_diff(_build_size_w_spin, sel_wid)

	if _lbl_build_warnings != null:
		var warns: Array = _build_mode.get_clearance_warnings() if _build_mode != null else diag.get("clearance_warnings", [])
		if warns.is_empty():
			_lbl_build_warnings.text = "Corridor Clearances: OK (no tight-corridor squeeze warnings)."
		else:
			var lines: PackedStringArray = ["Clearance Warnings (%d):" % warns.size()]
			for w in warns:
				if w is Dictionary:
					lines.append("• %s" % str((w as Dictionary).get("message", "")))
			_lbl_build_warnings.text = "\n".join(lines)


func _refresh_soft_contact_slot(diag: Dictionary) -> void:
	var sc: Dictionary = diag.get("soft_contact_state", {})
	var mp: Dictionary = sc.get("robot_params", diag.get("mujoco_params", {}))
	var bench_id := str(sc.get("bench_id", "tire_acquisition_bench"))
	var backend := str(sc.get("backend", "analytical_fallback"))
	var pref_backend := str(sc.get("preferred_backend", backend))

	if _soft_bench_opt != null:
		for i in range(SOFT_BENCH_DEFS.size()):
			if str(SOFT_BENCH_DEFS[i]["id"]) == bench_id:
				if _soft_bench_opt.selected != i:
					_soft_bench_opt.select(i)
				break

	if _soft_backend_opt != null:
		for i in range(SOFT_BACKEND_DEFS.size()):
			if str(SOFT_BACKEND_DEFS[i]["id"]) == pref_backend:
				if _soft_backend_opt.selected != i:
					_soft_backend_opt.select(i)
				break

	if _soft_sidecar_edit != null and not _soft_sidecar_edit.has_focus():
		var surl := str(sc.get("sidecar_url", SoftContactSolverAdapter.DEFAULT_SIDECAR_URL))
		if _soft_sidecar_edit.text != surl:
			_soft_sidecar_edit.text = surl

	var mu_sig := "%s|%.4f" % [str(diag.get("robot_config_sha256", "")), float(mp.get("surface_mu", 0.35))] if mp.has("surface_mu") else ""
	var cmd_init: Dictionary = sc.get("current_cmd", {})
	if bench_id != _last_synced_soft_bench_id:
		_last_synced_soft_bench_id = bench_id
		_last_synced_soft_mu_sig = mu_sig
		_apply_soft_cmd_to_controls(cmd_init)
	elif not mu_sig.is_empty() and mu_sig != _last_synced_soft_mu_sig:
		_last_synced_soft_mu_sig = mu_sig
		if cmd_init.has("surface_mu"):
			_apply_soft_cmd_to_controls({"surface_mu": float(cmd_init["surface_mu"])})

	var hazards: Array = sc.get("active_hazards", [])
	if _soft_hazard_banner != null and _soft_hazard_lbl != null:
		_soft_hazard_banner.visible = not hazards.is_empty()
		if not hazards.is_empty():
			var haz_names: PackedStringArray = []
			for h in hazards:
				haz_names.append(str(h))
			_soft_hazard_lbl.text = "HAZARD FIRED: %s (peak=%.2f N, comp=%.2f mm, disp=%.2f mm)" % [
				", ".join(haz_names),
				float(sc.get("peak_force_n", 0.0)),
				float(sc.get("compression_mm", 0.0)),
				float(sc.get("displacement_mm", 0.0)),
			]

	if _soft_contact_viz != null:
		_soft_contact_viz.update_soft_state(sc)

	if _soft_readout_lbl != null:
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
		_soft_readout_lbl.text = (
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

	if _soft_contact_placeholder_lbl != null:
		var xml_sha := str(sc.get("xml_sha256", ""))
		var sha_short := xml_sha.substr(0, 12) if xml_sha.length() > 12 else xml_sha
		_soft_contact_placeholder_lbl.text = (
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


func _collect_soft_cmd_from_controls() -> Dictionary:
	var cmd := {}
	for key in _soft_cmd_spins.keys():
		var sb := _soft_cmd_spins[key] as SpinBox
		if sb != null:
			sb.apply()
			cmd[str(key)] = sb.value
	if _soft_chk_max_torque != null:
		cmd["max_torque_mode"] = _soft_chk_max_torque.button_pressed
	return cmd


func _apply_soft_cmd_to_controls(cmd: Dictionary) -> void:
	var prev := _syncing_ui
	_syncing_ui = true
	for key in _soft_cmd_spins.keys():
		if not cmd.has(key):
			continue
		var v := float(cmd[key])
		var sb := _soft_cmd_spins[key] as SpinBox
		var sl := _soft_cmd_sliders.get(key, null) as HSlider
		if sb != null:
			sb.set_value_no_signal(v)
		if sl != null:
			sl.set_value_no_signal(clampf(v, sl.min_value, sl.max_value))
	if _soft_chk_max_torque != null and cmd.has("max_torque_mode"):
		_soft_chk_max_torque.set_pressed_no_signal(bool(cmd["max_torque_mode"]))
	_syncing_ui = prev


func _on_soft_bench_selected(idx: int) -> void:
	if _syncing_ui or idx < 0 or idx >= SOFT_BENCH_DEFS.size():
		return
	var bid := str(SOFT_BENCH_DEFS[idx]["id"])
	_last_synced_soft_bench_id = ""
	_last_synced_soft_mu_sig = ""
	if _main != null and _main.has_method("open_soft_contact_bench"):
		_main.call("open_soft_contact_bench", bid)


func _on_soft_backend_selected(idx: int) -> void:
	if _syncing_ui or idx < 0 or idx >= SOFT_BACKEND_DEFS.size():
		return
	var mode := str(SOFT_BACKEND_DEFS[idx]["id"])
	if _main != null and _main.has_method("set_soft_contact_backend"):
		_main.call("set_soft_contact_backend", mode)


func _on_soft_sidecar_apply_pressed() -> void:
	if _soft_sidecar_edit == null or _main == null or not _main.has_method("set_soft_contact_sidecar_url"):
		return
	var res: Dictionary = _main.call("set_soft_contact_sidecar_url", _soft_sidecar_edit.text)
	if bool(res.get("ok", false)):
		show_toast("Loopback sidecar URL updated.", false)
	else:
		show_toast("Rejected non-loopback sidecar URL (%s)." % str(res.get("error", "invalid")), true)


func _on_soft_step_pressed() -> void:
	if _main == null or not _main.has_method("step_soft_contact_bench"):
		return
	var cmd := _collect_soft_cmd_from_controls()
	_main.call("step_soft_contact_bench", cmd, 200)


func _on_soft_nominal_pressed() -> void:
	if _main == null:
		return
	var cur_bench := "tire_acquisition_bench"
	if _soft_bench_opt != null and _soft_bench_opt.selected >= 0 and _soft_bench_opt.selected < SOFT_BENCH_DEFS.size():
		cur_bench = str(SOFT_BENCH_DEFS[_soft_bench_opt.selected]["id"])
	var cmd := {}
	match cur_bench:
		"tire_acquisition_bench":
			cmd = {"lift_force_n": 8.0, "gate_force_n": 4.0, "gate_stroke_mm": 54.0, "lateral_offset_mm": 0.0}
		"plush_obstacle_contact_bench":
			cmd = {"approach_speed_m_s": 0.25, "lateral_offset_mm": 15.0}
		"drivetrain_traction_curb_bench":
			cmd = {"approach_speed_m_s": 0.30, "surface_mu": 0.35, "curb_height_mm": 0.0, "max_torque_mode": false}
	_apply_soft_cmd_to_controls(cmd)
	if _main.has_method("step_soft_contact_bench"):
		_main.call("step_soft_contact_bench", cmd, 200, true)


func _on_soft_overload_pressed() -> void:
	if _main == null:
		return
	var cur_bench := "tire_acquisition_bench"
	if _soft_bench_opt != null and _soft_bench_opt.selected >= 0 and _soft_bench_opt.selected < SOFT_BENCH_DEFS.size():
		cur_bench = str(SOFT_BENCH_DEFS[_soft_bench_opt.selected]["id"])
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
	_apply_soft_cmd_to_controls(cmd)
	if _main.has_method("step_soft_contact_bench"):
		_main.call("step_soft_contact_bench", cmd, substeps, true)


func _on_soft_reset_pressed() -> void:
	if _main == null or not _main.has_method("reset_soft_contact_bench"):
		return
	_last_synced_soft_bench_id = ""
	_last_synced_soft_mu_sig = ""
	_main.call("reset_soft_contact_bench")


func _refresh_save_rl_tab(diag: Dictionary) -> void:
	if _rl_inspector_panel != null:
		var insp_raw: Variant = diag.get("policy_inspection", {})
		if insp_raw is Dictionary:
			_rl_inspector_panel.update_inspection(insp_raw as Dictionary)
	if _cem_status_lbl != null and _cem_progress != null:
		var bc_raw: Variant = diag.get("browser_cem", {})
		var bc: Dictionary = (bc_raw as Dictionary) if (bc_raw is Dictionary) else {}
		var bd_raw: Variant = diag.get("batch_duel", {})
		var bd: Dictionary = (bd_raw as Dictionary) if (bd_raw is Dictionary) else {}
		var bs_raw: Variant = diag.get("batch_sweep", {})
		var bs_active := bool((bs_raw as Dictionary).get("active", false)) if (bs_raw is Dictionary) else false
		var bc_act := bool(bc.get("active", false))
		var bc_fin := bool(bc.get("finished", false))
		var bc_has := bool(bc.get("has_policy", false))
		var bc_hist_raw: Variant = bc.get("history", [])
		var bc_has_gen := (bc_hist_raw is Array) and not (bc_hist_raw as Array).is_empty()
		var bd_act := bool(bd.get("active", false))
		var raw_snaps: Variant = diag.get("browser_cem_snapshots", [])
		var snaps: Array = (raw_snaps as Array) if (raw_snaps is Array) else []
		var sel_id := str(diag.get("selected_cem_snapshot_id", ""))
		var has_selected_snap := (not snaps.is_empty()) and (not sel_id.is_empty())
		_cem_progress.value = float(bc.get("progress_frac", 0.0)) * 100.0
		if _cem_preset_opt != null:
			_cem_preset_opt.disabled = bc_act
			var active_preset := str(bc.get("preset_id", ""))
			var p_match := _cem_preset_ids.find(active_preset)
			if p_match >= 0 and p_match < _cem_preset_opt.item_count and _cem_preset_opt.selected != p_match and bc_act:
				_cem_preset_opt.select(p_match)
		if _cem_cancel_btn != null:
			_cem_cancel_btn.visible = bc_act
		if _cem_train_btn != null:
			_cem_train_btn.disabled = bc_act
		if _cem_load_btn != null:
			_cem_load_btn.disabled = (not bc_has and not has_selected_snap) or bc_act
		if _cem_duel_btn != null:
			_cem_duel_btn.disabled = (not (bc_has and bc_has_gen) and not has_selected_snap) or bc_act or bd_act or bs_active
		if _cem_export_btn != null:
			_cem_export_btn.disabled = (not bc_has and not has_selected_snap) or bc_act
		if bc_act:
			_cem_status_lbl.text = "Training Gen %d/%d · Cand %d/%d (%d/%d evals) · Best %.1f/390..." % [
				int(bc.get("current_generation", 0)) + 1,
				int(bc.get("generations", 4)),
				int(bc.get("current_candidate", 0)) + 1,
				int(bc.get("pop_size", 8)),
				int(bc.get("completed_evals", 0)),
				int(bc.get("total_evals", 1)),
				float(bc.get("best_score", 0.0)),
			]
			_cem_status_lbl.add_theme_color_override("font_color", COL_CYAN)
		elif bc_fin and bc_has:
			_cem_status_lbl.text = "Done (%d gen): Best %.1f/390 (fit %.1f, DONE %d%%) — ready to Load & Duel!" % [
				int(bc.get("generations", 4)),
				float(bc.get("best_score", 0.0)),
				float(bc.get("best_fitness", 0.0)),
				int(roundf(float(bc.get("best_done_rate", 0.0)) * 100.0)),
			]
			_cem_status_lbl.add_theme_color_override("font_color", COL_EMERALD)
		elif bc_has:
			_cem_status_lbl.text = "Paused/Stopped — Best %.1f/390 (fit %.1f) available to Load." % [
				float(bc.get("best_score", 0.0)),
				float(bc.get("best_fitness", 0.0)),
			]
			_cem_status_lbl.add_theme_color_override("font_color", COL_AMBER)
		else:
			_cem_status_lbl.text = "Idle — click Train Custom RL to evolve an ego-symmetric rl-policy/1 live in-browser."
			_cem_status_lbl.add_theme_color_override("font_color", COL_MUTED)
		if _cem_chart_panel != null:
			_cem_chart_panel.update_trainer_state(bc)
		if _cem_duel_lbl != null:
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
				_cem_duel_lbl.text = "Held-Out Duel (%s, 20 Hz): %d/%d unseen pairs complete..." % [
					vs_tag,
					int(bd.get("completed_pairs", 0)),
					int(bd.get("total_pairs", 5)),
				]
				_cem_duel_lbl.add_theme_color_override("font_color", COL_CYAN)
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
				_cem_duel_lbl.text = "Held-Out Eval (%d seeds) [20 Hz]: %s %.1f vs %s %.1f (Δ %+.1f · W/T/L %d/%d/%d)%s" % [
					int(bd.get("completed_pairs", 0)),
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
				_cem_duel_lbl.add_theme_color_override("font_color", COL_EMERALD if d_mean >= 0.0 else COL_AMBER)
			elif (bc_has and bc_has_gen) or has_selected_snap:
				_cem_duel_lbl.text = "Held-out eval seeds 100-104 ready — click Duel vs Classical (100-104)."
				_cem_duel_lbl.add_theme_color_override("font_color", COL_MUTED)
			else:
				_cem_duel_lbl.text = "Held-out A/B eval (100-104): train first to duel vs Classical."
				_cem_duel_lbl.add_theme_color_override("font_color", COL_MUTED)
		if _cem_snapshot_opt != null:
			var new_ids: Array[String] = []
			var sig_parts: PackedStringArray = PackedStringArray()
			for sn_v in snaps:
				if sn_v is Dictionary:
					var sn_d: Dictionary = sn_v as Dictionary
					var pid_s := str(sn_d.get("policy_id", ""))
					var ev_s0: Dictionary = sn_d.get("eval_summary", {}) as Dictionary
					new_ids.append(pid_s)
					sig_parts.append("%s|%.1f|%d|%.1f|%s|%s" % [
						pid_s,
						float(sn_d.get("best_score", 0.0)),
						int(ev_s0.get("completed_pairs", 0)),
						float(ev_s0.get("mean_b", 0.0)),
						"1" if bool(sn_d.get("world_mismatch", false)) else "0",
						"1" if bool(sn_d.get("chassis_mismatch", false)) else "0",
					])
			var snap_sig := ";".join(sig_parts)
			if new_ids != _cem_snapshot_ids or snap_sig != _cem_snapshot_sig or (_cem_snapshot_opt.item_count == 0):
				_cem_snapshot_ids = new_ids
				_cem_snapshot_sig = snap_sig
				_cem_snapshot_opt.clear()
				if snaps.is_empty():
					_cem_snapshot_opt.add_item("(no snapshots yet)")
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
							_cem_snapshot_opt.add_item("%s s%d (%.0f%s)%s" % [
								str(sn.get("preset_id", "cem")),
								int(sn.get("master_seed", 42)),
								float(sn.get("best_score", 0.0)),
								ev_tag,
								mis_tag,
							])
			_cem_snapshot_opt.disabled = snaps.is_empty() or bc_act
			var sel_idx := _cem_snapshot_ids.find(sel_id)
			if sel_idx >= 0 and sel_idx < _cem_snapshot_opt.item_count:
				_cem_snapshot_opt.select(sel_idx)
			if _cem_snap_load_btn != null:
				_cem_snap_load_btn.disabled = snaps.is_empty() or bc_act
			if _cem_snap_duel_btn != null:
				_cem_snap_duel_btn.disabled = snaps.size() < 2 or bc_act or bd_act or bs_active
			if _cem_snapshots_lbl != null:
				if snaps.is_empty():
					_cem_snapshots_lbl.text = "Session snapshots (synthetic 20 Hz): train 1+ presets to switch or duel policies in-browser."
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
							lines_sn.append("%s%s s%d %s train=%.0f%s%s" % [
								mark,
								str(sn.get("preset_id", "cem")),
								int(sn.get("master_seed", 42)),
								str(sn.get("train_seeds", [])),
								float(sn.get("best_score", 0.0)),
								ev_txt,
								mis_s,
							])
					_cem_snapshots_lbl.text = "Snapshots (%d, 20 Hz synthetic): %s" % [snaps.size(), " ; ".join(lines_sn)]
	if _lbl_custom_policy_meta == null:
		return
	var loaded := bool(diag.get("custom_policy_loaded", false))
	if not loaded:
		_lbl_custom_policy_meta.text = "Custom RL: none loaded (rl_single_plush, rl_compact_8_5, rl_v2 & rl_v3_primary built in)"
		_lbl_custom_policy_meta.add_theme_color_override("font_color", COL_MUTED)
	else:
		var meta: Dictionary = diag.get("custom_policy_meta", {})
		_lbl_custom_policy_meta.text = "Custom RL Loaded: %s | World: %s | robot_config_sha256: %s" % [
			str(meta.get("policy_id", "custom_rl")),
			str(meta.get("training_world_id", "")),
			str(meta.get("robot_config_sha256", "")),
		]
		_lbl_custom_policy_meta.add_theme_color_override("font_color", COL_EMERALD)


# ==============================================================================
# UI Signal Callbacks & Helper Methods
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


func _populate_catalog_options() -> void:
	if _catalog == null or not _catalog.is_valid():
		return
	if _world_opt != null:
		_world_opt.clear()
		_world_ids = _catalog.list_world_ids()
		for wid in _world_ids:
			var spec := _catalog.get_world(wid)
			var prefix := "[PLACEHOLDER] " if bool(spec.get("experimental_placeholder", false)) else ""
			_world_opt.add_item("%s%s" % [prefix, wid])
	if _divider_opt != null:
		_divider_opt.clear()
		_divider_ids = RulesetWorld.list_divider_variants(_catalog)
		for dvid in _divider_ids:
			_divider_opt.add_item(str(DIVIDER_LABELS.get(dvid, dvid)))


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


func build_markdown_build_sheet() -> String:
	var rc: Dictionary = _last_diag.get("robot_config", {})
	var gates: Dictionary = _last_diag.get("gates", {})
	var box_pass := bool(gates.get("sizing_box_pass", true))
	var gap_pass := bool(gates.get("motor_gap_pass", false))
	var gap_mm := float(gates.get("motor_gap_mm", 0.0))
	var checked_cnt := 0
	var chk_lines: Array[String] = []
	for i in range(_caliper_checks.size()):
		var cb := _caliper_checks[i]
		var on := cb != null and cb.button_pressed
		if on:
			checked_cnt += 1
		var txt := cb.text if cb != null else CALIPER_CHECKLIST_ITEMS[i]
		chk_lines.append("- [%s] %s" % ["x" if on else " ", txt])
	var bom_txt := _lbl_bom_table.text if _lbl_bom_table != null else ""
	var lines: Array[String] = [
		"# Arena Sim Robot Build Sheet & Pre-Build Caliper Checklist",
		"",
		"> %s" % PROVENANCE_NOTICE,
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
		"- **Config SHA-256:** `%s`" % str(_last_diag.get("robot_config_sha256", "")),
		"",
		"## Open-Source Parametric BOM (Zero Vendor CAD)",
		bom_txt,
		"",
		"## Pre-Build Caliper & Bench Polishing Checklist (%d/%d)" % [checked_cnt, _caliper_checks.size()],
		"\n".join(chk_lines),
	]
	return "\n".join(lines) + "\n"


func _on_export_build_sheet_pressed() -> void:
	var md := build_markdown_build_sheet()
	if _json_text_edit != null:
		_json_text_edit.text = md
	_trigger_download_or_clipboard("arena-sim-build-sheet.md", md)
	show_toast("Exported Markdown build sheet (%d bytes)." % md.length(), false)


func _on_export_pico2_config_pressed() -> void:
	if _main == null or not _main.has_method("export_pico2_config_py"):
		return
	var py_str := str(_main.call("export_pico2_config_py"))
	if _json_text_edit != null:
		_json_text_edit.text = py_str
	_trigger_download_or_clipboard("config_sim_export.py", py_str)
	if _lbl_save_status != null:
		_lbl_save_status.text = "Exported config_sim_export.py (%d bytes — unvalidated starting values)" % py_str.length()
	show_toast("Exported Pico 2 config_sim_export.py (unvalidated sim starting values).", false)


func _on_export_firmware_params_pressed() -> void:
	if _main == null or not _main.has_method("export_firmware_params_json"):
		return
	var json_str := str(_main.call("export_firmware_params_json"))
	if _json_text_edit != null:
		_json_text_edit.text = json_str
	_trigger_download_or_clipboard("arena-sim-firmware-params.json", json_str)
	if _lbl_save_status != null:
		_lbl_save_status.text = "Exported arena-sim/firmware-params/1 (%d bytes)" % json_str.length()
	show_toast("Exported arena-sim/firmware-params/1 JSON.", false)


func _on_export_deck_drill_svg_pressed() -> void:
	if _main == null or not _main.has_method("export_deck_drill_svg"):
		return
	var svg_str := str(_main.call("export_deck_drill_svg"))
	_trigger_download_or_clipboard("arena-sim-deck-drill-1to1.svg", svg_str)
	if _lbl_save_status != null:
		_lbl_save_status.text = "Exported 1:1 Deck Drill SVG (%d bytes — print at 100%%, verify 100.0 mm bar)" % svg_str.length()
	show_toast("Exported 1:1 Deck Drill SVG (verify 100.0 mm scale bar before drilling).", false)


func _on_export_pico2_wiring_svg_pressed() -> void:
	if _main == null or not _main.has_method("export_pico2_wiring_svg"):
		return
	var svg_str := str(_main.call("export_pico2_wiring_svg"))
	_trigger_download_or_clipboard("arena-sim-pico2-wiring.svg", svg_str)
	if _lbl_save_status != null:
		_lbl_save_status.text = "Exported Provisional Pico 2 Wiring SVG (%d bytes — verify 5V to 3.3V level shift)" % svg_str.length()
	show_toast("Exported Provisional Pico 2 Wiring SVG (matches firmware/pico2/config.py).", false)


func _on_import_bench_json_pressed() -> void:
	if _main == null or not _main.has_method("import_caliper_bench_json") or _json_text_edit == null:
		return
	var res: Dictionary = _main.call("import_caliper_bench_json", _json_text_edit.text)
	if bool(res.get("ok", false)):
		if _lbl_save_status != null:
			_lbl_save_status.text = "Imported %s: %s" % [str(res.get("schema", "bench")), str(res.get("summary", "ok"))]
	else:
		var err := str(res.get("error", "Bench JSON rejected"))
		if _lbl_save_status != null:
			_lbl_save_status.text = "Rejected: %s" % err
		show_toast("Bench JSON rejected: %s" % err, true)


func _on_export_robot_config_pressed() -> void:
	if _main == null or not _main.has_method("export_robot_config_json"):
		return
	var json_str := str(_main.call("export_robot_config_json"))
	if _json_text_edit != null:
		_json_text_edit.text = json_str
	_trigger_download_or_clipboard("robot-config.json", json_str)
	show_toast("Exported robot-config/1 JSON.", false)


func _on_export_save_pressed() -> void:
	if _main == null or not _main.has_method("export_save_json"):
		return
	var json_str := str(_main.call("export_save_json"))
	if _json_text_edit != null:
		_json_text_edit.text = json_str
	_trigger_download_or_clipboard("arena-sim-save.json", json_str)
	if _lbl_save_status != null:
		_lbl_save_status.text = "Exported arena-sim/save/1 (%d bytes)" % json_str.length()
	show_toast("Exported arena-sim/save/1 JSON.", false)


func _on_import_save_pressed() -> void:
	if _main == null or not _main.has_method("import_save_json") or _json_text_edit == null:
		return
	var res: Dictionary = _main.call("import_save_json", _json_text_edit.text)
	if bool(res.get("ok", false)):
		if _lbl_save_status != null:
			_lbl_save_status.text = "Imported save cleanly (%s)" % str(res.get("world_id", ""))
		show_toast("Imported arena-sim/save/1 cleanly.", false)
	else:
		var err := str(res.get("error", "Import rejected"))
		if _lbl_save_status != null:
			_lbl_save_status.text = "Rejected: %s" % err
		show_toast("Save rejected: %s" % err, true)


func _on_import_rl_pressed() -> void:
	if _main == null or not _main.has_method("import_rl_policy_json") or _json_text_edit == null:
		return
	var res: Dictionary = _main.call("import_rl_policy_json", _json_text_edit.text)
	if bool(res.get("ok", false)):
		if _lbl_save_status != null:
			_lbl_save_status.text = "Loaded custom rl-policy/1: %s" % str(res.get("policy_id", ""))
		show_toast("Loaded rl-policy/1 (%s)." % str(res.get("policy_id", "")), false)
	else:
		var err := str(res.get("error", "Policy rejected"))
		if _lbl_save_status != null:
			_lbl_save_status.text = "Rejected: %s" % err
		show_toast("Policy rejected: %s" % err, true)


func _on_export_telemetry_pressed() -> void:
	if _main == null or not _main.has_method("export_run_telemetry_json"):
		return
	var json_str := str(_main.call("export_run_telemetry_json"))
	if _json_text_edit != null:
		_json_text_edit.text = json_str
	_trigger_download_or_clipboard("arena-sim-telemetry.json", json_str)
	if _lbl_save_status != null:
		_lbl_save_status.text = "Exported Run Telemetry JSON (%d bytes)" % json_str.length()
	show_toast("Exported Run Telemetry JSON.", false)


func _on_export_replay_json_pressed() -> void:
	if _main == null or not _main.has_method("export_replay_json"):
		return
	var json_str := str(_main.call("export_replay_json"))
	if _json_text_edit != null:
		_json_text_edit.text = json_str
	_trigger_download_or_clipboard("arena-sim-replay.json", json_str)
	if _lbl_save_status != null:
		_lbl_save_status.text = "Exported arena-sim/replay/1 JSON (%d bytes)" % json_str.length()
	show_toast("Exported 20 Hz Replay JSON (%d bytes)." % json_str.length(), false)


func _on_import_replay_json_pressed() -> void:
	if _main == null or not _main.has_method("import_replay_json") or _json_text_edit == null:
		return
	var res: Dictionary = _main.call("import_replay_json", _json_text_edit.text)
	if bool(res.get("ok", false)):
		var sm: Dictionary = res.get("summary", {}) as Dictionary
		if _lbl_save_status != null:
			_lbl_save_status.text = "Imported replay: %d frames (%.1fs)" % [int(sm.get("frame_count", 0)), float(sm.get("duration_s", 0.0))]
	else:
		var err := str(res.get("error", "invalid replay JSON"))
		if _lbl_save_status != null:
			_lbl_save_status.text = "Replay rejected: %s" % err
		show_toast("Replay rejected: %s" % err, true)


func build_share_url() -> String:
	var q := ""
	if _main != null and _main.has_method("build_share_query"):
		q = str(_main.call("build_share_query"))
	if OS.has_feature("web"):
		var base_v: Variant = JavaScriptBridge.eval("window.location ? (window.location.origin + window.location.pathname) : ''", true)
		if base_v is String and not str(base_v).is_empty():
			return str(base_v) + q
	return "https://dylanstechmann.github.io/roboticThingAvoidance/" + q


func _on_copy_share_link_pressed() -> void:
	var url := build_share_url()
	if _json_text_edit != null:
		_json_text_edit.text = url
	if _lbl_save_status != null:
		_lbl_save_status.text = "Share link ready: %s" % url
	if OS.has_feature("web"):
		JavaScriptBridge.eval("try { if (navigator.clipboard && navigator.clipboard.writeText) navigator.clipboard.writeText(%s); } catch (_) {}" % JSON.stringify(url), true)
	else:
		DisplayServer.clipboard_set(url)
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


func get_telemetry_chart() -> TelemetryChartPanel:
	return _telemetry_chart


func _on_copy_ledger_md_pressed() -> void:
	if _main == null or not _main.has_method("export_run_ledger_markdown"):
		return
	var md_str := str(_main.call("export_run_ledger_markdown"))
	if OS.has_feature("web"):
		JavaScriptBridge.eval("try { if (navigator.clipboard && navigator.clipboard.writeText) navigator.clipboard.writeText(%s); } catch (_) {}" % JSON.stringify(md_str), true)
	else:
		DisplayServer.clipboard_set(md_str)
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
	if OS.has_feature("web"):
		JavaScriptBridge.eval("try { if (navigator.clipboard && navigator.clipboard.writeText) navigator.clipboard.writeText(%s); } catch (_) {}" % JSON.stringify(md_str), true)
	else:
		DisplayServer.clipboard_set(md_str)
	show_toast("Copied Browser Batch Sweep Markdown summary.", false)


func get_rl_inspector_panel() -> RlInspectorPanel:
	return _rl_inspector_panel


func get_cem_fitness_chart_panel() -> CemFitnessChartPanel:
	return _cem_chart_panel


func get_deck_blueprint_panel() -> DeckBlueprintPanel:
	return _deck_blueprint_panel


func _on_copy_duel_md_pressed() -> void:
	if _main == null or not _main.has_method("export_batch_duel_markdown"):
		return
	var md_str := str(_main.call("export_batch_duel_markdown"))
	if OS.has_feature("web"):
		JavaScriptBridge.eval("try { if (navigator.clipboard && navigator.clipboard.writeText) navigator.clipboard.writeText(%s); } catch (_) {}" % JSON.stringify(md_str), true)
	else:
		DisplayServer.clipboard_set(md_str)
	show_toast("Copied Paired-CRN A/B Duel Markdown summary.", false)


func get_soft_contact_visualizer() -> SoftContactVisualizerPanel:
	return _soft_contact_viz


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


func _on_export_browser_cem_pressed() -> void:
	if _main == null or not _main.has_method("export_browser_cem_policy_json"):
		return
	var txt := str(_main.call("export_browser_cem_policy_json"))
	if txt.is_empty():
		show_toast("Train a browser CEM policy first before exporting JSON.", true)
		return
	if _json_text_edit != null:
		_json_text_edit.text = txt
	_trigger_download_or_clipboard("arena-sim-browser-cem-policy.json", txt)
	show_toast("Exported browser-trained rl-policy/1 JSON (%d bytes) — 20 Hz synthetic CEM." % txt.length(), false)


func get_replay_timeline_bar() -> ReplayTimelineBar:
	return _replay_timeline_bar


func _on_export_mission_log_pressed() -> void:
	if _main == null or not _main.has_method("export_mission_log_jsonl"):
		return
	var jsonl := str(_main.call("export_mission_log_jsonl"))
	if _json_text_edit != null:
		_json_text_edit.text = jsonl
	_trigger_download_or_clipboard("arena-sim-mission-log-v1.jsonl", jsonl)
	var line_cnt := maxi(0, jsonl.split("\n", false).size() - 1)
	show_toast("Exported schemas/mission-log-v1.json JSONL (%d records — compatible with tools/replay-log.py)." % line_cnt, false)


func _on_import_mission_log_pressed() -> void:
	if _main == null or not _main.has_method("import_mission_log_jsonl"):
		return
	var raw_txt := _json_text_edit.text if _json_text_edit != null else ""
	var res: Variant = _main.call("import_mission_log_jsonl", raw_txt)
	if res is Dictionary and not bool((res as Dictionary).get("ok", false)):
		show_toast("Mission log import failed: %s" % str((res as Dictionary).get("error", "invalid JSONL")), true)


func _on_apply_bench_fit_pressed() -> void:
	if _spin_bench_wheel_dia == null:
		return
	var patch := {
		"wheel_diameter_mm": snappedf(_spin_bench_wheel_dia.value, 0.1),
		"track_mm": snappedf(_spin_bench_track.value, 0.1),
		"motor_no_load_rpm": snappedf(_spin_bench_motor_rpm.value, 0.1),
		"source_voltage_v": snappedf(_spin_bench_bus_v.value, 0.05),
		"surface_mu": snappedf(_spin_bench_mu.value, 0.01),
		"chassis_mass_kg": snappedf(_spin_bench_mass.value, 0.005),
	}
	_bench_cal_dirty = false
	if _main == null or not _main.has_method("apply_robot_patch"):
		return
	var res: Variant = _main.call("apply_robot_patch", patch)
	if res is Dictionary and bool((res as Dictionary).get("ok", false)):
		show_toast("Applied E02/E03 bench overrides (wheel=%.1fmm, track=%.1fmm, mu=%.2f)." % [
			float(patch["wheel_diameter_mm"]), float(patch["track_mm"]), float(patch["surface_mu"])
		], false)
	elif res is Dictionary:
		show_toast("Bench override rejected: %s" % str((res as Dictionary).get("error", "invalid")), true)


func _on_export_caliper_bench_pressed() -> void:
	if _main == null or not _main.has_method("export_caliper_bench_json"):
		return
	var txt := str(_main.call("export_caliper_bench_json"))
	if _json_text_edit != null:
		_json_text_edit.text = txt
	_trigger_download_or_clipboard("arena-sim-caliper-bench-v1.json", txt)
	show_toast("Exported caliper-bench/1 JSON (%d bytes) — user bench override." % txt.length(), false)


func _on_reset_bench_nominal_pressed() -> void:
	var rc: Dictionary = _last_diag.get("robot_config", {})
	var ch_id := str(rc.get("chassis_id", "square_10in"))
	var m_id := str(rc.get("motor_id", "pololu_4754_70to1"))
	var w_id := str(rc.get("wheel_id", "pololu_80mm"))
	if m_id == "custom":
		m_id = "pololu_4754_70to1"
	_bench_cal_dirty = false
	_call_main("apply_robot_patch", [{
		"chassis_id": ch_id,
		"motor_id": m_id,
		"wheel_id": w_id,
		"surface_mu": 0.35,
		"source_voltage_v": 12.0,
	}])
	show_toast("Restored active preset to nominal catalog specs.", false)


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


func _on_mobile_cycle_camera() -> void:
	var order := CameraRig.VALID_MODES
	var cur := str(_last_diag.get("camera_mode", "orbit"))
	var idx := order.find(cur)
	var next_mode := order[(idx + 1) % order.size()]
	_call_main("set_camera_mode", [next_mode])


func _on_touch_joystick_gui_input(event: InputEvent) -> void:
	if event is InputEventScreenTouch:
		var st := event as InputEventScreenTouch
		if not st.pressed:
			_touch_joystick_vec = Vector2.ZERO
		else:
			_update_touch_joystick_from_pos(st.position)
	elif event is InputEventScreenDrag:
		var sd := event as InputEventScreenDrag
		_update_touch_joystick_from_pos(sd.position)
	elif event is InputEventMouseButton:
		var mb := event as InputEventMouseButton
		if mb.button_index == MOUSE_BUTTON_LEFT and not mb.pressed:
			_touch_joystick_vec = Vector2.ZERO
		elif mb.button_index == MOUSE_BUTTON_LEFT and mb.pressed:
			_update_touch_joystick_from_pos(mb.position)
	elif event is InputEventMouseMotion and Input.is_mouse_button_pressed(MOUSE_BUTTON_LEFT):
		var mm := event as InputEventMouseMotion
		_update_touch_joystick_from_pos(mm.position)


func _update_touch_joystick_from_pos(local_pos: Vector2) -> void:
	var pad := _mobile_dpad_panel.find_child("TouchJoystickCenter", true, false) as Control if _mobile_dpad_panel != null else null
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
	_touch_joystick_vec = rel


func _detect_touch_platform() -> void:
	_touch_auto_enabled = (
		DisplayServer.is_touchscreen_available()
		or OS.has_feature("mobile")
		or OS.has_feature("ios")
		or OS.has_feature("android")
		or OS.has_feature("web_ios")
		or OS.has_feature("web_android")
	)


func _is_touch_enabled() -> bool:
	if _touch_override == 1:
		return true
	if _touch_override == 0:
		return false
	return _touch_auto_enabled


func _should_hide_touch_for_drawer(vp: Vector2) -> bool:
	if _active_drawer.is_empty():
		return false
	return (vp.y > vp.x) or (vp.x < 960.0)


func _clear_touch_inputs() -> void:
	for k in _touch_dpad_held.keys():
		_touch_dpad_held[k] = false
	_touch_joystick_vec = Vector2.ZERO
	_touch_lift_dir = 0
	_touch_gate_toggle_queued = false


func _sync_touch_visibility(vp_override: Vector2 = Vector2.ZERO) -> void:
	if _mobile_touch_hud == null:
		return
	var vp := vp_override
	if vp.x <= 0.0 or vp.y <= 0.0:
		if _last_layout_vp.x > 0.0 and _last_layout_vp.y > 0.0:
			vp = _last_layout_vp
		elif is_inside_tree() and get_viewport() != null:
			vp = get_viewport().get_visible_rect().size
		else:
			vp = Vector2(1280.0, 720.0)
	var show_touch := _is_touch_enabled() and not _should_hide_touch_for_drawer(vp)
	if _mobile_touch_hud.visible and not show_touch:
		_clear_touch_inputs()
	_mobile_touch_hud.visible = show_touch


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


func _make_section_card(parent: Control, title_text: String) -> VBoxContainer:
	var card := PanelContainer.new()
	card.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	card.add_theme_stylebox_override("panel", _make_panel_style(COL_BG_CARD, COL_BORDER, 8, 1, 10, 8))
	parent.add_child(card)
	var vb := VBoxContainer.new()
	vb.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	vb.add_theme_constant_override("separation", 6)
	card.add_child(vb)
	var hdr := _make_label(title_text, COL_CYAN, 13)
	hdr.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	hdr.custom_minimum_size = Vector2(40.0, 0.0)
	hdr.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	vb.add_child(hdr)
	return vb


func _make_label(txt: String, col: Color, font_px: int) -> Label:
	var lbl := Label.new()
	lbl.text = txt
	lbl.add_theme_color_override("font_color", col)
	lbl.add_theme_font_size_override("font_size", font_px)
	return lbl


func _make_rich_label(node_name: String, min_h: float) -> RichTextLabel:
	var rtl := RichTextLabel.new()
	rtl.name = node_name
	rtl.fit_content = true
	rtl.scroll_active = false
	rtl.selection_enabled = true
	rtl.custom_minimum_size = Vector2(40.0, min_h)
	rtl.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	rtl.add_theme_font_size_override("normal_font_size", 12)
	rtl.add_theme_color_override("default_color", COL_TEXT)
	return rtl


func _add_labeled_option(parent: Control, label_txt: String, opt_name: String) -> OptionButton:
	var hb := HBoxContainer.new()
	hb.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	hb.add_theme_constant_override("separation", 6)
	parent.add_child(hb)
	var lbl := _make_label("%s:" % label_txt, COL_MUTED, 12)
	lbl.custom_minimum_size = Vector2(88.0, 0.0)
	hb.add_child(lbl)
	var opt := OptionButton.new()
	opt.name = opt_name
	opt.fit_to_longest_item = false
	opt.clip_text = true
	opt.text_overrun_behavior = TextServer.OVERRUN_TRIM_ELLIPSIS
	opt.custom_minimum_size = Vector2(60.0, 0.0)
	opt.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	opt.focus_mode = Control.FOCUS_NONE
	opt.add_theme_font_size_override("font_size", 12)
	hb.add_child(opt)
	return opt


func _make_spinbox(min_v: float, max_v: float, step_v: float, val_v: float, node_name: String) -> SpinBox:
	var sb := SpinBox.new()
	sb.name = node_name
	sb.min_value = min_v
	sb.max_value = max_v
	sb.step = step_v
	sb.value = val_v
	sb.custom_minimum_size = Vector2(78.0, 26.0)
	return sb


func _add_grid_spin(grid: GridContainer, label_txt: String, min_v: float, max_v: float, step_v: float, val_v: float, node_name: String) -> SpinBox:
	grid.add_child(_make_label(label_txt, COL_MUTED, 12))
	var sb := _make_spinbox(min_v, max_v, step_v, val_v, node_name)
	sb.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	grid.add_child(sb)
	return sb


func _make_chip_button(text_str: String, node_name: String, accent: Color, filled: bool) -> Button:
	var btn := Button.new()
	btn.name = node_name
	btn.text = text_str
	btn.focus_mode = Control.FOCUS_NONE
	btn.add_theme_font_size_override("font_size", 12)
	_style_chip_button(btn, accent, filled)
	return btn


func _apply_gate_badge_style(panel: PanelContainer, lbl: Label, pass_flag: bool) -> void:
	if panel.has_meta("gate_pass_state") and bool(panel.get_meta("gate_pass_state")) == pass_flag:
		return
	var col := COL_EMERALD if pass_flag else COL_RED
	panel.add_theme_stylebox_override("panel", _make_panel_style(COL_BG_CARD, col, 6, 2, 8, 6))
	lbl.add_theme_color_override("font_color", col)
	panel.set_meta("gate_pass_state", pass_flag)


func _sync_center_overlay_bounds(viewport_size: Vector2 = Vector2.ZERO) -> void:
	var vp := viewport_size
	if vp.x <= 0.0 or vp.y <= 0.0:
		if _last_layout_vp.x > 0.0 and _last_layout_vp.y > 0.0:
			vp = _last_layout_vp
		elif is_inside_tree() and get_viewport() != null:
			vp = get_viewport().get_visible_rect().size
		else:
			vp = Vector2(1280.0, 720.0)
	var drawer_open_desktop := (_side_drawer != null and _side_drawer.visible and vp.x >= 760.0)
	var avail_left := 12.0
	var avail_right := vp.x - 12.0
	if drawer_open_desktop:
		var drawer_w := clampf(vp.x - 24.0, 280.0, 420.0)
		avail_right = maxf(avail_left + 240.0, vp.x - drawer_w - 24.0)
	var avail_w := maxf(240.0, avail_right - avail_left)
	var center_shift := ((avail_left + avail_right) * 0.5) - (vp.x * 0.5)
	if _pip_fpv_panel != null:
		var pip_w := 268.0
		var pip_right_edge := avail_right
		_pip_fpv_panel.offset_right = pip_right_edge - vp.x
		_pip_fpv_panel.offset_left = _pip_fpv_panel.offset_right - pip_w
	if _status_toast != null:
		var toast_half := minf(260.0, avail_w * 0.5)
		_status_toast.offset_left = center_shift - toast_half
		_status_toast.offset_right = center_shift + toast_half
	var bottom_right_limit := avail_right
	if _pip_fpv_panel != null and _pip_fpv_panel.visible and vp.x >= 760.0:
		bottom_right_limit = maxf(avail_left + 260.0, avail_right - 280.0)
	var bottom_w := maxf(240.0, bottom_right_limit - avail_left)
	var bottom_center_shift := ((avail_left + bottom_right_limit) * 0.5) - (vp.x * 0.5)
	if _live_mode_pill != null:
		var pill_half := minf(370.0, bottom_w * 0.5)
		_live_mode_pill.offset_left = bottom_center_shift - pill_half
		_live_mode_pill.offset_right = bottom_center_shift + pill_half
	if _replay_bar != null:
		var rep_half := minf(360.0, bottom_w * 0.5)
		_replay_bar.offset_left = bottom_center_shift - rep_half
		_replay_bar.offset_right = bottom_center_shift + rep_half


func _sync_top_bar_layout_bounds() -> void:
	if _top_bar == null:
		return
	var top_h := maxf(36.0, _top_bar.get_combined_minimum_size().y)
	_top_bar.offset_bottom = _top_bar.offset_top + top_h
	var below_y := _top_bar.offset_bottom + 6.0
	if _side_drawer != null:
		_side_drawer.offset_top = below_y
	if _status_toast != null:
		_status_toast.offset_top = below_y
		_status_toast.offset_bottom = below_y + 34.0


func _style_chip_button(btn: Button, accent: Color, filled: bool) -> void:
	if btn == null:
		return
	var compact := bool(btn.get_meta("chip_compact")) if btn.has_meta("chip_compact") else false
	var style_key := "%s|%s|%s" % [accent.to_html(true), "1" if filled else "0", "1" if compact else "0"]
	if btn.has_meta("chip_style_key") and str(btn.get_meta("chip_style_key")) == style_key:
		return
	btn.set_meta("chip_style_key", style_key)
	btn.set_meta("chip_accent", accent)
	btn.set_meta("chip_filled", filled)
	var pad_x := 6 if compact else 8
	var pad_y := 3 if compact else 4
	var bg := Color(accent.r, accent.g, accent.b, 0.25) if filled else COL_BG_INPUT
	var hover := Color(accent.r, accent.g, accent.b, 0.36)
	btn.add_theme_stylebox_override("normal", _make_panel_style(bg, accent, 6, 1, pad_x, pad_y))
	btn.add_theme_stylebox_override("hover", _make_panel_style(hover, accent, 6, 1, pad_x, pad_y))
	btn.add_theme_stylebox_override("pressed", _make_panel_style(hover, accent, 6, 2, pad_x, pad_y))
	btn.add_theme_color_override("font_color", COL_TEXT)


func _make_checkbox_icon(checked: bool, disabled: bool = false) -> ImageTexture:
	var img := Image.create(16, 16, false, Image.FORMAT_RGBA8)
	img.fill(Color(0.0, 0.0, 0.0, 0.0))
	var alpha := 0.50 if disabled else 1.0
	var border_col := Color(COL_CYAN.r, COL_CYAN.g, COL_CYAN.b, alpha) if checked else Color(0.58, 0.66, 0.76, alpha)
	var fill_col := Color(0.09, 0.36, 0.50, alpha) if checked else Color(0.07, 0.10, 0.16, 0.96 * alpha)
	for y in range(1, 15):
		for x in range(1, 15):
			var is_corner := (x == 1 or x == 14) and (y == 1 or y == 14)
			if is_corner:
				continue
			var is_edge := (x == 1 or x == 14 or y == 1 or y == 14)
			img.set_pixel(x, y, border_col if is_edge else fill_col)
	if checked:
		var mark_col := Color(0.97, 0.99, 1.0, alpha)
		var pts: Array[Vector2i] = [
			Vector2i(3, 8), Vector2i(4, 9), Vector2i(5, 10), Vector2i(6, 11),
			Vector2i(4, 8), Vector2i(5, 9), Vector2i(6, 10),
			Vector2i(7, 10), Vector2i(8, 9), Vector2i(9, 8), Vector2i(10, 7), Vector2i(11, 6), Vector2i(12, 5),
			Vector2i(7, 9), Vector2i(8, 8), Vector2i(9, 7), Vector2i(10, 6), Vector2i(11, 5),
		]
		for pt in pts:
			img.set_pixel(pt.x, pt.y, mark_col)
	return ImageTexture.create_from_image(img)


func _build_hud_theme() -> Theme:
	var th := Theme.new()
	var tex_off := _make_checkbox_icon(false, false)
	var tex_on := _make_checkbox_icon(true, false)
	var tex_off_dis := _make_checkbox_icon(false, true)
	var tex_on_dis := _make_checkbox_icon(true, true)
	th.set_icon("unchecked", "CheckBox", tex_off)
	th.set_icon("checked", "CheckBox", tex_on)
	th.set_icon("unchecked_disabled", "CheckBox", tex_off_dis)
	th.set_icon("checked_disabled", "CheckBox", tex_on_dis)
	th.set_constant("h_separation", "CheckBox", 6)
	th.set_font_size("font_size", "CheckBox", 12)
	th.set_color("font_color", "CheckBox", COL_TEXT)
	th.set_color("font_hover_color", "CheckBox", Color(1.0, 1.0, 1.0, 1.0))
	th.set_color("font_pressed_color", "CheckBox", COL_TEXT)
	th.set_color("font_hover_pressed_color", "CheckBox", Color(1.0, 1.0, 1.0, 1.0))
	th.set_color("font_focus_color", "CheckBox", COL_TEXT)
	th.set_font_size("font_size", "CheckButton", 12)
	th.set_color("font_color", "CheckButton", COL_TEXT)
	th.set_color("font_hover_color", "CheckButton", Color(1.0, 1.0, 1.0, 1.0))
	th.set_color("font_pressed_color", "CheckButton", COL_TEXT)
	th.set_color("font_hover_pressed_color", "CheckButton", Color(1.0, 1.0, 1.0, 1.0))
	return th


func _make_panel_style(
	bg_col: Color,
	border_col: Color,
	radius: int = 6,
	border_w: int = 1,
	pad_x: int = 8,
	pad_y: int = 6
) -> StyleBoxFlat:
	var sb := StyleBoxFlat.new()
	sb.bg_color = bg_col
	sb.border_color = border_col
	sb.set_border_width_all(border_w)
	sb.set_corner_radius_all(radius)
	sb.content_margin_left = pad_x
	sb.content_margin_right = pad_x
	sb.content_margin_top = pad_y
	sb.content_margin_bottom = pad_y
	return sb


func _select_option_by_id(opt: OptionButton, ids: Array[String], target_id: String) -> void:
	if opt == null:
		return
	var idx := ids.find(target_id)
	if idx >= 0 and opt.selected != idx:
		opt.select(idx)


func _set_spin_if_diff(sb: SpinBox, target: float) -> void:
	if sb == null:
		return
	if not is_equal_approx(sb.value, target):
		sb.value = target
