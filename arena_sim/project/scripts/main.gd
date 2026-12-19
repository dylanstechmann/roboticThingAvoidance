class_name Main
extends Node3D

## Top-level simulation coordinator for arena_sim:
## Owns fixed 1/120 s simulation stepping, real-time 1x CameraRig & workshop
## inspection, live modular part swaps & world rebuilds with clean state reset,
## and delegates JS bridge, replay/ghost, batch/CEM, and export/URL tasks to
## focused runtime coordinators under scripts/runtime/.

const FIXED_DT := 1.0 / 120.0
const AUTO_FLAG_RAISE_S := 0.15
const HUD_REFRESH_INTERVAL_S := 0.10
const MAX_RUN_HISTORY: int = 10
const PROVENANCE_NOTICE := (
	"AI-assisted digital simulation for personal hobby/learning project — "
	+ "not a physically measured or competition-qualified robot."
)

const WEB_BRIDGE_BOOTSTRAP_JS := MainJsBridge.WEB_BRIDGE_BOOTSTRAP_JS
const DEMO_SCENARIOS := MainExportFacade.DEMO_SCENARIOS
const BATCH_SWEEP_MAX_SEEDS: int = MainBatchCem.BATCH_SWEEP_MAX_SEEDS
const BATCH_SWEEP_DT_S: float = MainBatchCem.BATCH_SWEEP_DT_S
const BATCH_SWEEP_TICKS_PER_FRAME: int = MainBatchCem.BATCH_SWEEP_TICKS_PER_FRAME
const BATCH_SWEEP_MAX_TICKS_PER_SEED: int = MainBatchCem.BATCH_SWEEP_MAX_TICKS_PER_SEED
const CEM_TRAIN_TICKS_PER_FRAME: int = MainBatchCem.CEM_TRAIN_TICKS_PER_FRAME
const MAX_CEM_SNAPSHOTS: int = MainBatchCem.MAX_CEM_SNAPSHOTS
const ProceduralAudioScript := preload("res://scripts/runtime/procedural_audio.gd")
const SOFT_CONTACT_BENCHES: Array[String] = [
	"wall_plush_squeeze_bench",
	"plush_tire_drag_bench",
	"gate_retention_sweep_bench",
	"flat_floor_tire_acquisition_bench",
	"bore_mandrel_fork_bench",
]
const VALID_QUADRANT_MODES: Array[String] = ["offsets", "sixteen_from_wall", "sixteen_from_divider"]
const VALID_APRILTAG_MOUNTS: Array[String] = ["pit_post", "east_divider", "west_wall"]
const VALID_START_TRIGGERS: Array[String] = ["flag_raise", "flag_lower", "switch_hold_5s"]

var quality_manager: QualityManager = null
var arena_builder: ArenaBuilder = null
var robot_rig: RobotRig3D = null
var camera_rig: CameraRig = null
var sensor_overlay: SensorOverlay3D = null
var build_mode: BuildModeController = null
var mujoco_bridge: MuJoCoBridge = null
var hud: HudController = null
var procedural_audio: ProceduralAudioScript = null

var _catalog: ArenaCatalog = null
var _asset_library: AssetLibrary = null
var _world: RulesetWorld = null
var _robot_cfg: RobotConfig = null
var _layout: ArenaLayoutModel = null
var _mission: MissionController = null
var _replay: MatchReplay = null

var _js_bridge: MainJsBridge = MainJsBridge.new()
var _replay_ghost: MainReplayGhost = MainReplayGhost.new()
var _batch_cem: MainBatchCem = MainBatchCem.new()
var _export_facade: MainExportFacade = MainExportFacade.new()

var is_ready: bool = false
var _headless_sweep_mode: bool = false
var _obstacle_preset: String = "single_plush"
var _controller_mode: String = "classical"
var _physical_exchange: bool = true
var _movable_plush: bool = true
var _visual_tier: String = "tier1"
var _quality_preset: String = "medium"
var _exploded_factor: float = 0.0
var _sizing_box_visible: bool = false
var _ekf_ghost_visible: bool = true
var _pip_fpv_enabled: bool = false
var _minimap_enabled: bool = false
var _replay_active: bool = false
var _replay_playing: bool = false
var _replay_index: int = 0
var _replay_speed: float = 1.0
var _replay_play_time_s: float = 0.0
var _replay_was_paused: bool = false
var _replay_live_snapshot: Dictionary = {}
var _live_replay_backup: MatchReplay = null
var _imported_replay_meta: Dictionary = {}
var _reference_ghost: Dictionary = {}
var _reference_ghost_visible: bool = false
var _last_completed_ghost: Dictionary = {}
var _hardware_noise_profile: String = "nominal"
var _hardware_noise_realized: Dictionary = {}
var _active_preset: String = "run_match"
var _active_drawer: String = ""

var _paused: bool = false
var _pause_step_ticks_remaining: int = 0
var _sim_speed: float = 1.0
var _sim_time_s: float = 0.0
var _sim_ticks: int = 0
var _sim_accum: float = 0.0
var _headless_stepping: bool = false
var _tire_contact_settle_ticks: int = 0
var _manual_flag_override: int = -1 # -1 = auto, 0 = down, 1 = up

var _manual_lift_target_m: float = RobotRig3D.FORK_CARRY_LIFT_M
var _manual_gate_open: float = 0.0

var _last_mission_out: Dictionary = {}
var _run_history: Array[Dictionary] = []
var _run_history_seq: int = 0
var _run_recorded_this_match: bool = false
var _saved_body_velocities: Dictionary = {}
var _hud_refresh_accum: float = 0.0
var _hud_dirty: bool = false
var _left_drag_active: bool = false
var _middle_drag_active: bool = false
var _right_drag_active: bool = false
var _js_callbacks: Array = []
var _js_bridge_registered: bool = false
var _last_synced_url_query: String = ""
var _url_sync_enabled: bool = false

# Wave 2-5 world, mission, realism, audio, adaptive FPS, and opt-in vault state
var _pit_fixture_enabled: bool = true
var _tire_mass_g: float = 78.0
var _tire_ground_mu: float = 0.65
var _g02_tolerance_in: float = 0.0
var _quadrant_reading_mode: String = "offsets"
var _apriltag_mount_variant: String = "pit_post"
var _start_trigger_mode: String = "flag_raise"
var _sensed_rl_enabled: bool = false
var _pico2_firmware_loop_enabled: bool = false
var _reflectance_scuff_dropout: bool = false
var _realistic_i2c_tof: bool = false
var _adaptive_fps_governor: bool = false
var _adaptive_frame_ms_ema: float = 16.6
var _adaptive_governor_tier: int = 0
var _audio_enabled: bool = false
var _vault_auto_restored: bool = false
var _vault_has_saved: bool = false
var _vault_last_status: String = "idle"
var _vault_memory_cache: String = ""
var _last_virtual_bench: Dictionary = {}
var _last_virtual_preflight: Dictionary = {}
var _gamepad_gate_prev: bool = false


func _enter_tree() -> void:
	if has_meta("headless_sweep_mode") and bool(get_meta("headless_sweep_mode")):
		_headless_sweep_mode = true
		_strip_non_sweep_children()


func _ready() -> void:
	_headless_sweep_mode = has_meta("headless_sweep_mode") and bool(get_meta("headless_sweep_mode"))
	_catalog = ArenaCatalog.load_default()
	_asset_library = AssetLibrary.new()
	_mission = MissionController.new()

	if _headless_sweep_mode:
		_replay = null
		_visual_tier = "tier0"
		_asset_library.set_visual_tier("tier0")
		_ekf_ghost_visible = false
		_strip_non_sweep_children()
		quality_manager = null
		camera_rig = null
		sensor_overlay = null
		build_mode = null
		mujoco_bridge = null
		hud = null
		arena_builder = _ensure_child_node("ArenaBuilder", ArenaBuilder) as ArenaBuilder
		robot_rig = _ensure_child_node("RobotRig3D", RobotRig3D) as RobotRig3D
		if arena_builder != null:
			arena_builder.physics_only = true
		if robot_rig != null:
			robot_rig.physics_only = true
	else:
		_replay = MatchReplay.new()
		quality_manager = _ensure_child_node("QualityManager", QualityManager) as QualityManager
		arena_builder = _ensure_child_node("ArenaBuilder", ArenaBuilder) as ArenaBuilder
		robot_rig = _ensure_child_node("RobotRig3D", RobotRig3D) as RobotRig3D
		camera_rig = _ensure_child_node("CameraRig", CameraRig) as CameraRig
		sensor_overlay = _ensure_child_node("SensorOverlay3D", SensorOverlay3D) as SensorOverlay3D
		build_mode = _ensure_child_node("BuildModeController", BuildModeController) as BuildModeController
		mujoco_bridge = _ensure_child_node("MuJoCoBridge", MuJoCoBridge) as MuJoCoBridge
		hud = _ensure_child_node("HudLayer", HudController) as HudController
		procedural_audio = _ensure_child_node("ProceduralAudio", ProceduralAudioScript) as ProceduralAudioScript
		if procedural_audio != null:
			procedural_audio.set_enabled(false)

	var preview_cam := get_node_or_null("PreviewCamera") as Camera3D
	if preview_cam != null:
		preview_cam.current = false
		remove_child(preview_cam)
		preview_cam.free()

	if arena_builder != null:
		arena_builder.set_asset_library(_asset_library)
	if robot_rig != null:
		robot_rig.set_asset_library(_asset_library)

	var default_wid := _catalog.get_default_world_id() if _catalog != null else "world-ccw-line-sq-adv-align"
	_world = RulesetWorld.build(_catalog, default_wid, "cad_1x1", 1.0, 100, _obstacle_preset, _build_world_options())
	_robot_cfg = RobotConfig.default_config(_catalog)
	_layout = ArenaLayoutModel.from_world(_world)
	if _headless_sweep_mode:
		_quality_preset = "low"
		_visual_tier = "tier0"
		set_process(false)
		set_physics_process(true)
	else:
		_quality_preset = quality_manager.detect_default_preset() if quality_manager != null else "medium"
		_visual_tier = _asset_library.get_visual_tier()
		if mujoco_bridge != null:
			mujoco_bridge.setup(_robot_cfg)
			mujoco_bridge.update_tire_overrides(_tire_mass_g, _tire_ground_mu)
		if hud != null:
			hud.setup(self, _catalog, build_mode)
		_connect_signals()

	_rebuild_simulation_state(true, true, true)
	if not _headless_sweep_mode and camera_rig != null:
		camera_rig.set_mode("orbit")
		camera_rig.step_camera(0.0, robot_rig, {})

	is_ready = true
	if not _headless_sweep_mode:
		_refresh_overlays_and_hud(true)
		if OS.has_feature("web"):
			_register_web_js_bridge()
			_apply_browser_url_params()
			_last_synced_url_query = build_share_query()
			_push_js_bridge_state()
			_url_sync_enabled = true


func _strip_non_sweep_children() -> void:
	for node_name in ["QualityManager", "CameraRig", "SensorOverlay3D", "BuildModeController", "MuJoCoBridge", "HudLayer"]:
		var ch := get_node_or_null(node_name)
		if ch != null:
			remove_child(ch)
			ch.free()


func _exit_tree() -> void:
	if _batch_cem != null:
		_batch_cem.cleanup_jolt_verify_worker()
	if procedural_audio != null and is_instance_valid(procedural_audio):
		procedural_audio.set_enabled(false)
	Engine.time_scale = 1.0
	Engine.max_physics_steps_per_frame = 8
	if is_inside_tree():
		var tree := get_tree()
		if tree != null and tree.root != null:
			tree.root.content_scale_factor = 1.0


func _physics_process(delta: float) -> void:
	if not is_ready or _headless_stepping or _mission == null or robot_rig == null:
		return
	if _batch_cem != null and _batch_cem.jolt_verify_active:
		_batch_cem.step_jolt_verify_budget(self, 1)
	if _paused:
		if _pause_step_ticks_remaining <= 0:
			return
		_step_live_physics_tick(FIXED_DT)
		_pause_step_ticks_remaining -= 1
		_hud_dirty = true
		if _pause_step_ticks_remaining <= 0:
			_apply_pause_physics_state(true)
			_refresh_overlays_and_hud(true)
		return
	var safe_dt := clampf(delta, 0.0, 0.1)
	_sim_accum += safe_dt
	while _sim_accum >= FIXED_DT - 1e-7:
		_sim_accum -= FIXED_DT
		_step_live_physics_tick(FIXED_DT)
		_hud_dirty = true


func _process(delta: float) -> void:
	if not is_ready or _headless_sweep_mode:
		return

	var real_dt := clampf(delta / maxf(0.01, Engine.time_scale), 0.0, 0.1)
	if _adaptive_fps_governor:
		_step_adaptive_fps_governor(real_dt)
	if _replay_ghost.step_replay_playback(self, real_dt):
		_hud_dirty = true

	if camera_rig != null:
		var cam_input := _collect_camera_input(real_dt)
		camera_rig.step_camera(real_dt, robot_rig, cam_input)

	if sensor_overlay != null:
		sensor_overlay.advance_pulses(real_dt)
	_update_overlays()

	_batch_cem.step_active_budgets(self)

	_hud_refresh_accum += real_dt
	if _hud_refresh_accum >= HUD_REFRESH_INTERVAL_S:
		_hud_refresh_accum = 0.0
		_hud_dirty = false
		if hud != null:
			hud.refresh_from_diagnostics(get_diagnostics())
		_push_js_bridge_state()


func _input(event: InputEvent) -> void:
	if not is_ready or _headless_sweep_mode:
		return
	if event is InputEventMouseButton:
		var mb := event as InputEventMouseButton
		if not mb.pressed:
			if mb.button_index == MOUSE_BUTTON_LEFT:
				_left_drag_active = false
				if build_mode != null and build_mode.is_active():
					build_mode.handle_pointer_release()
			elif mb.button_index == MOUSE_BUTTON_MIDDLE:
				_middle_drag_active = false
			elif mb.button_index == MOUSE_BUTTON_RIGHT:
				_right_drag_active = false


func _unhandled_input(event: InputEvent) -> void:
	if not is_ready or _headless_sweep_mode:
		return

	var text_focused := hud != null and hud.is_text_input_focused()
	if event is InputEventKey and not text_focused:
		var ke := event as InputEventKey
		if ke.pressed and not ke.echo:
			if _handle_hotkey(ke):
				_mark_input_handled()
				return

	if build_mode != null and build_mode.is_active():
		if _handle_build_pointer_input(event):
			_mark_input_handled()
			return

	_handle_camera_pointer_input(event)


# ==============================================================================
# Public Scriptable Coordinator & Headless Sweep API
# ==============================================================================

func apply_headless_sweep_config(opts: Dictionary) -> Dictionary:
	if _catalog == null or not _catalog.is_valid() or _robot_cfg == null or _mission == null:
		return {"ok": false, "error": "Simulator not initialized yet"}

	var wid := str(opts.get("world_id", opts.get("world", _world.world_id if _world != null else _catalog.get_default_world_id()))).strip_edges()
	if not _catalog.has_world(wid):
		return {"ok": false, "error": "Unknown world_id '%s'" % wid}

	var eff_seed := int(opts.get("seed", _world.seed if _world != null else 100))
	var eff_div := str(opts.get("divider_variant", opts.get("divider", _world.divider_variant if _world != null else "cad_1x1"))).strip_edges()
	var eff_wall := float(opts.get("wall_thickness_in", opts.get("wall_in", _world.wall_thickness_in if _world != null else 1.0)))
	var eff_preset := str(opts.get("obstacle_preset", opts.get("obs", _obstacle_preset))).strip_edges().to_lower()
	if not (eff_preset in RulesetWorld.VALID_OBSTACLE_PRESETS):
		return {"ok": false, "error": "Unknown obstacle_preset '%s'" % eff_preset}

	var norm_noise := _hardware_noise_profile
	var raw_noise := str(opts.get("noise_profile", opts.get("hardware_noise_profile", ""))).strip_edges()
	if not raw_noise.is_empty():
		if not HardwareNoiseProfile.is_valid_profile(raw_noise):
			return {"ok": false, "error": "Unknown hardware noise profile '%s'" % raw_noise}
		norm_noise = HardwareNoiseProfile.normalize_profile_id(raw_noise)

	var patch := {}
	if opts.get("robot_patch", null) is Dictionary:
		patch = (opts["robot_patch"] as Dictionary).duplicate(true)
	for pk in ["chassis_id", "mechanism_id", "motor_id", "wheel_id", "sensor_suite_id", "track_mm", "chassis_width_in", "chassis_length_in", "chassis_mass_kg", "wheel_diameter_mm", "surface_mu"]:
		if opts.has(pk) and not patch.has(pk):
			patch[pk] = opts[pk]

	var candidate_cfg := _robot_cfg.clone()
	if not patch.is_empty():
		var pres := candidate_cfg.apply_patch(patch)
		if not bool(pres.get("ok", false)):
			return pres

	var policy_json := str(opts.get("policy_json", ""))
	if policy_json.is_empty() and opts.has("policy_path"):
		var ppath := str(opts.get("policy_path", "")).strip_edges()
		if not ppath.is_empty():
			if not FileAccess.file_exists(ppath):
				return {"ok": false, "error": "Policy file not found: %s" % ppath}
			policy_json = FileAccess.get_file_as_string(ppath)
			if policy_json.is_empty():
				return {"ok": false, "error": "Policy file is empty: %s" % ppath}

	var target_ctrl := _controller_mode
	var has_ctrl_opt := opts.has("controller_mode") or opts.has("controller") or opts.has("mode")
	if has_ctrl_opt:
		target_ctrl = str(opts.get("controller_mode", opts.get("controller", opts.get("mode", "")))).strip_edges()
		if policy_json.is_empty() and not (target_ctrl in MissionController.VALID_MODES):
			return {"ok": false, "error": "Unknown controller mode '%s'" % target_ctrl}

	var next_world := RulesetWorld.build(_catalog, wid, eff_div, eff_wall, eff_seed, eff_preset, _build_world_options())
	if next_world == null:
		return {"ok": false, "error": "Failed to build world '%s'" % wid}

	if not policy_json.is_empty():
		var lres := _mission.load_custom_policy_json(policy_json)
		if not bool(lres.get("ok", false)):
			return lres
		_controller_mode = "custom_rl_policy"
	elif has_ctrl_opt:
		_controller_mode = target_ctrl

	_obstacle_preset = eff_preset
	_world = next_world
	_layout = ArenaLayoutModel.from_world(_world)
	_robot_cfg = candidate_cfg
	_hardware_noise_profile = norm_noise
	if opts.has("physical_exchange"):
		_physical_exchange = bool(opts["physical_exchange"])
	if opts.has("movable_plush"):
		_movable_plush = bool(opts["movable_plush"])
	if _headless_sweep_mode or str(opts.get("visual_tier", "")).strip_edges().to_lower() == "tier0":
		_visual_tier = "tier0"
		if _asset_library != null:
			_asset_library.set_visual_tier("tier0")
	if build_mode != null:
		build_mode.clear_undo_history()
	if mujoco_bridge != null:
		mujoco_bridge.update_robot_config(_robot_cfg)

	_rebuild_simulation_state(true, true, true)
	return {
		"ok": true,
		"world_id": _world.world_id,
		"seed": _world.seed,
		"obstacle_preset": _obstacle_preset,
		"controller_mode": _controller_mode,
		"hardware_noise_profile": _hardware_noise_profile,
		"visual_tier": _visual_tier,
	}


func get_world_environment() -> WorldEnvironment:
	return arena_builder.get_world_environment() if arena_builder != null else null


func get_sun_light() -> DirectionalLight3D:
	return arena_builder.get_sun_light() if arena_builder != null else null


func get_robot_config() -> RobotConfig:
	return _robot_cfg


func get_deck_blueprint_summary() -> Dictionary:
	if hud != null:
		var bp := hud.get_deck_blueprint_panel()
		if bp != null:
			bp.update_from_config(_robot_cfg)
			return bp.get_blueprint_summary()
	var tmp_bp := DeckBlueprintPanel.new()
	tmp_bp.update_from_config(_robot_cfg)
	var summary := tmp_bp.get_blueprint_summary()
	tmp_bp.free()
	return summary


func set_deck_blueprint_options(opts: Dictionary) -> Dictionary:
	if hud != null:
		var bp := hud.get_deck_blueprint_panel()
		if bp != null:
			bp.update_from_config(_robot_cfg)
			var summary := bp.set_blueprint_options(opts)
			_push_js_bridge_state()
			return {"ok": true, "summary": summary}
	return {"ok": false, "error": "DeckBlueprintPanel unavailable"}


func measure_deck_blueprint_holes(idx_a: int, idx_b: int) -> Dictionary:
	if hud != null:
		var bp := hud.get_deck_blueprint_panel()
		if bp != null:
			bp.update_from_config(_robot_cfg)
			var res := bp.measure_holes(idx_a, idx_b)
			_push_js_bridge_state()
			return res
	return {"ok": false, "error": "DeckBlueprintPanel unavailable"}


func clear_deck_blueprint_measurement() -> Dictionary:
	if hud != null:
		var bp := hud.get_deck_blueprint_panel()
		if bp != null:
			bp.clear_measurement()
			_push_js_bridge_state()
			return {"ok": true, "summary": bp.get_blueprint_summary()}
	return {"ok": false, "error": "DeckBlueprintPanel unavailable"}


func get_robot_config_sha256() -> String:
	if _robot_cfg == null:
		return ""
	var canonical := JSON.stringify(_to_json_safe(_robot_cfg.to_dict()), "", true)
	var ctx := HashingContext.new()
	ctx.start(HashingContext.HASH_SHA256)
	ctx.update(canonical.to_utf8_buffer())
	return ctx.finish().hex_encode()


func get_overlay_flags() -> Dictionary:
	var flags := sensor_overlay.get_flags() if sensor_overlay != null else {}
	flags["ekf_ghost"] = _ekf_ghost_visible
	flags["sizing_box"] = _sizing_box_visible
	return flags


func _get_active_ekf_pose_in(fallback: Vector3) -> Vector3:
	if _replay_active and _replay != null and _replay.get_frame_count() > 0:
		var fr := _replay.get_frame(_replay_index)
		var rp: Variant = fr.get("ekf_pose_in", fr.get("pose_in", fallback))
		if rp is Vector3:
			return rp as Vector3
	var live_v: Variant = _last_mission_out.get("ekf_pose_in", fallback)
	return (live_v as Vector3) if (live_v is Vector3) else fallback


func get_diagnostics() -> Dictionary:
	var snap: Dictionary = robot_rig.get_state_snapshot() if robot_rig != null else {}
	var pose_v: Vector3 = snap.get("pose_in", _last_mission_out.get("pose_in", Vector3.ZERO))
	var ekf_v: Vector3 = _get_active_ekf_pose_in(pose_v)
	var score_bd: Dictionary = _last_mission_out.get("score_breakdown", _mission.compute_score() if _mission != null else {})
	var ekf_errs: Dictionary = _last_mission_out.get("ekf_errors", {})
	var gates: Dictionary = _robot_cfg.evaluate_gates() if _robot_cfg != null else {}
	var mujoco_p: Dictionary = _robot_cfg.to_mujoco_params({
		"pit_fixture_enabled": _pit_fixture_enabled,
		"tire_mass_g": _tire_mass_g,
		"tire_ground_mu": _tire_ground_mu,
	}) if _robot_cfg != null else {}
	var warnings := build_mode.get_clearance_warnings() if build_mode != null else []

	var pitch_rad := 0.0
	var roll_rad := 0.0
	if robot_rig != null and is_instance_valid(robot_rig):
		var rb := robot_rig.global_basis if robot_rig.is_inside_tree() else robot_rig.transform.basis
		pitch_rad = asin(clampf(rb.x.y, -1.0, 1.0))
		roll_rad = asin(clampf(-rb.z.y, -1.0, 1.0))
	var raw_tof_hits: Variant = _last_mission_out.get("tof_hits", [])
	var tof_hits_arr: Array = (raw_tof_hits as Array).duplicate(true) if (raw_tof_hits is Array) else []
	var ldf_raw: Variant = snap.get("last_drive_forces", {})
	var ldf: Dictionary = (ldf_raw as Dictionary) if (ldf_raw is Dictionary) else {}
	var raw_bus_v := float(ldf.get("bus_v", 0.0))
	var nom_bus_v := _robot_cfg.source_voltage_v if _robot_cfg != null else 12.0
	var bus_v_out := raw_bus_v if raw_bus_v > 0.1 else nom_bus_v
	var zero_oracle_audit: Dictionary = _mission.get_zero_oracle_audit() if (_mission != null and _mission.has_method("get_zero_oracle_audit")) else {}
	var qual_card: Dictionary = MissionTelemetryLog.build_qual_card_summary(_run_history)

	return {
		"ready": is_ready,
		"provenance_notice": PROVENANCE_NOTICE,
		"catalog_sha256": _catalog.get_catalog_sha256() if _catalog != null else "",
		"world_id": _world.world_id if _world != null else "",
		"world_description": _world.description if _world != null else "",
		"experimental_placeholder": _world.experimental_placeholder if _world != null else false,
		"placeholder_reason": _world.placeholder_reason if _world != null else "",
		"divider_variant": _world.divider_variant if _world != null else "cad_1x1",
		"wall_thickness_in": _world.wall_thickness_in if _world != null else 1.0,
		"obstacle_preset": _world.obstacle_preset if _world != null else _obstacle_preset,
		"seed": _world.seed if _world != null else 100,
		"seed_split": _world.seed_split if _world != null else "eval",
		"assigned_box": int(_last_mission_out.get("assigned_box", _world.assigned_box if _world != null else 1)),
		"box_source": str(_last_mission_out.get("box_source", "")),
		"controller_mode": _controller_mode,
		"custom_policy_loaded": _mission.has_custom_policy() if _mission != null else false,
		"custom_policy_meta": _mission.get_custom_policy_meta() if _mission != null else {},
		"robot_config_sha256": get_robot_config_sha256(),
		"physical_exchange": _physical_exchange,
		"movable_plush": _movable_plush,
		"paused": _paused,
		"sim_speed": _sim_speed,
		"sim_time_s": snappedf(_sim_time_s, 0.0001),
		"sim_ticks": _sim_ticks,
		"phase": str(_last_mission_out.get("phase", "WAIT_START")),
		"stop_reason": str(_last_mission_out.get("stop_reason", "")),
		"stall_recoveries": int(_last_mission_out.get("stall_recoveries", 0)),
		"recovery_phase": str(_last_mission_out.get("recovery_phase", "")),
		"exchange_subphase": str(_last_mission_out.get("exchange_subphase", "none")),
		"laps": int(_last_mission_out.get("laps", 0)),
		"events": (_last_mission_out.get("events", {}) as Dictionary).duplicate() if (_last_mission_out.get("events", {}) is Dictionary) else {},
		"score_breakdown": score_bd,
		"ekf_errors": ekf_errs,
		"pose_in": [pose_v.x, pose_v.y, pose_v.z],
		"ekf_pose_in": [ekf_v.x, ekf_v.y, ekf_v.z],
		"robot_state": {
			"v_in_s": float(snap.get("v_in_s", 0.0)),
			"w_rad_s": float(snap.get("w_rad_s", 0.0)),
			"tilt_deg": float(snap.get("tilt_deg", 0.0)),
			"pitch_rad": snappedf(pitch_rad, 0.0001),
			"roll_rad": snappedf(roll_rad, 0.0001),
			"lift_height_m": float(snap.get("lift_height_m", 0.0)),
			"gate_open": float(snap.get("gate_open", 0.0)),
			"bus_v": snappedf(bus_v_out, 0.01),
			"current_a": snappedf(float(ldf.get("current_a", 0.0)), 0.01),
			"slip_ratio": snappedf(float(ldf.get("slip_ratio", 0.0)), 0.001),
			"red_tire_carried": bool(snap.get("red_tire_carried", false)),
			"blue_tire_carried": bool(snap.get("blue_tire_carried", false)),
			"wall_contact": bool(snap.get("wall_contact", false)),
			"vehicle_contact": bool(snap.get("vehicle_contact", false)),
			"human_contact": bool(snap.get("human_contact", false)),
		},
		"robot_config": _robot_cfg.to_dict() if _robot_cfg != null else {},
		"gates": gates,
		"mujoco_params": mujoco_p,
		"camera_mode": camera_rig.get_mode() if camera_rig != null else "orbit",
		"orbit_viewpoint": camera_rig.get_orbit_viewpoint() if camera_rig != null else "overview",
		"lighting_mood": arena_builder.get_lighting_mood() if arena_builder != null else "studio_bright",
		"walk_perspective": camera_rig.get_walk_perspective() if camera_rig != null else "first_person",
		"overlay_flags": get_overlay_flags(),
		"exploded_factor": robot_rig.get_exploded_factor() if robot_rig != null else _exploded_factor,
		"sizing_box_visible": robot_rig.is_sizing_box_visible() if robot_rig != null else _sizing_box_visible,
		"ekf_ghost_visible": _ekf_ghost_visible,
		"visual_tier": _visual_tier,
		"tier1_loaded_count": _asset_library.get_tier1_loaded_count() if _asset_library != null else 0,
		"quality_preset": _quality_preset,
		"build_mode_active": build_mode.is_active() if build_mode != null else false,
		"build_selected_kind": build_mode.get_selected_kind() if build_mode != null else "plush_guide",
		"build_selected_id": build_mode.get_selected_id() if build_mode != null else "",
		"build_item_count": _layout.get_items().size() if _layout != null else 0,
		"build_undo_count": build_mode.get_undo_count() if build_mode != null else 0,
		"build_redo_count": build_mode.get_redo_count() if build_mode != null else 0,
		"clearance_warnings": warnings,
		"active_preset": _active_preset,
		"active_drawer": _active_drawer,
		"mobile_touch_visible": hud.is_touch_controls_visible() if hud != null else false,
		"start_flag_up": arena_builder.is_start_flag_up() if arena_builder != null else false,
		"orphan_node_count": int(Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)),
		"soft_contact_slot_ready": mujoco_bridge != null,
		"soft_contact_state": get_soft_contact_state(),
		"run_history": _run_history.duplicate(true),
		"driven_trail_points": sensor_overlay.get_trail_point_count() if sensor_overlay != null else 0,
		"ekf_trail_points": sensor_overlay.get_ekf_trail_point_count() if sensor_overlay != null else 0,
		"planned_path_chevrons": sensor_overlay.get_planned_path_chevron_count() if sensor_overlay != null else 0,
		"contact_pin_count": sensor_overlay.get_contact_pin_count() if sensor_overlay != null else 0,
		"pip_fpv_enabled": _pip_fpv_enabled,
		"minimap_enabled": _minimap_enabled,
		"minimap_data": _build_minimap_data() if _minimap_enabled else {},
		"replay_active": _replay_active,
		"replay_playing": _replay_playing,
		"replay_index": _replay_index,
		"replay_speed": _replay_speed,
		"replay_summary": _replay.get_summary() if _replay != null else {},
		"replay_markers": _replay.get_timeline_markers() if (_replay_active and _replay != null) else [],
		"replay_phase_spans": _replay.get_phase_spans() if (_replay_active and _replay != null) else [],
		"replay_frame": _summarize_replay_frame(_replay.get_frame(_replay_index)) if (_replay_active and _replay != null and _replay.get_frame_count() > 0) else {},
		"reference_ghost_pinned": not _reference_ghost.is_empty(),
		"reference_ghost_visible": _reference_ghost_visible,
		"reference_ghost_comparison": get_reference_ghost_comparison(),
		"hardware_noise_profile": _hardware_noise_profile,
		"hardware_noise_realized": _hardware_noise_realized.duplicate(true),
		"sensed_vehicle_count": int(_last_mission_out.get("sensed_vehicles_count", (_last_mission_out.get("sensed_vehicles", []) as Array).size() if (_last_mission_out.get("sensed_vehicles", []) is Array) else 0)),
		"camera_read": _summarize_camera_read(),
		"tof_hits": tof_hits_arr,
		"batch_sweep": get_batch_sweep_state(),
		"batch_duel": get_batch_duel_state(),
		"browser_cem": _batch_cem.get_browser_cem_state(self),
		"browser_cem_snapshots": list_browser_cem_snapshots(),
		"selected_cem_snapshot_id": _batch_cem.selected_cem_snapshot_id,
		"policy_inspection": _mission.get_policy_inspection() if _mission != null else {},
		"bundled_rl_summary": _mission.get_bundled_rl_summary() if _mission != null else {},
		"clearance_margins": _last_mission_out.get("clearance_margins", _mission.get_clearance_margins() if _mission != null else {}),
		"pit_fixture_enabled": _pit_fixture_enabled,
		"tire_mass_g": snappedf(_tire_mass_g, 0.1),
		"tire_ground_mu": snappedf(_tire_ground_mu, 0.01),
		"g02_tolerance_in": snappedf(_g02_tolerance_in, 0.05),
		"quadrant_reading_mode": _quadrant_reading_mode,
		"apriltag_mount_variant": _apriltag_mount_variant,
		"start_trigger_mode": _start_trigger_mode,
		"sensed_rl_enabled": _sensed_rl_enabled,
		"pico2_firmware_loop_enabled": _pico2_firmware_loop_enabled,
		"reflectance_scuff_dropout": _reflectance_scuff_dropout,
		"realistic_i2c_tof": _realistic_i2c_tof,
		"zero_oracle_audit": zero_oracle_audit,
		"qual_card_summary": qual_card,
		"audio_enabled": _audio_enabled,
		"audio_state": procedural_audio.get_state() if procedural_audio != null else {"enabled": _audio_enabled},
		"adaptive_fps_governor": _adaptive_fps_governor,
		"adaptive_governor_tier": _adaptive_governor_tier,
		"adaptive_frame_ms_ema": snappedf(_adaptive_frame_ms_ema, 0.1),
		"vault_auto_restored": _vault_auto_restored,
		"vault_has_saved": _vault_has_saved,
		"vault_status": _vault_last_status,
		"soft_contact_benches": SOFT_CONTACT_BENCHES.duplicate(),
		"energy_mwh": snappedf(float(ldf.get("energy_mwh", 0.0)), 0.01),
		"thermal_delta_t_c": snappedf(float(ldf.get("thermal_delta_t_c", 0.0)), 0.01),
		"virtual_preflight": _last_virtual_preflight.duplicate(true),
	}


func _summarize_camera_read() -> Dictionary:
	var cr_raw: Variant = _last_mission_out.get("camera_read", {})
	var cr: Dictionary = cr_raw as Dictionary if cr_raw is Dictionary else {}
	return {
		"tag_visible": bool(cr.get("tag_visible", false)),
		"tag_id": int(cr.get("tag_id", 0)),
		"tag_range_in": snappedf(float(cr.get("tag_range_in", -1.0)), 0.01),
		"tag_bearing_rad": snappedf(float(cr.get("tag_bearing_rad", 0.0)), 0.001),
		"tag_cos_incidence": snappedf(float(cr.get("tag_cos_incidence", 1.0)), 0.0001),
		"tag_apparent_width_mm": snappedf(float(cr.get("tag_apparent_width_mm", 0.0)), 0.01),
		"tag_occluded": bool(cr.get("tag_occluded", false)),
		"tag_occlusion_reason": str(cr.get("tag_occlusion_reason", "")),
		"tag_foreshortened_lost": bool(cr.get("tag_foreshortened_lost", false)),
		"flag_visible": bool(cr.get("flag_visible", false)),
		"flag_up": bool(cr.get("flag_up", false)),
		"flag_occluded": bool(cr.get("flag_occluded", false)),
		"motion_blur_active": bool(cr.get("motion_blur_active", false)),
		"motion_blur_dropped": bool(cr.get("motion_blur_dropped", false)),
	}


func clear_run_history() -> Dictionary:
	_run_history.clear()
	_refresh_overlays_and_hud(true)
	return {"ok": true, "run_history_count": 0}


static func _csv_escape(raw: String) -> String:
	return MainExportFacade.csv_escape(raw)


static func format_run_ledger_csv(history: Array) -> String:
	return MainExportFacade.format_run_ledger_csv(history)


func export_run_ledger_csv() -> String:
	return MainExportFacade.format_run_ledger_csv(_run_history)


static func format_run_ledger_markdown(history: Array) -> String:
	return MainExportFacade.format_run_ledger_markdown(history)


func export_run_ledger_markdown() -> String:
	return MainExportFacade.format_run_ledger_markdown(_run_history)


static func parse_query_string(query: String) -> Dictionary:
	return MainExportFacade.parse_query_string(query)


func apply_demo_scenario(demo_id: String) -> Dictionary:
	return _export_facade.apply_demo_scenario(self, demo_id)


func export_soft_contact_json() -> String:
	return _export_facade.export_soft_contact_json(self, PROVENANCE_NOTICE)


func apply_url_params(params: Dictionary) -> Dictionary:
	return _export_facade.apply_url_params(self, params)


func build_share_query() -> String:
	return _export_facade.build_share_query(self)


func _apply_browser_url_params() -> void:
	_js_bridge.apply_browser_url_params(self)


func _sync_active_preset_from_state() -> void:
	var build_on := build_mode != null and build_mode.is_active()
	if build_on or _active_drawer == "build":
		_active_preset = "edit_arena"
	elif _exploded_factor > 0.05:
		_active_preset = "exploded_assembly"
	elif _controller_mode == "manual_teleop":
		_active_preset = "drive_manually"
	elif _active_drawer == "parts":
		_active_preset = "swap_parts"
	elif _active_drawer == "soft_contact":
		_active_preset = "soft_contact_bench"
	elif _active_drawer.is_empty() or _active_drawer == "world":
		_active_preset = "run_match"
	else:
		_active_preset = ""


func apply_preset(preset_id: String) -> Dictionary:
	var clean := preset_id.strip_edges().to_lower()
	match clean:
		"run_match":
			_active_preset = clean
			set_build_mode(false)
			set_exploded_factor(0.0)
			set_camera_mode("orbit")
			if _controller_mode == "manual_teleop":
				set_controller("classical")
			set_paused(false)
			set_active_drawer("")
		"swap_parts":
			_active_preset = clean
			set_build_mode(false)
			set_exploded_factor(0.0)
			set_camera_mode("orbit")
			set_active_drawer("parts")
		"exploded_assembly":
			_active_preset = clean
			set_build_mode(false)
			set_camera_mode("orbit")
			set_exploded_factor(1.0)
			set_sizing_box_visible(true)
			set_active_drawer("assembly")
		"soft_contact_bench":
			_active_preset = clean
			set_build_mode(false)
			set_exploded_factor(0.0)
			set_camera_mode("orbit")
			set_active_drawer("soft_contact")
		"edit_arena":
			_active_preset = clean
			set_exploded_factor(0.0)
			set_camera_mode("orbit")
			set_paused(true)
			set_build_mode(true)
			set_active_drawer("build")
		"drive_manually":
			_active_preset = clean
			set_build_mode(false)
			set_exploded_factor(0.0)
			set_controller("manual_teleop")
			set_camera_mode("chase")
			set_paused(false)
			set_active_drawer("")
		_:
			return {"ok": false, "error": "Unknown preset '%s'" % preset_id}

	_sync_active_preset_from_state()
	_refresh_overlays_and_hud(true)
	return {"ok": true, "preset": _active_preset, "active_drawer": _active_drawer}


func set_world(
	world_id: String,
	seed: int = -1,
	divider_variant: String = "",
	wall_thickness_in: float = -1.0,
	obstacle_preset: String = ""
) -> Dictionary:
	if _catalog == null or not _catalog.is_valid():
		return {"ok": false, "error": "Catalog not loaded"}
	var clean_wid := world_id.strip_edges()
	if not _catalog.has_world(clean_wid):
		return {"ok": false, "error": "Unknown world_id '%s'" % world_id}

	var eff_seed := seed if seed >= 0 else (_world.seed if _world != null else 100)
	var eff_div := divider_variant if not divider_variant.is_empty() else (_world.divider_variant if _world != null else "cad_1x1")
	var eff_wall := wall_thickness_in if wall_thickness_in > 0.0 else (_world.wall_thickness_in if _world != null else 1.0)
	var eff_preset := obstacle_preset.strip_edges().to_lower() if not obstacle_preset.strip_edges().is_empty() else _obstacle_preset
	if not (eff_preset in RulesetWorld.VALID_OBSTACLE_PRESETS):
		return {"ok": false, "error": "Unknown obstacle_preset '%s'" % obstacle_preset}

	var next_world := RulesetWorld.build(_catalog, clean_wid, eff_div, eff_wall, eff_seed, eff_preset, _build_world_options())
	if next_world == null:
		return {"ok": false, "error": "Failed to build world '%s'" % clean_wid}

	_obstacle_preset = eff_preset
	_world = next_world
	_layout = ArenaLayoutModel.from_world(_world)
	if build_mode != null:
		build_mode.clear_undo_history()
	_rebuild_simulation_state(true, true, true)
	return {
		"ok": true,
		"world_id": _world.world_id,
		"seed": _world.seed,
		"obstacle_preset": _world.obstacle_preset,
		"experimental_placeholder": _world.experimental_placeholder,
	}


func set_divider_variant(variant_id: String) -> Dictionary:
	if _world == null:
		return {"ok": false, "error": "World not initialized"}
	return set_world(_world.world_id, _world.seed, variant_id, _world.wall_thickness_in, _obstacle_preset)


func set_wall_thickness(thickness_in: float) -> Dictionary:
	if _world == null:
		return {"ok": false, "error": "World not initialized"}
	return set_world(_world.world_id, _world.seed, _world.divider_variant, thickness_in, _obstacle_preset)


func set_wall_thickness_in(thickness_in: float) -> Dictionary:
	return set_wall_thickness(thickness_in)


func _build_world_options() -> Dictionary:
	return {
		"pit_fixture_enabled": _pit_fixture_enabled,
		"tire_mass_g": _tire_mass_g,
		"tire_ground_mu": _tire_ground_mu,
		"g02_tolerance_in": _g02_tolerance_in,
		"quadrant_reading_mode": _quadrant_reading_mode,
		"apriltag_mount_variant": _apriltag_mount_variant,
	}


func _world_option_receipt() -> Dictionary:
	return {
		"ok": true,
		"world_id": _world.world_id,
		"seed": _world.seed,
		"obstacle_preset": _world.obstacle_preset,
		"experimental_placeholder": _world.experimental_placeholder,
	}


func set_pit_fixture_enabled(enabled: bool) -> Dictionary:
	_pit_fixture_enabled = enabled
	if _world == null:
		return {"ok": true, "pit_fixture_enabled": _pit_fixture_enabled}
	var receipt := _world_option_receipt()
	receipt["pit_fixture_enabled"] = _pit_fixture_enabled
	if _world.pit_fixture_enabled == enabled:
		return receipt
	_world.set_pit_fixture_enabled(enabled)
	_rebuild_simulation_state(true, true, true)
	return receipt


func set_tire_mass_g(mass_g: float) -> Dictionary:
	if not is_finite(mass_g):
		return {"ok": false, "error": "Tire mass must be finite"}
	_tire_mass_g = clampf(mass_g, 60.0, 160.0)
	if _world != null:
		_world.tire_mass_g = _tire_mass_g
	if arena_builder != null:
		arena_builder.update_live_tire_properties(_tire_mass_g, _tire_ground_mu)
	if mujoco_bridge != null:
		mujoco_bridge.update_tire_overrides(_tire_mass_g, _tire_ground_mu)
	_refresh_overlays_and_hud(true)
	return {"ok": true, "tire_mass_g": _tire_mass_g}


func set_tire_ground_mu(mu: float) -> Dictionary:
	if not is_finite(mu):
		return {"ok": false, "error": "Tire ground mu must be finite"}
	_tire_ground_mu = clampf(mu, 0.35, 0.90)
	if _world != null:
		_world.tire_ground_mu = _tire_ground_mu
	if arena_builder != null:
		arena_builder.update_live_tire_properties(_tire_mass_g, _tire_ground_mu)
	if mujoco_bridge != null:
		mujoco_bridge.update_tire_overrides(_tire_mass_g, _tire_ground_mu)
	_refresh_overlays_and_hud(true)
	return {"ok": true, "tire_ground_mu": _tire_ground_mu}


func set_g02_tolerance_in(tol_in: float) -> Dictionary:
	if not is_finite(tol_in):
		return {"ok": false, "error": "G02 tolerance must be finite"}
	var next_tol := clampf(tol_in, 0.0, 1.0)
	_g02_tolerance_in = next_tol
	if _world == null:
		return {"ok": true, "g02_tolerance_in": _g02_tolerance_in}
	var receipt := _world_option_receipt()
	receipt["g02_tolerance_in"] = _g02_tolerance_in
	if _world.g02_tolerance_in == next_tol:
		return receipt
	_world.set_g02_tolerance_in(next_tol)
	_rebuild_simulation_state(true, true, true)
	return receipt


func set_quadrant_reading_mode(mode: String) -> Dictionary:
	var clean := mode.strip_edges().to_lower()
	if not (clean in VALID_QUADRANT_MODES):
		return {"ok": false, "error": "Unknown quadrant_reading_mode '%s'" % mode}
	_quadrant_reading_mode = clean
	if _world != null:
		_world.set_quadrant_reading_mode(clean)
		_layout = ArenaLayoutModel.from_world(_world)
	_rebuild_simulation_state(true, false, true)
	return {"ok": true, "quadrant_reading_mode": _quadrant_reading_mode}


func set_apriltag_mount_variant(variant: String) -> Dictionary:
	var clean := variant.strip_edges().to_lower()
	if not (clean in VALID_APRILTAG_MOUNTS):
		return {"ok": false, "error": "Unknown apriltag_mount_variant '%s'" % variant}
	_apriltag_mount_variant = clean
	if _world != null:
		_world.set_apriltag_mount_variant(clean)
		_layout = ArenaLayoutModel.from_world(_world)
	_rebuild_simulation_state(true, false, true)
	return {"ok": true, "apriltag_mount_variant": _apriltag_mount_variant}


func set_start_trigger_mode(mode: String) -> Dictionary:
	var clean := mode.strip_edges().to_lower()
	if not (clean in VALID_START_TRIGGERS):
		return {"ok": false, "error": "Unknown start_trigger_mode '%s'" % mode}
	_start_trigger_mode = clean
	_rebuild_simulation_state(false, false, true)
	return {"ok": true, "start_trigger_mode": _start_trigger_mode}


func set_sensed_rl_enabled(enabled: bool) -> Dictionary:
	_sensed_rl_enabled = enabled
	if _mission != null:
		_mission.set_sensed_rl_enabled(_sensed_rl_enabled)
	_rebuild_simulation_state(false, false, true)
	return {
		"ok": true,
		"sensed_rl_enabled": _sensed_rl_enabled,
		"zero_oracle_audit": _mission.get_zero_oracle_audit() if _mission != null else {},
	}


func set_pico2_firmware_loop_enabled(enabled: bool) -> Dictionary:
	_pico2_firmware_loop_enabled = enabled
	if _mission != null:
		_mission.set_pico2_firmware_loop_enabled(_pico2_firmware_loop_enabled)
	_rebuild_simulation_state(false, false, true)
	return {"ok": true, "pico2_firmware_loop_enabled": _pico2_firmware_loop_enabled}


func set_sensor_realism_options(opts: Dictionary) -> Dictionary:
	if opts.has("reflectance_scuff_dropout"):
		_reflectance_scuff_dropout = bool(opts["reflectance_scuff_dropout"])
	if opts.has("realistic_i2c_tof"):
		_realistic_i2c_tof = bool(opts["realistic_i2c_tof"])
	_last_virtual_bench.clear()
	_rebuild_simulation_state(false, true, true)
	return {
		"ok": true,
		"reflectance_scuff_dropout": _reflectance_scuff_dropout,
		"realistic_i2c_tof": _realistic_i2c_tof,
		"hardware_noise_realized": _hardware_noise_realized.duplicate(true),
	}


func set_audio_enabled(enabled: bool) -> Dictionary:
	_audio_enabled = enabled
	if procedural_audio != null:
		procedural_audio.set_enabled(_audio_enabled)
	_refresh_overlays_and_hud(true)
	return {
		"ok": true,
		"audio_enabled": _audio_enabled,
		"audio_state": procedural_audio.get_state() if procedural_audio != null else {"enabled": _audio_enabled},
	}


func set_adaptive_fps_governor(enabled: bool) -> Dictionary:
	_adaptive_fps_governor = enabled
	if not _adaptive_fps_governor:
		_adaptive_governor_tier = 0
	_refresh_overlays_and_hud(true)
	return {
		"ok": true,
		"adaptive_fps_governor": _adaptive_fps_governor,
		"adaptive_governor_tier": _adaptive_governor_tier,
	}


func _step_adaptive_fps_governor(real_dt: float) -> void:
	if not _adaptive_fps_governor:
		return
	var frame_ms := clampf(real_dt * 1000.0, 1.0, 120.0)
	_adaptive_frame_ms_ema = lerpf(_adaptive_frame_ms_ema, frame_ms, 0.15)
	if _adaptive_frame_ms_ema > 28.0 and _adaptive_governor_tier < 2:
		_adaptive_governor_tier += 1
		if _adaptive_governor_tier == 1:
			if quality_manager != null and _quality_preset == "high":
				set_quality_preset("medium")
			elif quality_manager != null and _quality_preset == "medium":
				set_quality_preset("low")
		elif _adaptive_governor_tier >= 2:
			if quality_manager != null and _quality_preset != "low":
				set_quality_preset("low")
			if _visual_tier != "tier0":
				set_visual_tier("tier0")
		_adaptive_frame_ms_ema = 22.0


func focus_camera_from_minimap(arena_pt_in: Vector2, snap: bool = false) -> Dictionary:
	if camera_rig == null:
		return {"ok": false, "error": "CameraRig unavailable"}
	var res := camera_rig.focus_arena_point(arena_pt_in, snap)
	_refresh_overlays_and_hud(true)
	return res


func set_obstacle_preset(preset_id: String) -> Dictionary:
	if _world == null:
		return {"ok": false, "error": "World not initialized"}
	return set_world(_world.world_id, _world.seed, _world.divider_variant, _world.wall_thickness_in, preset_id)


func set_controller(mode: String) -> Dictionary:
	var clean := mode.strip_edges()
	if not (clean in MissionController.VALID_MODES):
		return {"ok": false, "error": "Unknown controller mode '%s'" % mode}
	_controller_mode = clean
	_sync_active_preset_from_state()
	_rebuild_simulation_state(true, true, true)
	return {"ok": true, "controller_mode": _controller_mode}


func set_exchange_mode(physical: bool) -> Dictionary:
	if _physical_exchange == physical:
		return {"ok": true, "physical_exchange": _physical_exchange}
	_physical_exchange = physical
	_rebuild_simulation_state(true, true, true)
	return {"ok": true, "physical_exchange": _physical_exchange}


func set_movable_plush(movable: bool) -> Dictionary:
	if _movable_plush == movable:
		return {"ok": true, "movable_plush": _movable_plush}
	_movable_plush = movable
	_rebuild_simulation_state(true, true, true)
	return {"ok": true, "movable_plush": _movable_plush}


func apply_robot_patch(patch: Dictionary) -> Dictionary:
	if _robot_cfg == null:
		return {"ok": false, "error": "RobotConfig not initialized"}
	var res := _robot_cfg.apply_patch(patch)
	if not bool(res.get("ok", false)):
		return res
	_last_virtual_bench.clear()
	if mujoco_bridge != null:
		mujoco_bridge.update_robot_config(_robot_cfg)
	_rebuild_simulation_state(true, true, true)
	var out := res.duplicate(true)
	out["gates"] = _robot_cfg.evaluate_gates()
	out["robot_config"] = _robot_cfg.to_dict()
	return out


func set_camera_mode(mode: String) -> Dictionary:
	var clean := mode.strip_edges().to_lower()
	if not (clean in CameraRig.VALID_MODES):
		return {"ok": false, "error": "Unknown camera mode '%s'" % mode}
	if camera_rig != null:
		camera_rig.set_mode(clean)
		camera_rig.step_camera(0.0, robot_rig, {})
	_sync_active_preset_from_state()
	_refresh_overlays_and_hud(true)
	return {"ok": true, "camera_mode": clean}


func toggle_walk_perspective() -> Dictionary:
	if camera_rig == null:
		return {"ok": false}
	var persp := camera_rig.toggle_walk_perspective()
	_refresh_overlays_and_hud(true)
	return {"ok": true, "walk_perspective": persp}


func set_exploded_factor(t: float) -> Dictionary:
	if not is_finite(t):
		return {"ok": false, "error": "Exploded factor must be finite"}
	_exploded_factor = clampf(t, 0.0, 1.0)
	if robot_rig != null:
		robot_rig.set_exploded_factor(_exploded_factor)
	_sync_active_preset_from_state()
	_refresh_overlays_and_hud(true)
	return {"ok": true, "exploded_factor": _exploded_factor}


func set_sizing_box_visible(vis: bool) -> Dictionary:
	_sizing_box_visible = vis
	if robot_rig != null:
		robot_rig.set_sizing_box_visible(vis)
	_refresh_overlays_and_hud(true)
	return {"ok": true, "sizing_box_visible": _sizing_box_visible}


func set_visual_tier(tier: String) -> Dictionary:
	_visual_tier = "tier0" if _headless_sweep_mode else AssetLibrary.normalize_visual_tier(tier)
	if _asset_library != null:
		_asset_library.set_visual_tier(_visual_tier)
	if arena_builder != null and _world != null and _layout != null:
		arena_builder.rebuild_arena(_world, _layout, _movable_plush, _physical_exchange)
		_tire_contact_settle_ticks = 4
	var surf_y := arena_builder.get_arena_surface_y() if arena_builder != null else ArenaBuilder.ARENA_SURFACE_Y
	if robot_rig != null and _robot_cfg != null:
		var pose := robot_rig.get_pose_in()
		robot_rig.rebuild_from_config(_robot_cfg, pose, surf_y)
		robot_rig.set_exploded_factor(_exploded_factor)
		robot_rig.set_sizing_box_visible(_sizing_box_visible)
		if _mission != null:
			_sync_physical_tires(surf_y)
	_apply_quality_and_overlay_bindings()
	if _paused:
		_apply_pause_physics_state(true)
	_refresh_overlays_and_hud(true)
	return {
		"ok": true,
		"visual_tier": _visual_tier,
		"tier1_loaded_count": _asset_library.get_tier1_loaded_count() if _asset_library != null else 0,
	}


func set_quality_preset(preset: String) -> Dictionary:
	if quality_manager == null:
		return {"ok": false, "error": "QualityManager unavailable"}
	var cfg := quality_manager.apply_preset(preset, get_world_environment(), get_sun_light(), self)
	_quality_preset = quality_manager.get_current_preset()
	_refresh_overlays_and_hud(true)
	return {"ok": true, "quality_preset": _quality_preset, "spec": cfg}


func set_overlay_flags(flags: Dictionary) -> Dictionary:
	if flags.has("ekf_ghost"):
		_ekf_ghost_visible = bool(flags["ekf_ghost"])
		if robot_rig != null:
			var ekf_v: Vector3 = _get_active_ekf_pose_in(robot_rig.get_pose_in())
			robot_rig.update_ekf_ghost(ekf_v, _ekf_ghost_visible or _replay_active)
	if flags.has("sizing_box"):
		_sizing_box_visible = bool(flags["sizing_box"])
		if robot_rig != null:
			robot_rig.set_sizing_box_visible(_sizing_box_visible)
	if flags.has("reference_ghost"):
		_reference_ghost_visible = bool(flags["reference_ghost"]) and not _reference_ghost.is_empty()
	if sensor_overlay != null:
		sensor_overlay.set_flags(flags)
		if flags.has("reference_ghost") and _reference_ghost.is_empty():
			sensor_overlay.set_flag("reference_ghost", false)
	_refresh_overlays_and_hud(true)
	return {"ok": true, "overlay_flags": get_overlay_flags()}


func set_build_mode(enabled: bool) -> Dictionary:
	if build_mode != null:
		build_mode.set_active(enabled)
	_sync_active_preset_from_state()
	_refresh_overlays_and_hud(true)
	return {"ok": true, "build_mode_active": build_mode.is_active() if build_mode != null else false}


func set_build_kind(kind: String) -> Dictionary:
	if build_mode != null:
		build_mode.set_selected_kind(kind)
	_refresh_overlays_and_hud(true)
	return {"ok": true, "build_selected_kind": build_mode.get_selected_kind() if build_mode != null else ""}


func place_build_item(kind: String, x_in: float, y_in: float, yaw_deg: float = 0.0) -> Dictionary:
	if build_mode == null:
		return {"ok": false, "error": "BuildModeController unavailable"}
	if not (kind in ArenaLayoutModel.VALID_KINDS):
		return {"ok": false, "error": "Unknown build kind '%s'" % kind}
	build_mode.set_selected_kind(kind)
	var res := build_mode.place_at_arena_in(Vector2(x_in, y_in), yaw_deg)
	_refresh_overlays_and_hud(true)
	return res


func rotate_selected_build_item(delta_deg: float) -> Dictionary:
	if build_mode == null:
		return {"ok": false, "error": "BuildModeController unavailable"}
	var res := build_mode.rotate_selected(delta_deg)
	_refresh_overlays_and_hud(true)
	return res


func resize_selected_build_item(length_in: float, width_in: float) -> Dictionary:
	if build_mode == null:
		return {"ok": false, "error": "BuildModeController unavailable"}
	var res := build_mode.resize_selected(Vector2(length_in, width_in))
	_refresh_overlays_and_hud(true)
	return res


func resize_all_obstacles(length_in: float, width_in: float) -> Dictionary:
	if build_mode == null:
		return {"ok": false, "error": "BuildModeController unavailable"}
	var res := build_mode.resize_all_plush(Vector2(length_in, width_in))
	_refresh_overlays_and_hud(true)
	if hud != null and bool(res.get("ok", false)):
		hud.show_toast(
			"Applied caliper size %.2f x %.2f in to %d obstacle(s) (Ctrl+Z to undo)." % [
				length_in, width_in, int(res.get("updated_count", 0))
			],
			false
		)
	return res


func delete_selected_build_item() -> Dictionary:
	if build_mode == null:
		return {"ok": false, "error": "BuildModeController unavailable"}
	var ok := build_mode.delete_selected()
	_refresh_overlays_and_hud(true)
	return {"ok": ok}


func reset_camera() -> Dictionary:
	if camera_rig == null:
		return {"ok": false, "error": "CameraRig unavailable"}
	var cmode := camera_rig.reset_active_camera()
	if robot_rig != null:
		camera_rig.step_camera(0.0, robot_rig, {})
	if hud != null:
		var lbl := "Orbit" if cmode == "orbit" else ("Chase" if cmode == "chase" else ("Workshop Walk" if cmode == "walk" else "Onboard FPV"))
		hud.show_toast("Re-centered %s camera." % lbl, false)
	return {"ok": true, "camera_mode": cmode}


func reset_build_layout() -> Dictionary:
	if _world == null:
		return {"ok": false, "error": "World not initialized"}
	var was_build := build_mode != null and build_mode.is_active()
	var was_paused := _paused
	if build_mode != null and _layout != null:
		build_mode.push_undo_snapshot()
	var baseline := ArenaLayoutModel.from_world(_world)
	if _layout != null:
		_layout.restore_items_snapshot(baseline.snapshot_items())
	else:
		_layout = baseline
	if build_mode != null:
		build_mode.select_item("")
		build_mode.set_layout_model(_layout)
		build_mode.set_active(was_build)
	if arena_builder != null:
		arena_builder.rebuild_arena(_world, _layout, _movable_plush, _physical_exchange)
	_on_build_layout_changed(_layout.corridor_clearance_warnings(_robot_cfg) if _robot_cfg != null else [])
	if was_paused:
		set_paused(true)
	if hud != null:
		hud.show_toast("Restored baseline arena layout (seed %d)." % _world.seed, false)
	return {
		"ok": true,
		"build_item_count": _layout.get_items().size(),
		"build_mode_active": was_build,
		"undo_count": build_mode.get_undo_count() if build_mode != null else 0,
	}


func undo_build_edit() -> Dictionary:
	if build_mode == null:
		return {"ok": false, "error": "Build mode unavailable", "undo_count": 0, "redo_count": 0}
	var res := build_mode.undo_last_edit()
	if hud != null:
		if bool(res.get("ok", false)):
			var rem := int(res.get("undo_count", 0))
			hud.show_toast("Undid Build Mode edit (%d left)." % rem if rem > 0 else "Undid Build Mode edit.", false)
		else:
			hud.show_toast("Nothing to undo in Build Mode.", false)
	return res


func redo_build_edit() -> Dictionary:
	if build_mode == null:
		return {"ok": false, "error": "Build mode unavailable", "undo_count": 0, "redo_count": 0}
	var res := build_mode.redo_last_edit()
	if hud != null:
		if bool(res.get("ok", false)):
			var rem := int(res.get("redo_count", 0))
			hud.show_toast("Redid Build Mode edit (%d left)." % rem if rem > 0 else "Redid Build Mode edit.", false)
		else:
			hud.show_toast("Nothing to redo in Build Mode.", false)
	return res


func nudge_selected_build_item(dx_in: float, dy_in: float) -> Dictionary:
	if build_mode == null:
		return {"ok": false, "error": "Build mode unavailable"}
	return build_mode.nudge_selected(Vector2(dx_in, dy_in))


func duplicate_selected_build_item(dx_in: float = 2.0, dy_in: float = 0.0) -> Dictionary:
	if build_mode == null:
		return {"ok": false, "error": "Build mode unavailable"}
	var res := build_mode.duplicate_selected(Vector2(dx_in, dy_in))
	if hud != null and bool(res.get("ok", false)):
		hud.show_toast("Duplicated selected arena item (%s)." % str(res.get("id", "")), false)
	return res


func cycle_build_selection(step: int = 1) -> Dictionary:
	if build_mode == null:
		return {"ok": false, "id": "", "item": {}, "total": 0}
	var res := build_mode.select_next_item(step)
	if hud != null:
		hud.refresh_from_diagnostics(get_diagnostics())
	return res


func set_paused(paused_flag: bool) -> Dictionary:
	if not paused_flag and _replay_active:
		_replay_was_paused = false
		set_replay_active(false)
		return {"ok": true, "paused": _paused}
	_pause_step_ticks_remaining = 0
	if _paused == paused_flag:
		if _paused:
			_apply_pause_physics_state(true)
		return {"ok": true, "paused": _paused}
	_paused = paused_flag
	_apply_pause_physics_state(_paused)
	if not _paused:
		Engine.time_scale = _sim_speed
		Engine.max_physics_steps_per_frame = maxi(8, int(ceilf(_sim_speed * 4.0)))
	else:
		Engine.time_scale = 1.0
		Engine.max_physics_steps_per_frame = 8
	_refresh_overlays_and_hud(true)
	return {"ok": true, "paused": _paused}


func step_paused_ticks(n: int = 12) -> Dictionary:
	var ticks := clampi(n, 1, 240)
	_paused = true
	_pause_step_ticks_remaining = ticks
	_sim_accum = 0.0
	Engine.time_scale = 1.0
	Engine.max_physics_steps_per_frame = 8
	_apply_pause_physics_state(false)
	_refresh_overlays_and_hud(true)
	return {"ok": true, "paused": true, "queued_ticks": ticks}


func set_sim_speed(speed: float) -> Dictionary:
	if not is_finite(speed) or speed <= 0.0:
		return {"ok": false, "error": "Speed must be positive and finite"}
	_sim_speed = clampf(speed, 0.25, 16.0)
	if not _paused:
		Engine.time_scale = _sim_speed
		Engine.max_physics_steps_per_frame = maxi(8, int(ceilf(_sim_speed * 4.0)))
	_refresh_overlays_and_hud(true)
	return {"ok": true, "sim_speed": _sim_speed}


func set_pip_fpv_enabled(enabled: bool) -> Dictionary:
	_pip_fpv_enabled = enabled
	_refresh_overlays_and_hud(true)
	return {"ok": true, "pip_fpv_enabled": _pip_fpv_enabled}


func set_minimap_enabled(enabled: bool) -> Dictionary:
	_minimap_enabled = enabled
	_refresh_overlays_and_hud(true)
	return {"ok": true, "minimap_enabled": _minimap_enabled}


func _build_minimap_data() -> Dictionary:
	return _export_facade.build_minimap_data(self)


# ==============================================================================
# Replay, Reference Ghost & Mission-Log Playback (MainReplayGhost)
# ==============================================================================

func export_replay_json() -> String:
	return _replay_ghost.export_replay_json(self)


func import_replay_json(json_text: String) -> Dictionary:
	return _replay_ghost.import_replay_json(self, json_text)


func _build_current_replay_ghost_dict(source_tag: String, custom_label: String = "") -> Dictionary:
	return _replay_ghost.build_current_replay_ghost_dict(self, source_tag, custom_label)


func pin_reference_ghost(label: String = "") -> Dictionary:
	return _replay_ghost.pin_reference_ghost(self, label)


func clear_reference_ghost() -> Dictionary:
	return _replay_ghost.clear_reference_ghost(self)


func set_reference_ghost_visible(enabled: bool) -> Dictionary:
	return _replay_ghost.set_reference_ghost_visible(self, enabled)


func get_reference_ghost_comparison() -> Dictionary:
	return _replay_ghost.get_reference_ghost_comparison(self)


func set_replay_active(enabled: bool) -> Dictionary:
	return _replay_ghost.set_replay_active(self, enabled)


func scrub_replay_index(idx: int) -> Dictionary:
	return _replay_ghost.scrub_replay_index(self, idx)


func jump_replay_contact(direction: int = 1) -> Dictionary:
	return _replay_ghost.jump_replay_contact(self, direction)


func jump_replay_event(direction: int = 1) -> Dictionary:
	return _replay_ghost.jump_replay_event(self, direction)


func set_replay_playing(playing: bool) -> Dictionary:
	return _replay_ghost.set_replay_playing(self, playing)


func set_replay_speed(speed: float) -> Dictionary:
	return _replay_ghost.set_replay_speed(self, speed)


func fork_replay_live() -> Dictionary:
	return _replay_ghost.fork_replay_live(self)


func export_mission_log_jsonl() -> String:
	if _mission == null:
		return ""
	return _mission.export_mission_log_jsonl()


func import_mission_log_jsonl(jsonl_text: String) -> Dictionary:
	return _replay_ghost.import_mission_log_jsonl(self, jsonl_text)


func _capture_replay_live_snapshot() -> void:
	_replay_ghost.capture_replay_live_snapshot(self)


func _restore_replay_live_snapshot() -> void:
	_replay_ghost.restore_replay_live_snapshot(self)


func _apply_replay_frame(idx: int) -> void:
	_replay_ghost.apply_replay_frame(self, idx)


func _record_replay_sample(
	pose_in: Vector3,
	wheel_angles: Vector2,
	lift_m: float,
	gate_open: float,
	flag_up: bool,
	wall_contact: bool,
	vehicle_contact: bool,
	ekf_pose_in: Variant = null
) -> void:
	_replay_ghost.record_replay_sample(
		self, pose_in, wheel_angles, lift_m, gate_open, flag_up, wall_contact, vehicle_contact, ekf_pose_in
	)


static func _summarize_replay_frame(fr: Dictionary) -> Dictionary:
	return MainReplayGhost.summarize_replay_frame(fr)


# ==============================================================================
# Noise Profile, Soft-Contact, Hardware Fabrication & Save/Export (MainExportFacade)
# ==============================================================================

func set_start_flag_up(up: bool) -> Dictionary:
	_manual_flag_override = 1 if up else 0
	if arena_builder != null:
		arena_builder.set_start_flag_up(up)
	_refresh_overlays_and_hud(true)
	return {"ok": true, "start_flag_up": up}


func set_active_drawer(drawer_id: String) -> Dictionary:
	var prev_drawer := _active_drawer
	var clean := drawer_id.strip_edges().to_lower()
	if hud != null:
		hud.set_active_drawer(clean)
		_active_drawer = hud.get_active_drawer()
	else:
		_active_drawer = clean
	if _active_drawer == "soft_contact" and prev_drawer != "soft_contact" and mujoco_bridge != null:
		mujoco_bridge.update_tire_overrides(_tire_mass_g, _tire_ground_mu)
		var st := mujoco_bridge.get_state()
		if not mujoco_bridge.worker_started and int(st.get("step_count", 0)) == 0:
			var bid := str(st.get("bench_id", "tire_acquisition_bench"))
			mujoco_bridge.open_bench(bid, _robot_cfg)
	_sync_active_preset_from_state()
	_refresh_overlays_and_hud(true)
	return {"ok": true, "active_drawer": _active_drawer}


func open_soft_contact_bench(bench_id: String = "") -> Dictionary:
	if mujoco_bridge == null:
		return {"ok": false, "error": "MuJoCoBridge unavailable"}
	mujoco_bridge.update_tire_overrides(_tire_mass_g, _tire_ground_mu)
	var target := bench_id.strip_edges()
	if target.is_empty():
		target = str(mujoco_bridge.get_state().get("bench_id", "tire_acquisition_bench"))
	var res := mujoco_bridge.open_bench(target, _robot_cfg)
	_refresh_overlays_and_hud(true)
	return res


func step_soft_contact_bench(cmd: Dictionary = {}, substeps: int = 25, reset_first: bool = false) -> Dictionary:
	if mujoco_bridge == null:
		return {"ok": false, "error": "MuJoCoBridge unavailable"}
	var res := mujoco_bridge.step_bench(cmd, substeps, reset_first)
	_refresh_overlays_and_hud(true)
	return res


func reset_soft_contact_bench() -> Dictionary:
	if mujoco_bridge == null:
		return {"ok": false, "error": "MuJoCoBridge unavailable"}
	var res := mujoco_bridge.reset_bench()
	_refresh_overlays_and_hud(true)
	return res


func set_soft_contact_backend(mode: String) -> Dictionary:
	if mujoco_bridge == null:
		return {"ok": false, "error": "MuJoCoBridge unavailable"}
	var res := mujoco_bridge.set_backend(mode)
	_refresh_overlays_and_hud(true)
	return res


func set_soft_contact_sidecar_url(url: String) -> Dictionary:
	if mujoco_bridge == null:
		return {"ok": false, "error": "MuJoCoBridge unavailable"}
	var res := mujoco_bridge.set_sidecar_url(url)
	_refresh_overlays_and_hud(true)
	return res


func get_soft_contact_state() -> Dictionary:
	if mujoco_bridge == null:
		return {}
	return mujoco_bridge.get_state()


func set_touch_controls_forced(forced: Variant) -> Dictionary:
	if hud != null:
		hud.set_touch_controls_forced(forced)
	_refresh_overlays_and_hud(true)
	return {"ok": true, "mobile_touch_visible": hud.is_touch_controls_visible() if hud != null else false}


func reset_match() -> Dictionary:
	_rebuild_simulation_state(true, true, true)
	return {"ok": true, "phase": str(_last_mission_out.get("phase", "WAIT_START"))}


func import_rl_policy_json(text: String) -> Dictionary:
	if _mission == null:
		return {"ok": false, "error": "MissionController unavailable"}
	var res := _mission.load_custom_policy_json(text)
	if not bool(res.get("ok", false)):
		return res
	_controller_mode = "custom_rl_policy"
	_rebuild_simulation_state(true, true, true)
	return res


func set_hardware_noise_profile(profile_id: String) -> Dictionary:
	if not HardwareNoiseProfile.is_valid_profile(profile_id):
		return {"ok": false, "error": "Unknown hardware noise profile '%s'" % profile_id}
	var clean := HardwareNoiseProfile.normalize_profile_id(profile_id)
	_hardware_noise_profile = clean
	_last_virtual_bench.clear()
	_rebuild_simulation_state(true, true, true)
	return {
		"ok": true,
		"hardware_noise_profile": _hardware_noise_profile,
		"hardware_noise_realized": _hardware_noise_realized.duplicate(true),
	}


func import_caliper_bench_json(text: String) -> Dictionary:
	return _export_facade.import_caliper_bench_json(self, text)


func export_caliper_bench_json() -> String:
	return _export_facade.export_caliper_bench_json(self)


func export_pico2_config_py() -> String:
	return _export_facade.export_pico2_config_py(self)


func export_firmware_params_json() -> String:
	return _export_facade.export_firmware_params_json(self)


func export_deck_drill_svg() -> String:
	return HardwareBridge.format_deck_drill_svg(_robot_cfg)


func export_pico2_wiring_svg() -> String:
	return HardwareBridge.format_pico2_wiring_svg(_robot_cfg)


func export_deck_stl_bytes() -> PackedByteArray:
	return HardwareBridge.build_deck_stl_bytes(_robot_cfg)


func export_deck_stl_base64() -> String:
	return HardwareBridge.build_deck_stl_base64(_robot_cfg)


func export_caster_riser_stl_bytes() -> PackedByteArray:
	return HardwareBridge.build_caster_riser_stl_bytes(_robot_cfg)


func export_caster_riser_stl_base64() -> String:
	return HardwareBridge.build_caster_riser_stl_base64(_robot_cfg)


func export_scoop_bracket_stl_bytes() -> PackedByteArray:
	return HardwareBridge.build_scoop_bracket_stl_bytes(_robot_cfg)


func export_scoop_bracket_stl_base64() -> String:
	return HardwareBridge.build_scoop_bracket_stl_base64(_robot_cfg)


func export_deck_dxf() -> String:
	return HardwareBridge.format_deck_dxf_r12(_robot_cfg)


func export_deck_fit_report_json() -> String:
	return HardwareBridge.format_deck_fit_report_json(_robot_cfg)


func export_fabrication_zip_bytes() -> PackedByteArray:
	return _export_facade.export_fabrication_zip_bytes(self)


func export_fabrication_zip_base64() -> String:
	return _export_facade.export_fabrication_zip_base64(self)


func export_pico2_flash_bundle_zip_bytes(include_rl_policy: bool = false) -> PackedByteArray:
	return _export_facade.export_pico2_flash_bundle_zip_bytes(self, include_rl_policy)


func export_pico2_flash_bundle_zip_base64(include_rl_policy: bool = false) -> String:
	return _export_facade.export_pico2_flash_bundle_zip_base64(self, include_rl_policy)


func run_virtual_bench_preflight(opts: Dictionary = {}) -> Dictionary:
	var res := _export_facade.run_virtual_bench_preflight(self, opts)
	_last_virtual_preflight = res.duplicate(true)
	return res


func run_virtual_e02_e03_bench(opts: Dictionary = {}) -> Dictionary:
	var eff_opts := opts.duplicate(true)
	if not eff_opts.has("hardware_noise") and _hardware_noise_profile != "nominal":
		eff_opts["hardware_noise"] = HardwareNoiseProfile.sample_realization(
			_hardware_noise_profile,
			_world.seed if _world != null else 100,
			build_noise_overrides()
		)
	var res := _export_facade.run_virtual_e02_e03_bench(self, eff_opts)
	_last_virtual_bench = res
	_refresh_overlays_and_hud(true)
	return res


func export_virtual_e02_jsonl() -> String:
	if _last_virtual_bench.is_empty() or str(_last_virtual_bench.get("e02_jsonl", "")).is_empty():
		run_virtual_e02_e03_bench({})
	return str(_last_virtual_bench.get("e02_jsonl", ""))


func export_virtual_e03_jsonl() -> String:
	if _last_virtual_bench.is_empty() or str(_last_virtual_bench.get("e03_jsonl", "")).is_empty():
		run_virtual_e02_e03_bench({})
	return str(_last_virtual_bench.get("e03_jsonl", ""))


func fit_and_apply_virtual_e02_motor_cal(jsonl_text: String = "") -> Dictionary:
	var src_jsonl := jsonl_text.strip_edges()
	if src_jsonl.is_empty():
		src_jsonl = export_virtual_e02_jsonl()
	var fit_res := HardwareBridge.fit_motor_calibration_from_jsonl(src_jsonl)
	if not bool(fit_res.get("ok", false)):
		return fit_res
	var patch: Dictionary = (fit_res.get("robot_patch", {}) as Dictionary).duplicate(true)
	var mc_fit: Dictionary = fit_res.get("motor_calibration", {}) as Dictionary
	if mc_fit.has("robot_config_patch") and (mc_fit["robot_config_patch"] is Dictionary):
		var lr_p := mc_fit["robot_config_patch"] as Dictionary
		for lr_k in lr_p.keys():
			patch[lr_k] = lr_p[lr_k]
	var apply_res := apply_robot_patch(patch)
	if not bool(apply_res.get("ok", false)):
		return apply_res
	var out := fit_res.duplicate(true)
	out["gates"] = _robot_cfg.evaluate_gates() if _robot_cfg != null else {}
	out["robot_config"] = _robot_cfg.to_dict() if _robot_cfg != null else {}
	if hud != null:
		hud.show_toast("Auto-fit L/R motor-calibration/v1 applied (%s)." % str(fit_res.get("summary", "")), false)
	return out


func get_qual_card_summary() -> Dictionary:
	return MissionTelemetryLog.build_qual_card_summary(_run_history)


func get_vault_state() -> Dictionary:
	var web_has := false
	var blocked := false
	if OS.has_feature("web"):
		var raw_has: Variant = JavaScriptBridge.eval(MainExportFacade.build_local_storage_has_js(), true)
		web_has = bool(raw_has)
	return {
		"auto_restored": _vault_auto_restored,
		"has_saved": _vault_has_saved or web_has or not _vault_memory_cache.is_empty(),
		"status": _vault_last_status,
		"storage_key": MainExportFacade.VAULT_STORAGE_KEY,
		"blocked": blocked,
		"snapshot_count": _batch_cem.cem_snapshots.size() if _batch_cem != null else 0,
		"run_history_count": _run_history.size(),
	}


func save_workspace_to_vault() -> Dictionary:
	var payload_json := _export_facade.serialize_workspace_vault_json(self, PROVENANCE_NOTICE)
	_vault_memory_cache = payload_json
	var blocked := false
	var storage_err := ""
	if OS.has_feature("web"):
		var raw_res: Variant = JavaScriptBridge.eval(MainExportFacade.build_local_storage_save_js(payload_json), true)
		if raw_res is String and not str(raw_res).is_empty():
			var p := JSON.new()
			if p.parse(str(raw_res)) == OK and p.data is Dictionary:
				var d := p.data as Dictionary
				blocked = bool(d.get("blocked", false))
				storage_err = str(d.get("error", ""))
	_vault_has_saved = not blocked
	_vault_last_status = "blocked" if blocked else "saved"
	_refresh_overlays_and_hud(true)
	return {
		"ok": not blocked,
		"blocked": blocked,
		"error": storage_err,
		"bytes": payload_json.length(),
		"has_saved": _vault_has_saved,
		"status": _vault_last_status,
	}


func restore_workspace_from_vault() -> Dictionary:
	var raw_json := _vault_memory_cache
	var blocked := false
	var storage_err := ""
	if OS.has_feature("web"):
		var raw_res: Variant = JavaScriptBridge.eval(MainExportFacade.build_local_storage_load_js(), true)
		if raw_res is String and not str(raw_res).is_empty():
			var p := JSON.new()
			if p.parse(str(raw_res)) == OK and p.data is Dictionary:
				var d := p.data as Dictionary
				blocked = bool(d.get("blocked", false))
				storage_err = str(d.get("error", ""))
				if bool(d.get("ok", false)) and not str(d.get("data", "")).is_empty():
					raw_json = str(d.get("data", ""))
	if blocked:
		_vault_last_status = "blocked"
		_refresh_overlays_and_hud(true)
		return {"ok": false, "blocked": true, "error": storage_err if not storage_err.is_empty() else "Web localStorage blocked"}
	if raw_json.strip_edges().is_empty():
		_vault_last_status = "empty"
		_refresh_overlays_and_hud(true)
		return {"ok": false, "blocked": false, "error": "No saved workspace vault data found"}
	var res := _export_facade.restore_workspace_vault_json(self, raw_json)
	if bool(res.get("ok", false)):
		_vault_has_saved = true
		_vault_last_status = "restored"
	_refresh_overlays_and_hud(true)
	return res


func clear_workspace_vault() -> Dictionary:
	_vault_memory_cache = ""
	_vault_has_saved = false
	var blocked := false
	var storage_err := ""
	if OS.has_feature("web"):
		var raw_res: Variant = JavaScriptBridge.eval(MainExportFacade.build_local_storage_clear_js(), true)
		if raw_res is String and not str(raw_res).is_empty():
			var p := JSON.new()
			if p.parse(str(raw_res)) == OK and p.data is Dictionary:
				var d := p.data as Dictionary
				blocked = bool(d.get("blocked", false))
				storage_err = str(d.get("error", ""))
	_vault_last_status = "blocked" if blocked else "cleared"
	_refresh_overlays_and_hud(true)
	return {
		"ok": not blocked,
		"blocked": blocked,
		"error": storage_err,
		"has_saved": _vault_has_saved,
		"status": _vault_last_status,
	}


func export_robot_config_json() -> String:
	return _export_facade.export_robot_config_json(self)


func export_save_json() -> String:
	return _export_facade.export_save_json(self, PROVENANCE_NOTICE)


func import_save_json(text: String) -> Dictionary:
	return _export_facade.import_save_json(self, text)


func export_run_telemetry_json() -> String:
	return _export_facade.export_run_telemetry_json(self, PROVENANCE_NOTICE)


# ==============================================================================
# Internal Simulation & Scene Coordination
# ==============================================================================

func build_world_options() -> Dictionary:
	return _build_world_options()


func build_noise_overrides() -> Dictionary:
	return {
		"reflectance_scuff_dropout": _reflectance_scuff_dropout,
		"realistic_i2c_tof": _realistic_i2c_tof,
	}


func build_mission_reset_options(overrides: Dictionary = {}) -> Dictionary:
	var opts := {
		"controller_mode": _controller_mode,
		"physical_exchange": _physical_exchange,
		"contact_aware_lanes": true,
		"pit_align_entry": true,
		"catalog": _catalog,
		"hardware_noise": _hardware_noise_realized,
		"sensed_rl_enabled": _sensed_rl_enabled,
		"pico2_firmware_loop_enabled": _pico2_firmware_loop_enabled,
		"start_trigger_mode": _start_trigger_mode,
	}
	if overrides is Dictionary:
		for k in overrides.keys():
			opts[k] = overrides[k]
	return opts


func step_headless_ticks(n: int) -> Dictionary:
	var steps := maxi(0, n)
	if _mission == null or robot_rig == null:
		return get_diagnostics()

	_headless_stepping = true
	for _i in range(steps):
		_sim_ticks += 1
		_sim_time_s += FIXED_DT
		var flag_up := (_manual_flag_override == 1) if _manual_flag_override >= 0 else MissionController.compute_auto_flag_up(_sim_time_s, _start_trigger_mode, AUTO_FLAG_RAISE_S)
		if arena_builder != null:
			arena_builder.set_start_flag_up(flag_up)
		var step_state := {
			"sim_time_s": _sim_time_s,
			"flag_up": flag_up,
		}
		if _controller_mode == "manual_teleop":
			var teleop := _collect_manual_teleop_input(FIXED_DT)
			for tk in teleop.keys():
				step_state[tk] = teleop[tk]
		_last_mission_out = _mission.step(step_state, FIXED_DT)
		if sensor_overlay != null:
			var sp_pose: Vector3 = _last_mission_out.get("pose_in", Vector3.ZERO)
			var sp_ekf: Vector3 = _last_mission_out.get("ekf_pose_in", sp_pose)
			sensor_overlay.record_trail_sample(sp_pose, false, false, str(_last_mission_out.get("phase", "")), sp_ekf)
		_record_replay_sample(
			_last_mission_out.get("pose_in", Vector3.ZERO) as Vector3,
			Vector2.ZERO,
			float(_last_mission_out.get("lift_target_m", RobotRig3D.FORK_CARRY_LIFT_M)),
			float(_last_mission_out.get("gate_target_open", 0.0)),
			bool(_mission._flag_servo_up) if _mission != null else false,
			false,
			false,
			_last_mission_out.get("ekf_pose_in", _last_mission_out.get("pose_in", Vector3.ZERO))
		)
		_maybe_record_run_history()

	var final_pose: Vector3 = _last_mission_out.get("pose_in", robot_rig.get_pose_in())
	var surf_y := arena_builder.get_arena_surface_y() if arena_builder != null else ArenaBuilder.ARENA_SURFACE_Y
	var w_pos := ArenaBuilder.arena_in_to_world(final_pose.x, final_pose.y, 0.0, surf_y)
	var w_xf := Transform3D(Basis(Vector3.UP, final_pose.z), w_pos)
	_teleport_rigid_body(robot_rig, w_xf)

	robot_rig.apply_drive_command(
		0.0,
		0.0,
		float(_last_mission_out.get("lift_target_m", RobotRig3D.FORK_CARRY_LIFT_M)),
		float(_last_mission_out.get("gate_target_open", 0.0)),
		FIXED_DT
	)
	robot_rig.set_victory_flag_up(bool(_mission._flag_servo_up) if _mission != null else false)
	if arena_builder != null:
		arena_builder.set_active_pit_box_parked(bool(_mission._parked) if _mission != null else false)
	robot_rig._sync_mechanism_transforms(true)
	_sync_physical_tires(surf_y)
	robot_rig.update_ekf_ghost(_last_mission_out.get("ekf_pose_in", final_pose), _ekf_ghost_visible)
	_headless_stepping = false

	_refresh_overlays_and_hud(true)
	return get_diagnostics()


func _teleport_rigid_body(body: RigidBody3D, xf: Transform3D) -> void:
	if body == null or not is_instance_valid(body):
		return
	body.transform = xf
	body.linear_velocity = Vector3.ZERO
	body.angular_velocity = Vector3.ZERO
	if body.is_inside_tree():
		body.global_transform = xf
		PhysicsServer3D.body_set_state(body.get_rid(), PhysicsServer3D.BODY_STATE_TRANSFORM, xf)
		PhysicsServer3D.body_set_state(body.get_rid(), PhysicsServer3D.BODY_STATE_LINEAR_VELOCITY, Vector3.ZERO)
		PhysicsServer3D.body_set_state(body.get_rid(), PhysicsServer3D.BODY_STATE_ANGULAR_VELOCITY, Vector3.ZERO)


func _sync_physical_tires(surf_y: float) -> void:
	if not _physical_exchange or arena_builder == null or robot_rig == null or _mission == null:
		return
	if _mission._red_tire_carried or not robot_rig.has_pickup():
		arena_builder.seat_red_tire_on_robot(robot_rig)
	elif _mission._red_dropped:
		var red_b := arena_builder.get_red_tire()
		var drop_pos := ArenaBuilder.arena_in_to_world(
			_mission._red_tire_last_pos_in.x,
			_mission._red_tire_last_pos_in.y,
			ArenaBuilder.TIRE_THICKNESS_M * 0.5 * ArenaBuilder.M_TO_IN,
			surf_y
		)
		_teleport_rigid_body(red_b, Transform3D(Basis.IDENTITY, drop_pos))
	if _mission._blue_tire_carried and robot_rig.has_pickup():
		var blue_b := arena_builder.get_blue_tire()
		_teleport_rigid_body(blue_b, robot_rig.get_tire_pocket_transform())


func _refresh_mission_routes_for_layout() -> void:
	if _mission == null:
		return
	_mission._layout = _layout
	var prev_route := _mission._route_name
	var prev_done := _mission._route_done
	var old_frac := 0.0
	if not prev_route.is_empty() and _mission._routes.has(prev_route):
		var old_r: MissionController.RoutePath = _mission._routes[prev_route]
		if not old_r.s.is_empty() and old_r.length > 1e-6:
			var clamped_i := clampi(_mission._route_index, 0, old_r.s.size() - 1)
			old_frac = old_r.s[clamped_i] / old_r.length
	var cur_pose: Vector3 = robot_rig.get_pose_in() if robot_rig != null else _mission._sim_pose_in

	_mission._build_routes()
	if _mission.controller_mode == "sensed_recovery" and _mission._vmap != null:
		var seen := _mission._vmap.vehicles()
		if not seen.is_empty():
			_mission._rebuild_lap_route(seen)

	if not prev_route.is_empty() and _mission._routes.has(prev_route):
		_mission._route_name = prev_route
		var r: MissionController.RoutePath = _mission._routes[prev_route]
		if not r.pts.is_empty():
			var est_idx := clampi(int(roundf(old_frac * float(r.pts.size() - 1))), 0, r.pts.size() - 1)
			var win := maxi(40, int(ceilf(float(r.pts.size()) * 0.25)))
			var search_start := maxi(0, est_idx - win / 2)
			_mission._route_index = r.nearest(cur_pose.x, cur_pose.y, search_start, win)
			_mission._route_done = prev_done
			_last_mission_out["planned_path_in"] = r.pts


func _step_live_physics_tick(dt: float) -> void:
	_sim_ticks += 1
	_sim_time_s += dt
	var flag_up := (_manual_flag_override == 1) if _manual_flag_override >= 0 else MissionController.compute_auto_flag_up(_sim_time_s, _start_trigger_mode, AUTO_FLAG_RAISE_S)
	if arena_builder != null:
		arena_builder.set_start_flag_up(flag_up)

	var snap := robot_rig.get_state_snapshot()
	var state_dict := {
		"pose_in": snap.get("pose_in", Vector3.ZERO),
		"v_in_s": float(snap.get("v_in_s", 0.0)),
		"w_rad_s": float(snap.get("w_rad_s", 0.0)),
		"tilt_deg": float(snap.get("tilt_deg", 0.0)),
		"lift_height_m": float(snap.get("lift_height_m", 0.0)),
		"gate_open": float(snap.get("gate_open", 0.0)),
		"wall_contact": bool(snap.get("wall_contact", false)),
		"pit_wall_contact": bool(snap.get("pit_wall_contact", false)),
		"vehicle_contact": bool(snap.get("vehicle_contact", false)),
		"human_contact": bool(snap.get("human_contact", false)),
		"red_tire_pos_in": snap.get("red_tire_pos_in", Vector2.ZERO),
		"blue_tire_pos_in": snap.get("blue_tire_pos_in", Vector2.ZERO),
		"blue_tire_in_intake": bool(snap.get("blue_tire_in_intake", false)),
		"gate_touch": bool(snap.get("gate_touch", false)),
		"pocket_sensor_detected": bool(snap.get("pocket_sensor_detected", false)),
		"pocket_sensor_range_mm": float(snap.get("pocket_sensor_range_mm", -1.0)),
		"pocket_sensor_seated": bool(snap.get("pocket_sensor_seated", false)),
		"blue_tire_source_box": int(snap.get("blue_tire_source_box", 0)),
		"encoder_delta": snap.get("encoder_delta", Vector2.ZERO),
		"sim_time_s": _sim_time_s,
		"flag_up": flag_up,
	}
	if arena_builder != null:
		state_dict["plush_obstacles_live"] = arena_builder.get_live_plush_obstacles()

	# Avoid false red_tire_dropped during Jolt contact settle after spawn/arena rebuild
	if _tire_contact_settle_ticks > 0:
		_tire_contact_settle_ticks -= 1
	if _tire_contact_settle_ticks <= 0 and not (_mission._phase in ["WAIT_START", "SWITCH_HOLD"]):
		state_dict["red_tire_carried"] = bool(snap.get("red_tire_carried", false))
		state_dict["blue_tire_carried"] = bool(snap.get("blue_tire_carried", false))

	if _controller_mode == "manual_teleop":
		var teleop := _collect_manual_teleop_input(dt)
		for tk in teleop.keys():
			state_dict[tk] = teleop[tk]

	_last_mission_out = _mission.step(state_dict, dt)
	var live_ekf_pose: Vector3 = _last_mission_out.get("ekf_pose_in", state_dict["pose_in"]) as Vector3
	if sensor_overlay != null:
		sensor_overlay.record_trail_sample(
			state_dict["pose_in"] as Vector3,
			bool(state_dict["wall_contact"]),
			bool(state_dict["vehicle_contact"]),
			str(_last_mission_out.get("phase", "")),
			live_ekf_pose
		)
	_maybe_record_run_history()
	robot_rig.apply_drive_command(
		float(_last_mission_out.get("v_cmd", 0.0)),
		float(_last_mission_out.get("w_cmd", 0.0)),
		float(_last_mission_out.get("lift_target_m", 0.0)),
		float(_last_mission_out.get("gate_target_open", 0.0)),
		dt
	)
	robot_rig.set_victory_flag_up(bool(_mission._flag_servo_up) if _mission != null else false)
	if procedural_audio != null and _audio_enabled:
		var audio_ldf_raw: Variant = snap.get("last_drive_forces", {})
		var audio_ldf: Dictionary = (audio_ldf_raw as Dictionary) if (audio_ldf_raw is Dictionary) else {}
		procedural_audio.update_telemetry({
			"left_pwm": float(_last_mission_out.get("v_cmd", 0.0)),
			"right_pwm": float(_last_mission_out.get("w_cmd", 0.0)),
			"speed_ips": float(snap.get("v_in_s", 0.0)),
			"slip_ratio": float(audio_ldf.get("slip_ratio", 0.0)),
			"wall_contact": bool(state_dict.get("wall_contact", false)),
			"plush_contact": bool(state_dict.get("vehicle_contact", false)),
			"lap_count": int(_last_mission_out.get("laps", 0)),
			"flag_raised": bool(_mission._flag_servo_up) if _mission != null else false,
		})
	if arena_builder != null:
		arena_builder.set_active_pit_box_parked(bool(_mission._parked) if _mission != null else false)
	if not _headless_sweep_mode:
		robot_rig.update_ekf_ghost(
			_last_mission_out.get("ekf_pose_in", snap.get("pose_in", Vector3.ZERO)),
			_ekf_ghost_visible
		)
	_record_replay_sample(
		state_dict["pose_in"] as Vector3,
		snap.get("wheel_angles_rad", Vector2.ZERO) as Vector2,
		float(state_dict["lift_height_m"]),
		float(state_dict["gate_open"]),
		bool(_mission._flag_servo_up) if _mission != null else false,
		bool(state_dict["wall_contact"]),
		bool(state_dict["vehicle_contact"]),
		live_ekf_pose
	)


func _rebuild_simulation_state(
	rebuild_arena_flag: bool,
	rebuild_robot_flag: bool,
	reset_mission_flag: bool
) -> void:
	if _headless_sweep_mode:
		_visual_tier = "tier0"
		if _asset_library != null:
			_asset_library.set_visual_tier("tier0")

	if reset_mission_flag:
		_saved_body_velocities.clear()
		_replay_active = false
		_replay_playing = false
		_replay_index = 0
		_replay_play_time_s = 0.0
		_replay_live_snapshot.clear()
		_live_replay_backup = null
		_imported_replay_meta.clear()
		if _replay != null:
			_replay.clear()
		_sim_time_s = 0.0
		_sim_ticks = 0
		_sim_accum = 0.0
		_run_recorded_this_match = false
		_manual_flag_override = -1
		_manual_lift_target_m = RobotRig3D.FORK_CARRY_LIFT_M if (_robot_cfg != null and _robot_cfg.has_pickup) else 0.0
		_manual_gate_open = 0.0
		if sensor_overlay != null:
			sensor_overlay.clear_driven_trail()

	var start_c := Vector2(19.479, 39.0)
	if _world != null and _world.start_box_in.has("center_in"):
		start_c = _world.start_box_in["center_in"]
	var spawn_pose := Vector3(start_c.x, start_c.y, 0.0)

	var seed_for_noise := _world.seed if _world != null else 100
	_hardware_noise_realized = HardwareNoiseProfile.sample_realization(_hardware_noise_profile, seed_for_noise, build_noise_overrides())
	var init_flag_up := MissionController.compute_auto_flag_up(0.0, _start_trigger_mode, AUTO_FLAG_RAISE_S)

	if rebuild_arena_flag and arena_builder != null:
		arena_builder.set_start_flag_up(init_flag_up)
		arena_builder.rebuild_arena(_world, _layout, _movable_plush, _physical_exchange)
		if not bool(_hardware_noise_realized.get("is_nominal", true)):
			arena_builder.apply_plush_noise(
				float(_hardware_noise_realized.get("plush_mass_scale", 1.0)),
				float(_hardware_noise_realized.get("plush_friction_scale", 1.0))
			)
		_tire_contact_settle_ticks = 4

	if rebuild_robot_flag and robot_rig != null:
		robot_rig.set_arena_refs(arena_builder)
		robot_rig.set_hardware_noise(_hardware_noise_realized)
		var surf_y := arena_builder.get_arena_surface_y() if arena_builder != null else ArenaBuilder.ARENA_SURFACE_Y
		robot_rig.rebuild_from_config(_robot_cfg, spawn_pose, surf_y)
		robot_rig.set_victory_flag_up(false)
		robot_rig.set_exploded_factor(_exploded_factor)
		robot_rig.set_sizing_box_visible(_sizing_box_visible)

	if arena_builder != null and robot_rig != null and _physical_exchange:
		arena_builder.seat_red_tire_on_robot(robot_rig)

	if reset_mission_flag and _mission != null:
		_mission.reset(_world, _robot_cfg, _layout, build_mission_reset_options())
		_last_mission_out = _mission.step({
			"sim_time_s": 0.0,
			"pose_in": spawn_pose,
			"flag_up": init_flag_up,
		}, 0.0)
		if robot_rig != null and not _headless_sweep_mode:
			robot_rig.update_ekf_ghost(spawn_pose, _ekf_ghost_visible)
		_record_replay_sample(
			spawn_pose,
			Vector2.ZERO,
			RobotRig3D.FORK_CARRY_LIFT_M if (_robot_cfg != null and _robot_cfg.has_pickup) else 0.0,
			0.0,
			false,
			false,
			false
		)

	if mujoco_bridge != null and mujoco_bridge.adapter != null and _robot_cfg != null:
		mujoco_bridge.adapter.update_robot_params(_export_facade.to_json_safe(_robot_cfg.to_mujoco_params({
			"pit_fixture_enabled": _pit_fixture_enabled,
			"tire_mass_g": _tire_mass_g,
			"tire_ground_mu": _tire_ground_mu,
		})) as Dictionary)

	if build_mode != null:
		build_mode.bind(arena_builder, _layout, _world, _robot_cfg, _movable_plush, _physical_exchange)

	if not _headless_sweep_mode:
		_apply_quality_and_overlay_bindings()
	if _paused:
		_apply_pause_physics_state(true)
	if not _headless_sweep_mode:
		_refresh_overlays_and_hud(true)


func _apply_quality_and_overlay_bindings() -> void:
	if sensor_overlay != null:
		var roots: Array = []
		if arena_builder != null:
			roots.append(arena_builder)
		if robot_rig != null:
			roots.append(robot_rig)
		sensor_overlay.set_collider_roots(roots)
		sensor_overlay.set_layout_model(_layout)
	if quality_manager != null:
		quality_manager.apply_preset(_quality_preset, get_world_environment(), get_sun_light(), self)


func _apply_pause_physics_state(paused_flag: bool) -> void:
	var bodies: Array[RigidBody3D] = []
	if robot_rig != null and is_instance_valid(robot_rig):
		bodies.append(robot_rig)
		robot_rig.set_physics_process(not paused_flag)
	if arena_builder != null:
		for pb in arena_builder.get_plush_bodies():
			if is_instance_valid(pb):
				bodies.append(pb)
		var rt := arena_builder.get_red_tire()
		if rt != null and is_instance_valid(rt):
			bodies.append(rt)
		var bt := arena_builder.get_blue_tire()
		if bt != null and is_instance_valid(bt):
			bodies.append(bt)

	if paused_flag:
		var kept_vels: Dictionary = {}
		for body in bodies:
			var bid := body.get_instance_id()
			if _saved_body_velocities.has(bid):
				kept_vels[bid] = _saved_body_velocities[bid]
			else:
				kept_vels[bid] = [body.linear_velocity, body.angular_velocity]
			body.freeze_mode = RigidBody3D.FREEZE_MODE_STATIC
			body.freeze = true
		_saved_body_velocities = kept_vels
	else:
		for body in bodies:
			var bid := body.get_instance_id()
			var is_frozen_plush := (not _movable_plush) and body.is_in_group("plush_obstacle")
			body.freeze_mode = RigidBody3D.FREEZE_MODE_STATIC
			body.freeze = is_frozen_plush
			if not is_frozen_plush and _saved_body_velocities.has(bid):
				var vpair: Array = _saved_body_velocities[bid]
				body.linear_velocity = vpair[0]
				body.angular_velocity = vpair[1]
				body.sleeping = false
		_saved_body_velocities.clear()


func _update_overlays() -> void:
	if sensor_overlay == null:
		return
	var snap := robot_rig.get_state_snapshot() if robot_rig != null else {}
	snap["sensor_height_in"] = _robot_cfg.sensor_height_in if _robot_cfg != null else 4.5
	snap["has_camera"] = _robot_cfg.has_camera if _robot_cfg != null else true
	snap["camera_mode"] = camera_rig.get_mode() if camera_rig != null else "orbit"
	snap["controller_mode"] = _controller_mode
	snap["ekf_ghost_visible"] = _ekf_ghost_visible
	snap["replay_active"] = _replay_active
	snap["layout"] = _layout
	var warnings := build_mode.get_clearance_warnings() if build_mode != null else []
	var surf_y := arena_builder.get_arena_surface_y() if arena_builder != null else ArenaBuilder.ARENA_SURFACE_Y
	if _reference_ghost_visible and not _reference_ghost.is_empty():
		var active_t_ov := _replay_play_time_s if _replay_active else _sim_time_s
		var matched_ov := MatchReplay.sample_ghost_at_time(_reference_ghost, active_t_ov)
		var g_pose: Variant = matched_ov.get("pose_in", null)
		var rg_ch_ov := str(_reference_ghost.get("chassis_id", ""))
		var rg_w_ov := 8.5 if rg_ch_ov.contains("8_5") else 10.0
		var g_rad := 0.5 * float(_reference_ghost.get("chassis_width_in", rg_w_ov))
		sensor_overlay.set_reference_ghost_trail(
			_reference_ghost.get("trail_points", PackedVector2Array()) as PackedVector2Array,
			g_pose,
			g_rad
		)
	sensor_overlay.update_overlays(snap, _last_mission_out, warnings, _world, surf_y)


func _refresh_overlays_and_hud(push_js: bool) -> void:
	if _headless_sweep_mode:
		return
	_update_overlays()
	if hud != null:
		hud.refresh_from_diagnostics(get_diagnostics())
	if push_js:
		_push_js_bridge_state()


func _collect_manual_teleop_input(dt: float) -> Dictionary:
	var v_cmd := 0.0
	var w_cmd := 0.0
	var text_focused := hud != null and hud.is_text_input_focused()
	var walk_mode := camera_rig != null and camera_rig.get_mode() == "walk"

	if not text_focused and not walk_mode:
		var fwd := (1.0 if Input.is_action_pressed("move_forward") else 0.0) - (1.0 if Input.is_action_pressed("move_back") else 0.0)
		var turn := (1.0 if Input.is_action_pressed("move_left") else 0.0) - (1.0 if Input.is_action_pressed("move_right") else 0.0)
		v_cmd += fwd
		w_cmd += turn
		if Input.is_action_pressed("lift_up"):
			_manual_lift_target_m = clampf(_manual_lift_target_m + RobotRig3D.LIFT_SPEED_M_S * dt, 0.0, 0.12)
		if Input.is_action_pressed("lift_down"):
			_manual_lift_target_m = clampf(_manual_lift_target_m - RobotRig3D.LIFT_SPEED_M_S * dt, 0.0, 0.12)
		if Input.is_action_pressed("brake_estop"):
			v_cmd = 0.0
			w_cmd = 0.0

		var pads := Input.get_connected_joypads()
		if not pads.is_empty():
			var jid := int(pads[0])
			var joy_fwd := -Input.get_joy_axis(jid, JOY_AXIS_LEFT_Y)
			var joy_turn := -Input.get_joy_axis(jid, JOY_AXIS_RIGHT_X)
			if absf(joy_turn) < 0.05:
				joy_turn = -Input.get_joy_axis(jid, JOY_AXIS_LEFT_X)
			var joy_lift_up := Input.get_joy_axis(jid, JOY_AXIS_TRIGGER_RIGHT)
			var joy_lift_dn := Input.get_joy_axis(jid, JOY_AXIS_TRIGGER_LEFT)
			var joy_gate := Input.is_joy_button_pressed(jid, JOY_BUTTON_A)
			var joy_estop := Input.is_joy_button_pressed(jid, JOY_BUTTON_B)
			var gp := apply_gamepad_sample(joy_fwd, joy_turn, joy_lift_up, joy_lift_dn, joy_gate, joy_estop, 0.16, dt)
			v_cmd += float(gp.get("v_cmd", 0.0))
			w_cmd += float(gp.get("w_cmd", 0.0))
			if bool(gp.get("estop", false)):
				v_cmd = 0.0
				w_cmd = 0.0

	if hud != null and not walk_mode:
		var virt := hud.get_virtual_drive_input()
		v_cmd = clampf(v_cmd + float(virt.get("forward", 0.0)), -1.0, 1.0)
		w_cmd = clampf(w_cmd + float(virt.get("turn", 0.0)), -1.0, 1.0)
		var ldir := int(virt.get("lift_dir", 0))
		if ldir != 0:
			_manual_lift_target_m = clampf(_manual_lift_target_m + float(ldir) * RobotRig3D.LIFT_SPEED_M_S * dt, 0.0, 0.12)
		if bool(virt.get("gate_toggle", false)):
			_manual_gate_open = 0.0 if _manual_gate_open >= 0.5 else 1.0

	return {
		"manual_v": clampf(v_cmd, -1.0, 1.0),
		"manual_w": clampf(w_cmd, -1.0, 1.0),
		"manual_lift_target_m": _manual_lift_target_m,
		"manual_gate_open": _manual_gate_open,
	}


static func _shape_gamepad_axis(raw: float, deadzone: float = 0.16) -> float:
	var mag := absf(raw)
	if mag <= deadzone:
		return 0.0
	var norm := clampf((mag - deadzone) / maxf(0.05, 1.0 - deadzone), 0.0, 1.0)
	return norm * signf(raw)


func apply_gamepad_sample(
	joy_fwd: float,
	joy_turn: float,
	joy_lift_up: float = 0.0,
	joy_lift_down: float = 0.0,
	joy_gate_pressed: bool = false,
	joy_estop: bool = false,
	deadzone: float = 0.16,
	dt: float = FIXED_DT
) -> Dictionary:
	var v_out := _shape_gamepad_axis(joy_fwd, deadzone)
	var w_out := _shape_gamepad_axis(joy_turn, deadzone)
	var up_sh := _shape_gamepad_axis(joy_lift_up, deadzone)
	var dn_sh := _shape_gamepad_axis(joy_lift_down, deadzone)
	if up_sh > 0.0 or dn_sh > 0.0:
		_manual_lift_target_m = clampf(_manual_lift_target_m + (up_sh - dn_sh) * RobotRig3D.LIFT_SPEED_M_S * dt, 0.0, 0.12)
	if joy_gate_pressed and not _gamepad_gate_prev:
		_manual_gate_open = 0.0 if _manual_gate_open >= 0.5 else 1.0
	_gamepad_gate_prev = joy_gate_pressed
	if joy_estop:
		v_out = 0.0
		w_out = 0.0
	return {
		"v_cmd": v_out,
		"w_cmd": w_out,
		"lift_target_m": _manual_lift_target_m,
		"gate_open": _manual_gate_open,
		"estop": joy_estop,
	}


func _collect_camera_input(real_dt: float) -> Dictionary:
	var out := {}
	if camera_rig == null or camera_rig.get_mode() != "walk":
		return out
	var text_focused := hud != null and hud.is_text_input_focused()
	var walk_fwd := 0.0
	var walk_strafe := 0.0
	if not text_focused:
		walk_fwd = (1.0 if Input.is_action_pressed("move_forward") else 0.0) - (1.0 if Input.is_action_pressed("move_back") else 0.0)
		walk_strafe = (1.0 if Input.is_action_pressed("move_right") else 0.0) - (1.0 if Input.is_action_pressed("move_left") else 0.0)
		out["sprint"] = Input.is_action_pressed("sprint")
		out["crouch"] = Input.is_action_pressed("crouch")
	if hud != null:
		var virt := hud.get_virtual_drive_input()
		walk_fwd = clampf(walk_fwd + float(virt.get("forward", 0.0)), -1.0, 1.0)
		walk_strafe = clampf(walk_strafe + float(virt.get("strafe", 0.0)), -1.0, 1.0)
		var ldir := int(virt.get("lift_dir", 0))
		if ldir != 0 and _controller_mode == "manual_teleop":
			_manual_lift_target_m = clampf(_manual_lift_target_m + float(ldir) * RobotRig3D.LIFT_SPEED_M_S * real_dt, 0.0, 0.12)
	out["walk_forward"] = walk_fwd
	out["walk_strafe"] = walk_strafe
	return out


func _handle_hotkey(ke: InputEventKey) -> bool:
	if ke.keycode == KEY_ESCAPE and hud != null:
		if hud.is_help_modal_visible():
			hud.set_help_modal_visible(false)
			return true
		if not hud.get_active_drawer().is_empty():
			hud.set_active_drawer("")
			return true
	if ke.keycode == KEY_ESCAPE and _replay_active:
		set_replay_active(false)
		return true
	if ke.keycode == KEY_I and not ke.ctrl_pressed and not ke.meta_pressed and not ke.alt_pressed:
		set_pip_fpv_enabled(not _pip_fpv_enabled)
		if hud != null:
			hud.show_toast("Onboard PiP FPV: %s (press I to toggle)." % ("ON" if _pip_fpv_enabled else "OFF"), false)
		return true
	if ke.keycode == KEY_M and not ke.ctrl_pressed and not ke.meta_pressed and not ke.alt_pressed:
		set_minimap_enabled(not _minimap_enabled)
		if hud != null:
			hud.show_toast("2D Tactical Minimap: %s (press M to toggle)." % ("ON" if _minimap_enabled else "OFF"), false)
		return true
	if (
		(ke.keycode == KEY_H or ke.keycode == KEY_QUESTION or (ke.keycode == KEY_SLASH and ke.shift_pressed))
		and not ke.ctrl_pressed and not ke.meta_pressed and not ke.alt_pressed
		and hud != null
	):
		hud.toggle_help_modal()
		return true
	if ke.is_action_pressed("camera_1"):
		set_camera_mode("orbit")
		return true
	if ke.is_action_pressed("camera_2"):
		set_camera_mode("chase")
		return true
	if ke.is_action_pressed("camera_3"):
		set_camera_mode("onboard")
		return true
	if ke.is_action_pressed("camera_4"):
		set_camera_mode("walk")
		return true
	if (ke.keycode == KEY_0 or ke.keycode == KEY_KP_0 or ke.keycode == KEY_HOME) and not ke.ctrl_pressed and not ke.meta_pressed and not ke.alt_pressed:
		reset_camera()
		return true
	if ke.is_action_pressed("toggle_camera") and camera_rig != null and camera_rig.get_mode() == "walk":
		toggle_walk_perspective()
		return true
	if ke.is_action_pressed("toggle_build"):
		set_build_mode(not (build_mode != null and build_mode.is_active()))
		return true
	if ke.is_action_pressed("toggle_pause"):
		set_paused(not _paused)
		return true
	if ke.keycode == KEY_PERIOD and not ke.ctrl_pressed and not ke.meta_pressed and not ke.alt_pressed:
		step_paused_ticks(1 if ke.shift_pressed else 12)
		return true
	if ke.is_action_pressed("toggle_gate") and _controller_mode == "manual_teleop":
		_manual_gate_open = 0.0 if _manual_gate_open >= 0.5 else 1.0
		return true
	if ke.keycode == KEY_K and not ke.ctrl_pressed and not ke.meta_pressed and not ke.alt_pressed:
		if _replay_active:
			fork_replay_live()
			return true
	if ke.keycode == KEY_U and not ke.ctrl_pressed and not ke.meta_pressed and not ke.alt_pressed:
		set_audio_enabled(not _audio_enabled)
		if hud != null:
			hud.show_toast("Telemetry Audio: %s (press U to toggle)." % ("ON" if _audio_enabled else "OFF"), false)
		return true
	if build_mode != null and build_mode.is_active():
		if (ke.ctrl_pressed or ke.meta_pressed) and ((ke.keycode == KEY_Y and not ke.shift_pressed) or (ke.keycode == KEY_Z and ke.shift_pressed)):
			redo_build_edit()
			return true
		if ke.keycode == KEY_Z and (ke.ctrl_pressed or ke.meta_pressed) and not ke.shift_pressed:
			undo_build_edit()
			return true
		if ke.keycode == KEY_D and (ke.ctrl_pressed or ke.meta_pressed) and not ke.shift_pressed:
			if not build_mode.get_selected_id().is_empty():
				duplicate_selected_build_item()
				return true
		if ke.keycode == KEY_TAB and not ke.ctrl_pressed and not ke.meta_pressed and not ke.alt_pressed:
			cycle_build_selection(-1 if ke.shift_pressed else 1)
			return true
		if not ke.ctrl_pressed and not ke.meta_pressed and not ke.alt_pressed and not build_mode.get_selected_id().is_empty():
			var step_in := 0.1 if ke.shift_pressed else 0.5
			if ke.keycode == KEY_LEFT:
				nudge_selected_build_item(-step_in, 0.0)
				return true
			if ke.keycode == KEY_RIGHT:
				nudge_selected_build_item(step_in, 0.0)
				return true
			if ke.keycode == KEY_UP:
				nudge_selected_build_item(0.0, step_in)
				return true
			if ke.keycode == KEY_DOWN:
				nudge_selected_build_item(0.0, -step_in)
				return true
		if ke.keycode == KEY_BRACKETLEFT:
			rotate_selected_build_item(-15.0)
			return true
		if ke.keycode == KEY_BRACKETRIGHT or ke.keycode == KEY_R:
			rotate_selected_build_item(15.0)
			return true
		if ke.keycode == KEY_DELETE or ke.keycode == KEY_BACKSPACE:
			delete_selected_build_item()
			return true
	elif ke.keycode == KEY_R and not ke.ctrl_pressed and not ke.meta_pressed and not ke.alt_pressed:
		reset_match()
		return true
	elif ke.keycode == KEY_BRACKETLEFT and not ke.ctrl_pressed and not ke.meta_pressed and not ke.alt_pressed:
		var wid_p := _world.world_id if _world != null else "world-ccw-line-sq-adv-align"
		var cur_sp := _world.seed if _world != null else 100
		var prv_s := 119 if (cur_sp <= 100 or cur_sp > 119) else (cur_sp - 1)
		set_world(wid_p, prv_s)
		return true
	elif ke.keycode == KEY_BRACKETRIGHT and not ke.ctrl_pressed and not ke.meta_pressed and not ke.alt_pressed:
		var wid_n := _world.world_id if _world != null else "world-ccw-line-sq-adv-align"
		var cur_sn := _world.seed if _world != null else 100
		var nxt_s := 100 if (cur_sn < 100 or cur_sn >= 119) else (cur_sn + 1)
		set_world(wid_n, nxt_s)
		return true
	elif (ke.keycode == KEY_EQUAL or ke.keycode == KEY_KP_ADD) and not ke.ctrl_pressed and not ke.meta_pressed and not ke.alt_pressed:
		var sp_up: Array[float] = [0.5, 1.0, 2.0, 4.0, 8.0]
		var idx_u := 1
		for i in range(sp_up.size()):
			if absf(_sim_speed - sp_up[i]) < 0.05:
				idx_u = i
				break
		set_sim_speed(sp_up[mini(idx_u + 1, sp_up.size() - 1)])
		return true
	elif (ke.keycode == KEY_MINUS or ke.keycode == KEY_KP_SUBTRACT) and not ke.ctrl_pressed and not ke.meta_pressed and not ke.alt_pressed:
		var sp_dn: Array[float] = [0.5, 1.0, 2.0, 4.0, 8.0]
		var idx_d := 1
		for i in range(sp_dn.size()):
			if absf(_sim_speed - sp_dn[i]) < 0.05:
				idx_d = i
				break
		set_sim_speed(sp_dn[maxi(idx_d - 1, 0)])
		return true
	return false


func _maybe_record_run_history() -> void:
	_export_facade.maybe_record_run_history(self, MAX_RUN_HISTORY)


func _handle_build_pointer_input(event: InputEvent) -> bool:
	var cam := camera_rig.get_active_camera() if camera_rig != null else null
	if cam == null:
		return false
	if event is InputEventMouseButton:
		var mb := event as InputEventMouseButton
		if mb.button_index == MOUSE_BUTTON_LEFT:
			if mb.pressed:
				var res := build_mode.handle_pointer_press(cam, mb.position)
				return bool(res.get("handled", false))
			else:
				build_mode.handle_pointer_release()
				return false
	elif event is InputEventMouseMotion:
		var mm := event as InputEventMouseMotion
		if Input.is_mouse_button_pressed(MOUSE_BUTTON_LEFT):
			return build_mode.handle_pointer_drag(cam, mm.position)
	return false


func _handle_camera_pointer_input(event: InputEvent) -> void:
	if camera_rig == null:
		return
	if event is InputEventMouseButton:
		var mb := event as InputEventMouseButton
		if mb.button_index == MOUSE_BUTTON_LEFT:
			_left_drag_active = mb.pressed
		elif mb.button_index == MOUSE_BUTTON_MIDDLE:
			_middle_drag_active = mb.pressed
		elif mb.button_index == MOUSE_BUTTON_RIGHT:
			_right_drag_active = mb.pressed
		elif mb.pressed and mb.button_index == MOUSE_BUTTON_WHEEL_UP:
			camera_rig.orbit_zoom(-0.22)
		elif mb.pressed and mb.button_index == MOUSE_BUTTON_WHEEL_DOWN:
			camera_rig.orbit_zoom(0.22)
	elif event is InputEventMouseMotion:
		var mm := event as InputEventMouseMotion
		if _middle_drag_active or (_left_drag_active and mm.shift_pressed):
			camera_rig.orbit_pan(mm.relative)
		elif _right_drag_active or (_left_drag_active and not (build_mode != null and build_mode.is_active())):
			camera_rig.orbit_drag(mm.relative)
	elif event is InputEventScreenDrag:
		var sd := event as InputEventScreenDrag
		camera_rig.orbit_drag(sd.relative)


func _connect_signals() -> void:
	if build_mode != null:
		if not build_mode.layout_changed.is_connected(_on_build_layout_changed):
			build_mode.layout_changed.connect(_on_build_layout_changed)
		if not build_mode.selection_changed.is_connected(_on_build_selection_changed):
			build_mode.selection_changed.connect(_on_build_selection_changed)
	if hud != null:
		if not hud.preset_requested.is_connected(apply_preset):
			hud.preset_requested.connect(apply_preset)
		if not hud.drawer_changed.is_connected(_on_hud_drawer_changed):
			hud.drawer_changed.connect(_on_hud_drawer_changed)
	if mujoco_bridge != null:
		if not mujoco_bridge.snapshot_updated.is_connected(_on_mujoco_snapshot_updated):
			mujoco_bridge.snapshot_updated.connect(_on_mujoco_snapshot_updated)


func _on_build_layout_changed(_warnings: Array[Dictionary]) -> void:
	_tire_contact_settle_ticks = 4
	var surf_y := arena_builder.get_arena_surface_y() if arena_builder != null else ArenaBuilder.ARENA_SURFACE_Y
	if _sim_time_s < 0.001 and _mission != null:
		var init_flag_b := MissionController.compute_auto_flag_up(0.0, _start_trigger_mode, AUTO_FLAG_RAISE_S)
		_mission.reset(_world, _robot_cfg, _layout, build_mission_reset_options())
		_last_mission_out = _mission.step({
			"sim_time_s": 0.0,
			"pose_in": robot_rig.get_pose_in() if robot_rig != null else Vector3(19.479, 39.0, 0.0),
			"flag_up": init_flag_b,
		}, 0.0)
	elif _mission != null:
		_refresh_mission_routes_for_layout()
	_sync_physical_tires(surf_y)
	_apply_quality_and_overlay_bindings()
	if _paused:
		_apply_pause_physics_state(true)
	_refresh_overlays_and_hud(true)


func _on_build_selection_changed(_item_id: String, _item: Dictionary) -> void:
	_refresh_overlays_and_hud(true)


func _on_hud_drawer_changed(drawer_id: String) -> void:
	_active_drawer = drawer_id
	_sync_active_preset_from_state()
	if hud != null:
		hud.set_active_preset_highlight(_active_preset)
	_push_js_bridge_state()


func _on_mujoco_snapshot_updated(_state: Dictionary) -> void:
	if not is_ready:
		return
	if hud != null:
		hud.refresh_from_diagnostics(get_diagnostics())
	_push_js_bridge_state()


func _ensure_child_node(node_name: String, script_cls: Variant) -> Node:
	var existing := get_node_or_null(node_name)
	if existing != null:
		return existing
	var created: Node = script_cls.new()
	created.name = node_name
	add_child(created)
	return created


func _mark_input_handled() -> void:
	if is_inside_tree():
		var vp := get_viewport()
		if vp != null:
			vp.set_input_as_handled()


# ==============================================================================
# Browser Batch Sweep, Paired-CRN Duel & Browser CEM (MainBatchCem)
# ==============================================================================

func start_batch_sweep(
	seeds_raw: Variant = null,
	noise_profile_id: String = "",
	label: String = ""
) -> Dictionary:
	return _batch_cem.start_batch_sweep(self, seeds_raw, noise_profile_id, label)


func start_batch_duel(
	ctrl_a: String = "",
	ctrl_b: String = "rl_compact_8_5_policy",
	seeds_raw: Variant = null,
	noise_profile_id: String = "",
	label: String = "",
	policy_json_a: String = "",
	policy_json_b: String = "",
	source_policy_id_a: String = "",
	source_policy_id_b: String = ""
) -> Dictionary:
	return _batch_cem.start_batch_duel(
		self, ctrl_a, ctrl_b, seeds_raw, noise_profile_id, label,
		policy_json_a, policy_json_b, source_policy_id_a, source_policy_id_b
	)


func cancel_batch_sweep() -> Dictionary:
	return _batch_cem.cancel_batch_sweep(self)


func verify_batch_seeds_in_jolt(seeds_raw: Variant = null, opts: Dictionary = {}) -> Dictionary:
	return _batch_cem.verify_batch_seeds_in_jolt(self, seeds_raw, opts)


func step_jolt_verify_budget(max_ticks: int = 1) -> Dictionary:
	return _batch_cem.step_jolt_verify_budget(self, max_ticks)


func step_batch_sweep_budget(max_ticks: int = BATCH_SWEEP_TICKS_PER_FRAME) -> Dictionary:
	return _batch_cem.step_batch_sweep_budget(self, max_ticks)


func set_orbit_viewpoint(preset_id: String) -> Dictionary:
	if camera_rig == null:
		return {"ok": false, "error": "CameraRig unavailable"}
	if not camera_rig.set_orbit_viewpoint(preset_id, false):
		return {"ok": false, "error": "Unknown orbit viewpoint: %s" % preset_id}
	_refresh_overlays_and_hud(true)
	_push_js_bridge_state()
	return {"ok": true, "orbit_viewpoint": camera_rig.get_orbit_viewpoint(), "camera_mode": camera_rig.get_mode()}


func set_lighting_mood(mood_id: String) -> Dictionary:
	if arena_builder == null:
		return {"ok": false, "error": "ArenaBuilder unavailable"}
	if not arena_builder.set_lighting_mood(mood_id):
		return {"ok": false, "error": "Unknown lighting mood: %s" % mood_id}
	_refresh_overlays_and_hud(true)
	_push_js_bridge_state()
	return {"ok": true, "lighting_mood": arena_builder.get_lighting_mood()}


func get_batch_sweep_contacts() -> Array[Dictionary]:
	return _batch_cem.get_batch_sweep_contacts()


func get_batch_sweep_state() -> Dictionary:
	return _batch_cem.get_batch_sweep_state()


func export_batch_sweep_csv() -> String:
	return _batch_cem.export_batch_sweep_csv()


func export_batch_sweep_markdown() -> String:
	return _batch_cem.export_batch_sweep_markdown()


func get_batch_duel_state() -> Dictionary:
	return _batch_cem.get_batch_duel_state()


func export_batch_duel_markdown() -> String:
	return _batch_cem.export_batch_duel_markdown()


func start_browser_cem_train(
	generations: int = 4,
	pop_size: int = 8,
	train_seeds: Variant = null,
	master_seed: int = 42,
	preset_id: String = ""
) -> Dictionary:
	return _batch_cem.start_browser_cem_train(self, generations, pop_size, train_seeds, master_seed, preset_id)


func start_browser_cem_preset(
	preset_id: String = "quick_demo",
	master_seed: int = 42
) -> Dictionary:
	return _batch_cem.start_browser_cem_preset(self, preset_id, master_seed)


func list_browser_cem_snapshots() -> Array[Dictionary]:
	return _batch_cem.list_browser_cem_snapshots(self)


func select_browser_cem_snapshot(policy_id: String, load_live: bool = true) -> Dictionary:
	return _batch_cem.select_browser_cem_snapshot(self, policy_id, load_live)


func duel_browser_cem_snapshots(
	policy_id_a: String,
	policy_id_b: String,
	seeds_raw: Variant = null,
	noise_profile_id: String = ""
) -> Dictionary:
	return _batch_cem.duel_browser_cem_snapshots(self, policy_id_a, policy_id_b, seeds_raw, noise_profile_id)


func cancel_browser_cem_train() -> Dictionary:
	return _batch_cem.cancel_browser_cem_train(self)


func step_browser_cem_budget(max_ticks: int = CEM_TRAIN_TICKS_PER_FRAME) -> Dictionary:
	return _batch_cem.step_browser_cem_budget(self, max_ticks)


func get_browser_cem_state() -> Dictionary:
	return _batch_cem.get_browser_cem_state(self)


func export_browser_cem_policy_json() -> String:
	return _batch_cem.export_browser_cem_policy_json()


func load_browser_cem_policy() -> Dictionary:
	return _batch_cem.load_browser_cem_policy(self)


func duel_browser_cem_vs_classical(
	seeds_raw: Variant = null,
	noise_profile_id: String = ""
) -> Dictionary:
	return _batch_cem.duel_browser_cem_vs_classical(self, seeds_raw, noise_profile_id)


# ==============================================================================
# Web JS Bridge (MainJsBridge)
# ==============================================================================

func _build_js_bridge_state() -> Dictionary:
	return _js_bridge.build_js_bridge_state(self, PROVENANCE_NOTICE)


func _soft_contact_state_to_js(st: Dictionary) -> Dictionary:
	return _js_bridge.soft_contact_state_to_js(st)


func invoke_bridge_method(method_name: String, args: Array = []) -> Variant:
	return _js_bridge.invoke_bridge_method(
		self, method_name, args, BATCH_SWEEP_TICKS_PER_FRAME, CEM_TRAIN_TICKS_PER_FRAME
	)


func _register_web_js_bridge() -> void:
	_js_bridge.register_web_js_bridge(self, _on_js_bridge_dispatch)


func _on_js_bridge_dispatch(js_args: Array) -> void:
	_js_bridge.on_js_bridge_dispatch(
		self, js_args, BATCH_SWEEP_TICKS_PER_FRAME, CEM_TRAIN_TICKS_PER_FRAME
	)


func _push_js_bridge_state() -> void:
	if _headless_sweep_mode:
		return
	_js_bridge.push_js_bridge_state(self, PROVENANCE_NOTICE)


func _sync_web_url_query() -> void:
	_js_bridge.sync_web_url_query(self)


static func _parse_dict_arg(raw: Variant) -> Variant:
	return MainJsBridge.parse_dict_arg(raw)


static func _arg_str(args: Array, idx: int, fallback: String) -> String:
	return MainJsBridge.arg_str(args, idx, fallback)


static func _arg_int(args: Array, idx: int, fallback: int) -> int:
	return MainJsBridge.arg_int(args, idx, fallback)


static func _arg_float(args: Array, idx: int, fallback: float) -> float:
	return MainJsBridge.arg_float(args, idx, fallback)


static func _arg_bool(args: Array, idx: int, fallback: bool) -> bool:
	return MainJsBridge.arg_bool(args, idx, fallback)


static func _is_finite_num(v: Variant) -> bool:
	return MainExportFacade.is_finite_num(v)


static func _to_json_safe(v: Variant) -> Variant:
	return MainExportFacade.to_json_safe(v)
