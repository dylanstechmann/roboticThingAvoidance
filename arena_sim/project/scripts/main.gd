class_name Main
extends Node3D

## Top-level simulation coordinator for arena_sim:
## Owns fixed 1/120 s simulation stepping, real-time 1x CameraRig & workshop
## inspection, live modular part swaps & world rebuilds with clean state reset,
## atomic saves/policy imports, telemetry export, and window.__ARENA_SIM__ Web JS bridge.

const FIXED_DT := 1.0 / 120.0
const AUTO_FLAG_RAISE_S := 0.15
const HUD_REFRESH_INTERVAL_S := 0.10
const PROVENANCE_NOTICE := (
	"AI-assisted digital simulation for personal hobby/learning project — "
	+ "not a physically measured or competition-qualified robot."
)

const WEB_BRIDGE_BOOTSTRAP_JS := """
(function() {
  var existing = window.__ARENA_SIM__;
  if (existing && existing._initialized) {
    return;
  }
  window.__ARENA_SIM__ = {
    _initialized: true,
    _dispatch: null,
    _lastResult: null,
    ready: false,
    worldId: "world-ccw-line-sq-adv-align",
    experimentalPlaceholder: false,
    placeholderReason: "",
    dividerVariant: "cad_1x1",
    wallThicknessIn: 1.0,
    obstaclePreset: "single_plush",
    seed: 100,
    controllerMode: "classical",
    physicalExchange: true,
    movablePlush: true,
    paused: false,
    simSpeed: 1.0,
    simTimeS: 0.0,
    simTicks: 0,
    phase: "WAIT_START",
    laps: 0,
    scoreTotal: 0,
    scoreBreakdown: {},
    ekfErrors: {},
    poseIn: [19.479, 39.0, 0.0],
    ekfPoseIn: [19.479, 39.0, 0.0],
    gates: {},
    robotConfig: {},
    robotConfigSha256: "",
    customPolicyLoaded: false,
    customPolicyMeta: {},
    cameraMode: "orbit",
    visualTier: "tier1",
    tier1LoadedCount: 0,
    qualityPreset: "medium",
    explodedFactor: 0.0,
    sizingBoxVisible: false,
    overlayFlags: {},
    buildModeActive: false,
    buildItemCount: 0,
    clearanceWarnings: [],
    activePreset: "run_match",
    activeDrawer: "",
    mobileTouchVisible: false,
    provenanceNotice: "",
    events: {},
    runHistory: [],
    drivenTrailPoints: 0,
    ekfTrailPoints: 0,
    plannedPathChevrons: 0,
    contactPinCount: 0,
    pipFpvEnabled: false,
    replayActive: false,
    replayPlaying: false,
    replayIndex: 0,
    replaySpeed: 1.0,
    replaySummary: {},
    referenceGhostPinned: false,
    referenceGhostVisible: false,
    referenceGhostComparison: {},
    hardwareNoiseProfile: "nominal",
    hardwareNoiseRealized: {},
    softContactSlotReady: true,
    softContactState: {},
    _applyState: function(state) {
      if (!state || typeof state !== "object") return;
      for (var k in state) {
        if (Object.prototype.hasOwnProperty.call(state, k)) {
          this[k] = state[k];
        }
      }
    },
    _call: function(name, args) {
      this._lastResult = null;
      if (this._dispatch) {
        this._dispatch(name, JSON.stringify(args || []));
      }
      return this._lastResult;
    },
    getDiagnostics: function() { return this._call("getDiagnostics", []); },
    getState: function() { return this._call("getDiagnostics", []); },
    applyPreset: function(id) { return this._call("applyPreset", [id]); },
    setWorld: function(id, seed) {
      return arguments.length >= 2 ? this._call("setWorld", [id, seed]) : this._call("setWorld", [id]);
    },
    setDividerVariant: function(variantId) { return this._call("setDividerVariant", [variantId]); },
    setWallThickness: function(inches) { return this._call("setWallThickness", [inches]); },
    setObstaclePreset: function(presetId) { return this._call("setObstaclePreset", [presetId]); },
    setController: function(mode) { return this._call("setController", [mode]); },
    setExchangeMode: function(physical) { return this._call("setExchangeMode", [physical]); },
    setMovablePlush: function(movable) { return this._call("setMovablePlush", [movable]); },
    applyRobotPatch: function(jsonOrObj) { return this._call("applyRobotPatch", [jsonOrObj]); },
    setCameraMode: function(mode) { return this._call("setCameraMode", [mode]); },
    setExplodedFactor: function(t) { return this._call("setExplodedFactor", [t]); },
    setSizingBoxVisible: function(vis) { return this._call("setSizingBoxVisible", [vis]); },
    setVisualTier: function(tier) { return this._call("setVisualTier", [tier]); },
    setQualityPreset: function(preset) { return this._call("setQualityPreset", [preset]); },
    setOverlayFlags: function(jsonOrObj) { return this._call("setOverlayFlags", [jsonOrObj]); },
    setBuildMode: function(enabled) { return this._call("setBuildMode", [enabled]); },
    placeBuildItem: function(kind, xIn, yIn, yawDeg) {
      return this._call("placeBuildItem", [kind, xIn, yIn, yawDeg || 0]);
    },
    selectBuildKind: function(kind) { return this._call("selectBuildKind", [kind]); },
    rotateSelectedBuildItem: function(deltaDeg) { return this._call("rotateSelectedBuildItem", [deltaDeg]); },
    resizeSelectedBuildItem: function(lenIn, widIn) { return this._call("resizeSelectedBuildItem", [lenIn, widIn]); },
    resizeAllObstacles: function(lenIn, widIn) { return this._call("resizeAllObstacles", [lenIn, widIn]); },
    deleteSelectedBuildItem: function() { return this._call("deleteSelectedBuildItem", []); },
    setPaused: function(paused) { return this._call("setPaused", [paused]); },
    setSimSpeed: function(speed) { return this._call("setSimSpeed", [speed]); },
    resetMatch: function() { return this._call("resetMatch", []); },
    clearRunHistory: function() { return this._call("clearRunHistory", []); },
    setActiveDrawer: function(drawerId) { return this._call("setActiveDrawer", [drawerId]); },
    setTouchControlsForced: function(forced) { return this._call("setTouchControlsForced", [forced]); },
    importRlPolicyJson: function(text) { return this._call("importRlPolicyJson", [text]); },
    exportRobotConfigJson: function() { return this._call("exportRobotConfigJson", []); },
    exportSaveJson: function() { return this._call("exportSaveJson", []); },
    importSaveJson: function(text) { return this._call("importSaveJson", [text]); },
    exportRunTelemetryJson: function() { return this._call("exportRunTelemetryJson", []); },
    exportRunLedgerCsv: function() { return this._call("exportRunLedgerCsv", []); },
    exportRunLedgerMarkdown: function() { return this._call("exportRunLedgerMarkdown", []); },
    stepTicks: function(n) { return this._call("stepTicks", [n]); },
    stepPausedTicks: function(n) { return this._call("stepPausedTicks", [n !== undefined ? n : 12]); },
    openSoftContactBench: function(benchId) { return this._call("openSoftContactBench", benchId !== undefined ? [benchId] : []); },
    stepSoftContactBench: function(cmdObj, substeps, resetFirst) {
      if (arguments.length >= 3) return this._call("stepSoftContactBench", [cmdObj || {}, substeps, Boolean(resetFirst)]);
      return arguments.length >= 2 ? this._call("stepSoftContactBench", [cmdObj || {}, substeps]) : this._call("stepSoftContactBench", [cmdObj || {}]);
    },
    resetSoftContactBench: function() { return this._call("resetSoftContactBench", []); },
    setSoftContactBackend: function(mode) { return this._call("setSoftContactBackend", [mode]); },
    setSoftContactSidecarUrl: function(url) { return this._call("setSoftContactSidecarUrl", [url]); },
    applyUrlParams: function(paramsObj) { return this._call("applyUrlParams", [paramsObj || {}]); },
    applyDemoScenario: function(demoId) { return this._call("applyDemoScenario", [demoId || ""]); },
    getShareQuery: function() { return this._call("getShareQuery", []); },
    exportSoftContactJson: function() { return this._call("exportSoftContactJson", []); },
    resetCamera: function() { return this._call("resetCamera", []); },
    resetBuildLayout: function() { return this._call("resetBuildLayout", []); },
    undoBuildEdit: function() { return this._call("undoBuildEdit", []); },
    redoBuildEdit: function() { return this._call("redoBuildEdit", []); },
    nudgeSelectedBuildItem: function(dxIn, dyIn) { return this._call("nudgeSelectedBuildItem", [dxIn, dyIn]); },
    duplicateSelectedBuildItem: function(dxIn, dyIn) { return this._call("duplicateSelectedBuildItem", [dxIn, dyIn]); },
    cycleBuildSelection: function(step) { return this._call("cycleBuildSelection", [step === undefined ? 1 : step]); },
    setPipFpvEnabled: function(enabled) { return this._call("setPipFpvEnabled", [Boolean(enabled)]); },
    setMinimapEnabled: function(enabled) { return this._call("setMinimapEnabled", [Boolean(enabled)]); },
    setReplayActive: function(enabled) { return this._call("setReplayActive", [Boolean(enabled)]); },
    scrubReplayIndex: function(idx) { return this._call("scrubReplayIndex", [idx]); },
    jumpReplayContact: function(dir) { return this._call("jumpReplayContact", [dir === undefined ? 1 : dir]); },
    setReplayPlaying: function(playing) { return this._call("setReplayPlaying", [Boolean(playing)]); },
    setReplaySpeed: function(speed) { return this._call("setReplaySpeed", [speed]); },
    exportReplayJson: function() { return this._call("exportReplayJson", []); },
    importReplayJson: function(text) { return this._call("importReplayJson", [String(text || "")]); },
    pinReferenceGhost: function(label) { return this._call("pinReferenceGhost", [label === undefined ? "" : String(label)]); },
    clearReferenceGhost: function() { return this._call("clearReferenceGhost", []); },
    setReferenceGhostVisible: function(enabled) { return this._call("setReferenceGhostVisible", [Boolean(enabled)]); },
    getReferenceGhostComparison: function() { return this._call("getReferenceGhostComparison", []); },
    setHardwareNoiseProfile: function(profileId) { return this._call("setHardwareNoiseProfile", [profileId]); },
    importCaliperBenchJson: function(text) { return this._call("importCaliperBenchJson", [text]); },
    exportCaliperBenchJson: function() { return this._call("exportCaliperBenchJson", []); },
    exportPico2ConfigPy: function() { return this._call("exportPico2ConfigPy", []); },
    exportFirmwareParamsJson: function() { return this._call("exportFirmwareParamsJson", []); },
    exportDeckDrillSvg: function() { return this._call("exportDeckDrillSvg", []); },
    exportPico2WiringSvg: function() { return this._call("exportPico2WiringSvg", []); },
    exportDeckStlBase64: function() { return this._call("exportDeckStlBase64", []); },
    exportCasterRiserStlBase64: function() { return this._call("exportCasterRiserStlBase64", []); },
    exportScoopBracketStlBase64: function() { return this._call("exportScoopBracketStlBase64", []); },
    exportDeckDxf: function() { return this._call("exportDeckDxf", []); },
    exportDeckFitReportJson: function() { return this._call("exportDeckFitReportJson", []); },
    getDeckBlueprintSummary: function() { return this._call("getDeckBlueprintSummary", []); },
    setDeckBlueprintOptions: function(optsObj) { return this._call("setDeckBlueprintOptions", [optsObj || {}]); },
    measureDeckBlueprintHoles: function(idxA, idxB) { return this._call("measureDeckBlueprintHoles", [Number(idxA), Number(idxB)]); },
    clearDeckBlueprintMeasurement: function() { return this._call("clearDeckBlueprintMeasurement", []); },
    exportFabricationZipBase64: function() { return this._call("exportFabricationZipBase64", []); },
    exportMissionLogJsonl: function() { return this._call("exportMissionLogJsonl", []); },
    importMissionLogJsonl: function(jsonlText) { return this._call("importMissionLogJsonl", [jsonlText === undefined ? "" : String(jsonlText)]); },
    jumpReplayEvent: function(dir) { return this._call("jumpReplayEvent", [dir === undefined ? 1 : Number(dir)]); },
    startBatchSweep: function(seeds, noiseProfile, label) { return this._call("startBatchSweep", [seeds === undefined ? null : seeds, noiseProfile === undefined ? "" : String(noiseProfile), label === undefined ? "" : String(label)]); },
    cancelBatchSweep: function() { return this._call("cancelBatchSweep", []); },
    stepBatchSweepBudget: function(maxTicks) { return this._call("stepBatchSweepBudget", [maxTicks === undefined ? 120 : Number(maxTicks)]); },
    getBatchSweepState: function() { return this._call("getBatchSweepState", []); },
    exportBatchSweepCsv: function() { return this._call("exportBatchSweepCsv", []); },
    exportBatchSweepMarkdown: function() { return this._call("exportBatchSweepMarkdown", []); },
    startBatchDuel: function(ctrlA, ctrlB, seeds, noiseProfile, label) { return this._call("startBatchDuel", [ctrlA === undefined ? "" : String(ctrlA), ctrlB === undefined ? "rl_compact_8_5_policy" : String(ctrlB), seeds === undefined ? null : seeds, noiseProfile === undefined ? "" : String(noiseProfile), label === undefined ? "" : String(label)]); },
    getBatchDuelState: function() { return this._call("getBatchDuelState", []); },
    exportBatchDuelMarkdown: function() { return this._call("exportBatchDuelMarkdown", []); },
    setOrbitViewpoint: function(presetId) { return this._call("setOrbitViewpoint", [String(presetId || "overview")]); },
    setLightingMood: function(moodId) { return this._call("setLightingMood", [String(moodId || "studio_bright")]); },
    startBrowserCemTrain: function(generations, popSize, trainSeeds, masterSeed) {
      return this._call("startBrowserCemTrain", [
        generations === undefined ? 4 : Number(generations),
        popSize === undefined ? 8 : Number(popSize),
        trainSeeds === undefined ? null : trainSeeds,
        masterSeed === undefined ? 42 : Number(masterSeed)
      ]);
    },
    startBrowserCemPreset: function(presetId, masterSeed) {
      return this._call("startBrowserCemPreset", [
        presetId === undefined ? "quick_demo" : String(presetId),
        masterSeed === undefined ? 42 : Number(masterSeed)
      ]);
    },
    listBrowserCemSnapshots: function() { return this._call("listBrowserCemSnapshots", []); },
    selectBrowserCemSnapshot: function(policyId, loadLive) {
      return this._call("selectBrowserCemSnapshot", [String(policyId || ""), loadLive === undefined ? true : Boolean(loadLive)]);
    },
    duelBrowserCemSnapshots: function(policyIdA, policyIdB, seeds, noiseProfile) {
      return this._call("duelBrowserCemSnapshots", [
        String(policyIdA || ""),
        String(policyIdB || ""),
        seeds === undefined ? null : seeds,
        noiseProfile === undefined ? "" : String(noiseProfile)
      ]);
    },
    cancelBrowserCemTrain: function() { return this._call("cancelBrowserCemTrain", []); },
    stepBrowserCemBudget: function(maxTicks) { return this._call("stepBrowserCemBudget", [maxTicks === undefined ? 120 : Number(maxTicks)]); },
    getBrowserCemState: function() { return this._call("getBrowserCemState", []); },
    loadBrowserCemPolicy: function() { return this._call("loadBrowserCemPolicy", []); },
    duelBrowserCemVsClassical: function(seeds, noiseProfile) { return this._call("duelBrowserCemVsClassical", [seeds === undefined ? null : seeds, noiseProfile === undefined ? "" : String(noiseProfile)]); },
    exportBrowserCemPolicyJson: function() { return this._call("exportBrowserCemPolicyJson", []); }
  };
})();
"""

var quality_manager: QualityManager = null
var arena_builder: ArenaBuilder = null
var robot_rig: RobotRig3D = null
var camera_rig: CameraRig = null
var sensor_overlay: SensorOverlay3D = null
var build_mode: BuildModeController = null
var mujoco_bridge: MuJoCoBridge = null
var hud: HudController = null

var _catalog: ArenaCatalog = null
var _asset_library: AssetLibrary = null
var _world: RulesetWorld = null
var _robot_cfg: RobotConfig = null
var _layout: ArenaLayoutModel = null
var _mission: MissionController = null
var _replay: MatchReplay = null

var is_ready: bool = false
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

const MAX_RUN_HISTORY: int = 10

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

# Wave 48: Non-blocking frame-budgeted Browser Batch Sweep Lab (20 Hz isolated kinematics)
const BATCH_SWEEP_MAX_SEEDS: int = 25
const BATCH_SWEEP_DT_S: float = 0.05
const BATCH_SWEEP_TICKS_PER_FRAME: int = 120
const BATCH_SWEEP_MAX_TICKS_PER_SEED: int = 3700
const CEM_TRAIN_TICKS_PER_FRAME: int = 120
const MAX_CEM_SNAPSHOTS: int = 8

var _cem_trainer: BrowserCemTrainer = BrowserCemTrainer.new()
var _cem_snapshots: Array[Dictionary] = []
var _selected_cem_snapshot_id: String = ""

var _batch_active: bool = false
var _batch_seeds: Array[int] = []
var _batch_index: int = 0
var _batch_label: String = ""
var _batch_noise_profile: String = "nominal"
var _batch_world_id: String = ""
var _batch_divider_variant: String = "cad_1x1"
var _batch_wall_thickness_in: float = 1.0
var _batch_obstacle_preset: String = "single_plush"
var _batch_controller_mode: String = "classical"
var _batch_chassis_id: String = "square_10in"
var _batch_track_mm: float = 190.0
var _batch_cfg_snapshot: RobotConfig = null
var _batch_worker_mc: MissionController = null
var _batch_worker_t: float = 0.0
var _batch_worker_ticks: int = 0
var _batch_prev_wc_sum: int = 0
var _batch_prev_vc_sum: int = 0
var _batch_results: Array[Dictionary] = []
var _batch_contact_points: Array[Dictionary] = []
var _batch_is_duel: bool = false
var _batch_ctrl_b: String = ""
var _batch_duel_source_policy_id: String = ""
var _batch_duel_source_policy_id_a: String = ""
var _batch_duel_policy_json_a: String = ""
var _batch_duel_policy_json_b: String = ""
var _batch_side_b: bool = false
var _batch_results_b: Array[Dictionary] = []


func _ready() -> void:
	_catalog = ArenaCatalog.load_default()
	_asset_library = AssetLibrary.new()
	_mission = MissionController.new()
	_replay = MatchReplay.new()

	quality_manager = _ensure_child_node("QualityManager", QualityManager) as QualityManager
	arena_builder = _ensure_child_node("ArenaBuilder", ArenaBuilder) as ArenaBuilder
	robot_rig = _ensure_child_node("RobotRig3D", RobotRig3D) as RobotRig3D
	camera_rig = _ensure_child_node("CameraRig", CameraRig) as CameraRig
	sensor_overlay = _ensure_child_node("SensorOverlay3D", SensorOverlay3D) as SensorOverlay3D
	build_mode = _ensure_child_node("BuildModeController", BuildModeController) as BuildModeController
	mujoco_bridge = _ensure_child_node("MuJoCoBridge", MuJoCoBridge) as MuJoCoBridge
	hud = _ensure_child_node("HudLayer", HudController) as HudController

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
	_world = RulesetWorld.build(_catalog, default_wid, "cad_1x1", 1.0, 100, _obstacle_preset)
	_robot_cfg = RobotConfig.default_config(_catalog)
	_layout = ArenaLayoutModel.from_world(_world)
	_quality_preset = quality_manager.detect_default_preset() if quality_manager != null else "medium"
	_visual_tier = _asset_library.get_visual_tier()

	if mujoco_bridge != null:
		mujoco_bridge.setup(_robot_cfg)

	if hud != null:
		hud.setup(self, _catalog, build_mode)

	_connect_signals()
	_rebuild_simulation_state(true, true, true)
	if camera_rig != null:
		camera_rig.set_mode("orbit")
		camera_rig.step_camera(0.0, robot_rig, {})

	is_ready = true
	_refresh_overlays_and_hud(true)

	if OS.has_feature("web"):
		_register_web_js_bridge()
		_apply_browser_url_params()
		_last_synced_url_query = build_share_query()
		_push_js_bridge_state()
		_url_sync_enabled = true


func _exit_tree() -> void:
	Engine.time_scale = 1.0
	Engine.max_physics_steps_per_frame = 8
	if is_inside_tree():
		var tree := get_tree()
		if tree != null and tree.root != null:
			tree.root.content_scale_factor = 1.0


func _physics_process(delta: float) -> void:
	if not is_ready or _headless_stepping or _mission == null or robot_rig == null:
		return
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
	if not is_ready:
		return

	var real_dt := clampf(delta / maxf(0.01, Engine.time_scale), 0.0, 0.1)
	if _replay_active and _replay_playing and _replay != null and _replay.get_frame_count() > 1:
		_replay_play_time_s += real_dt * _replay_speed
		var dur_s := _replay.get_duration_s()
		if _replay_play_time_s >= dur_s:
			_replay_play_time_s = dur_s
			_replay_index = _replay.get_frame_count() - 1
			_replay_playing = false
		else:
			_replay_index = _replay.find_frame_for_time(_replay_play_time_s)
		_apply_replay_frame(_replay_index)
		_hud_dirty = true

	if camera_rig != null:
		var cam_input := _collect_camera_input(real_dt)
		camera_rig.step_camera(real_dt, robot_rig, cam_input)

	if sensor_overlay != null:
		sensor_overlay.advance_pulses(real_dt)
	_update_overlays()

	if _batch_active:
		step_batch_sweep_budget(BATCH_SWEEP_TICKS_PER_FRAME)
	if _cem_trainer != null and _cem_trainer.is_active():
		step_browser_cem_budget(CEM_TRAIN_TICKS_PER_FRAME)

	_hud_refresh_accum += real_dt
	if _hud_refresh_accum >= HUD_REFRESH_INTERVAL_S:
		_hud_refresh_accum = 0.0
		_hud_dirty = false
		if hud != null:
			hud.refresh_from_diagnostics(get_diagnostics())
		_push_js_bridge_state()


func _input(event: InputEvent) -> void:
	if not is_ready:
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
	if not is_ready:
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
# Public Scriptable Coordinator & JS-Bridge API
# ==============================================================================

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
	var mujoco_p: Dictionary = _robot_cfg.to_mujoco_params() if _robot_cfg != null else {}
	var warnings := build_mode.get_clearance_warnings() if build_mode != null else []

	var ldf_raw: Variant = snap.get("last_drive_forces", {})
	var ldf: Dictionary = (ldf_raw as Dictionary) if (ldf_raw is Dictionary) else {}
	var raw_bus_v := float(ldf.get("bus_v", 0.0))
	var nom_bus_v := _robot_cfg.source_voltage_v if _robot_cfg != null else 12.0
	var bus_v_out := raw_bus_v if raw_bus_v > 0.1 else nom_bus_v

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
		"sensed_vehicle_count": (_last_mission_out.get("sensed_vehicles", []) as Array).size() if (_last_mission_out.get("sensed_vehicles", []) is Array) else 0,
		"camera_read": _summarize_camera_read(),
		"batch_sweep": get_batch_sweep_state(),
		"batch_duel": get_batch_duel_state(),
		"browser_cem": get_browser_cem_state(),
		"browser_cem_snapshots": list_browser_cem_snapshots(),
		"selected_cem_snapshot_id": _selected_cem_snapshot_id,
		"policy_inspection": _mission.get_policy_inspection() if _mission != null else {},
		"clearance_margins": _last_mission_out.get("clearance_margins", _mission.get_clearance_margins() if _mission != null else {}),
	}


func _summarize_camera_read() -> Dictionary:
	var cr_raw: Variant = _last_mission_out.get("camera_read", {})
	var cr: Dictionary = cr_raw as Dictionary if cr_raw is Dictionary else {}
	return {
		"tag_visible": bool(cr.get("tag_visible", false)),
		"tag_id": int(cr.get("tag_id", 0)),
		"tag_range_in": snappedf(float(cr.get("tag_range_in", -1.0)), 0.01),
		"tag_bearing_rad": snappedf(float(cr.get("tag_bearing_rad", 0.0)), 0.001),
		"flag_visible": bool(cr.get("flag_visible", false)),
		"flag_up": bool(cr.get("flag_up", false)),
	}


func clear_run_history() -> Dictionary:
	_run_history.clear()
	_refresh_overlays_and_hud(true)
	return {"ok": true, "run_history_count": 0}


static func _csv_escape(raw: String) -> String:
	if raw.find(",") >= 0 or raw.find("\"") >= 0 or raw.find("\n") >= 0 or raw.find("\r") >= 0:
		return "\"" + raw.replace("\"", "\"\"") + "\""
	return raw


static func format_run_ledger_csv(history: Array) -> String:
	var lines: PackedStringArray = PackedStringArray([
		"run_num,world_id,obstacle_preset,seed,controller_mode,chassis_id,mechanism_id,track_mm,phase,stop_reason,sim_time_s,laps,total_pts,park_overlap_pct,wall_contact_laps,vehicle_contact_laps,line_violations,stall_recoveries,provenance"
	])
	for item in history:
		if not (item is Dictionary):
			continue
		var r: Dictionary = item as Dictionary
		var row: PackedStringArray = PackedStringArray([
			str(int(r.get("run_num", 0))),
			_csv_escape(str(r.get("world_id", ""))),
			_csv_escape(str(r.get("obstacle_preset", ""))),
			str(int(r.get("seed", 0))),
			_csv_escape(str(r.get("controller_mode", ""))),
			_csv_escape(str(r.get("chassis_id", ""))),
			_csv_escape(str(r.get("mechanism_id", ""))),
			"%.1f" % float(r.get("track_mm", 190.0)),
			_csv_escape(str(r.get("phase", ""))),
			_csv_escape(str(r.get("stop_reason", ""))),
			"%.1f" % float(r.get("sim_time_s", 0.0)),
			str(int(r.get("laps", 0))),
			str(int(r.get("total_pts", 0))),
			str(int(r.get("park_overlap_pct", 0))),
			str(int(r.get("wall_contact_laps", 0))),
			str(int(r.get("vehicle_contact_laps", 0))),
			str(int(r.get("line_violations", 0))),
			str(int(r.get("stall_recoveries", 0))),
			"synthetic_120hz_jolt_not_hardware",
		])
		lines.append(",".join(row))
	return "\n".join(lines) + "\n"


func export_run_ledger_csv() -> String:
	return format_run_ledger_csv(_run_history)


static func format_run_ledger_markdown(history: Array) -> String:
	var lines: PackedStringArray = PackedStringArray([
		"### Arena Sim Session Run Ledger (Synthetic 120 Hz Jolt — Not Physical Hardware)",
		"",
		"| Run | World | Seed | Controller | Build | Phase | Score | Δ vs #1 | Time | Park | W/V Laps | Rec |",
		"| --- | --- | ---: | --- | --- | --- | ---: | ---: | ---: | ---: | --- | ---: |",
	])
	if history.is_empty():
		lines.append("| — | *(no completed runs yet)* | — | — | — | — | — | — | — | — | — | — |")
		return "\n".join(lines) + "\n"
	var base_pts := int((history[0] as Dictionary).get("total_pts", 0)) if history[0] is Dictionary else 0
	var first_row := true
	for item in history:
		if not (item is Dictionary):
			continue
		var r: Dictionary = item as Dictionary
		var pts := int(r.get("total_pts", 0))
		var delta_str := "—"
		if not first_row:
			var dp := pts - base_pts
			delta_str = ("+%d" % dp) if dp > 0 else ("%d" % dp)
		first_row = false
		var wid_short := str(r.get("world_id", "")).trim_prefix("world-")
		var build_str := "%s / %.0fmm" % [str(r.get("chassis_id", "square_10in")), float(r.get("track_mm", 190.0))]
		lines.append(
			"| `#%d` | `%s` | %d | `%s` | `%s` | %s | %d/390 | %s | %.1fs | %d%% | %d/%d | %d |" % [
				int(r.get("run_num", 0)),
				wid_short,
				int(r.get("seed", 0)),
				str(r.get("controller_mode", "")),
				build_str,
				str(r.get("phase", "")),
				pts,
				delta_str,
				float(r.get("sim_time_s", 0.0)),
				int(r.get("park_overlap_pct", 0)),
				int(r.get("wall_contact_laps", 0)),
				int(r.get("vehicle_contact_laps", 0)),
				int(r.get("stall_recoveries", 0)),
			]
		)
	return "\n".join(lines) + "\n"


func export_run_ledger_markdown() -> String:
	return format_run_ledger_markdown(_run_history)


static func parse_query_string(query: String) -> Dictionary:
	var out: Dictionary = {}
	var cleaned := query.strip_edges()
	if cleaned.begins_with("?") or cleaned.begins_with("#"):
		cleaned = cleaned.substr(1)
	if cleaned.is_empty():
		return out
	for part in cleaned.split("&", false):
		var eq_idx := part.find("=")
		var raw_k := part if eq_idx < 0 else part.substr(0, eq_idx)
		var raw_v := "" if eq_idx < 0 else part.substr(eq_idx + 1)
		var k := raw_k.replace("+", " ").uri_decode().strip_edges().to_lower()
		var v := raw_v.replace("+", " ").uri_decode().strip_edges()
		if not k.is_empty():
			out[k] = v
	return out


const DEMO_SCENARIOS: Dictionary = {
	"rl_cem_single": {
		"label": "RL CEM (Single Plush)",
		"toast": "Demo: 3D-safe RL CEM policy on Single Plush (seed 108, 202 mm mule).",
		"params": {"world": "world-ccw-line-sq-adv-align", "seed": "108", "obs": "single_plush", "ctrl": "rl_single_plush_policy", "profile": "mule_202", "cam": "orbit", "speed": "2", "paused": "0"},
	},
	"sensed_map_live": {
		"label": "Sensed Map (ToF+EKF)",
		"toast": "Demo: Online ToF VehicleMap + 3D magenta Sensed Map wireframes (seed 102).",
		"params": {"world": "world-ccw-line-sq-adv-align", "seed": "102", "obs": "single_plush", "ctrl": "sensed_recovery", "profile": "mule_202", "cam": "orbit", "speed": "2", "paused": "0"},
		"overlays": {"sensed_map": true, "tof_rays": true},
	},
	"cw_tangential": {
		"label": "CW Tangential Race",
		"toast": "Demo: Clockwise arena with tangential pit routing & CW floor chevrons (seed 102).",
		"params": {"world": "world-cw-line-sq-adv-align", "seed": "102", "obs": "single_plush", "ctrl": "classical", "profile": "mule_202", "cam": "orbit", "speed": "2", "paused": "0"},
	},
	"round_scoop_fpv": {
		"label": "Round+Scoop FPV",
		"toast": "Demo: Round 10 in + Roller Scoop 202 mm in Onboard FPV (live AprilTag lock).",
		"params": {"world": "world-ccw-line-sq-adv-align", "seed": "102", "obs": "single_plush", "ctrl": "rl_single_plush_policy", "profile": "round_scoop_202", "cam": "onboard", "speed": "1", "paused": "0"},
	},
	"guide_4pack_stress": {
		"label": "4-Pack Stress Box",
		"toast": "Demo: Build Guide p.11 oversized 8.55 x 8.2 in 4-pack obstacle stress test.",
		"params": {"world": "world-ccw-line-sq-adv-align", "seed": "100", "obs": "guide_4pack", "ctrl": "classical", "profile": "baseline_190", "cam": "orbit", "speed": "2", "paused": "0"},
	},
	"compact_8_5_round": {
		"label": "Compact 8.5\" 390",
		"toast": "Demo: Rulebook-legal 8.5 in round chassis (202 mm track) + dedicated bidirectional compact RL CEM policy on seed 104.",
		"params": {"world": "world-ccw-line-sq-adv-align", "seed": "104", "obs": "single_plush", "ctrl": "rl_compact_8_5_policy", "profile": "compact_round_8_5", "cam": "orbit", "speed": "2", "paused": "0"},
	},
}


func apply_demo_scenario(demo_id: String) -> Dictionary:
	var key := demo_id.strip_edges().to_lower()
	if not DEMO_SCENARIOS.has(key):
		return {"ok": false, "error": "Unknown demo scenario: %s" % demo_id}
	var spec: Dictionary = DEMO_SCENARIOS[key] as Dictionary
	var params: Dictionary = spec.get("params", {}) as Dictionary
	set_build_mode(false)
	set_exploded_factor(0.0)
	var res := apply_url_params(params)
	if spec.has("overlays") and spec["overlays"] is Dictionary:
		set_overlay_flags(spec["overlays"] as Dictionary)
	if hud != null:
		hud.set_active_demo_highlight(key)
		hud.show_toast(str(spec.get("toast", "Loaded demo scenario.")), false)
	return {"ok": true, "demo_id": key, "applied": res.get("applied", [])}


func export_soft_contact_json() -> String:
	var payload := {
		"schema": "arena-sim/soft-contact-snapshot/1",
		"catalog_sha256": _catalog.get_catalog_sha256() if _catalog != null else "",
		"robot_config_sha256": get_robot_config_sha256(),
		"robot_config": _robot_cfg.to_dict() if _robot_cfg != null else {},
		"soft_contact_state": get_soft_contact_state(),
		"provenance_notice": PROVENANCE_NOTICE,
	}
	return JSON.stringify(payload, "  ")


func apply_url_params(params: Dictionary) -> Dictionary:
	var applied: Array[String] = []
	var ignored: Array[String] = []
	if params.is_empty():
		return {"ok": true, "applied": applied, "ignored": ignored}

	# 0. Optional curated demo scenario base (explicit params below can still override it)
	if params.has("demo"):
		var req_demo := str(params.get("demo", "")).strip_edges().to_lower()
		if DEMO_SCENARIOS.has(req_demo):
			var dspec: Dictionary = DEMO_SCENARIOS[req_demo] as Dictionary
			apply_url_params(dspec.get("params", {}) as Dictionary)
			if dspec.has("overlays") and dspec["overlays"] is Dictionary:
				set_overlay_flags(dspec["overlays"] as Dictionary)
			if hud != null:
				hud.set_active_demo_highlight(req_demo)
			applied.append("demo=%s" % req_demo)
		else:
			ignored.append("demo")

	# 1. World and/or eval seed
	var has_world := params.has("world")
	var has_seed := params.has("seed")
	var target_world := _world.world_id if _world != null else "world-ccw-line-sq-adv-align"
	var target_seed := _world.seed if _world != null else 100
	var world_seed_changed := false
	if has_world:
		var req_w := str(params.get("world", "")).strip_edges()
		if _catalog != null and _catalog.has_world(req_w):
			target_world = req_w
			world_seed_changed = true
			applied.append("world=%s" % req_w)
		else:
			ignored.append("world")
	if has_seed:
		var raw_s := str(params.get("seed", "")).strip_edges()
		if raw_s.is_valid_int():
			var parsed_s := clampi(int(raw_s), 0, 999)
			target_seed = parsed_s
			world_seed_changed = true
			applied.append("seed=%d" % parsed_s)
		else:
			ignored.append("seed")
	if world_seed_changed:
		set_world(target_world, target_seed)

	# 2. Obstacle scale preset
	var obs_key := "obs" if params.has("obs") else ("obstacle" if params.has("obstacle") else "")
	if not obs_key.is_empty():
		var req_obs := str(params.get(obs_key, "")).strip_edges().to_lower()
		if req_obs in ["single_plush", "guide_4pack", "world_default"]:
			set_obstacle_preset(req_obs)
			applied.append("obs=%s" % req_obs)
		else:
			ignored.append(obs_key)

	# 3. Quick build profile
	if params.has("profile"):
		var req_prof := str(params.get("profile", "")).strip_edges().to_lower()
		match req_prof:
			"baseline_190":
				apply_robot_patch({"chassis_id": "square_10in", "motor_id": "pololu_4754_70to1", "wheel_id": "80mm_rubber", "mechanism_id": "fork_and_54mm_gate", "track_mm": 190.0})
				applied.append("profile=baseline_190")
			"mule_202":
				apply_robot_patch({"chassis_id": "square_10in", "motor_id": "pololu_4754_70to1", "wheel_id": "80mm_rubber", "mechanism_id": "fork_and_54mm_gate", "track_mm": 202.0})
				applied.append("profile=mule_202")
			"round_scoop_202":
				apply_robot_patch({"chassis_id": "round_10in", "motor_id": "pololu_4754_70to1", "wheel_id": "80mm_rubber", "mechanism_id": "compliant_roller_scoop", "track_mm": 202.0})
				applied.append("profile=round_scoop_202")
			"compact_round_8_5":
				apply_robot_patch({"chassis_id": "round_8_5in", "motor_id": "pololu_4754_70to1", "wheel_id": "80mm_rubber", "mechanism_id": "compliant_roller_scoop", "track_mm": 202.0})
				applied.append("profile=compact_round_8_5")
			_:
				ignored.append("profile")

	# 4. Controller mode
	var ctrl_key := "ctrl" if params.has("ctrl") else ("controller" if params.has("controller") else "")
	if not ctrl_key.is_empty():
		var req_ctrl := str(params.get(ctrl_key, "")).strip_edges().to_lower()
		if req_ctrl in ["classical", "sensed_recovery", "rl_single_plush_policy", "rl_compact_8_5_policy", "rl_v2_policy", "rl_v3_primary_policy", "manual_teleop"]:
			set_controller(req_ctrl)
			applied.append("ctrl=%s" % req_ctrl)
		else:
			ignored.append(ctrl_key)

	# 5. Top-level preset
	if params.has("preset"):
		var req_pre := str(params.get("preset", "")).strip_edges().to_lower()
		if req_pre in ["run_match", "swap_parts", "exploded_assembly", "soft_contact_bench", "edit_arena", "drive_manually"]:
			apply_preset(req_pre)
			applied.append("preset=%s" % req_pre)
		else:
			ignored.append("preset")

	# 6. Camera mode (applied after preset so ?preset=run_match&cam=onboard works cleanly)
	var cam_key := "cam" if params.has("cam") else ("camera" if params.has("camera") else "")
	if not cam_key.is_empty():
		var req_cam := str(params.get(cam_key, "")).strip_edges().to_lower()
		if req_cam in ["orbit", "chase", "onboard", "walk"]:
			set_camera_mode(req_cam)
			applied.append("cam=%s" % req_cam)
		else:
			ignored.append(cam_key)

	# 7. Sim speed multiplier
	if params.has("speed"):
		var raw_sp := str(params.get("speed", "")).strip_edges()
		if raw_sp.is_valid_float():
			var sp_v := float(raw_sp)
			if sp_v >= 0.25 and sp_v <= 8.0:
				set_sim_speed(sp_v)
				applied.append("speed=%s" % raw_sp)
			else:
				ignored.append("speed")
		else:
			ignored.append("speed")

	# 8. Paused toggle
	if params.has("paused"):
		var raw_p := str(params.get("paused", "")).strip_edges().to_lower()
		if raw_p in ["1", "true", "yes"]:
			set_paused(true)
			applied.append("paused=1")
		elif raw_p in ["0", "false", "no"]:
			set_paused(false)
			applied.append("paused=0")
		else:
			ignored.append("paused")

	return {"ok": true, "applied": applied, "ignored": ignored}


func build_share_query() -> String:
	var parts: Array[String] = []
	var wid := _world.world_id if _world != null else "world-ccw-line-sq-adv-align"
	var sd := _world.seed if _world != null else 100
	var cam_m := camera_rig.get_mode() if camera_rig != null else "orbit"
	parts.append("world=%s" % wid.uri_encode())
	parts.append("seed=%d" % sd)
	parts.append("obs=%s" % _obstacle_preset.uri_encode())
	parts.append("ctrl=%s" % _controller_mode.uri_encode())
	parts.append("cam=%s" % cam_m.uri_encode())
	if _robot_cfg != null:
		if _robot_cfg.chassis_id == "round_8_5in" and _robot_cfg.mechanism_id == "compliant_roller_scoop" and absf(_robot_cfg.track_mm - 202.0) < 0.2:
			parts.append("profile=compact_round_8_5")
		elif _robot_cfg.chassis_id == "round_10in" and _robot_cfg.mechanism_id == "compliant_roller_scoop" and absf(_robot_cfg.track_mm - 202.0) < 0.2:
			parts.append("profile=round_scoop_202")
		elif _robot_cfg.chassis_id == "square_10in" and _robot_cfg.mechanism_id == "fork_and_54mm_gate" and absf(_robot_cfg.track_mm - 202.0) < 0.2:
			parts.append("profile=mule_202")
	if not is_equal_approx(_sim_speed, 1.0):
		var sp_txt := ("%.1f" % _sim_speed) if _sim_speed < 1.0 else ("%d" % int(roundf(_sim_speed)))
		parts.append("speed=%s" % sp_txt)
	return "?" + "&".join(parts)


func _apply_browser_url_params() -> void:
	if not OS.has_feature("web"):
		return
	var raw_q: Variant = JavaScriptBridge.eval("window.location ? (window.location.search || '') : ''", true)
	if raw_q is String:
		var qs := str(raw_q).strip_edges()
		if not qs.is_empty():
			var parsed := parse_query_string(qs)
			if not parsed.is_empty():
				apply_url_params(parsed)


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

	var next_world := RulesetWorld.build(_catalog, clean_wid, eff_div, eff_wall, eff_seed, eff_preset)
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


func set_obstacle_preset(preset_id: String) -> Dictionary:
	if _world == null:
		return {"ok": false, "error": "World not initialized"}
	return set_world(_world.world_id, _world.seed, _world.divider_variant, _world.wall_thickness_in, preset_id)


func set_controller(mode: String) -> Dictionary:
	var clean := mode.strip_edges()
	if not (clean in MissionController.VALID_MODES):
		return {"ok": false, "error": "Unknown controller mode '%s'" % mode}
	_controller_mode = clean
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
	_refresh_overlays_and_hud(true)
	return {"ok": true, "exploded_factor": _exploded_factor}


func set_sizing_box_visible(vis: bool) -> Dictionary:
	_sizing_box_visible = vis
	if robot_rig != null:
		robot_rig.set_sizing_box_visible(vis)
	_refresh_overlays_and_hud(true)
	return {"ok": true, "sizing_box_visible": _sizing_box_visible}


func set_visual_tier(tier: String) -> Dictionary:
	_visual_tier = AssetLibrary.normalize_visual_tier(tier)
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
	var pose_v: Vector3 = robot_rig.get_pose_in() if (robot_rig != null and is_instance_valid(robot_rig)) else Vector3.ZERO
	var ekf_p: Vector3 = _get_active_ekf_pose_in(pose_v)
	var obs_arr: Array[Dictionary] = []
	if arena_builder != null:
		for po in arena_builder.get_live_plush_obstacles():
			if po is Dictionary:
				var d: Dictionary = po as Dictionary
				obs_arr.append({
					"x": snappedf(float(d.get("cx_in", 0.0)), 0.1),
					"y": snappedf(float(d.get("cy_in", 0.0)), 0.1),
					"l": snappedf(float(d.get("length_in", 5.0)), 0.1),
					"w": snappedf(float(d.get("width_in", 4.2)), 0.1),
				})
	var hum_arr: Array[Dictionary] = []
	if _layout != null:
		for hd in _layout.get_human_discs():
			if hd is Dictionary:
				var hdict: Dictionary = hd as Dictionary
				hum_arr.append({
					"x": snappedf(float(hdict.get("cx_in", 0.0)), 0.1),
					"y": snappedf(float(hdict.get("cy_in", 0.0)), 0.1),
					"r": snappedf(float(hdict.get("radius_in", 5.0)), 0.1),
				})
	var sv_arr: Array[Dictionary] = []
	var raw_sv: Variant = _last_mission_out.get("sensed_vehicles", [])
	if raw_sv is Array and _controller_mode == "sensed_recovery":
		for sv in (raw_sv as Array):
			if sv is Dictionary:
				var sd: Dictionary = sv as Dictionary
				sv_arr.append({
					"x": snappedf(float(sd.get("cx_in", 0.0)), 0.1),
					"y": snappedf(float(sd.get("cy_in", 0.0)), 0.1),
					"l": snappedf(float(sd.get("length_in", 5.0)), 0.1),
					"w": snappedf(float(sd.get("width_in", 4.2)), 0.1),
				})
	var plan_arr: Array = []
	var raw_plan: Variant = _last_mission_out.get("planned_path_in", _last_mission_out.get("planned_path", PackedVector2Array()))
	if raw_plan is PackedVector2Array:
		var pp: PackedVector2Array = raw_plan as PackedVector2Array
		var p_step := maxi(1, int(ceilf(float(pp.size()) / 48.0)))
		for i in range(0, pp.size(), p_step):
			plan_arr.append([snappedf(pp[i].x, 0.1), snappedf(pp[i].y, 0.1)])
	var trail_arr: Array = []
	var ekf_trail_arr: Array = []
	var pins_arr: Array[Dictionary] = []
	if sensor_overlay != null:
		var tp := sensor_overlay.get_trail_points()
		var t_step := maxi(1, int(ceilf(float(tp.size()) / 64.0)))
		for i in range(0, tp.size(), t_step):
			trail_arr.append([snappedf(tp[i].x, 0.1), snappedf(tp[i].y, 0.1)])
		if _ekf_ghost_visible or _replay_active:
			var etp := sensor_overlay.get_ekf_trail_points()
			var et_step := maxi(1, int(ceilf(float(etp.size()) / 64.0)))
			for i in range(0, etp.size(), et_step):
				ekf_trail_arr.append([snappedf(etp[i].x, 0.1), snappedf(etp[i].y, 0.1)])
		var raw_pins := sensor_overlay.get_contact_pins()
		var start_p := maxi(0, raw_pins.size() - 40)
		for i in range(start_p, raw_pins.size()):
			var pin: Dictionary = raw_pins[i]
			var pv: Vector2 = pin.get("pos", Vector2.ZERO) as Vector2
			pins_arr.append({"x": snappedf(pv.x, 0.1), "y": snappedf(pv.y, 0.1), "kind": str(pin.get("kind", "vehicle"))})
	var ref_ghost_trail_arr: Array = []
	var ref_ghost_pose_arr: Array = []
	var ref_ghost_rad_in: float = 4.25
	if _reference_ghost_visible and not _reference_ghost.is_empty():
		var rg_pts: PackedVector2Array = _reference_ghost.get("trail_points", PackedVector2Array()) as PackedVector2Array
		var rg_step := maxi(1, int(ceilf(float(rg_pts.size()) / 64.0)))
		for i in range(0, rg_pts.size(), rg_step):
			ref_ghost_trail_arr.append([snappedf(rg_pts[i].x, 0.1), snappedf(rg_pts[i].y, 0.1)])
		var active_t_mm := _replay_play_time_s if _replay_active else _sim_time_s
		var matched_mm := MatchReplay.sample_ghost_at_time(_reference_ghost, active_t_mm)
		if matched_mm.has("pose_in") and matched_mm["pose_in"] is Vector3:
			var gp_mm: Vector3 = matched_mm["pose_in"] as Vector3
			ref_ghost_pose_arr = [snappedf(gp_mm.x, 0.1), snappedf(gp_mm.y, 0.1), snappedf(gp_mm.z, 0.01)]
		var rg_ch := str(_reference_ghost.get("chassis_id", ""))
		var rg_w_def := 8.5 if rg_ch.contains("8_5") else 10.0
		ref_ghost_rad_in = 0.5 * float(_reference_ghost.get("chassis_width_in", rg_w_def))
	var sc_d: Dictionary = _last_mission_out.get("score_breakdown", {}) as Dictionary
	return {
		"robot_pose": [snappedf(pose_v.x, 0.1), snappedf(pose_v.y, 0.1), snappedf(pose_v.z, 0.01)],
		"ekf_pose": [snappedf(ekf_p.x, 0.1), snappedf(ekf_p.y, 0.1), snappedf(ekf_p.z, 0.01)],
		"chassis_shape": _robot_cfg.chassis_shape if _robot_cfg != null else "square",
		"chassis_w_in": snappedf(_robot_cfg.chassis_width_in, 0.05) if _robot_cfg != null else 10.0,
		"chassis_l_in": snappedf(_robot_cfg.chassis_length_in, 0.05) if _robot_cfg != null else 10.0,
		"assigned_box": int(_last_mission_out.get("resolved_box", _world.assigned_box if _world != null else 1)),
		"parked": bool(sc_d.get("parked", false)),
		"direction": _world.direction if _world != null else "ccw",
		"obstacles": obs_arr,
		"human_discs": hum_arr,
		"sensed_vehicles": sv_arr,
		"planned_path": plan_arr,
		"driven_trail": trail_arr,
		"ekf_trail": ekf_trail_arr,
		"reference_ghost_trail": ref_ghost_trail_arr,
		"reference_ghost_pose": ref_ghost_pose_arr,
		"reference_ghost_radius_in": snappedf(ref_ghost_rad_in, 0.02),
		"contact_pins": pins_arr,
	}


func export_replay_json() -> String:
	if _replay == null:
		return "{}"
	var cm_exp: Dictionary = _last_mission_out.get("clearance_margins", {}) as Dictionary
	var meta := {
		"world_id": _world.world_id if _world != null else "world-ccw-line-sq-adv-align",
		"seed": _world.seed if _world != null else 100,
		"obstacle_preset": _obstacle_preset,
		"controller_mode": _controller_mode,
		"chassis_id": _robot_cfg.chassis_id if _robot_cfg != null else "square_10in",
		"chassis_width_in": snappedf(_robot_cfg.chassis_width_in, 0.01) if _robot_cfg != null else 10.0,
		"track_mm": snappedf(_robot_cfg.track_mm, 0.1) if _robot_cfg != null else 190.0,
		"hardware_noise_profile": _hardware_noise_profile,
		"min_wall_clearance_in": float(cm_exp.get("min_wall_in", -1.0)),
		"min_veh_clearance_in": float(cm_exp.get("min_veh_in", -1.0)),
	}
	return JSON.stringify(_to_json_safe(_replay.export_replay_dict(meta)), "\t")


func import_replay_json(json_text: String) -> Dictionary:
	if _replay == null:
		return {"ok": false, "error": "Replay recorder unavailable"}
	var cleaned := json_text.strip_edges()
	if cleaned.is_empty():
		return {"ok": false, "error": "Replay JSON text cannot be empty"}
	var jp := JSON.new()
	if jp.parse(cleaned) != OK or not (jp.data is Dictionary):
		return {"ok": false, "error": "Invalid replay JSON at line %d: %s" % [jp.get_error_line(), jp.get_error_message()]}
	var imported_rep := MatchReplay.new()
	var res := imported_rep.import_replay_dict(jp.data as Dictionary)
	if not bool(res.get("ok", false)):
		return res
	if _live_replay_backup == null and _imported_replay_meta.is_empty():
		_live_replay_backup = _replay
	_replay = imported_rep
	var imp_meta: Dictionary = (res.get("meta", {}) as Dictionary).duplicate(true) if (res.get("meta", null) is Dictionary) else {}
	imp_meta["source"] = "replay"
	_imported_replay_meta = imp_meta
	var act_res := set_replay_active(true)
	if bool(act_res.get("ok", false)):
		scrub_replay_index(0)
	_refresh_overlays_and_hud(true)
	if hud != null:
		var sm: Dictionary = res.get("summary", {}) as Dictionary
		hud.show_toast("Loaded replay (%d frames, %.1fs)." % [int(sm.get("frame_count", 0)), float(sm.get("duration_s", 0.0))], false)
	return res


func _build_current_replay_ghost_dict(source_tag: String, custom_label: String = "") -> Dictionary:
	if _replay == null or _replay.get_frame_count() < 2:
		return {}
	var meta: Dictionary = {}
	if not _imported_replay_meta.is_empty() and (_replay_active or source_tag in ["replay", "mission_log"]):
		meta = _imported_replay_meta.duplicate(true)
		meta["source"] = str(meta.get("source", source_tag))
	else:
		var cm_cur: Dictionary = _last_mission_out.get("clearance_margins", {}) as Dictionary
		var sc_cur: Dictionary = _last_mission_out.get("score_breakdown", {}) as Dictionary
		var w_laps := 0
		var v_laps := 0
		for wc_v in (sc_cur.get("wall_contacts", [0, 0, 0]) as Array):
			if int(wc_v) > 0:
				w_laps += 1
		for vc_v in (sc_cur.get("vehicle_contacts", [0, 0, 0]) as Array):
			if int(vc_v) > 0:
				v_laps += 1
		var rsum := _replay.get_summary()
		var w_cnt := maxi(w_laps, int(rsum.get("wall_event_count", 0)))
		var v_cnt := maxi(v_laps, int(rsum.get("vehicle_event_count", 0)))
		meta = {
			"source": source_tag,
			"world_id": _world.world_id if _world != null else "world-ccw-line-sq-adv-align",
			"seed": _world.seed if _world != null else 100,
			"obstacle_preset": _obstacle_preset,
			"controller_mode": _controller_mode,
			"chassis_id": _robot_cfg.chassis_id if _robot_cfg != null else "square_10in",
			"chassis_width_in": snappedf(_robot_cfg.chassis_width_in, 0.01) if _robot_cfg != null else 10.0,
			"hardware_noise_profile": _hardware_noise_profile,
			"score_total": int(sc_cur.get("total_pts", 0)),
			"final_phase": str(_last_mission_out.get("phase", "")),
			"laps": int(_last_mission_out.get("laps", 0)),
			"wall_contacts": w_cnt,
			"vehicle_contacts": v_cnt,
			"min_wall_clearance_in": float(cm_cur.get("min_wall_in", -1.0)),
			"min_veh_clearance_in": float(cm_cur.get("min_veh_in", -1.0)),
		}
	if not custom_label.strip_edges().is_empty():
		meta["label"] = custom_label.strip_edges()
	return _replay.build_reference_ghost_snapshot(meta, 1.0)


func pin_reference_ghost(label: String = "") -> Dictionary:
	var src := "replay" if _replay_active else ("completed" if str(_last_mission_out.get("phase", "")) in ["DONE", "STOPPED"] else "live")
	var snap := _build_current_replay_ghost_dict(src, label)
	if snap.is_empty() and not _last_completed_ghost.is_empty():
		snap = _last_completed_ghost.duplicate(true)
		if not label.strip_edges().is_empty():
			snap["label"] = label.strip_edges()
	if snap.is_empty():
		return {"ok": false, "error": "No recorded or imported trajectory available to pin yet — run or import a match first"}
	_reference_ghost = snap
	_reference_ghost_visible = true
	if sensor_overlay != null:
		sensor_overlay.set_flag("reference_ghost", true)
	_refresh_overlays_and_hud(true)
	if hud != null and not _headless_stepping:
		hud.show_toast("Pinned reference ghost: %s" % str(_reference_ghost.get("label", "Reference")), false)
	return {
		"ok": true,
		"label": str(_reference_ghost.get("label", "")),
		"comparison": get_reference_ghost_comparison(),
	}


func clear_reference_ghost() -> Dictionary:
	_reference_ghost.clear()
	_reference_ghost_visible = false
	if sensor_overlay != null:
		sensor_overlay.set_flag("reference_ghost", false)
		sensor_overlay.clear_reference_ghost()
	_refresh_overlays_and_hud(true)
	if hud != null and not _headless_stepping:
		hud.show_toast("Cleared reference ghost comparison overlay.", false)
	return {"ok": true, "reference_ghost_pinned": false, "reference_ghost_visible": false}


func set_reference_ghost_visible(enabled: bool) -> Dictionary:
	if enabled and _reference_ghost.is_empty():
		_reference_ghost_visible = false
		if sensor_overlay != null:
			sensor_overlay.set_flag("reference_ghost", false)
		_refresh_overlays_and_hud(true)
		return {"ok": false, "error": "No reference ghost pinned yet — pin a completed or imported run first", "reference_ghost_visible": false}
	_reference_ghost_visible = enabled and not _reference_ghost.is_empty()
	if sensor_overlay != null:
		sensor_overlay.set_flag("reference_ghost", _reference_ghost_visible)
	_refresh_overlays_and_hud(true)
	return {
		"ok": true,
		"reference_ghost_pinned": not _reference_ghost.is_empty(),
		"reference_ghost_visible": _reference_ghost_visible,
		"comparison": get_reference_ghost_comparison(),
	}


func get_reference_ghost_comparison() -> Dictionary:
	if _reference_ghost.is_empty():
		return {
			"pinned": false,
			"visible": false,
			"label": "",
		}
	var cur_dict: Dictionary = {}
	if _replay_active and _replay != null and _replay.get_frame_count() > 0:
		var fr := _replay.get_frame(_replay_index)
		var rsum := _replay.get_summary()
		var wc_up := 0
		var vc_up := 0
		for ev in _replay.get_contact_events():
			if int(ev.get("frame_idx", 0)) <= _replay_index:
				if str(ev.get("kind", "")) == "gray_wall":
					wc_up += 1
				elif str(ev.get("kind", "")) == "vehicle":
					vc_up += 1
		var mw_r := float(_imported_replay_meta.get("min_wall_clearance_in", -1.0)) if not _imported_replay_meta.is_empty() else float((_last_mission_out.get("clearance_margins", {}) as Dictionary).get("min_wall_in", -1.0))
		var mv_r := float(_imported_replay_meta.get("min_veh_clearance_in", -1.0)) if not _imported_replay_meta.is_empty() else float((_last_mission_out.get("clearance_margins", {}) as Dictionary).get("min_veh_in", -1.0))
		var cur_w_id := str(_imported_replay_meta.get("world_id", "")) if not _imported_replay_meta.is_empty() else (_world.world_id if _world != null else "")
		var cur_seed_v := int(_imported_replay_meta.get("seed", _world.seed if _world != null else 100)) if (not _imported_replay_meta.is_empty() and _imported_replay_meta.has("seed")) else (_world.seed if _world != null else 100)
		var cur_obs_v := str(_imported_replay_meta.get("obstacle_preset", "")) if not _imported_replay_meta.is_empty() else _obstacle_preset
		var cur_ch_v := str(_imported_replay_meta.get("chassis_id", "")) if not _imported_replay_meta.is_empty() else (_robot_cfg.chassis_id if _robot_cfg != null else "square_10in")
		var cur_ctrl_v := str(_imported_replay_meta.get("controller_mode", "")) if not _imported_replay_meta.is_empty() else _controller_mode
		cur_dict = {
			"sim_time_s": float(fr.get("time_s", _replay_play_time_s)),
			"score_total": int(fr.get("score_total", 0)),
			"phase": str(fr.get("phase", "")),
			"pose_in": fr.get("pose_in", Vector3.ZERO),
			"wall_contacts": wc_up if _replay_index < _replay.get_frame_count() - 1 else int(rsum.get("wall_event_count", wc_up)),
			"vehicle_contacts": vc_up if _replay_index < _replay.get_frame_count() - 1 else int(rsum.get("vehicle_event_count", vc_up)),
			"min_wall_clearance_in": mw_r,
			"min_veh_clearance_in": mv_r,
			"world_id": cur_w_id,
			"seed": cur_seed_v,
			"obstacle_preset": cur_obs_v,
			"chassis_id": cur_ch_v,
			"controller_mode": cur_ctrl_v,
		}
	else:
		var sc: Dictionary = _last_mission_out.get("score_breakdown", {}) as Dictionary
		var cm: Dictionary = _last_mission_out.get("clearance_margins", {}) as Dictionary
		var rsum_l := _replay.get_summary() if (_replay != null and _imported_replay_meta.is_empty()) else {}
		var w_laps := 0
		var v_laps := 0
		for wc_v in (sc.get("wall_contacts", [0, 0, 0]) as Array):
			if int(wc_v) > 0:
				w_laps += 1
		for vc_v in (sc.get("vehicle_contacts", [0, 0, 0]) as Array):
			if int(vc_v) > 0:
				v_laps += 1
		var pose_cur: Vector3 = robot_rig.get_pose_in() if (robot_rig != null and is_instance_valid(robot_rig)) else (_last_mission_out.get("pose_in", Vector3.ZERO) as Vector3)
		cur_dict = {
			"sim_time_s": _sim_time_s,
			"score_total": int(sc.get("total_pts", 0)),
			"phase": str(_last_mission_out.get("phase", "WAIT_START")),
			"pose_in": pose_cur,
			"wall_contacts": maxi(w_laps, int(rsum_l.get("wall_event_count", 0))),
			"vehicle_contacts": maxi(v_laps, int(rsum_l.get("vehicle_event_count", 0))),
			"min_wall_clearance_in": float(cm.get("min_wall_in", -1.0)),
			"min_veh_clearance_in": float(cm.get("min_veh_in", -1.0)),
			"world_id": _world.world_id if _world != null else "",
			"seed": _world.seed if _world != null else 100,
			"obstacle_preset": _obstacle_preset,
			"chassis_id": _robot_cfg.chassis_id if _robot_cfg != null else "square_10in",
			"controller_mode": _controller_mode,
		}
	return MatchReplay.compute_split_delta(_reference_ghost, cur_dict, _reference_ghost_visible)


func set_replay_active(enabled: bool) -> Dictionary:
	if _replay == null or _replay.get_frame_count() <= 0:
		if enabled:
			return {"ok": false, "error": "No recorded replay frames available yet"}
		_replay_active = false
		_replay_playing = false
		return {"ok": true, "replay_active": false, "replay_index": 0}

	if enabled == _replay_active:
		return {"ok": true, "replay_active": _replay_active, "replay_index": _replay_index}

	if enabled:
		_replay_was_paused = _paused
		_capture_replay_live_snapshot()
		_pause_step_ticks_remaining = 0
		_paused = true
		_apply_pause_physics_state(true)
		Engine.time_scale = 1.0
		Engine.max_physics_steps_per_frame = 8
		_replay_active = true
		_replay_playing = false
		_replay_index = clampi(_replay.get_frame_count() - 1, 0, _replay.get_frame_count() - 1)
		var f0 := _replay.get_frame(_replay_index)
		_replay_play_time_s = float(f0.get("time_s", 0.0))
		_apply_replay_frame(_replay_index)
		_refresh_overlays_and_hud(true)
		return {
			"ok": true,
			"replay_active": true,
			"replay_index": _replay_index,
			"replay_summary": _replay.get_summary(),
		}

	_replay_active = false
	_replay_playing = false
	if _live_replay_backup != null:
		_replay = _live_replay_backup
		_live_replay_backup = null
	_imported_replay_meta.clear()
	_restore_replay_live_snapshot()
	_replay_live_snapshot.clear()
	var target_paused := _replay_was_paused
	_paused = not target_paused
	set_paused(target_paused)
	return {"ok": true, "replay_active": false, "replay_index": _replay_index}


func scrub_replay_index(idx: int) -> Dictionary:
	if _replay == null or _replay.get_frame_count() <= 0:
		return {"ok": false, "error": "No recorded replay frames available yet"}
	if not _replay_active:
		var enter_res := set_replay_active(true)
		if not bool(enter_res.get("ok", false)):
			return enter_res
	_replay_index = clampi(idx, 0, _replay.get_frame_count() - 1)
	var fr := _replay.get_frame(_replay_index)
	_replay_play_time_s = float(fr.get("time_s", 0.0))
	_apply_replay_frame(_replay_index)
	_refresh_overlays_and_hud(true)
	return {
		"ok": true,
		"replay_active": true,
		"replay_index": _replay_index,
		"frame": _summarize_replay_frame(fr),
	}


func jump_replay_contact(direction: int = 1) -> Dictionary:
	if _replay == null or _replay.get_frame_count() <= 0:
		return {"ok": false, "error": "No recorded replay frames available yet"}
	var cur_idx := _replay_index if _replay_active else (-1 if direction >= 0 else _replay.get_frame_count())
	var target_idx := _replay.find_adjacent_contact_frame(cur_idx, direction)
	if target_idx < 0:
		if hud != null:
			hud.show_toast("No gray-wall or plush vehicle contacts recorded in this run.", false)
		return {"ok": false, "error": "No contact events recorded", "contact_event_count": 0}
	_replay_playing = false
	return scrub_replay_index(target_idx)


func jump_replay_event(direction: int = 1) -> Dictionary:
	if _replay == null or _replay.get_frame_count() <= 0:
		return {"ok": false, "error": "No recorded replay frames available yet"}
	var cur_idx := _replay_index if _replay_active else (-1 if direction >= 0 else _replay.get_frame_count())
	var target_idx := _replay.find_adjacent_event_frame(cur_idx, direction)
	if target_idx < 0:
		if hud != null:
			hud.show_toast("No milestone or contact events recorded in this run.", false)
		return {"ok": false, "error": "No timeline events recorded", "marker_count": 0}
	_replay_playing = false
	return scrub_replay_index(target_idx)


func set_replay_playing(playing: bool) -> Dictionary:
	if playing:
		if not _replay_active:
			var enter_res := set_replay_active(true)
			if not bool(enter_res.get("ok", false)):
				return enter_res
		if _replay != null and _replay.get_frame_count() > 1 and _replay_index >= _replay.get_frame_count() - 1:
			_replay_index = 0
			var f0 := _replay.get_frame(0)
			_replay_play_time_s = float(f0.get("time_s", 0.0))
			_apply_replay_frame(0)
	_replay_playing = playing and _replay_active
	_refresh_overlays_and_hud(true)
	return {"ok": true, "replay_playing": _replay_playing, "replay_index": _replay_index}


func set_replay_speed(speed: float) -> Dictionary:
	if not is_finite(speed) or speed <= 0.0:
		return {"ok": false, "error": "Replay speed must be positive and finite"}
	_replay_speed = clampf(speed, 0.25, 4.0)
	_refresh_overlays_and_hud(true)
	return {"ok": true, "replay_speed": _replay_speed}


func set_hardware_noise_profile(profile_id: String) -> Dictionary:
	if not HardwareNoiseProfile.is_valid_profile(profile_id):
		return {"ok": false, "error": "Unknown hardware noise profile '%s'" % profile_id}
	var clean := HardwareNoiseProfile.normalize_profile_id(profile_id)
	_hardware_noise_profile = clean
	_rebuild_simulation_state(true, true, true)
	return {
		"ok": true,
		"hardware_noise_profile": _hardware_noise_profile,
		"hardware_noise_realized": _hardware_noise_realized.duplicate(true),
	}


func import_caliper_bench_json(text: String) -> Dictionary:
	var parsed := HardwareBridge.parse_caliper_or_bench_json(text, _robot_cfg)
	if not bool(parsed.get("ok", false)):
		return parsed
	var r_patch: Dictionary = parsed.get("robot_patch", {}) as Dictionary
	var obs_sz: Variant = parsed.get("obstacle_size_in", null)
	if not r_patch.is_empty():
		var p_res := apply_robot_patch(r_patch)
		if not bool(p_res.get("ok", false)):
			return p_res
	var obs_updated := 0
	if obs_sz is Vector2:
		var osz := obs_sz as Vector2
		var o_res := resize_all_obstacles(osz.x, osz.y)
		if bool(o_res.get("ok", false)):
			obs_updated = int(o_res.get("updated_count", 0))
	var out := {
		"ok": true,
		"schema": str(parsed.get("schema", "")),
		"summary": str(parsed.get("summary", "")),
		"robot_patch": r_patch,
		"obstacles_updated": obs_updated,
		"gates": _robot_cfg.evaluate_gates() if _robot_cfg != null else {},
		"robot_config": _robot_cfg.to_dict() if _robot_cfg != null else {},
	}
	if hud != null:
		hud.show_toast("Imported %s (%s)." % [str(parsed.get("schema", "bench")), str(parsed.get("summary", "applied"))], false)
	return out


func export_caliper_bench_json() -> String:
	var obs_sz := Vector2(5.0, 4.2)
	if _layout != null:
		var obs_list := _layout.get_plush_obstacles()
		if not obs_list.is_empty():
			var o0: Dictionary = obs_list[0]
			obs_sz = Vector2(float(o0.get("length_in", 5.0)), float(o0.get("width_in", 4.2)))
	return HardwareBridge.format_caliper_bench_json(_robot_cfg, obs_sz)


func export_pico2_config_py() -> String:
	var cat_sha := _catalog.get_catalog_sha256() if _catalog != null else ""
	return HardwareBridge.format_pico2_config_py(_robot_cfg, _hardware_noise_profile, cat_sha)


func export_firmware_params_json() -> String:
	var cat_sha := _catalog.get_catalog_sha256() if _catalog != null else ""
	var payload := HardwareBridge.build_firmware_params_v1(_robot_cfg, _hardware_noise_profile, cat_sha)
	return JSON.stringify(_to_json_safe(payload), "\t")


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
	var cat_sha := _catalog.get_catalog_sha256() if _catalog != null else ""
	return HardwareBridge.build_fabrication_zip_bytes(_robot_cfg, _hardware_noise_profile, cat_sha)


func export_fabrication_zip_base64() -> String:
	var cat_sha := _catalog.get_catalog_sha256() if _catalog != null else ""
	return HardwareBridge.build_fabrication_zip_base64(_robot_cfg, _hardware_noise_profile, cat_sha)


func export_mission_log_jsonl() -> String:
	if _mission == null:
		return ""
	return _mission.export_mission_log_jsonl()


func import_mission_log_jsonl(jsonl_text: String) -> Dictionary:
	if _replay == null:
		return {"ok": false, "error": "Replay recorder unavailable"}
	var imported_rep := MatchReplay.new()
	var res := imported_rep.import_mission_log_jsonl(jsonl_text, _robot_cfg, _world)
	if not bool(res.get("ok", false)):
		return res
	if _live_replay_backup == null and _imported_replay_meta.is_empty():
		_live_replay_backup = _replay
	_replay = imported_rep
	_imported_replay_meta = {
		"source": "mission_log",
		"world_id": _world.world_id if _world != null else "",
		"seed": _world.seed if _world != null else 100,
		"obstacle_preset": _obstacle_preset,
		"controller_mode": "mission_log_ekf",
		"chassis_id": _robot_cfg.chassis_id if _robot_cfg != null else "square_10in",
		"chassis_width_in": snappedf(_robot_cfg.chassis_width_in, 0.01) if _robot_cfg != null else 10.0,
	}
	var act_res := set_replay_active(true)
	if bool(act_res.get("ok", false)):
		scrub_replay_index(0)
	_refresh_overlays_and_hud(true)
	if hud != null:
		var sm: Dictionary = res.get("summary", {}) as Dictionary
		hud.show_toast(
			"Loaded mission-log-v1 (%d frames, %.1fs, %s) — EKF-reconstructed 3D replay." % [
				int(sm.get("frame_count", 0)),
				float(sm.get("duration_s", 0.0)),
				str(res.get("final_phase", "WAIT_START")),
			],
			false
		)
	return res


func _capture_replay_live_snapshot() -> void:
	var snap: Dictionary = {}
	if robot_rig != null and is_instance_valid(robot_rig):
		var rsnap := robot_rig.get_state_snapshot()
		snap["pose_in"] = rsnap.get("pose_in", Vector3.ZERO)
		snap["wheel_angles"] = rsnap.get("wheel_angles_rad", Vector2.ZERO)
		snap["lift_m"] = float(rsnap.get("lift_height_m", 0.0))
		snap["gate_open"] = float(rsnap.get("gate_open", 0.0))
		snap["flag_up"] = bool(_mission._flag_servo_up) if _mission != null else false
		snap["robot_xf"] = robot_rig.global_transform if robot_rig.is_inside_tree() else robot_rig.transform
	if arena_builder != null:
		snap["start_flag_up"] = arena_builder.is_start_flag_up()
		var rt := arena_builder.get_red_tire()
		if rt != null and is_instance_valid(rt):
			snap["red_xf"] = rt.global_transform if rt.is_inside_tree() else rt.transform
		var bt := arena_builder.get_blue_tire()
		if bt != null and is_instance_valid(bt):
			snap["blue_xf"] = bt.global_transform if bt.is_inside_tree() else bt.transform
		var plush_xfs: Array[Transform3D] = []
		for pb in arena_builder.get_plush_bodies():
			if pb != null and is_instance_valid(pb):
				plush_xfs.append(pb.global_transform if pb.is_inside_tree() else pb.transform)
		snap["plush_xfs"] = plush_xfs
	if sensor_overlay != null:
		snap["trail_points"] = sensor_overlay.get_trail_points().duplicate()
		snap["ekf_trail_points"] = sensor_overlay.get_ekf_trail_points().duplicate()
	snap["ekf_pose_in"] = _last_mission_out.get("ekf_pose_in", snap.get("pose_in", Vector3.ZERO))
	_replay_live_snapshot = snap


func _restore_replay_live_snapshot() -> void:
	if _replay_live_snapshot.is_empty():
		return
	if robot_rig != null and is_instance_valid(robot_rig):
		robot_rig.apply_replay_pose(
			_replay_live_snapshot.get("pose_in", robot_rig.get_pose_in()) as Vector3,
			_replay_live_snapshot.get("wheel_angles", Vector2.ZERO) as Vector2,
			float(_replay_live_snapshot.get("lift_m", 0.0)),
			float(_replay_live_snapshot.get("gate_open", 0.0)),
			bool(_replay_live_snapshot.get("flag_up", false))
		)
		if _replay_live_snapshot.has("robot_xf"):
			_teleport_rigid_body(robot_rig, _replay_live_snapshot["robot_xf"] as Transform3D)
	if arena_builder != null:
		if _replay_live_snapshot.has("start_flag_up"):
			arena_builder.set_start_flag_up(bool(_replay_live_snapshot["start_flag_up"]))
		if _replay_live_snapshot.has("red_xf"):
			_teleport_rigid_body(arena_builder.get_red_tire(), _replay_live_snapshot["red_xf"] as Transform3D)
		if _replay_live_snapshot.has("blue_xf"):
			_teleport_rigid_body(arena_builder.get_blue_tire(), _replay_live_snapshot["blue_xf"] as Transform3D)
		var pxfs: Array = _replay_live_snapshot.get("plush_xfs", [])
		var bodies := arena_builder.get_plush_bodies()
		for i in range(mini(pxfs.size(), bodies.size())):
			if pxfs[i] is Transform3D:
				_teleport_rigid_body(bodies[i], pxfs[i] as Transform3D)
	if sensor_overlay != null and _replay_live_snapshot.has("trail_points"):
		sensor_overlay.set_trail_points(
			_replay_live_snapshot.get("trail_points", PackedVector2Array()) as PackedVector2Array,
			_replay_live_snapshot.get("ekf_trail_points", PackedVector2Array()) as PackedVector2Array
		)
	if robot_rig != null and is_instance_valid(robot_rig):
		robot_rig.update_ekf_ghost(
			_replay_live_snapshot.get("ekf_pose_in", robot_rig.get_pose_in()) as Vector3,
			_ekf_ghost_visible
		)


func _apply_replay_frame(idx: int) -> void:
	if _replay == null or _replay.get_frame_count() <= 0:
		return
	var fr := _replay.get_frame(idx)
	if fr.is_empty():
		return
	if robot_rig != null and is_instance_valid(robot_rig):
		robot_rig.apply_replay_pose(
			fr.get("pose_in", Vector3.ZERO) as Vector3,
			fr.get("wheel_angles", Vector2.ZERO) as Vector2,
			float(fr.get("lift_m", 0.0)),
			float(fr.get("gate_open", 0.0)),
			bool(fr.get("flag_up", false))
		)
		robot_rig.update_ekf_ghost(
			fr.get("ekf_pose_in", fr.get("pose_in", Vector3.ZERO)) as Vector3,
			_ekf_ghost_visible or _replay_active
		)
	if sensor_overlay != null:
		var trails := _replay.get_trails_up_to(idx)
		sensor_overlay.set_trail_points(
			trails.get("ground_truth", PackedVector2Array()) as PackedVector2Array,
			trails.get("ekf", PackedVector2Array()) as PackedVector2Array
		)
	if arena_builder != null:
		var rxf: Variant = fr.get("red_xf", Transform3D.IDENTITY)
		if rxf is Transform3D and (rxf as Transform3D) != Transform3D.IDENTITY:
			_teleport_rigid_body(arena_builder.get_red_tire(), rxf as Transform3D)
		var bxf: Variant = fr.get("blue_xf", Transform3D.IDENTITY)
		if bxf is Transform3D and (bxf as Transform3D) != Transform3D.IDENTITY:
			_teleport_rigid_body(arena_builder.get_blue_tire(), bxf as Transform3D)
		var pxfs: Array = fr.get("plush_xfs", [])
		var bodies := arena_builder.get_plush_bodies()
		for i in range(mini(pxfs.size(), bodies.size())):
			if pxfs[i] is Transform3D:
				_teleport_rigid_body(bodies[i], pxfs[i] as Transform3D)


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
	if _replay == null:
		return
	var red_xf := Transform3D.IDENTITY
	var blue_xf := Transform3D.IDENTITY
	var plush_xfs: Array[Transform3D] = []
	if arena_builder != null:
		var rt := arena_builder.get_red_tire()
		if rt != null and is_instance_valid(rt):
			red_xf = rt.global_transform if rt.is_inside_tree() else rt.transform
		var bt := arena_builder.get_blue_tire()
		if bt != null and is_instance_valid(bt):
			blue_xf = bt.global_transform if bt.is_inside_tree() else bt.transform
		for pb in arena_builder.get_plush_bodies():
			if pb != null and is_instance_valid(pb):
				plush_xfs.append(pb.global_transform if pb.is_inside_tree() else pb.transform)
	var sc: Dictionary = _last_mission_out.get("score_breakdown", {}) as Dictionary
	var eff_ekf: Vector3 = (ekf_pose_in as Vector3) if (ekf_pose_in is Vector3) else (_last_mission_out.get("ekf_pose_in", pose_in) as Vector3)
	_replay.record_sample(
		_sim_time_s,
		pose_in,
		wheel_angles,
		lift_m,
		gate_open,
		flag_up,
		str(_last_mission_out.get("phase", "WAIT_START")),
		int(_last_mission_out.get("laps", 0)),
		int(sc.get("total_pts", 0)),
		float(sc.get("park_overlap_frac", 0.0)),
		red_xf,
		blue_xf,
		plush_xfs,
		wall_contact,
		vehicle_contact,
		eff_ekf
	)


static func _summarize_replay_frame(fr: Dictionary) -> Dictionary:
	if fr.is_empty():
		return {}
	var p: Vector3 = fr.get("pose_in", Vector3.ZERO) as Vector3
	return {
		"time_s": snappedf(float(fr.get("time_s", 0.0)), 0.01),
		"pose_in": [snappedf(p.x, 0.01), snappedf(p.y, 0.01), snappedf(p.z, 0.001)],
		"phase": str(fr.get("phase", "WAIT_START")),
		"laps": int(fr.get("laps", 0)),
		"score_total": int(fr.get("score_total", 0)),
		"park_overlap_frac": snappedf(float(fr.get("park_overlap_frac", 0.0)), 0.001),
		"wall_contact": bool(fr.get("wall_contact", false)),
		"vehicle_contact": bool(fr.get("vehicle_contact", false)),
	}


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
		var st := mujoco_bridge.get_state()
		if not mujoco_bridge.worker_started and int(st.get("step_count", 0)) == 0:
			var bid := str(st.get("bench_id", "tire_acquisition_bench"))
			mujoco_bridge.open_bench(bid, _robot_cfg)
	_refresh_overlays_and_hud(true)
	return {"ok": true, "active_drawer": _active_drawer}


func open_soft_contact_bench(bench_id: String = "") -> Dictionary:
	if mujoco_bridge == null:
		return {"ok": false, "error": "MuJoCoBridge unavailable"}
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


func export_robot_config_json() -> String:
	if _robot_cfg == null:
		return "{}"
	return JSON.stringify(_to_json_safe(_robot_cfg.to_dict()), "\t")


func export_save_json() -> String:
	if _layout == null:
		return "{}"
	var meta := {
		"robot_config": _robot_cfg.to_dict() if _robot_cfg != null else {},
		"controller_mode": _controller_mode,
		"hardware_noise_profile": _hardware_noise_profile,
		"physical_exchange": _physical_exchange,
		"movable_plush": _movable_plush,
		"visual_tier": _visual_tier,
		"quality_preset": _quality_preset,
		"camera_mode": camera_rig.get_mode() if camera_rig != null else "orbit",
		"overlay_flags": get_overlay_flags(),
		"exploded_factor": _exploded_factor,
		"provenance_notice": PROVENANCE_NOTICE,
	}
	return JSON.stringify(_to_json_safe(_layout.export_save_v1(meta)), "\t")


func import_save_json(text: String) -> Dictionary:
	if text.strip_edges().is_empty():
		return {"ok": false, "error": "Save JSON text cannot be empty"}
	var json := JSON.new()
	if json.parse(text) != OK or not (json.data is Dictionary):
		return {"ok": false, "error": "Invalid save JSON at line %d: %s" % [json.get_error_line(), json.get_error_message()]}
	var data := json.data as Dictionary
	var imp_res := _layout.import_save_v1(data, _catalog)
	if not bool(imp_res.get("ok", false)):
		return {"ok": false, "error": str(imp_res.get("error", "Import failed"))}
	if build_mode != null:
		build_mode.clear_undo_history()

	var new_world := imp_res.get("world", null) as RulesetWorld
	if new_world != null:
		_world = new_world
		_obstacle_preset = new_world.obstacle_preset
	var new_cfg := imp_res.get("robot_config", null) as RobotConfig
	if new_cfg != null:
		_robot_cfg = new_cfg
	if mujoco_bridge != null and _robot_cfg != null:
		mujoco_bridge.update_robot_config(_robot_cfg)
	if data.has("physical_exchange") and typeof(data["physical_exchange"]) == TYPE_BOOL:
		_physical_exchange = bool(data["physical_exchange"])
	if data.has("movable_plush") and typeof(data["movable_plush"]) == TYPE_BOOL:
		_movable_plush = bool(data["movable_plush"])
	if data.has("controller_mode") and str(data["controller_mode"]) in MissionController.VALID_MODES:
		_controller_mode = str(data["controller_mode"])
	if data.has("hardware_noise_profile") and HardwareNoiseProfile.is_valid_profile(str(data["hardware_noise_profile"])):
		_hardware_noise_profile = HardwareNoiseProfile.normalize_profile_id(str(data["hardware_noise_profile"]))
	if data.has("visual_tier") and data["visual_tier"] is String:
		_visual_tier = AssetLibrary.normalize_visual_tier(str(data["visual_tier"]))
		if _asset_library != null:
			_asset_library.set_visual_tier(_visual_tier)
	if data.has("quality_preset") and data["quality_preset"] is String:
		_quality_preset = str(data["quality_preset"]).strip_edges().to_lower()
	if data.has("overlay_flags") and data["overlay_flags"] is Dictionary:
		var saved_flags: Dictionary = data["overlay_flags"]
		if saved_flags.has("ekf_ghost"):
			_ekf_ghost_visible = bool(saved_flags["ekf_ghost"])
		if saved_flags.has("sizing_box"):
			_sizing_box_visible = bool(saved_flags["sizing_box"])
		if sensor_overlay != null:
			sensor_overlay.set_flags(saved_flags)
	if data.has("exploded_factor") and _is_finite_num(data["exploded_factor"]):
		_exploded_factor = clampf(float(data["exploded_factor"]), 0.0, 1.0)
	if data.has("camera_mode") and str(data["camera_mode"]) in CameraRig.VALID_MODES and camera_rig != null:
		camera_rig.set_mode(str(data["camera_mode"]))

	_rebuild_simulation_state(true, true, true)
	return {
		"ok": true,
		"error": "",
		"world_id": _world.world_id if _world != null else "",
		"item_count": _layout.get_items().size(),
	}


func export_run_telemetry_json() -> String:
	var diag := get_diagnostics()
	var payload := {
		"schema": "arena-sim/telemetry/1",
		"provenance_notice": PROVENANCE_NOTICE,
		"disclaimer": "Synthetic simulation telemetry only — not physical hardware measurements or competition qualification.",
		"world_id": diag.get("world_id", ""),
		"experimental_placeholder": diag.get("experimental_placeholder", false),
		"placeholder_reason": diag.get("placeholder_reason", ""),
		"divider_variant": diag.get("divider_variant", "cad_1x1"),
		"wall_thickness_in": diag.get("wall_thickness_in", 1.0),
		"obstacle_preset": diag.get("obstacle_preset", "single_plush"),
		"seed": diag.get("seed", 100),
		"seed_split": diag.get("seed_split", "eval"),
		"assigned_box": diag.get("assigned_box", 1),
		"catalog_sha256": diag.get("catalog_sha256", ""),
		"controller_mode": diag.get("controller_mode", "classical"),
		"hardware_noise_profile": diag.get("hardware_noise_profile", "nominal"),
		"hardware_noise_realized": diag.get("hardware_noise_realized", {}),
		"physical_exchange": diag.get("physical_exchange", true),
		"movable_plush": diag.get("movable_plush", true),
		"sim_time_s": diag.get("sim_time_s", 0.0),
		"sim_ticks": diag.get("sim_ticks", 0),
		"phase": diag.get("phase", "WAIT_START"),
		"stop_reason": diag.get("stop_reason", ""),
		"stall_recoveries": diag.get("stall_recoveries", 0),
		"laps": diag.get("laps", 0),
		"pose_in": diag.get("pose_in", [0.0, 0.0, 0.0]),
		"ekf_pose_in": diag.get("ekf_pose_in", [0.0, 0.0, 0.0]),
		"score_breakdown": diag.get("score_breakdown", {}),
		"ekf_errors": diag.get("ekf_errors", {}),
		"events": _last_mission_out.get("events", {}),
		"band_crossings": _last_mission_out.get("band_crossings", []),
		"gates": diag.get("gates", {}),
		"robot_config": diag.get("robot_config", {}),
		"robot_config_sha256": diag.get("robot_config_sha256", ""),
		"custom_policy_meta": diag.get("custom_policy_meta", {}),
		"clearance_warnings": diag.get("clearance_warnings", []),
		"clearance_margins": diag.get("clearance_margins", {}),
		"soft_contact_state": diag.get("soft_contact_state", {}),
		"session_run_history": _run_history.duplicate(true),
	}
	return JSON.stringify(_to_json_safe(payload), "\t")


func step_headless_ticks(n: int) -> Dictionary:
	var steps := maxi(0, n)
	if _mission == null or robot_rig == null:
		return get_diagnostics()

	_headless_stepping = true
	for _i in range(steps):
		_sim_ticks += 1
		_sim_time_s += FIXED_DT
		var flag_up := (_manual_flag_override == 1) if _manual_flag_override >= 0 else (_sim_time_s >= AUTO_FLAG_RAISE_S)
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


# ==============================================================================
# Internal Simulation & Scene Coordination
# ==============================================================================

func _step_live_physics_tick(dt: float) -> void:
	_sim_ticks += 1
	_sim_time_s += dt
	var flag_up := (_manual_flag_override == 1) if _manual_flag_override >= 0 else (_sim_time_s >= AUTO_FLAG_RAISE_S)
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
		"blue_tire_source_box": int(snap.get("blue_tire_source_box", 0)),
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
	if arena_builder != null:
		arena_builder.set_active_pit_box_parked(bool(_mission._parked) if _mission != null else false)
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
	_hardware_noise_realized = HardwareNoiseProfile.sample_realization(_hardware_noise_profile, seed_for_noise)

	if rebuild_arena_flag and arena_builder != null:
		arena_builder.set_start_flag_up(false)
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
		_mission.reset(_world, _robot_cfg, _layout, {
			"controller_mode": _controller_mode,
			"physical_exchange": _physical_exchange,
			"contact_aware_lanes": true,
			"pit_align_entry": true,
			"catalog": _catalog,
			"hardware_noise": _hardware_noise_realized,
		})
		_last_mission_out = _mission.step({
			"sim_time_s": 0.0,
			"pose_in": spawn_pose,
			"flag_up": false,
		}, 0.0)
		if robot_rig != null:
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

	if build_mode != null:
		build_mode.bind(arena_builder, _layout, _world, _robot_cfg, _movable_plush, _physical_exchange)

	_apply_quality_and_overlay_bindings()
	if _paused:
		_apply_pause_physics_state(true)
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
	if _run_recorded_this_match or _sim_ticks <= 0 or _mission == null:
		return
	var ph := str(_last_mission_out.get("phase", ""))
	if not (ph in ["DONE", "STOPPED"]):
		return
	_run_recorded_this_match = true
	_run_history_seq += 1
	var sc: Dictionary = _last_mission_out.get("score_breakdown", {})
	var wc_arr: Array = sc.get("wall_contacts", [0, 0, 0])
	var vc_arr: Array = sc.get("vehicle_contacts", [0, 0, 0])
	var w_laps := 0
	var v_laps := 0
	for c in wc_arr:
		if int(c) > 0:
			w_laps += 1
	for c in vc_arr:
		if int(c) > 0:
			v_laps += 1
	var rec := {
		"run_num": _run_history_seq,
		"world_id": _world.world_id if _world != null else "",
		"obstacle_preset": _obstacle_preset,
		"seed": _world.seed if _world != null else 100,
		"controller_mode": _controller_mode,
		"chassis_id": _robot_cfg.chassis_id if _robot_cfg != null else "square_10in",
		"mechanism_id": _robot_cfg.mechanism_id if _robot_cfg != null else "fork_and_54mm_gate",
		"track_mm": snappedf(_robot_cfg.track_mm, 0.1) if _robot_cfg != null else 190.0,
		"phase": ph,
		"stop_reason": str(_last_mission_out.get("stop_reason", "")),
		"sim_time_s": snappedf(_sim_time_s, 0.1),
		"laps": int(_last_mission_out.get("laps", 0)),
		"total_pts": int(sc.get("total_pts", 0)),
		"park_overlap_pct": int(roundf(float(sc.get("park_overlap_frac", 0.0)) * 100.0)),
		"wall_contact_laps": w_laps,
		"vehicle_contact_laps": v_laps,
		"line_violations": int(sc.get("line_violations", 0)),
		"stall_recoveries": int(_last_mission_out.get("stall_recoveries", 0)),
		"min_wall_clearance_in": float((_last_mission_out.get("clearance_margins", {}) as Dictionary).get("min_wall_in", -1.0)),
		"min_veh_clearance_in": float((_last_mission_out.get("clearance_margins", {}) as Dictionary).get("min_veh_in", -1.0)),
	}
	_run_history.append(rec)
	if _run_history.size() > MAX_RUN_HISTORY:
		_run_history.remove_at(0)
	var cached_g := _build_current_replay_ghost_dict("completed", "")
	if not cached_g.is_empty():
		_last_completed_ghost = cached_g
	if hud != null and not _headless_stepping:
		var pts_i := int(rec["total_pts"])
		var t_s := float(rec["sim_time_s"])
		if ph == "DONE":
			var ov_pct := int(rec["park_overlap_pct"])
			var bonus_txt := ", +30 speed bonus" if int(sc.get("speed_bonus_pts", 0)) > 0 else ""
			var perf_txt := " (PERFECT 390!)" if pts_i >= 390 else ""
			hud.show_toast("Match DONE — %d/390 pts%s in %.1fs (Park %d%%%s)." % [pts_i, perf_txt, t_s, ov_pct, bonus_txt], false)
		else:
			var sr := str(rec["stop_reason"])
			var sr_txt := (" (%s)" % sr) if not sr.is_empty() else ""
			hud.show_toast("Match STOPPED%s — %d/390 pts at %.1fs." % [sr_txt, pts_i, t_s], true)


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
		_mission.reset(_world, _robot_cfg, _layout, {
			"controller_mode": _controller_mode,
			"physical_exchange": _physical_exchange,
			"contact_aware_lanes": true,
			"pit_align_entry": true,
			"catalog": _catalog,
		})
		_last_mission_out = _mission.step({
			"sim_time_s": 0.0,
			"pose_in": robot_rig.get_pose_in() if robot_rig != null else Vector3(19.479, 39.0, 0.0),
			"flag_up": false,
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
# Wave 48: Non-Blocking Browser Batch Sweep Lab (20 Hz Isolated Kinematics)
# ==============================================================================

func start_batch_sweep(
	seeds_raw: Variant = null,
	noise_profile_id: String = "",
	label: String = ""
) -> Dictionary:
	if _catalog == null or _world == null or _robot_cfg == null:
		return {"ok": false, "error": "Simulator not initialized yet"}

	var parsed_seeds: Array[int] = []
	if seeds_raw is Array:
		for sv in (seeds_raw as Array):
			if _is_finite_num(sv):
				var si := clampi(int(roundf(float(sv))), 0, 999999)
				if not (si in parsed_seeds):
					parsed_seeds.append(si)
					if parsed_seeds.size() >= BATCH_SWEEP_MAX_SEEDS:
						break
	elif seeds_raw is String and not str(seeds_raw).strip_edges().is_empty():
		for tok in str(seeds_raw).split(",", false):
			var clean := tok.strip_edges()
			if clean.is_valid_int():
				var si := clampi(int(clean), 0, 999999)
				if not (si in parsed_seeds):
					parsed_seeds.append(si)
					if parsed_seeds.size() >= BATCH_SWEEP_MAX_SEEDS:
						break
	if parsed_seeds.is_empty():
		parsed_seeds = [100, 101, 102, 103, 104]

	var prof := _hardware_noise_profile
	if not noise_profile_id.strip_edges().is_empty():
		prof = HardwareNoiseProfile.normalize_profile_id(noise_profile_id)

	_batch_seeds = parsed_seeds
	_batch_index = 0
	_batch_noise_profile = prof
	_batch_label = label.strip_edges() if not label.strip_edges().is_empty() else ("%d-Seed %s" % [parsed_seeds.size(), prof])
	_batch_world_id = _world.world_id
	_batch_divider_variant = _world.divider_variant
	_batch_wall_thickness_in = _world.wall_thickness_in
	_batch_obstacle_preset = _world.obstacle_preset
	_batch_controller_mode = "classical" if _controller_mode == "manual_teleop" else _controller_mode
	_batch_chassis_id = _robot_cfg.chassis_id
	_batch_track_mm = _robot_cfg.track_mm
	_batch_cfg_snapshot = _robot_cfg.clone()
	_batch_results.clear()
	_batch_results_b.clear()
	_batch_contact_points.clear()
	_batch_is_duel = false
	_batch_ctrl_b = ""
	_batch_duel_source_policy_id = ""
	_batch_duel_source_policy_id_a = ""
	_batch_duel_policy_json_a = ""
	_batch_duel_policy_json_b = ""
	_batch_side_b = false
	_batch_worker_mc = null
	_batch_active = true
	_prepare_next_batch_seed()
	_hud_dirty = true
	if hud != null:
		hud.refresh_from_diagnostics(get_diagnostics())
	_push_js_bridge_state()
	return {"ok": true, "state": get_batch_sweep_state()}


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
	if _catalog == null or _world == null or _robot_cfg == null:
		return {"ok": false, "error": "Simulator not initialized yet"}

	var eff_a := ctrl_a.strip_edges()
	if eff_a.is_empty():
		eff_a = "classical" if _controller_mode == "manual_teleop" else _controller_mode
	var eff_b := ctrl_b.strip_edges()
	if eff_b.is_empty():
		eff_b = "rl_compact_8_5_policy" if eff_a != "rl_compact_8_5_policy" else "sensed_recovery"
	if not (eff_a in MissionController.VALID_MODES) or eff_a == "manual_teleop":
		return {"ok": false, "error": "Unsupported duel controller A: %s" % eff_a}
	if not (eff_b in MissionController.VALID_MODES) or eff_b == "manual_teleop":
		return {"ok": false, "error": "Unsupported duel controller B: %s" % eff_b}

	var parsed_seeds: Array[int] = []
	if seeds_raw is Array:
		for sv in (seeds_raw as Array):
			if _is_finite_num(sv):
				var si := clampi(int(roundf(float(sv))), 0, 999999)
				if not (si in parsed_seeds):
					parsed_seeds.append(si)
					if parsed_seeds.size() >= BATCH_SWEEP_MAX_SEEDS:
						break
	elif seeds_raw is String and not str(seeds_raw).strip_edges().is_empty():
		for tok in str(seeds_raw).split(",", false):
			var clean := tok.strip_edges()
			if clean.is_valid_int():
				var si := clampi(int(clean), 0, 999999)
				if not (si in parsed_seeds):
					parsed_seeds.append(si)
					if parsed_seeds.size() >= BATCH_SWEEP_MAX_SEEDS:
						break
	if parsed_seeds.is_empty():
		parsed_seeds = [100, 101, 102, 103, 104]

	var prof := _hardware_noise_profile
	if not noise_profile_id.strip_edges().is_empty():
		prof = HardwareNoiseProfile.normalize_profile_id(noise_profile_id)

	_batch_seeds = parsed_seeds
	_batch_index = 0
	_batch_noise_profile = prof
	_batch_label = label.strip_edges() if not label.strip_edges().is_empty() else ("Duel %s vs %s (%d)" % [eff_a, eff_b, parsed_seeds.size()])
	_batch_world_id = _world.world_id
	_batch_divider_variant = _world.divider_variant
	_batch_wall_thickness_in = _world.wall_thickness_in
	_batch_obstacle_preset = _world.obstacle_preset
	_batch_controller_mode = eff_a
	_batch_ctrl_b = eff_b
	_batch_duel_source_policy_id = source_policy_id_b
	_batch_duel_source_policy_id_a = source_policy_id_a
	_batch_duel_policy_json_a = policy_json_a
	_batch_duel_policy_json_b = policy_json_b
	_batch_is_duel = true
	_batch_side_b = false
	_batch_chassis_id = _robot_cfg.chassis_id
	_batch_track_mm = _robot_cfg.track_mm
	_batch_cfg_snapshot = _robot_cfg.clone()
	_batch_results.clear()
	_batch_results_b.clear()
	_batch_contact_points.clear()
	_batch_worker_mc = null
	_batch_active = true
	_prepare_next_batch_seed()
	_hud_dirty = true
	if hud != null:
		hud.refresh_from_diagnostics(get_diagnostics())
	_push_js_bridge_state()
	return {"ok": true, "state": get_batch_duel_state()}


func cancel_batch_sweep() -> Dictionary:
	_batch_active = false
	_batch_worker_mc = null
	_hud_dirty = true
	if hud != null:
		hud.refresh_from_diagnostics(get_diagnostics())
	_push_js_bridge_state()
	return {"ok": true, "state": get_batch_sweep_state()}


func _prepare_next_batch_seed() -> void:
	if _batch_index >= _batch_seeds.size():
		_batch_active = false
		_batch_worker_mc = null
		return
	var cur_seed := _batch_seeds[_batch_index]
	var w := RulesetWorld.build(
		_catalog,
		_batch_world_id,
		_batch_divider_variant,
		_batch_wall_thickness_in,
		cur_seed,
		_batch_obstacle_preset
	)
	var lay := ArenaLayoutModel.from_world(w)
	var hw_realized := HardwareNoiseProfile.sample_realization(_batch_noise_profile, cur_seed)
	var active_ctrl := _batch_ctrl_b if (_batch_is_duel and _batch_side_b) else _batch_controller_mode
	var mc := MissionController.new()
	if active_ctrl == "custom_rl_policy":
		var snap_json := ""
		if _batch_is_duel and not _batch_side_b and not _batch_duel_policy_json_a.is_empty():
			snap_json = _batch_duel_policy_json_a
		elif _batch_is_duel and _batch_side_b and not _batch_duel_policy_json_b.is_empty():
			snap_json = _batch_duel_policy_json_b
		if not snap_json.is_empty():
			mc.load_custom_policy_json(snap_json)
		elif _mission != null and _mission.has_custom_policy():
			mc._custom_policy_weights = _mission._custom_policy_weights.duplicate()
			mc._custom_policy_arch = _mission._custom_policy_arch
			mc._custom_policy_hidden_dim = _mission._custom_policy_hidden_dim
			mc._custom_policy_meta = _mission._custom_policy_meta.duplicate(true)
	mc.reset(w, _batch_cfg_snapshot, lay, {
		"controller_mode": active_ctrl,
		"physical_exchange": _physical_exchange,
		"contact_aware_lanes": true,
		"pit_align_entry": true,
		"sensor_noise": _batch_noise_profile != "nominal",
		"hardware_noise": hw_realized,
		"sensor_seed": cur_seed,
		"catalog": _catalog,
	})
	_batch_worker_mc = mc
	_batch_worker_t = 0.0
	_batch_worker_ticks = 0
	_batch_prev_wc_sum = 0
	_batch_prev_vc_sum = 0


func step_batch_sweep_budget(max_ticks: int = BATCH_SWEEP_TICKS_PER_FRAME) -> Dictionary:
	if not _batch_active:
		return get_batch_sweep_state()
	var budget := maxi(1, max_ticks)
	var finished_any := false
	while _batch_active and budget > 0:
		if _batch_worker_mc == null:
			_prepare_next_batch_seed()
			if not _batch_active or _batch_worker_mc == null:
				break
		_batch_worker_t += BATCH_SWEEP_DT_S
		_batch_worker_ticks += 1
		budget -= 1
		var step_out := _batch_worker_mc.step({
			"sim_time_s": _batch_worker_t,
			"flag_up": _batch_worker_t >= 0.60,
		}, BATCH_SWEEP_DT_S)
		var sc_live: Dictionary = step_out.get("score_breakdown", {})
		var wc_arr: Array = sc_live.get("wall_contacts", [0, 0, 0])
		var vc_arr: Array = sc_live.get("vehicle_contacts", [0, 0, 0])
		var wc_sum := int(wc_arr[0]) + int(wc_arr[1]) + int(wc_arr[2])
		var vc_sum := int(vc_arr[0]) + int(vc_arr[1]) + int(vc_arr[2])
		var pose_v: Vector3 = step_out.get("pose_in", Vector3.ZERO)
		if wc_sum > _batch_prev_wc_sum and _batch_contact_points.size() < 400:
			_batch_contact_points.append({"x_in": snappedf(pose_v.x, 0.1), "y_in": snappedf(pose_v.y, 0.1), "kind": "wall", "seed": _batch_seeds[_batch_index]})
		if vc_sum > _batch_prev_vc_sum and _batch_contact_points.size() < 400:
			_batch_contact_points.append({"x_in": snappedf(pose_v.x, 0.1), "y_in": snappedf(pose_v.y, 0.1), "kind": "vehicle", "seed": _batch_seeds[_batch_index]})
		_batch_prev_wc_sum = wc_sum
		_batch_prev_vc_sum = vc_sum

		var ph := str(step_out.get("phase", ""))
		if ph in ["DONE", "STOPPED"] or _batch_worker_ticks >= BATCH_SWEEP_MAX_TICKS_PER_SEED:
			var final_sc := _batch_worker_mc.compute_score()
			var fwc: Array = final_sc.get("wall_contacts", [0, 0, 0])
			var fvc: Array = final_sc.get("vehicle_contacts", [0, 0, 0])
			var wc_laps := (1 if int(fwc[0]) > 0 else 0) + (1 if int(fwc[1]) > 0 else 0) + (1 if int(fwc[2]) > 0 else 0)
			var vc_laps := (1 if int(fvc[0]) > 0 else 0) + (1 if int(fvc[1]) > 0 else 0) + (1 if int(fvc[2]) > 0 else 0)
			var rec_item := {
				"seed": _batch_seeds[_batch_index],
				"phase": ph if not ph.is_empty() else "TIMEOUT",
				"stop_reason": str(step_out.get("stop_reason", "")),
				"laps": int(step_out.get("laps", 0)),
				"total_pts": int(final_sc.get("total_pts", 0)),
				"sim_time_s": snappedf(_batch_worker_t, 0.1),
				"wc_laps": wc_laps,
				"vc_laps": vc_laps,
				"line_violations": int(final_sc.get("line_violations", 0)),
				"exchange_result": str(_batch_worker_mc._exchange_result),
				"parked": bool(_batch_worker_mc._parked),
			}
			if _batch_is_duel and _batch_side_b:
				_batch_results_b.append(rec_item)
				_batch_side_b = false
				_batch_index += 1
			elif _batch_is_duel:
				_batch_results.append(rec_item)
				_batch_side_b = true
			else:
				_batch_results.append(rec_item)
				_batch_index += 1
			_batch_worker_mc = null
			finished_any = true
			_prepare_next_batch_seed()

	if finished_any:
		if not _batch_active and _batch_is_duel:
			_record_cem_snapshot_duel_result()
		if sensor_overlay != null:
			sensor_overlay.set_batch_heatmap_points(_batch_contact_points)
		_hud_dirty = true
		if hud != null:
			hud.refresh_from_diagnostics(get_diagnostics())
		_push_js_bridge_state()
	return get_batch_sweep_state()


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
	return _batch_contact_points.duplicate(true)


func get_batch_sweep_state() -> Dictionary:
	var total := _batch_seeds.size()
	var completed := _batch_results.size()
	var done_cnt := 0
	var wc0_cnt := 0
	var perf_cnt := 0
	var lv_sum := 0
	var pts_arr: Array[int] = []
	var pts_sum := 0.0
	var time_sum := 0.0
	var min_pts := 390
	var max_pts := 0
	for r in _batch_results:
		var p := int(r.get("total_pts", 0))
		pts_arr.append(p)
		pts_sum += float(p)
		min_pts = mini(min_pts, p)
		max_pts = maxi(max_pts, p)
		if str(r.get("phase", "")) == "DONE":
			done_cnt += 1
			time_sum += float(r.get("sim_time_s", 0.0))
		if int(r.get("wc_laps", 0)) == 0:
			wc0_cnt += 1
		if p >= 390:
			perf_cnt += 1
		lv_sum += int(r.get("line_violations", 0))
	pts_arr.sort()
	var med_pts := 0.0
	if not pts_arr.is_empty():
		var mid := pts_arr.size() / 2
		med_pts = float(pts_arr[mid]) if (pts_arr.size() % 2 == 1) else (0.5 * float(pts_arr[mid - 1] + pts_arr[mid]))
	var mean_pts := snappedf(pts_sum / float(completed), 0.1) if completed > 0 else 0.0
	var avg_t := snappedf(time_sum / float(done_cnt), 0.1) if done_cnt > 0 else 0.0
	return {
		"active": _batch_active,
		"label": _batch_label,
		"completed": completed,
		"total": total,
		"progress_frac": (float(completed) / float(total)) if total > 0 else 0.0,
		"world_id": _batch_world_id,
		"obstacle_preset": _batch_obstacle_preset,
		"controller_mode": _batch_controller_mode,
		"chassis_id": _batch_chassis_id,
		"track_mm": snappedf(_batch_track_mm, 0.1),
		"noise_profile": _batch_noise_profile,
		"summary": {
			"done": done_cnt,
			"wc0": wc0_cnt,
			"perfect_390": perf_cnt,
			"mean_pts": mean_pts,
			"median_pts": snappedf(med_pts, 0.1),
			"min_pts": min_pts if completed > 0 else 0,
			"max_pts": max_pts if completed > 0 else 0,
			"avg_time_s": avg_t,
			"line_violations": lv_sum,
		},
		"results": _batch_results.duplicate(true),
		"contact_count": _batch_contact_points.size(),
		"provenance": "Browser 20 Hz fast-kinematics synthetic sweep — not physically measured hardware; use arena_sim/tools/benchmark_suite.py for 120 Hz 3D Jolt.",
	}


func export_batch_sweep_csv() -> String:
	var st := get_batch_sweep_state()
	var lines: Array[String] = [
		"seed,world_id,obstacle_preset,controller_mode,chassis_id,track_mm,noise_profile,phase,laps,total_pts,sim_time_s,wc_laps,vc_laps,line_violations,exchange_result,parked,provenance"
	]
	for r in (st.get("results", []) as Array):
		var rd: Dictionary = r as Dictionary
		lines.append(
			"%d,%s,%s,%s,%s,%.1f,%s,%s,%d,%d,%.1f,%d,%d,%d,%s,%s,browser_20hz_fast_kinematics_synthetic_not_hardware" % [
				int(rd.get("seed", 0)),
				str(st.get("world_id", "")),
				str(st.get("obstacle_preset", "")),
				str(st.get("controller_mode", "")),
				str(st.get("chassis_id", "")),
				float(st.get("track_mm", 0.0)),
				str(st.get("noise_profile", "nominal")),
				str(rd.get("phase", "")),
				int(rd.get("laps", 0)),
				int(rd.get("total_pts", 0)),
				float(rd.get("sim_time_s", 0.0)),
				int(rd.get("wc_laps", 0)),
				int(rd.get("vc_laps", 0)),
				int(rd.get("line_violations", 0)),
				str(rd.get("exchange_result", "")),
				"true" if bool(rd.get("parked", false)) else "false",
			]
		)
	return "\n".join(lines) + "\n"


func export_batch_sweep_markdown() -> String:
	var st := get_batch_sweep_state()
	var sm: Dictionary = st.get("summary", {})
	var n := int(st.get("completed", 0))
	var lines: Array[String] = [
		"### Browser 20 Hz Fast-Kinematics Multi-Seed Sweep (Synthetic — Not Physical Hardware)",
		"",
		"- **Config:** `%s` · `%s` · `%s` · `%s` (`%.1f mm`) · noise=`%s`" % [
			str(st.get("world_id", "")),
			str(st.get("obstacle_preset", "")),
			str(st.get("controller_mode", "")),
			str(st.get("chassis_id", "")),
			float(st.get("track_mm", 0.0)),
			str(st.get("noise_profile", "nominal")),
		],
		"- **Summary (%d/%d seeds):** DONE `%d/%d` · `wc=0`: `%d/%d` · `390/390`: `%d/%d` · Mean **`%.1f/390`** · Median `%.1f` · Avg `%.1fs` · LV `%d`" % [
			n,
			int(st.get("total", 0)),
			int(sm.get("done", 0)),
			n,
			int(sm.get("wc0", 0)),
			n,
			int(sm.get("perfect_390", 0)),
			n,
			float(sm.get("mean_pts", 0.0)),
			float(sm.get("median_pts", 0.0)),
			float(sm.get("avg_time_s", 0.0)),
			int(sm.get("line_violations", 0)),
		],
		"",
		"| Seed | Phase | Laps | Score | Time | W-Laps | V-Laps | Exch | Parked |",
		"| ---: | --- | ---: | ---: | ---: | ---: | ---: | --- | --- |",
	]
	for r in (st.get("results", []) as Array):
		var rd: Dictionary = r as Dictionary
		lines.append(
			"| %d | %s | %d | %d/390 | %.1fs | %d | %d | %s | %s |" % [
				int(rd.get("seed", 0)),
				str(rd.get("phase", "")),
				int(rd.get("laps", 0)),
				int(rd.get("total_pts", 0)),
				float(rd.get("sim_time_s", 0.0)),
				int(rd.get("wc_laps", 0)),
				int(rd.get("vc_laps", 0)),
				str(rd.get("exchange_result", "")),
				"yes" if bool(rd.get("parked", false)) else "no",
			]
		)
	lines.append("")
	lines.append("> _Note: Fast browser 20 Hz kinematics surrogate (not physically measured hardware); run `arena_sim/tools/benchmark_suite.py` for full 120 Hz 3D Jolt benchmarks._")
	return "\n".join(lines) + "\n"


func get_batch_duel_state() -> Dictionary:
	var total_pairs := _batch_seeds.size() if _batch_is_duel else 0
	var comp_pairs := mini(_batch_results.size(), _batch_results_b.size()) if _batch_is_duel else 0
	var pairs: Array[Dictionary] = []
	var sum_a := 0.0
	var sum_b := 0.0
	var time_a := 0.0
	var time_b := 0.0
	var done_a := 0
	var done_b := 0
	var wc0_a := 0
	var wc0_b := 0
	var perf_a := 0
	var perf_b := 0
	var wins_b := 0
	var ties := 0
	var losses_b := 0
	for i in range(comp_pairs):
		var ra: Dictionary = _batch_results[i]
		var rb: Dictionary = _batch_results_b[i]
		var pa := int(ra.get("total_pts", 0))
		var pb := int(rb.get("total_pts", 0))
		var ta := float(ra.get("sim_time_s", 0.0))
		var tb := float(rb.get("sim_time_s", 0.0))
		sum_a += float(pa)
		sum_b += float(pb)
		if str(ra.get("phase", "")) == "DONE":
			done_a += 1
			time_a += ta
		if str(rb.get("phase", "")) == "DONE":
			done_b += 1
			time_b += tb
		if int(ra.get("wc_laps", 0)) == 0:
			wc0_a += 1
		if int(rb.get("wc_laps", 0)) == 0:
			wc0_b += 1
		if pa >= 390:
			perf_a += 1
		if pb >= 390:
			perf_b += 1
		var winner := "tie"
		if pb > pa:
			wins_b += 1
			winner = "B"
		elif pb < pa:
			losses_b += 1
			winner = "A"
		else:
			ties += 1
		pairs.append({
			"seed": int(ra.get("seed", 0)),
			"pts_a": pa,
			"pts_b": pb,
			"delta_pts": pb - pa,
			"time_a": ta,
			"time_b": tb,
			"winner": winner,
		})
	var mean_a := snappedf(sum_a / float(comp_pairs), 0.1) if comp_pairs > 0 else 0.0
	var mean_b := snappedf(sum_b / float(comp_pairs), 0.1) if comp_pairs > 0 else 0.0
	var total_runs := total_pairs * 2
	var done_runs := (_batch_results.size() + _batch_results_b.size()) if _batch_is_duel else 0
	return {
		"is_duel": _batch_is_duel,
		"active": _batch_active and _batch_is_duel,
		"label": _batch_label if _batch_is_duel else "",
		"world_id": _batch_world_id,
		"obstacle_preset": _batch_obstacle_preset,
		"chassis_id": _batch_chassis_id,
		"track_mm": snappedf(_batch_track_mm, 0.1),
		"noise_profile": _batch_noise_profile,
		"controller_a": _batch_controller_mode if _batch_is_duel else "",
		"controller_b": _batch_ctrl_b if _batch_is_duel else "",
		"source_policy_id": _batch_duel_source_policy_id if _batch_is_duel else "",
		"source_policy_id_a": _batch_duel_source_policy_id_a if _batch_is_duel else "",
		"completed_pairs": comp_pairs,
		"total_pairs": total_pairs,
		"progress_frac": (float(done_runs) / float(total_runs)) if total_runs > 0 else 0.0,
		"mean_a": mean_a,
		"mean_b": mean_b,
		"delta_mean": snappedf(mean_b - mean_a, 0.1),
		"wins_b": wins_b,
		"ties": ties,
		"losses_b": losses_b,
		"done_a": done_a,
		"done_b": done_b,
		"wc0_a": wc0_a,
		"wc0_b": wc0_b,
		"perfect_a": perf_a,
		"perfect_b": perf_b,
		"avg_time_a": snappedf(time_a / float(done_a), 0.1) if done_a > 0 else 0.0,
		"avg_time_b": snappedf(time_b / float(done_b), 0.1) if done_b > 0 else 0.0,
		"pairs": pairs,
		"provenance": "Browser 20 Hz paired-CRN fast-kinematics duel (synthetic surrogate — not physically measured hardware; use arena_sim/tools/benchmark_suite.py for 120 Hz 3D Jolt).",
	}


func export_batch_duel_markdown() -> String:
	var d := get_batch_duel_state()
	var n := int(d.get("completed_pairs", 0))
	var ca := str(d.get("controller_a", "A"))
	var cb := str(d.get("controller_b", "B"))
	var lines: Array[String] = [
		"### Browser 20 Hz Paired-CRN Controller Duel (Synthetic — Not Physical Hardware)",
		"",
		"- **Arena & Robot:** `%s` · `%s` · `%s` (`%.1f mm`) · noise=`%s`" % [
			str(d.get("world_id", "")),
			str(d.get("obstacle_preset", "")),
			str(d.get("chassis_id", "")),
			float(d.get("track_mm", 0.0)),
			str(d.get("noise_profile", "nominal")),
		],
		"- **A (`%s`) vs B (`%s`) over %d/%d paired CRN seeds:** Mean **%.1f** vs **%.1f** (**%+.1f pts**) · W/T/L (for B): **`%d/%d/%d`** · `390/390`: `%d` vs `%d` · Avg t: `%.1fs` vs `%.1fs`" % [
			ca,
			cb,
			n,
			int(d.get("total_pairs", 0)),
			float(d.get("mean_a", 0.0)),
			float(d.get("mean_b", 0.0)),
			float(d.get("delta_mean", 0.0)),
			int(d.get("wins_b", 0)),
			int(d.get("ties", 0)),
			int(d.get("losses_b", 0)),
			int(d.get("perfect_a", 0)),
			int(d.get("perfect_b", 0)),
			float(d.get("avg_time_a", 0.0)),
			float(d.get("avg_time_b", 0.0)),
		],
		"",
		"| Seed | A (%s) | B (%s) | Δ (B-A) | A Time | B Time | Winner |" % [ca, cb],
		"| ---: | ---: | ---: | ---: | ---: | ---: | --- |",
	]
	for p in (d.get("pairs", []) as Array):
		var pd := p as Dictionary
		lines.append(
			"| %d | %d/390 | %d/390 | %+d | %.1fs | %.1fs | %s |" % [
				int(pd.get("seed", 0)),
				int(pd.get("pts_a", 0)),
				int(pd.get("pts_b", 0)),
				int(pd.get("delta_pts", 0)),
				float(pd.get("time_a", 0.0)),
				float(pd.get("time_b", 0.0)),
				str(pd.get("winner", "tie")),
			]
		)
	lines.append("")
	lines.append("> _Note: Fast browser 20 Hz kinematics surrogate (not physically measured hardware); run `arena_sim/tools/benchmark_suite.py --compare` for full 120 Hz 3D Jolt CRN comparisons._")
	return "\n".join(lines) + "\n"


# ==============================================================================
# Wave 70: Live In-Browser CEM RL Policy Trainer (20 Hz Fast-Kinematics)
# ==============================================================================

func start_browser_cem_train(
	generations: int = 4,
	pop_size: int = 8,
	train_seeds: Variant = null,
	master_seed: int = 42,
	preset_id: String = ""
) -> Dictionary:
	if _cem_trainer == null:
		_cem_trainer = BrowserCemTrainer.new()
	var opts: Dictionary = {
		"generations": generations,
		"pop_size": pop_size,
		"master_seed": master_seed,
		"physical_exchange": _physical_exchange,
		"robot_config_sha256": get_robot_config_sha256(),
	}
	if train_seeds is Array and not (train_seeds as Array).is_empty():
		opts["train_seeds"] = train_seeds
	elif preset_id.strip_edges().is_empty():
		opts["train_seeds"] = [0, 1]
	if not preset_id.strip_edges().is_empty():
		opts["preset_id"] = preset_id.strip_edges()
	var res := _cem_trainer.start(_catalog, _world, _robot_cfg, opts)
	if bool(res.get("ok", false)):
		_batch_duel_source_policy_id = ""
		_batch_duel_source_policy_id_a = ""
	_hud_dirty = true
	if hud != null:
		hud.refresh_from_diagnostics(get_diagnostics())
	_push_js_bridge_state()
	return res


func start_browser_cem_preset(
	preset_id: String = "quick_demo",
	master_seed: int = 42
) -> Dictionary:
	var pdef := BrowserCemTrainer.get_preset(preset_id)
	if pdef.is_empty():
		return {"ok": false, "error": "Unknown browser CEM preset '%s' (expected quick_demo, multi_seed_gen, or deep_generalize)" % preset_id}
	return start_browser_cem_train(
		int(pdef.get("generations", 4)),
		int(pdef.get("pop_size", 8)),
		(pdef.get("train_seeds", [0, 1]) as Array).duplicate(),
		master_seed,
		str(pdef.get("id", preset_id))
	)


func _find_cem_snapshot_idx(policy_id: String) -> int:
	var target := policy_id.strip_edges()
	for i in range(_cem_snapshots.size()):
		if str(_cem_snapshots[i].get("policy_id", "")) == target:
			return i
	return -1


func _store_current_cem_snapshot() -> Dictionary:
	if _cem_trainer == null or not _cem_trainer.has_policy():
		return {}
	var st := _cem_trainer.get_state()
	var hist: Array = st.get("history", []) as Array
	if hist.is_empty():
		return {}
	var pjson := _cem_trainer.export_policy_json()
	if pjson.is_empty():
		return {}
	var pid := str(st.get("policy_id", ""))
	if pid.is_empty():
		return {}
	var entry := {
		"policy_id": pid,
		"preset_id": str(st.get("preset_id", "custom")),
		"preset_label": str(st.get("preset_label", "Custom")),
		"world_id": str(st.get("world_id", "")),
		"chassis_id": str(st.get("chassis_id", "")),
		"train_seeds": (st.get("train_seeds", [0, 1]) as Array).duplicate(),
		"generations": int(st.get("generations", 0)),
		"pop_size": int(st.get("pop_size", 0)),
		"master_seed": int(st.get("master_seed", 42)),
		"best_score": float(st.get("best_score", 0.0)),
		"best_fitness": float(st.get("best_fitness", 0.0)),
		"best_done_rate": float(st.get("best_done_rate", 0.0)),
		"policy_json": pjson,
		"eval_summary": {},
	}
	var existing_i := _find_cem_snapshot_idx(pid)
	if existing_i >= 0:
		entry["eval_summary"] = (_cem_snapshots[existing_i].get("eval_summary", {}) as Dictionary).duplicate(true)
		_cem_snapshots[existing_i] = entry
	else:
		_cem_snapshots.append(entry)
		while _cem_snapshots.size() > MAX_CEM_SNAPSHOTS:
			_cem_snapshots.remove_at(0)
	_selected_cem_snapshot_id = pid
	return entry


func _record_cem_snapshot_duel_result() -> void:
	if _batch_duel_source_policy_id.is_empty():
		return
	var idx := _find_cem_snapshot_idx(_batch_duel_source_policy_id)
	if idx < 0:
		return
	var d := get_batch_duel_state()
	if int(d.get("completed_pairs", 0)) <= 0:
		return
	var opp := _batch_duel_source_policy_id_a if not _batch_duel_source_policy_id_a.is_empty() else str(d.get("controller_a", "classical"))
	_cem_snapshots[idx]["eval_summary"] = {
		"opponent": opp,
		"completed_pairs": int(d.get("completed_pairs", 0)),
		"mean_a": float(d.get("mean_a", 0.0)),
		"mean_b": float(d.get("mean_b", 0.0)),
		"delta_mean": float(d.get("delta_mean", 0.0)),
		"wins_b": int(d.get("wins_b", 0)),
		"ties": int(d.get("ties", 0)),
		"losses_b": int(d.get("losses_b", 0)),
		"pairs": (d.get("pairs", []) as Array).duplicate(true),
	}


func list_browser_cem_snapshots() -> Array[Dictionary]:
	var out: Array[Dictionary] = []
	var cur_world := _world.world_id if _world != null else ""
	var cur_chassis := _robot_cfg.chassis_id if _robot_cfg != null else ""
	for snap in _cem_snapshots:
		var pid := str(snap.get("policy_id", ""))
		var snap_w := str(snap.get("world_id", ""))
		var snap_c := str(snap.get("chassis_id", ""))
		out.append({
			"policy_id": pid,
			"selected": pid == _selected_cem_snapshot_id,
			"preset_id": str(snap.get("preset_id", "custom")),
			"preset_label": str(snap.get("preset_label", "Custom")),
			"world_id": snap_w,
			"chassis_id": snap_c,
			"world_mismatch": (not snap_w.is_empty()) and (not cur_world.is_empty()) and (snap_w != cur_world),
			"chassis_mismatch": (not snap_c.is_empty()) and (not cur_chassis.is_empty()) and (snap_c != cur_chassis),
			"train_seeds": (snap.get("train_seeds", []) as Array).duplicate(),
			"generations": int(snap.get("generations", 0)),
			"pop_size": int(snap.get("pop_size", 0)),
			"master_seed": int(snap.get("master_seed", 42)),
			"best_score": float(snap.get("best_score", 0.0)),
			"best_fitness": float(snap.get("best_fitness", 0.0)),
			"best_done_rate": float(snap.get("best_done_rate", 0.0)),
			"eval_summary": (snap.get("eval_summary", {}) as Dictionary).duplicate(true),
		})
	return out


func select_browser_cem_snapshot(policy_id: String, load_live: bool = true) -> Dictionary:
	var idx := _find_cem_snapshot_idx(policy_id)
	if idx < 0:
		return {"ok": false, "error": "Unknown browser CEM snapshot '%s'" % policy_id}
	var snap: Dictionary = _cem_snapshots[idx]
	_selected_cem_snapshot_id = str(snap.get("policy_id", ""))
	var snap_w := str(snap.get("world_id", ""))
	var snap_c := str(snap.get("chassis_id", ""))
	var cur_w := _world.world_id if _world != null else ""
	var cur_c := _robot_cfg.chassis_id if _robot_cfg != null else ""
	var w_mis := (not snap_w.is_empty()) and (not cur_w.is_empty()) and (snap_w != cur_w)
	var c_mis := (not snap_c.is_empty()) and (not cur_c.is_empty()) and (snap_c != cur_c)
	var load_res := {"ok": true, "policy_id": _selected_cem_snapshot_id}
	if load_live:
		load_res = import_rl_policy_json(str(snap.get("policy_json", "")))
		if not bool(load_res.get("ok", false)):
			return load_res
		if hud != null and not _headless_stepping:
			var mis_note := ""
			if c_mis or w_mis:
				mis_note = " [note: trained on %s / %s]" % [snap_c, snap_w]
			hud.show_toast("Switched live RL policy to snapshot %s (synthetic 20 Hz CEM).%s" % [_selected_cem_snapshot_id, mis_note], false)
	else:
		_hud_dirty = true
		if hud != null:
			hud.refresh_from_diagnostics(get_diagnostics())
		_push_js_bridge_state()
	return {
		"ok": true,
		"policy_id": _selected_cem_snapshot_id,
		"loaded_live": load_live,
		"world_mismatch": w_mis,
		"chassis_mismatch": c_mis,
		"snapshots": list_browser_cem_snapshots(),
	}


func _parse_disjoint_eval_seeds(seeds_raw: Variant, blocked_seeds: Array) -> Dictionary:
	var eval_seeds: Array[int] = []
	if seeds_raw is Array:
		for sv in (seeds_raw as Array):
			if _is_finite_num(sv):
				var si := clampi(int(roundf(float(sv))), 0, 999999)
				if si in blocked_seeds:
					return {"ok": false, "error": "Held-out eval seed %d overlaps browser CEM train seeds; use unseen seeds (100-104)" % si}
				if not (si in eval_seeds) and eval_seeds.size() < BATCH_SWEEP_MAX_SEEDS:
					eval_seeds.append(si)
	elif seeds_raw is String and not str(seeds_raw).strip_edges().is_empty():
		for tok in str(seeds_raw).split(",", false):
			var clean := tok.strip_edges()
			if clean.is_valid_int():
				var si := clampi(int(clean), 0, 999999)
				if si in blocked_seeds:
					return {"ok": false, "error": "Held-out eval seed %d overlaps browser CEM train seeds; use unseen seeds (100-104)" % si}
				if not (si in eval_seeds) and eval_seeds.size() < BATCH_SWEEP_MAX_SEEDS:
					eval_seeds.append(si)
	if eval_seeds.is_empty():
		eval_seeds = [100, 101, 102, 103, 104]
	return {"ok": true, "seeds": eval_seeds}


func duel_browser_cem_snapshots(
	policy_id_a: String,
	policy_id_b: String,
	seeds_raw: Variant = null,
	noise_profile_id: String = ""
) -> Dictionary:
	if _cem_trainer != null and _cem_trainer.is_active():
		return {"ok": false, "error": "Browser CEM training is still running — wait for completion or cancel first"}
	var idx_a := _find_cem_snapshot_idx(policy_id_a)
	var idx_b := _find_cem_snapshot_idx(policy_id_b)
	if idx_a < 0:
		return {"ok": false, "error": "Unknown snapshot A '%s'" % policy_id_a}
	if idx_b < 0:
		return {"ok": false, "error": "Unknown snapshot B '%s'" % policy_id_b}
	if idx_a == idx_b:
		return {"ok": false, "error": "Choose two distinct browser CEM policy snapshots to compare"}
	var clean_noise := noise_profile_id.strip_edges()
	if not clean_noise.is_empty() and not HardwareNoiseProfile.is_valid_profile(clean_noise):
		return {"ok": false, "error": "Unknown hardware noise profile '%s'" % clean_noise}
	var snap_a: Dictionary = _cem_snapshots[idx_a]
	var snap_b: Dictionary = _cem_snapshots[idx_b]
	var blocked: Array = []
	for sv in (snap_a.get("train_seeds", []) as Array):
		blocked.append(int(sv))
	for sv in (snap_b.get("train_seeds", []) as Array):
		if not (int(sv) in blocked):
			blocked.append(int(sv))
	var parsed := _parse_disjoint_eval_seeds(seeds_raw, blocked)
	if not bool(parsed.get("ok", false)):
		return parsed
	var eval_seeds: Array[int] = parsed["seeds"] as Array[int]
	var pid_a := str(snap_a.get("policy_id", ""))
	var pid_b := str(snap_b.get("policy_id", ""))
	var cur_w := _world.world_id if _world != null else ""
	var cur_c := _robot_cfg.chassis_id if _robot_cfg != null else ""
	var w_mis := (
		(not str(snap_a.get("world_id", "")).is_empty() and str(snap_a.get("world_id", "")) != cur_w)
		or (not str(snap_b.get("world_id", "")).is_empty() and str(snap_b.get("world_id", "")) != cur_w)
	)
	var c_mis := (
		(not str(snap_a.get("chassis_id", "")).is_empty() and str(snap_a.get("chassis_id", "")) != cur_c)
		or (not str(snap_b.get("chassis_id", "")).is_empty() and str(snap_b.get("chassis_id", "")) != cur_c)
	)
	_selected_cem_snapshot_id = pid_b
	var duel_res := start_batch_duel(
		"custom_rl_policy",
		"custom_rl_policy",
		eval_seeds,
		clean_noise,
		"Snapshot Duel: %s vs %s (Held-Out)" % [pid_a, pid_b],
		str(snap_a.get("policy_json", "")),
		str(snap_b.get("policy_json", "")),
		pid_a,
		pid_b
	)
	if bool(duel_res.get("ok", false)):
		duel_res["policy_id_a"] = pid_a
		duel_res["policy_id_b"] = pid_b
		duel_res["eval_seeds"] = eval_seeds.duplicate()
		duel_res["world_mismatch"] = w_mis
		duel_res["chassis_mismatch"] = c_mis
		duel_res["state"] = get_batch_duel_state()
		if hud != null and not _headless_stepping:
			hud.show_toast("Started paired-CRN snapshot duel: %s vs %s on unseen seeds %s (20 Hz synthetic)." % [pid_a, pid_b, str(eval_seeds)], false)
	return duel_res


func cancel_browser_cem_train() -> Dictionary:
	if _cem_trainer != null:
		_cem_trainer.cancel()
		_store_current_cem_snapshot()
	_hud_dirty = true
	if hud != null:
		hud.refresh_from_diagnostics(get_diagnostics())
	_push_js_bridge_state()
	return {"ok": true, "state": get_browser_cem_state()}


func step_browser_cem_budget(max_ticks: int = CEM_TRAIN_TICKS_PER_FRAME) -> Dictionary:
	if _cem_trainer == null or not _cem_trainer.is_active():
		return get_browser_cem_state()
	var step_res := _cem_trainer.step_budget(max_ticks)
	if bool(step_res.get("changed", false)):
		var st_d: Dictionary = step_res.get("state", {}) as Dictionary
		if bool(st_d.get("finished", false)):
			_store_current_cem_snapshot()
		_hud_dirty = true
		if hud != null:
			hud.refresh_from_diagnostics(get_diagnostics())
			if bool(st_d.get("finished", false)) and not _headless_stepping:
				hud.show_toast(
					"Browser CEM finished (%d gen): Best %.1f/390 — saved snapshot (%d total)." % [
						int(st_d.get("generations", 0)),
						float(st_d.get("best_score", 0.0)),
						_cem_snapshots.size(),
					],
					false
				)
		_push_js_bridge_state()
	return step_res.get("state", {}) as Dictionary


func get_browser_cem_state() -> Dictionary:
	if _cem_trainer == null:
		return {"active": false, "finished": false, "has_policy": false, "available_presets": BrowserCemTrainer.list_presets()}
	return _cem_trainer.get_state()


func export_browser_cem_policy_json() -> String:
	var idx := _find_cem_snapshot_idx(_selected_cem_snapshot_id)
	if idx >= 0:
		return str(_cem_snapshots[idx].get("policy_json", ""))
	if _cem_trainer == null or not _cem_trainer.has_policy():
		return ""
	return _cem_trainer.export_policy_json()


func load_browser_cem_policy() -> Dictionary:
	var idx := _find_cem_snapshot_idx(_selected_cem_snapshot_id)
	var json_txt := ""
	if idx >= 0:
		json_txt = str(_cem_snapshots[idx].get("policy_json", ""))
	elif _cem_trainer != null and _cem_trainer.has_policy():
		_store_current_cem_snapshot()
		json_txt = _cem_trainer.export_policy_json()
	if json_txt.is_empty():
		return {"ok": false, "error": "No trained browser CEM policy available yet"}
	var res := import_rl_policy_json(json_txt)
	if bool(res.get("ok", false)) and hud != null and not _headless_stepping:
		hud.show_toast("Loaded browser-trained CEM policy (%s) into live 3D Jolt & RL Inspector." % str(res.get("policy_id", "browser_cem")), false)
	return res


func duel_browser_cem_vs_classical(
	seeds_raw: Variant = null,
	noise_profile_id: String = ""
) -> Dictionary:
	if _cem_trainer != null and _cem_trainer.is_active():
		return {"ok": false, "error": "Browser CEM training is still running — wait for completion or cancel first"}
	var snap_idx := _find_cem_snapshot_idx(_selected_cem_snapshot_id)
	var train_seeds_arr: Array = []
	var policy_json := ""
	var pid := ""
	if snap_idx >= 0:
		var sn: Dictionary = _cem_snapshots[snap_idx]
		train_seeds_arr = sn.get("train_seeds", []) as Array
		policy_json = str(sn.get("policy_json", ""))
		pid = str(sn.get("policy_id", ""))
	else:
		if _cem_trainer == null or not _cem_trainer.has_policy():
			return {"ok": false, "error": "No trained browser CEM policy available yet — train a policy first"}
		var cem_st := _cem_trainer.get_state()
		var cem_hist: Array = cem_st.get("history", []) as Array
		if cem_hist.is_empty():
			return {"ok": false, "error": "No completed browser CEM generation yet — let at least 1 generation finish"}
		_store_current_cem_snapshot()
		train_seeds_arr = cem_st.get("train_seeds", []) as Array
		policy_json = _cem_trainer.export_policy_json()
		pid = str(cem_st.get("policy_id", ""))

	var clean_noise := noise_profile_id.strip_edges()
	if not clean_noise.is_empty() and not HardwareNoiseProfile.is_valid_profile(clean_noise):
		return {"ok": false, "error": "Unknown hardware noise profile '%s'" % clean_noise}
	var parsed := _parse_disjoint_eval_seeds(seeds_raw, train_seeds_arr)
	if not bool(parsed.get("ok", false)):
		return parsed
	var eval_seeds: Array[int] = parsed["seeds"] as Array[int]

	var load_res := import_rl_policy_json(policy_json)
	if not bool(load_res.get("ok", false)):
		return load_res
	var resolved_pid := str(load_res.get("policy_id", pid))
	var duel_res := start_batch_duel(
		"classical",
		"custom_rl_policy",
		eval_seeds,
		clean_noise,
		"Browser CEM vs Classical (Held-Out Eval)",
		"",
		policy_json,
		"",
		resolved_pid
	)
	if bool(duel_res.get("ok", false)):
		duel_res["policy_id"] = resolved_pid
		duel_res["eval_seeds"] = eval_seeds.duplicate()
		duel_res["state"] = get_batch_duel_state()
		if hud != null and not _headless_stepping:
			hud.show_toast("Started held-out paired-CRN A/B duel: Classical vs Browser CEM on unseen eval seeds %s." % str(eval_seeds), false)
	return duel_res


# ==============================================================================
# Web JS Bridge (window.__ARENA_SIM__)
# ==============================================================================

func _build_js_bridge_state() -> Dictionary:
	var d := get_diagnostics()
	return {
		"ready": bool(d.get("ready", false)),
		"worldId": str(d.get("world_id", "")),
		"experimentalPlaceholder": bool(d.get("experimental_placeholder", false)),
		"placeholderReason": str(d.get("placeholder_reason", "")),
		"dividerVariant": str(d.get("divider_variant", "cad_1x1")),
		"wallThicknessIn": float(d.get("wall_thickness_in", 1.0)),
		"obstaclePreset": str(d.get("obstacle_preset", "single_plush")),
		"seed": int(d.get("seed", 100)),
		"controllerMode": str(d.get("controller_mode", "classical")),
		"physicalExchange": bool(d.get("physical_exchange", true)),
		"movablePlush": bool(d.get("movable_plush", true)),
		"paused": bool(d.get("paused", false)),
		"simSpeed": float(d.get("sim_speed", 1.0)),
		"simTimeS": float(d.get("sim_time_s", 0.0)),
		"simTicks": int(d.get("sim_ticks", 0)),
		"phase": str(d.get("phase", "WAIT_START")),
		"stopReason": str(d.get("stop_reason", "")),
		"stallRecoveries": int(d.get("stall_recoveries", 0)),
		"recoveryPhase": str(d.get("recovery_phase", "")),
		"laps": int(d.get("laps", 0)),
		"scoreTotal": int((d.get("score_breakdown", {}) as Dictionary).get("total_pts", 0)),
		"scoreBreakdown": d.get("score_breakdown", {}),
		"ekfErrors": d.get("ekf_errors", {}),
		"poseIn": d.get("pose_in", [0.0, 0.0, 0.0]),
		"ekfPoseIn": d.get("ekf_pose_in", [0.0, 0.0, 0.0]),
		"gates": d.get("gates", {}),
		"robotConfig": d.get("robot_config", {}),
		"robotConfigSha256": str(d.get("robot_config_sha256", "")),
		"customPolicyLoaded": bool(d.get("custom_policy_loaded", false)),
		"customPolicyMeta": d.get("custom_policy_meta", {}),
		"cameraMode": str(d.get("camera_mode", "orbit")),
		"orbitViewpoint": str(d.get("orbit_viewpoint", "overview")),
		"lightingMood": str(d.get("lighting_mood", "studio_bright")),
		"visualTier": str(d.get("visual_tier", "tier1")),
		"tier1LoadedCount": int(d.get("tier1_loaded_count", 0)),
		"qualityPreset": str(d.get("quality_preset", "medium")),
		"explodedFactor": float(d.get("exploded_factor", 0.0)),
		"sizingBoxVisible": bool(d.get("sizing_box_visible", false)),
		"overlayFlags": d.get("overlay_flags", {}),
		"buildModeActive": bool(d.get("build_mode_active", false)),
		"buildItemCount": int(d.get("build_item_count", 0)),
		"buildUndoCount": int(d.get("build_undo_count", 0)),
		"buildRedoCount": int(d.get("build_redo_count", 0)),
		"clearanceWarnings": d.get("clearance_warnings", []),
		"activePreset": str(d.get("active_preset", "")),
		"activeDrawer": str(d.get("active_drawer", "")),
		"mobileTouchVisible": bool(d.get("mobile_touch_visible", false)),
		"provenanceNotice": str(d.get("provenance_notice", PROVENANCE_NOTICE)),
		"events": d.get("events", {}),
		"runHistory": d.get("run_history", []),
		"drivenTrailPoints": int(d.get("driven_trail_points", 0)),
		"ekfTrailPoints": int(d.get("ekf_trail_points", 0)),
		"plannedPathChevrons": int(d.get("planned_path_chevrons", 0)),
		"contactPinCount": int(d.get("contact_pin_count", 0)),
		"pipFpvEnabled": bool(d.get("pip_fpv_enabled", false)),
		"minimapEnabled": bool(d.get("minimap_enabled", false)),
		"replayActive": bool(d.get("replay_active", false)),
		"replayPlaying": bool(d.get("replay_playing", false)),
		"replayIndex": int(d.get("replay_index", 0)),
		"replaySpeed": float(d.get("replay_speed", 1.0)),
		"replaySummary": d.get("replay_summary", {}),
		"replayMarkers": d.get("replay_markers", []),
		"referenceGhostPinned": bool(d.get("reference_ghost_pinned", false)),
		"referenceGhostVisible": bool(d.get("reference_ghost_visible", false)),
		"referenceGhostComparison": d.get("reference_ghost_comparison", {}),
		"hardwareNoiseProfile": str(d.get("hardware_noise_profile", "nominal")),
		"hardwareNoiseRealized": d.get("hardware_noise_realized", {}),
		"robotState": d.get("robot_state", {}),
		"batchSweep": d.get("batch_sweep", {}),
		"batchDuel": d.get("batch_duel", {}),
		"browserCem": d.get("browser_cem", {}),
		"browserCemSnapshots": d.get("browser_cem_snapshots", []),
		"selectedCemSnapshotId": str(d.get("selected_cem_snapshot_id", "")),
		"policyInspection": d.get("policy_inspection", {}),
		"clearanceMargins": d.get("clearance_margins", {}),
		"softContactSlotReady": bool(d.get("soft_contact_slot_ready", false)),
		"softContactState": _soft_contact_state_to_js(d.get("soft_contact_state", {})),
	}


func _soft_contact_state_to_js(st: Dictionary) -> Dictionary:
	if st.is_empty():
		return {}
	return {
		"benchId": str(st.get("bench_id", "tire_acquisition_bench")),
		"benchTitle": str(st.get("bench_title", "")),
		"backend": str(st.get("backend", "analytical_fallback")),
		"preferredBackend": str(st.get("preferred_backend", "analytical_fallback")),
		"sidecarUrl": str(st.get("sidecar_url", SoftContactSolverAdapter.DEFAULT_SIDECAR_URL)),
		"workerStarted": bool(st.get("worker_started", false)),
		"mujocoVersion": str(st.get("mujoco_version", "4.1.0")),
		"statusMessage": str(st.get("status_message", "")),
		"simTimeS": float(st.get("sim_time_s", 0.0)),
		"stepCount": int(st.get("step_count", 0)),
		"contactForceN": float(st.get("contact_force_n", 0.0)),
		"peakForceN": float(st.get("peak_force_n", 0.0)),
		"compressionMm": float(st.get("compression_mm", 0.0)),
		"displacementMm": float(st.get("displacement_mm", 0.0)),
		"yawKickDeg": float(st.get("yaw_kick_deg", 0.0)),
		"slipRatio": float(st.get("slip_ratio", 0.0)),
		"tipDeg": float(st.get("tip_deg", 0.0)),
		"chassisSpeedMS": float(st.get("chassis_speed_m_s", 0.0)),
		"activeContacts": int(st.get("active_contacts", 0)),
		"activeHazards": st.get("active_hazards", []),
		"hazardTriggered": bool(st.get("hazard_triggered", false)),
		"qpos": st.get("qpos", []),
		"allFinite": bool(st.get("all_finite", true)),
		"currentCmd": st.get("current_cmd", {}),
		"robotParams": _to_json_safe(st.get("robot_params", {})),
		"xmlSha256": str(st.get("xml_sha256", "")),
		"nominalReference": _to_json_safe(st.get("nominal_reference", {})),
		"deltaVsNominal": _to_json_safe(st.get("delta_vs_nominal", {})),
	}


func invoke_bridge_method(method_name: String, args: Array = []) -> Variant:
	var result: Variant = null
	match method_name:
		"getDiagnostics", "getState":
			result = get_diagnostics()
		"applyPreset":
			result = apply_preset(_arg_str(args, 0, ""))
		"setWorld":
			var wid := _arg_str(args, 0, "")
			var seed_v := _arg_int(args, 1, -1)
			result = set_world(wid, seed_v)
		"setDividerVariant":
			result = set_divider_variant(_arg_str(args, 0, "cad_1x1"))
		"setWallThickness":
			result = set_wall_thickness(_arg_float(args, 0, 1.0))
		"setObstaclePreset":
			result = set_obstacle_preset(_arg_str(args, 0, "single_plush"))
		"setController":
			result = set_controller(_arg_str(args, 0, "classical"))
		"setExchangeMode":
			result = set_exchange_mode(_arg_bool(args, 0, true))
		"setMovablePlush":
			result = set_movable_plush(_arg_bool(args, 0, true))
		"applyRobotPatch":
			var p_dict: Variant = _parse_dict_arg(args[0] if args.size() > 0 else {})
			if p_dict == null:
				result = {"ok": false, "error": "Robot patch must be a JSON object or Dictionary"}
			else:
				result = apply_robot_patch(p_dict as Dictionary)
		"setCameraMode":
			result = set_camera_mode(_arg_str(args, 0, "orbit"))
		"setExplodedFactor":
			result = set_exploded_factor(_arg_float(args, 0, 0.0))
		"setSizingBoxVisible":
			result = set_sizing_box_visible(_arg_bool(args, 0, false))
		"setVisualTier":
			result = set_visual_tier(_arg_str(args, 0, "tier1"))
		"setQualityPreset":
			result = set_quality_preset(_arg_str(args, 0, "medium"))
		"setOverlayFlags":
			var f_dict: Variant = _parse_dict_arg(args[0] if args.size() > 0 else {})
			if f_dict == null:
				result = {"ok": false, "error": "Overlay flags must be a JSON object or Dictionary"}
			else:
				result = set_overlay_flags(f_dict as Dictionary)
		"setBuildMode":
			result = set_build_mode(_arg_bool(args, 0, false))
		"placeBuildItem":
			result = place_build_item(
				_arg_str(args, 0, "plush_guide"),
				_arg_float(args, 1, 62.0),
				_arg_float(args, 2, 16.5),
				_arg_float(args, 3, 0.0)
			)
		"selectBuildKind":
			result = set_build_kind(_arg_str(args, 0, "plush_guide"))
		"rotateSelectedBuildItem":
			result = rotate_selected_build_item(_arg_float(args, 0, 15.0))
		"resizeSelectedBuildItem":
			result = resize_selected_build_item(_arg_float(args, 0, 8.55), _arg_float(args, 1, 8.2))
		"resizeAllObstacles":
			result = resize_all_obstacles(_arg_float(args, 0, 5.0), _arg_float(args, 1, 4.2))
		"deleteSelectedBuildItem":
			result = delete_selected_build_item()
		"setPaused":
			result = set_paused(_arg_bool(args, 0, false))
		"setSimSpeed":
			result = set_sim_speed(_arg_float(args, 0, 1.0))
		"resetMatch":
			result = reset_match()
		"clearRunHistory":
			result = clear_run_history()
		"setActiveDrawer":
			result = set_active_drawer(_arg_str(args, 0, ""))
		"setTouchControlsForced":
			var f_arg: Variant = args[0] if args.size() > 0 else null
			result = set_touch_controls_forced(f_arg)
		"importRlPolicyJson":
			result = import_rl_policy_json(_arg_str(args, 0, ""))
		"exportRobotConfigJson":
			result = export_robot_config_json()
		"exportSaveJson":
			result = export_save_json()
		"importSaveJson":
			result = import_save_json(_arg_str(args, 0, ""))
		"exportRunTelemetryJson":
			result = export_run_telemetry_json()
		"exportRunLedgerCsv":
			result = export_run_ledger_csv()
		"exportRunLedgerMarkdown":
			result = export_run_ledger_markdown()
		"stepTicks":
			result = step_headless_ticks(_arg_int(args, 0, 1))
		"stepPausedTicks":
			result = step_paused_ticks(_arg_int(args, 0, 12))
		"openSoftContactBench":
			result = open_soft_contact_bench(_arg_str(args, 0, ""))
		"stepSoftContactBench":
			var cmd_dict: Variant = _parse_dict_arg(args[0] if args.size() > 0 else {})
			if cmd_dict == null:
				result = {"ok": false, "error": "Command must be a JSON object or Dictionary"}
			else:
				result = step_soft_contact_bench(cmd_dict as Dictionary, _arg_int(args, 1, 25), _arg_bool(args, 2, false))
		"resetSoftContactBench":
			result = reset_soft_contact_bench()
		"setSoftContactBackend":
			result = set_soft_contact_backend(_arg_str(args, 0, "analytical_fallback"))
		"setSoftContactSidecarUrl":
			result = set_soft_contact_sidecar_url(_arg_str(args, 0, ""))
		"applyUrlParams":
			var u_dict: Variant = _parse_dict_arg(args[0] if args.size() > 0 else {})
			if u_dict == null:
				result = {"ok": false, "error": "URL params must be a JSON object or Dictionary"}
			else:
				result = apply_url_params(u_dict as Dictionary)
		"applyDemoScenario":
			result = apply_demo_scenario(_arg_str(args, 0, ""))
		"getShareQuery":
			result = build_share_query()
		"exportSoftContactJson":
			result = export_soft_contact_json()
		"resetCamera":
			result = reset_camera()
		"resetBuildLayout":
			result = reset_build_layout()
		"undoBuildEdit":
			result = undo_build_edit()
		"redoBuildEdit":
			result = redo_build_edit()
		"nudgeSelectedBuildItem":
			result = nudge_selected_build_item(_arg_float(args, 0, 0.0), _arg_float(args, 1, 0.0))
		"duplicateSelectedBuildItem":
			result = duplicate_selected_build_item(_arg_float(args, 0, 2.0), _arg_float(args, 1, 0.0))
		"cycleBuildSelection":
			result = cycle_build_selection(_arg_int(args, 0, 1))
		"setPipFpvEnabled":
			result = set_pip_fpv_enabled(_arg_bool(args, 0, false))
		"setMinimapEnabled":
			result = set_minimap_enabled(_arg_bool(args, 0, false))
		"setReplayActive":
			result = set_replay_active(_arg_bool(args, 0, false))
		"scrubReplayIndex":
			result = scrub_replay_index(_arg_int(args, 0, 0))
		"jumpReplayContact":
			result = jump_replay_contact(_arg_int(args, 0, 1))
		"setReplayPlaying":
			result = set_replay_playing(_arg_bool(args, 0, false))
		"setReplaySpeed":
			result = set_replay_speed(_arg_float(args, 0, 1.0))
		"exportReplayJson":
			result = export_replay_json()
		"importReplayJson":
			result = import_replay_json(_arg_str(args, 0, ""))
		"pinReferenceGhost":
			result = pin_reference_ghost(_arg_str(args, 0, ""))
		"clearReferenceGhost":
			result = clear_reference_ghost()
		"setReferenceGhostVisible":
			result = set_reference_ghost_visible(_arg_bool(args, 0, false))
		"getReferenceGhostComparison":
			result = get_reference_ghost_comparison()
		"setHardwareNoiseProfile":
			result = set_hardware_noise_profile(_arg_str(args, 0, "nominal"))
		"importCaliperBenchJson":
			result = import_caliper_bench_json(_arg_str(args, 0, ""))
		"exportCaliperBenchJson":
			result = export_caliper_bench_json()
		"exportPico2ConfigPy":
			result = export_pico2_config_py()
		"exportFirmwareParamsJson":
			result = export_firmware_params_json()
		"exportDeckDrillSvg":
			result = export_deck_drill_svg()
		"exportPico2WiringSvg":
			result = export_pico2_wiring_svg()
		"exportDeckStlBase64":
			result = export_deck_stl_base64()
		"exportCasterRiserStlBase64":
			result = export_caster_riser_stl_base64()
		"exportScoopBracketStlBase64":
			result = export_scoop_bracket_stl_base64()
		"exportDeckDxf":
			result = export_deck_dxf()
		"exportDeckFitReportJson":
			result = export_deck_fit_report_json()
		"getDeckBlueprintSummary":
			result = get_deck_blueprint_summary()
		"setDeckBlueprintOptions":
			var bpo: Variant = _parse_dict_arg(args[0] if args.size() > 0 else {})
			if bpo == null:
				result = {"ok": false, "error": "Blueprint options must be a JSON object or Dictionary"}
			else:
				result = set_deck_blueprint_options(bpo as Dictionary)
		"measureDeckBlueprintHoles":
			result = measure_deck_blueprint_holes(_arg_int(args, 0, -1), _arg_int(args, 1, -1))
		"clearDeckBlueprintMeasurement":
			result = clear_deck_blueprint_measurement()
		"exportFabricationZipBase64":
			result = export_fabrication_zip_base64()
		"exportMissionLogJsonl":
			result = export_mission_log_jsonl()
		"importMissionLogJsonl":
			result = import_mission_log_jsonl(_arg_str(args, 0, ""))
		"jumpReplayEvent":
			result = jump_replay_event(_arg_int(args, 0, 1))
		"startBatchSweep":
			result = start_batch_sweep(
				args[0] if args.size() > 0 else null,
				_arg_str(args, 1, ""),
				_arg_str(args, 2, "")
			)
		"cancelBatchSweep":
			result = cancel_batch_sweep()
		"stepBatchSweepBudget":
			result = step_batch_sweep_budget(_arg_int(args, 0, BATCH_SWEEP_TICKS_PER_FRAME))
		"getBatchSweepState":
			result = get_batch_sweep_state()
		"exportBatchSweepCsv":
			result = export_batch_sweep_csv()
		"exportBatchSweepMarkdown":
			result = export_batch_sweep_markdown()
		"startBatchDuel":
			result = start_batch_duel(
				_arg_str(args, 0, ""),
				_arg_str(args, 1, "rl_compact_8_5_policy"),
				args[2] if args.size() > 2 else null,
				_arg_str(args, 3, ""),
				_arg_str(args, 4, "")
			)
		"getBatchDuelState":
			result = get_batch_duel_state()
		"exportBatchDuelMarkdown":
			result = export_batch_duel_markdown()
		"setOrbitViewpoint":
			result = set_orbit_viewpoint(_arg_str(args, 0, "overview"))
		"setLightingMood":
			result = set_lighting_mood(_arg_str(args, 0, "studio_bright"))
		"startBrowserCemTrain":
			result = start_browser_cem_train(
				_arg_int(args, 0, 4),
				_arg_int(args, 1, 8),
				args[2] if args.size() > 2 else null,
				_arg_int(args, 3, 42)
			)
		"startBrowserCemPreset":
			result = start_browser_cem_preset(
				_arg_str(args, 0, "quick_demo"),
				_arg_int(args, 1, 42)
			)
		"listBrowserCemSnapshots":
			result = list_browser_cem_snapshots()
		"selectBrowserCemSnapshot":
			result = select_browser_cem_snapshot(
				_arg_str(args, 0, ""),
				_arg_bool(args, 1, true)
			)
		"duelBrowserCemSnapshots":
			result = duel_browser_cem_snapshots(
				_arg_str(args, 0, ""),
				_arg_str(args, 1, ""),
				args[2] if args.size() > 2 else null,
				_arg_str(args, 3, "")
			)
		"cancelBrowserCemTrain":
			result = cancel_browser_cem_train()
		"stepBrowserCemBudget":
			result = step_browser_cem_budget(_arg_int(args, 0, CEM_TRAIN_TICKS_PER_FRAME))
		"getBrowserCemState":
			result = get_browser_cem_state()
		"loadBrowserCemPolicy":
			result = load_browser_cem_policy()
		"duelBrowserCemVsClassical":
			result = duel_browser_cem_vs_classical(
				args[0] if args.size() > 0 else null,
				_arg_str(args, 1, "")
			)
		"exportBrowserCemPolicyJson":
			result = export_browser_cem_policy_json()
		_:
			result = {"ok": false, "error": "Unknown bridge method: %s" % method_name}

	_push_js_bridge_state()
	return result


func _register_web_js_bridge() -> void:
	if _js_bridge_registered or not OS.has_feature("web"):
		return
	JavaScriptBridge.eval(WEB_BRIDGE_BOOTSTRAP_JS, true)
	var dispatch_cb := JavaScriptBridge.create_callback(_on_js_bridge_dispatch)
	# Store callback reference on self so Godot GC never collects it.
	_js_callbacks.append(dispatch_cb)

	var win := JavaScriptBridge.get_interface("window")
	if win != null and win.__ARENA_SIM__ != null:
		win.__ARENA_SIM__._dispatch = dispatch_cb
		_js_bridge_registered = true


func _on_js_bridge_dispatch(js_args: Array) -> void:
	var method_name := str(js_args[0]) if js_args.size() > 0 else ""
	var raw_args_json := str(js_args[1]) if js_args.size() > 1 else "[]"
	var parsed_args: Array = []
	var parsed: Variant = JSON.parse_string(raw_args_json)
	if parsed is Array:
		parsed_args = parsed

	var result: Variant = invoke_bridge_method(method_name, parsed_args)
	var result_json := JSON.stringify(_to_json_safe(result))

	var win := JavaScriptBridge.get_interface("window")
	var js_json := JavaScriptBridge.get_interface("JSON")
	if win != null and win.__ARENA_SIM__ != null and js_json != null:
		win.__ARENA_SIM__._lastResult = js_json.parse(result_json)


func _push_js_bridge_state() -> void:
	if not OS.has_feature("web"):
		return
	if not _js_bridge_registered:
		_register_web_js_bridge()
	var win := JavaScriptBridge.get_interface("window")
	var js_json := JavaScriptBridge.get_interface("JSON")
	if win == null or win.__ARENA_SIM__ == null or js_json == null:
		return
	var state_json := JSON.stringify(_to_json_safe(_build_js_bridge_state()))
	win.__ARENA_SIM__._applyState(js_json.parse(state_json))
	_sync_web_url_query()


func _sync_web_url_query() -> void:
	if not _url_sync_enabled or not OS.has_feature("web") or not is_ready:
		return
	var q := build_share_query()
	if q == _last_synced_url_query:
		return
	_last_synced_url_query = q
	JavaScriptBridge.eval(
		"try{if(window.history&&window.history.replaceState){window.history.replaceState(null,'',window.location.pathname+%s+window.location.hash);}}catch(_){}" % JSON.stringify(q),
		true
	)


static func _parse_dict_arg(raw: Variant) -> Variant:
	if raw is Dictionary:
		return (raw as Dictionary).duplicate(true)
	if raw is String:
		var parsed: Variant = JSON.parse_string(str(raw))
		if parsed is Dictionary:
			return parsed as Dictionary
	return null


static func _arg_str(args: Array, idx: int, fallback: String) -> String:
	if idx < args.size() and args[idx] != null:
		return str(args[idx])
	return fallback


static func _arg_int(args: Array, idx: int, fallback: int) -> int:
	if idx < args.size() and args[idx] != null:
		var v: Variant = args[idx]
		if typeof(v) == TYPE_INT:
			return int(v)
		if typeof(v) == TYPE_FLOAT and is_finite(float(v)):
			return int(roundf(float(v)))
		if typeof(v) == TYPE_STRING and str(v).is_valid_float():
			return int(roundf(float(str(v))))
	return fallback


static func _arg_float(args: Array, idx: int, fallback: float) -> float:
	if idx < args.size() and args[idx] != null:
		var v: Variant = args[idx]
		if (typeof(v) == TYPE_INT or typeof(v) == TYPE_FLOAT) and is_finite(float(v)):
			return float(v)
		if typeof(v) == TYPE_STRING and str(v).is_valid_float():
			var f := float(str(v))
			if is_finite(f):
				return f
	return fallback


static func _arg_bool(args: Array, idx: int, fallback: bool) -> bool:
	if idx < args.size() and args[idx] != null:
		return bool(args[idx])
	return fallback


static func _is_finite_num(v: Variant) -> bool:
	return (typeof(v) == TYPE_INT or typeof(v) == TYPE_FLOAT) and is_finite(float(v))


static func _to_json_safe(v: Variant) -> Variant:
	if v is Vector3:
		var vec := v as Vector3
		return [vec.x, vec.y, vec.z]
	if v is Vector2:
		var vec2 := v as Vector2
		return [vec2.x, vec2.y]
	if v is PackedVector2Array:
		var out_pv2: Array = []
		for p in (v as PackedVector2Array):
			out_pv2.append([p.x, p.y])
		return out_pv2
	if v is Color:
		return (v as Color).to_html(true)
	if v is Dictionary:
		var out_d: Dictionary = {}
		for k in (v as Dictionary).keys():
			out_d[str(k)] = _to_json_safe((v as Dictionary)[k])
		return out_d
	if v is Array:
		var out_a: Array = []
		for item in (v as Array):
			out_a.append(_to_json_safe(item))
		return out_a
	return v
