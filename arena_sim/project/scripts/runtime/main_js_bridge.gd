class_name MainJsBridge
extends RefCounted

## Web JS bridge (window.__ARENA_SIM__) bootstrap, state serializer,
## method dispatcher, and URL query synchronization for Main.

const MAX_BRIDGE_ARGS_JSON_CHARS := SimImportGuards.MAX_IMPORT_BYTES * 2 + 262144

const WEB_BRIDGE_BOOTSTRAP_JS := """
(function() {
  var MAX_IMPORT_BYTES = 10 * 1024 * 1024;
  var MAX_BRIDGE_JSON_CHARS = 20 * 1024 * 1024 + 262144;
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
    virtualPreflight: {},
    virtualE03Analysis: {},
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
      var arr = Array.isArray(args) ? args : [];
      if (name === "importAutoDetectFile" && typeof arr[0] === "string" && arr[0].length > MAX_IMPORT_BYTES) {
        var rawName = typeof arr[1] === "string" ? arr[1] : "";
        var slashIdx = Math.max(rawName.lastIndexOf("/"), rawName.lastIndexOf(String.fromCharCode(92)));
        var safeName = (slashIdx >= 0 ? rawName.slice(slashIdx + 1) : rawName).slice(0, 512);
        var rawOpts = (arr[2] && typeof arr[2] === "object" && !Array.isArray(arr[2])) ? arr[2] : {};
        var fwdOpts = Object.assign({}, rawOpts, {
          oversizedBytes: arr[0].length,
          oversized_bytes: arr[0].length
        });
        if (this._dispatch) {
          this._dispatch(name, JSON.stringify(["", safeName, fwdOpts]));
        }
        return this._lastResult;
      }
      for (var i = 0; i < arr.length; i++) {
        if (typeof arr[i] === "string" && arr[i].length > MAX_IMPORT_BYTES) {
          var errRes = { ok: false, error: "Import file exceeds 10 MiB safety limit" };
          this._lastResult = errRes;
          return errRes;
        }
      }
      var serialized = JSON.stringify(arr);
      if (serialized.length > MAX_BRIDGE_JSON_CHARS) {
        var jsonErrRes = { ok: false, error: "Import payload exceeds 10 MiB safety limit" };
        this._lastResult = jsonErrRes;
        return jsonErrRes;
      }
      if (this._dispatch) {
        this._dispatch(name, serialized);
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
    startBrowserCemTrain: function(generations, popSize, trainSeeds, masterSeed, presetId) {
      return this._call("startBrowserCemTrain", [
        generations === undefined ? 4 : Number(generations),
        popSize === undefined ? 8 : Number(popSize),
        trainSeeds === undefined ? null : trainSeeds,
        masterSeed === undefined ? 42 : Number(masterSeed),
        presetId === undefined ? "" : String(presetId)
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
    exportBrowserCemPolicyJson: function() { return this._call("exportBrowserCemPolicyJson", []); },
    verifyBatchSeedsInJolt: function(seeds, optsObj) {
      return this._call("verifyBatchSeedsInJolt", [
        seeds === undefined ? null : seeds,
        optsObj || {}
      ]);
    },
    stepJoltVerifyBudget: function(maxTicks) { return this._call("stepJoltVerifyBudget", [maxTicks === undefined ? 1 : Number(maxTicks)]); },
    setAudioEnabled: function(enabled) { return this._call("setAudioEnabled", [Boolean(enabled)]); },
    setSensedRlEnabled: function(enabled) { return this._call("setSensedRlEnabled", [Boolean(enabled)]); },
    setAdaptiveFpsGovernor: function(enabled) { return this._call("setAdaptiveFpsGovernor", [Boolean(enabled)]); },
    setPitFixtureEnabled: function(enabled) { return this._call("setPitFixtureEnabled", [Boolean(enabled)]); },
    setTireMassG: function(massG) { return this._call("setTireMassG", [Number(massG)]); },
    setTireGroundMu: function(mu) { return this._call("setTireGroundMu", [Number(mu)]); },
    setG02ToleranceIn: function(tolIn) { return this._call("setG02ToleranceIn", [Number(tolIn)]); },
    setQuadrantReadingMode: function(mode) { return this._call("setQuadrantReadingMode", [String(mode || "offsets")]); },
    setApriltagMountVariant: function(variant) { return this._call("setApriltagMountVariant", [String(variant || "pit_post")]); },
    setStartTriggerMode: function(mode) { return this._call("setStartTriggerMode", [String(mode || "flag_raise")]); },
    setPico2FirmwareLoopEnabled: function(enabled) { return this._call("setPico2FirmwareLoopEnabled", [Boolean(enabled)]); },
    setSensorRealismOptions: function(optsObj) { return this._call("setSensorRealismOptions", [optsObj || {}]); },
    forkReplayLive: function() { return this._call("forkReplayLive", []); },
    exportPico2FlashBundleZipBase64: function(includeRlPolicy) { return this._call("exportPico2FlashBundleZipBase64", [Boolean(includeRlPolicy)]); },
    runVirtualBenchPreflight: function(optsObj) { return this._call("runVirtualBenchPreflight", [optsObj || {}]); },
    runVirtualE02E03Bench: function(optsObj) { return this._call("runVirtualE02E03Bench", [optsObj || {}]); },
    exportVirtualE02Jsonl: function() { return this._call("exportVirtualE02Jsonl", []); },
    exportVirtualE03Jsonl: function() { return this._call("exportVirtualE03Jsonl", []); },
    fitAndApplyVirtualE02MotorCal: function(jsonlText) { return this._call("fitAndApplyVirtualE02MotorCal", [jsonlText === undefined ? "" : String(jsonlText)]); },
    importE02TelemetryJsonl: function(jsonlText) { return this._call("importE02TelemetryJsonl", [jsonlText === undefined ? "" : String(jsonlText)]); },
    importE03DriveJsonl: function(jsonlText, optsObj) { return this._call("importE03DriveJsonl", [jsonlText === undefined ? "" : String(jsonlText), optsObj || {}]); },
    importAutoDetectFile: function(text, filename, optsObj) { return this._call("importAutoDetectFile", [text === undefined ? "" : String(text), filename === undefined ? "" : String(filename), optsObj || {}]); },
    getQualCardSummary: function() { return this._call("getQualCardSummary", []); },
    saveWorkspaceToVault: function() { return this._call("saveWorkspaceToVault", []); },
    restoreWorkspaceFromVault: function() { return this._call("restoreWorkspaceFromVault", []); },
    clearWorkspaceVault: function() { return this._call("clearWorkspaceVault", []); },
    getVaultState: function() { return this._call("getVaultState", []); }
  };
})();
"""


const IMPORT_BRIDGE_METHODS: Array[String] = [
	"importAutoDetectFile",
	"importE03DriveJsonl",
	"importE02TelemetryJsonl",
	"fitAndApplyVirtualE02MotorCal",
	"importCaliperBenchJson",
	"importSaveJson",
	"importReplayJson",
	"importMissionLogJsonl",
	"importRlPolicyJson",
]


func build_js_bridge_state(main: Node, provenance_notice: String, diag_opt: Variant = null) -> Dictionary:
	var d: Dictionary = (diag_opt as Dictionary) if (diag_opt is Dictionary and not (diag_opt as Dictionary).is_empty()) else main.get_diagnostics()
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
		"provenanceNotice": str(d.get("provenance_notice", provenance_notice)),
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
		"virtualPreflight": d.get("virtual_preflight", {}),
		"virtualE03Analysis": d.get("virtual_e03_analysis", {}),
		"clearanceMargins": d.get("clearance_margins", {}),
		"softContactSlotReady": bool(d.get("soft_contact_slot_ready", false)),
		"softContactState": soft_contact_state_to_js(d.get("soft_contact_state", {})),
		"softContactBenches": d.get("soft_contact_benches", []),
		"pitFixtureEnabled": bool(d.get("pit_fixture_enabled", true)),
		"tireMassG": float(d.get("tire_mass_g", 78.0)),
		"tireGroundMu": float(d.get("tire_ground_mu", 0.65)),
		"g02ToleranceIn": float(d.get("g02_tolerance_in", 0.0)),
		"quadrantReadingMode": str(d.get("quadrant_reading_mode", "offsets")),
		"apriltagMountVariant": str(d.get("apriltag_mount_variant", "pit_post")),
		"startTriggerMode": str(d.get("start_trigger_mode", "flag_raise")),
		"sensedRlEnabled": bool(d.get("sensed_rl_enabled", false)),
		"pico2FirmwareLoopEnabled": bool(d.get("pico2_firmware_loop_enabled", false)),
		"reflectanceScuffDropout": bool(d.get("reflectance_scuff_dropout", false)),
		"realisticI2cTof": bool(d.get("realistic_i2c_tof", false)),
		"zeroOracleAudit": d.get("zero_oracle_audit", {}),
		"qualCardSummary": d.get("qual_card_summary", {}),
		"audioEnabled": bool(d.get("audio_enabled", false)),
		"adaptiveFpsGovernor": bool(d.get("adaptive_fps_governor", false)),
		"adaptiveGovernorTier": int(d.get("adaptive_governor_tier", 0)),
		"vaultAutoRestored": bool(d.get("vault_auto_restored", false)),
		"vaultHasSaved": bool(d.get("vault_has_saved", false)),
		"vaultStatus": str(d.get("vault_status", "idle")),
		"joltVerifyActive": bool((d.get("batch_sweep", {}) as Dictionary).get("jolt_verify_active", false)),
		"joltVerifyResults": (d.get("batch_sweep", {}) as Dictionary).get("jolt_verify_results", {}),
	}


func soft_contact_state_to_js(st: Dictionary) -> Dictionary:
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
		"robotParams": to_json_safe(st.get("robot_params", {})),
		"xmlSha256": str(st.get("xml_sha256", "")),
		"nominalReference": to_json_safe(st.get("nominal_reference", {})),
		"deltaVsNominal": to_json_safe(st.get("delta_vs_nominal", {})),
	}


func invoke_bridge_method(
	main: Node,
	method_name: String,
	args: Array,
	batch_ticks_per_frame: int,
	cem_ticks_per_frame: int
) -> Variant:
	var result: Variant = null
	match method_name:
		"getDiagnostics", "getState":
			result = main.get_diagnostics()
		"applyPreset":
			result = main.apply_preset(arg_str(args, 0, ""))
		"setWorld":
			var wid := arg_str(args, 0, "")
			var seed_v := arg_int(args, 1, -1)
			result = main.set_world(wid, seed_v)
		"setDividerVariant":
			result = main.set_divider_variant(arg_str(args, 0, "cad_1x1"))
		"setWallThickness":
			result = main.set_wall_thickness(arg_float(args, 0, 1.0))
		"setObstaclePreset":
			result = main.set_obstacle_preset(arg_str(args, 0, "single_plush"))
		"setController":
			result = main.set_controller(arg_str(args, 0, "classical"))
		"setExchangeMode":
			result = main.set_exchange_mode(arg_bool(args, 0, true))
		"setMovablePlush":
			result = main.set_movable_plush(arg_bool(args, 0, true))
		"applyRobotPatch":
			var p_dict: Variant = parse_dict_arg(args[0] if args.size() > 0 else {})
			if p_dict == null:
				result = {"ok": false, "error": "Robot patch must be a JSON object or Dictionary"}
			else:
				result = main.apply_robot_patch(p_dict as Dictionary)
		"setCameraMode":
			result = main.set_camera_mode(arg_str(args, 0, "orbit"))
		"setExplodedFactor":
			result = main.set_exploded_factor(arg_float(args, 0, 0.0))
		"setSizingBoxVisible":
			result = main.set_sizing_box_visible(arg_bool(args, 0, false))
		"setVisualTier":
			result = main.set_visual_tier(arg_str(args, 0, "tier1"))
		"setQualityPreset":
			result = main.set_quality_preset(arg_str(args, 0, "medium"))
		"setOverlayFlags":
			var f_dict: Variant = parse_dict_arg(args[0] if args.size() > 0 else {})
			if f_dict == null:
				result = {"ok": false, "error": "Overlay flags must be a JSON object or Dictionary"}
			else:
				result = main.set_overlay_flags(f_dict as Dictionary)
		"setBuildMode":
			result = main.set_build_mode(arg_bool(args, 0, false))
		"placeBuildItem":
			result = main.place_build_item(
				arg_str(args, 0, "plush_guide"),
				arg_float(args, 1, 62.0),
				arg_float(args, 2, 16.5),
				arg_float(args, 3, 0.0)
			)
		"selectBuildKind":
			result = main.set_build_kind(arg_str(args, 0, "plush_guide"))
		"rotateSelectedBuildItem":
			result = main.rotate_selected_build_item(arg_float(args, 0, 15.0))
		"resizeSelectedBuildItem":
			result = main.resize_selected_build_item(arg_float(args, 0, 8.55), arg_float(args, 1, 8.2))
		"resizeAllObstacles":
			result = main.resize_all_obstacles(arg_float(args, 0, 5.0), arg_float(args, 1, 4.2))
		"deleteSelectedBuildItem":
			result = main.delete_selected_build_item()
		"setPaused":
			result = main.set_paused(arg_bool(args, 0, false))
		"setSimSpeed":
			result = main.set_sim_speed(arg_float(args, 0, 1.0))
		"resetMatch":
			result = main.reset_match()
		"clearRunHistory":
			result = main.clear_run_history()
		"setActiveDrawer":
			result = main.set_active_drawer(arg_str(args, 0, ""))
		"setTouchControlsForced":
			var f_arg: Variant = args[0] if args.size() > 0 else null
			result = main.set_touch_controls_forced(f_arg)
		"importRlPolicyJson":
			result = main.import_rl_policy_json(arg_str(args, 0, ""))
		"exportRobotConfigJson":
			result = main.export_robot_config_json()
		"exportSaveJson":
			result = main.export_save_json()
		"importSaveJson":
			result = main.import_save_json(arg_str(args, 0, ""))
		"exportRunTelemetryJson":
			result = main.export_run_telemetry_json()
		"exportRunLedgerCsv":
			result = main.export_run_ledger_csv()
		"exportRunLedgerMarkdown":
			result = main.export_run_ledger_markdown()
		"stepTicks":
			result = main.step_headless_ticks(arg_int(args, 0, 1))
		"stepPausedTicks":
			result = main.step_paused_ticks(arg_int(args, 0, 12))
		"openSoftContactBench":
			result = main.open_soft_contact_bench(arg_str(args, 0, ""))
		"stepSoftContactBench":
			var cmd_dict: Variant = parse_dict_arg(args[0] if args.size() > 0 else {})
			if cmd_dict == null:
				result = {"ok": false, "error": "Command must be a JSON object or Dictionary"}
			else:
				result = main.step_soft_contact_bench(cmd_dict as Dictionary, arg_int(args, 1, 25), arg_bool(args, 2, false))
		"resetSoftContactBench":
			result = main.reset_soft_contact_bench()
		"setSoftContactBackend":
			result = main.set_soft_contact_backend(arg_str(args, 0, "analytical_fallback"))
		"setSoftContactSidecarUrl":
			result = main.set_soft_contact_sidecar_url(arg_str(args, 0, ""))
		"applyUrlParams":
			var u_dict: Variant = parse_dict_arg(args[0] if args.size() > 0 else {})
			if u_dict == null:
				result = {"ok": false, "error": "URL params must be a JSON object or Dictionary"}
			else:
				result = main.apply_url_params(u_dict as Dictionary)
		"applyDemoScenario":
			result = main.apply_demo_scenario(arg_str(args, 0, ""))
		"getShareQuery":
			result = main.build_share_query()
		"exportSoftContactJson":
			result = main.export_soft_contact_json()
		"resetCamera":
			result = main.reset_camera()
		"resetBuildLayout":
			result = main.reset_build_layout()
		"undoBuildEdit":
			result = main.undo_build_edit()
		"redoBuildEdit":
			result = main.redo_build_edit()
		"nudgeSelectedBuildItem":
			result = main.nudge_selected_build_item(arg_float(args, 0, 0.0), arg_float(args, 1, 0.0))
		"duplicateSelectedBuildItem":
			result = main.duplicate_selected_build_item(arg_float(args, 0, 2.0), arg_float(args, 1, 0.0))
		"cycleBuildSelection":
			result = main.cycle_build_selection(arg_int(args, 0, 1))
		"setPipFpvEnabled":
			result = main.set_pip_fpv_enabled(arg_bool(args, 0, false))
		"setMinimapEnabled":
			result = main.set_minimap_enabled(arg_bool(args, 0, false))
		"setReplayActive":
			result = main.set_replay_active(arg_bool(args, 0, false))
		"scrubReplayIndex":
			result = main.scrub_replay_index(arg_int(args, 0, 0))
		"jumpReplayContact":
			result = main.jump_replay_contact(arg_int(args, 0, 1))
		"setReplayPlaying":
			result = main.set_replay_playing(arg_bool(args, 0, false))
		"setReplaySpeed":
			result = main.set_replay_speed(arg_float(args, 0, 1.0))
		"exportReplayJson":
			result = main.export_replay_json()
		"importReplayJson":
			result = main.import_replay_json(arg_str(args, 0, ""))
		"pinReferenceGhost":
			result = main.pin_reference_ghost(arg_str(args, 0, ""))
		"clearReferenceGhost":
			result = main.clear_reference_ghost()
		"setReferenceGhostVisible":
			result = main.set_reference_ghost_visible(arg_bool(args, 0, false))
		"getReferenceGhostComparison":
			result = main.get_reference_ghost_comparison()
		"setHardwareNoiseProfile":
			result = main.set_hardware_noise_profile(arg_str(args, 0, "nominal"))
		"importCaliperBenchJson":
			result = main.import_caliper_bench_json(arg_str(args, 0, ""))
		"exportCaliperBenchJson":
			result = main.export_caliper_bench_json()
		"exportPico2ConfigPy":
			result = main.export_pico2_config_py()
		"exportFirmwareParamsJson":
			result = main.export_firmware_params_json()
		"exportDeckDrillSvg":
			result = main.export_deck_drill_svg()
		"exportPico2WiringSvg":
			result = main.export_pico2_wiring_svg()
		"exportDeckStlBase64":
			result = main.export_deck_stl_base64()
		"exportCasterRiserStlBase64":
			result = main.export_caster_riser_stl_base64()
		"exportScoopBracketStlBase64":
			result = main.export_scoop_bracket_stl_base64()
		"exportDeckDxf":
			result = main.export_deck_dxf()
		"exportDeckFitReportJson":
			result = main.export_deck_fit_report_json()
		"getDeckBlueprintSummary":
			result = main.get_deck_blueprint_summary()
		"setDeckBlueprintOptions":
			var bpo: Variant = parse_dict_arg(args[0] if args.size() > 0 else {})
			if bpo == null:
				result = {"ok": false, "error": "Blueprint options must be a JSON object or Dictionary"}
			else:
				result = main.set_deck_blueprint_options(bpo as Dictionary)
		"measureDeckBlueprintHoles":
			result = main.measure_deck_blueprint_holes(arg_int(args, 0, -1), arg_int(args, 1, -1))
		"clearDeckBlueprintMeasurement":
			result = main.clear_deck_blueprint_measurement()
		"exportFabricationZipBase64":
			result = main.export_fabrication_zip_base64()
		"exportMissionLogJsonl":
			result = main.export_mission_log_jsonl()
		"importMissionLogJsonl":
			result = main.import_mission_log_jsonl(arg_str(args, 0, ""))
		"jumpReplayEvent":
			result = main.jump_replay_event(arg_int(args, 0, 1))
		"startBatchSweep":
			result = main.start_batch_sweep(
				args[0] if args.size() > 0 else null,
				arg_str(args, 1, ""),
				arg_str(args, 2, "")
			)
		"cancelBatchSweep":
			result = main.cancel_batch_sweep()
		"stepBatchSweepBudget":
			result = main.step_batch_sweep_budget(arg_int(args, 0, batch_ticks_per_frame))
		"getBatchSweepState":
			result = main.get_batch_sweep_state()
		"exportBatchSweepCsv":
			result = main.export_batch_sweep_csv()
		"exportBatchSweepMarkdown":
			result = main.export_batch_sweep_markdown()
		"startBatchDuel":
			result = main.start_batch_duel(
				arg_str(args, 0, ""),
				arg_str(args, 1, "rl_compact_8_5_policy"),
				args[2] if args.size() > 2 else null,
				arg_str(args, 3, ""),
				arg_str(args, 4, "")
			)
		"getBatchDuelState":
			result = main.get_batch_duel_state()
		"exportBatchDuelMarkdown":
			result = main.export_batch_duel_markdown()
		"setOrbitViewpoint":
			result = main.set_orbit_viewpoint(arg_str(args, 0, "overview"))
		"setLightingMood":
			result = main.set_lighting_mood(arg_str(args, 0, "studio_bright"))
		"startBrowserCemTrain":
			result = main.start_browser_cem_train(
				arg_int(args, 0, 4),
				arg_int(args, 1, 8),
				args[2] if args.size() > 2 else null,
				arg_int(args, 3, 42),
				arg_str(args, 4, "")
			)
		"startBrowserCemPreset":
			result = main.start_browser_cem_preset(
				arg_str(args, 0, "quick_demo"),
				arg_int(args, 1, 42)
			)
		"listBrowserCemSnapshots":
			result = main.list_browser_cem_snapshots()
		"selectBrowserCemSnapshot":
			result = main.select_browser_cem_snapshot(
				arg_str(args, 0, ""),
				arg_bool(args, 1, true)
			)
		"duelBrowserCemSnapshots":
			result = main.duel_browser_cem_snapshots(
				arg_str(args, 0, ""),
				arg_str(args, 1, ""),
				args[2] if args.size() > 2 else null,
				arg_str(args, 3, "")
			)
		"cancelBrowserCemTrain":
			result = main.cancel_browser_cem_train()
		"stepBrowserCemBudget":
			result = main.step_browser_cem_budget(arg_int(args, 0, cem_ticks_per_frame))
		"getBrowserCemState":
			result = main.get_browser_cem_state()
		"loadBrowserCemPolicy":
			result = main.load_browser_cem_policy()
		"duelBrowserCemVsClassical":
			result = main.duel_browser_cem_vs_classical(
				args[0] if args.size() > 0 else null,
				arg_str(args, 1, "")
			)
		"exportBrowserCemPolicyJson":
			result = main.export_browser_cem_policy_json()
		"verifyBatchSeedsInJolt":
			var jolt_opts_raw: Variant = parse_dict_arg(args[1]) if args.size() > 1 else {}
			var jolt_opts: Dictionary = (jolt_opts_raw as Dictionary) if (jolt_opts_raw is Dictionary) else {}
			result = main.verify_batch_seeds_in_jolt(
				args[0] if args.size() > 0 else null,
				jolt_opts
			)
		"stepJoltVerifyBudget":
			result = main.step_jolt_verify_budget(arg_int(args, 0, 1))
		"setAudioEnabled":
			result = main.set_audio_enabled(arg_bool(args, 0, false))
		"setSensedRlEnabled":
			result = main.set_sensed_rl_enabled(arg_bool(args, 0, false))
		"setAdaptiveFpsGovernor":
			result = main.set_adaptive_fps_governor(arg_bool(args, 0, false))
		"setPitFixtureEnabled":
			result = main.set_pit_fixture_enabled(arg_bool(args, 0, true))
		"setTireMassG":
			result = main.set_tire_mass_g(arg_float(args, 0, 78.0))
		"setTireGroundMu":
			result = main.set_tire_ground_mu(arg_float(args, 0, 0.65))
		"setG02ToleranceIn":
			result = main.set_g02_tolerance_in(arg_float(args, 0, 0.0))
		"setQuadrantReadingMode":
			result = main.set_quadrant_reading_mode(arg_str(args, 0, "offsets"))
		"setApriltagMountVariant":
			result = main.set_apriltag_mount_variant(arg_str(args, 0, "pit_post"))
		"setStartTriggerMode":
			result = main.set_start_trigger_mode(arg_str(args, 0, "flag_raise"))
		"setPico2FirmwareLoopEnabled":
			result = main.set_pico2_firmware_loop_enabled(arg_bool(args, 0, false))
		"setSensorRealismOptions":
			var sr_raw: Variant = parse_dict_arg(args[0]) if args.size() > 0 else {}
			result = main.set_sensor_realism_options(sr_raw as Dictionary) if (sr_raw is Dictionary) else {"ok": false, "error": "Invalid options"}
		"forkReplayLive":
			result = main.fork_replay_live()
		"exportPico2FlashBundleZipBase64":
			result = main.export_pico2_flash_bundle_zip_base64(arg_bool(args, 0, false))
		"runVirtualBenchPreflight":
			var pf_raw: Variant = parse_dict_arg(args[0]) if args.size() > 0 else {}
			result = main.run_virtual_bench_preflight(pf_raw as Dictionary if (pf_raw is Dictionary) else {})
		"runVirtualE02E03Bench":
			var e_raw: Variant = parse_dict_arg(args[0]) if args.size() > 0 else {}
			result = main.run_virtual_e02_e03_bench(e_raw as Dictionary if (e_raw is Dictionary) else {})
		"exportVirtualE02Jsonl":
			result = main.export_virtual_e02_jsonl()
		"exportVirtualE03Jsonl":
			result = main.export_virtual_e03_jsonl()
		"fitAndApplyVirtualE02MotorCal":
			result = main.fit_and_apply_virtual_e02_motor_cal(arg_str(args, 0, ""))
		"importE02TelemetryJsonl":
			result = main.fit_and_apply_virtual_e02_motor_cal(arg_str(args, 0, ""))
		"importE03DriveJsonl":
			var e03_opts: Variant = parse_dict_arg(args[1]) if args.size() > 1 else {}
			result = main.import_e03_drive_jsonl(
				arg_str(args, 0, ""),
				_normalize_js_import_opts(e03_opts as Dictionary if (e03_opts is Dictionary) else {})
			)
		"importAutoDetectFile":
			var ad_opts: Variant = parse_dict_arg(args[2]) if args.size() > 2 else {}
			result = main.import_auto_detect_text(
				arg_str(args, 0, ""),
				arg_str(args, 1, ""),
				_normalize_js_import_opts(ad_opts as Dictionary if (ad_opts is Dictionary) else {})
			)
		"getQualCardSummary":
			result = main.get_qual_card_summary()
		"saveWorkspaceToVault":
			result = main.save_workspace_to_vault()
		"restoreWorkspaceFromVault":
			result = main.restore_workspace_from_vault()
		"clearWorkspaceVault":
			result = main.clear_workspace_vault()
		"getVaultState":
			result = main.get_vault_state()
		_:
			result = {"ok": false, "error": "Unknown bridge method: %s" % method_name}

	var skip_push := (method_name in IMPORT_BRIDGE_METHODS) and (result is Dictionary) and not bool((result as Dictionary).get("ok", false))
	if not skip_push:
		main._push_js_bridge_state()
	return result


func register_web_js_bridge(main: Node, dispatch_callable: Callable) -> void:
	if bool(main._js_bridge_registered) or not OS.has_feature("web"):
		return
	JavaScriptBridge.eval(WEB_BRIDGE_BOOTSTRAP_JS, true)
	var dispatch_cb := JavaScriptBridge.create_callback(dispatch_callable)
	# Store callback reference on Main so Godot GC never collects it.
	main._js_callbacks.append(dispatch_cb)

	var win := JavaScriptBridge.get_interface("window")
	if win != null and win.__ARENA_SIM__ != null:
		win.__ARENA_SIM__._dispatch = dispatch_cb
		main._js_bridge_registered = true


static func _normalize_js_import_opts(raw: Dictionary) -> Dictionary:
	var out := raw.duplicate(true)
	var aliases := {
		"suppressErrorToast": "suppress_error_toast",
		"notifyUi": "notify_ui",
		"oversizedBytes": "oversized_bytes",
		"applySuggestedTrack": "apply_suggested_track",
		"referenceYawDeg": "reference_yaw_deg",
	}
	for camel in aliases.keys():
		var snake := str(aliases[camel])
		if out.has(camel) and (not out.has(snake) or out[snake] == null):
			out[snake] = out[camel]
	return out


func on_js_bridge_dispatch(
	main: Node,
	js_args: Array,
	batch_ticks_per_frame: int,
	cem_ticks_per_frame: int
) -> void:
	var method_name := str(js_args[0]) if js_args.size() > 0 else ""
	var raw_args_json := str(js_args[1]) if js_args.size() > 1 else "[]"
	var result: Variant
	# Allow 2x headroom + 256 KiB for JSON string-escaping overhead on <=10 MiB payloads.
	if raw_args_json.length() > MAX_BRIDGE_ARGS_JSON_CHARS:
		result = {"ok": false, "error": "Import payload exceeds 10 MiB safety limit"}
	else:
		var parsed_args: Array = []
		var parsed: Variant = JSON.parse_string(raw_args_json)
		if parsed is Array:
			parsed_args = parsed

		result = invoke_bridge_method(
			main, method_name, parsed_args, batch_ticks_per_frame, cem_ticks_per_frame
		)
	var result_json := JSON.stringify(to_json_safe(result))

	var win := JavaScriptBridge.get_interface("window")
	var js_json := JavaScriptBridge.get_interface("JSON")
	if win != null and win.__ARENA_SIM__ != null and js_json != null:
		win.__ARENA_SIM__._lastResult = js_json.parse(result_json)


func push_js_bridge_state(main: Node, provenance_notice: String, diag_opt: Variant = null) -> void:
	if not OS.has_feature("web"):
		return
	if not bool(main._js_bridge_registered):
		main._register_web_js_bridge()
	var win := JavaScriptBridge.get_interface("window")
	var js_json := JavaScriptBridge.get_interface("JSON")
	if win == null or win.__ARENA_SIM__ == null or js_json == null:
		return
	var state_json := JSON.stringify(to_json_safe(build_js_bridge_state(main, provenance_notice, diag_opt)))
	win.__ARENA_SIM__._applyState(js_json.parse(state_json))
	sync_web_url_query(main)


# Merge the active tab's ?mode value into a share query exactly once.
# Keys are decoded/case-folded like the boot-time parser, so `?MODE=mt`
# or `?%6Dode=mt` is matched too. A duplicate `mode` already in share_q
# (in any key spelling) is replaced; share_q is returned unchanged when
# the search (or its mode value) is absent or empty.
static func merge_reserved_mode(share_q: String, location_search: String) -> String:
	var mode_val := ""
	for pair in location_search.strip_edges().trim_prefix("?").split("&", false):
		var eq := pair.find("=")
		if eq > 0 and pair.substr(0, eq).uri_decode().strip_edges().to_lower() == "mode":
			mode_val = pair.substr(eq + 1)
	mode_val = mode_val.replace("+", " ").strip_edges().uri_decode().strip_edges()
	if mode_val.is_empty():
		return share_q
	var kept: Array[String] = []
	for pair in share_q.split("&", false):
		var sep := pair.find("=")
		if not (sep > 0 and pair.substr(0, sep).uri_decode().strip_edges().to_lower() == "mode"):
			kept.append(pair)
	var base := "&".join(kept)
	if base.is_empty():
		return "mode=%s" % mode_val.uri_encode()
	return "%s&mode=%s" % [base, mode_val.uri_encode()]


# Pick the eval value from JavaScriptBridge: only a String (a URL search)
# is trusted; any other eval result falls back to the last synced query.
static func resolve_sync_search(raw: Variant, last_query: String) -> String:
	return str(raw) if raw is String else last_query


static func build_synced_search(share_q: String, raw_eval: Variant, last_query: String) -> String:
	return merge_reserved_mode(share_q, resolve_sync_search(raw_eval, last_query))


func sync_web_url_query(main: Node) -> void:
	if not bool(main._url_sync_enabled) or not OS.has_feature("web") or not bool(main.is_ready):
		return
	var q: String = main.build_share_query()
	var raw_cur: Variant = JavaScriptBridge.eval("window.location ? (window.location.search || '') : ''", true)
	q = build_synced_search(q, raw_cur, str(main._last_synced_url_query))
	if q == str(main._last_synced_url_query):
		return
	main._last_synced_url_query = q
	JavaScriptBridge.eval(
		"try{if(window.history&&window.history.replaceState){window.history.replaceState(null,'',window.location.pathname+%s+window.location.hash);}}catch(_){}" % JSON.stringify(q),
		true
	)


func apply_browser_url_params(main: Node) -> void:
	if not OS.has_feature("web"):
		return
	var raw_q: Variant = JavaScriptBridge.eval("window.location ? (window.location.search || '') : ''", true)
	if raw_q is String:
		var qs := str(raw_q).strip_edges()
		if not qs.is_empty():
			var parsed: Dictionary = main.parse_query_string(qs)
			if not parsed.is_empty():
				main.apply_url_params(parsed)


static func parse_dict_arg(raw: Variant) -> Variant:
	if raw is Dictionary:
		return (raw as Dictionary).duplicate(true)
	if raw is String:
		var parsed: Variant = JSON.parse_string(str(raw))
		if parsed is Dictionary:
			return parsed as Dictionary
	return null


static func arg_str(args: Array, idx: int, fallback: String) -> String:
	if idx < args.size() and args[idx] != null:
		return str(args[idx])
	return fallback


static func arg_int(args: Array, idx: int, fallback: int) -> int:
	if idx < args.size() and args[idx] != null:
		var v: Variant = args[idx]
		if typeof(v) == TYPE_INT:
			return int(v)
		if typeof(v) == TYPE_FLOAT and is_finite(float(v)):
			return int(roundf(float(v)))
		if typeof(v) == TYPE_STRING and str(v).is_valid_float():
			return int(roundf(float(str(v))))
	return fallback


static func arg_float(args: Array, idx: int, fallback: float) -> float:
	if idx < args.size() and args[idx] != null:
		var v: Variant = args[idx]
		if (typeof(v) == TYPE_INT or typeof(v) == TYPE_FLOAT) and is_finite(float(v)):
			return float(v)
		if typeof(v) == TYPE_STRING and str(v).is_valid_float():
			var f := float(str(v))
			if is_finite(f):
				return f
	return fallback


static func arg_bool(args: Array, idx: int, fallback: bool) -> bool:
	if idx < args.size() and args[idx] != null:
		return bool(args[idx])
	return fallback


static func to_json_safe(v: Variant) -> Variant:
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
			out_d[str(k)] = to_json_safe((v as Dictionary)[k])
		return out_d
	if v is Array:
		var out_a: Array = []
		for item in (v as Array):
			out_a.append(to_json_safe(item))
		return out_a
	return v
