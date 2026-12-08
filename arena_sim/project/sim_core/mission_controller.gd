class_name MissionController
extends RefCounted

const _RoutePlanner := preload("res://sim_core/mission/mission_route_planner.gd")
const _ExchangeSm := preload("res://sim_core/mission/mission_exchange_sm.gd")
const _Watchdog := preload("res://sim_core/mission/mission_watchdog.gd")
const _TelemetryLog := preload("res://sim_core/mission/mission_telemetry_log.gd")

const BONUS_S := 165.0
const AUTO_STOP_S := 178.0
const HARD_CAP_S := 180.0
const EXCHANGE_S := 8.0

const R_TURN := 7.5
const GATE := Vector2(36.5, 24.0)
const PIT_LANE_X := 16.6
const LOW_LANE := 16.5
const HIGH_LANE := 31.5
const ROUTE_STEP := 0.5
const CORRIDOR_MARGIN_IN := 0.25
const LAP_TOLERANCE := 0.15
const EXCHANGE_BUDGET_S := 20.0
const REPLAN_LOOKAHEAD_IN := 30.0
const OBS_LEN := 18
const OBS_LABELS: Array[String] = [
	"x", "y", "sin", "cos", "v", "w", "lx", "ly", "ang",
	"rem", "ph", "lap", "box", "flg", "t", "obs", "spd", "cd",
]
const POLICY_WEIGHT_COUNT := 38
const RL_POLICY_SCHEMA := "rl-policy/1"
const RL_POLICY_V2_SCHEMA := "rl-policy/2"
const MLP_HIDDEN_MIN := 2
const MLP_HIDDEN_MAX := 64
const SINGLE_PLUSH_RL_PATH := "res://data/rl_single_plush_cem.json"
const COMPACT_8_5_RL_PATH := "res://data/rl_compact_8_5_cem.json"
const MIN_DRIVE_CMD := 0.12
const STALL_WINDOW_S := 1.5
const STALL_MIN_PROGRESS_IN := 1.25
const SPIN_STALL_MIN_PROGRESS_IN := 2.5
const STALL_MIN_TURN_RAD := 0.35
const RECOVERY_REVERSE_S := 0.7
const RECOVERY_REAIM_MAX_S := 1.0
const STALL_SPOT_RADIUS_IN := 6.0
const MAX_RECOVERIES_PER_SPOT := 6
const TIPPED_TILT_DEG := 45.0
const TIPPED_HOLD_S := 0.25
const EXCHANGE_TILT_ABORT_DEG := 12.0
const BLUE_BACKOFF_S := 0.6
const MISSION_LOG_DT_S := 0.05
const MISSION_LOG_MAX_RECORDS := 3600
const FORK_POCKET_OFFSET_IN := 0.082 * RobotConfig.M_TO_IN
const BLUE_STAGE_X_IN := 15.2
const DRIVE_PHASES: Array[String] = ["ENTER", "LAP", "TO_PIT", "EXIT_PIT", "PARK"]

const PHASE_ORDER: Array[String] = [
	"WAIT_START",
	"SWITCH_HOLD",
	"ENTER",
	"LAP",
	"TO_PIT",
	"EXCHANGE",
	"EXIT_PIT",
	"PARK",
	"DONE",
	"STOPPED",
]

const VALID_MODES: Array[String] = [
	"classical",
	"sensed_recovery",
	"rl_single_plush_policy",
	"rl_compact_8_5_policy",
	"rl_v2_policy",
	"rl_v3_primary_policy",
	"custom_rl_policy",
	"manual_teleop",
]

const ENVELOPES := {
	"v9": {"cruise": 8.0, "lane_change": 4.0, "lat_accel": 38.6, "spin_rad_s": 1.8},
	"nominal": {"cruise": 12.0, "lane_change": 6.0, "lat_accel": 38.6, "spin_rad_s": 2.5},
	"fast": {"cruise": 16.0, "lane_change": 8.0, "lat_accel": 38.6, "spin_rad_s": 3.0},
}

const PRESETS := {
	"aggressive": {"exchange_attempts": 2, "speed_scale": 1.0, "attempt_exchange": true},
	"safe": {"exchange_attempts": 1, "speed_scale": 0.85, "attempt_exchange": true},
	"drive_only": {"exchange_attempts": 0, "speed_scale": 0.85, "attempt_exchange": false},
}


class RoutePath extends RefCounted:
	var pts: PackedVector2Array = PackedVector2Array()
	var s: PackedFloat64Array = PackedFloat64Array()
	var length: float = 0.0

	func _init(p_pts: PackedVector2Array = PackedVector2Array()) -> void:
		pts = p_pts
		s = PackedFloat64Array()
		if pts.is_empty():
			length = 0.0
			return
		s.append(0.0)
		for i in range(1, pts.size()):
			s.append(s[i - 1] + pts[i - 1].distance_to(pts[i]))
		length = s[s.size() - 1]

	func nearest(x: float, y: float, start_idx: int, window: int = 60) -> int:
		if pts.is_empty():
			return 0
		var best := clampi(start_idx, 0, pts.size() - 1)
		var best_d := INF
		var end_idx := mini(pts.size(), best + window)
		for i in range(best, end_idx):
			var dx := pts[i].x - x
			var dy := pts[i].y - y
			var d := dx * dx + dy * dy
			if d < best_d:
				best_d = d
				best = i
		return best

	func at(dist: float) -> Vector2:
		if pts.is_empty():
			return Vector2.ZERO
		if dist <= 0.0:
			return pts[0]
		if dist >= length:
			return pts[pts.size() - 1]
		var lo := 0
		var hi := s.size() - 1
		while hi - lo > 1:
			var mid := (lo + hi) / 2
			if s[mid] <= dist:
				lo = mid
			else:
				hi = mid
		var denom := maxf(1e-9, s[hi] - s[lo])
		var t := (dist - s[lo]) / denom
		return pts[lo].lerp(pts[hi], t)


var _route_planner := _RoutePlanner.new()
var _exchange_sm := _ExchangeSm.new()
var _watchdog := _Watchdog.new()
var _telemetry_log := _TelemetryLog.new()

var _catalog: ArenaCatalog = null
var _world: RulesetWorld = null
var _cfg: RobotConfig = null
var _layout_val: ArenaLayoutModel = null
var _layout: ArenaLayoutModel:
	get:
		return _layout_val
	set(v):
		_layout_val = v
		_route_planner.layout = v

var _controller_mode_val: String = "classical"
var controller_mode: String:
	get:
		return _controller_mode_val
	set(v):
		_controller_mode_val = v
		_route_planner.controller_mode = v

var _physical_exchange_val: bool = true
var physical_exchange: bool:
	get:
		return _physical_exchange_val
	set(v):
		_physical_exchange_val = v
		_route_planner.physical_exchange = v
		_exchange_sm.physical_exchange = v

var _contact_aware_lanes_val: bool = false
var contact_aware_lanes: bool:
	get:
		return _contact_aware_lanes_val
	set(v):
		_contact_aware_lanes_val = v
		_route_planner.contact_aware_lanes = v

var _pit_align_entry_val: bool = false
var pit_align_entry: bool:
	get:
		return _pit_align_entry_val
	set(v):
		_pit_align_entry_val = v
		_route_planner.pit_align_entry = v
		_exchange_sm.pit_align_entry = v

var preset_id: String = "aggressive"
var envelope_id: String = "nominal"

var _custom_policy_weights: Array[float] = []
var _custom_policy_arch: String = "linear"
var _custom_policy_hidden_dim: int = 0
var _custom_policy_meta: Dictionary = {}
var _rl_single_plush_weights: Array[float] = []
var _rl_single_plush_meta: Dictionary = {}
var _rl_compact_8_5_weights: Array[float] = []
var _rl_compact_8_5_meta: Dictionary = {}
var _rl_v2_weights: Array[float] = []
var _rl_v3_weights: Array[float] = []

var _ekf: EkfEstimator = EkfEstimator.new()
var _vmap: SensorSuite.VehicleMap = SensorSuite.VehicleMap.new(3, 6.0)
var _sensor_rng: RandomNumberGenerator = RandomNumberGenerator.new()
var _band_rings: Dictionary = {}

# Forwarding properties into MissionRoutePlanner
var _routes: Dictionary:
	get: return _route_planner.routes
	set(v): _route_planner.routes = v
var _route_name: String:
	get: return _route_planner.route_name
	set(v): _route_planner.route_name = v
var _route_index: int:
	get: return _route_planner.route_index
	set(v): _route_planner.route_index = v
var _route_done: bool:
	get: return _route_planner.route_done
	set(v): _route_planner.route_done = v
var _cw_merge_y: float:
	get: return _route_planner.cw_merge_y
	set(v): _route_planner.cw_merge_y = v
var _pit_stage: String:
	get: return _route_planner.pit_stage
	set(v): _route_planner.pit_stage = v
var _exit_pit_cleared_rails: bool:
	get: return _route_planner.exit_pit_cleared_rails
	set(v): _route_planner.exit_pit_cleared_rails = v
var _sensed_precision_mode: bool:
	get: return _route_planner.sensed_precision_mode
	set(v): _route_planner.sensed_precision_mode = v

var _phase: String = "WAIT_START"
var _t: float = 0.0
var _t0: float = -1.0
var _start_kind: String = ""
var _laps: int = 0
var _finish_s: float = -1.0
var _odometry_m: float = 0.0
var _lap_ref_odo_m: float = 0.0

var _flag_down_frames: int = 0
var _flag_down_s: float = 0.0
var _flag_up_frames: int = 0
var _flag_up_s: float = 0.0
var _flag_armed: bool = false
var _flag_servo_up: bool = false

var _tag_votes: Dictionary = {}
var _resolved_box_val: int = 1
var _resolved_box: int:
	get:
		return _resolved_box_val
	set(v):
		_resolved_box_val = v
		_route_planner.resolved_box = v
		_exchange_sm.resolved_box = v
var _box_source: String = ""

var _green_start: bool = false
var _early_start: bool = false
var _entered: bool = false
var _parked: bool = false
var _park_overlap_frac: float = 0.0
var _human_abort: bool = false
var _stop_reason: String = ""

var _wall_contacts: Array[int] = [0, 0, 0]
var _pit_wall_contacts: Array[int] = [0, 0, 0]
var _vehicle_contacts: Array[int] = [0, 0, 0]
var _contact_cooldown_s: float = 0.0
var _line_violations: int = 0
var _was_on_straight_white: bool = false

# Forwarding properties into MissionExchangeSm
var _exchange_started_s: float:
	get: return _exchange_sm.exchange_started_s
	set(v): _exchange_sm.exchange_started_s = v
var _align_retries: int:
	get: return _exchange_sm.align_retries
	set(v): _exchange_sm.align_retries = v
var _exchange_result: String:
	get: return _exchange_sm.exchange_result
	set(v): _exchange_sm.exchange_result = v
var _exchange_subphase: String:
	get: return _exchange_sm.exchange_subphase
	set(v): _exchange_sm.exchange_subphase = v
var _subphase_t: float:
	get: return _exchange_sm.subphase_t
	set(v): _exchange_sm.subphase_t = v
var _red_tire_carried: bool:
	get: return _exchange_sm.red_tire_carried
	set(v): _exchange_sm.red_tire_carried = v
var _red_dropped: bool:
	get: return _exchange_sm.red_dropped
	set(v): _exchange_sm.red_dropped = v
var _red_tire_last_pos_in: Vector2:
	get: return _exchange_sm.red_tire_last_pos_in
	set(v): _exchange_sm.red_tire_last_pos_in = v
var _blue_tire_carried: bool:
	get: return _exchange_sm.blue_tire_carried
	set(v): _exchange_sm.blue_tire_carried = v
var _blue_revoked: bool:
	get: return _exchange_sm.blue_revoked
	set(v): _exchange_sm.blue_revoked = v

var _events: Dictionary = {}
var _band_crossings: Array[Dictionary] = []
var _last_obs_vec: Array[float] = []
var _last_v_cmd: float = 0.0
var _last_w_cmd: float = 0.0

var _mlog_last_wall_tof: Array:
	get: return _telemetry_log.mlog_last_wall_tof
	set(v): _telemetry_log.mlog_last_wall_tof = v

# Forwarding properties into MissionWatchdog
var _stall_anchor_pos: Vector2:
	get: return _watchdog.stall_anchor_pos
	set(v): _watchdog.stall_anchor_pos = v
var _stall_anchor_heading: float:
	get: return _watchdog.stall_anchor_heading
	set(v): _watchdog.stall_anchor_heading = v
var _stall_anchor_t: float:
	get: return _watchdog.stall_anchor_t
	set(v): _watchdog.stall_anchor_t = v
var _trans_stall_anchor_pos: Vector2:
	get: return _watchdog.trans_stall_anchor_pos
	set(v): _watchdog.trans_stall_anchor_pos = v
var _trans_stall_t: float:
	get: return _watchdog.trans_stall_t
	set(v): _watchdog.trans_stall_t = v
var _recovery_phase: String:
	get: return _watchdog.recovery_phase
	set(v): _watchdog.recovery_phase = v
var _recovery_v: float:
	get: return _watchdog.recovery_v
	set(v): _watchdog.recovery_v = v
var _recovery_w: float:
	get: return _watchdog.recovery_w
	set(v): _watchdog.recovery_w = v
var _last_rev_stuck: bool:
	get: return _watchdog.last_rev_stuck
	set(v): _watchdog.last_rev_stuck = v
var _last_recovery_w_sign: float:
	get: return _watchdog.last_recovery_w_sign
	set(v): _watchdog.last_recovery_w_sign = v
var _stall_recoveries: int:
	get: return _watchdog.stall_recoveries
	set(v): _watchdog.stall_recoveries = v
var _stall_spot: Vector2:
	get: return _watchdog.stall_spot
	set(v): _watchdog.stall_spot = v
var _stall_spot_count: int:
	get: return _watchdog.stall_spot_count
	set(v):
		_watchdog.stall_spot_count = v
		_route_planner.stall_spot_count = v

var _sim_pose_in: Vector3 = Vector3(19.479, 39.0, 0.0)
var _prev_pose_in: Vector3 = Vector3(19.479, 39.0, 0.0)
var _sim_v_in_s: float = 0.0
var _sim_w_rad_s: float = 0.0
var _sim_lift_m: float = 0.045
var _sim_gate_open: float = 0.0
var _sim_wheel_travel_in: Vector2 = Vector2.ZERO
var _sim_enc_counts: Vector2i = Vector2i.ZERO
var _last_white_bits: Array[bool] = []
var _has_prev_white: bool = false

var _v_max_in_s: float = 15.0
var _w_max_rad_s: float = 2.5
var _cruise_in_s: float = 12.0
var _a_max_in_s2: float = 24.0
var _alpha_max_rad_s2: float = 8.0
var _speed_scale: float = 1.0
var _attempt_exchange: bool = true
var _max_exchange_attempts: int = 2
var _sensor_noise_enabled: bool = false
var _hw_noise: Dictionary = {}


func _init() -> void:
	_route_planner.set_callbacks(
		func(pts: PackedVector2Array) -> RoutePath: return RoutePath.new(pts),
		func(phase_name: String) -> Array: return _exchange_sm.pit_corner_and_goal(phase_name)
	)


func reset(world: RulesetWorld, cfg: RobotConfig, layout: ArenaLayoutModel, options: Dictionary = {}) -> void:
	_catalog = options.get("catalog", null) as ArenaCatalog
	if _catalog == null:
		_catalog = ArenaCatalog.load_default()

	_world = world
	_cfg = cfg
	_layout_val = layout if layout != null else ArenaLayoutModel.from_world(world)

	var req_mode := str(options.get("controller_mode", _controller_mode_val))
	_controller_mode_val = req_mode if (req_mode in VALID_MODES) else "classical"
	_physical_exchange_val = bool(options.get("physical_exchange", true))
	_contact_aware_lanes_val = bool(options.get("contact_aware_lanes", false))
	_pit_align_entry_val = bool(options.get("pit_align_entry", false))
	preset_id = str(options.get("preset", "aggressive"))
	if not PRESETS.has(preset_id):
		preset_id = "aggressive"
	envelope_id = str(options.get("envelope", "nominal"))
	if not ENVELOPES.has(envelope_id):
		envelope_id = "nominal"

	var preset_cfg: Dictionary = PRESETS[preset_id]
	_speed_scale = float(preset_cfg["speed_scale"])
	_attempt_exchange = bool(preset_cfg["attempt_exchange"])
	_max_exchange_attempts = int(preset_cfg["exchange_attempts"])

	var env_cfg: Dictionary = ENVELOPES[envelope_id]
	_cruise_in_s = float(env_cfg["cruise"])
	_v_max_in_s = _cruise_in_s * 1.25
	_w_max_rad_s = float(env_cfg["spin_rad_s"])
	if _cfg != null:
		var gates := _cfg.evaluate_gates()
		var hw_v_in_s := float(gates.get("max_wheel_speed_m_s", 0.628)) * RobotConfig.M_TO_IN
		_v_max_in_s = maxf(_v_max_in_s, hw_v_in_s)

	_load_catalog_policies()
	_band_rings = SensorSuite.band_rings_from_catalog(_catalog)

	var seed_val := int(options.get("sensor_seed", _world.seed if _world != null else 100))
	_sensor_rng = RandomNumberGenerator.new()
	_sensor_rng.seed = seed_val
	_sensor_noise_enabled = bool(options.get("sensor_noise", false))
	var hw_n_raw: Variant = options.get("hardware_noise", {})
	_hw_noise = (hw_n_raw as Dictionary).duplicate(true) if (hw_n_raw is Dictionary) else {}
	var exch_sim := bool(options.get("exchange_success", true))

	var start_c := Vector2(19.479, 39.0)
	if _world != null and _world.start_box_in.has("center_in"):
		start_c = _world.start_box_in["center_in"]
	_sim_pose_in = Vector3(start_c.x, start_c.y, 0.0)
	_prev_pose_in = _sim_pose_in
	_sim_v_in_s = 0.0
	_sim_w_rad_s = 0.0
	_sim_wheel_travel_in = Vector2.ZERO
	_sim_enc_counts = Vector2i.ZERO
	_last_white_bits = []
	_has_prev_white = false

	_ekf = EkfEstimator.new()
	if _cfg != null:
		var wr_in := (_cfg.wheel_diameter_mm * 0.5) * 0.001 * RobotConfig.M_TO_IN
		var cpr_x1 := maxi(1, int(roundf(float(_cfg.motor_output_cpr) * 0.25)))
		_ekf.configure_wheel(wr_in, cpr_x1)
	_ekf.init_pose(_sim_pose_in)

	var v_len := float(_world.shape.get("length_in", 8.55)) if (_contact_aware_lanes_val and _world != null and not _world.shape.is_empty()) else 8.55
	var v_wid := float(_world.shape.get("width_in", 8.2)) if (_contact_aware_lanes_val and _world != null and not _world.shape.is_empty()) else 8.2
	var v_cluster := minf(6.0, maxf(4.2, 0.85 * maxf(v_len, v_wid))) if _contact_aware_lanes_val else 6.0
	var rw_vmap := _cfg.chassis_width_in if _cfg != null else 10.0
	var prec_mode := _contact_aware_lanes_val and rw_vmap < 9.5 and v_len <= 6.5
	var v_min_hits := 2 if prec_mode else 3
	_vmap = SensorSuite.VehicleMap.new(v_min_hits, v_cluster, v_len, v_wid, SensorSuite.CENTRE_Y_IN, prec_mode)
	_last_obs_vec = []
	_last_v_cmd = 0.0
	_last_w_cmd = 0.0

	_phase = "WAIT_START"
	_t = 0.0
	_t0 = -1.0
	_start_kind = ""
	_laps = 0
	_finish_s = -1.0
	_odometry_m = 0.0
	_lap_ref_odo_m = 0.0

	_flag_down_frames = 0
	_flag_down_s = 0.0
	_flag_up_frames = 0
	_flag_up_s = 0.0
	_flag_armed = false
	_flag_servo_up = false

	_tag_votes.clear()
	_resolved_box_val = _world.assigned_box if _world != null else 1
	_box_source = ""

	_green_start = false
	_early_start = false
	_entered = false
	_parked = false
	_park_overlap_frac = 0.0
	_human_abort = false
	_stop_reason = ""

	_wall_contacts = [0, 0, 0]
	_pit_wall_contacts = [0, 0, 0]
	_vehicle_contacts = [0, 0, 0]
	_contact_cooldown_s = 0.0
	_line_violations = 0
	_was_on_straight_white = false

	_events.clear()
	_band_crossings.clear()

	_route_planner.configure(_world, _cfg, _layout_val, {
		"controller_mode": _controller_mode_val,
		"contact_aware_lanes": _contact_aware_lanes_val,
		"pit_align_entry": _pit_align_entry_val,
		"physical_exchange": _physical_exchange_val,
		"attempt_exchange": _attempt_exchange,
		"resolved_box": _resolved_box_val,
		"sensed_precision_mode": prec_mode,
	})
	_route_planner.reset_state()
	_route_planner.sensed_precision_mode = prec_mode

	_exchange_sm.configure(_world, _cfg, {
		"physical_exchange": _physical_exchange_val,
		"pit_align_entry": _pit_align_entry_val,
		"attempt_exchange": _attempt_exchange,
		"max_exchange_attempts": _max_exchange_attempts,
		"exchange_success": exch_sim,
		"resolved_box": _resolved_box_val,
		"cruise_in_s": _cruise_in_s,
		"v_max_in_s": _v_max_in_s,
		"w_max_rad_s": _w_max_rad_s,
		"a_max_in_s2": _a_max_in_s2,
	})
	_exchange_sm.reset_state(start_c)
	_sim_lift_m = 0.045 if _exchange_sm.red_tire_carried else 0.0
	_sim_gate_open = 0.0

	_watchdog.reset(_sim_pose_in, _t)

	_build_routes()
	_telemetry_log.reset(_sim_pose_in, preset_id, _route_planner.lap_length_in)


func load_custom_policy_json(json_text: String) -> Dictionary:
	if json_text.strip_edges().is_empty():
		return {"ok": false, "error": "Policy JSON text cannot be empty"}

	var json := JSON.new()
	var parse_err := json.parse(json_text)
	if parse_err != OK:
		return {
			"ok": false,
			"error": "Invalid policy JSON at line %d: %s" % [json.get_error_line(), json.get_error_message()],
		}
	if not (json.data is Dictionary):
		return {"ok": false, "error": "Policy JSON root must be a Dictionary"}

	var root: Dictionary = json.data
	var schema_val: Variant = root.get("schema", "")
	var schema_str := str(schema_val) if (schema_val is String) else ""
	var parsed_arch := "linear"
	var parsed_hidden := 0
	var expected_len := POLICY_WEIGHT_COUNT
	if schema_str == RL_POLICY_SCHEMA:
		parsed_arch = "linear"
		expected_len = POLICY_WEIGHT_COUNT
	elif schema_str == RL_POLICY_V2_SCHEMA:
		var arch_str := str(root.get("arch", "mlp")).strip_edges().to_lower()
		if arch_str == "linear":
			parsed_arch = "linear"
			expected_len = POLICY_WEIGHT_COUNT
		elif arch_str == "mlp":
			parsed_arch = "mlp"
			var h_v: Variant = root.get("hidden_dim", 0)
			if not _is_finite_number(h_v):
				return {"ok": false, "error": "Policy 'hidden_dim' must be an integer in [%d, %d]" % [MLP_HIDDEN_MIN, MLP_HIDDEN_MAX]}
			parsed_hidden = int(h_v)
			if parsed_hidden < MLP_HIDDEN_MIN or parsed_hidden > MLP_HIDDEN_MAX or float(h_v) != float(parsed_hidden):
				return {"ok": false, "error": "Policy 'hidden_dim' must be an integer in [%d, %d] (got %s)" % [MLP_HIDDEN_MIN, MLP_HIDDEN_MAX, str(h_v)]}
			expected_len = parsed_hidden * (OBS_LEN + 3) + 2
		else:
			return {"ok": false, "error": "Unsupported rl-policy/2 arch '%s' (expected 'linear' or 'mlp')" % arch_str}
	else:
		return {
			"ok": false,
			"error": "Unexpected policy schema '%s' (expected '%s' or '%s')" % [str(schema_val), RL_POLICY_SCHEMA, RL_POLICY_V2_SCHEMA],
		}

	var weights_val: Variant = root.get("weights", null)
	if not (weights_val is Array):
		return {"ok": false, "error": "Policy JSON missing 'weights' array"}
	var raw_weights: Array = weights_val
	if raw_weights.size() != expected_len:
		return {
			"ok": false,
			"error": "Policy 'weights' must have %d entries (got %d)" % [expected_len, raw_weights.size()],
		}

	var parsed_weights: Array[float] = []
	for i in range(raw_weights.size()):
		var w_v: Variant = raw_weights[i]
		var wt := typeof(w_v)
		if wt != TYPE_FLOAT and wt != TYPE_INT:
			return {"ok": false, "error": "Policy weight at index %d must be numeric" % i}
		var wf := float(w_v)
		if is_nan(wf) or is_inf(wf):
			return {"ok": false, "error": "Policy weight at index %d must be finite" % i}
		parsed_weights.append(wf)

	var raw_twid := str(root.get("training_world_id", "")).strip_edges()
	var raw_wid := str(root.get("world_id", "")).strip_edges()
	var resolved_twid := raw_twid if not raw_twid.is_empty() else raw_wid
	var resolved_wid := raw_wid if not raw_wid.is_empty() else raw_twid

	_custom_policy_weights = parsed_weights
	_custom_policy_arch = parsed_arch
	_custom_policy_hidden_dim = parsed_hidden
	_custom_policy_meta = {
		"policy_id": str(root.get("policy_id", "custom_rl")),
		"schema": schema_str,
		"arch": parsed_arch,
		"hidden_dim": parsed_hidden,
		"training_world_id": resolved_twid,
		"world_id": resolved_wid,
		"robot_config_sha256": str(root.get("robot_config_sha256", "")),
		"label": str(root.get("label", "Custom RL policy")),
	}
	return {
		"ok": true,
		"error": "",
		"policy_id": _custom_policy_meta["policy_id"],
		"world_id": _custom_policy_meta["world_id"],
		"robot_config_sha256": _custom_policy_meta["robot_config_sha256"],
		"arch": parsed_arch,
		"hidden_dim": parsed_hidden,
	}


func get_custom_policy_meta() -> Dictionary:
	return _custom_policy_meta.duplicate(true)


func has_custom_policy() -> bool:
	if _custom_policy_arch == "mlp":
		return _custom_policy_hidden_dim >= MLP_HIDDEN_MIN and _custom_policy_weights.size() == _custom_policy_hidden_dim * (OBS_LEN + 3) + 2
	return _custom_policy_weights.size() == POLICY_WEIGHT_COUNT


func get_policy_inspection() -> Dictionary:
	var obs := _last_obs_vec
	if obs.size() != OBS_LEN:
		obs = build_observation({
			"pose_in": _sim_pose_in,
			"v_in_s": _sim_v_in_s,
			"w_rad_s": _sim_w_rad_s,
		})
	var is_rl := controller_mode in [
		"rl_single_plush_policy",
		"rl_compact_8_5_policy",
		"rl_v2_policy",
		"rl_v3_primary_policy",
		"custom_rl_policy",
	]
	var arch := "none"
	var hdim := 0
	var pid := ""
	var weights: Array[float] = []
	if is_rl:
		weights = _active_policy_weights()
		if controller_mode == "custom_rl_policy":
			arch = _custom_policy_arch
			hdim = _custom_policy_hidden_dim
			pid = str(_custom_policy_meta.get("policy_id", "custom_rl"))
		elif controller_mode == "rl_single_plush_policy":
			arch = "linear"
			pid = str(_rl_single_plush_meta.get("policy_id", "rl_single_plush_cem"))
		elif controller_mode == "rl_compact_8_5_policy":
			arch = "linear"
			pid = str(_rl_compact_8_5_meta.get("policy_id", "rl_compact_8_5_cem"))
		elif controller_mode == "rl_v2_policy":
			arch = "linear"
			pid = "rl_v2"
		elif controller_mode == "rl_v3_primary_policy":
			arch = "linear"
			pid = "rl_v3_primary"

	var top_v: Array[Dictionary] = []
	var top_w: Array[Dictionary] = []
	if is_rl and arch == "linear" and weights.size() == POLICY_WEIGHT_COUNT:
		var v_items: Array[Dictionary] = []
		var w_items: Array[Dictionary] = []
		for i in range(OBS_LEN):
			var c_v := weights[i] * obs[i]
			var c_w := weights[19 + i] * obs[i]
			v_items.append({"idx": i, "label": OBS_LABELS[i], "contrib": snappedf(c_v, 0.001), "abs_c": absf(c_v)})
			w_items.append({"idx": i, "label": OBS_LABELS[i], "contrib": snappedf(c_w, 0.001), "abs_c": absf(c_w)})
		v_items.sort_custom(func(a: Dictionary, b: Dictionary) -> bool: return float(a["abs_c"]) > float(b["abs_c"]))
		w_items.sort_custom(func(a: Dictionary, b: Dictionary) -> bool: return float(a["abs_c"]) > float(b["abs_c"]))
		for k in range(3):
			top_v.append({"idx": int(v_items[k]["idx"]), "label": str(v_items[k]["label"]), "contrib": float(v_items[k]["contrib"])})
			top_w.append({"idx": int(w_items[k]["idx"]), "label": str(w_items[k]["label"]), "contrib": float(w_items[k]["contrib"])})

	var rounded_obs: Array[float] = []
	for fv in obs:
		rounded_obs.append(snappedf(fv, 0.001))
	return {
		"controller_mode": controller_mode,
		"is_rl_active": is_rl,
		"policy_id": pid,
		"arch": arch,
		"hidden_dim": hdim,
		"labels": OBS_LABELS.duplicate(),
		"obs": rounded_obs,
		"v_cmd": snappedf(_last_v_cmd, 0.001),
		"w_cmd": snappedf(_last_w_cmd, 0.001),
		"top_v_contrib": top_v,
		"top_w_contrib": top_w,
	}


func step(state: Dictionary, dt: float) -> Dictionary:
	var step_dt := maxf(0.0, dt) if is_finite(dt) else 0.0
	if state.has("sim_time_s") and _is_finite_number(state["sim_time_s"]):
		_t = float(state["sim_time_s"])
	else:
		_t += step_dt

	if state.has("phase_override") and str(state["phase_override"]) in PHASE_ORDER:
		_phase = str(state["phase_override"])
		_set_route_for_phase(_phase)

	var using_external_pose := state.has("pose_in") and (state["pose_in"] is Vector3)
	var prev_pose := _prev_pose_in
	var cur_pose := _sim_pose_in
	var cur_v_in_s := _sim_v_in_s
	var cur_w_rad_s := _sim_w_rad_s
	var cur_lift_m := float(state.get("lift_height_m", _sim_lift_m))
	var cur_gate_open := float(state.get("gate_open", _sim_gate_open))

	if using_external_pose:
		cur_pose = state["pose_in"] as Vector3
		cur_pose.z = SensorSuite.wrap_angle(cur_pose.z)
		if state.has("v_in_s") and _is_finite_number(state["v_in_s"]):
			cur_v_in_s = float(state["v_in_s"])
		elif state.has("v_m_s") and _is_finite_number(state["v_m_s"]):
			cur_v_in_s = float(state["v_m_s"]) * RobotConfig.M_TO_IN
		elif step_dt > 1e-6:
			cur_v_in_s = Vector2(cur_pose.x - prev_pose.x, cur_pose.y - prev_pose.y).length() / step_dt
		if state.has("w_rad_s") and _is_finite_number(state["w_rad_s"]):
			cur_w_rad_s = float(state["w_rad_s"])
		elif step_dt > 1e-6:
			cur_w_rad_s = SensorSuite.wrap_angle(cur_pose.z - prev_pose.z) / step_dt
		_sim_pose_in = cur_pose
		_sim_v_in_s = cur_v_in_s
		_sim_w_rad_s = cur_w_rad_s

	_check_stop_conditions(state)
	if _watchdog.check_tipped(using_external_pose, state, step_dt, _phase):
		_enter_stopped("tipped")

	var prev_phase_step := _phase
	var prev_laps_step := _laps
	var plush_obstacles := _layout.get_plush_obstacles() if _layout != null else []
	if using_external_pose and state.has("plush_obstacles_live") and (state["plush_obstacles_live"] is Array):
		plush_obstacles = state["plush_obstacles_live"]
	var cam_read := {}
	var tof_hits: Array[Dictionary] = []
	var cmd := {"v_cmd": 0.0, "w_cmd": 0.0, "lift_target_m": cur_lift_m, "gate_target_open": cur_gate_open}
	var ekf_pose := _ekf.get_pose_in()

	if using_external_pose:
		cam_read = _sample_camera(cur_pose, state, true)
		tof_hits = _sample_tof(cur_pose, plush_obstacles)
		if step_dt > 0.0:
			_run_ekf_step(state, cur_pose, cur_v_in_s, cur_w_rad_s, tof_hits, plush_obstacles, step_dt)
		ekf_pose = _ekf.get_pose_in()
		if contact_aware_lanes and controller_mode == "sensed_recovery":
			if _vmap.prune_ray_cleared(tof_hits) > 0:
				_route_planner.replanned_vehicle_count = mini(_route_planner.replanned_vehicle_count, maxi(0, _vmap.vehicles().size() - 1))
		_vmap.add(tof_hits, ekf_pose)
		var ctrl_pose := ekf_pose if controller_mode == "sensed_recovery" else cur_pose
		_apply_post_motion(state, prev_pose, cur_pose, ctrl_pose, cur_lift_m, cur_gate_open, cam_read, plush_obstacles, step_dt)
		if (contact_aware_lanes or pit_align_entry) and _phase == "EXIT_PIT" and not _route_planner.exit_pit_replanned:
			var raw_exit_obs: Variant = state.get("plush_obstacles_live", plush_obstacles)
			var exit_obs: Array = (raw_exit_obs as Array) if (raw_exit_obs is Array) else []
			_rebuild_exit_pit_route_for_live_obstacles(cur_pose, exit_obs)
			_route_planner.exit_pit_replanned = true
		elif (contact_aware_lanes or pit_align_entry) and (_phase in ["TO_PIT", "PARK"]) and not _route_planner.to_pit_replanned:
			var raw_pit_obs: Variant = state.get("plush_obstacles_live", plush_obstacles)
			var pit_obs: Array = (raw_pit_obs as Array) if (raw_pit_obs is Array) else []
			_rebuild_to_pit_route_for_live_obstacles(_phase, cur_pose, pit_obs)
			_route_planner.to_pit_replanned = true
		if controller_mode == "sensed_recovery" and _phase == "LAP":
			_maybe_replan_sensed(ctrl_pose)
		elif controller_mode == "sensed_recovery" and _phase == "ENTER":
			_maybe_replan_sensed_cw_enter(ctrl_pose)
		cmd = _compute_command(state, ctrl_pose, cur_v_in_s, cur_w_rad_s, cur_lift_m, cur_gate_open, step_dt)
		var watchdog_active := (
			(controller_mode in ["classical", "sensed_recovery"])
			or (pit_align_entry and (_phase in ["TO_PIT", "PARK"]) and (_pit_stage in ["to_corner", "align", "enter"]))
		)
		if step_dt > 0.0 and watchdog_active and (_phase in DRIVE_PHASES):
			var prev_rec := _recovery_phase
			_update_stall_watchdog(state, cur_pose, cmd, step_dt)
			if _phase in ["DONE", "STOPPED"]:
				cmd["v_cmd"] = 0.0
				cmd["w_cmd"] = 0.0
			elif _recovery_phase != prev_rec:
				cmd = _compute_command(state, ctrl_pose, cur_v_in_s, cur_w_rad_s, cur_lift_m, cur_gate_open, step_dt)
		else:
			_watchdog.reset_anchors(cur_pose, _t)
	else:
		_check_human_contact(state, prev_pose)
		if controller_mode == "sensed_recovery" and _phase == "LAP":
			_maybe_replan_sensed(prev_pose)
		elif controller_mode == "sensed_recovery" and _phase == "ENTER":
			_maybe_replan_sensed_cw_enter(prev_pose)
		var ctrl_pose := ekf_pose if controller_mode == "sensed_recovery" else prev_pose
		cmd = _compute_command(state, ctrl_pose, cur_v_in_s, cur_w_rad_s, cur_lift_m, cur_gate_open, step_dt)

		if step_dt > 0.0 and not (_phase in ["DONE", "STOPPED"]):
			_step_internal_kinematics(float(cmd["v_cmd"]), float(cmd["w_cmd"]), float(cmd["lift_target_m"]), float(cmd["gate_target_open"]), step_dt)

		cur_pose = _sim_pose_in
		cur_v_in_s = _sim_v_in_s
		cur_w_rad_s = _sim_w_rad_s
		cur_lift_m = _sim_lift_m
		cur_gate_open = _sim_gate_open

		cam_read = _sample_camera(cur_pose, state, true)
		tof_hits = _sample_tof(cur_pose, plush_obstacles)
		if step_dt > 0.0:
			_run_ekf_step(state, cur_pose, cur_v_in_s, cur_w_rad_s, tof_hits, plush_obstacles, step_dt)
		ekf_pose = _ekf.get_pose_in()
		if contact_aware_lanes and controller_mode == "sensed_recovery":
			if _vmap.prune_ray_cleared(tof_hits) > 0:
				_route_planner.replanned_vehicle_count = mini(_route_planner.replanned_vehicle_count, maxi(0, _vmap.vehicles().size() - 1))
		_vmap.add(tof_hits, ekf_pose)
		_apply_post_motion(state, prev_pose, cur_pose, cur_pose, cur_lift_m, cur_gate_open, cam_read, plush_obstacles, step_dt)
		if _phase in ["DONE", "STOPPED"]:
			cmd["v_cmd"] = 0.0
			cmd["w_cmd"] = 0.0

	var sensed_vehicles := _vmap.vehicles()
	_prev_pose_in = cur_pose
	_last_v_cmd = float(cmd["v_cmd"])
	_last_w_cmd = float(cmd["w_cmd"])
	_last_obs_vec = build_observation({
		"pose_in": cur_pose,
		"v_in_s": cur_v_in_s,
		"w_rad_s": cur_w_rad_s,
	})
	_telemetry_log.record_mission_log_tick(
		step_dt, prev_phase_step, prev_laps_step, _phase, _laps, _exchange_result,
		_t, _odometry_m, _last_white_bits, _sim_w_rad_s, ekf_pose, _band_rings, cur_pose, cam_read, state
	)
	var ekf_errs := _ekf.get_errors(cur_pose, false)
	var planned_pts := PackedVector2Array()
	if not _route_name.is_empty() and _routes.has(_route_name):
		planned_pts = (_routes[_route_name] as RoutePath).pts

	return {
		"v_cmd": float(cmd["v_cmd"]),
		"w_cmd": float(cmd["w_cmd"]),
		"lift_target_m": float(cmd["lift_target_m"]),
		"gate_target_open": float(cmd["gate_target_open"]),
		"phase": _phase,
		"exchange_subphase": _exchange_subphase,
		"score_breakdown": compute_score(),
		"events": _events.duplicate(true),
		"planned_path_in": planned_pts,
		"ekf_pose_in": ekf_pose,
		"ekf_errors": ekf_errs,
		"tof_hits": tof_hits,
		"sensed_vehicles": sensed_vehicles,
		"camera_read": cam_read,
		"human_abort": _human_abort,
		"stop_reason": _stop_reason,
		"stall_recoveries": _stall_recoveries,
		"recovery_phase": _recovery_phase,
		"line_violations": _line_violations,
		"laps": _laps,
		"assigned_box": _resolved_box,
		"pose_in": cur_pose,
		"odometry_m": _odometry_m,
		"band_crossings": _band_crossings.duplicate(true),
		"clearance_margins": get_clearance_margins(),
	}


func _check_stop_conditions(state: Dictionary) -> void:
	if _phase in ["DONE", "STOPPED"]:
		return
	if bool(state.get("estop", false)):
		_enter_stopped("estop")
	elif _t0 >= 0.0 and (_t - _t0) >= AUTO_STOP_S:
		_enter_stopped("auto_stop")
	elif _t >= HARD_CAP_S:
		_enter_stopped("hard_cap")


func _check_human_contact(state: Dictionary, pose_in: Vector3) -> void:
	if _phase in ["DONE", "STOPPED"]:
		return
	var human_hit := bool(state.get("human_contact", false))
	if not human_hit and _layout != null:
		var robot_poly := _get_robot_footprint(pose_in)
		for h in _layout.get_human_discs():
			var d := SensorSuite.circle_polygon_distance(
				float(h["cx_in"]),
				float(h["cy_in"]),
				float(h.get("radius_in", 5.0)),
				robot_poly
			)
			if d < 0.0:
				human_hit = true
				break
	if human_hit:
		_human_abort = true
		_events["human_abort"] = _t
		_enter_stopped("human_contact")


func _sample_camera(pose_in: Vector3, state: Dictionary, record_votes: bool) -> Dictionary:
	var tag_pose := _layout.get_tag_pose_in() if _layout != null else Vector2(28.0, 39.0)
	var flag_pose := _layout.get_flag_pose_in() if _layout != null else Vector2(30.0, 39.0)
	var true_box := _world.assigned_box if _world != null else 1
	var flag_input_up := bool(state.get("flag_up", _t > 0.6))
	var cam_read := SensorSuite.read_camera(pose_in, tag_pose, true_box, flag_pose, flag_input_up)
	if record_votes and bool(cam_read.get("tag_visible", false)) and _phase in ["WAIT_START", "SWITCH_HOLD", "ENTER", "LAP"]:
		var tid := int(cam_read.get("tag_id", 0))
		if tid >= 1 and tid <= 3:
			_tag_votes[tid] = int(_tag_votes.get(tid, 0)) + 1
	return cam_read


func _sample_tof(pose_in: Vector3, plush_obstacles: Array) -> Array[Dictionary]:
	var suite_id := _cfg.sensor_suite_id if _cfg != null else "tof_5ray_plus_cam"
	var hw_active := (not _hw_noise.is_empty()) and (not bool(_hw_noise.get("is_nominal", true)))
	if hw_active:
		return SensorSuite.scan_tof(
			pose_in,
			_world,
			plush_obstacles,
			suite_id,
			_sensor_rng,
			float(_hw_noise.get("tof_noise_in", SensorSuite.TOF_NOISE_IN)),
			float(_hw_noise.get("tof_dropout", SensorSuite.TOF_DROPOUT))
		)
	var scan_rng := _sensor_rng if _sensor_noise_enabled else null
	return SensorSuite.scan_tof(pose_in, _world, plush_obstacles, suite_id, scan_rng)


func _run_ekf_step(
	state: Dictionary,
	pose_in: Vector3,
	v_in_s: float,
	w_rad_s: float,
	tof_hits: Array[Dictionary],
	plush_obstacles: Array,
	dt: float
) -> void:
	var enc_delta := Vector2.ZERO
	if state.has("encoder_delta") and (state["encoder_delta"] is Vector2):
		enc_delta = state["encoder_delta"]
	else:
		enc_delta = _compute_encoder_delta(v_in_s, w_rad_s, dt)
	var gyro_val := float(state.get("gyro_rad_s", w_rad_s))
	if not _hw_noise.is_empty() and not bool(_hw_noise.get("is_nominal", true)):
		enc_delta = Vector2(
			enc_delta.x * float(_hw_noise.get("enc_scale_left", 1.0)),
			enc_delta.y * float(_hw_noise.get("enc_scale_right", 1.0))
		)
		var g_bias := float(_hw_noise.get("gyro_bias_rad_s", 0.0))
		var g_std := float(_hw_noise.get("gyro_noise_rad_s", 0.0))
		gyro_val += g_bias + (_sensor_rng.randfn(0.0, g_std) if g_std > 0.0 else 0.0)
	_ekf.predict(enc_delta, gyro_val, dt)
	_telemetry_log.accumulate_ekf_imu(enc_delta, gyro_val)
	if state.has("plush_obstacles_live") and (bool(state.get("wall_contact", false)) or bool(state.get("vehicle_contact", false))):
		_ekf.inflate_contact_uncertainty(dt)
	if enc_delta == Vector2.ZERO:
		_ekf.update_stillness(gyro_val)
	_update_ekf_lines(pose_in)
	_update_ekf_ranges(pose_in, tof_hits, plush_obstacles)


func _apply_post_motion(
	state: Dictionary,
	prev_pose: Vector3,
	cur_pose: Vector3,
	nav_pose: Vector3,
	cur_lift_m: float,
	cur_gate_open: float,
	cam_read: Dictionary,
	plush_obstacles: Array,
	dt: float
) -> void:
	_check_human_contact(state, cur_pose)

	if _world != null and SensorSuite.detect_lap_line(cur_pose, prev_pose, _world):
		var cb_low := Vector2(1.0, 16.0)
		if _world.checker_band_in.has("low_y"):
			cb_low = _world.checker_band_in["low_y"]
		var opening := "low" if (cur_pose.y >= cb_low.x and cur_pose.y <= cb_low.y) else "high"
		_band_crossings.append({"t": snappedf(_t, 0.001), "phase": _phase, "opening": opening})
		if _phase == "EXIT_PIT" and not _events.has("finish_line"):
			_events["finish_line"] = _t

	if _world != null and _world.lane_rule == "enforced" and not (_phase in ["DONE", "STOPPED"]):
		_check_straightaway_line_violation(prev_pose, cur_pose)

	if dt > 0.0:
		var step_dist_in := Vector2(cur_pose.x - prev_pose.x, cur_pose.y - prev_pose.y).length()
		_odometry_m += step_dist_in * RobotConfig.IN_TO_M
		_contact_cooldown_s = maxf(0.0, _contact_cooldown_s - dt)

	if not (_phase in ["DONE", "STOPPED", "WAIT_START", "SWITCH_HOLD"]):
		var robot_poly := _get_robot_footprint(cur_pose)
		_record_wall_and_vehicle_contacts(state, robot_poly, plush_obstacles)
		_update_clearance_margins(robot_poly, plush_obstacles)

	_update_physical_tires(state, cur_pose)

	if not (_phase in ["DONE", "STOPPED"]):
		_route_planner.advance_route_for_pose(nav_pose)
		_update_supervisor_and_exchange(state, cur_pose, cur_lift_m, cur_gate_open, cam_read, dt)


func build_observation(state: Dictionary) -> Array[float]:
	var pose_in: Vector3 = state.get("pose_in", _sim_pose_in)
	var v_in_s := _sim_v_in_s
	if state.has("v_in_s") and _is_finite_number(state["v_in_s"]):
		v_in_s = float(state["v_in_s"])
	elif state.has("v_m_s") and _is_finite_number(state["v_m_s"]):
		v_in_s = float(state["v_m_s"]) * RobotConfig.M_TO_IN
	var w_rad_s := float(state.get("w_rad_s", _sim_w_rad_s))

	var tx := pose_in.x
	var ty := pose_in.y
	var remaining := 0.0
	if not _route_name.is_empty() and _routes.has(_route_name):
		var target_info := _route_planner.target_for_pose(pose_in)
		var tp: Vector2 = target_info["point"]
		tx = tp.x
		ty = tp.y
		remaining = float(target_info["remaining"])

	var c := cos(-pose_in.z)
	var s := sin(-pose_in.z)
	var rx := tx - pose_in.x
	var ry := ty - pose_in.y
	var lx := c * rx - s * ry
	var ly := s * rx + c * ry

	var nearest := 96.0
	var obstacles: Array = _layout.get_plush_obstacles() if _layout != null else []
	if not obstacles.is_empty():
		nearest = INF
		for v in obstacles:
			var d := Vector2(float(v["cx_in"]) - pose_in.x, float(v["cy_in"]) - pose_in.y).length()
			if d < nearest:
				nearest = d

	var phase_idx := PHASE_ORDER.find(_phase)
	if phase_idx < 0:
		phase_idx = 0

	var v_denom := maxf(1e-6, _v_max_in_s)
	var w_denom := maxf(1e-6, _w_max_rad_s)
	var obs: Array[float] = [
		pose_in.x / 96.0,
		pose_in.y / 48.0,
		sin(pose_in.z),
		cos(pose_in.z),
		v_in_s / v_denom,
		w_rad_s / w_denom,
		lx / 10.0,
		ly / 10.0,
		atan2(ly, lx) / PI,
		minf(1.0, remaining / 200.0),
		float(phase_idx) / 9.0,
		float(_laps) / 3.0,
		float(_resolved_box) / 3.0,
		1.0 if _flag_servo_up else 0.0,
		_t / 180.0,
		minf(1.0, nearest / 48.0),
		_speed_scale,
		1.0 if _contact_cooldown_s > 0.0 else 0.0,
	]
	return obs


func compute_score() -> Dictionary:
	return _telemetry_log.compute_score({
		"green_start": _green_start,
		"early_start": _early_start,
		"entered": _entered,
		"laps": _laps,
		"finish_s": _finish_s,
		"parked": _parked,
		"park_overlap_frac": _park_overlap_frac,
		"physical_exchange": physical_exchange,
		"red_drop_location": _exchange_sm.red_drop_location,
		"blue_source_location": _exchange_sm.blue_source_location,
		"blue_revoked": _blue_revoked,
		"exchange_result": _exchange_result,
		"wall_contacts": _wall_contacts,
		"pit_wall_contacts": _pit_wall_contacts,
		"vehicle_contacts": _vehicle_contacts,
		"flag_servo_up": _flag_servo_up,
		"line_violations": _line_violations,
		"human_abort": _human_abort,
	})


static func evaluate_gm2_v3_score(params: Dictionary) -> Dictionary:
	return _TelemetryLog.evaluate_gm2_v3_score(params)


func _load_catalog_policies() -> void:
	_rl_single_plush_weights.clear()
	_rl_single_plush_meta.clear()
	_rl_compact_8_5_weights.clear()
	_rl_compact_8_5_meta.clear()
	_rl_v2_weights.clear()
	_rl_v3_weights.clear()
	var sp_loaded := _load_bundled_linear_policy(SINGLE_PLUSH_RL_PATH, "rl_single_plush_cem", "Modular CEM (single_plush)")
	if not sp_loaded.is_empty():
		_rl_single_plush_weights = sp_loaded["weights"]
		_rl_single_plush_meta = sp_loaded["meta"]
	var c85_loaded := _load_bundled_linear_policy(COMPACT_8_5_RL_PATH, "rl_compact_8_5_cem", "Modular CEM (Compact 8.5\" Bidir)")
	if not c85_loaded.is_empty():
		_rl_compact_8_5_weights = c85_loaded["weights"]
		_rl_compact_8_5_meta = c85_loaded["meta"]
	if _catalog == null or not _catalog.is_valid():
		return
	var p2 := _catalog.get_policy("rl_v2")
	if p2.has("weights") and (p2["weights"] is Array):
		for w in p2["weights"]:
			_rl_v2_weights.append(float(w))
	var p3 := _catalog.get_policy("rl_v3_primary")
	if p3.has("weights") and (p3["weights"] is Array):
		for w in p3["weights"]:
			_rl_v3_weights.append(float(w))


static func _load_bundled_linear_policy(path: String, fallback_id: String, fallback_label: String) -> Dictionary:
	if not FileAccess.file_exists(path):
		return {}
	var raw_txt := FileAccess.get_file_as_string(path)
	var parsed: Variant = JSON.parse_string(raw_txt)
	if not (parsed is Dictionary):
		return {}
	var d := parsed as Dictionary
	var raw_w: Variant = d.get("weights", [])
	if not (raw_w is Array) or (raw_w as Array).size() != POLICY_WEIGHT_COUNT:
		return {}
	var parsed_w: Array[float] = []
	for wv in (raw_w as Array):
		if not _is_finite_number(wv):
			return {}
		parsed_w.append(float(wv))
	return {
		"weights": parsed_w,
		"meta": {
			"policy_id": str(d.get("policy_id", fallback_id)),
			"label": str(d.get("label", fallback_label)),
			"obstacle_preset": str(d.get("obstacle_preset", "single_plush")),
			"training_world_id": str(d.get("training_world_id", "world-ccw-line-sq-adv-align")),
			"robot_config_sha256": str(d.get("robot_config_sha256", "")),
		},
	}


# Route planner forwarding seams
func _build_routes() -> void:
	_route_planner.build_routes()


func _compute_cw_merge_y(obs_list: Array = []) -> float:
	return _route_planner.compute_cw_merge_y(obs_list)


func _rebuild_lap_route(obs_list: Array) -> void:
	_route_planner.stall_spot_count = _watchdog.stall_spot_count
	_route_planner.rebuild_lap_route(obs_list)


func _rebuild_exit_pit_route_for_live_obstacles(pose_in: Vector3, live_obs: Array) -> void:
	_route_planner.rebuild_exit_pit_route(pose_in, live_obs)


func _rebuild_to_pit_route_for_live_obstacles(phase_name: String, pose_in: Vector3, live_obs: Array) -> void:
	_route_planner.rebuild_to_pit_route(phase_name, pose_in, live_obs)


func _build_spans(side: String, obs_list: Array, x0: float, x1: float, robot_w: float) -> Array:
	return _route_planner.build_spans(side, obs_list, x0, x1, robot_w)


static func _least_contact_lane_y(band: Vector2, poly: PackedVector2Array, robot_w: float, margin: float, flip: bool = false) -> float:
	return _RoutePlanner.least_contact_lane_y(band, poly, robot_w, margin, flip)


static func _profile_straight(
	x0: float,
	x1: float,
	y_start: float,
	spans: Array,
	y_end: float,
	blend_in: float = 8.0,
	min_blend_in: float = 2.0,
	hold_end_dodge: bool = false,
	compact_round: bool = false,
	sensed_scurve_lead_in: float = 0.0
) -> PackedVector2Array:
	return _RoutePlanner.profile_straight(
		x0, x1, y_start, spans, y_end, blend_in, min_blend_in, hold_end_dodge, compact_round, sensed_scurve_lead_in
	)


static func _arc_pts(center: Vector2, a0: float, a1: float) -> PackedVector2Array:
	return _RoutePlanner.arc_pts(center, a0, a1)


static func _arc_pts_r(center: Vector2, a0: float, a1: float, radius: float) -> PackedVector2Array:
	return _RoutePlanner.arc_pts_r(center, a0, a1, radius)


static func _quarter_ellipse_pts(center: Vector2, a0: float, a1: float, rx: float, ry: float) -> PackedVector2Array:
	return _RoutePlanner.quarter_ellipse_pts(center, a0, a1, rx, ry)


static func _choose_arc_radius(center: Vector2, east: bool, obs_list: Array, robot_w: float, allow_tight_east: bool = false) -> float:
	return _RoutePlanner.choose_arc_radius(center, east, obs_list, robot_w, allow_tight_east)


func _set_route_for_phase(p: String) -> void:
	_route_planner.set_route_for_phase(p)


func _pit_corner_and_goal() -> Array:
	return _exchange_sm.pit_corner_and_goal(_phase)


func _target_for_pose(pose_in: Vector3, lookahead: float = 4.0) -> Dictionary:
	return _route_planner.target_for_pose(pose_in, lookahead)


func _maybe_replan_sensed(pose_in: Vector3) -> void:
	_route_planner.maybe_replan_sensed(pose_in, _vmap, _t)


func _maybe_replan_sensed_cw_enter(pose_in: Vector3) -> void:
	_route_planner.maybe_replan_sensed_cw_enter(pose_in, _vmap, _t)


func _update_supervisor_and_exchange(
	state: Dictionary,
	pose_in: Vector3,
	lift_m: float,
	gate_open: float,
	cam_read: Dictionary,
	dt: float
) -> void:
	if _phase in ["DONE", "STOPPED"]:
		return

	var prev_phase := _phase
	if _phase == "WAIT_START":
		if bool(state.get("start_switch", false)):
			_start_match("switch")
			_phase = "SWITCH_HOLD"
		elif bool(cam_read.get("flag_visible", false)):
			var seen_up := bool(cam_read.get("flag_up", false))
			if seen_up and _flag_armed:
				_flag_up_frames += 1
				_flag_up_s += dt
				if _flag_up_frames >= 3 or _flag_up_s >= 0.12:
					_start_match("flag")
					_green_start = true
					_events["green_start"] = _t
					_phase = "ENTER"
			else:
				_flag_up_frames = 0
				_flag_up_s = 0.0
				if not seen_up:
					_flag_down_frames += 1
					_flag_down_s += dt
					if not _flag_armed and (_flag_down_frames >= 10 or _flag_down_s >= 0.45):
						_flag_armed = true
		if controller_mode == "manual_teleop" and _world != null and not _world.start_box_in.is_empty():
			var sb := _world.start_box_in
			var in_start := (
				pose_in.x >= float(sb["x0"]) and pose_in.x <= float(sb["x1"])
				and pose_in.y >= float(sb["y0"]) and pose_in.y <= float(sb["y1"])
			)
			if not in_start and _t0 < 0.0:
				_start_match("early_move")
				_early_start = true
				_events["early_start"] = _t
				_phase = "ENTER"

	elif _phase == "SWITCH_HOLD":
		if _t0 >= 0.0 and (_t - _t0) >= 5.0:
			_phase = "ENTER"

	elif _phase == "ENTER":
		if _route_done or bool(state.get("checker_crossing", false)):
			_entered = true
			_events["entered"] = _t
			_lap_ref_odo_m = _odometry_m
			_phase = "LAP"

	elif _phase == "LAP":
		var need_m := (1.0 - LAP_TOLERANCE) * (_route_planner.lap_length_in * RobotConfig.IN_TO_M)
		var cross := _route_done or (bool(state.get("checker_crossing", false)) and (_odometry_m - _lap_ref_odo_m) >= need_m)
		if cross:
			_laps += 1
			_lap_ref_odo_m = _odometry_m
			_events["lap_%d" % _laps] = _t
			if _laps >= 3:
				_finish_s = (_t - _t0) if _t0 >= 0.0 else _t
				_phase = "PARK"
			elif _laps == 2:
				_flag_servo_up = true
				var has_pickup := _cfg.has_pickup if _cfg != null else true
				if has_pickup:
					_resolve_box()
					_phase = "TO_PIT"
				else:
					_exchange_result = "skipped"
			if _phase == "LAP":
				if contact_aware_lanes and (controller_mode in ["classical", "rl_single_plush_policy", "rl_compact_8_5_policy", "custom_rl_policy"]) and state.has("plush_obstacles_live"):
					_rebuild_lap_route(state["plush_obstacles_live"] as Array)
				elif contact_aware_lanes and controller_mode == "sensed_recovery":
					var cur_sensed := _vmap.vehicles()
					_route_planner.replanned_vehicle_count = cur_sensed.size()
					_rebuild_lap_route(cur_sensed)
				_route_index = 0
				_route_done = false

	elif _phase == "TO_PIT":
		if _route_done or bool(state.get("at_pit_box", false)):
			if not _attempt_exchange or (_cfg != null and not _cfg.has_pickup):
				_exchange_result = "skipped"
				_phase = "EXIT_PIT"
			else:
				_exchange_sm.exchange_attempt = 1
				_align_retries = 0
				_exchange_started_s = _t
				_exchange_subphase = "lower_lift" if physical_exchange else "timed_wait"
				_subphase_t = 0.0
				_exchange_sm.exchange_drop_anchor_in = Vector2(pose_in.x, pose_in.y)
				_phase = "EXCHANGE"

	elif _phase == "EXCHANGE":
		_step_exchange_machine(state, pose_in, lift_m, gate_open, dt)

	elif _phase == "EXIT_PIT":
		if _route_done or bool(state.get("checker_crossing", false)):
			_lap_ref_odo_m = _odometry_m
			if _laps == 2:
				_flag_servo_up = true
			if contact_aware_lanes and (controller_mode in ["classical", "rl_single_plush_policy", "rl_compact_8_5_policy", "custom_rl_policy"]) and state.has("plush_obstacles_live"):
				_rebuild_lap_route(state["plush_obstacles_live"] as Array)
			elif contact_aware_lanes and controller_mode == "sensed_recovery":
				var cur_sensed_exit := _vmap.vehicles()
				_route_planner.replanned_vehicle_count = cur_sensed_exit.size()
				_rebuild_lap_route(cur_sensed_exit)
			_phase = "LAP"

	elif _phase == "PARK":
		var box := _world.get_pit_box(_resolved_box) if _world != null else {"x0": 1.0, "y0": 3.0, "x1": 13.0, "y1": 15.0}
		var robot_poly := _get_robot_footprint(pose_in)
		var overlap := SensorSuite.overlap_fraction(robot_poly, box)
		_park_overlap_frac = overlap
		if pit_align_entry:
			var cg_park := _pit_corner_and_goal()
			var g_park: Vector2 = cg_park[1]
			var park_dist := Vector2(pose_in.x, pose_in.y).distance_to(g_park)
			if (overlap >= 0.75 and park_dist < 3.0) or (overlap >= 0.80 and park_dist < 4.8):
				_parked = true
				_events["parked"] = _t
				_phase = "DONE"
		if _phase == "PARK":
			if _route_done or bool(state.get("in_assigned_box", false)):
				_parked = (overlap >= 0.75) or bool(state.get("in_assigned_box", false))
				if _parked:
					_events["parked"] = _t
					_phase = "DONE"

	if _phase != prev_phase or _route_name.is_empty():
		_set_route_for_phase(_phase)


func _step_exchange_machine(state: Dictionary, pose_in: Vector3, lift_m: float, gate_open: float, dt: float) -> void:
	var ctx := {
		"state": state,
		"sensed_pose_in": pose_in,
		"true_pose_in": pose_in,
		"pose_in": pose_in,
		"lift_m": lift_m,
		"gate_open": gate_open,
		"t_s": _t,
		"sim_v_in_s": _sim_v_in_s,
		"phase": _phase,
		"resolved_box": _resolved_box,
		"cam_read": {},
		"tine_touch": bool(state.get("tine_touch", false)),
		"gate_touch": bool(state.get("gate_touch", false)),
		"oracle_free": false,
	}
	var res := _exchange_sm.step_exchange_machine(ctx, dt)
	var evs: Dictionary = res.get("events", {}) as Dictionary
	for k in evs.keys():
		_events[k] = evs[k]
	var next_p := str(res.get("next_phase", _phase))
	if next_p != _phase:
		_phase = next_p


func _compute_command(
	state: Dictionary,
	pose_in: Vector3,
	_cur_v_in_s: float,
	_cur_w_rad_s: float,
	_lift_m: float,
	_gate_open: float,
	_dt: float
) -> Dictionary:
	var has_pickup_cfg := _cfg == null or _cfg.has_pickup
	var lift_target_m := 0.045 if (_red_tire_carried or _blue_tire_carried or (_phase == "PARK" and has_pickup_cfg)) else 0.0
	var gate_target_open := 0.0

	if _phase in ["DONE", "STOPPED"]:
		return {
			"v_cmd": 0.0,
			"w_cmd": 0.0,
			"lift_target_m": lift_target_m,
			"gate_target_open": gate_target_open,
		}

	if controller_mode == "manual_teleop":
		var mv := clampf(float(state.get("manual_v", 0.0)), -1.0, 1.0)
		var mw := clampf(float(state.get("manual_w", 0.0)), -1.0, 1.0)
		var ml := float(state.get("manual_lift_target_m", lift_target_m))
		var mg := clampf(float(state.get("manual_gate_open", gate_target_open)), 0.0, 1.0)
		return {
			"v_cmd": mv,
			"w_cmd": mw,
			"lift_target_m": ml,
			"gate_target_open": mg,
		}

	if _phase in ["WAIT_START", "SWITCH_HOLD"]:
		return {
			"v_cmd": 0.0,
			"w_cmd": 0.0,
			"lift_target_m": lift_target_m,
			"gate_target_open": gate_target_open,
		}

	if _phase == "EXCHANGE":
		if not physical_exchange:
			return {
				"v_cmd": 0.0,
				"w_cmd": 0.0,
				"lift_target_m": lift_target_m,
				"gate_target_open": 0.0,
			}
		return _exchange_subphase_command(state, pose_in)

	if not _recovery_phase.is_empty():
		var tp_rec: Vector2 = _target_for_pose(pose_in, 4.0)["point"]
		return _watchdog.get_recovery_command(pose_in, tp_rec, lift_target_m, gate_target_open)

	if pit_align_entry and (_phase in ["TO_PIT", "PARK"]) and not _route_done and not _pit_stage.is_empty():
		var pc := _pit_entry_command(pose_in, lift_target_m, gate_target_open)
		if not pc.is_empty():
			return pc

	if pit_align_entry and physical_exchange and _phase == "EXIT_PIT" and not _route_done and not _exit_pit_cleared_rails:
		var need_box1_lift := (_resolved_box == 1) and (pose_in.y < 8.55) and (pose_in.x < 20.5)
		if (pose_in.x >= 15.0 and not need_box1_lift) or cos(pose_in.z) >= -0.5:
			_exit_pit_cleared_rails = true
		else:
			var target_rev_yaw := (-PI + deg_to_rad(18.0)) if (need_box1_lift and pose_in.x >= 14.0) else PI
			var rev_err := SensorSuite.wrap_angle(target_rev_yaw - pose_in.z)
			return {
				"v_cmd": -0.35,
				"w_cmd": clampf(1.5 * rev_err, -0.45, 0.45),
				"lift_target_m": lift_target_m,
				"gate_target_open": gate_target_open,
			}

	if controller_mode in ["rl_single_plush_policy", "rl_compact_8_5_policy", "rl_v2_policy", "rl_v3_primary_policy", "custom_rl_policy"]:
		var weights := _active_policy_weights()
		if controller_mode == "custom_rl_policy" and _custom_policy_arch == "mlp" and _custom_policy_hidden_dim >= MLP_HIDDEN_MIN and weights.size() == _custom_policy_hidden_dim * (OBS_LEN + 3) + 2:
			var obs_m := build_observation(state)
			var act_m := _eval_mlp_policy(weights, obs_m, _custom_policy_hidden_dim)
			return {
				"v_cmd": float(act_m.x),
				"w_cmd": float(act_m.y),
				"lift_target_m": lift_target_m,
				"gate_target_open": gate_target_open,
			}
		if weights.size() == POLICY_WEIGHT_COUNT:
			var obs := build_observation(state)
			var act := _eval_linear_policy(weights, obs)
			return {
				"v_cmd": float(act.x),
				"w_cmd": float(act.y),
				"lift_target_m": lift_target_m,
				"gate_target_open": gate_target_open,
			}
		return {
			"v_cmd": 0.0,
			"w_cmd": 0.0,
			"lift_target_m": lift_target_m,
			"gate_target_open": gate_target_open,
		}

	if _route_name.is_empty() or _route_done or not _routes.has(_route_name):
		return {
			"v_cmd": 0.0,
			"w_cmd": 0.0,
			"lift_target_m": lift_target_m,
			"gate_target_open": gate_target_open,
		}

	var r: RoutePath = _routes[_route_name]
	if r.pts.is_empty():
		return {
			"v_cmd": 0.0,
			"w_cmd": 0.0,
			"lift_target_m": lift_target_m,
			"gate_target_open": gate_target_open,
		}

	var target_info := _target_for_pose(pose_in, 4.0)
	var tp: Vector2 = target_info["point"]
	var remaining := maxf(
		float(target_info["remaining"]),
		Vector2(pose_in.x, pose_in.y).distance_to(r.pts[r.pts.size() - 1])
	)
	var alpha := SensorSuite.wrap_angle(atan2(tp.y - pose_in.y, tp.x - pose_in.x) - pose_in.z)
	var v := _cruise_in_s * _speed_scale
	v = minf(v, sqrt(2.0 * _a_max_in_s2 * 0.5 * maxf(0.0, remaining)) + 0.5)

	var s0 := r.s[clampi(_route_index, 0, r.s.size() - 1)]
	var a0 := r.at(s0)
	var a1 := r.at(s0 + 2.5)
	var a2 := r.at(s0 + 5.0)
	var turn := absf(SensorSuite.wrap_angle(atan2(a2.y - a1.y, a2.x - a1.x) - atan2(a1.y - a0.y, a1.x - a0.x)))
	if turn > 0.45 or absf(alpha) > deg_to_rad(30.0):
		v = minf(v, 0.4 * _cruise_in_s)
	elif contact_aware_lanes and _phase == "LAP" and (turn > 0.20 or absf(alpha) > deg_to_rad(15.0)):
		v = minf(v, 0.65 * _cruise_in_s)
	if _contact_cooldown_s > 0.0:
		v *= 0.5
	if absf(alpha) > deg_to_rad(60.0):
		return {
			"v_cmd": 0.0,
			"w_cmd": 1.0 if alpha >= 0.0 else -1.0,
			"lift_target_m": lift_target_m,
			"gate_target_open": gate_target_open,
		}
	var w := 2.0 * v * sin(alpha) / 4.0
	return {
		"v_cmd": maxf(MIN_DRIVE_CMD, clampf(v / maxf(1e-6, _v_max_in_s), -1.0, 1.0)),
		"w_cmd": clampf(w / maxf(1e-6, _w_max_rad_s), -1.0, 1.0),
		"lift_target_m": lift_target_m,
		"gate_target_open": gate_target_open,
	}


func _drive_to_pit_corner(pose_in: Vector3, c_pt: Vector2, lift: float, gate: float) -> Dictionary:
	return _exchange_sm.drive_to_pit_corner(pose_in, c_pt, lift, gate)


func _pit_entry_command(pose_in: Vector3, lift: float, gate: float) -> Dictionary:
	var res := _exchange_sm.pit_entry_command(pose_in, lift, gate, _phase, _pit_stage)
	_pit_stage = str(res.get("pit_stage", _pit_stage))
	if bool(res.get("route_done", false)):
		_route_done = true
	return res.get("cmd", {}) as Dictionary


func _update_stall_watchdog(state: Dictionary, pose_in: Vector3, cmd: Dictionary, dt: float) -> void:
	var target_pt: Vector2 = _target_for_pose(pose_in, 4.0)["point"]
	var ctx := {
		"pose_in": pose_in,
		"odometry_pose_in": pose_in,
		"phase": _phase,
		"t_s": _t,
		"has_live_obs": state.has("plush_obstacles_live"),
		"active_obstacles": state.get("plush_obstacles_live", []),
		"target_pt": target_pt,
		"pit_align_entry": pit_align_entry,
	}
	if pit_align_entry and (_phase in ["TO_PIT", "PARK"]):
		var cg := _pit_corner_and_goal()
		ctx["pit_corner_pt"] = cg[0] as Vector2
	var res := _watchdog.update_stall_watchdog(ctx, cmd, dt)
	_route_planner.stall_spot_count = _watchdog.stall_spot_count
	var ev_key := str(res.get("event_key", ""))
	if not ev_key.is_empty():
		_events[ev_key] = float(res.get("event_t", _t))
	if str(res.get("stop_reason", "")) == "stuck":
		_enter_stopped("stuck")
		return
	var new_ps := str(res.get("new_pit_stage", ""))
	if not new_ps.is_empty():
		_pit_stage = new_ps
	if bool(res.get("triggered_stall", false)):
		_handle_stall_replan(state, pose_in, res.get("nearest_obs", {}) as Dictionary, float(res.get("nearest_dist", 14.0)))


func _handle_stall_replan(state: Dictionary, pose_in: Vector3, nearest_obs: Dictionary, nearest_dist: float) -> void:
	if _phase == "LAP" and state.has("plush_obstacles_live"):
		var raw_live: Variant = state["plush_obstacles_live"]
		var live_obs: Array = (raw_live as Array) if (raw_live is Array) else []
		_route_planner.stall_spot_count = _watchdog.stall_spot_count
		_route_planner.replan_lap_after_stall(pose_in, live_obs, nearest_obs, nearest_dist, _vmap)
	elif _phase == "EXIT_PIT" and (contact_aware_lanes or pit_align_entry) and state.has("plush_obstacles_live"):
		var raw_exit_live: Variant = state["plush_obstacles_live"]
		var exit_live: Array = (raw_exit_live as Array) if (raw_exit_live is Array) else []
		_rebuild_exit_pit_route_for_live_obstacles(pose_in, exit_live)
	elif (_phase in ["TO_PIT", "PARK"]) and (contact_aware_lanes or pit_align_entry) and state.has("plush_obstacles_live"):
		var raw_pit_live: Variant = state["plush_obstacles_live"]
		var pit_live: Array = (raw_pit_live as Array) if (raw_pit_live is Array) else []
		_rebuild_to_pit_route_for_live_obstacles(_phase, pose_in, pit_live)


func _exchange_subphase_command(state: Dictionary, pose_in: Vector3) -> Dictionary:
	return _exchange_sm.exchange_subphase_command({
		"state": state,
		"pose_in": pose_in,
		"sensed_pose_in": pose_in,
		"resolved_box": _resolved_box,
	})


func _active_policy_weights() -> Array[float]:
	if controller_mode == "rl_single_plush_policy":
		return _rl_single_plush_weights
	if controller_mode == "rl_compact_8_5_policy":
		return _rl_compact_8_5_weights
	if controller_mode == "rl_v2_policy":
		return _rl_v2_weights
	if controller_mode == "rl_v3_primary_policy":
		return _rl_v3_weights
	if controller_mode == "custom_rl_policy":
		return _custom_policy_weights
	return []


static func _eval_linear_policy(weights: Array[float], obs: Array[float]) -> Vector2:
	var z_v := float(weights[OBS_LEN])
	var z_w := float(weights[2 * OBS_LEN + 1])
	for i in range(OBS_LEN):
		var o := float(obs[i])
		z_v += float(weights[i]) * o
		z_w += float(weights[OBS_LEN + 1 + i]) * o
	return Vector2(tanh(z_v), tanh(z_w))


static func _eval_mlp_policy(weights: Array[float], obs: Array[float], hidden_dim: int) -> Vector2:
	var w1_len := hidden_dim * OBS_LEN
	var b1_off := w1_len
	var w2_off := b1_off + hidden_dim
	var b2_off := w2_off + 2 * hidden_dim
	var z_v := float(weights[b2_off])
	var z_w := float(weights[b2_off + 1])
	for h in range(hidden_dim):
		var acc := float(weights[b1_off + h])
		var row := h * OBS_LEN
		for i in range(OBS_LEN):
			acc += float(weights[row + i]) * float(obs[i])
		var act_h := tanh(acc)
		z_v += float(weights[w2_off + h]) * act_h
		z_w += float(weights[w2_off + hidden_dim + h]) * act_h
	return Vector2(tanh(z_v), tanh(z_w))


func _step_internal_kinematics(v_cmd: float, w_cmd: float, lift_target_m: float, gate_target_open: float, dt: float) -> void:
	var tv := clampf(v_cmd, -1.0, 1.0) * _v_max_in_s
	var tw := clampf(w_cmd, -1.0, 1.0) * _w_max_rad_s
	_sim_v_in_s += clampf(tv - _sim_v_in_s, -_a_max_in_s2 * dt, _a_max_in_s2 * dt)
	_sim_w_rad_s += clampf(tw - _sim_w_rad_s, -_alpha_max_rad_s2 * dt, _alpha_max_rad_s2 * dt)
	var th_mid := _sim_pose_in.z + 0.5 * _sim_w_rad_s * dt
	_sim_pose_in.x += _sim_v_in_s * cos(th_mid) * dt
	_sim_pose_in.y += _sim_v_in_s * sin(th_mid) * dt
	_sim_pose_in.z = SensorSuite.wrap_angle(_sim_pose_in.z + _sim_w_rad_s * dt)
	_sim_lift_m = move_toward(_sim_lift_m, lift_target_m, 0.12 * dt)
	_sim_gate_open = move_toward(_sim_gate_open, gate_target_open, 3.0 * dt)


func _start_match(kind: String) -> void:
	_t0 = _t
	_start_kind = kind
	_resolve_box()


func _resolve_box() -> void:
	if _box_source == "tag":
		return
	var best_id := 0
	var best_votes := 0
	var runner_up := 0
	for tid in _tag_votes.keys():
		var v := int(_tag_votes[tid])
		if v > best_votes:
			runner_up = best_votes
			best_votes = v
			best_id = int(tid)
		elif v > runner_up:
			runner_up = v
	if best_votes >= 3 and best_votes > runner_up and best_id in [1, 2, 3]:
		_resolved_box = best_id
		_box_source = "tag"
	elif _box_source.is_empty():
		if controller_mode == "sensed_recovery":
			_resolved_box = 2
		else:
			_resolved_box = _world.assigned_box if _world != null else 2
		_box_source = "fallback"


func _enter_stopped(reason: String) -> void:
	_stop_reason = reason
	_phase = "STOPPED"
	_events["stopped_%s" % reason] = _t


func _get_robot_footprint(pose_in: Vector3) -> PackedVector2Array:
	var shape := _cfg.chassis_shape if _cfg != null else "square"
	var w := _cfg.chassis_width_in if _cfg != null else 10.0
	var l := _cfg.chassis_length_in if _cfg != null else 10.0
	return SensorSuite.robot_footprint(pose_in, shape, w, l)


func _record_wall_and_vehicle_contacts(state: Dictionary, robot_poly: PackedVector2Array, plush_obstacles: Array) -> void:
	if _laps >= 3 or _phase in ["WAIT_START", "SWITCH_HOLD", "PARK", "DONE", "STOPPED"]:
		return
	var lap_idx := clampi(_laps, 0, 2)
	var wall_hit := bool(state.get("wall_contact", false))
	var pit_wall_hit := bool(state.get("pit_wall_contact", false))
	if not state.has("wall_contact") and _world != null:
		var poly_max_x := -INF
		for p in robot_poly:
			poly_max_x = maxf(poly_max_x, p.x)
		for b in _world.barriers_in:
			if SensorSuite.polygon_separation(robot_poly, SensorSuite.barrier_to_polygon(b)) < 0.0:
				var b_kind := str(b.get("kind", "wall"))
				var bx0 := float(b.get("x0", 0.0))
				var bx1 := float(b.get("x1", 96.0))
				if b_kind == "wall" and bx1 <= 28.5:
					pit_wall_hit = true
				elif b_kind == "wall" and bx0 < 28.0 and bx1 > 28.0 and poly_max_x <= 28.0:
					pit_wall_hit = true
				else:
					wall_hit = true
	if wall_hit:
		_wall_contacts[lap_idx] += 1
	if pit_wall_hit:
		_pit_wall_contacts[lap_idx] += 1

	var veh_hit := bool(state.get("vehicle_contact", false))
	if not state.has("vehicle_contact"):
		for obs in plush_obstacles:
			if SensorSuite.polygon_separation(robot_poly, SensorSuite.obstacle_to_polygon(obs)) < 0.0:
				veh_hit = true
				break
	if veh_hit:
		_vehicle_contacts[lap_idx] += 1
		_contact_cooldown_s = 1.5


func get_clearance_margins() -> Dictionary:
	return _telemetry_log.get_clearance_margins()


func _update_clearance_margins(robot_poly: PackedVector2Array, plush_obstacles: Array) -> void:
	_telemetry_log.update_clearance_margins(robot_poly, plush_obstacles, _world, _phase)


static func _closest_point_on_segment(p: Vector2, a: Vector2, b: Vector2) -> Vector2:
	return _TelemetryLog.closest_point_on_segment(p, a, b)


static func _closest_points_polygons(poly_a: PackedVector2Array, poly_b: PackedVector2Array) -> Dictionary:
	return _TelemetryLog.closest_points_polygons(poly_a, poly_b)


func _update_physical_tires(state: Dictionary, pose_in: Vector3) -> void:
	_exchange_sm.update_physical_tires(state, pose_in, _laps, _t, _events)


func _evaluate_red_drop_credit(pos_in: Vector2, state: Dictionary) -> void:
	_exchange_sm.evaluate_red_drop_credit(pos_in, state)


func _pit_box_at_point(pos_in: Vector2) -> int:
	return _exchange_sm.pit_box_at_point(pos_in)


func _check_straightaway_line_violation(prev_pose: Vector3, cur_pose: Vector3) -> void:
	var outer: PackedVector2Array = _band_rings.get("outer", PackedVector2Array())
	var inner: PackedVector2Array = _band_rings.get("inner", PackedVector2Array())
	var on_straight := (cur_pose.x >= 44.0 and cur_pose.x <= 80.0) or (prev_pose.x >= 44.0 and prev_pose.x <= 80.0)
	if not on_straight:
		_was_on_straight_white = false
		return

	var now_white := false
	if not outer.is_empty() and not inner.is_empty():
		now_white = SensorSuite.band_white(Vector2(cur_pose.x, cur_pose.y), outer, inner)

	var crossed_segment := false
	var bands: Array[float] = [11.98, 36.02]
	for band_y in bands:
		var dy0 := prev_pose.y - band_y
		var dy1 := cur_pose.y - band_y
		if (dy0 < 0.0 and dy1 > 0.0) or (dy0 > 0.0 and dy1 < 0.0):
			var t_hit := absf(dy0) / maxf(1e-9, absf(dy0) + absf(dy1))
			var x_hit := lerpf(prev_pose.x, cur_pose.x, t_hit)
			if x_hit >= 44.0 and x_hit <= 80.0:
				crossed_segment = true
				break

	if (crossed_segment or now_white) and not _was_on_straight_white:
		_line_violations += 1
		_events["line_violation_%d" % _line_violations] = _t

	_was_on_straight_white = now_white


func _compute_encoder_delta(v_in_s: float, w_rad_s: float, dt: float) -> Vector2:
	var track_in := 202.0 / 25.4
	var wr_in := 40.0 / 25.4
	var cpr := 1120.0
	if _cfg != null:
		track_in = _cfg.track_mm * 0.001 * RobotConfig.M_TO_IN
		wr_in = (_cfg.wheel_diameter_mm * 0.5) * 0.001 * RobotConfig.M_TO_IN
		cpr = maxf(1.0, float(_cfg.motor_output_cpr) * 0.25)
	_sim_wheel_travel_in.x += (v_in_s - 0.5 * track_in * w_rad_s) * dt
	_sim_wheel_travel_in.y += (v_in_s + 0.5 * track_in * w_rad_s) * dt
	var cnt_l := int(floor(_sim_wheel_travel_in.x / (TAU * wr_in) * cpr))
	var cnt_r := int(floor(_sim_wheel_travel_in.y / (TAU * wr_in) * cpr))
	var delta := Vector2(cnt_l - _sim_enc_counts.x, cnt_r - _sim_enc_counts.y)
	_sim_enc_counts = Vector2i(cnt_l, cnt_r)
	return delta


func _update_ekf_lines(pose_in: Vector3) -> void:
	var outer: PackedVector2Array = _band_rings.get("outer", PackedVector2Array())
	var inner: PackedVector2Array = _band_rings.get("inner", PackedVector2Array())
	if outer.is_empty() or inner.is_empty():
		return
	var bits := SensorSuite.reflectance_read(pose_in, outer, inner)
	if _has_prev_white:
		for k in range(bits.size()):
			if bits[k] != _last_white_bits[k]:
				_ekf.update_line_crossing(SensorSuite.REFLECTANCE_OFFSETS[k], bits[k], outer, inner)
	_last_white_bits = bits
	_has_prev_white = true


func _update_ekf_ranges(pose_in: Vector3, tof_hits: Array[Dictionary], plush_obstacles: Array = []) -> void:
	if _cfg != null and _cfg.tof_ray_count <= 0:
		return
	if _world == null:
		return
	var barriers_polys := SensorSuite.barriers_to_polygons(_world.barriers_in)
	var sensed_polys: Array[PackedVector2Array] = []
	var filter_sensed_occlusion := contact_aware_lanes and controller_mode == "sensed_recovery" and _vmap != null
	if filter_sensed_occlusion:
		sensed_polys = SensorSuite.obstacles_to_polygons(_vmap.vehicles())
	var ekf_pose_cur := _ekf.get_pose_in()

	for h in tof_hits:
		if bool(h.get("dropped", false)):
			continue
		var r := float(h.get("range_in", -1.0))
		if r < 0.0:
			continue
		var orig_local: Vector2 = h["origin_local_in"]
		var ang_local := float(h["angle_local_rad"])
		if filter_sensed_occlusion and not sensed_polys.is_empty():
			var ro_w := SensorSuite.to_world(ekf_pose_cur, orig_local)
			var ra_w := ekf_pose_cur.z + ang_local
			var d_sensed := SensorSuite.ray_cast_polygons(ro_w, ra_w, sensed_polys, SensorSuite.MAX_RANGE_IN)
			var d_wall := SensorSuite.ray_cast_polygons(ro_w, ra_w, barriers_polys, SensorSuite.MAX_RANGE_IN)
			if d_sensed >= 0.0 and d_wall >= 0.0 and d_sensed < d_wall - 1.5 and d_sensed <= r + 2.5:
				continue
		_ekf.update_range_wall(
			orig_local,
			ang_local,
			r,
			_world.barriers_in
		)
	var eff_obs: Array = plush_obstacles if not plush_obstacles.is_empty() else (_layout.get_plush_obstacles() if _layout != null else [])
	var obs_polys := SensorSuite.obstacles_to_polygons(eff_obs)
	var all_polys: Array[PackedVector2Array] = []
	all_polys.append_array(barriers_polys)
	all_polys.append_array(obs_polys)
	var wall_tof_sample: Array = []
	for wr in SensorSuite.EKF_WALL_RAYS:
		var local_orig := Vector2(float(wr["forward_in"]), float(wr["lateral_in"]))
		var ang_local := float(wr["angle_rad"])
		var world_orig := SensorSuite.to_world(pose_in, local_orig)
		var d := SensorSuite.ray_cast_polygons(world_orig, pose_in.z + ang_local, all_polys, SensorSuite.MAX_RANGE_IN)
		wall_tof_sample.append(snappedf(d, 0.001) if d >= 0.0 else null)
		if d >= 0.0:
			if filter_sensed_occlusion and not sensed_polys.is_empty():
				var ro_ww := SensorSuite.to_world(ekf_pose_cur, local_orig)
				var ra_ww := ekf_pose_cur.z + ang_local
				var d_sensed_w := SensorSuite.ray_cast_polygons(ro_ww, ra_ww, sensed_polys, SensorSuite.MAX_RANGE_IN)
				var d_wall_w := SensorSuite.ray_cast_polygons(ro_ww, ra_ww, barriers_polys, SensorSuite.MAX_RANGE_IN)
				if d_sensed_w >= 0.0 and d_wall_w >= 0.0 and d_sensed_w < d_wall_w - 1.5 and d_sensed_w <= d + 2.5:
					continue
			_ekf.update_range_wall(local_orig, ang_local, d, _world.barriers_in)
	_mlog_last_wall_tof = wall_tof_sample


func get_mission_log_count() -> int:
	return _telemetry_log.get_mission_log_count()


func export_mission_log_jsonl() -> String:
	return _telemetry_log.export_jsonl(_sim_pose_in, preset_id, _route_planner.lap_length_in)


static func _is_finite_number(val: Variant) -> bool:
	var t := typeof(val)
	if t != TYPE_FLOAT and t != TYPE_INT:
		return false
	return is_finite(float(val))
