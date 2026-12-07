class_name MissionController
extends RefCounted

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


var _catalog: ArenaCatalog = null
var _world: RulesetWorld = null
var _cfg: RobotConfig = null
var _layout: ArenaLayoutModel = null

var controller_mode: String = "classical"
var physical_exchange: bool = true
var contact_aware_lanes: bool = false
var pit_align_entry: bool = false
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

var _routes: Dictionary = {}
var _lap_length_in: float = 160.0
var _route_name: String = ""
var _route_index: int = 0
var _route_done: bool = false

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
var _resolved_box: int = 1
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

var _exchange_started_s: float = -1.0
var _exchange_attempt: int = 0
var _align_retries: int = 0
var _exchange_result: String = ""
var _exchange_success_sim: bool = true
var _exchange_subphase: String = "none"
var _subphase_t: float = 0.0
var _exchange_drop_anchor_in: Vector2 = Vector2.ZERO

var _red_tire_carried: bool = true
var _red_dropped: bool = false
var _red_drop_location: String = "none"
var _red_tire_last_pos_in: Vector2 = Vector2.ZERO

var _blue_tire_carried: bool = false
var _blue_acquired: bool = false
var _blue_source_location: String = "none"
var _blue_revoked: bool = false

var _events: Dictionary = {}
var _band_crossings: Array[Dictionary] = []
var _replanned_vehicle_count: int = 0
var _replan_count: int = 0
var _sensed_precision_mode: bool = false
var _last_sensed_replan_t: float = -10.0
var _last_sensed_centers: Dictionary = {}
var _last_obs_vec: Array[float] = []
var _last_v_cmd: float = 0.0
var _last_w_cmd: float = 0.0

# Wave 60: Canonical schemas/mission-log-v1.json capture buffer (20 Hz stride)
var _mlog_header: Dictionary = {}
var _mlog_records: Array[Dictionary] = []
var _mlog_dt_accum: float = 0.0
var _mlog_enc_frac: Vector2 = Vector2.ZERO
var _mlog_enc_accum: Vector2i = Vector2i.ZERO
var _mlog_gyro_sum: float = 0.0
var _mlog_gyro_cnt: int = 0
var _mlog_prev_white: Array[bool] = []
var _mlog_has_prev_white: bool = false
var _mlog_last_wall_tof: Array = [null, null, null, null]
var _mlog_pending_obs: Dictionary = {}

# Wave 68: Live 3D proximity clearance brackets & per-run min margin tracker (read-only)
var _cur_wall_clearance_in: float = -1.0
var _cur_veh_clearance_in: float = -1.0
var _min_wall_clearance_in: float = INF
var _min_veh_clearance_in: float = INF
var _min_wall_phase: String = ""
var _min_veh_phase: String = ""
var _nearest_wall_robot_pt: Vector2 = Vector2.ZERO
var _nearest_wall_obs_pt: Vector2 = Vector2.ZERO
var _nearest_wall_valid: bool = false
var _nearest_veh_robot_pt: Vector2 = Vector2.ZERO
var _nearest_veh_obs_pt: Vector2 = Vector2.ZERO
var _nearest_veh_valid: bool = false

var _stall_anchor_pos: Vector2 = Vector2.ZERO
var _stall_anchor_heading: float = 0.0
var _stall_anchor_t: float = 0.0
var _trans_stall_anchor_pos: Vector2 = Vector2.ZERO
var _trans_stall_t: float = 0.0
var _recovery_phase: String = ""
var _recovery_t: float = 0.0
var _recovery_v: float = -0.35
var _recovery_w: float = 0.0
var _last_rev_stuck: bool = false
var _rev_stuck_streak: int = 0
var _last_recovery_w_sign: float = 1.0
var _stall_recoveries: int = 0
var _stall_spot: Vector2 = Vector2.ZERO
var _stall_spot_count: int = 0
var _lane_flip_ids: Dictionary = {}
var _pit_stage: String = ""
var _tipped_t: float = 0.0
var _exit_pit_replanned: bool = false
var _exit_pit_cleared_rails: bool = false
var _to_pit_replanned: bool = false
var _cw_merge_y: float = 31.5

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


func reset(world: RulesetWorld, cfg: RobotConfig, layout: ArenaLayoutModel, options: Dictionary = {}) -> void:
	_catalog = options.get("catalog", null) as ArenaCatalog
	if _catalog == null:
		_catalog = ArenaCatalog.load_default()

	_world = world
	_cfg = cfg
	_layout = layout if layout != null else ArenaLayoutModel.from_world(world)

	var req_mode := str(options.get("controller_mode", controller_mode))
	controller_mode = req_mode if (req_mode in VALID_MODES) else "classical"
	physical_exchange = bool(options.get("physical_exchange", true))
	contact_aware_lanes = bool(options.get("contact_aware_lanes", false))
	pit_align_entry = bool(options.get("pit_align_entry", false))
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
	_exchange_success_sim = bool(options.get("exchange_success", true))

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

	var v_len := float(_world.shape.get("length_in", 8.55)) if (contact_aware_lanes and _world != null and not _world.shape.is_empty()) else 8.55
	var v_wid := float(_world.shape.get("width_in", 8.2)) if (contact_aware_lanes and _world != null and not _world.shape.is_empty()) else 8.2
	var v_cluster := minf(6.0, maxf(4.2, 0.85 * maxf(v_len, v_wid))) if contact_aware_lanes else 6.0
	var rw_vmap := _cfg.chassis_width_in if _cfg != null else 10.0
	_sensed_precision_mode = contact_aware_lanes and rw_vmap < 9.5 and v_len <= 6.5
	var v_min_hits := 2 if _sensed_precision_mode else 3
	_vmap = SensorSuite.VehicleMap.new(v_min_hits, v_cluster, v_len, v_wid, SensorSuite.CENTRE_Y_IN, _sensed_precision_mode)
	_replanned_vehicle_count = 0
	_replan_count = 0
	_last_sensed_replan_t = -10.0
	_last_sensed_centers.clear()
	_last_obs_vec = []
	_last_v_cmd = 0.0
	_last_w_cmd = 0.0

	_mlog_records.clear()
	_mlog_dt_accum = 0.0
	_mlog_enc_frac = Vector2.ZERO
	_mlog_enc_accum = Vector2i.ZERO
	_mlog_gyro_sum = 0.0
	_mlog_gyro_cnt = 0
	_mlog_prev_white = []
	_mlog_has_prev_white = false
	_mlog_last_wall_tof = [null, null, null, null]
	_mlog_pending_obs.clear()

	_cur_wall_clearance_in = -1.0
	_cur_veh_clearance_in = -1.0
	_min_wall_clearance_in = INF
	_min_veh_clearance_in = INF
	_min_wall_phase = ""
	_min_veh_phase = ""
	_nearest_wall_robot_pt = Vector2.ZERO
	_nearest_wall_obs_pt = Vector2.ZERO
	_nearest_wall_valid = false
	_nearest_veh_robot_pt = Vector2.ZERO
	_nearest_veh_obs_pt = Vector2.ZERO
	_nearest_veh_valid = false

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
	_resolved_box = _world.assigned_box if _world != null else 1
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

	_exchange_started_s = -1.0
	_exchange_attempt = 0
	_align_retries = 0
	_exchange_result = ""
	_exchange_subphase = "none"
	_subphase_t = 0.0
	_exchange_drop_anchor_in = Vector2.ZERO

	var has_pickup := _cfg.has_pickup if _cfg != null else true
	_red_tire_carried = has_pickup and physical_exchange
	_red_dropped = false
	_red_drop_location = "none"
	_red_tire_last_pos_in = start_c
	_sim_lift_m = 0.045 if _red_tire_carried else 0.0
	_sim_gate_open = 0.0

	_blue_tire_carried = false
	_blue_acquired = false
	_blue_source_location = "none"
	_blue_revoked = false

	_events.clear()
	_band_crossings.clear()
	_route_name = ""
	_route_index = 0
	_route_done = false

	_stall_anchor_pos = Vector2(_sim_pose_in.x, _sim_pose_in.y)
	_stall_anchor_heading = _sim_pose_in.z
	_stall_anchor_t = _t
	_trans_stall_anchor_pos = Vector2(_sim_pose_in.x, _sim_pose_in.y)
	_trans_stall_t = _t
	_recovery_phase = ""
	_recovery_t = 0.0
	_recovery_v = -0.35
	_recovery_w = 0.0
	_last_rev_stuck = false
	_rev_stuck_streak = 0
	_last_recovery_w_sign = 1.0
	_stall_recoveries = 0
	_stall_spot = Vector2.ZERO
	_stall_spot_count = 0
	_lane_flip_ids.clear()
	_pit_stage = ""
	_tipped_t = 0.0
	_exit_pit_replanned = false
	_exit_pit_cleared_rails = false
	_to_pit_replanned = false
	_cw_merge_y = 31.5

	_build_routes()
	_mlog_header = {
		"v": 1,
		"log": "mission",
		"start_pose": [snappedf(_sim_pose_in.x, 0.0001), snappedf(_sim_pose_in.y, 0.0001), snappedf(_sim_pose_in.z, 0.00001)],
		"dt_s": MISSION_LOG_DT_S,
		"preset": preset_id,
		"lap_length_m": snappedf(maxf(0.1, _lap_length_in * RobotConfig.IN_TO_M), 0.0001),
		"stop_at_s": AUTO_STOP_S,
		"sensing": "full",
	}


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
			# Flat layout: W1 (H * OBS_LEN) + b1 (H) + W2 (2 * H) + b2 (2) = H * (OBS_LEN + 3) + 2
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

	if using_external_pose and state.has("tilt_deg") and step_dt > 0.0 and not (_phase in ["WAIT_START", "SWITCH_HOLD", "DONE", "STOPPED"]):
		if float(state["tilt_deg"]) > TIPPED_TILT_DEG:
			_tipped_t += step_dt
			if _tipped_t >= TIPPED_HOLD_S:
				_enter_stopped("tipped")
		else:
			_tipped_t = 0.0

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
				_replanned_vehicle_count = mini(_replanned_vehicle_count, maxi(0, _vmap.vehicles().size() - 1))
		_vmap.add(tof_hits, ekf_pose)
		var ctrl_pose := ekf_pose if controller_mode == "sensed_recovery" else cur_pose
		_apply_post_motion(state, prev_pose, cur_pose, ctrl_pose, cur_lift_m, cur_gate_open, cam_read, plush_obstacles, step_dt)
		if (contact_aware_lanes or pit_align_entry) and _phase == "EXIT_PIT" and not _exit_pit_replanned:
			var raw_exit_obs: Variant = state.get("plush_obstacles_live", plush_obstacles)
			var exit_obs: Array = (raw_exit_obs as Array) if (raw_exit_obs is Array) else []
			_rebuild_exit_pit_route_for_live_obstacles(cur_pose, exit_obs)
			_exit_pit_replanned = true
		elif (contact_aware_lanes or pit_align_entry) and (_phase in ["TO_PIT", "PARK"]) and not _to_pit_replanned:
			var raw_pit_obs: Variant = state.get("plush_obstacles_live", plush_obstacles)
			var pit_obs: Array = (raw_pit_obs as Array) if (raw_pit_obs is Array) else []
			_rebuild_to_pit_route_for_live_obstacles(_phase, cur_pose, pit_obs)
			_to_pit_replanned = true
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
			_recovery_phase = ""
			_recovery_t = 0.0
			_stall_anchor_pos = Vector2(cur_pose.x, cur_pose.y)
			_stall_anchor_heading = cur_pose.z
			_stall_anchor_t = _t
			_trans_stall_anchor_pos = Vector2(cur_pose.x, cur_pose.y)
			_trans_stall_t = _t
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
				_replanned_vehicle_count = mini(_replanned_vehicle_count, maxi(0, _vmap.vehicles().size() - 1))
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
	_record_mission_log_tick(step_dt, prev_phase_step, prev_laps_step, cur_pose, cam_read, state)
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
	_mlog_enc_frac += enc_delta
	var dl_i := int(floor(_mlog_enc_frac.x))
	var dr_i := int(floor(_mlog_enc_frac.y))
	_mlog_enc_frac -= Vector2(float(dl_i), float(dr_i))
	_mlog_enc_accum += Vector2i(dl_i, dr_i)
	_mlog_gyro_sum += gyro_val
	_mlog_gyro_cnt += 1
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
		_advance_route_for_pose(nav_pose)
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
		var target_info := _target_for_pose(pose_in)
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
	return evaluate_gm2_v3_score({
		"green_start": _green_start,
		"early_start": _early_start,
		"entered": _entered,
		"laps": _laps,
		"finish_s": _finish_s,
		"parked": _parked,
		"park_overlap_frac": _park_overlap_frac,
		"physical_exchange": physical_exchange,
		"red_drop_location": _red_drop_location,
		"blue_source_location": _blue_source_location,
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
	var green_start := bool(params.get("green_start", false))
	var early_start := bool(params.get("early_start", false))
	var entered := bool(params.get("entered", false))
	var laps := clampi(int(params.get("laps", 0)), 0, 3)
	var finish_s := float(params.get("finish_s", -1.0))
	var parked := bool(params.get("parked", false))
	var is_physical := bool(params.get("physical_exchange", true))
	var red_loc := str(params.get("red_drop_location", "none"))
	var blue_loc := str(params.get("blue_source_location", "none"))
	var blue_revoked := bool(params.get("blue_revoked", false))
	var exch_res := str(params.get("exchange_result", ""))
	var wall_arr: Array = params.get("wall_contacts", [0, 0, 0])
	var pit_wall_arr: Array = params.get("pit_wall_contacts", [0, 0, 0])
	var veh_arr: Array = params.get("vehicle_contacts", [0, 0, 0])
	var flag_up := bool(params.get("flag_servo_up", false))
	var line_viol := int(params.get("line_violations", 0))
	var h_abort := bool(params.get("human_abort", false))

	var green_pts := 0
	if early_start:
		green_pts = -2
	elif green_start:
		green_pts = 10

	var entry_pts := 25 if entered else 0
	var finished_in_time := (laps >= 3) and (finish_s >= 0.0) and (finish_s <= HARD_CAP_S)
	var finish_pts := 100 if finished_in_time else 0
	var speed_bonus_pts := 30 if (finished_in_time and finish_s < BONUS_S) else 0
	var parking_pts := 15 if parked else 0

	var red_drop_pts := 0
	var blue_pickup_pts := 0
	var timed_exchange_pts := 0

	if is_physical:
		if red_loc == "assigned_box":
			red_drop_pts = 25
		elif red_loc == "other_box" or red_loc == "other_area":
			red_drop_pts = 12

		if not blue_revoked:
			if blue_loc == "assigned_box":
				blue_pickup_pts = 40
			elif blue_loc == "other_box" or blue_loc == "other_area":
				blue_pickup_pts = 20
	else:
		if exch_res == "done":
			timed_exchange_pts = 65

	var wall_clean_pts := 0
	var vehicle_clean_pts := 0
	for i in range(laps):
		var wc := int(wall_arr[i]) if i < wall_arr.size() else 0
		var vc := int(veh_arr[i]) if i < veh_arr.size() else 0
		if wc == 0:
			wall_clean_pts += 15
		if vc == 0:
			vehicle_clean_pts += 25

	var flag_pts := 25 if (flag_up and laps >= 3) else 0
	var total := (
		green_pts
		+ entry_pts
		+ finish_pts
		+ speed_bonus_pts
		+ parking_pts
		+ red_drop_pts
		+ blue_pickup_pts
		+ timed_exchange_pts
		+ wall_clean_pts
		+ vehicle_clean_pts
		+ flag_pts
	)

	var wc_copy: Array[int] = [
		int(wall_arr[0]) if wall_arr.size() > 0 else 0,
		int(wall_arr[1]) if wall_arr.size() > 1 else 0,
		int(wall_arr[2]) if wall_arr.size() > 2 else 0,
	]
	var pwc_copy: Array[int] = [
		int(pit_wall_arr[0]) if pit_wall_arr.size() > 0 else 0,
		int(pit_wall_arr[1]) if pit_wall_arr.size() > 1 else 0,
		int(pit_wall_arr[2]) if pit_wall_arr.size() > 2 else 0,
	]
	var vc_copy: Array[int] = [
		int(veh_arr[0]) if veh_arr.size() > 0 else 0,
		int(veh_arr[1]) if veh_arr.size() > 1 else 0,
		int(veh_arr[2]) if veh_arr.size() > 2 else 0,
	]
	var pts_lost_wall := maxi(0, laps * 15 - wall_clean_pts)
	var pts_lost_veh := maxi(0, laps * 25 - vehicle_clean_pts)

	return {
		"rule_set": "GM2-V3.1-2026-10-04",
		"max_pts": 390,
		"bonus_s": BONUS_S,
		"auto_stop_s": AUTO_STOP_S,
		"hard_cap_s": HARD_CAP_S,
		"exchange_s": EXCHANGE_S,
		"physical_exchange": is_physical,
		"green_start_pts": green_pts,
		"course_entry_pts": entry_pts,
		"finish_3_laps_pts": finish_pts,
		"speed_bonus_pts": speed_bonus_pts,
		"final_parking_pts": parking_pts,
		"park_overlap_frac": clampf(float(params.get("park_overlap_frac", 0.0)), 0.0, 1.0),
		"red_drop_pts": red_drop_pts,
		"blue_pickup_pts": blue_pickup_pts,
		"timed_exchange_pts": timed_exchange_pts,
		"wall_clean_pts": wall_clean_pts,
		"vehicle_clean_pts": vehicle_clean_pts,
		"final_lap_flag_pts": flag_pts,
		"wall_contacts": wc_copy,
		"pit_wall_contacts": pwc_copy,
		"vehicle_contacts": vc_copy,
		"points_lost_wall": pts_lost_wall,
		"points_lost_vehicle": pts_lost_veh,
		"points_lost_total": maxi(0, 390 - total),
		"line_violations": line_viol,
		"blue_revoked": blue_revoked,
		"human_abort": h_abort,
		"total_pts": total,
	}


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


func _build_routes() -> void:
	var start_c := Vector2(19.479, 39.0)
	if _world != null and _world.start_box_in.has("center_in"):
		start_c = _world.start_box_in["center_in"]

	var box := {"x0": 1.0, "y0": 3.0, "x1": 13.0, "y1": 15.0, "center_in": Vector2(7.0, 9.0)}
	if _world != null:
		var found := _world.get_pit_box(_resolved_box)
		if not found.is_empty():
			box = found
	var box_cy := 0.5 * (float(box["y0"]) + float(box["y1"]))
	var bc := Vector2(float(box["x0"]) + 7.6, box_cy)

	var high_exit := [
		Vector2(31.0, 39.25),
		Vector2(34.0, 36.5),
		Vector2(35.8, 33.0),
		Vector2(36.5, 29.0),
		GATE,
	]
	var init_obs := []
	if controller_mode != "sensed_recovery" and _layout != null:
		init_obs = _layout.get_plush_obstacles()
		for h in _layout.get_human_discs():
			var hx := float(h.get("cx_in", 0.0))
			if hx >= 44.0 and hx <= 80.0:
				init_obs.append(h)

	_rebuild_lap_route(init_obs)

	var is_cw_live := contact_aware_lanes and _world != null and _world.direction == "cw"
	var enter_pts := PackedVector2Array([start_c])
	if is_cw_live:
		# CW tangential racecourse entry: exit north doorway eastward and merge onto y=31.5 unless
		# a west-end high-straight obstacle encroaches on the merge corridor, in which case shift
		# smoothly to the planned CW high-straight entry lane (clamped safely off walls).
		_cw_merge_y = _compute_cw_merge_y(init_obs)
		if absf(_cw_merge_y - 31.5) < 0.1:
			enter_pts.append_array(_polyline([
				start_c,
				Vector2(24.0, 39.25),
				Vector2(31.0, 39.25),
				Vector2(35.5, 37.0),
				Vector2(39.5, 34.0),
				Vector2(42.5, 31.5),
			]))
		else:
			enter_pts.append_array(_polyline([
				start_c,
				Vector2(24.0, 39.25),
				Vector2(31.0, 39.25),
				Vector2(36.0, lerpf(39.25, _cw_merge_y, 0.35)),
				Vector2(40.0, lerpf(39.25, _cw_merge_y, 0.75)),
				Vector2(42.5, _cw_merge_y),
			]))
	else:
		enter_pts.append_array(_polyline([start_c, Vector2(24.0, 39.25)] + high_exit))

	var lane_x := PIT_LANE_X
	var to_box_pts := PackedVector2Array([GATE])
	var from_box_pts := PackedVector2Array()
	if is_cw_live:
		# CW tangential pit entry (north doorway from GATE heading north) and south-doorway pit exit
		# (heading north into GATE on CW Lap 3) — eliminates 180 deg west-channel U-turns.
		var cw_pit_in: Array = [
			GATE,
			Vector2(36.5, 29.0),
			Vector2(35.8, 33.0),
			Vector2(34.0, 36.5),
			Vector2(31.0, 39.25),
			Vector2(24.0, 39.25),
			Vector2(lane_x, 39.25),
		]
		if absf(bc.y - 39.25) > 0.2:
			cw_pit_in.append(Vector2(lane_x, bc.y))
		cw_pit_in.append(bc)
		to_box_pts.append_array(_polyline(cw_pit_in))

		from_box_pts = _polyline([
			bc,
			Vector2(lane_x, bc.y),
			Vector2(lane_x, 9.0),
			Vector2(28.0, 9.0),
			Vector2(34.0, 11.0),
			Vector2(36.5, 16.0),
			GATE,
		])
	else:
		var approach: Array = [Vector2(lane_x, 9.0)]
		if _resolved_box != 1:
			approach.append(Vector2(lane_x, bc.y))
		approach.append(bc)
		to_box_pts.append_array(_polyline([GATE, Vector2(36.5, 16.0), Vector2(34.0, 11.0), Vector2(28.0, 9.0)] + approach))

		from_box_pts = _polyline(
			[bc, Vector2(lane_x, bc.y), Vector2(lane_x, 39.25), Vector2(24.0, 39.25)] + high_exit
		)

	_routes["ENTER"] = RoutePath.new(enter_pts)
	_routes["TO_PIT"] = RoutePath.new(to_box_pts)
	_routes["EXIT_PIT"] = RoutePath.new(from_box_pts)
	_routes["PARK"] = RoutePath.new(to_box_pts)


func _compute_cw_merge_y(obs_list: Array = []) -> float:
	var robot_w := 10.0
	if _cfg != null:
		robot_w = float(_cfg.evaluate_gates().get("overall_width_in", 10.0))
	# Keep the clean default y=31.5 tangential merge unless a west-end high-straight obstacle
	# encroaches near (42.5..54.0, 31.5), avoiding unnecessary wall-hugging climbs on open entries.
	var merge_blocked := false
	for obs_v in obs_list:
		if not (obs_v is Dictionary):
			continue
		var obs: Dictionary = obs_v as Dictionary
		if str(obs.get("side", "high" if float(obs.get("cy_in", 0.0)) >= 24.0 else "low")) != "high":
			continue
		var poly := SensorSuite.obstacle_to_polygon(obs)
		if poly.size() < 3:
			continue
		var ox0 := INF
		var oy0 := INF
		var oy1 := -INF
		for p in poly:
			ox0 = minf(ox0, p.x)
			oy0 = minf(oy0, p.y)
			oy1 = maxf(oy1, p.y)
		if ox0 <= 47.5 and oy0 <= 31.5 + 0.5 * robot_w + 0.75 and oy1 >= 31.5 - 0.5 * robot_w - 0.75:
			merge_blocked = true
			break
	if not merge_blocked:
		return 31.5
	var max_y := minf(40.5, 47.0 - 0.5 * robot_w - 0.75)
	if _routes.has("LAP"):
		var lap_r: RoutePath = _routes["LAP"]
		for pt in lap_r.pts:
			if pt.x >= 44.0 and pt.y >= 24.0:
				return clampf(pt.y, 29.5, max_y)
	return 31.5


func _rebuild_lap_route(obs_list: Array) -> void:
	var direction := _world.direction if _world != null else "ccw"
	var robot_w := 10.0
	if _cfg != null:
		robot_w = float(_cfg.evaluate_gates().get("overall_width_in", 10.0))
	var is_round_chassis := _cfg != null and _cfg.chassis_shape == "round"

	var low_obs: Array = []
	var high_obs: Array = []
	for obs in obs_list:
		var side := str(obs.get("side", "low" if float(obs.get("cy_in", 0.0)) < 24.0 else "high"))
		if side == "low":
			low_obs.append(obs)
		elif side == "high":
			high_obs.append(obs)

	var r_east := R_TURN
	var r_west := R_TURN
	if contact_aware_lanes:
		var allow_tight_east := _stall_spot_count >= 2
		r_east = _choose_arc_radius(Vector2(80.0, 24.0), true, obs_list, robot_w, allow_tight_east)
		r_west = _choose_arc_radius(Vector2(44.0, 24.0), false, obs_list, robot_w)

	var loop_pts := PackedVector2Array([GATE])
	if not contact_aware_lanes:
		if direction == "cw":
			var high_spans := _build_spans("high", high_obs, 44.0, 80.0, robot_w)
			var low_spans := _build_spans("low", low_obs, 80.0, 44.0, robot_w)
			loop_pts.append_array(_arc_pts(Vector2(44.0, 24.0), PI, 0.5 * PI))
			loop_pts.append_array(_profile_straight(44.0, 80.0, HIGH_LANE, high_spans, HIGH_LANE))
			loop_pts.append_array(_arc_pts(Vector2(80.0, 24.0), 0.5 * PI, -0.5 * PI))
			loop_pts.append_array(_profile_straight(80.0, 44.0, LOW_LANE, low_spans, LOW_LANE))
			loop_pts.append_array(_arc_pts(Vector2(44.0, 24.0), 1.5 * PI, PI))
		else:
			var low_spans := _build_spans("low", low_obs, 44.0, 80.0, robot_w)
			var high_spans := _build_spans("high", high_obs, 80.0, 44.0, robot_w)
			loop_pts.append_array(_arc_pts(Vector2(44.0, 24.0), PI, 1.5 * PI))
			loop_pts.append_array(_profile_straight(44.0, 80.0, LOW_LANE, low_spans, LOW_LANE))
			loop_pts.append_array(_arc_pts(Vector2(80.0, 24.0), -0.5 * PI, 0.5 * PI))
			loop_pts.append_array(_profile_straight(80.0, 44.0, HIGH_LANE, high_spans, HIGH_LANE))
			loop_pts.append_array(_arc_pts(Vector2(44.0, 24.0), 0.5 * PI, PI))
	elif direction == "cw":
		var x_east := 80.0
		var r_east_eff := r_east
		if _needs_tight_east_exit(obs_list, robot_w):
			x_east = 81.5
			r_east_eff = minf(r_east, 6.25)
		var high_spans := _build_spans("high", high_obs, 44.0, x_east, robot_w)
		var low_spans := _build_spans("low", low_obs, x_east, 44.0, robot_w)
		var straight_blend := 12.0 if controller_mode == "sensed_recovery" else 18.0
		var high_y_in := 24.0 + r_west
		var high_y_out := 24.0 + r_east_eff
		var low_y_in := 24.0 - r_east_eff
		var low_y_out := 24.0 - r_west
		if _world != null and _world.lane_rule == "enforced":
			if not high_spans.is_empty():
				high_y_in = float(high_spans[0]["y"])
				high_y_out = float(high_spans[high_spans.size() - 1]["y"])
			if not low_spans.is_empty():
				low_y_in = float(low_spans[0]["y"])
				low_y_out = float(low_spans[low_spans.size() - 1]["y"])
		var is_compact_round_cw := _cfg != null and _cfg.chassis_shape == "round" and robot_w < 9.5
		var sensed_lead_cw := 0.14 if (is_compact_round_cw and controller_mode == "sensed_recovery") else 0.0
		var high_pts := _profile_straight(44.0, x_east, high_y_in, high_spans, high_y_out, straight_blend, 2.0, true, is_compact_round_cw, sensed_lead_cw)
		var low_pts := _profile_straight(x_east, 44.0, low_y_in, low_spans, low_y_out, straight_blend, 2.0, true, is_compact_round_cw, sensed_lead_cw)
		var high_y0 := high_pts[0].y if not high_pts.is_empty() else (24.0 + r_west)
		var high_y1 := high_pts[high_pts.size() - 1].y if not high_pts.is_empty() else (24.0 + r_east_eff)
		var low_y0 := low_pts[0].y if not low_pts.is_empty() else (24.0 - r_east_eff)
		var low_y1 := low_pts[low_pts.size() - 1].y if not low_pts.is_empty() else (24.0 - r_west)
		var min_ry_base_cw := 5.38 if is_compact_round_cw else 5.75
		var min_ry_west := 6.75 if r_west < 6.5 else min_ry_base_cw
		var min_ry_east := 6.75 if r_east_eff < 6.5 else min_ry_base_cw
		loop_pts.append_array(_quarter_ellipse_pts(Vector2(44.0, 24.0), PI, 0.5 * PI, r_west, maxf(min_ry_west, high_y0 - 24.0)))
		loop_pts.append_array(high_pts)
		loop_pts.append_array(_quarter_ellipse_pts(Vector2(x_east, 24.0), 0.5 * PI, 0.0, r_east_eff, maxf(min_ry_east, high_y1 - 24.0)))
		loop_pts.append_array(_quarter_ellipse_pts(Vector2(x_east, 24.0), 0.0, -0.5 * PI, r_east_eff, maxf(min_ry_east, 24.0 - low_y0)))
		loop_pts.append_array(low_pts)
		loop_pts.append_array(_quarter_ellipse_pts(Vector2(44.0, 24.0), 1.5 * PI, PI, r_west, maxf(min_ry_west, 24.0 - low_y1)))
	else:
		var x_east := 80.0
		var r_east_eff := r_east
		if _needs_tight_east_exit(obs_list, robot_w):
			x_east = 81.5
			r_east_eff = minf(r_east, 6.25)
		var low_spans := _build_spans("low", low_obs, 44.0, x_east, robot_w)
		var high_spans := _build_spans("high", high_obs, x_east, 44.0, robot_w)
		var straight_blend := 12.0 if controller_mode == "sensed_recovery" else 18.0
		var low_y_in := 24.0 - r_west
		var low_y_out := 24.0 - r_east_eff
		var high_y_in := 24.0 + r_east_eff
		var high_y_out := 24.0 + r_west
		if _world != null and _world.lane_rule == "enforced":
			if not low_spans.is_empty():
				low_y_in = float(low_spans[0]["y"])
				low_y_out = float(low_spans[low_spans.size() - 1]["y"])
			if not high_spans.is_empty():
				high_y_in = float(high_spans[0]["y"])
				high_y_out = float(high_spans[high_spans.size() - 1]["y"])
		var is_compact_round_ccw := _cfg != null and _cfg.chassis_shape == "round" and robot_w < 9.5
		var sensed_lead_ccw := 0.14 if (is_compact_round_ccw and controller_mode == "sensed_recovery") else 0.0
		var low_pts := _profile_straight(44.0, x_east, low_y_in, low_spans, low_y_out, straight_blend, 2.0, true, is_compact_round_ccw, sensed_lead_ccw)
		var high_pts := _profile_straight(x_east, 44.0, high_y_in, high_spans, high_y_out, straight_blend, 2.0, true, is_compact_round_ccw, sensed_lead_ccw)
		var low_y0 := low_pts[0].y if not low_pts.is_empty() else (24.0 - r_west)
		var low_y1 := low_pts[low_pts.size() - 1].y if not low_pts.is_empty() else (24.0 - r_east_eff)
		var high_y0 := high_pts[0].y if not high_pts.is_empty() else (24.0 + r_east_eff)
		var high_y1 := high_pts[high_pts.size() - 1].y if not high_pts.is_empty() else (24.0 + r_west)
		var min_ry_base_ccw := 5.38 if is_compact_round_ccw else 5.75
		var min_ry_west := 6.75 if r_west < 6.5 else min_ry_base_ccw
		var min_ry_east := 6.75 if r_east_eff < 6.5 else min_ry_base_ccw
		loop_pts.append_array(_quarter_ellipse_pts(Vector2(44.0, 24.0), PI, 1.5 * PI, r_west, maxf(min_ry_west, 24.0 - low_y0)))
		loop_pts.append_array(low_pts)
		loop_pts.append_array(_quarter_ellipse_pts(Vector2(x_east, 24.0), -0.5 * PI, 0.0, r_east_eff, maxf(min_ry_east, 24.0 - low_y1)))
		loop_pts.append_array(_quarter_ellipse_pts(Vector2(x_east, 24.0), 0.0, 0.5 * PI, r_east_eff, maxf(min_ry_east, high_y0 - 24.0)))
		loop_pts.append_array(high_pts)
		loop_pts.append_array(_quarter_ellipse_pts(Vector2(44.0, 24.0), 0.5 * PI, PI, r_west, maxf(min_ry_west, high_y1 - 24.0)))

	_routes["LAP"] = RoutePath.new(loop_pts)
	_lap_length_in = (_routes["LAP"] as RoutePath).length


func _rebuild_exit_pit_route_for_live_obstacles(pose_in: Vector3, live_obs: Array) -> void:
	var box := {"x0": 1.0, "y0": 3.0, "x1": 13.0, "y1": 15.0, "center_in": Vector2(7.0, 9.0)}
	if _world != null:
		var found := _world.get_pit_box(_resolved_box)
		if not found.is_empty():
			box = found
	var box_cy := 0.5 * (float(box["y0"]) + float(box["y1"]))
	var exit_y := (box_cy - 2.0) if pit_align_entry else box_cy

	var merge_probes: Array[Vector2] = [
		Vector2(34.0, 36.5),
		Vector2(35.8, 33.0),
		Vector2(36.5, 29.0),
	]
	var merge_blocked := false
	for obs_v in live_obs:
		if not (obs_v is Dictionary):
			continue
		var poly := SensorSuite.obstacle_to_polygon(obs_v as Dictionary)
		if poly.size() < 3:
			continue
		for mp in merge_probes:
			if SensorSuite.circle_polygon_distance(mp.x, mp.y, 0.0, poly) < 6.5:
				merge_blocked = true
				break
		if merge_blocked:
			break

	var prefer_south_exit := contact_aware_lanes and _world != null and _world.direction == "cw"
	var use_south_exit := false
	if prefer_south_exit:
		# On CW, south doorway exits tangentially heading north into GATE; check if south doorway is clear.
		var cw_south_probes: Array[Vector2] = [
			Vector2(16.6, 9.0),
			Vector2(22.0, 9.0),
			Vector2(28.0, 9.0),
			Vector2(33.5, 11.0),
			Vector2(35.5, 14.0),
		]
		var cw_south_clear := true
		for obs_v in live_obs:
			if not (obs_v is Dictionary):
				continue
			var poly := SensorSuite.obstacle_to_polygon(obs_v as Dictionary)
			if poly.size() < 3:
				continue
			for sp in cw_south_probes:
				if SensorSuite.circle_polygon_distance(sp.x, sp.y, 0.0, poly) < 6.0:
					cw_south_clear = false
					break
			if not cw_south_clear:
				break
		if cw_south_clear and _layout != null:
			for h in _layout.get_human_discs():
				var hc := Vector2(float(h.get("cx_in", 0.0)), float(h.get("cy_in", 0.0)))
				var hr := float(h.get("radius_in", 5.0)) + 5.5
				for sp in cw_south_probes:
					if sp.distance_to(hc) < hr:
						cw_south_clear = false
						break
				if not cw_south_clear:
					break
		use_south_exit = cw_south_clear
	elif merge_blocked:
		var west_channel_probes: Array[Vector2] = [
			Vector2(33.3, 35.0),
			Vector2(33.3, 32.0),
			Vector2(33.3, 29.0),
		]
		var west_channel_pinched := false
		for obs_v in live_obs:
			if not (obs_v is Dictionary):
				continue
			var poly := SensorSuite.obstacle_to_polygon(obs_v as Dictionary)
			if poly.size() < 3:
				continue
			for xp in west_channel_probes:
				if SensorSuite.circle_polygon_distance(xp.x, xp.y, 0.0, poly) < 5.8:
					west_channel_pinched = true
					break
			if west_channel_pinched:
				break
		if west_channel_pinched:
			var south_probes: Array[Vector2] = [
				Vector2(16.6, 9.0),
				Vector2(22.0, 9.0),
				Vector2(28.0, 9.0),
				Vector2(33.5, 11.0),
				Vector2(35.5, 14.0),
			]
			var south_clear := true
			for obs_v in live_obs:
				if not (obs_v is Dictionary):
					continue
				var poly := SensorSuite.obstacle_to_polygon(obs_v as Dictionary)
				if poly.size() < 3:
					continue
				for sp in south_probes:
					if SensorSuite.circle_polygon_distance(sp.x, sp.y, 0.0, poly) < 6.5:
						south_clear = false
						break
				if not south_clear:
					break
			if south_clear and _layout != null:
				for h in _layout.get_human_discs():
					var hc := Vector2(float(h.get("cx_in", 0.0)), float(h.get("cy_in", 0.0)))
					var hr := float(h.get("radius_in", 5.0)) + 5.5
					for sp in south_probes:
						if sp.distance_to(hc) < hr:
							south_clear = false
							break
					if not south_clear:
						break
			use_south_exit = south_clear

	var robot_w := 10.0
	if _cfg != null:
		robot_w = float(_cfg.evaluate_gates().get("overall_width_in", 10.0))
	var exit_gate := GATE
	var gate_blocker_xmax := -INF
	for obs_v in live_obs:
		if not (obs_v is Dictionary):
			continue
		var poly := SensorSuite.obstacle_to_polygon(obs_v as Dictionary)
		if poly.size() < 3:
			continue
		if SensorSuite.circle_polygon_distance(GATE.x, GATE.y, 0.0, poly) < 0.5 * robot_w + 0.25:
			var ox_min := INF
			var ox_max := -INF
			var oy_min := INF
			var oy_max := -INF
			for p in poly:
				ox_min = minf(ox_min, p.x)
				ox_max = maxf(ox_max, p.x)
				oy_min = minf(oy_min, p.y)
				oy_max = maxf(oy_max, p.y)
			# Only shift exit_gate east when an obstacle is pinned directly west of GATE against
			# the pit divider (x <= 30) spanning GATE.y, not when a north-channel blocker sits above.
			if ox_min < 30.0 and oy_min < GATE.y + 1.5 and oy_max > GATE.y - 1.5:
				gate_blocker_xmax = maxf(gate_blocker_xmax, ox_max)
	if is_finite(gate_blocker_xmax):
		var max_gate_x := 44.0 - 0.5 * robot_w - 0.25
		exit_gate = Vector2(clampf(gate_blocker_xmax + 0.5 * robot_w + 0.35, GATE.x, max_gate_x), GATE.y)

	var merge_pts: Array = [
		Vector2(31.0, 39.25),
		Vector2(34.0, 36.5),
		Vector2(35.8, 33.0),
		Vector2(exit_gate.x, 29.0),
		exit_gate,
	]
	if merge_blocked:
		merge_pts = [
			Vector2(30.5, 39.25),
			Vector2(33.3, 36.5),
			Vector2(33.3, 25.5),
			exit_gate,
		]

	var waypoints: Array = []
	if pose_in.x < PIT_LANE_X - 2.0:
		var exit_start := Vector2(maxf(float(box["x0"]) + 7.6, pose_in.x), exit_y)
		waypoints.append(exit_start)
		waypoints.append(Vector2(PIT_LANE_X, exit_y))
	else:
		waypoints.append(Vector2(PIT_LANE_X, clampf(pose_in.y, 7.0, 39.25)))
	if use_south_exit:
		waypoints.append(Vector2(PIT_LANE_X, 9.0))
		waypoints.append(Vector2(28.0, 9.0))
		waypoints.append(Vector2(34.0, 11.0))
		waypoints.append(Vector2(exit_gate.x, 16.0))
		waypoints.append(exit_gate)
	else:
		waypoints.append(Vector2(PIT_LANE_X, 39.25))
		waypoints.append(Vector2(24.0, 39.25))
		waypoints.append_array(merge_pts)

	var from_box_pts := _polyline(waypoints)
	var new_r := RoutePath.new(from_box_pts)
	_routes["EXIT_PIT"] = new_r
	if _route_name == "EXIT_PIT":
		_route_index = new_r.nearest(pose_in.x, pose_in.y, 0, new_r.pts.size())
		_route_done = false


func _rebuild_to_pit_route_for_live_obstacles(phase_name: String, pose_in: Vector3, live_obs: Array) -> void:
	if pose_in.x < 26.0:
		# Inside the pit lane, shift the vertical transit x eastward up to 20.8 in if a displaced
		# plush car protrudes from a pit box across PIT_LANE_X (16.6 in).
		var cg_in := _pit_corner_and_goal()
		var c_in: Vector2 = cg_in[0]
		var g_in: Vector2 = cg_in[1]
		var y_lo := minf(pose_in.y, c_in.y) - 2.0
		var y_hi := maxf(pose_in.y, c_in.y) + 2.0
		var max_obs_x := -INF
		for obs_v in live_obs:
			if not (obs_v is Dictionary):
				continue
			var poly := SensorSuite.obstacle_to_polygon(obs_v as Dictionary)
			if poly.size() < 3:
				continue
			var ox0 := INF
			var ox1 := -INF
			var oy0 := INF
			var oy1 := -INF
			for p in poly:
				ox0 = minf(ox0, p.x)
				ox1 = maxf(ox1, p.x)
				oy0 = minf(oy0, p.y)
				oy1 = maxf(oy1, p.y)
			if ox0 < PIT_LANE_X and oy1 >= y_lo and oy0 <= y_hi and ox1 > PIT_LANE_X - 5.5:
				max_obs_x = maxf(max_obs_x, ox1)
		if is_finite(max_obs_x):
			var shift_x := clampf(max_obs_x + 5.6, PIT_LANE_X, 20.8)
			if shift_x > PIT_LANE_X + 0.4:
				var pit_pts := _polyline([
					Vector2(pose_in.x, pose_in.y),
					Vector2(shift_x, pose_in.y),
					Vector2(shift_x, c_in.y),
					c_in,
					g_in,
				])
				var pit_r := RoutePath.new(pit_pts)
				_routes[phase_name] = pit_r
				if _route_name == phase_name:
					_route_index = pit_r.nearest(pose_in.x, pose_in.y, 0, pit_r.pts.size())
					_route_done = false
		return
	if contact_aware_lanes and _world != null and _world.direction == "cw":
		# CW default pit entry already uses the north doorway (tangential from GATE heading north).
		# Only reroute via the south doorway if the north doorway or west-north channel is blocked.
		var cw_north_probes: Array[Vector2] = [
			Vector2(36.5, 29.0),
			Vector2(35.8, 33.0),
			Vector2(34.0, 36.5),
			Vector2(31.0, 39.25),
			Vector2(24.0, 39.25),
		]
		var cw_north_blocked := false
		for obs_v in live_obs:
			if not (obs_v is Dictionary):
				continue
			var poly := SensorSuite.obstacle_to_polygon(obs_v as Dictionary)
			if poly.size() < 3:
				continue
			for np in cw_north_probes:
				if SensorSuite.circle_polygon_distance(np.x, np.y, 0.0, poly) < 6.0:
					cw_north_blocked = true
					break
			if cw_north_blocked:
				break
		if not cw_north_blocked:
			return
		var cg_cw := _pit_corner_and_goal()
		var c_cw: Vector2 = cg_cw[0]
		var g_cw: Vector2 = cg_cw[1]
		var cw_south_wp: Array = [
			GATE,
			Vector2(36.5, 16.0),
			Vector2(34.0, 11.0),
			Vector2(28.0, 9.0),
			Vector2(PIT_LANE_X, 9.0),
		]
		if absf(c_cw.y - 9.0) > 0.2:
			cw_south_wp.append(c_cw)
		cw_south_wp.append(g_cw)
		var cw_s_pts := PackedVector2Array([GATE])
		cw_s_pts.append_array(_polyline(cw_south_wp))
		var cw_sr := RoutePath.new(cw_s_pts)
		_routes[phase_name] = cw_sr
		if _route_name == phase_name:
			_route_index = cw_sr.nearest(pose_in.x, pose_in.y, 0, cw_sr.pts.size())
			_route_done = false
		return
	var south_probes: Array[Vector2] = [
		Vector2(35.5, 14.0),
		Vector2(33.5, 11.0),
		Vector2(28.0, 9.0),
		Vector2(22.0, 9.0),
		Vector2(16.6, 9.0),
	]
	var south_blocked := false
	for obs_v in live_obs:
		if not (obs_v is Dictionary):
			continue
		var poly := SensorSuite.obstacle_to_polygon(obs_v as Dictionary)
		if poly.size() < 3:
			continue
		for sp in south_probes:
			if SensorSuite.circle_polygon_distance(sp.x, sp.y, 0.0, poly) < 6.5:
				south_blocked = true
				break
		if south_blocked:
			break
	if not south_blocked:
		return

	var north_door_probes: Array[Vector2] = [
		Vector2(28.0, 39.25),
		Vector2(24.0, 39.25),
	]
	for obs_v in live_obs:
		if not (obs_v is Dictionary):
			continue
		var poly := SensorSuite.obstacle_to_polygon(obs_v as Dictionary)
		if poly.size() < 3:
			continue
		for np in north_door_probes:
			if SensorSuite.circle_polygon_distance(np.x, np.y, 0.0, poly) < 5.5:
				return

	var north_merge_probes: Array[Vector2] = [
		Vector2(34.0, 36.5),
		Vector2(35.8, 33.0),
		Vector2(36.5, 29.0),
	]
	var north_merge_blocked := false
	for obs_v in live_obs:
		if not (obs_v is Dictionary):
			continue
		var poly := SensorSuite.obstacle_to_polygon(obs_v as Dictionary)
		if poly.size() < 3:
			continue
		for mp in north_merge_probes:
			if SensorSuite.circle_polygon_distance(mp.x, mp.y, 0.0, poly) < 6.5:
				north_merge_blocked = true
				break
		if north_merge_blocked:
			break

	var entry_pts: Array = [
		GATE,
		Vector2(36.5, 29.0),
		Vector2(35.8, 33.0),
		Vector2(34.0, 36.5),
		Vector2(31.0, 39.25),
		Vector2(24.0, 39.25),
		Vector2(PIT_LANE_X, 39.25),
	]
	if north_merge_blocked:
		entry_pts = [
			GATE,
			Vector2(33.3, 25.5),
			Vector2(33.3, 36.5),
			Vector2(30.5, 39.25),
			Vector2(24.0, 39.25),
			Vector2(PIT_LANE_X, 39.25),
		]

	if _layout != null:
		for h in _layout.get_human_discs():
			var hc := Vector2(float(h.get("cx_in", 0.0)), float(h.get("cy_in", 0.0)))
			var hr := float(h.get("radius_in", 5.0)) + 5.5
			for ep in entry_pts:
				if (ep as Vector2).distance_to(hc) < hr:
					return

	var cg := _pit_corner_and_goal()
	var c_pt: Vector2 = cg[0]
	var g_pt: Vector2 = cg[1]
	var waypoints: Array = entry_pts.duplicate()
	if absf(c_pt.y - 39.25) > 0.2:
		waypoints.append(c_pt)
	waypoints.append(g_pt)

	var north_pts := PackedVector2Array([GATE])
	north_pts.append_array(_polyline(waypoints))
	var new_r := RoutePath.new(north_pts)
	_routes[phase_name] = new_r
	if _route_name == phase_name:
		_route_index = new_r.nearest(pose_in.x, pose_in.y, 0, new_r.pts.size())
		_route_done = false


func _needs_tight_east_exit(obs_list: Array, robot_w: float) -> bool:
	# Shift east hairpin (x_east=81.5, r_east<=6.25 -> max corner x=93.81 < 95.0 east wall)
	# only when an east-quadrant obstacle ends past x=75.5 AND leaves a tight (<11.2 in) slot.
	for obs in obs_list:
		var poly := SensorSuite.obstacle_to_polygon(obs)
		if poly.size() < 3:
			continue
		var xs_max := -INF
		var oy0 := INF
		var oy1 := -INF
		for p in poly:
			xs_max = maxf(xs_max, p.x)
			oy0 = minf(oy0, p.y)
			oy1 = maxf(oy1, p.y)
		if xs_max <= 75.5:
			continue
		var side := str(obs.get("side", "low" if 0.5 * (oy0 + oy1) < 24.0 else "high"))
		var band := _world.corridor_y(side) if _world != null else (Vector2(1.0, 23.5) if side == "low" else Vector2(24.5, 47.0))
		var best_gap := maxf(oy0 - band.x, band.y - oy1)
		if best_gap >= robot_w and best_gap < robot_w + 1.2:
			return true
	return false


func _build_spans(side: String, obs_list: Array, x0: float, x1: float, robot_w: float) -> Array:
	if obs_list.is_empty():
		return []
	var band := _world.corridor_y(side) if _world != null else (Vector2(1.0, 23.5) if side == "low" else Vector2(24.5, 47.0))
	var default_y := LOW_LANE if side == "low" else HIGH_LANE
	var half := 0.5 * robot_w + CORRIDOR_MARGIN_IN
	var eastbound := x1 > x0
	var sx_lo := minf(x0, x1) - half
	var sx_hi := maxf(x0, x1) + half

	# In live contact_aware_lanes, ignore obstacles that were displaced completely out of the
	# straightaway into the east/west hairpins; _choose_arc_radius handles hairpin obstacles,
	# whereas keeping them here creates phantom clamped endpoint spans that yank the hairpin arc.
	var active_obs: Array = obs_list
	if contact_aware_lanes:
		active_obs = []
		for obs in obs_list:
			var poly := SensorSuite.obstacle_to_polygon(obs)
			if poly.size() < 3:
				continue
			var ox_min := INF
			var ox_max := -INF
			for p in poly:
				ox_min = minf(ox_min, p.x)
				ox_max = maxf(ox_max, p.x)
			if ox_max >= sx_lo and ox_min <= sx_hi:
				active_obs.append(obs)
		if active_obs.is_empty():
			return []

	# In offline sensed_recovery (contact_aware_lanes == false), keep legacy full-straight widest_open_band.
	# In live contact_aware_lanes + enforced lane_rule, prefer a full-straight single lane that never
	# crosses the straightaway white band (y=11.98 low / y=36.02 high) inside x in [44, 80].
	# In live advisory contact_aware_lanes, collapse >= 2 obstacles to a shared straight lane whenever
	# it stays clear of the outer wall, bounding the span to the obstacle X-extent.
	var enforced_lanes := contact_aware_lanes and _world != null and _world.lane_rule == "enforced"
	var is_round_chassis := _cfg != null and _cfg.chassis_shape == "round"
	if controller_mode == "sensed_recovery" and not contact_aware_lanes:
		var wide_y := _widest_open_band(band, active_obs, robot_w, CORRIDOR_MARGIN_IN)
		if is_finite(wide_y):
			return [{"x_near": x0, "x_far": x1, "y": wide_y}]
	elif enforced_lanes:
		var sub_bands: Array[Vector2] = []
		if side == "low":
			sub_bands.append(Vector2(12.9, band.y))
			sub_bands.append(Vector2(band.x, 11.1))
		else:
			sub_bands.append(Vector2(band.x, 35.1))
			sub_bands.append(Vector2(36.9, band.y))
		var best_enf_y := NAN
		var best_enf_span := -1.0
		for sb in sub_bands:
			var iv := _widest_open_band_interval_in_lane(band, sb, active_obs, robot_w, CORRIDOR_MARGIN_IN)
			if iv.x > iv.y:
				iv = _widest_open_band_interval_in_lane(band, sb, active_obs, robot_w, 0.05)
			if iv.x <= iv.y:
				var span_w := iv.y - iv.x
				if span_w > best_enf_span:
					best_enf_span = span_w
					best_enf_y = _wall_safe_interval_center(band, iv, robot_w, is_round_chassis)
		if is_finite(best_enf_y):
			return [{"x_near": x0, "x_far": x1, "y": best_enf_y}]
	elif contact_aware_lanes and active_obs.size() >= 2:
		var wide_iv := _widest_open_band_interval(band, active_obs, robot_w, CORRIDOR_MARGIN_IN)
		var wide_used_fallback := false
		if wide_iv.x > wide_iv.y:
			wide_iv = _widest_open_band_interval(band, active_obs, robot_w, 0.05)
			wide_used_fallback = true
		if wide_iv.x <= wide_iv.y:
			var safe_y := (0.5 * (wide_iv.x + wide_iv.y)) if wide_used_fallback else _wall_safe_interval_center(band, wide_iv, robot_w, is_round_chassis)
			var outer_pad := 0.25 if (is_round_chassis and robot_w < 9.5) else 1.5
			var wall_lo := band.x + 0.5 * robot_w + (outer_pad if side == "low" else 0.15)
			var wall_hi := band.y - 0.5 * robot_w - (0.15 if side == "low" else outer_pad)
			if safe_y >= wall_lo and safe_y <= wall_hi:
				var all_xmin := INF
				var all_xmax := -INF
				for obs in active_obs:
					for p in SensorSuite.obstacle_to_polygon(obs):
						all_xmin = minf(all_xmin, p.x)
						all_xmax = maxf(all_xmax, p.x)
				if is_finite(all_xmin) and is_finite(all_xmax):
					var span_near := (all_xmin - half) if eastbound else (all_xmax + half)
					var span_far := (all_xmax + half) if eastbound else (all_xmin - half)
					return [{"x_near": span_near, "x_far": span_far, "y": safe_y}]

	var entries: Array = []
	for obs in active_obs:
		var poly := SensorSuite.obstacle_to_polygon(obs)
		if poly.size() < 3:
			continue
		var xs_min := INF
		var xs_max := -INF
		for p in poly:
			xs_min = minf(xs_min, p.x)
			xs_max = maxf(xs_max, p.x)
		var x_near := (xs_min - half) if eastbound else (xs_max + half)
		var x_far := (xs_max + half) if eastbound else (xs_min - half)
		var lane_y := _pick_lane_y(band, poly, default_y, robot_w, CORRIDOR_MARGIN_IN)
		if contact_aware_lanes:
			var free_ivs := _free_center_intervals(band, poly, robot_w, CORRIDOR_MARGIN_IN)
			var used_tight_fallback := false
			var used_ultra_tight := false
			if free_ivs.is_empty():
				free_ivs = _free_center_intervals(band, poly, robot_w, 0.05)
				used_tight_fallback = true
			if free_ivs.is_empty() and is_round_chassis and robot_w < 9.5 and controller_mode != "sensed_recovery":
				# Post-nudge narrow corridor on compact round deck: when a plush shifts to leave
				# 8.58-8.60 in (just under 0.05+0.05 symmetric margin), keep >= 0.075 in from rigid
				# walls while squeezing cleanly past the plush instead of nudging it again.
				free_ivs = _free_center_intervals(band, poly, robot_w, 0.005, 0.075)
				used_tight_fallback = not free_ivs.is_empty()
				used_ultra_tight = used_tight_fallback
			if free_ivs.is_empty():
				var flip := bool(_lane_flip_ids.get(str(obs.get("id", "")), false))
				var obs_w := maxf(float(obs.get("width_in", 8.2)), float(obs.get("length_in", 8.55)))
				# When a single plush car sits dead-center (no geometric contact-free pass on Lap 1),
				# keep 0.85 in clear of rigid gray walls for square CCW (0.45 in for CW to avoid east-hairpin
				# head-on wedges and for round chassis which lack protruding corners) so we preserve
				# gray-wall points and cleanly nudge the movable 200 g plush aside on Lap 1.
				var is_cw_dir := _world != null and _world.direction == "cw"
				var lc_margin := (0.45 if (is_cw_dir or is_round_chassis) else 0.85) if (obs_w <= 6.5 and controller_mode != "sensed_recovery") else CORRIDOR_MARGIN_IN
				lane_y = _least_contact_lane_y(band, poly, robot_w, lc_margin, flip)
			elif used_tight_fallback:
				if is_round_chassis and robot_w < 9.5:
					var best_tf: Vector2 = free_ivs[0]
					for iv_tf in free_ivs:
						if (iv_tf.y - iv_tf.x) > (best_tf.y - best_tf.x):
							best_tf = iv_tf
					var wall_pad_tf := 0.075 if used_ultra_tight else 0.16
					var wall_lo_tf := band.x + 0.5 * robot_w + wall_pad_tf
					var wall_hi_tf := band.y - 0.5 * robot_w - wall_pad_tf
					lane_y = clampf(0.5 * (best_tf.x + best_tf.y), maxf(best_tf.x, wall_lo_tf), minf(best_tf.y, wall_hi_tf))
					if maxf(best_tf.x, wall_lo_tf) > minf(best_tf.y, wall_hi_tf):
						lane_y = best_tf.y if (best_tf.y < wall_lo_tf) else best_tf.x
				else:
					lane_y = _widest_interval_center(free_ivs)
			elif is_round_chassis and robot_w < 9.5 and active_obs.size() >= 2:
				# Multi-obstacle S-curve on compact round deck: keep generous obstacle cushion so
				# diagonal lane transitions clear opposing obstacle corners cleanly.
				var best_iv_r: Vector2 = free_ivs[0]
				for iv_r in free_ivs:
					if (iv_r.y - iv_r.x) > (best_iv_r.y - best_iv_r.x):
						best_iv_r = iv_r
				var band_mid := 0.5 * (band.x + band.y)
				var iv_span := best_iv_r.y - best_iv_r.x
				if iv_span > 1.0:
					var pad_r := minf(1.65, 0.5 * iv_span)
					lane_y = clampf(band_mid, best_iv_r.x + pad_r, best_iv_r.y - pad_r)
				else:
					lane_y = _wall_safe_interval_center(band, best_iv_r, robot_w, true)
			else:
				lane_y = _wall_safe_widest_center(band, free_ivs, robot_w, is_round_chassis)
		entries.append({
			"sort_key": xs_min if eastbound else -xs_min,
			"x_near": x_near,
			"x_far": x_far,
			"y": lane_y,
			"poly": poly,
		})

	entries.sort_custom(func(a: Dictionary, b: Dictionary) -> bool: return float(a["sort_key"]) < float(b["sort_key"]))
	return entries


static func _widest_open_band_interval_in_lane(
	band: Vector2,
	lane_center_bounds: Vector2,
	obs_list: Array,
	robot_w: float,
	margin: float
) -> Vector2:
	var half := 0.5 * robot_w + margin
	var lo_lim := maxf(band.x + half, lane_center_bounds.x)
	var hi_lim := minf(band.y - half, lane_center_bounds.y)
	if lo_lim > hi_lim:
		return Vector2(1.0, -1.0)
	var merged: Array[Vector2] = [Vector2(lo_lim, hi_lim)]
	for obs in obs_list:
		var poly := SensorSuite.obstacle_to_polygon(obs)
		var ivs := _free_center_intervals(band, poly, robot_w, margin)
		if ivs.is_empty():
			return Vector2(1.0, -1.0)
		var next_merged: Array[Vector2] = []
		for a in merged:
			for b in ivs:
				var lo := maxf(a.x, b.x)
				var hi := minf(a.y, b.y)
				if lo <= hi:
					next_merged.append(Vector2(lo, hi))
		merged = next_merged
		if merged.is_empty():
			return Vector2(1.0, -1.0)
	var best_iv := merged[0]
	for iv in merged:
		if (iv.y - iv.x) > (best_iv.y - best_iv.x):
			best_iv = iv
	return best_iv


static func _free_center_intervals(band: Vector2, poly: PackedVector2Array, robot_w: float, margin: float, wall_margin: float = -1.0) -> Array[Vector2]:
	var oy0 := INF
	var oy1 := -INF
	for p in poly:
		oy0 = minf(oy0, p.y)
		oy1 = maxf(oy1, p.y)
	var half := 0.5 * robot_w + margin
	var half_w := 0.5 * robot_w + (wall_margin if wall_margin >= 0.0 else margin)
	var lo := band.x + half_w
	var hi := band.y - half_w
	var out: Array[Vector2] = []
	if oy0 - half >= lo:
		out.append(Vector2(lo, minf(hi, oy0 - half)))
	if oy1 + half <= hi:
		out.append(Vector2(maxf(lo, oy1 + half), hi))
	var valid: Array[Vector2] = []
	for iv in out:
		if iv.x <= iv.y:
			valid.append(iv)
	return valid


static func _pick_lane_y(band: Vector2, poly: PackedVector2Array, default_y: float, robot_w: float, margin: float) -> float:
	var ivs := _free_center_intervals(band, poly, robot_w, margin)
	var best_y := default_y
	var best_dist := INF
	for iv in ivs:
		var y := clampf(default_y, iv.x, iv.y)
		var d := absf(y - default_y)
		if d < best_dist:
			best_dist = d
			best_y = y
	return best_y


static func _widest_interval_center(ivs: Array[Vector2]) -> float:
	var best := ivs[0]
	for iv in ivs:
		if (iv.y - iv.x) > (best.y - best.x):
			best = iv
	return 0.5 * (best.x + best.y)


static func _wall_safe_interval_center(band: Vector2, iv: Vector2, robot_w: float, is_round: bool = false) -> float:
	# Caller guarantees iv comes from the full CORRIDOR_MARGIN_IN (0.25 in) obstacle clearance
	# (tight 0.05 in fallback intervals stay dead-centered via _widest_interval_center).
	# Compact cornerless round decks (< 9.5 in) need no square-corner sweep pad: dead-center maximizes
	# both wall and plush clearance simultaneously. 10 in decks keep >= 0.75 in wall pad on wide spans.
	var span := iv.y - iv.x
	if span < 0.25 or (is_round and robot_w < 9.5 and span < 0.70):
		return 0.5 * (iv.x + iv.y)
	var wall_pad := 0.25 if (is_round and robot_w < 9.5) else (0.75 if span >= 1.4 else (0.50 if span >= 0.60 else 0.65))
	var pref_lo := band.x + 0.5 * robot_w + wall_pad
	var pref_hi := band.y - 0.5 * robot_w - wall_pad
	var lo := maxf(iv.x, pref_lo)
	var hi := minf(iv.y, pref_hi)
	if lo <= hi:
		return 0.5 * (lo + hi)
	if iv.y < pref_lo:
		return iv.y
	return iv.x


static func _wall_safe_widest_center(band: Vector2, ivs: Array[Vector2], robot_w: float, is_round: bool = false) -> float:
	var best := ivs[0]
	for iv in ivs:
		if (iv.y - iv.x) > (best.y - best.x):
			best = iv
	return _wall_safe_interval_center(band, best, robot_w, is_round)


static func _widest_open_band_interval(band: Vector2, obs_list: Array, robot_w: float, margin: float) -> Vector2:
	var merged: Array[Vector2] = []
	var has_merged := false
	for obs in obs_list:
		var poly := SensorSuite.obstacle_to_polygon(obs)
		var ivs := _free_center_intervals(band, poly, robot_w, margin)
		if ivs.is_empty():
			return Vector2(1.0, -1.0)
		if not has_merged:
			merged = ivs
			has_merged = true
		else:
			var next_merged: Array[Vector2] = []
			for a in merged:
				for b in ivs:
					var lo := maxf(a.x, b.x)
					var hi := minf(a.y, b.y)
					if lo <= hi:
						next_merged.append(Vector2(lo, hi))
			merged = next_merged
			if merged.is_empty():
				return Vector2(1.0, -1.0)
	if merged.is_empty():
		return Vector2(1.0, -1.0)
	var best_iv := merged[0]
	for iv in merged:
		if (iv.y - iv.x) > (best_iv.y - best_iv.x):
			best_iv = iv
	return best_iv


static func _least_contact_lane_y(band: Vector2, poly: PackedVector2Array, robot_w: float, margin: float, flip: bool = false) -> float:
	var half := 0.5 * robot_w + margin
	var lo := band.x + half
	var hi := band.y - half
	if lo > hi:
		return 0.5 * (band.x + band.y)
	var oy0 := INF
	var oy1 := -INF
	for p in poly:
		oy0 = minf(oy0, p.y)
		oy1 = maxf(oy1, p.y)
	var gap_below := oy0 - band.x
	var gap_above := band.y - oy1
	var pick_lo := gap_below >= gap_above
	if flip:
		pick_lo = not pick_lo
	return lo if pick_lo else hi


static func _widest_open_band(band: Vector2, obs_list: Array, robot_w: float, margin: float) -> float:
	var merged: Array[Vector2] = []
	var has_merged := false
	for obs in obs_list:
		var poly := SensorSuite.obstacle_to_polygon(obs)
		var ivs := _free_center_intervals(band, poly, robot_w, margin)
		if ivs.is_empty():
			return NAN
		if not has_merged:
			merged = ivs
			has_merged = true
		else:
			var next_merged: Array[Vector2] = []
			for a in merged:
				for b in ivs:
					var lo := maxf(a.x, b.x)
					var hi := minf(a.y, b.y)
					if lo <= hi:
						next_merged.append(Vector2(lo, hi))
			merged = next_merged
			if merged.is_empty():
				return NAN
	if merged.is_empty():
		return NAN
	var best_iv := merged[0]
	for iv in merged:
		if (iv.y - iv.x) > (best_iv.y - best_iv.x):
			best_iv = iv
	return 0.5 * (best_iv.x + best_iv.y)


static func _cosine_blend(t: float) -> float:
	var u := clampf(t, 0.0, 1.0)
	return 0.5 * (1.0 - cos(PI * u))


static func _scurve_min_poly_clearance(
	x0: float,
	sign: float,
	bl_s: float,
	bl_e: float,
	y_a: float,
	y_b: float,
	poly_a: PackedVector2Array,
	poly_b: PackedVector2Array
) -> float:
	var min_c := INF
	var span := maxf(1e-6, bl_e - bl_s)
	for k in range(13):
		var t := float(k) / 12.0
		var d := bl_s + span * t
		var x := x0 + sign * d
		var y := y_a + (y_b - y_a) * _cosine_blend(t)
		var ca := SensorSuite.circle_polygon_distance(x, y, 0.0, poly_a)
		var cb := SensorSuite.circle_polygon_distance(x, y, 0.0, poly_b)
		min_c = minf(min_c, minf(ca, cb))
	return min_c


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
	var sign := 1.0 if x1 > x0 else -1.0
	var total := absf(x1 - x0)
	var n := maxi(1, int(roundf(total / ROUTE_STEP)))
	var pts := PackedVector2Array()

	if spans.is_empty():
		for k in range(1, n + 1):
			var d := total * float(k) / float(n)
			var y_val := (y_start + (y_end - y_start) * _cosine_blend(d / maxf(1e-9, total))) if hold_end_dodge else y_start
			pts.append(Vector2(x0 + sign * d, y_val))
		return pts

	var items: Array = []
	for sp in spans:
		var d_near := clampf((float(sp["x_near"]) - x0) * sign, 0.0, total)
		var d_far := clampf((float(sp["x_far"]) - x0) * sign, d_near, total)
		var sp_poly: PackedVector2Array = sp.get("poly", PackedVector2Array()) if (sp.get("poly", null) is PackedVector2Array) else PackedVector2Array()
		items.append({"near": d_near, "far": d_far, "y": float(sp["y"]), "poly": sp_poly})
	items.sort_custom(func(a: Dictionary, b: Dictionary) -> bool: return float(a["near"]) < float(b["near"]))

	var pieces: Array = []
	var prev_d := 0.0
	var prev_y := y_start
	var prev_poly := PackedVector2Array()
	var eff_y_end := y_end
	if hold_end_dodge and not items.is_empty():
		var first_y := float(items[0]["y"])
		var first_wall_hug := first_y < 7.8 or first_y > 40.2
		if float(items[0]["near"]) < (3.0 if first_wall_hug else 10.0):
			prev_y = first_y
		var last_y := float(items[items.size() - 1]["y"])
		var last_wall_hug := last_y < 7.8 or last_y > 40.2
		if total - float(items[items.size() - 1]["far"]) < (3.0 if last_wall_hug else 10.0):
			eff_y_end = last_y
	for it in items:
		var near := float(it["near"])
		var far := float(it["far"])
		var target_y := float(it["y"])
		var curr_poly: PackedVector2Array = it["poly"]
		if (
			hold_end_dodge
			and absf(target_y - prev_y) > 1.5
			and (near - prev_d) < 4.5
			and not pieces.is_empty()
		):
			var last_pc: Array = pieces[pieces.size() - 1]
			if absf(float(last_pc[2]) - float(last_pc[3])) <= 1e-6:
				var last_start := float(last_pc[0])
				var bl_s := clampf(prev_d - 2.0, last_start + 1.0, prev_d)
				var bl_e := clampf(bl_s + 7.5, bl_s + 2.0, maxf(bl_s + 2.0, far - 1.0))
				if compact_round:
					# Center S-curve symmetrically between opposing obstacles so a circular 8.5 in deck
					# clears both inner corners equally instead of overshooting into the second obstacle.
					# When rotated polygons are available, refine (mid_d, half_w) against exact polygon
					# clearance so rotated facing corners don't bias the AABB midpoint into a collision.
					var geom_mid := 0.5 * (prev_d + near)
					var best_mid := geom_mid
					var best_hw := 2.6
					if prev_poly.size() >= 3 and curr_poly.size() >= 3:
						var base_s := clampf(geom_mid - 2.6, last_start + 1.0, prev_d)
						var base_e := clampf(geom_mid + 2.6, base_s + 2.0, maxf(base_s + 2.0, far - 1.0))
						var best_c := _scurve_min_poly_clearance(x0, sign, base_s, base_e, prev_y, target_y, prev_poly, curr_poly) + 0.05
						for hw_cand in [2.6, 3.2]:
							var hwf := float(hw_cand)
							for sh_i in range(-8, 9):
								var cmid := geom_mid + float(sh_i) * 0.25
								var cs := clampf(cmid - hwf, last_start + 1.0, prev_d)
								var ce := clampf(cmid + hwf, cs + 2.0, maxf(cs + 2.0, far - 1.0))
								if ce <= far and cs >= last_start:
									var cc := _scurve_min_poly_clearance(x0, sign, cs, ce, prev_y, target_y, prev_poly, curr_poly)
									if cc > best_c + 0.01:
										best_c = cc
										best_mid = cmid
										best_hw = hwf
					var mid_d := best_mid - sensed_scurve_lead_in
					bl_s = clampf(mid_d - best_hw, last_start + 1.0, prev_d)
					bl_e = clampf(mid_d + best_hw, bl_s + 2.0, maxf(bl_s + 2.0, far - 1.0))
				if bl_e <= far and bl_s >= last_start:
					last_pc[1] = bl_s
					pieces.append([bl_s, bl_e, prev_y, target_y])
					if far > bl_e:
						pieces.append([bl_e, far, target_y, target_y])
					prev_d = far
					prev_y = target_y
					prev_poly = curr_poly
					continue
		if near - prev_d < min_blend_in:
			if far > prev_d:
				pieces.append([prev_d, far, prev_y, target_y])
			prev_d = far
			prev_y = target_y
			prev_poly = curr_poly
			continue
		var bl := minf(blend_in, near - prev_d)
		var bl_start := near - bl
		if bl_start > prev_d:
			pieces.append([prev_d, bl_start, prev_y, prev_y])
		if near > bl_start:
			pieces.append([bl_start, near, prev_y, target_y])
		if far > near:
			pieces.append([near, far, target_y, target_y])
		prev_d = far
		prev_y = target_y
		prev_poly = curr_poly

	if total > prev_d:
		pieces.append([prev_d, total, prev_y, eff_y_end])
	if pieces.is_empty():
		pieces.append([0.0, total, prev_y, eff_y_end])

	for k in range(1, n + 1):
		var d := total * float(k) / float(n)
		var y_val := eff_y_end
		for pc in pieces:
			if d >= float(pc[0]) - 1e-9 and d <= float(pc[1]) + 1e-9:
				var span := maxf(1e-9, float(pc[1]) - float(pc[0]))
				y_val = float(pc[2]) + (float(pc[3]) - float(pc[2])) * _cosine_blend((d - float(pc[0])) / span)
				break
		pts.append(Vector2(x0 + sign * d, y_val))

	if not hold_end_dodge:
		var exit_n := maxi(1, int(roundf(blend_in / ROUTE_STEP)))
		if pts.size() > exit_n:
			var anchor_y := pts[pts.size() - exit_n - 1].y
			for j in range(exit_n):
				var idx := pts.size() - exit_n + j
				var t := float(j + 1) / float(exit_n)
				pts[idx] = Vector2(pts[idx].x, anchor_y + (y_end - anchor_y) * _cosine_blend(t))

	return pts


static func _line_pts(p0: Vector2, p1: Vector2) -> PackedVector2Array:
	var n := maxi(1, int(p0.distance_to(p1) / ROUTE_STEP))
	var out := PackedVector2Array()
	for k in range(1, n + 1):
		out.append(p0.lerp(p1, float(k) / float(n)))
	return out


static func _polyline(waypoints: Array) -> PackedVector2Array:
	var out := PackedVector2Array()
	for i in range(waypoints.size() - 1):
		out.append_array(_line_pts(waypoints[i], waypoints[i + 1]))
	return out


static func _arc_pts(center: Vector2, a0: float, a1: float) -> PackedVector2Array:
	var n := maxi(2, int(absf(a1 - a0) * R_TURN / ROUTE_STEP))
	var out := PackedVector2Array()
	for k in range(1, n + 1):
		var a := a0 + (a1 - a0) * float(k) / float(n)
		out.append(Vector2(center.x + R_TURN * cos(a), center.y + R_TURN * sin(a)))
	return out


static func _arc_pts_r(center: Vector2, a0: float, a1: float, radius: float) -> PackedVector2Array:
	var n := maxi(2, int(absf(a1 - a0) * radius / ROUTE_STEP))
	var out := PackedVector2Array()
	for k in range(1, n + 1):
		var a := a0 + (a1 - a0) * float(k) / float(n)
		out.append(Vector2(center.x + radius * cos(a), center.y + radius * sin(a)))
	return out


static func _quarter_ellipse_pts(center: Vector2, a0: float, a1: float, rx: float, ry: float) -> PackedVector2Array:
	if ry > rx + 1e-4:
		var dy := ry - rx
		var y_sign := 1.0 if (sin(a0) + sin(a1)) >= 0.0 else -1.0
		var x_sign := 1.0 if (cos(a0) + cos(a1)) >= 0.0 else -1.0
		var arc_center := Vector2(center.x, center.y + y_sign * dy)
		var apex := Vector2(center.x + x_sign * rx, center.y)
		var join := Vector2(center.x + x_sign * rx, center.y + y_sign * dy)
		var out_f := PackedVector2Array()
		if absf(sin(a0)) < 0.5:
			out_f.append_array(_line_pts(apex, join))
			out_f.append_array(_arc_pts_r(arc_center, a0, a1, rx))
		else:
			out_f.append_array(_arc_pts_r(arc_center, a0, a1, rx))
			out_f.append_array(_line_pts(join, apex))
		return out_f
	var r_eff := maxf(rx, ry)
	var n := maxi(2, int(absf(a1 - a0) * r_eff / ROUTE_STEP))
	var out := PackedVector2Array()
	for k in range(1, n + 1):
		var a := a0 + (a1 - a0) * float(k) / float(n)
		out.append(Vector2(center.x + rx * cos(a), center.y + ry * sin(a)))
	return out


static func _choose_arc_radius(center: Vector2, east: bool, obs_list: Array, robot_w: float, allow_tight_east: bool = false) -> float:
	var candidates: Array[float] = [7.5, 8.75, 6.75]
	if (not east) or allow_tight_east:
		candidates = [7.5, 8.75, 6.75, 5.5]
	var h := 0.5 * robot_w + CORRIDOR_MARGIN_IN
	var zone_intervals: Array[Vector2] = []
	for obs in obs_list:
		var poly := SensorSuite.obstacle_to_polygon(obs)
		if poly.size() < 3:
			continue
		var in_zone := false
		for p in poly:
			if (p.x > center.x) if east else (p.x < center.x):
				in_zone = true
				break
		if not in_zone:
			continue
		var samples: Array[Vector2] = []
		var c_sum := Vector2.ZERO
		var n := poly.size()
		for i in range(n):
			var vi := poly[i]
			var vj := poly[(i + 1) % n]
			samples.append(vi)
			samples.append(0.5 * (vi + vj))
			c_sum += vi
		samples.append(c_sum / float(n))
		var dmin := INF
		var dmax := -INF
		for sp in samples:
			if (sp.x > center.x) if east else (sp.x < center.x):
				var d := sp.distance_to(center)
				dmin = minf(dmin, d)
				dmax = maxf(dmax, d)
		if dmin <= dmax:
			zone_intervals.append(Vector2(dmin, dmax))
	if zone_intervals.is_empty():
		return R_TURN
	var best_r := candidates[0]
	var best_cost := INF
	for cand_r in candidates:
		var cost := 0.0
		for iv in zone_intervals:
			cost += maxf(0.0, minf(cand_r + h, iv.y) - maxf(cand_r - h, iv.x))
		if cost < best_cost:
			best_cost = cost
			best_r = cand_r
	return best_r


func _set_route_for_phase(p: String) -> void:
	var mapping := {
		"ENTER": "ENTER",
		"LAP": "LAP",
		"TO_PIT": "TO_PIT",
		"EXIT_PIT": "EXIT_PIT",
		"PARK": "PARK",
	}
	if mapping.has(p):
		var target_name := str(mapping[p])
		if target_name != _route_name or p == "LAP":
			var was_enter := (_route_name == "ENTER")
			_route_name = target_name
			_route_index = 0
			_route_done = false
			if p == "LAP" and was_enter and contact_aware_lanes and _world != null and _world.direction == "cw" and _routes.has("LAP"):
				var lap_r: RoutePath = _routes["LAP"]
				if not lap_r.pts.is_empty():
					_route_index = lap_r.nearest(42.5, _cw_merge_y, 0, mini(80, lap_r.pts.size()))
			if (p in ["TO_PIT", "PARK"]) and pit_align_entry:
				_pit_stage = "approach"
			else:
				_pit_stage = ""
			if p == "EXIT_PIT":
				_exit_pit_replanned = false
				_exit_pit_cleared_rails = false
			elif p in ["TO_PIT", "PARK"]:
				_to_pit_replanned = false
	else:
		_pit_stage = ""


func _pit_corner_and_goal() -> Array:
	var box := {"x0": 1.0, "y0": 3.0, "x1": 13.0, "y1": 15.0, "center_in": Vector2(7.0, 9.0)}
	if _world != null:
		var found := _world.get_pit_box(_resolved_box)
		if not found.is_empty():
			box = found
	var box_cy := 0.5 * (float(box["y0"]) + float(box["y1"]))
	if pit_align_entry:
		if _phase == "TO_PIT" and _attempt_exchange and physical_exchange and (_cfg == null or _cfg.has_pickup):
			var drop_x := float(box["x0"]) + 10.8
			# Boxes 1-2: drop at box_cy + 1.5 (4.5 in inside north box boundary so entering for the
			# blue tire at box_cy - 2.0 never nudges the red tire outside the box).
			# Box 3: center is y=39.0 (north wall inner face y=47.0); keep pivot <= 39.25 for 10 in
			# square decks (half-diagonal 7.07 in), while compact round decks (< 9.5 in, r <= 4.25 in)
			# rotate cleanly at box_cy + 1.5 (40.5 + 4.25 = 44.75 < 47.0) well north of the blue tire.
			var compact_round := _cfg != null and _cfg.chassis_shape == "round" and _cfg.chassis_width_in < 9.5
			var drop_y := (box_cy + 1.5) if (_resolved_box != 3 or compact_round) else minf(box_cy + 0.25, 39.25)
			return [Vector2(PIT_LANE_X, drop_y), Vector2(drop_x, drop_y)]
		if _phase == "PARK":
			# fork_and_54mm_gate (skid_z=2.68 in) and Box 3 park dead-center on box_cy - 2.0 so front
			# skids straddle the 52 mm pit rails symmetrically with 1.66 in clearance on both sides.
			# compliant_roller_scoop has a wider intake (skid_z=3.31 in), so Boxes 1-2 can park along
			# box_cy - 0.5 (clear of both rails and any floor-seated tire ahead of the rails).
			var wide_scoop := _cfg != null and _cfg.mechanism_id == "compliant_roller_scoop" and _resolved_box != 3
			var park_y := (box_cy - 0.5) if wide_scoop else (box_cy - 2.0)
			var park_x := float(box["x0"]) + 6.4
			return [Vector2(PIT_LANE_X, park_y), Vector2(park_x, park_y)]
	var goal := Vector2(float(box["x0"]) + 7.6, box_cy)
	var corner := Vector2(PIT_LANE_X, box_cy)
	return [corner, goal]


func _target_for_pose(pose_in: Vector3, lookahead: float = 4.0) -> Dictionary:
	if _route_name.is_empty() or not _routes.has(_route_name):
		return {"point": Vector2(pose_in.x, pose_in.y), "remaining": 0.0}
	var r: RoutePath = _routes[_route_name]
	if r.pts.is_empty():
		return {"point": Vector2(pose_in.x, pose_in.y), "remaining": 0.0}
	var idx := clampi(_route_index, 0, r.pts.size() - 1)
	var s_cur := r.s[idx]
	return {
		"point": r.at(s_cur + lookahead),
		"remaining": maxf(0.0, r.length - s_cur),
	}


func _advance_route_for_pose(pose_in: Vector3) -> void:
	if _route_name.is_empty() or _route_done or not _routes.has(_route_name):
		return
	var r: RoutePath = _routes[_route_name]
	if r.pts.is_empty():
		return
	_route_index = r.nearest(pose_in.x, pose_in.y, _route_index)
	var end_pt := r.pts[r.pts.size() - 1]
	if _route_index >= r.pts.size() - 2 and Vector2(pose_in.x, pose_in.y).distance_to(end_pt) < 1.25:
		_route_done = true


func _maybe_replan_sensed(pose_in: Vector3) -> void:
	var vehs := _vmap.vehicles()
	var count_increased := vehs.size() > _replanned_vehicle_count
	var side := "low" if pose_in.y < 24.0 else "high"
	var direction := _world.direction if _world != null else "ccw"
	var eastbound := (side == "low" and direction == "ccw") or (side == "high" and direction == "cw")
	var lookahead := 38.0 if _sensed_precision_mode else REPLAN_LOOKAHEAD_IN
	var ahead := false
	var shifted_ahead := false
	for v in vehs:
		if str(v.get("side", "")) != side:
			continue
		var vx := float(v["cx_in"])
		var vy := float(v["cy_in"])
		var dx := (vx - pose_in.x) if eastbound else (pose_in.x - vx)
		if dx > 0.0 and dx <= lookahead:
			ahead = true
			if _sensed_precision_mode:
				var vid := str(v.get("id", ""))
				if not _last_sensed_centers.has(vid):
					shifted_ahead = true
				else:
					var prev_p: Vector2 = _last_sensed_centers[vid]
					if prev_p.distance_to(Vector2(vx, vy)) >= 0.75:
						shifted_ahead = true
	if not count_increased:
		if not _sensed_precision_mode or not shifted_ahead or (_t - _last_sensed_replan_t) < 0.25:
			return
	if not ahead:
		return

	_replanned_vehicle_count = vehs.size()
	_last_sensed_replan_t = _t
	_last_sensed_centers.clear()
	for v in vehs:
		_last_sensed_centers[str(v.get("id", ""))] = Vector2(float(v["cx_in"]), float(v["cy_in"]))
	var old_s := 0.0
	if _routes.has("LAP"):
		var old_r: RoutePath = _routes["LAP"]
		if not old_r.s.is_empty():
			old_s = old_r.s[clampi(_route_index, 0, old_r.s.size() - 1)]
	_rebuild_lap_route(vehs)
	var new_r: RoutePath = _routes["LAP"]
	if not new_r.s.is_empty():
		var best_i := 0
		var best_diff := INF
		for i in range(new_r.s.size()):
			var diff := absf(new_r.s[i] - old_s)
			if diff < best_diff:
				best_diff = diff
				best_i = i
		if contact_aware_lanes:
			_route_index = new_r.nearest(pose_in.x, pose_in.y, maxi(0, best_i - 30), 60)
		else:
			_route_index = best_i
		_route_done = false
	_replan_count += 1


func _maybe_replan_sensed_cw_enter(pose_in: Vector3) -> void:
	if not contact_aware_lanes or _world == null or _world.direction != "cw":
		return
	if pose_in.x < 24.0 or pose_in.x > 41.5:
		return
	var vehs := _vmap.vehicles()
	if vehs.is_empty():
		return
	var high_near := false
	for v in vehs:
		if str(v.get("side", "")) == "high":
			var vx := float(v["cx_in"])
			if vx >= 40.0 and vx <= 51.0:
				high_near = true
				break
	if not high_near:
		return
	if (_t - _last_sensed_replan_t) < 0.25 and vehs.size() <= _replanned_vehicle_count:
		return
	_rebuild_lap_route(vehs)
	var new_merge_y := _compute_cw_merge_y(vehs)
	if absf(new_merge_y - _cw_merge_y) < 0.5:
		return
	_cw_merge_y = new_merge_y
	_replanned_vehicle_count = vehs.size()
	_last_sensed_replan_t = _t
	var cur_p := Vector2(pose_in.x, pose_in.y)
	var mid_x := maxf(cur_p.x + 2.0, minf(39.5, 0.5 * (cur_p.x + 42.5)))
	var cw_pts := _polyline([
		cur_p,
		Vector2(mid_x, lerpf(cur_p.y, _cw_merge_y, 0.60)),
		Vector2(42.5, _cw_merge_y),
	])
	var new_enter := RoutePath.new(cw_pts)
	_routes["ENTER"] = new_enter
	if _route_name == "ENTER":
		_route_index = 0
		_route_done = false
	_replan_count += 1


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
		var need_m := (1.0 - LAP_TOLERANCE) * (_lap_length_in * RobotConfig.IN_TO_M)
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
				# Replan next lap from live displaced plush positions in live classical/modern-RL runs, or
				# from ray-cleared VehicleMap clusters in live sensed_recovery, so cars bumped aside
				# on Lap 1 are cleanly bypassed on Laps 2-3.
				if contact_aware_lanes and (controller_mode in ["classical", "rl_single_plush_policy", "rl_compact_8_5_policy", "custom_rl_policy"]) and state.has("plush_obstacles_live"):
					_rebuild_lap_route(state["plush_obstacles_live"] as Array)
				elif contact_aware_lanes and controller_mode == "sensed_recovery":
					var cur_sensed := _vmap.vehicles()
					_replanned_vehicle_count = cur_sensed.size()
					_rebuild_lap_route(cur_sensed)
				_route_index = 0
				_route_done = false

	elif _phase == "TO_PIT":
		if _route_done or bool(state.get("at_pit_box", false)):
			if not _attempt_exchange or (_cfg != null and not _cfg.has_pickup):
				_exchange_result = "skipped"
				_phase = "EXIT_PIT"
			else:
				_exchange_attempt = 1
				_align_retries = 0
				_exchange_started_s = _t
				_exchange_subphase = "lower_lift" if physical_exchange else "timed_wait"
				_subphase_t = 0.0
				_exchange_drop_anchor_in = Vector2(pose_in.x, pose_in.y)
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
				_replanned_vehicle_count = cur_sensed_exit.size()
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
	if not physical_exchange:
		if (_t - _exchange_started_s) >= EXCHANGE_S:
			_exchange_result = "done" if _exchange_success_sim else "bailed out"
			_events["exchange_done"] = _t
			_exchange_subphase = "complete"
			_phase = "EXIT_PIT"
		return

	_subphase_t += dt
	var live_tire := state.has("blue_tire_in_intake")
	var box := _world.get_pit_box(_resolved_box) if _world != null else {"x0": 1.0, "y0": 3.0, "x1": 13.0, "y1": 15.0, "center_in": Vector2(7.0, 9.0)}
	var box_c: Vector2 = box.get("center_in", Vector2(7.0, 9.0))
	var blue_target: Vector2 = state.get("blue_tire_pos_in", Vector2(float(box["x0"]) + 4.5, box_c.y - 2.0))

	if _exchange_subphase == "lower_lift":
		if lift_m <= 0.008 or _subphase_t >= 0.45:
			_exchange_subphase = "open_gate"
			_subphase_t = 0.0
	elif _exchange_subphase == "open_gate":
		if gate_open >= 0.90 or _subphase_t >= 0.45:
			_exchange_subphase = "back_off_red"
			_exchange_drop_anchor_in = Vector2(pose_in.x, pose_in.y)
			_subphase_t = 0.0
	elif _exchange_subphase == "back_off_red":
		var backed_dist := Vector2(pose_in.x, pose_in.y).distance_to(_exchange_drop_anchor_in)
		if live_tire:
			var red_out := true
			if _cfg != null and _cfg.chassis_length_in < 9.5 and state.has("red_tire_pos_in"):
				var local_red := SensorSuite.to_local(pose_in, state["red_tire_pos_in"] as Vector2)
				var pocket_off_r := minf(FORK_POCKET_OFFSET_IN, maxf(1.97, 0.5 * _cfg.chassis_length_in - 1.732))
				red_out = local_red.x > pocket_off_r + 1.9 or absf(local_red.y) > 2.2
			var red_clear := (not bool(state.get("red_tire_carried", false))) and (
				(pose_in.x >= BLUE_STAGE_X_IN and red_out)
				or (backed_dist >= 3.6 and red_out)
				or _subphase_t >= 1.35
			)
			if red_clear:
				_exchange_subphase = "stage_blue"
				_subphase_t = 0.0
		else:
			var red_released := not bool(state["red_tire_carried"]) if state.has("red_tire_carried") else (backed_dist >= 2.5 or _subphase_t >= 0.65)
			if red_released:
				if not state.has("red_tire_carried"):
					_red_tire_carried = false
					_red_dropped = true
					_red_tire_last_pos_in = _exchange_drop_anchor_in
					_evaluate_red_drop_credit(_red_tire_last_pos_in, state)
				_exchange_subphase = "align_blue"
				_subphase_t = 0.0
	elif _exchange_subphase == "stage_blue":
		var stage_pt := Vector2(BLUE_STAGE_X_IN, blue_target.y)
		var heading_err := absf(SensorSuite.wrap_angle(PI - pose_in.z))
		var staged := (
			absf(pose_in.y - blue_target.y) <= 0.45
			and absf(pose_in.x - stage_pt.x) <= 2.2
			and heading_err <= 0.10
		)
		if staged or _subphase_t >= 3.2:
			_exchange_subphase = "align_blue"
			_subphase_t = 0.0
	elif _exchange_subphase == "align_blue":
		var dist_to_blue := Vector2(pose_in.x, pose_in.y).distance_to(blue_target)
		var in_intake := bool(state.get("blue_tire_in_intake", false))
		if live_tire:
			var local_blue := SensorSuite.to_local(pose_in, blue_target)
			var pocket_off_in := FORK_POCKET_OFFSET_IN if _cfg == null else minf(FORK_POCKET_OFFSET_IN, maxf(1.97, 0.5 * _cfg.chassis_length_in - 1.732))
			var settled_in_pocket := (_subphase_t >= 2.15 and absf(local_blue.y) <= 0.30 and absf(_sim_v_in_s) < 0.8)
			var seated_tol_x := 0.30 if settled_in_pocket else 0.122
			var pocket_seated := (not state.has("blue_tire_pos_in")) or (local_blue.x <= pocket_off_in + seated_tol_x and absf(local_blue.y) <= 1.35)
			if in_intake and pocket_seated:
				_exchange_subphase = "close_gate"
				_subphase_t = 0.0
			elif _subphase_t >= 2.5:
				if _align_retries < 2:
					_align_retries += 1
					_exchange_subphase = "back_off_blue"
				else:
					_exchange_result = "bailed out"
					_exchange_subphase = "back_off_blue_bail"
				_subphase_t = 0.0
		else:
			if in_intake or dist_to_blue <= 2.2 or _subphase_t >= 2.5:
				_exchange_subphase = "close_gate"
				_subphase_t = 0.0
	elif _exchange_subphase == "back_off_blue":
		if _subphase_t >= BLUE_BACKOFF_S:
			_exchange_subphase = "stage_blue" if live_tire else "align_blue"
			_subphase_t = 0.0
	elif _exchange_subphase == "back_off_blue_bail":
		if _subphase_t >= BLUE_BACKOFF_S:
			_exchange_subphase = "bailed_out"
			_phase = "EXIT_PIT"
	elif _exchange_subphase == "close_gate":
		if live_tire and float(state.get("tilt_deg", 0.0)) > EXCHANGE_TILT_ABORT_DEG:
			_exchange_result = "bailed out"
			_exchange_subphase = "back_off_blue_bail"
			_subphase_t = 0.0
		elif gate_open <= 0.10 or _subphase_t >= 0.45:
			_exchange_subphase = "lift_blue"
			_subphase_t = 0.0
	elif _exchange_subphase == "lift_blue":
		var already_carried := bool(state.get("blue_tire_carried", false))
		if live_tire and not already_carried and float(state.get("tilt_deg", 0.0)) > EXCHANGE_TILT_ABORT_DEG:
			_exchange_result = "bailed out"
			_exchange_subphase = "back_off_blue_bail"
			_subphase_t = 0.0
		elif lift_m >= 0.035 or _subphase_t >= 0.50:
			var acquired := bool(state.get("blue_tire_carried", _exchange_success_sim))
			if acquired:
				_blue_acquired = true
				_blue_tire_carried = true
				_blue_revoked = false
				var src_box := int(state.get("blue_tire_source_box", _resolved_box))
				_blue_source_location = "assigned_box" if src_box == _resolved_box else ("other_box" if src_box > 0 else "other_area")
				_exchange_result = "done"
				_events["exchange_done"] = _t
				_exchange_subphase = "complete"
				_phase = "EXIT_PIT"
			elif _exchange_attempt < _max_exchange_attempts:
				_exchange_attempt += 1
				_exchange_subphase = "open_gate"
				_subphase_t = 0.0
			else:
				_exchange_result = "bailed out"
				_exchange_subphase = "bailed_out"
				_phase = "EXIT_PIT"

	if (_t - _exchange_started_s) >= EXCHANGE_BUDGET_S and _phase == "EXCHANGE":
		_exchange_result = "bailed out"
		_exchange_subphase = "bailed_out"
		_phase = "EXIT_PIT"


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
		if _recovery_phase == "reverse":
			return {
				"v_cmd": _recovery_v,
				"w_cmd": _recovery_w,
				"lift_target_m": lift_target_m,
				"gate_target_open": gate_target_open,
			}
		elif _recovery_phase == "reaim":
			var tp_rec: Vector2 = _target_for_pose(pose_in, 4.0)["point"]
			var alpha_rec := SensorSuite.wrap_angle(atan2(tp_rec.y - pose_in.y, tp_rec.x - pose_in.x) - pose_in.z)
			return {
				"v_cmd": 0.0,
				"w_cmd": 0.8 * signf(alpha_rec),
				"lift_target_m": lift_target_m,
				"gate_target_open": gate_target_open,
			}

	if pit_align_entry and (_phase in ["TO_PIT", "PARK"]) and not _route_done and not _pit_stage.is_empty():
		var pc := _pit_entry_command(pose_in, lift_target_m, gate_target_open)
		if not pc.is_empty():
			return pc

	# In EXIT_PIT after physical exchange, reverse east out of the pit box and off the 14 mm
	# pit rails before spinning toward the exit doorway (prevents rail snags, red-tire kicks, and box wall clips).
	# For Box 1 (blue tire at y=7.0, south wall at y=1.0), after clearing the rails (x >= 14.0), arc gently
	# east-north in reverse to y >= 8.55 so a 10 in square chassis (half-diag 7.07 in) never clips y=1.0 on pivot.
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

	# Classical & sensed_recovery route follower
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
	var pos := Vector2(pose_in.x, pose_in.y)
	var d := pos.distance_to(c_pt)
	var alpha := SensorSuite.wrap_angle(atan2(c_pt.y - pose_in.y, c_pt.x - pose_in.x) - pose_in.z)
	if absf(alpha) > deg_to_rad(60.0):
		return {
			"v_cmd": 0.0,
			"w_cmd": 1.0 if alpha >= 0.0 else -1.0,
			"lift_target_m": lift,
			"gate_target_open": gate,
		}
	var v_in := minf(0.4 * _cruise_in_s, sqrt(2.0 * _a_max_in_s2 * 0.5 * d) + 0.5)
	var v_cmd := maxf(MIN_DRIVE_CMD, clampf(v_in / maxf(1e-6, _v_max_in_s), -1.0, 1.0))
	var w_cmd := clampf((2.0 * v_in * sin(alpha) / maxf(d, 1.5)) / maxf(1e-6, _w_max_rad_s), -1.0, 1.0)
	return {
		"v_cmd": v_cmd,
		"w_cmd": w_cmd,
		"lift_target_m": lift,
		"gate_target_open": gate,
	}


func _pit_entry_command(pose_in: Vector3, lift: float, gate: float) -> Dictionary:
	var pos := Vector2(pose_in.x, pose_in.y)
	var hv := Vector2(cos(pose_in.z), sin(pose_in.z))
	var cg := _pit_corner_and_goal()
	var c_pt: Vector2 = cg[0]
	var g_pt: Vector2 = cg[1]

	if _pit_stage == "approach":
		if pos.distance_to(c_pt) < 6.0:
			_pit_stage = "to_corner"
		else:
			return {}

	if _pit_stage == "to_corner":
		var d := pos.distance_to(c_pt)
		if d < 1.5 or (d < 3.0 and hv.dot(c_pt - pos) < 0.0):
			_pit_stage = "align"
		else:
			return _drive_to_pit_corner(pose_in, c_pt, lift, gate)

	if _pit_stage == "align":
		var h := atan2(g_pt.y - c_pt.y, g_pt.x - c_pt.x)
		var err := SensorSuite.wrap_angle(h - pose_in.z)
		if absf(err) < 0.08:
			_pit_stage = "enter"
		else:
			var w_align := signf(err) * clampf(2.0 * absf(err), 0.35, 0.8)
			return {
				"v_cmd": 0.0,
				"w_cmd": w_align,
				"lift_target_m": lift,
				"gate_target_open": gate,
			}

	if _pit_stage == "enter":
		var u := (g_pt - c_pt).normalized()
		var along := (pos - c_pt).dot(u)
		var lateral := absf((pos - c_pt).cross(u))
		if lateral > 1.8:
			_pit_stage = "to_corner"
			return _drive_to_pit_corner(pose_in, c_pt, lift, gate)
		var dist_g := pos.distance_to(g_pt)
		var stop_d := 0.55 if _phase == "PARK" else 1.25
		if dist_g < stop_d:
			_route_done = true
			return {
				"v_cmd": 0.0,
				"w_cmd": 0.0,
				"lift_target_m": lift,
				"gate_target_open": gate,
			}
		var t_pt := c_pt + u * minf(along + 3.0, (g_pt - c_pt).length())
		var alpha_e := SensorSuite.wrap_angle(atan2(t_pt.y - pose_in.y, t_pt.x - pose_in.x) - pose_in.z)
		var v_in_e := minf(0.4 * _cruise_in_s, sqrt(2.0 * _a_max_in_s2 * 0.5 * dist_g) + 0.5)
		var v_cmd_e := maxf(MIN_DRIVE_CMD, clampf(v_in_e / maxf(1e-6, _v_max_in_s), -1.0, 1.0))
		var w_cmd_e := clampf((2.0 * v_in_e * sin(alpha_e) / 3.0) / maxf(1e-6, _w_max_rad_s), -1.0, 1.0)
		return {
			"v_cmd": v_cmd_e,
			"w_cmd": w_cmd_e,
			"lift_target_m": lift,
			"gate_target_open": gate,
		}

	return {}


func _update_stall_watchdog(state: Dictionary, pose_in: Vector3, cmd: Dictionary, dt: float) -> void:
	var pos := Vector2(pose_in.x, pose_in.y)
	if not _recovery_phase.is_empty():
		_recovery_t += dt
		if _recovery_phase == "reverse":
			if _recovery_t >= RECOVERY_REVERSE_S:
				if state.has("plush_obstacles_live") and pos.distance_to(_stall_anchor_pos) < 0.35:
					_last_rev_stuck = true
					_rev_stuck_streak += 1
					_stall_spot_count += 1
					if _stall_spot_count > MAX_RECOVERIES_PER_SPOT:
						_enter_stopped("stuck")
						return
				else:
					_last_rev_stuck = false
					_rev_stuck_streak = 0
				_recovery_phase = "reaim"
				_recovery_t = 0.0
		elif _recovery_phase == "reaim":
			var tp: Vector2 = _target_for_pose(pose_in, 4.0)["point"]
			var alpha := SensorSuite.wrap_angle(atan2(tp.y - pose_in.y, tp.x - pose_in.x) - pose_in.z)
			if absf(alpha) < 0.25 or _recovery_t >= RECOVERY_REAIM_MAX_S:
				_recovery_phase = ""
				_recovery_t = 0.0
				_stall_anchor_pos = pos
				_stall_anchor_heading = pose_in.z
				_stall_anchor_t = _t
				_trans_stall_anchor_pos = pos
				_trans_stall_t = _t
		return

	if _stall_spot_count > 0 and pos.distance_to(_stall_spot) > STALL_SPOT_RADIUS_IN * 2.5:
		_stall_spot_count = 0
		_last_rev_stuck = false
		_rev_stuck_streak = 0

	var commanding_motion := absf(float(cmd.get("v_cmd", 0.0))) >= 0.08 or absf(float(cmd.get("w_cmd", 0.0))) >= 0.3
	if not commanding_motion or pos.distance_to(_trans_stall_anchor_pos) >= SPIN_STALL_MIN_PROGRESS_IN:
		_trans_stall_anchor_pos = pos
		_trans_stall_t = _t
	var spin_stalled := state.has("plush_obstacles_live") and commanding_motion and (_t - _trans_stall_t) >= 4.5
	if (
		not spin_stalled
		and (
			not commanding_motion
			or pos.distance_to(_stall_anchor_pos) >= STALL_MIN_PROGRESS_IN
			or absf(SensorSuite.wrap_angle(pose_in.z - _stall_anchor_heading)) >= STALL_MIN_TURN_RAD
		)
	):
		_stall_anchor_pos = pos
		_stall_anchor_heading = pose_in.z
		_stall_anchor_t = _t
		return

	if (_t - _stall_anchor_t) >= STALL_WINDOW_S or spin_stalled:
		_trans_stall_anchor_pos = pos
		_trans_stall_t = _t
		_stall_recoveries += 1
		_events["stall_recovery_%d" % _stall_recoveries] = _t
		if _stall_spot_count > 0 and pos.distance_to(_stall_spot) <= STALL_SPOT_RADIUS_IN:
			_stall_spot_count += 1
		else:
			_stall_spot = pos
			_stall_spot_count = 1

		if _stall_spot_count > MAX_RECOVERIES_PER_SPOT:
			_enter_stopped("stuck")
			return

		if pit_align_entry and (_phase in ["TO_PIT", "PARK"]):
			var cg := _pit_corner_and_goal()
			var c_pt: Vector2 = cg[0]
			_pit_stage = "to_corner" if pos.distance_to(c_pt) < 10.0 else "approach"

		var nearest_obs: Dictionary = {}
		var nearest_dist := 14.0
		var raw_live_obs: Variant = state.get("plush_obstacles_live", [])
		if raw_live_obs is Array:
			for obs_v in (raw_live_obs as Array):
				if not (obs_v is Dictionary):
					continue
				var obs_d: Dictionary = obs_v
				var oc := Vector2(float(obs_d.get("cx_in", 0.0)), float(obs_d.get("cy_in", 0.0)))
				var od := pos.distance_to(oc)
				if od <= nearest_dist:
					nearest_dist = od
					nearest_obs = obs_d

		var hv := Vector2(cos(pose_in.z), sin(pose_in.z))
		if _last_rev_stuck:
			# Corner-wedged square chassis: first try straight-back unjam (w=0), then opposite-yaw unjam.
			_recovery_v = -0.55
			if _rev_stuck_streak % 2 == 1:
				_recovery_w = 0.0
			else:
				_recovery_w = -0.65 * _last_recovery_w_sign
				_last_recovery_w_sign = -_last_recovery_w_sign
		else:
			_recovery_v = -0.50 if _stall_spot_count >= 2 else -0.35
			if _stall_spot_count >= 2:
				# Repeat stall at the same spot: alternate reverse yaw sign instead of repeating
				# the exact same reverse-and-re-wedge trajectory against a jammed plush box.
				_recovery_w = -0.65 * _last_recovery_w_sign
			elif not nearest_obs.is_empty():
				var obs_c := Vector2(float(nearest_obs.get("cx_in", 0.0)), float(nearest_obs.get("cy_in", 0.0)))
				var cross := hv.cross(obs_c - pos)
				_recovery_w = -0.5 * signf(cross) if absf(cross) > 1e-9 else 0.5
			else:
				_recovery_w = 0.5 if (_stall_spot_count % 2 == 1) else -0.5
			if absf(_recovery_w) > 1e-6:
				_last_recovery_w_sign = signf(_recovery_w)

		_recovery_phase = "reverse"
		_recovery_t = 0.0

		if _phase == "LAP" and state.has("plush_obstacles_live"):
			if not nearest_obs.is_empty():
				var obs_id := str(nearest_obs.get("id", ""))
				var obs_cx := float(nearest_obs.get("cx_in", 0.0))
				if not obs_id.is_empty() and obs_cx >= 40.0 and obs_cx <= 84.0:
					_lane_flip_ids[obs_id] = not bool(_lane_flip_ids.get(obs_id, false))
			var old_s := 0.0
			var old_len := 1.0
			if _routes.has("LAP"):
				var old_r: RoutePath = _routes["LAP"]
				if not old_r.s.is_empty():
					old_s = old_r.s[clampi(_route_index, 0, old_r.s.size() - 1)]
					old_len = maxf(1.0, old_r.length)
			var live_obs: Array = []
			var raw_live: Variant = state["plush_obstacles_live"]
			if raw_live is Array:
				live_obs = (raw_live as Array).duplicate()
			var replan_obs: Array = live_obs
			if controller_mode == "sensed_recovery" and _vmap != null:
				var kept_clusters: Array[Dictionary] = []
				for cl in _vmap.clusters:
					var cp := Vector2(float(cl.get("cx", 0.0)), float(cl.get("cy", 0.0)))
					var matched_live := false
					for lo in live_obs:
						if lo is Dictionary:
							var lp := Vector2(float((lo as Dictionary).get("cx_in", 0.0)), float((lo as Dictionary).get("cy_in", 0.0)))
							if cp.distance_to(lp) <= 5.5:
								matched_live = true
								break
					if matched_live:
						kept_clusters.append(cl)
				_vmap.clusters = kept_clusters
				var sensed := _vmap.vehicles()
				_replanned_vehicle_count = sensed.size()
				replan_obs = sensed.duplicate()
				if not nearest_obs.is_empty() and nearest_dist <= 9.5:
					var np := Vector2(float(nearest_obs.get("cx_in", 0.0)), float(nearest_obs.get("cy_in", 0.0)))
					var already_in := false
					for ro in replan_obs:
						if ro is Dictionary:
							var rp := Vector2(float((ro as Dictionary).get("cx_in", 0.0)), float((ro as Dictionary).get("cy_in", 0.0)))
							if np.distance_to(rp) <= 5.0:
								already_in = true
								break
					if not already_in:
						replan_obs.append(nearest_obs.duplicate(true))
			if _layout != null:
				for h in _layout.get_human_discs():
					var hx := float(h.get("cx_in", 0.0))
					if hx >= 44.0 and hx <= 80.0:
						replan_obs.append(h)
			_rebuild_lap_route(replan_obs)
			var new_r: RoutePath = _routes["LAP"]
			if not new_r.s.is_empty():
				var target_s := (old_s / old_len) * new_r.length
				var est_i := 0
				var best_diff := INF
				for i in range(new_r.s.size()):
					var diff := absf(new_r.s[i] - target_s)
					if diff < best_diff:
						best_diff = diff
						est_i = i
				# Stay on the robot's current side of the center divider when re-indexing so a route
				# length change cannot teleport the target across y=24 into the divider.
				var on_divider_x := pose_in.x >= 42.0 and pose_in.x <= 82.0
				var lo_i := maxi(0, est_i - 35)
				var hi_i := mini(new_r.pts.size() - 1, est_i + 35)
				var best_idx := -1
				var best_d2 := INF
				for i in range(lo_i, hi_i + 1):
					var pt := new_r.pts[i]
					if on_divider_x and (pt.y - 24.0) * (pose_in.y - 24.0) < -1.0:
						continue
					var d2 := (pt.x - pose_in.x) * (pt.x - pose_in.x) + (pt.y - pose_in.y) * (pt.y - pose_in.y)
					if d2 < best_d2:
						best_d2 = d2
						best_idx = i
				_route_index = best_idx if best_idx >= 0 else new_r.nearest(pose_in.x, pose_in.y, maxi(0, est_i - 20), 40)
				# On repeated stalls at the exact same hairpin/corner spot, advance target index
				# forward along the arc so pure pursuit threads the diagonal opening instead of
				# repeatedly flattening back into the same pinned blocker — never jumping across y=24
				# back onto the opposite side of the center divider.
				if _stall_spot_count >= 2 and new_r.pts.size() > 20 and _route_index < new_r.pts.size() - 18:
					var max_skip := 10 * mini(_stall_spot_count - 1, 2)
					var lim := mini(_route_index + max_skip, new_r.pts.size() - 12)
					var cur_side := signf(pose_in.y - 24.0)
					var adv := _route_index
					while adv < lim:
						var nxt := new_r.pts[adv + 1]
						if on_divider_x and (nxt.y - 24.0) * cur_side < 0.0:
							break
						var la_pt := new_r.at(new_r.s[adv + 1] + 4.0)
						if (la_pt.y - 24.0) * cur_side < 0.0 and (on_divider_x or (la_pt.x >= 41.0 and la_pt.x <= 84.5)):
							break
						adv += 1
					_route_index = adv
				_route_done = false
		elif _phase == "EXIT_PIT" and (contact_aware_lanes or pit_align_entry) and state.has("plush_obstacles_live"):
			var raw_exit_live: Variant = state["plush_obstacles_live"]
			var exit_live: Array = (raw_exit_live as Array) if (raw_exit_live is Array) else []
			_rebuild_exit_pit_route_for_live_obstacles(pose_in, exit_live)
		elif (_phase in ["TO_PIT", "PARK"]) and (contact_aware_lanes or pit_align_entry) and state.has("plush_obstacles_live"):
			var raw_pit_live: Variant = state["plush_obstacles_live"]
			var pit_live: Array = (raw_pit_live as Array) if (raw_pit_live is Array) else []
			_rebuild_to_pit_route_for_live_obstacles(_phase, pose_in, pit_live)


func _exchange_subphase_command(state: Dictionary, pose_in: Vector3) -> Dictionary:
	var box := _world.get_pit_box(_resolved_box) if _world != null else {"x0": 1.0, "y0": 3.0, "x1": 13.0, "y1": 15.0, "center_in": Vector2(7.0, 9.0)}
	var box_c: Vector2 = box.get("center_in", Vector2(7.0, 9.0))
	var blue_target: Vector2 = state.get("blue_tire_pos_in", Vector2(float(box["x0"]) + 4.5, box_c.y - 2.0))

	if _exchange_subphase == "lower_lift":
		return {"v_cmd": 0.0, "w_cmd": 0.0, "lift_target_m": 0.0, "gate_target_open": 0.0}
	if _exchange_subphase == "open_gate":
		return {"v_cmd": 0.0, "w_cmd": 0.0, "lift_target_m": 0.0, "gate_target_open": 1.0}
	if _exchange_subphase == "back_off_red":
		return {"v_cmd": -0.35, "w_cmd": 0.0, "lift_target_m": 0.0, "gate_target_open": 1.0}
	if _exchange_subphase == "back_off_blue" or _exchange_subphase == "back_off_blue_bail":
		return {"v_cmd": -0.30, "w_cmd": 0.0, "lift_target_m": 0.0, "gate_target_open": 1.0}
	if _exchange_subphase == "stage_blue":
		var stage_pt := Vector2(BLUE_STAGE_X_IN, blue_target.y)
		var d_stage := Vector2(pose_in.x, pose_in.y).distance_to(stage_pt)
		var v_stage := 0.0
		var w_stage := 0.0
		# Box 1 (blue_target.y ~ 7.0, south wall at y=1.0): avoid spinning a 10 in square chassis
		# through -135 deg at y=7.0 (corner radius 7.07 in clips y=1.0). Use a shallow reverse east-south
		# arc to (20.4, 8.6) followed by a shallow forward west-south approach to (15.5, 7.0).
		if blue_target.y < 8.4:
			var err_pi_b1 := SensorSuite.wrap_angle(PI - pose_in.z)
			if pose_in.y > blue_target.y + 1.2 and pose_in.x < 20.4:
				var rev_yaw_b1 := PI - deg_to_rad(17.0)
				var rev_err_b1 := SensorSuite.wrap_angle(rev_yaw_b1 - pose_in.z)
				v_stage = -0.28
				w_stage = clampf(1.6 * rev_err_b1, -0.45, 0.45)
			elif pose_in.x > stage_pt.x + 0.5 and absf(pose_in.y - blue_target.y) > 0.30:
				var dx_b1 := maxf(1.5, pose_in.x - (stage_pt.x - 1.5))
				var dy_b1 := blue_target.y - pose_in.y
				var slope_rad := clampf(atan2(-dy_b1, dx_b1), -deg_to_rad(14.0), deg_to_rad(14.0))
				var fwd_yaw_b1 := SensorSuite.wrap_angle(PI + slope_rad)
				var fwd_err_b1 := SensorSuite.wrap_angle(fwd_yaw_b1 - pose_in.z)
				v_stage = clampf(0.18 * d_stage, 0.14, 0.25)
				w_stage = clampf(2.0 * fwd_err_b1, -0.55, 0.55)
			elif absf(err_pi_b1) > 0.04:
				v_stage = 0.0
				w_stage = signf(err_pi_b1) * clampf(2.0 * absf(err_pi_b1), 0.25, 0.65)
			elif d_stage > 0.65:
				v_stage = 0.16 if pose_in.x > stage_pt.x else -0.16
				w_stage = clampf(1.5 * err_pi_b1, -0.35, 0.35)
		elif d_stage > 0.65 or absf(pose_in.y - blue_target.y) > 0.40:
			var ang_stage := SensorSuite.wrap_angle(atan2(stage_pt.y - pose_in.y, stage_pt.x - pose_in.x) - pose_in.z)
			if absf(ang_stage) > deg_to_rad(45.0):
				v_stage = 0.0
				w_stage = clampf(ang_stage * 1.8, -0.75, 0.75)
			else:
				v_stage = clampf(0.18 * d_stage, 0.12, 0.25)
				w_stage = clampf(ang_stage * 1.8, -0.75, 0.75)
		else:
			var err_pi := SensorSuite.wrap_angle(PI - pose_in.z)
			v_stage = 0.0
			w_stage = signf(err_pi) * clampf(2.0 * absf(err_pi), 0.25, 0.75) if absf(err_pi) > 0.02 else 0.0
		return {"v_cmd": v_stage, "w_cmd": w_stage, "lift_target_m": 0.004, "gate_target_open": 1.0}
	if _exchange_subphase == "align_blue":
		if state.has("blue_tire_in_intake"):
			var pocket_off_in := FORK_POCKET_OFFSET_IN if _cfg == null else minf(FORK_POCKET_OFFSET_IN, maxf(1.97, 0.5 * _cfg.chassis_length_in - 1.732))
			var goal_x := maxf(5.4, blue_target.x + pocket_off_in - 0.35)
			if pose_in.x <= goal_x - 0.2:
				return {"v_cmd": 0.0, "w_cmd": 0.0, "lift_target_m": 0.004, "gate_target_open": 1.0}
			var aim_x := maxf(goal_x - 0.8, pose_in.x - 2.8)
			var ang_live := SensorSuite.wrap_angle(atan2(blue_target.y - pose_in.y, aim_x - pose_in.x) - pose_in.z)
			var v_live := 0.0 if absf(ang_live) > 0.38 else 0.28
			var w_live := clampf(ang_live * 1.8, -0.7, 0.7)
			return {"v_cmd": v_live, "w_cmd": w_live, "lift_target_m": 0.004, "gate_target_open": 1.0}
		var ang := SensorSuite.wrap_angle(atan2(blue_target.y - pose_in.y, blue_target.x - pose_in.x) - pose_in.z)
		var v_cmd := 0.0 if absf(ang) > 0.35 else 0.30
		var w_cmd := clampf(ang * 1.5, -0.8, 0.8)
		return {"v_cmd": v_cmd, "w_cmd": w_cmd, "lift_target_m": 0.004, "gate_target_open": 1.0}
	if _exchange_subphase == "close_gate":
		return {"v_cmd": 0.0, "w_cmd": 0.0, "lift_target_m": 0.004, "gate_target_open": 0.0}
	if _exchange_subphase == "lift_blue":
		return {"v_cmd": 0.0, "w_cmd": 0.0, "lift_target_m": 0.050, "gate_target_open": 0.0}
	return {"v_cmd": 0.0, "w_cmd": 0.0, "lift_target_m": 0.045, "gate_target_open": 0.0}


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
	# Layout: W1 [H * OBS_LEN], b1 [H], W2 [2 * H], b2 [2]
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
	return {
		"cur_wall_in": snappedf(_cur_wall_clearance_in, 0.01) if _nearest_wall_valid else -1.0,
		"cur_veh_in": snappedf(_cur_veh_clearance_in, 0.01) if _nearest_veh_valid else -1.0,
		"min_wall_in": snappedf(_min_wall_clearance_in, 0.01) if is_finite(_min_wall_clearance_in) else -1.0,
		"min_veh_in": snappedf(_min_veh_clearance_in, 0.01) if is_finite(_min_veh_clearance_in) else -1.0,
		"min_wall_phase": _min_wall_phase,
		"min_veh_phase": _min_veh_phase,
		"wall_bracket": [_nearest_wall_robot_pt, _nearest_wall_obs_pt] if _nearest_wall_valid else [],
		"veh_bracket": [_nearest_veh_robot_pt, _nearest_veh_obs_pt] if _nearest_veh_valid else [],
	}


func _update_clearance_margins(robot_poly: PackedVector2Array, plush_obstacles: Array) -> void:
	if robot_poly.size() < 3:
		return
	var r_min_x := INF
	var r_max_x := -INF
	var r_min_y := INF
	var r_max_y := -INF
	for p in robot_poly:
		r_min_x = minf(r_min_x, p.x)
		r_max_x = maxf(r_max_x, p.x)
		r_min_y = minf(r_min_y, p.y)
		r_max_y = maxf(r_max_y, p.y)

	var best_wall_d := INF
	var best_wall_pa := Vector2.ZERO
	var best_wall_pb := Vector2.ZERO
	if _world != null:
		for b in _world.barriers_in:
			var b_kind := str(b.get("kind", "wall"))
			var bx0 := float(b.get("x0", 0.0))
			var bx1 := float(b.get("x1", 96.0))
			var by0 := float(b.get("y0", 0.0))
			var by1 := float(b.get("y1", 48.0))
			# Exclude black pit walls (only track -15 pt gray course walls)
			if b_kind == "wall" and bx1 <= 28.5:
				continue
			if b_kind == "wall" and bx0 < 28.0 and bx1 > 28.0 and r_max_x <= 28.0:
				continue
			var aabb_dx := maxf(0.0, maxf(bx0 - r_max_x, r_min_x - bx1))
			var aabb_dy := maxf(0.0, maxf(by0 - r_max_y, r_min_y - by1))
			if aabb_dx * aabb_dx + aabb_dy * aabb_dy >= best_wall_d * best_wall_d:
				continue
			var cp := _closest_points_polygons(robot_poly, SensorSuite.barrier_to_polygon(b))
			var sep := maxf(0.0, float(cp["sep"]))
			if sep < best_wall_d:
				best_wall_d = sep
				best_wall_pa = cp["pa"] as Vector2
				best_wall_pb = cp["pb"] as Vector2

	if is_finite(best_wall_d):
		_cur_wall_clearance_in = best_wall_d
		_nearest_wall_robot_pt = best_wall_pa
		_nearest_wall_obs_pt = best_wall_pb
		_nearest_wall_valid = true
	else:
		_cur_wall_clearance_in = -1.0
		_nearest_wall_valid = false

	var best_veh_d := INF
	var best_veh_pa := Vector2.ZERO
	var best_veh_pb := Vector2.ZERO
	for obs in plush_obstacles:
		if not (obs is Dictionary):
			continue
		var obs_poly := SensorSuite.obstacle_to_polygon(obs as Dictionary)
		if obs_poly.size() < 3:
			continue
		var o_min_x := INF
		var o_max_x := -INF
		var o_min_y := INF
		var o_max_y := -INF
		for op in obs_poly:
			o_min_x = minf(o_min_x, op.x)
			o_max_x = maxf(o_max_x, op.x)
			o_min_y = minf(o_min_y, op.y)
			o_max_y = maxf(o_max_y, op.y)
		var aabb_dx := maxf(0.0, maxf(o_min_x - r_max_x, r_min_x - o_max_x))
		var aabb_dy := maxf(0.0, maxf(o_min_y - r_max_y, r_min_y - o_max_y))
		if aabb_dx * aabb_dx + aabb_dy * aabb_dy >= best_veh_d * best_veh_d:
			continue
		var cp_v := _closest_points_polygons(robot_poly, obs_poly)
		var sep_v := maxf(0.0, float(cp_v["sep"]))
		if sep_v < best_veh_d:
			best_veh_d = sep_v
			best_veh_pa = cp_v["pa"] as Vector2
			best_veh_pb = cp_v["pb"] as Vector2

	if is_finite(best_veh_d):
		_cur_veh_clearance_in = best_veh_d
		_nearest_veh_robot_pt = best_veh_pa
		_nearest_veh_obs_pt = best_veh_pb
		_nearest_veh_valid = true
	else:
		_cur_veh_clearance_in = -1.0
		_nearest_veh_valid = false

	if _phase in ["ENTER", "LAP", "TO_PIT", "EXIT_PIT"]:
		if _nearest_wall_valid and _cur_wall_clearance_in < _min_wall_clearance_in:
			_min_wall_clearance_in = _cur_wall_clearance_in
			_min_wall_phase = _phase
		if _nearest_veh_valid and _cur_veh_clearance_in < _min_veh_clearance_in:
			_min_veh_clearance_in = _cur_veh_clearance_in
			_min_veh_phase = _phase


static func _closest_point_on_segment(p: Vector2, a: Vector2, b: Vector2) -> Vector2:
	var ab := b - a
	var l2 := ab.length_squared()
	if l2 <= 1e-12:
		return a
	return a + ab * clampf((p - a).dot(ab) / l2, 0.0, 1.0)


static func _closest_points_polygons(poly_a: PackedVector2Array, poly_b: PackedVector2Array) -> Dictionary:
	if poly_a.is_empty() or poly_b.is_empty():
		return {"sep": INF, "pa": Vector2.ZERO, "pb": Vector2.ZERO}
	var best_d2 := INF
	var best_pa := poly_a[0]
	var best_pb := poly_b[0]
	var na := poly_a.size()
	var nb := poly_b.size()
	for i in range(na):
		var pa := poly_a[i]
		for j in range(nb):
			var q := _closest_point_on_segment(pa, poly_b[j], poly_b[(j + 1) % nb])
			var d2 := pa.distance_squared_to(q)
			if d2 < best_d2:
				best_d2 = d2
				best_pa = pa
				best_pb = q
	for j in range(nb):
		var pb := poly_b[j]
		for i in range(na):
			var q := _closest_point_on_segment(pb, poly_a[i], poly_a[(i + 1) % na])
			var d2 := pb.distance_squared_to(q)
			if d2 < best_d2:
				best_d2 = d2
				best_pa = q
				best_pb = pb
	var sep := SensorSuite.polygon_separation(poly_a, poly_b)
	if sep < 0.0:
		return {"sep": sep, "pa": best_pa, "pb": best_pb}
	return {"sep": sqrt(best_d2), "pa": best_pa, "pb": best_pb}


func _update_physical_tires(state: Dictionary, pose_in: Vector3) -> void:
	if not physical_exchange:
		return

	if state.has("red_tire_carried"):
		var red_now := bool(state["red_tire_carried"])
		if not red_now and (_red_tire_carried or _red_dropped):
			var was_dropped := _red_dropped
			_red_tire_carried = false
			_red_dropped = true
			var fallback_pos := _red_tire_last_pos_in if was_dropped else Vector2(pose_in.x, pose_in.y)
			var rpos: Vector2 = state.get("red_tire_pos_in", fallback_pos)
			_red_tire_last_pos_in = rpos
			_evaluate_red_drop_credit(rpos, state)

	if state.has("blue_tire_carried"):
		var blue_now := bool(state["blue_tire_carried"])
		if blue_now and not _blue_acquired and not _blue_revoked:
			_blue_acquired = true
			_blue_tire_carried = true
			var src_box := 0
			if state.has("blue_tire_source_box"):
				src_box = int(state["blue_tire_source_box"])
			else:
				var bpos: Vector2 = state.get("blue_tire_pos_in", Vector2(pose_in.x, pose_in.y))
				src_box = _pit_box_at_point(bpos)
			if src_box == _resolved_box:
				_blue_source_location = "assigned_box"
			elif src_box > 0:
				_blue_source_location = "other_box"
			else:
				_blue_source_location = "other_area"
		elif not blue_now and _blue_acquired and _laps < 3:
			_blue_tire_carried = false
			if not _blue_revoked:
				_blue_revoked = true
				_events["blue_tire_dropped"] = _t


func _evaluate_red_drop_credit(pos_in: Vector2, state: Dictionary) -> void:
	var box_num := int(state.get("red_tire_in_box", _pit_box_at_point(pos_in)))
	if box_num == _resolved_box:
		_red_drop_location = "assigned_box"
	elif box_num > 0:
		_red_drop_location = "other_box"
	else:
		_red_drop_location = "other_area"


func _pit_box_at_point(pos_in: Vector2) -> int:
	if _world == null:
		return 0
	for b in _world.pit_boxes_in:
		if pos_in.x >= float(b["x0"]) and pos_in.x <= float(b["x1"]) and pos_in.y >= float(b["y0"]) and pos_in.y <= float(b["y1"]):
			return int(b["box"])
	return 0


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

	# Detect direct crossing across the low (y=11.98) or high (y=36.02) white band even on coarse steps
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

	# Forward vehicle-ring ToF hits (vehicle-occluded hits are gated out by EKF and online sensed map)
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
	# Wall-ring ToF rays (side +30/-30/+90/-90 deg)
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


func _record_mission_log_tick(
	step_dt: float,
	prev_phase: String,
	prev_laps: int,
	cur_pose: Vector3,
	cam_read: Dictionary,
	state: Dictionary
) -> void:
	if step_dt <= 0.0 or _mlog_records.size() >= MISSION_LOG_MAX_RECORDS:
		return
	# Latch supervisor transition observations across sub-ticks so 20 Hz stride preserves every transition
	if prev_phase == "ENTER" and _phase == "LAP":
		_mlog_pending_obs["checker_crossing"] = true
	elif prev_phase == "EXIT_PIT" and _phase == "LAP":
		_mlog_pending_obs["checker_crossing"] = true
	elif _laps > prev_laps:
		_mlog_pending_obs["checker_crossing"] = true
	if prev_phase == "TO_PIT" and _phase == "EXCHANGE":
		_mlog_pending_obs["at_pit_box"] = true
	if prev_phase == "EXCHANGE" and _phase == "EXIT_PIT":
		if _exchange_result == "done":
			_mlog_pending_obs["exchange_done"] = true
		else:
			_mlog_pending_obs["exchange_failed"] = true
	if prev_phase == "PARK" and _phase == "DONE":
		_mlog_pending_obs["in_assigned_box"] = true
	if bool(state.get("estop", false)):
		_mlog_pending_obs["estop"] = true

	_mlog_dt_accum += step_dt
	var phase_changed := (_phase != prev_phase)
	if _mlog_dt_accum < MISSION_LOG_DT_S - 1e-5 and not phase_changed and not _mlog_records.is_empty():
		return

	var white_bits: Array = []
	if _last_white_bits.size() == 8:
		for wb in _last_white_bits:
			white_bits.append(bool(wb))
	else:
		var outer: PackedVector2Array = _band_rings.get("outer", PackedVector2Array())
		var inner: PackedVector2Array = _band_rings.get("inner", PackedVector2Array())
		if not outer.is_empty() and not inner.is_empty():
			for wb in SensorSuite.reflectance_read(cur_pose, outer, inner):
				white_bits.append(bool(wb))
		else:
			for _k in range(8):
				white_bits.append(false)

	var changes: Array = []
	if _mlog_has_prev_white and _mlog_prev_white.size() == white_bits.size():
		for k in range(white_bits.size()):
			if bool(white_bits[k]) != _mlog_prev_white[k]:
				changes.append(k)
	_mlog_prev_white.clear()
	for wb in white_bits:
		_mlog_prev_white.append(bool(wb))
	_mlog_has_prev_white = true

	var gyro_avg := (_mlog_gyro_sum / float(_mlog_gyro_cnt)) if _mlog_gyro_cnt > 0 else _sim_w_rad_s
	var obs_out := _mlog_pending_obs.duplicate(true)
	obs_out["odometry_m"] = snappedf(_odometry_m, 0.0001)
	if cam_read.has("flag_up"):
		obs_out["flag_up"] = bool(cam_read["flag_up"])
	if bool(cam_read.get("tag_visible", false)):
		obs_out["tag_id"] = int(cam_read.get("tag_id", 0))

	var tof_out: Array = []
	for ti in range(4):
		tof_out.append(_mlog_last_wall_tof[ti] if ti < _mlog_last_wall_tof.size() else null)

	var ekf_p := _ekf.get_pose_in()
	_mlog_records.append({
		"v": 1,
		"seq": _mlog_records.size(),
		"t_s": snappedf(_t, 0.0001),
		"enc": [_mlog_enc_accum.x, _mlog_enc_accum.y],
		"gyro": snappedf(gyro_avg, 0.0001),
		"white": white_bits,
		"changes": changes,
		"tof": tof_out,
		"obs": obs_out,
		"state": _phase,
		"pose": [snappedf(ekf_p.x, 0.0001), snappedf(ekf_p.y, 0.0001), snappedf(ekf_p.z, 0.00001)],
	})
	_mlog_dt_accum = 0.0
	_mlog_enc_accum = Vector2i.ZERO
	_mlog_gyro_sum = 0.0
	_mlog_gyro_cnt = 0
	_mlog_pending_obs.clear()


func get_mission_log_count() -> int:
	return _mlog_records.size()


func export_mission_log_jsonl() -> String:
	var hdr := _mlog_header.duplicate(true)
	if hdr.is_empty():
		hdr = {
			"v": 1,
			"log": "mission",
			"start_pose": [snappedf(_sim_pose_in.x, 0.0001), snappedf(_sim_pose_in.y, 0.0001), snappedf(_sim_pose_in.z, 0.00001)],
			"dt_s": MISSION_LOG_DT_S,
			"preset": preset_id,
			"lap_length_m": snappedf(maxf(0.1, _lap_length_in * RobotConfig.IN_TO_M), 0.0001),
			"stop_at_s": AUTO_STOP_S,
			"sensing": "full",
		}
	var lines: PackedStringArray = PackedStringArray()
	lines.append(JSON.stringify(hdr))
	for rec in _mlog_records:
		lines.append(JSON.stringify(rec))
	return "\n".join(lines) + "\n"


static func _is_finite_number(val: Variant) -> bool:
	var t := typeof(val)
	if t != TYPE_FLOAT and t != TYPE_INT:
		return false
	return is_finite(float(val))
